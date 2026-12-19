/**
 * @file fhp_bow_gate.c
 * @brief Conservative FHP-I (Z7*, 1 byte/node) Lattice-Gas coupled with the
 *        3-Grid Fixed-Point Differential Balancer (3x108B), Bow-Only Boundary
 *        Gate (x <= CX), and Closed-Loop Integer Attitude Controller (F3 - F9).
 *
 * Strict ANSI C99:
 *  - Zero float/double (integer fixed-point milli-units and Q10 trig LUT).
 *  - Zero dynamic allocation (static buffers inside FhpBowSystem).
 *  - Strict T0 conservation: intra-cell bit permutation to free channels only.
 */

#include "luct_3grid_ctrl.h"
#include <string.h>

/* =========================================================================
 * FIXED-POINT INTEGER CONSTANTS & LOOKUP TABLES (ZERO FLOATING POINT)
 * ========================================================================= */

/* 6 hexagonal velocity vectors at 60-degree steps in milli-units (1.000 = 1000) */
static const int32_t FHP_VX_MILLI[6] = {  1000,   500,  -500, -1000,  -500,   500 };
static const int32_t FHP_VY_MILLI[6] = {     0,   866,   866,     0,  -866,  -866 };

/* Opposite direction (180-degree bounce-back in Z7*: 7 - z -> (d + 3) % 6) */
static const uint8_t FHP_OPP[6] = { 3u, 4u, 5u, 0u, 1u, 2u };

/* Hexagonal neighbor offsets for even (y & 1 == 0) and odd (y & 1 == 1) rows */
static const int8_t FHP_DX[2][6] = {
    {  1,  0, -1, -1, -1,  0 }, /* Even row y */
    {  1,  1,  0, -1,  0,  1 }  /* Odd row y  */
};
static const int8_t FHP_DY[6] = { 0, 1, 1, 0, -1, -1 };

/* Precomputed integer cos(deg) * 1024 for deg = 0..90 (Q10, zero FPU) */
static const int16_t COS_Q10[91] = {
    1024, 1024, 1023, 1023, 1022, 1020, 1018, 1016, 1014, 1011,
    1008, 1005, 1002,  998,  994,  989,  984,  979,  974,  968,
     962,  956,  949,  943,  935,  928,  920,  912,  904,  896,
     887,  878,  868,  859,  849,  839,  828,  818,  807,  796,
     784,  773,  761,  749,  737,  724,  711,  698,  685,  672,
     658,  644,  630,  616,  602,  587,  573,  558,  543,  527,
     512,  496,  481,  465,  449,  433,  417,  400,  384,  367,
     350,  333,  316,  299,  282,  265,  248,  230,  213,  195,
     178,  160,  143,  125,  107,   89,   71,   54,   36,   18,
       0
};

/* Diamond obstacle half-axes */
#define OBST_RX 10
#define OBST_RY  4

/* Skin zone tags */
#define SKIN_NONE      0u
#define SKIN_BOW_UP    1u
#define SKIN_BOW_LO    2u
#define SKIN_STERN_UP  3u
#define SKIN_STERN_LO  4u

/* Popcount LUT for 6-bit FHP-I states */
static uint8_t FHP_POP6[64];
/* FHP-I collision LUTs: [0] = +60 deg rotation, [1] = -60 deg rotation */
static uint8_t FHP_COLL_LUT[2][64];
static uint8_t FHP_LUTS_READY = 0u;

static void init_fhp_luts(void)
{
    uint8_t s;
    if (FHP_LUTS_READY != 0u) {
        return;
    }
    for (s = 0u; s < 64u; ++s) {
        uint8_t cnt = 0u;
        uint8_t b;
        for (b = 0u; b < 6u; ++b) {
            if ((s & (1u << b)) != 0u) {
                cnt++;
            }
        }
        FHP_POP6[s] = cnt;
        FHP_COLL_LUT[0][s] = s;
        FHP_COLL_LUT[1][s] = s;
    }

    /* Classic FHP-I 5/64 colliding states (strict mass & momentum conservation) */
    /* Head-on 2-body: 0x09 (0,3), 0x12 (1,4), 0x24 (2,5) */
    FHP_COLL_LUT[0][0x09] = 0x12u; /* +60 deg */
    FHP_COLL_LUT[1][0x09] = 0x24u; /* -60 deg */

    FHP_COLL_LUT[0][0x12] = 0x24u;
    FHP_COLL_LUT[1][0x12] = 0x09u;

    FHP_COLL_LUT[0][0x24] = 0x09u;
    FHP_COLL_LUT[1][0x24] = 0x12u;

    /* Symmetric 3-body: 0x15 (0,2,4) <-> 0x2A (1,3,5) */
    FHP_COLL_LUT[0][0x15] = 0x2Au;
    FHP_COLL_LUT[1][0x15] = 0x2Au;
    FHP_COLL_LUT[0][0x2A] = 0x15u;
    FHP_COLL_LUT[1][0x2A] = 0x15u;

    FHP_LUTS_READY = 1u;
}

static int16_t ic_cos_q10(int32_t deg)
{
    int32_t a = (deg < 0) ? -deg : deg;
    if (a > 90) {
        a = 90;
    }
    return COS_Q10[a];
}

static int16_t ic_sin_q10(int32_t deg)
{
    int32_t a = (deg < 0) ? -deg : deg;
    int16_t val;
    if (a > 90) {
        a = 90;
    }
    val = COS_Q10[90 - a];
    return (deg < 0) ? (int16_t)(-val) : val;
}

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static inline uint32_t idx_xy(int32_t x, int32_t y)
{
    return (uint32_t)y * FHP_WIDTH + (uint32_t)x;
}

static inline int32_t wrap_x(int32_t x)
{
    if (x < 0) {
        return x + (int32_t)FHP_WIDTH;
    }
    if (x >= (int32_t)FHP_WIDTH) {
        return x - (int32_t)FHP_WIDTH;
    }
    return x;
}

/* =========================================================================
 * GEOMETRY BUILDER (SOLID MASK & BOW/STERN SKIN CLASSIFICATION)
 * ========================================================================= */

static void build_obstacle_geometry(uint8_t solid_out[FHP_NODES],
                                    uint8_t skin_out[FHP_NODES],
                                    int32_t theta_deg)
{
    int32_t c_q10 = (int32_t)ic_cos_q10(theta_deg);
    int32_t s_q10 = (int32_t)ic_sin_q10(theta_deg);
    int32_t x;
    int32_t y;

    memset(solid_out, 0, FHP_NODES);
    memset(skin_out, SKIN_NONE, FHP_NODES);

    /* Top & bottom channel walls */
    for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
        solid_out[idx_xy(x, 0)] = 1u;
        solid_out[idx_xy(x, (int32_t)FHP_HEIGHT - 1)] = 1u;
    }

    /* Rotated diamond profile centered at (CX = 42, CY = 18) */
    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            int32_t dx = x - FHP_OBSTACLE_CX;
            int32_t dy = y - FHP_OBSTACLE_CY;
            /* Body-frame coordinates (Q10): +theta tilts bow (dx < 0) downward */
            int32_t u_q10 =  dx * c_q10 + dy * s_q10;
            int32_t v_q10 = -dx * s_q10 + dy * c_q10;
            int32_t abs_u = (u_q10 < 0) ? -u_q10 : u_q10;
            int32_t abs_v = (v_q10 < 0) ? -v_q10 : v_q10;

            if (abs_u * OBST_RY + abs_v * OBST_RX <= (OBST_RX * OBST_RY * 1024)) {
                solid_out[idx_xy(x, y)] = 1u;
            }
        }
    }

    /* Tag obstacle boundary skin nodes (solid cells touching at least one fluid node) */
    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        int32_t par = y & 1;
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            uint32_t idx = idx_xy(x, y);
            uint8_t d;
            uint8_t touches_fluid = 0u;

            if (solid_out[idx] == 0u) {
                continue;
            }
            for (d = 0u; d < 6u; ++d) {
                int32_t nx = wrap_x(x + FHP_DX[par][d]);
                int32_t ny = y + FHP_DY[d];
                if (ny >= 1 && ny < (int32_t)FHP_HEIGHT - 1 && solid_out[idx_xy(nx, ny)] == 0u) {
                    touches_fluid = 1u;
                    break;
                }
            }
            if (touches_fluid != 0u) {
                int32_t dx = x - FHP_OBSTACLE_CX;
                int32_t dy = y - FHP_OBSTACLE_CY;
                int32_t v_q10 = -dx * s_q10 + dy * c_q10;
                uint8_t is_bow = (x <= FHP_OBSTACLE_CX) ? 1u : 0u;
                uint8_t is_up  = (v_q10 >= 0) ? 1u : 0u;

                if (is_bow) {
                    skin_out[idx] = is_up ? SKIN_BOW_UP : SKIN_BOW_LO;
                } else {
                    skin_out[idx] = is_up ? SKIN_STERN_UP : SKIN_STERN_LO;
                }
            }
        }
    }
}

/* =========================================================================
 * CONSERVATIVE PARTICLE EVACUATION ON ANGLE CHANGE (GUARANTEES DELTA == 0)
 * ========================================================================= */

static uint8_t place_particle_nearest_fluid(uint8_t *grid,
                                            const uint8_t *solid,
                                            int32_t sx,
                                            int32_t sy,
                                            uint8_t pref_dir)
{
    int32_t rad;
    uint8_t d_off;

    for (rad = 1; rad < (int32_t)FHP_WIDTH; ++rad) {
        int32_t dy;
        for (dy = -rad; dy <= rad; ++dy) {
            int32_t ny = sy + dy;
            int32_t dx;
            if (ny < 1 || ny >= (int32_t)FHP_HEIGHT - 1) {
                continue;
            }
            for (dx = -rad; dx <= rad; ++dx) {
                int32_t nx;
                uint32_t nidx;
                if (dx != -rad && dx != rad && dy != -rad && dy != rad) {
                    continue;
                }
                nx = wrap_x(sx + dx);
                nidx = idx_xy(nx, ny);
                if (solid[nidx] != 0u) {
                    continue;
                }
                if (FHP_POP6[grid[nidx] & 0x3Fu] < 6u) {
                    for (d_off = 0u; d_off < 6u; ++d_off) {
                        uint8_t d = (uint8_t)((pref_dir + d_off) % 6u);
                        if ((grid[nidx] & (1u << d)) == 0u) {
                            grid[nidx] |= (uint8_t)(1u << d);
                            return 1u;
                        }
                    }
                }
            }
        }
    }
    return 0u;
}

void fhp_bow_set_angle_conservative(FhpBowSystem *sys, int32_t new_theta_deg)
{
    uint8_t new_solid[FHP_NODES];
    uint8_t new_skin[FHP_NODES];
    uint8_t *cur;
    int32_t x;
    int32_t y;

    if (!sys) {
        return;
    }

    if (new_theta_deg > FHP_CTRL_MAX_ANGLE_DEG) {
        new_theta_deg = FHP_CTRL_MAX_ANGLE_DEG;
    }
    if (new_theta_deg < -FHP_CTRL_MAX_ANGLE_DEG) {
        new_theta_deg = -FHP_CTRL_MAX_ANGLE_DEG;
    }
    if (new_theta_deg == sys->theta_deg) {
        return;
    }

    build_obstacle_geometry(new_solid, new_skin, new_theta_deg);
    cur = (sys->active_buf == 0u) ? sys->buf_a : sys->buf_b;

    /* Evacuate any particle sitting on a node that becomes solid (delta == 0) */
    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            uint32_t idx = idx_xy(x, y);
            uint8_t state = (uint8_t)(cur[idx] & 0x3Fu);
            if (new_solid[idx] != 0u && state != 0u) {
                uint8_t d;
                cur[idx] = 0u;
                for (d = 0u; d < 6u; ++d) {
                    if ((state & (1u << d)) != 0u) {
                        (void)place_particle_nearest_fluid(cur, new_solid, x, y, d);
                    }
                }
            }
        }
    }

    memcpy(sys->solid, new_solid, FHP_NODES);
    memcpy(sys->skin_zone, new_skin, FHP_NODES);
    sys->theta_deg = new_theta_deg;
}

/* =========================================================================
 * CONSERVATIVE 3-GRID SENSOR TRANSDUCTION (STRICT DELTA_3G == 0)
 * ========================================================================= */

static void shift_3grid_internal(LuctThreeGridCtrl *ctrl, int32_t diff_impacts)
{
    /*
     * Conservatively shifts integer quanta within the fixed-mass 3x108B pool
     * (total 3G mass invariant at 48 u -> delta_3G == 0 every tick).
     * Positive diff (upper bow > lower bow) shifts charge toward Compensator F3;
     * negative diff shifts charge toward Compensator F9.
     */
    LuctContainer108B *comp = &ctrl->grid[LUCT_GRID_COMPENSATOR];
    uint32_t mag;
    uint32_t req;

    if (diff_impacts == 0) {
        /* Conservative 1-unit proportional relaxation when bow impacts are exactly balanced */
        if ((ctrl->tick & 1u) == 0u) {
            int32_t cur_diff = luct_read_f3_minus_f9(comp);
            if (cur_diff > 1) {
                uint8_t col;
                for (col = 0u; col < LUCT_COL_C9; ++col) {
                    if (comp->cell[LUCT_ROW_F3][col] > 0u &&
                        comp->cell[LUCT_ROW_F9][col] < 255u) {
                        comp->cell[LUCT_ROW_F3][col]--;
                        comp->cell[LUCT_ROW_F9][col]++;
                        break;
                    }
                }
            } else if (cur_diff < -1) {
                uint8_t col;
                for (col = 0u; col < LUCT_COL_C9; ++col) {
                    if (comp->cell[LUCT_ROW_F9][col] > 0u &&
                        comp->cell[LUCT_ROW_F3][col] < 255u) {
                        comp->cell[LUCT_ROW_F9][col]--;
                        comp->cell[LUCT_ROW_F3][col]++;
                        break;
                    }
                }
            }
        }
        return;
    }

    mag = (uint32_t)((diff_impacts < 0) ? -diff_impacts : diff_impacts);
    req = (mag >= 6u) ? 3u : ((mag >= 3u) ? 2u : 1u);

    if (diff_impacts > 0) {
        /* Shift from Compensator F9 or Pole B into Compensator F3 */
        uint8_t col;
        for (col = 0u; col < LUCT_COL_C9 && req > 0u; ++col) {
            uint8_t avail = comp->cell[LUCT_ROW_F9][col];
            uint8_t mv = ((uint32_t)avail < req) ? avail : (uint8_t)req;
            if (mv > 0u && (uint32_t)comp->cell[LUCT_ROW_F3][col] + mv <= 255u) {
                comp->cell[LUCT_ROW_F9][col] = (uint8_t)(avail - mv);
                comp->cell[LUCT_ROW_F3][col] = (uint8_t)(comp->cell[LUCT_ROW_F3][col] + mv);
                req -= mv;
            }
        }
        if (req > 0u) {
            LuctContainer108B *pb = &ctrl->grid[LUCT_GRID_POLE_B];
            for (col = 0u; col < LUCT_COL_C9 && req > 0u; ++col) {
                uint8_t avail = pb->cell[LUCT_ROW_F9][col];
                uint8_t mv = ((uint32_t)avail < req) ? avail : (uint8_t)req;
                if (mv > 0u && (uint32_t)comp->cell[LUCT_ROW_F3][col] + mv <= 255u) {
                    pb->cell[LUCT_ROW_F9][col] = (uint8_t)(avail - mv);
                    comp->cell[LUCT_ROW_F3][col] = (uint8_t)(comp->cell[LUCT_ROW_F3][col] + mv);
                    req -= mv;
                }
            }
        }
    } else {
        /* Shift from Compensator F3 or Pole A into Compensator F9 */
        uint8_t col;
        for (col = 0u; col < LUCT_COL_C9 && req > 0u; ++col) {
            uint8_t avail = comp->cell[LUCT_ROW_F3][col];
            uint8_t mv = ((uint32_t)avail < req) ? avail : (uint8_t)req;
            if (mv > 0u && (uint32_t)comp->cell[LUCT_ROW_F9][col] + mv <= 255u) {
                comp->cell[LUCT_ROW_F3][col] = (uint8_t)(avail - mv);
                comp->cell[LUCT_ROW_F9][col] = (uint8_t)(comp->cell[LUCT_ROW_F9][col] + mv);
                req -= mv;
            }
        }
        if (req > 0u) {
            LuctContainer108B *pa = &ctrl->grid[LUCT_GRID_POLE_A];
            for (col = 0u; col < LUCT_COL_C9 && req > 0u; ++col) {
                uint8_t avail = pa->cell[LUCT_ROW_F3][col];
                uint8_t mv = ((uint32_t)avail < req) ? avail : (uint8_t)req;
                if (mv > 0u && (uint32_t)comp->cell[LUCT_ROW_F9][col] + mv <= 255u) {
                    pa->cell[LUCT_ROW_F3][col] = (uint8_t)(avail - mv);
                    comp->cell[LUCT_ROW_F9][col] = (uint8_t)(comp->cell[LUCT_ROW_F9][col] + mv);
                    req -= mv;
                }
            }
        }
    }
}

/* =========================================================================
 * PUBLIC FHP-I + BOW-ONLY GATE ENGINE
 * ========================================================================= */

void fhp_bow_init(FhpBowSystem *sys,
                  FhpSkinMode skin_mode,
                  int32_t theta_deg,
                  uint8_t closed_loop_en,
                  uint32_t seed)
{
    uint32_t rng = (seed == 0u) ? 0x13579BDFu : seed;
    int32_t x;
    int32_t y;

    if (!sys) {
        return;
    }

    init_fhp_luts();
    memset(sys, 0, sizeof(*sys));
    sys->skin_mode      = skin_mode;
    sys->theta_deg      = theta_deg;
    sys->closed_loop_en = closed_loop_en;

    /* Initialize 3x108B balancer with balanced 24+24 = 48 u <= 63 (gate open) */
    luct_3grid_init(&sys->ctrl, LUCT_ROUTE_C9_F3F9, 24u, 24u);

    build_obstacle_geometry(sys->solid, sys->skin_zone, theta_deg);

    /* Populate fluid nodes at density ~0.30 (30% occupancy per bit, 6 bits/node) */
    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            uint32_t idx = idx_xy(x, y);
            uint8_t state = 0u;
            uint8_t d;
            if (sys->solid[idx] != 0u) {
                continue;
            }
            for (d = 0u; d < 6u; ++d) {
                if ((xorshift32(&rng) % 100u) < 30u) {
                    state |= (uint8_t)(1u << d);
                }
            }
            sys->buf_a[idx] = state;
        }
    }

    sys->initial_particles = fhp_count_particles(sys);
}

uint32_t fhp_count_particles(const FhpBowSystem *sys)
{
    const uint8_t *cur;
    uint32_t total = 0u;
    uint32_t i;

    if (!sys) {
        return 0u;
    }
    cur = (sys->active_buf == 0u) ? sys->buf_a : sys->buf_b;
    for (i = 0u; i < FHP_NODES; ++i) {
        total += (uint32_t)FHP_POP6[cur[i] & 0x3Fu];
    }
    return total;
}

/**
 * @brief Strict T0 intra-cell bit permutation on obstacle skin node.
 *        Every incoming particle bit is routed to a FREE channel inside the same
 *        cell (preferring fluid-facing tangential channels when gate == 1),
 *        guaranteeing popcount(out) == popcount(in) (delta_particles == 0).
 */
static uint8_t permute_skin_cell_t0(const FhpBowSystem *sys,
                                    int32_t x,
                                    int32_t y,
                                    uint8_t in_mask,
                                    uint8_t zone,
                                    int32_t *fx_milli_acc,
                                    int32_t *fy_milli_acc,
                                    uint32_t *deflect_acc)
{
    uint8_t out_mask = 0u;
    uint8_t fluid_ok[6];
    int32_t par = y & 1;
    uint8_t d;
    uint8_t gate_active = 0u;

    if (sys->ctrl.gate_open != 0u) {
        if (sys->skin_mode == FHP_SKIN_FULL_3GRID) {
            gate_active = 1u;
        } else if (sys->skin_mode == FHP_SKIN_BOW_ONLY &&
                   (zone == SKIN_BOW_UP || zone == SKIN_BOW_LO)) {
            gate_active = 1u;
        }
    }

    /* Classic passive 180-degree bounce-back fast path */
    if (gate_active == 0u) {
        for (d = 0u; d < 6u; ++d) {
            if ((in_mask & (1u << d)) != 0u) {
                uint8_t od = FHP_OPP[d];
                out_mask |= (uint8_t)(1u << od);
                *fx_milli_acc += FHP_VX_MILLI[d] - FHP_VX_MILLI[od];
                *fy_milli_acc += FHP_VY_MILLI[d] - FHP_VY_MILLI[od];
            }
        }
        return out_mask;
    }

    /* Pre-check which outgoing directions enter fluid cells */
    for (d = 0u; d < 6u; ++d) {
        int32_t nx = wrap_x(x + FHP_DX[par][d]);
        int32_t ny = y + FHP_DY[d];
        fluid_ok[d] = (ny >= 1 && ny < (int32_t)FHP_HEIGHT - 1 &&
                       sys->solid[idx_xy(nx, ny)] == 0u) ? 1u : 0u;
    }

    /*
     * Tangential Z7* (+-60 deg) preference order by skin zone:
     * - Bow upper (x <= CX, v >= 0): guide incident stream up-forward (d=1, d=0, d=2)
     * - Bow lower (x <= CX, v <  0): guide incident stream down-forward (d=5, d=0, d=4)
     * - Stern (Full-Skin only): deflects wake-side impacts toward downstream (+x: d=0, d=1/5),
     *   which transfers net negative Fx (spurious thrust) onto the body!
     */
    for (d = 0u; d < 6u; ++d) {
        uint8_t chosen = FHP_OPP[d];
        uint8_t deflected = 0u;

        if ((in_mask & (1u << d)) == 0u) {
            continue;
        }

        if (zone == SKIN_BOW_UP) {
            static const uint8_t pref_bu[3] = { 1u, 0u, 2u };
            uint8_t k;
            for (k = 0u; k < 3u; ++k) {
                uint8_t cand = pref_bu[k];
                if (fluid_ok[cand] && ((out_mask & (1u << cand)) == 0u)) {
                    chosen = cand;
                    deflected = (cand != FHP_OPP[d]) ? 1u : 0u;
                    break;
                }
            }
        } else if (zone == SKIN_BOW_LO) {
            static const uint8_t pref_bl[3] = { 5u, 0u, 4u };
            uint8_t k;
            for (k = 0u; k < 3u; ++k) {
                uint8_t cand = pref_bl[k];
                if (fluid_ok[cand] && ((out_mask & (1u << cand)) == 0u)) {
                    chosen = cand;
                    deflected = (cand != FHP_OPP[d]) ? 1u : 0u;
                    break;
                }
            }
        } else if (zone == SKIN_STERN_UP) {
            static const uint8_t pref_su[3] = { 0u, 1u, 5u };
            uint8_t k;
            for (k = 0u; k < 3u; ++k) {
                uint8_t cand = pref_su[k];
                if (fluid_ok[cand] && ((out_mask & (1u << cand)) == 0u)) {
                    chosen = cand;
                    deflected = (cand != FHP_OPP[d]) ? 1u : 0u;
                    break;
                }
            }
        } else if (zone == SKIN_STERN_LO) {
            static const uint8_t pref_sl[3] = { 0u, 5u, 1u };
            uint8_t k;
            for (k = 0u; k < 3u; ++k) {
                uint8_t cand = pref_sl[k];
                if (fluid_ok[cand] && ((out_mask & (1u << cand)) == 0u)) {
                    chosen = cand;
                    deflected = (cand != FHP_OPP[d]) ? 1u : 0u;
                    break;
                }
            }
        }

        /* Fallback guarantees strict T0 conservation (never collide onto occupied bit) */
        if ((out_mask & (1u << chosen)) != 0u) {
            uint8_t k;
            uint8_t found = 0u;
            for (k = 0u; k < 6u; ++k) {
                if (fluid_ok[k] && ((out_mask & (1u << k)) == 0u)) {
                    chosen = k;
                    found = 1u;
                    break;
                }
            }
            if (!found) {
                for (k = 0u; k < 6u; ++k) {
                    if ((out_mask & (1u << k)) == 0u) {
                        chosen = k;
                        break;
                    }
                }
            }
            deflected = (chosen != FHP_OPP[d]) ? 1u : 0u;
        }

        out_mask |= (uint8_t)(1u << chosen);
        *fx_milli_acc += FHP_VX_MILLI[d] - FHP_VX_MILLI[chosen];
        *fy_milli_acc += FHP_VY_MILLI[d] - FHP_VY_MILLI[chosen];
        if (deflected) {
            (*deflect_acc)++;
        }
    }

    return out_mask;
}

void fhp_bow_step(FhpBowSystem *sys)
{
    uint8_t *src;
    uint8_t *dst;
    int32_t x;
    int32_t y;
    int32_t fx_milli = 0;
    int32_t fy_milli = 0;
    int32_t bow_up_imp = 0;
    int32_t bow_lo_imp = 0;
    uint32_t tick_deflects = 0u;
    uint32_t cur_particles = 0u;
    int32_t p_delta;

    if (!sys) {
        return;
    }

    src = (sys->active_buf == 0u) ? sys->buf_a : sys->buf_b;
    dst = (sys->active_buf == 0u) ? sys->buf_b : sys->buf_a;
    memset(dst, 0, FHP_NODES);

    /* 1. Bijective hexagonal streaming (periodic x, walls at y=0 and y=H-1) */
    for (y = 0; y < (int32_t)FHP_HEIGHT; ++y) {
        int32_t par = y & 1;
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            uint8_t state = (uint8_t)(src[idx_xy(x, y)] & 0x3Fu);
            uint8_t d;
            if (state == 0u) {
                continue;
            }
            for (d = 0u; d < 6u; ++d) {
                int32_t nx;
                int32_t ny;
                if ((state & (1u << d)) == 0u) {
                    continue;
                }
                nx = wrap_x(x + FHP_DX[par][d]);
                ny = y + FHP_DY[d];
                if (ny < 0 || ny >= (int32_t)FHP_HEIGHT) {
                    /* Vertical wall safety bounce-back */
                    dst[idx_xy(x, y)] |= (uint8_t)(1u << FHP_OPP[d]);
                } else {
                    dst[idx_xy(nx, ny)] |= (uint8_t)(1u << d);
                }
            }
        }
    }

    /* 2. Collision on fluid nodes + T0 skin permutation + deterministic modular pump */
    for (y = 0; y < (int32_t)FHP_HEIGHT; ++y) {
        for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
            uint32_t idx = idx_xy(x, y);
            uint8_t state = (uint8_t)(dst[idx] & 0x3Fu);
            if (state == 0u) {
                continue;
            }

            if (sys->solid[idx] != 0u) {
                uint8_t zone = sys->skin_zone[idx];
                if (zone != SKIN_NONE) {
                    uint8_t imp = FHP_POP6[state];
                    if (zone == SKIN_BOW_UP) {
                        bow_up_imp += (int32_t)imp;
                    } else if (zone == SKIN_BOW_LO) {
                        bow_lo_imp += (int32_t)imp;
                    }
                    dst[idx] = permute_skin_cell_t0(sys, x, y, state, zone,
                                                    &fx_milli, &fy_milli, &tick_deflects);
                } else {
                    /* Top/bottom channel no-slip walls: pure 180-degree bounce-back */
                    uint8_t out = 0u;
                    uint8_t d;
                    for (d = 0u; d < 6u; ++d) {
                        if ((state & (1u << d)) != 0u) {
                            out |= (uint8_t)(1u << FHP_OPP[d]);
                        }
                    }
                    dst[idx] = out;
                }
            } else {
                /* Fluid FHP-I collision (parity-alternated +-60 deg for symmetry) */
                uint8_t lut_sel = (uint8_t)(((uint32_t)x + (uint32_t)y + sys->tick) & 1u);
                uint8_t post = FHP_COLL_LUT[lut_sel][state];

                /* Deterministic modular longitudinal pressure pump (0 rng, delta == 0) */
                if (((((uint32_t)x * 17u) + ((uint32_t)y * 31u) + (sys->tick * 13u)) % 109u) == 0u) {
                    if (((post & 0x08u) != 0u) && ((post & 0x01u) == 0u)) {
                        post = (uint8_t)((post & ~0x08u) | 0x01u);
                    }
                }
                dst[idx] = post;
            }

            cur_particles += (uint32_t)FHP_POP6[dst[idx] & 0x3Fu];
        }
    }

    sys->active_buf ^= 1u;
    sys->tick++;
    sys->tick_fx_milli      = fx_milli;
    sys->tick_fy_milli      = fy_milli;
    sys->bow_impacts_upper  = bow_up_imp;
    sys->bow_impacts_lower  = bow_lo_imp;
    sys->tangential_deflections += tick_deflects;

    /* 3. Bow-only sensor injection into 3x108B balancer (strict delta_3G == 0) */
    if (sys->skin_mode != FHP_SKIN_CLASSIC_180 || sys->closed_loop_en != 0u) {
        shift_3grid_internal(&sys->ctrl, bow_up_imp - bow_lo_imp);
        luct_3grid_step(&sys->ctrl);
    }

    /* 4. Closed-loop attitude controller: mod-20 mean(F3 - F9), +-2u deadband, +-2 deg */
    {
        int32_t diff_f3_f9 = luct_3grid_comp_f3_f9(&sys->ctrl);
        sys->ctrl_f3_f9_accum += diff_f3_f9;
        sys->ctrl_window_cnt++;

        if (sys->ctrl_window_cnt >= FHP_CTRL_WINDOW_TICKS) {
            int32_t mean_q100 = (sys->ctrl_f3_f9_accum * 100) / (int32_t)FHP_CTRL_WINDOW_TICKS;
            sys->last_f3_f9_q100 = mean_q100;
            if (sys->closed_loop_en != 0u) {
                if (mean_q100 > (FHP_CTRL_DEADBAND * 100)) {
                    fhp_bow_set_angle_conservative(sys, sys->theta_deg - FHP_CTRL_STEP_DEG);
                } else if (mean_q100 < -(FHP_CTRL_DEADBAND * 100)) {
                    fhp_bow_set_angle_conservative(sys, sys->theta_deg + FHP_CTRL_STEP_DEG);
                }
            }
            sys->ctrl_f3_f9_accum = 0;
            sys->ctrl_window_cnt  = 0u;
        }
    }

    /* 5. Track strict T0 particle conservation ledger */
    p_delta = (int32_t)cur_particles - (int32_t)sys->initial_particles;
    if (p_delta < 0) {
        p_delta = -p_delta;
    }
    if (p_delta > sys->max_particle_delta) {
        sys->max_particle_delta = p_delta;
    }
}

/* =========================================================================
 * PURE-INTEGER POISEUILLE PARABOLIC R^2 * 10000 (ZERO FLOATING POINT)
 * ========================================================================= */

int32_t fhp_compute_poiseuille_r2_q10000(const int64_t row_vx_sum[FHP_HEIGHT],
                                         uint32_t sample_ticks)
{
    /*
     * Fit u(y) ~ A * p(y), where p(y) = y * (H - 1 - y) for interior rows y = 1..H-2.
     * Pure 64-bit integer least-squares: A_num = sum(u*p), A_den = sum(p*p).
     */
    int64_t u[FHP_HEIGHT];
    int64_t p[FHP_HEIGHT];
    int64_t sum_u = 0;
    int64_t sum_up = 0;
    int64_t sum_pp = 0;
    int64_t mean_u;
    int64_t ss_tot = 0;
    int64_t ss_res = 0;
    int32_t n = (int32_t)FHP_HEIGHT - 2;
    int32_t y;

    if (sample_ticks == 0u || n <= 0) {
        return 0;
    }

    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        /* Scale row mean velocity cleanly to avoid overflow in 64-bit squares */
        u[y] = row_vx_sum[y] / (int64_t)sample_ticks;
        p[y] = (int64_t)y * (int64_t)((int32_t)FHP_HEIGHT - 1 - y);
        sum_u  += u[y];
        sum_up += u[y] * p[y];
        sum_pp += p[y] * p[y];
    }

    if (sum_pp == 0) {
        return 0;
    }

    mean_u = sum_u / n;
    for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
        int64_t pred = (sum_up * p[y]) / sum_pp;
        int64_t err  = u[y] - pred;
        int64_t dev  = u[y] - mean_u;
        ss_res += err * err;
        ss_tot += dev * dev;
    }

    if (ss_tot <= 0) {
        return 0;
    }
    if (ss_res >= ss_tot) {
        return 0;
    }
    return (int32_t)(((ss_tot - ss_res) * 10000) / ss_tot);
}
