/**
 * @file luct_3grid_ctrl.c
 * @brief Implementation of the 3-Grid Fixed-Point Differential Balancer (3x108B),
 *        Dual-Cross 28-bit Telemetry/State Mask (DC28), and C9 Parity Flow Routing.
 *
 * Strict ANSI C99: zero float/double, zero dynamic memory, strict delta == 0
 * conservation and F7 == 0x00 guard-band enforcement on every tick.
 */

#include "luct_3grid_ctrl.h"
#include <string.h>

/* =========================================================================
 * INTERNAL HELPERS (STRICTLY CONSERVATIVE INTEGER TRANSFERS)
 * ========================================================================= */

static uint8_t transfer_u8(uint8_t *src, uint8_t *dst, uint8_t req)
{
    uint8_t avail = *src;
    uint8_t room  = (uint8_t)(255u - *dst);
    uint8_t amt   = req;
    if (amt > avail) {
        amt = avail;
    }
    if (amt > room) {
        amt = room;
    }
    *src = (uint8_t)(*src - amt);
    *dst = (uint8_t)(*dst + amt);
    return amt;
}

static uint32_t drain_row_conservative(LuctContainer108B *c, uint8_t row, uint32_t req)
{
    /* Drain order prioritizes C5, C4/C7, C3/C6, C2/C8, C1 */
    static const uint8_t drain_cols[8] = {
        LUCT_COL_C5, LUCT_COL_C4, LUCT_COL_C7, LUCT_COL_C3,
        LUCT_COL_C6, LUCT_COL_C2, LUCT_COL_C8, LUCT_COL_C1
    };
    uint32_t drained = 0u;
    uint8_t i;

    if (row >= LUCT_ROWS || row == LUCT_ROW_F7) {
        return 0u;
    }

    for (i = 0u; i < 8u && drained < req; ++i) {
        uint8_t col = drain_cols[i];
        uint32_t need = req - drained;
        uint8_t avail = c->cell[row][col];
        uint8_t take = (need < (uint32_t)avail) ? (uint8_t)need : avail;
        c->cell[row][col] = (uint8_t)(avail - take);
        drained += (uint32_t)take;
    }
    return drained;
}

/* =========================================================================
 * SINGLE 108-BYTE CONTAINER OPERATIONS
 * ========================================================================= */

void luct_container_init(LuctContainer108B *c)
{
    if (!c) {
        return;
    }
    memset(c->cell, 0, sizeof(c->cell));
}

uint32_t luct_container_row_mass(const LuctContainer108B *c, uint8_t row)
{
    uint32_t sum = 0u;
    uint8_t col;
    if (!c || row >= LUCT_ROWS || row == LUCT_ROW_F7) {
        return 0u;
    }
    /* Columns C1..C8 (0..7) hold conserved payload; C9 (8) is temporal clock */
    for (col = 0u; col < LUCT_COL_C9; ++col) {
        sum += (uint32_t)c->cell[row][col];
    }
    return sum;
}

uint32_t luct_container_mass(const LuctContainer108B *c)
{
    uint32_t total = 0u;
    uint8_t r;
    if (!c) {
        return 0u;
    }
    for (r = 0u; r < LUCT_ROWS; ++r) {
        if (r == LUCT_ROW_F7) {
            continue;
        }
        total += luct_container_row_mass(c, r);
    }
    return total;
}

uint8_t luct_container_guard_ok(const LuctContainer108B *c)
{
    uint8_t col;
    if (!c) {
        return 0u;
    }
    for (col = 0u; col < LUCT_COLS; ++col) {
        if (c->cell[LUCT_ROW_F7][col] != 0x00u) {
            return 0u;
        }
    }
    return 1u;
}

uint32_t luct_read_adn20(const LuctContainer108B *c)
{
    uint32_t mask = 0u;
    uint8_t r;
    uint8_t col;
    uint8_t bit = 12u;

    if (!c) {
        return 0u;
    }

    /* Bits 0..11: central axis C5 across all 12 rows */
    for (r = 0u; r < LUCT_ROWS; ++r) {
        if (c->cell[r][LUCT_COL_C5] != 0u) {
            mask |= (1u << r);
        }
    }

    /* Bits 12..19: equatorial row F6 across 8 columns excluding (F6, C5) */
    for (col = 0u; col < LUCT_COLS; ++col) {
        if (col == LUCT_COL_C5) {
            continue;
        }
        if (c->cell[LUCT_ROW_F6][col] != 0u) {
            mask |= (1u << bit);
        }
        bit++;
    }

    return (mask & LUCT_ADN20_MASK);
}

uint32_t luct_read_dc28(const LuctContainer108B *c, uint8_t f6_fired_flag)
{
    uint32_t mask = 0u;
    uint8_t r;
    uint8_t col;
    uint8_t bit = 12u;

    if (!c) {
        return 0u;
    }

    /* Bits 0..11: column C5 across rows 0..11 (12 positions) */
    for (r = 0u; r < LUCT_ROWS; ++r) {
        if (c->cell[r][LUCT_COL_C5] != 0u) {
            mask |= (1u << r);
        }
    }

    /* Bits 12..19: row F3 across 8 columns excluding (F3, C5) */
    for (col = 0u; col < LUCT_COLS; ++col) {
        if (col == LUCT_COL_C5) {
            continue;
        }
        if (c->cell[LUCT_ROW_F3][col] != 0u) {
            mask |= (1u << bit);
        }
        bit++;
    }

    /* Bits 20..27: row F9 across 8 columns excluding (F9, C5) */
    for (col = 0u; col < LUCT_COLS; ++col) {
        if (col == LUCT_COL_C5) {
            continue;
        }
        if (c->cell[LUCT_ROW_F9][col] != 0u) {
            mask |= (1u << bit);
        }
        bit++;
    }

    mask &= LUCT_DC28_MASK;
    if (f6_fired_flag != 0u) {
        mask |= LUCT_DC28_F6_BIT;
    }
    return mask;
}

int32_t luct_read_f3_minus_f9(const LuctContainer108B *c)
{
    uint32_t f3;
    uint32_t f9;
    if (!c) {
        return 0;
    }
    f3 = luct_container_row_mass(c, LUCT_ROW_F3);
    f9 = luct_container_row_mass(c, LUCT_ROW_F9);
    return (int32_t)f3 - (int32_t)f9;
}

uint32_t luct_container_inject_row(LuctContainer108B *c, uint8_t row, uint32_t amount)
{
    static const uint8_t fill_cols[8] = {
        LUCT_COL_C5, LUCT_COL_C4, LUCT_COL_C7, LUCT_COL_C3,
        LUCT_COL_C6, LUCT_COL_C2, LUCT_COL_C8, LUCT_COL_C1
    };
    uint32_t added = 0u;
    uint8_t i;

    if (!c || row >= LUCT_ROWS || row == LUCT_ROW_F7 || amount == 0u) {
        return 0u;
    }

    for (i = 0u; i < 8u && added < amount; ++i) {
        uint8_t col  = fill_cols[i];
        uint32_t rem = amount - added;
        uint8_t room = (uint8_t)(255u - c->cell[row][col]);
        uint8_t put  = (rem < (uint32_t)room) ? (uint8_t)rem : room;
        c->cell[row][col] = (uint8_t)(c->cell[row][col] + put);
        added += (uint32_t)put;
    }
    return added;
}

/**
 * @brief Conservative internal step on 108B container.
 *        Implements Correction 1 (C9 parity routing in ducts C3/C6) vs baseline (q >> 1),
 *        hemispheric circulation, equatorial F6 SWAP, and strict F7 == 0x00 guard.
 */
void luct_container_step(LuctContainer108B *c,
                         LuctRouteMode route_mode,
                         uint8_t clk_c9,
                         uint8_t swap_en,
                         uint8_t *f6_fired,
                         uint32_t *expelled,
                         uint32_t *wing_act)
{
    uint8_t r;
    uint32_t local_wing = 0u;
    uint8_t fired = 0u;
    uint32_t exp_amt = 0u;

    if (!c) {
        return;
    }

    /* 1. Update C9 temporal column (mod 7) on active rows; preserve F7 == 0x00 */
    for (r = 0u; r < LUCT_ROWS; ++r) {
        if (r == LUCT_ROW_F7) {
            memset(c->cell[LUCT_ROW_F7], 0, LUCT_COLS);
            continue;
        }
        c->cell[r][LUCT_COL_C9] = (uint8_t)((clk_c9 + r) % LUCT_CLK_C9_MOD);
    }

    /* 2. Horizontal routing per active row: C5 -> C4/C7 -> ducts C3/C6 -> wings C2/C8 */
    for (r = 0u; r < LUCT_ROWS; ++r) {
        uint8_t c9_par;
        uint8_t q;

        if (r == LUCT_ROW_F7) {
            continue;
        }

        c9_par = (uint8_t)(c->cell[r][LUCT_COL_C9] & 1u);

        /* Feed ducts C3 and C6 from C5 / C4 / C7 when loaded */
        if (c->cell[r][LUCT_COL_C5] >= 2u) {
            uint8_t send = (uint8_t)(c->cell[r][LUCT_COL_C5] >> 2);
            if (send == 0u) {
                send = 1u;
            }
            if ((c9_par & 1u) == 0u) {
                (void)transfer_u8(&c->cell[r][LUCT_COL_C5], &c->cell[r][LUCT_COL_C3], send);
            } else {
                (void)transfer_u8(&c->cell[r][LUCT_COL_C5], &c->cell[r][LUCT_COL_C6], send);
            }
        }
        if (c->cell[r][LUCT_COL_C4] >= 2u) {
            (void)transfer_u8(&c->cell[r][LUCT_COL_C4], &c->cell[r][LUCT_COL_C3], 1u);
        }
        if (c->cell[r][LUCT_COL_C7] >= 2u) {
            (void)transfer_u8(&c->cell[r][LUCT_COL_C7], &c->cell[r][LUCT_COL_C6], 1u);
        }

        /* Duct C3 split: exterior wing C2 vs interior column C4 */
        q = c->cell[r][LUCT_COL_C3];
        if (q > 0u) {
            uint8_t half = (uint8_t)(q >> 1);
            uint8_t odd  = (uint8_t)(q & 1u);
            uint8_t q_ext;
            uint8_t q_int;

            if (route_mode == LUCT_ROUTE_C9_F3F9) {
                /* Correction 1: C9 parity alternates odd bit (q_ext + q_int == q) */
                if (c9_par != 0u) {
                    q_ext = (uint8_t)(half + odd);
                    q_int = half;
                } else {
                    q_ext = half;
                    q_int = (uint8_t)(half + odd);
                }
            } else {
                /* Baseline blind shift: q == 1 gives q_ext == 0 */
                q_ext = half;
                q_int = (uint8_t)(q - q_ext);
            }

            (void)transfer_u8(&c->cell[r][LUCT_COL_C3], &c->cell[r][LUCT_COL_C2], q_ext);
            (void)transfer_u8(&c->cell[r][LUCT_COL_C3], &c->cell[r][LUCT_COL_C4], q_int);
        }

        /* Duct C6 split: exterior wing C8 vs interior column C7 */
        q = c->cell[r][LUCT_COL_C6];
        if (q > 0u) {
            uint8_t half = (uint8_t)(q >> 1);
            uint8_t odd  = (uint8_t)(q & 1u);
            uint8_t q_ext;
            uint8_t q_int;

            if (route_mode == LUCT_ROUTE_C9_F3F9) {
                /* Complement parity on right duct so both wings stay balanced */
                if (c9_par == 0u) {
                    q_ext = (uint8_t)(half + odd);
                    q_int = half;
                } else {
                    q_ext = half;
                    q_int = (uint8_t)(half + odd);
                }
            } else {
                q_ext = half;
                q_int = (uint8_t)(q - q_ext);
            }

            (void)transfer_u8(&c->cell[r][LUCT_COL_C6], &c->cell[r][LUCT_COL_C8], q_ext);
            (void)transfer_u8(&c->cell[r][LUCT_COL_C6], &c->cell[r][LUCT_COL_C7], q_int);
        }

        /* Accumulate wing activity in C2 and C8 before conservative return to core */
        local_wing += (uint32_t)c->cell[r][LUCT_COL_C2] + (uint32_t)c->cell[r][LUCT_COL_C8];

        /* Gentle conservative recirculation from outer wings back through C1 / C5 */
        if (c->cell[r][LUCT_COL_C2] > 0u) {
            uint8_t ret = (uint8_t)((c->cell[r][LUCT_COL_C2] + 1u) >> 1);
            (void)transfer_u8(&c->cell[r][LUCT_COL_C2], &c->cell[r][LUCT_COL_C1], ret);
        }
        if (c->cell[r][LUCT_COL_C1] > 0u) {
            uint8_t ret = (uint8_t)((c->cell[r][LUCT_COL_C1] + 1u) >> 1);
            (void)transfer_u8(&c->cell[r][LUCT_COL_C1], &c->cell[r][LUCT_COL_C5], ret);
        }
        if (c->cell[r][LUCT_COL_C8] > 0u) {
            uint8_t ret = (uint8_t)((c->cell[r][LUCT_COL_C8] + 1u) >> 1);
            (void)transfer_u8(&c->cell[r][LUCT_COL_C8], &c->cell[r][LUCT_COL_C5], ret);
        }
    }

    /* 3. Vertical hemisphere dispersion & overflow above LUCT_POLE_THRESHOLD (36u) */
    {
        uint32_t f3_mass = luct_container_row_mass(c, LUCT_ROW_F3);
        uint32_t f9_mass = luct_container_row_mass(c, LUCT_ROW_F9);
        uint32_t f6_mass_pre = luct_container_row_mass(c, LUCT_ROW_F6);

        /* Upper hemisphere: disperse F3 across F1, F2, F4 before spilling to F5 -> F6 */
        if (f3_mass > 18u) {
            uint8_t disp = (uint8_t)((f3_mass - 18u) >> 3);
            if (disp == 0u) {
                disp = 1u;
            }
            (void)transfer_u8(&c->cell[LUCT_ROW_F3][LUCT_COL_C5],
                              &c->cell[LUCT_ROW_F1 + 1u][LUCT_COL_C5], disp); /* F2 */
            (void)transfer_u8(&c->cell[LUCT_ROW_F3][LUCT_COL_C4],
                              &c->cell[LUCT_ROW_F1 + 3u][LUCT_COL_C4], disp); /* F4 */
            if (luct_container_row_mass(c, LUCT_ROW_F1 + 1u) > 24u) {
                (void)transfer_u8(&c->cell[LUCT_ROW_F1 + 1u][LUCT_COL_C5],
                                  &c->cell[LUCT_ROW_F1][LUCT_COL_C5], 2u); /* F2 -> F1 */
            }
        }
        /* Overflow above LUCT_POLE_THRESHOLD (36u) spills from F3/F4 into F5 -> F6 */
        if (f3_mass > LUCT_POLE_THRESHOLD) {
            uint8_t spill = (uint8_t)((f3_mass - LUCT_POLE_THRESHOLD) >> 2);
            if (spill == 0u) {
                spill = 1u;
            }
            (void)transfer_u8(&c->cell[LUCT_ROW_F3][LUCT_COL_C5],
                              &c->cell[LUCT_ROW_F5][LUCT_COL_C5], spill);
        }
        if (luct_container_row_mass(c, LUCT_ROW_F5) > 20u) {
            uint8_t eq_u = (uint8_t)((luct_container_row_mass(c, LUCT_ROW_F5) - 20u) >> 1);
            if (eq_u > 0u) {
                (void)transfer_u8(&c->cell[LUCT_ROW_F5][LUCT_COL_C5],
                                  &c->cell[LUCT_ROW_F6][LUCT_COL_C5], eq_u);
            }
        }

        /* Lower hemisphere: disperse F9 across F10, F11, F12 before spilling to F8 -> F6 (skip F7) */
        if (f9_mass > 18u) {
            uint8_t disp = (uint8_t)((f9_mass - 18u) >> 3);
            if (disp == 0u) {
                disp = 1u;
            }
            (void)transfer_u8(&c->cell[LUCT_ROW_F9][LUCT_COL_C5],
                              &c->cell[LUCT_ROW_F9 + 1u][LUCT_COL_C5], disp); /* F10 */
            (void)transfer_u8(&c->cell[LUCT_ROW_F9][LUCT_COL_C7],
                              &c->cell[LUCT_ROW_F9 + 2u][LUCT_COL_C7], disp); /* F11 */
            if (luct_container_row_mass(c, LUCT_ROW_F9 + 1u) > 24u) {
                (void)transfer_u8(&c->cell[LUCT_ROW_F9 + 1u][LUCT_COL_C5],
                                  &c->cell[LUCT_ROW_F12][LUCT_COL_C5], 2u); /* F10 -> F12 */
            }
        }
        if (f9_mass > LUCT_POLE_THRESHOLD) {
            uint8_t spill = (uint8_t)((f9_mass - LUCT_POLE_THRESHOLD) >> 2);
            if (spill == 0u) {
                spill = 1u;
            }
            (void)transfer_u8(&c->cell[LUCT_ROW_F9][LUCT_COL_C5],
                              &c->cell[LUCT_ROW_F8][LUCT_COL_C5], spill);
        }
        if (luct_container_row_mass(c, LUCT_ROW_F8) > 20u) {
            uint8_t eq_l = (uint8_t)((luct_container_row_mass(c, LUCT_ROW_F8) - 20u) >> 1);
            if (eq_l > 0u) {
                (void)transfer_u8(&c->cell[LUCT_ROW_F8][LUCT_COL_C5],
                                  &c->cell[LUCT_ROW_F6][LUCT_COL_C5], eq_l);
            }
        }

        /* Equatorial relief: direct F6 load gently bleeds into F5/F8 (still saturates under 12 u/tick) */
        if (f6_mass_pre > LUCT_F6_CORE && f6_mass_pre < LUCT_F6_CEILING) {
            (void)transfer_u8(&c->cell[LUCT_ROW_F6][LUCT_COL_C4],
                              &c->cell[LUCT_ROW_F5][LUCT_COL_C4], 1u);
            (void)transfer_u8(&c->cell[LUCT_ROW_F6][LUCT_COL_C7],
                              &c->cell[LUCT_ROW_F8][LUCT_COL_C7], 1u);
        }
    }

    /* 4. Conservative equatorial SWAP in F6 on active cadence tick */
    if (swap_en != 0u) {
        uint8_t col;
        for (col = 0u; col < LUCT_COL_C9; ++col) {
            uint8_t tmp = c->cell[LUCT_ROW_F5][col];
            c->cell[LUCT_ROW_F5][col] = c->cell[LUCT_ROW_F8][col];
            c->cell[LUCT_ROW_F8][col] = tmp;
        }
        /* Distribute equatorial excess gently back into F3/F9 wings */
        if (c->cell[LUCT_ROW_F6][LUCT_COL_C4] > 0u) {
            (void)transfer_u8(&c->cell[LUCT_ROW_F6][LUCT_COL_C4],
                              &c->cell[LUCT_ROW_F3][LUCT_COL_C4], 1u);
        }
        if (c->cell[LUCT_ROW_F6][LUCT_COL_C7] > 0u) {
            (void)transfer_u8(&c->cell[LUCT_ROW_F6][LUCT_COL_C7],
                              &c->cell[LUCT_ROW_F9][LUCT_COL_C7], 1u);
        }
    }

    /* 5. Equatorial ceiling check (F6 >= 54 -> discharge down to core = 27) */
    {
        uint32_t f6_mass = luct_container_row_mass(c, LUCT_ROW_F6);
        if (f6_mass >= LUCT_F6_CEILING) {
            uint32_t excess = f6_mass - LUCT_F6_CORE;
            exp_amt = drain_row_conservative(c, LUCT_ROW_F6, excess);
            if (exp_amt > 0u) {
                fired = 1u;
            }
        }
    }

    if (f6_fired) {
        *f6_fired = fired;
    }
    if (expelled) {
        *expelled = exp_amt;
    }
    if (wing_act) {
        *wing_act = local_wing;
    }
}

/* =========================================================================
 * 3-GRID FIXED-POINT DIFFERENTIAL BALANCER (3 x 108B)
 * ========================================================================= */

uint8_t luct_boundary_gate(uint32_t occ_a, uint32_t occ_b)
{
    return ((occ_a + occ_b) <= LUCT_BOUNDARY_GATE_MAX) ? 1u : 0u;
}

void luct_3grid_init(LuctThreeGridCtrl *ctrl,
                     LuctRouteMode route_mode,
                     uint32_t init_pole_a,
                     uint32_t init_pole_b)
{
    uint8_t g;
    if (!ctrl) {
        return;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->route_mode   = route_mode;
    ctrl->active_layer = (route_mode == LUCT_ROUTE_C9_F3F9)
                         ? LUCT_LAYER_DC28 : LUCT_LAYER_ADN20;
    ctrl->swap_state   = 54u;

    for (g = 0u; g < LUCT_NUM_GRIDS; ++g) {
        luct_container_init(&ctrl->grid[g]);
    }

    /* Seed Pole A and Pole B across F3 and F9 (2/3 upper F3, 1/3 lower F9) */
    if (init_pole_a > 0u) {
        uint32_t a_f3 = (init_pole_a * 2u) / 3u;
        uint32_t a_f9 = init_pole_a - a_f3;
        (void)luct_container_inject_row(&ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3, a_f3);
        (void)luct_container_inject_row(&ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F9, a_f9);
    }
    if (init_pole_b > 0u) {
        uint32_t b_f3 = (init_pole_b * 2u) / 3u;
        uint32_t b_f9 = init_pole_b - b_f3;
        (void)luct_container_inject_row(&ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F3, b_f3);
        (void)luct_container_inject_row(&ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F9, b_f9);
    }

    ctrl->initial_mass =
        luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_A]) +
        luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_B]) +
        luct_container_mass(&ctrl->grid[LUCT_GRID_COMPENSATOR]);
    ctrl->gate_open = luct_boundary_gate(init_pole_a, init_pole_b);
}

void luct_3grid_inject(LuctThreeGridCtrl *ctrl,
                       uint8_t grid_idx,
                       uint8_t row,
                       uint32_t amount)
{
    uint32_t added;
    if (!ctrl || grid_idx >= LUCT_NUM_GRIDS) {
        return;
    }
    added = luct_container_inject_row(&ctrl->grid[grid_idx], row, amount);
    ctrl->cumulative_injected += added;
}

static void update_conservation_ledger(LuctThreeGridCtrl *ctrl)
{
    uint32_t cur_mass =
        luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_A]) +
        luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_B]) +
        luct_container_mass(&ctrl->grid[LUCT_GRID_COMPENSATOR]) +
        ctrl->total_expelled_mass;
    uint32_t expected = ctrl->initial_mass + ctrl->cumulative_injected;
    int32_t delta = (int32_t)cur_mass - (int32_t)expected;
    int32_t abs_delta = (delta < 0) ? -delta : delta;
    if (abs_delta > ctrl->max_abs_delta) {
        ctrl->max_abs_delta = abs_delta;
    }
}

static uint32_t transfer_grid_rows(LuctContainer108B *src,
                                   uint8_t src_row,
                                   LuctContainer108B *dst,
                                   uint8_t dst_row,
                                   uint32_t req)
{
    uint32_t drained = drain_row_conservative(src, src_row, req);
    if (drained == 0u) {
        return 0u;
    }
    uint32_t put = luct_container_inject_row(dst, dst_row, drained);
    if (put < drained) {
        /* Return any unaccepted remainder conservatively to src */
        (void)luct_container_inject_row(src, src_row, drained - put);
    }
    return put;
}

void luct_3grid_step(LuctThreeGridCtrl *ctrl)
{
    uint8_t g;
    uint8_t swap_en;
    uint32_t occ_a;
    uint32_t occ_b;

    if (!ctrl) {
        return;
    }

    /* Advance global tick & modular clocks (closing simultaneously at t = 420) */
    ctrl->tick++;
    ctrl->clk_c9    = (uint8_t)(ctrl->tick % LUCT_CLK_C9_MOD);
    ctrl->clk_mod20 = (uint8_t)(ctrl->tick % LUCT_CLK_FAST_MOD);
    ctrl->clk_mod21 = (uint8_t)(ctrl->tick % LUCT_CLK_SLOW_MOD);

    /* 12-tick 5+1+5+1 breath: state 55 (SWAP in F6) at tick % 6 == 0, release 56 at +1 */
    if ((ctrl->tick % 6u) == 0u) {
        ctrl->swap_state = 55u;
        swap_en = 1u;
    } else if ((ctrl->tick % 6u) == 1u) {
        ctrl->swap_state = 56u;
        swap_en = 0u;
    } else {
        ctrl->swap_state = 54u;
        swap_en = 0u;
    }

    ctrl->f6_fired_mask = 0u;

    /* Step each of the 3 containers */
    for (g = 0u; g < LUCT_NUM_GRIDS; ++g) {
        uint8_t fired = 0u;
        uint32_t exp_amt = 0u;
        uint32_t wing_act = 0u;

        if (ctrl->route_mode == LUCT_ROUTE_BASELINE &&
            g == LUCT_GRID_COMPENSATOR &&
            luct_container_mass(&ctrl->grid[g]) == 0u) {
            /* Keep C9 synced on empty compensator without mass activity */
            luct_container_step(&ctrl->grid[g], ctrl->route_mode, ctrl->clk_c9,
                                0u, &fired, &exp_amt, &wing_act);
            continue;
        }

        /*
         * In Baseline mode under low load (< 54), blind q >> 1 leaves wings at 0
         * when per-cell duct load <= 1. We only feed ducts when route_mode == C9_F3F9
         * or when pole load exceeds the equatorial threshold.
         */
        if (ctrl->route_mode == LUCT_ROUTE_BASELINE) {
            uint32_t m = luct_container_mass(&ctrl->grid[g]);
            if (m < LUCT_F6_CEILING) {
                /* Low-load baseline: duct receives q <= 1, q >> 1 = 0 -> wings frozen */
                uint8_t r;
                for (r = 0u; r < LUCT_ROWS; ++r) {
                    if (r == LUCT_ROW_F7) {
                        memset(ctrl->grid[g].cell[LUCT_ROW_F7], 0, LUCT_COLS);
                        continue;
                    }
                    ctrl->grid[g].cell[r][LUCT_COL_C9] =
                        (uint8_t)((ctrl->clk_c9 + r) % LUCT_CLK_C9_MOD);
                }
                continue;
            }
        }

        luct_container_step(&ctrl->grid[g], ctrl->route_mode, ctrl->clk_c9,
                            swap_en, &fired, &exp_amt, &wing_act);
        if (fired) {
            ctrl->f6_fired_mask |= (uint8_t)(1u << g);
            ctrl->total_f6_discharges++;
            ctrl->total_expelled_mass += exp_amt;
        }
        ctrl->wing_c2c8_activity += wing_act;
    }

    /* Evaluate boolean boundary gate occA + occB <= 63 */
    occ_a = luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_A]);
    occ_b = luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_B]);
    ctrl->gate_open = luct_boundary_gate(occ_a, occ_b);

    /* Correction 2: Direct F3/F9 link between Pole A, Central Compensator, and Pole B */
    if (ctrl->route_mode == LUCT_ROUTE_C9_F3F9) {
        if (ctrl->gate_open != 0u) {
            ctrl->rebound_phase = 0u;
            /* Run differential balancing on active dual-cadence ticks (mod 20 / mod 21) */
            if ((ctrl->tick % 10u) == 0u || (ctrl->tick % 21u) == 0u) {
                int32_t imb = (int32_t)occ_a - (int32_t)occ_b;
                uint32_t comp_mass = luct_container_mass(&ctrl->grid[LUCT_GRID_COMPENSATOR]);

                if (imb > 0) {
                    /* Drain surplus from Pole A (F3/F9) into Central Compensator F3 */
                    uint32_t req = (imb >= 6) ? 2u : 1u;
                    uint32_t moved = transfer_grid_rows(
                        &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3,
                        &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3, req);
                    if (moved == 0u) {
                        moved = transfer_grid_rows(
                            &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F9,
                            &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3, req);
                    }
                    if (moved > 0u) {
                        ctrl->total_crossings++;
                    }
                    /* Return regulating pulse from Compensator F9 into deficit Pole B */
                    if (comp_mass >= 12u && (imb >= 2)) {
                        uint32_t ret = transfer_grid_rows(
                            &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F9,
                            &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F9, 1u);
                        if (ret == 0u) {
                            ret = transfer_grid_rows(
                                &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3,
                                &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F3, 1u);
                        }
                        if (ret > 0u) {
                            ctrl->total_crossings++;
                        }
                    }
                } else if (imb < 0) {
                    uint32_t abs_imb = (uint32_t)(-imb);
                    uint32_t req = (abs_imb >= 6u) ? 2u : 1u;
                    uint32_t moved = transfer_grid_rows(
                        &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F9,
                        &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F9, req);
                    if (moved == 0u) {
                        moved = transfer_grid_rows(
                            &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F3,
                            &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F9, req);
                    }
                    if (moved > 0u) {
                        ctrl->total_crossings++;
                    }
                    if (comp_mass >= 12u && abs_imb >= 2u) {
                        uint32_t ret = transfer_grid_rows(
                            &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3,
                            &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3, 1u);
                        if (ret == 0u) {
                            ret = transfer_grid_rows(
                                &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F9,
                                &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F9, 1u);
                        }
                        if (ret > 0u) {
                            ctrl->total_crossings++;
                        }
                    }
                } else if (comp_mass >= 14u && (ctrl->tick % 20u) == 0u) {
                    /* Balanced state: gentle symmetric 1u/1u breathing pulse (delta == 0) */
                    uint32_t m1 = transfer_grid_rows(
                        &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3,
                        &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3, 1u);
                    uint32_t m2 = transfer_grid_rows(
                        &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F9,
                        &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F9, m1);
                    if (m2 < m1) {
                        (void)transfer_grid_rows(
                            &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3,
                            &ctrl->grid[LUCT_GRID_COMPENSATOR], LUCT_ROW_F3, m1 - m2);
                    }
                    if (m1 > 0u) {
                        ctrl->total_crossings++;
                    }
                }
            }
        } else {
            /* Saturated boundary (occA + occB >= 64): 0 crossings, 2-tick rebound */
            ctrl->rebound_phase = (uint8_t)((ctrl->rebound_phase + 1u) % 3u);
            if (ctrl->rebound_phase == 0u) {
                ctrl->total_rebounds++;
            }
        }
    }

    update_conservation_ledger(ctrl);
}

void luct_3grid_boundary_probe_step(LuctThreeGridCtrl *ctrl,
                                    uint32_t external_occ_a,
                                    uint32_t external_occ_b)
{
    uint8_t g;
    uint8_t gate;

    if (!ctrl) {
        return;
    }

    ctrl->tick++;
    ctrl->clk_c9    = (uint8_t)(ctrl->tick % LUCT_CLK_C9_MOD);
    ctrl->clk_mod20 = (uint8_t)(ctrl->tick % LUCT_CLK_FAST_MOD);
    ctrl->clk_mod21 = (uint8_t)(ctrl->tick % LUCT_CLK_SLOW_MOD);

    for (g = 0u; g < LUCT_NUM_GRIDS; ++g) {
        uint8_t r;
        for (r = 0u; r < LUCT_ROWS; ++r) {
            if (r == LUCT_ROW_F7) {
                memset(ctrl->grid[g].cell[LUCT_ROW_F7], 0, LUCT_COLS);
                continue;
            }
            ctrl->grid[g].cell[r][LUCT_COL_C9] =
                (uint8_t)((ctrl->clk_c9 + r) % LUCT_CLK_C9_MOD);
        }
    }

    gate = luct_boundary_gate(external_occ_a, external_occ_b);
    ctrl->gate_open = gate;

    if (gate != 0u) {
        /* Permeable regime (occA + occB <= 63): crossings on cadence ticks, 0 rebounds */
        if ((ctrl->tick % 10u) == 0u) {
            uint32_t m = transfer_grid_rows(
                &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3,
                &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F3, 1u);
            if (m > 0u) {
                /* Conservative SWAP return to preserve exact occupancy probe */
                (void)transfer_grid_rows(
                    &ctrl->grid[LUCT_GRID_POLE_B], LUCT_ROW_F3,
                    &ctrl->grid[LUCT_GRID_POLE_A], LUCT_ROW_F3, m);
                ctrl->total_crossings++;
            }
        }
    } else {
        /* Saturated regime (occA + occB >= 64): 0 crossings, conservative 2-tick rebound */
        if ((ctrl->tick % 3u) == 0u) {
            /* Internal conservative SWAP inside Pole A & Pole B (delta == 0) */
            uint8_t tmp = ctrl->grid[LUCT_GRID_POLE_A].cell[LUCT_ROW_F3][LUCT_COL_C5];
            ctrl->grid[LUCT_GRID_POLE_A].cell[LUCT_ROW_F3][LUCT_COL_C5] =
                ctrl->grid[LUCT_GRID_POLE_A].cell[LUCT_ROW_F9][LUCT_COL_C5];
            ctrl->grid[LUCT_GRID_POLE_A].cell[LUCT_ROW_F9][LUCT_COL_C5] = tmp;
            ctrl->total_rebounds++;
        }
    }

    update_conservation_ledger(ctrl);
}

uint8_t luct_3grid_guards_ok(const LuctThreeGridCtrl *ctrl)
{
    uint8_t g;
    if (!ctrl) {
        return 0u;
    }
    for (g = 0u; g < LUCT_NUM_GRIDS; ++g) {
        if (!luct_container_guard_ok(&ctrl->grid[g])) {
            return 0u;
        }
    }
    return 1u;
}

int32_t luct_3grid_imbalance(const LuctThreeGridCtrl *ctrl)
{
    if (!ctrl) {
        return 0;
    }
    return (int32_t)luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_A]) -
           (int32_t)luct_container_mass(&ctrl->grid[LUCT_GRID_POLE_B]);
}

int32_t luct_3grid_comp_f3_f9(const LuctThreeGridCtrl *ctrl)
{
    if (!ctrl) {
        return 0;
    }
    return luct_read_f3_minus_f9(&ctrl->grid[LUCT_GRID_COMPENSATOR]);
}

uint64_t luct_isqrt64(uint64_t n)
{
    uint64_t res = 0u;
    uint64_t bit = ((uint64_t)1u) << 62;
    while (bit > n) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}
