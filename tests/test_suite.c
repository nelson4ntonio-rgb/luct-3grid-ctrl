/**
 * @file test_suite.c
 * @brief Automated verification suite (Tests 1 through 5) for the 3-Grid
 *        Fixed-Point Differential Balancer (3x108B), DC28, C9 Parity,
 *        FHP-I Bow-Only Gate, and Closed-Loop Integer Attitude Controller.
 *
 * Strict ANSI C99: zero float/double, zero malloc, assert-verified invariants.
 * Optionally emits CSV telemetry files into ./data/ when run with --export-csv.
 */

#include "luct_3grid_ctrl.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Static state tracker for unique 32-bit telemetry masks (zero malloc) */
#define MAX_TRACKED_STATES 2048u

typedef struct {
    uint32_t values[MAX_TRACKED_STATES];
    uint32_t count;
} StateSet;

static void state_set_reset(StateSet *s)
{
    s->count = 0u;
}

static void state_set_add(StateSet *s, uint32_t val)
{
    uint32_t i;
    for (i = 0u; i < s->count; ++i) {
        if (s->values[i] == val) {
            return;
        }
    }
    if (s->count < MAX_TRACKED_STATES) {
        s->values[s->count++] = val;
    }
}

/* Fixed-point signed integer printer: prints val / scale with exact digits */
static void print_fixed(FILE *fp, int32_t val, int32_t scale, int digits)
{
    int32_t abs_v;
    int32_t whole;
    int32_t frac;
    if (val < 0) {
        fputc('-', fp);
        abs_v = -val;
    } else {
        abs_v = val;
    }
    whole = abs_v / scale;
    frac  = abs_v % scale;
    fprintf(fp, "%ld.%0*ld", (long)whole, digits, (long)frac);
}

/* =========================================================================
 * TEST 1 — BOUNDARY VALVE (occA + occB <= 63 vs >= 64) & 480u INJECTION
 * ========================================================================= */

static void run_test1_boundary_and_injection(int export_csv)
{
    static const uint32_t occ_pairs[4][2] = {
        { 20u, 43u }, /* sum = 63 -> gate = 1 (permeable) */
        { 21u, 42u }, /* sum = 63 -> gate = 1 (permeable) */
        { 32u, 32u }, /* sum = 64 -> gate = 0 (saturated) */
        { 40u, 30u }  /* sum = 70 -> gate = 0 (saturated) */
    };
    LuctThreeGridCtrl ctrl;
    LuctThreeGridCtrl inj_f6;
    LuctThreeGridCtrl inj_dc28;
    StateSet adn_f6;
    StateSet dc_dc28;
    uint32_t i;
    uint32_t t;
    FILE *fp = NULL;

    printf("\n=== TEST 1: Boundary Valve (63 vs >=64) & 480u Injection (420 ticks) ===\n");
    assert(sizeof(LuctContainer108B) == 108u);

    if (export_csv) {
        fp = fopen("data/test1_boundary_injection.csv", "w");
        if (fp) {
            fprintf(fp, "scenario,regime,crossings_or_f6_fires,rebounds_or_expelled,max_abs_delta,f7_guard_ok,unique_states,clk_c9,clk_mod20,clk_mod21\n");
        }
    }

    /* 1A: Boundary gate probe over 420 ticks */
    for (i = 0u; i < 4u; ++i) {
        uint32_t oa = occ_pairs[i][0];
        uint32_t ob = occ_pairs[i][1];
        uint8_t expected_gate = (oa + ob <= 63u) ? 1u : 0u;

        luct_3grid_init(&ctrl, LUCT_ROUTE_C9_F3F9, oa, ob);
        for (t = 0u; t < LUCT_CYCLE_SYNC_TICKS; ++t) {
            luct_3grid_boundary_probe_step(&ctrl, oa, ob);
            assert(ctrl.gate_open == expected_gate);
            assert(luct_3grid_guards_ok(&ctrl) == 1u);
            assert(ctrl.max_abs_delta == 0);
        }

        /* Simultaneous clock closure at t = 420 */
        assert(ctrl.clk_c9 == 0u);
        assert(ctrl.clk_mod20 == 0u);
        assert(ctrl.clk_mod21 == 0u);

        if (expected_gate == 1u) {
            assert(ctrl.total_crossings > 0u);
            assert(ctrl.total_rebounds == 0u);
        } else {
            assert(ctrl.total_crossings == 0u);
            assert(ctrl.total_rebounds > 0u);
        }

        printf("  occA=%2lu + occB=%2lu = %2lu | gate=%u | crossings=%3lu | rebounds=%3lu | max|d|=%ld | F7=0x00 | clk=(%u,%u,%u)\n",
               (unsigned long)oa, (unsigned long)ob, (unsigned long)(oa + ob),
               (unsigned)ctrl.gate_open, (unsigned long)ctrl.total_crossings,
               (unsigned long)ctrl.total_rebounds, (long)ctrl.max_abs_delta,
               (unsigned)ctrl.clk_c9, (unsigned)ctrl.clk_mod20, (unsigned)ctrl.clk_mod21);

        if (fp) {
            fprintf(fp, "occ_%lu_%lu_sum%lu,%s,%lu,%lu,%ld,1,0,%u,%u,%u\n",
                    (unsigned long)oa, (unsigned long)ob, (unsigned long)(oa + ob),
                    expected_gate ? "gate_1_permeable" : "gate_0_saturated",
                    (unsigned long)ctrl.total_crossings, (unsigned long)ctrl.total_rebounds,
                    (long)ctrl.max_abs_delta, (unsigned)ctrl.clk_c9,
                    (unsigned)ctrl.clk_mod20, (unsigned)ctrl.clk_mod21);
        }
    }

    /* 1B: 480u injection over 40 ticks (12 u/tick) observed across 420 ticks */
    luct_3grid_init(&inj_f6,   LUCT_ROUTE_BASELINE, 0u, 0u);
    luct_3grid_init(&inj_dc28, LUCT_ROUTE_C9_F3F9,  0u, 0u);
    state_set_reset(&adn_f6);
    state_set_reset(&dc_dc28);

    for (t = 0u; t < LUCT_CYCLE_SYNC_TICKS; ++t) {
        if (t < 40u) {
            /* Direct equatorial F6 injection: 12 u/tick -> 480 u total */
            luct_3grid_inject(&inj_f6, LUCT_GRID_POLE_A, LUCT_ROW_F6, 12u);
            /* Dual-Cross split injection: F3 = 8 u/tick, F9 = 4 u/tick -> 480 u total */
            luct_3grid_inject(&inj_dc28, LUCT_GRID_POLE_A, LUCT_ROW_F3, 8u);
            luct_3grid_inject(&inj_dc28, LUCT_GRID_POLE_A, LUCT_ROW_F9, 4u);
        }
        luct_3grid_step(&inj_f6);
        luct_3grid_step(&inj_dc28);

        assert(inj_f6.max_abs_delta == 0);
        assert(inj_dc28.max_abs_delta == 0);
        assert(luct_3grid_guards_ok(&inj_f6) == 1u);
        assert(luct_3grid_guards_ok(&inj_dc28) == 1u);

        state_set_add(&adn_f6, luct_read_adn20(&inj_f6.grid[LUCT_GRID_POLE_A]));
        state_set_add(&dc_dc28, luct_read_dc28(&inj_dc28.grid[LUCT_GRID_POLE_A],
                                               (uint8_t)(inj_dc28.f6_fired_mask & 1u)));
    }

    assert(inj_f6.cumulative_injected == 480u);
    assert(inj_dc28.cumulative_injected == 480u);
    assert(inj_dc28.total_f6_discharges < inj_f6.total_f6_discharges);
    assert(inj_dc28.total_expelled_mass < inj_f6.total_expelled_mass);
    assert(dc_dc28.count > adn_f6.count);
    assert(inj_dc28.clk_c9 == 0u && inj_dc28.clk_mod20 == 0u && inj_dc28.clk_mod21 == 0u);

    printf("  480u Direct F6  | F6 fires=%2lu | expelled=%3lu u | ADN20 states=%2lu | max|d|=%ld | F7=0x00\n",
           (unsigned long)inj_f6.total_f6_discharges,
           (unsigned long)inj_f6.total_expelled_mass,
           (unsigned long)adn_f6.count,
           (long)inj_f6.max_abs_delta);
    printf("  480u F3=8,F9=4  | F6 fires=%2lu | expelled=%3lu u | DC28  states=%2lu | max|d|=%ld | F7=0x00\n",
           (unsigned long)inj_dc28.total_f6_discharges,
           (unsigned long)inj_dc28.total_expelled_mass,
           (unsigned long)dc_dc28.count,
           (long)inj_dc28.max_abs_delta);

    if (fp) {
        fprintf(fp, "inject_480u_F6_direct,baseline_f6,%lu,%lu,%ld,1,%lu,%u,%u,%u\n",
                (unsigned long)inj_f6.total_f6_discharges,
                (unsigned long)inj_f6.total_expelled_mass,
                (long)inj_f6.max_abs_delta, (unsigned long)adn_f6.count,
                (unsigned)inj_f6.clk_c9, (unsigned)inj_f6.clk_mod20, (unsigned)inj_f6.clk_mod21);
        fprintf(fp, "inject_480u_F3_8_F9_4,dual_cross_dc28,%lu,%lu,%ld,1,%lu,%u,%u,%u\n",
                (unsigned long)inj_dc28.total_f6_discharges,
                (unsigned long)inj_dc28.total_expelled_mass,
                (long)inj_dc28.max_abs_delta, (unsigned long)dc_dc28.count,
                (unsigned)inj_dc28.clk_c9, (unsigned)inj_dc28.clk_mod20, (unsigned)inj_dc28.clk_mod21);
        fclose(fp);
    }
    printf("  [PASS] TEST 1 verified.\n");
}

/* =========================================================================
 * TEST 2 — LOW ASYMMETRIC LOAD (30 + 12 = 42 u < 54, 420 ticks)
 * ========================================================================= */

static void run_test2_low_asymmetric_load(int export_csv)
{
    LuctThreeGridCtrl base;
    LuctThreeGridCtrl enh;
    StateSet base_dc28, base_adn20;
    StateSet enh_dc28, enh_adn20;
    uint32_t t;
    uint32_t comp_min = 999999u;
    uint32_t comp_max = 0u;
    FILE *fp = NULL;

    printf("\n=== TEST 2: Low Asymmetric Load (30 + 12 = 42 u < 54, 420 ticks) ===\n");

    luct_3grid_init(&base, LUCT_ROUTE_BASELINE, 30u, 12u);
    luct_3grid_init(&enh,  LUCT_ROUTE_C9_F3F9,  30u, 12u);

    state_set_reset(&base_dc28);
    state_set_reset(&base_adn20);
    state_set_reset(&enh_dc28);
    state_set_reset(&enh_adn20);

    if (export_csv) {
        fp = fopen("data/test2_low_load.csv", "w");
        if (fp) {
            fprintf(fp, "tick,base_imb,enh_imb,base_comp_mass,enh_comp_mass,base_wing_act,enh_wing_act,base_dc28_states,enh_dc28_states\n");
        }
    }

    for (t = 0u; t < LUCT_CYCLE_SYNC_TICKS; ++t) {
        uint32_t cm;
        luct_3grid_step(&base);
        luct_3grid_step(&enh);

        assert(base.max_abs_delta == 0);
        assert(enh.max_abs_delta == 0);
        assert(luct_3grid_guards_ok(&base) == 1u);
        assert(luct_3grid_guards_ok(&enh) == 1u);

        state_set_add(&base_dc28, luct_read_dc28(&base.grid[LUCT_GRID_POLE_A], 0u) ^
                                  (luct_read_dc28(&base.grid[LUCT_GRID_COMPENSATOR], 0u) << 1));
        state_set_add(&base_adn20, luct_read_adn20(&base.grid[LUCT_GRID_POLE_A]));

        state_set_add(&enh_dc28, luct_read_dc28(&enh.grid[LUCT_GRID_POLE_A],
                                                (uint8_t)(enh.f6_fired_mask & 1u)) ^
                                 (luct_read_dc28(&enh.grid[LUCT_GRID_COMPENSATOR], 0u) << 1));
        state_set_add(&enh_adn20, luct_read_adn20(&enh.grid[LUCT_GRID_POLE_A]) ^
                                  luct_read_adn20(&enh.grid[LUCT_GRID_COMPENSATOR]));

        cm = luct_container_mass(&enh.grid[LUCT_GRID_COMPENSATOR]);
        if (cm > 0u && cm < comp_min) {
            comp_min = cm;
        }
        if (cm > comp_max) {
            comp_max = cm;
        }

        if (fp) {
            fprintf(fp, "%lu,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    (unsigned long)(t + 1u),
                    (long)luct_3grid_imbalance(&base),
                    (long)luct_3grid_imbalance(&enh),
                    (unsigned long)luct_container_mass(&base.grid[LUCT_GRID_COMPENSATOR]),
                    (unsigned long)cm,
                    (unsigned long)base.wing_c2c8_activity,
                    (unsigned long)enh.wing_c2c8_activity,
                    (unsigned long)base_dc28.count,
                    (unsigned long)enh_dc28.count);
        }
    }

    if (fp) {
        fclose(fp);
    }

    /* Assertions required by Phase 1 Test 2 */
    assert(luct_3grid_imbalance(&base) == 18); /* Frozen baseline */
    assert(base.wing_c2c8_activity == 0u);
    assert(base.total_crossings == 0u);
    assert(luct_container_mass(&base.grid[LUCT_GRID_COMPENSATOR]) == 0u);

    assert(luct_3grid_imbalance(&enh) == 0);   /* Exact 0 u balance achieved */
    assert(enh.wing_c2c8_activity > 0u);       /* C2/C8 wings unblocked */
    assert(enh.total_crossings > 0u);          /* Active low-load coupling */
    assert(luct_container_mass(&enh.grid[LUCT_GRID_COMPENSATOR]) > 0u);
    assert(enh_dc28.count > base_dc28.count);  /* Higher DC28 state resolution */
    assert(enh.clk_c9 == 0u && enh.clk_mod20 == 0u && enh.clk_mod21 == 0u);

    printf("  Baseline (q>>1, no F3/F9): imb=%ld u | C2/C8=%lu | crossings=%lu | comp=%lu u | DC28=%lu | ADN20=%lu | max|d|=0\n",
           (long)luct_3grid_imbalance(&base),
           (unsigned long)base.wing_c2c8_activity,
           (unsigned long)base.total_crossings,
           (unsigned long)luct_container_mass(&base.grid[LUCT_GRID_COMPENSATOR]),
           (unsigned long)base_dc28.count,
           (unsigned long)base_adn20.count);
    printf("  Enhanced (C9 + F3/F9)    : imb=%ld u | C2/C8=%lu | crossings=%lu | comp=%lu u (range %lu..%lu) | DC28=%lu | ADN20=%lu | clk=(%u,%u,%u)\n",
           (long)luct_3grid_imbalance(&enh),
           (unsigned long)enh.wing_c2c8_activity,
           (unsigned long)enh.total_crossings,
           (unsigned long)luct_container_mass(&enh.grid[LUCT_GRID_COMPENSATOR]),
           (unsigned long)comp_min, (unsigned long)comp_max,
           (unsigned long)enh_dc28.count,
           (unsigned long)enh_adn20.count,
           (unsigned)enh.clk_c9, (unsigned)enh.clk_mod20, (unsigned)enh.clk_mod21);
    printf("  [PASS] TEST 2 verified.\n");
}

/* =========================================================================
 * SHARED FHP-I HYDRODYNAMIC EVALUATOR (2,400 TICKS, ZERO FLOATING POINT)
 * ========================================================================= */

static const int32_t TEST_VX_M[6] = { 1000, 500, -500, -1000, -500, 500 };
static const int32_t TEST_VY_M[6] = {    0, 866,  866,     0, -866, -866 };

static void evaluate_fhp_regime(FhpSkinMode mode,
                                int32_t theta_deg,
                                uint32_t total_ticks,
                                uint32_t warmup_ticks,
                                FhpRunMetrics *out,
                                const char *flowfield_csv_path)
{
    static FhpBowSystem sys;
    static int64_t cell_vx_sum[FHP_NODES];
    static int64_t cell_vy_sum[FHP_NODES];
    static uint32_t cell_cnt_sum[FHP_NODES];
    int64_t row_vx_down[FHP_HEIGHT];
    StateSet dc_states;

    int64_t sum_u_all = 0;
    int64_t cnt_fluid_all = 0;
    int64_t sum_rho_bow = 0;
    int64_t cnt_bow = 0;
    int64_t sum_rho_wake = 0;
    int64_t sum_u_wake = 0;
    int64_t sum_vy_wake = 0;
    int64_t cnt_wake = 0;
    int64_t sum_fx_milli = 0;
    int64_t sum_fy_milli = 0;
    int64_t sum_abs_fy_milli = 0;
    uint64_t sum_fy_sq_milli2 = 0u;
    int64_t sum_f3_f9 = 0;
    uint32_t sample_ticks = 0u;
    uint32_t t;

    fhp_bow_init(&sys, mode, theta_deg, 0u, 0x20261218u);
    memset(row_vx_down, 0, sizeof(row_vx_down));
    memset(cell_vx_sum, 0, sizeof(cell_vx_sum));
    memset(cell_vy_sum, 0, sizeof(cell_vy_sum));
    memset(cell_cnt_sum, 0, sizeof(cell_cnt_sum));
    state_set_reset(&dc_states);

    for (t = 0u; t < total_ticks; ++t) {
        fhp_bow_step(&sys);
        assert(sys.max_particle_delta == 0);
        assert(sys.ctrl.max_abs_delta == 0);
        assert(luct_3grid_guards_ok(&sys.ctrl) == 1u);

        state_set_add(&dc_states, luct_read_dc28(&sys.ctrl.grid[LUCT_GRID_COMPENSATOR],
                                                 (uint8_t)((sys.ctrl.f6_fired_mask >> 2) & 1u)));

        if (t >= warmup_ticks) {
            const uint8_t *cur = (sys.active_buf == 0u) ? sys.buf_a : sys.buf_b;
            int32_t y;
            int32_t x;
            int32_t fy_abs = (sys.tick_fy_milli < 0) ? -sys.tick_fy_milli : sys.tick_fy_milli;

            sample_ticks++;
            sum_fx_milli     += (int64_t)sys.tick_fx_milli;
            sum_fy_milli     += (int64_t)sys.tick_fy_milli;
            sum_abs_fy_milli += (int64_t)fy_abs;
            sum_fy_sq_milli2 += (uint64_t)((int64_t)sys.tick_fy_milli * (int64_t)sys.tick_fy_milli);
            sum_f3_f9        += (int64_t)luct_3grid_comp_f3_f9(&sys.ctrl);

            for (y = 1; y < (int32_t)FHP_HEIGHT - 1; ++y) {
                for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
                    uint32_t idx = (uint32_t)y * FHP_WIDTH + (uint32_t)x;
                    uint8_t st;
                    int32_t vx = 0;
                    int32_t vy = 0;
                    uint32_t pop = 0u;
                    uint8_t d;

                    if (sys.solid[idx] != 0u) {
                        continue;
                    }
                    st = (uint8_t)(cur[idx] & 0x3Fu);
                    for (d = 0u; d < 6u; ++d) {
                        if ((st & (1u << d)) != 0u) {
                            vx += TEST_VX_M[d];
                            vy += TEST_VY_M[d];
                            pop++;
                        }
                    }

                    sum_u_all += (int64_t)vx;
                    cnt_fluid_all++;

                    if (flowfield_csv_path != NULL) {
                        cell_vx_sum[idx]  += (int64_t)vx;
                        cell_vy_sum[idx]  += (int64_t)vy;
                        cell_cnt_sum[idx] += pop;
                    }

                    /* Bow stagnation zone: x in [24..34], y in [13..23] */
                    if (x >= 24 && x <= 34 && y >= 13 && y <= 23) {
                        sum_rho_bow += (int64_t)pop;
                        cnt_bow++;
                    }
                    /* Wake zone: x in [55..95], y in [12..24] */
                    if (x >= 55 && x <= 95 && y >= 12 && y <= 24) {
                        sum_rho_wake += (int64_t)pop;
                        sum_u_wake   += (int64_t)vx;
                        sum_vy_wake  += (int64_t)vy;
                        cnt_wake++;
                    }
                    /* Downstream parabolic Poiseuille zone: x in [88..112] */
                    if (x >= 88 && x <= 112) {
                        row_vx_down[y] += (int64_t)vx;
                    }
                }
            }
        }
    }

    memset(out, 0, sizeof(*out));
    if (sample_ticks > 0u) {
        int64_t fx_mean_q10000 = (sum_fx_milli * 10) / (int64_t)sample_ticks;
        int64_t fy_mean_q10000 = (sum_fy_milli * 10) / (int64_t)sample_ticks;
        int64_t abs_fy_q10000  = (sum_abs_fy_milli * 10) / (int64_t)sample_ticks;
        int64_t abs_signed_fy  = (fy_mean_q10000 < 0) ? -fy_mean_q10000 : fy_mean_q10000;

        out->u_mean_q10000     = (int32_t)((sum_u_all * 10) / cnt_fluid_all);
        out->rho_bow_q1000     = (int32_t)((sum_rho_bow * 1000) / cnt_bow);
        out->rho_wake_q1000    = (int32_t)((sum_rho_wake * 1000) / cnt_wake);
        out->u_wake_q10000     = (int32_t)((sum_u_wake * 10) / cnt_wake);
        out->vy_wake_q100000   = (int32_t)((sum_vy_wake * 100) / cnt_wake);
        out->fx_mean_q10000    = (int32_t)fx_mean_q10000;
        out->fy_mean_q10000    = (int32_t)fy_mean_q10000;
        out->abs_fy_mean_q10000 = (int32_t)abs_fy_q10000;
        out->fy_rms_q1000      = (int32_t)luct_isqrt64(sum_fy_sq_milli2 / (uint64_t)sample_ticks);
        out->ld_ratio_q10000   = (fx_mean_q10000 > 0)
                                 ? (int32_t)((abs_signed_fy * 10000) / fx_mean_q10000)
                                 : 0;
        out->poiseuille_r2_q10000 = fhp_compute_poiseuille_r2_q10000(row_vx_down, sample_ticks);
        out->f3_f9_mean_q100   = (int32_t)((sum_f3_f9 * 100) / (int64_t)sample_ticks);
    }
    out->tangential_deflections = sys.tangential_deflections;
    out->max_particle_delta     = sys.max_particle_delta;
    out->max_3g_delta           = sys.ctrl.max_abs_delta;
    out->unique_dc28_states     = dc_states.count;

    if (flowfield_csv_path != NULL && sample_ticks > 0u) {
        FILE *fp = fopen(flowfield_csv_path, "w");
        if (fp) {
            int32_t y;
            int32_t x;
            fprintf(fp, "x,y,solid,ux_q1000,uy_q1000,rho_q1000\n");
            for (y = 0; y < (int32_t)FHP_HEIGHT; ++y) {
                for (x = 0; x < (int32_t)FHP_WIDTH; ++x) {
                    uint32_t idx = (uint32_t)y * FHP_WIDTH + (uint32_t)x;
                    int32_t ux = (int32_t)(cell_vx_sum[idx] / (int64_t)sample_ticks);
                    int32_t uy = (int32_t)(cell_vy_sum[idx] / (int64_t)sample_ticks);
                    int32_t rh = (int32_t)(((int64_t)cell_cnt_sum[idx] * 1000) / (int64_t)sample_ticks);
                    fprintf(fp, "%d,%d,%u,%ld,%ld,%ld\n",
                            (int)x, (int)y, (unsigned)sys.solid[idx],
                            (long)ux, (long)uy, (long)rh);
                }
            }
            fclose(fp);
        }
    }
}

/* =========================================================================
 * TEST 3 — FHP-I SYMMETRIC DIAMOND (120 x 36, 2,400 TICKS)
 * ========================================================================= */

static void run_test3_fhp_symmetric(int export_csv)
{
    FhpRunMetrics m_classic;
    FhpRunMetrics m_full;
    FhpRunMetrics m_bow;

    printf("\n=== TEST 3: FHP-I (120x36, 2,400 ticks) Symmetric Diamond Profile ===\n");

    evaluate_fhp_regime(FHP_SKIN_CLASSIC_180, 0, 2400u, 800u, &m_classic,
                        export_csv ? "data/test3_flow_classic.csv" : NULL);
    evaluate_fhp_regime(FHP_SKIN_FULL_3GRID,  0, 2400u, 800u, &m_full,
                        export_csv ? "data/test3_flow_full_skin.csv" : NULL);
    evaluate_fhp_regime(FHP_SKIN_BOW_ONLY,    0, 2400u, 800u, &m_bow,
                        export_csv ? "data/test3_flow_bow_only.csv" : NULL);

    /* Strict invariants required by Phase 1 Test 3 */
    assert(m_classic.max_particle_delta == 0 && m_classic.max_3g_delta == 0);
    assert(m_full.max_particle_delta    == 0 && m_full.max_3g_delta    == 0);
    assert(m_bow.max_particle_delta     == 0 && m_bow.max_3g_delta     == 0);

    assert(m_bow.u_mean_q10000 > m_classic.u_mean_q10000);
    assert(m_bow.rho_bow_q1000 < m_classic.rho_bow_q1000);
    assert(m_bow.tangential_deflections > 0u);
    assert(m_bow.tangential_deflections < m_full.tangential_deflections);
    assert(m_classic.tangential_deflections == 0u);

    printf("  Classic 180   | u_mean="); print_fixed(stdout, m_classic.u_mean_q10000, 10000, 4);
    printf(" | rho_bow="); print_fixed(stdout, m_classic.rho_bow_q1000, 1000, 3);
    printf(" | rho_wake="); print_fixed(stdout, m_classic.rho_wake_q1000, 1000, 3);
    printf(" | R2="); print_fixed(stdout, m_classic.poiseuille_r2_q10000, 10000, 4);
    printf(" | deflects=%lu | dP=0 d3G=0\n", (unsigned long)m_classic.tangential_deflections);

    printf("  Full-Skin 3G  | u_mean="); print_fixed(stdout, m_full.u_mean_q10000, 10000, 4);
    printf(" | rho_bow="); print_fixed(stdout, m_full.rho_bow_q1000, 1000, 3);
    printf(" | rho_wake="); print_fixed(stdout, m_full.rho_wake_q1000, 1000, 3);
    printf(" | R2="); print_fixed(stdout, m_full.poiseuille_r2_q10000, 10000, 4);
    printf(" | deflects=%lu | dP=0 d3G=0\n", (unsigned long)m_full.tangential_deflections);

    printf("  Bow-Only x<=CX| u_mean="); print_fixed(stdout, m_bow.u_mean_q10000, 10000, 4);
    printf(" | rho_bow="); print_fixed(stdout, m_bow.rho_bow_q1000, 1000, 3);
    printf(" | rho_wake="); print_fixed(stdout, m_bow.rho_wake_q1000, 1000, 3);
    printf(" | R2="); print_fixed(stdout, m_bow.poiseuille_r2_q10000, 10000, 4);
    printf(" | deflects=%lu | dP=0 d3G=0\n", (unsigned long)m_bow.tangential_deflections);

    if (export_csv) {
        FILE *fp = fopen("data/test3_fhp_symmetric.csv", "w");
        if (fp) {
            fprintf(fp, "regime,u_mean_q10000,rho_bow_q1000,rho_wake_q1000,u_wake_q10000,r2_q10000,deflections,max_dP,max_d3G\n");
            fprintf(fp, "classic_180,%ld,%ld,%ld,%ld,%ld,%lu,0,0\n",
                    (long)m_classic.u_mean_q10000, (long)m_classic.rho_bow_q1000,
                    (long)m_classic.rho_wake_q1000, (long)m_classic.u_wake_q10000,
                    (long)m_classic.poiseuille_r2_q10000, (unsigned long)m_classic.tangential_deflections);
            fprintf(fp, "full_skin_3g,%ld,%ld,%ld,%ld,%ld,%lu,0,0\n",
                    (long)m_full.u_mean_q10000, (long)m_full.rho_bow_q1000,
                    (long)m_full.rho_wake_q1000, (long)m_full.u_wake_q10000,
                    (long)m_full.poiseuille_r2_q10000, (unsigned long)m_full.tangential_deflections);
            fprintf(fp, "bow_only_3g,%ld,%ld,%ld,%ld,%ld,%lu,0,0\n",
                    (long)m_bow.u_mean_q10000, (long)m_bow.rho_bow_q1000,
                    (long)m_bow.rho_wake_q1000, (long)m_bow.u_wake_q10000,
                    (long)m_bow.poiseuille_r2_q10000, (unsigned long)m_bow.tangential_deflections);
            fclose(fp);
        }
    }
    printf("  [PASS] TEST 3 verified.\n");
}

/* =========================================================================
 * TEST 4 — INCLINED 22-DEGREE PROFILE (2,400 TICKS): BOW-ONLY vs FULL-SKIN
 * ========================================================================= */

static void run_test4_asymmetric_22deg(int export_csv)
{
    FhpRunMetrics m_classic;
    FhpRunMetrics m_full;
    FhpRunMetrics m_bow;
    int32_t abs_fy_c, abs_fy_f, abs_fy_b;

    printf("\n=== TEST 4: Inclined Profile at 22 deg (2,400 ticks) ===\n");

    evaluate_fhp_regime(FHP_SKIN_CLASSIC_180, 22, 2400u, 800u, &m_classic, NULL);
    evaluate_fhp_regime(FHP_SKIN_FULL_3GRID,  22, 2400u, 800u, &m_full,    NULL);
    evaluate_fhp_regime(FHP_SKIN_BOW_ONLY,    22, 2400u, 800u, &m_bow,     NULL);

    assert(m_classic.max_particle_delta == 0 && m_classic.max_3g_delta == 0);
    assert(m_full.max_particle_delta    == 0 && m_full.max_3g_delta    == 0);
    assert(m_bow.max_particle_delta     == 0 && m_bow.max_3g_delta     == 0);

    /* Core physical invariants required by Phase 1 Test 4 */
    assert(m_classic.fx_mean_q10000 > 0);                  /* Passive classic drag */
    assert(m_full.fx_mean_q10000 < 0);                     /* Full-skin reverses Fx (spurious thrust!) */
    assert(m_bow.fx_mean_q10000 > 0);                      /* Bow-only preserves passive Fx > 0 */
    assert(m_bow.fx_mean_q10000 < m_classic.fx_mean_q10000);
    assert(m_bow.ld_ratio_q10000 > m_classic.ld_ratio_q10000); /* Significant |L/D| jump */
    assert(m_bow.f3_f9_mean_q100 != 0);                    /* Non-zero integer F3-F9 sensing */

    abs_fy_c = (m_classic.fy_mean_q10000 < 0) ? -m_classic.fy_mean_q10000 : m_classic.fy_mean_q10000;
    abs_fy_f = (m_full.fy_mean_q10000    < 0) ? -m_full.fy_mean_q10000    : m_full.fy_mean_q10000;
    abs_fy_b = (m_bow.fy_mean_q10000     < 0) ? -m_bow.fy_mean_q10000     : m_bow.fy_mean_q10000;

    printf("  Classic 180   | Fx="); print_fixed(stdout, m_classic.fx_mean_q10000, 10000, 4);
    printf(" | |Fy|="); print_fixed(stdout, abs_fy_c, 10000, 4);
    printf(" | |L/D|="); print_fixed(stdout, m_classic.ld_ratio_q10000, 10000, 4);
    printf(" | R2="); print_fixed(stdout, m_classic.poiseuille_r2_q10000, 10000, 4);
    printf(" | F3-F9="); print_fixed(stdout, m_classic.f3_f9_mean_q100, 100, 2); printf("\n");

    printf("  Full-Skin 3G  | Fx="); print_fixed(stdout, m_full.fx_mean_q10000, 10000, 4);
    printf(" (SPURIOUS THRUST) | |Fy|="); print_fixed(stdout, abs_fy_f, 10000, 4);
    printf(" | R2="); print_fixed(stdout, m_full.poiseuille_r2_q10000, 10000, 4);
    printf(" | F3-F9="); print_fixed(stdout, m_full.f3_f9_mean_q100, 100, 2); printf("\n");

    printf("  Bow-Only x<=CX| Fx="); print_fixed(stdout, m_bow.fx_mean_q10000, 10000, 4);
    printf(" | |Fy|="); print_fixed(stdout, abs_fy_b, 10000, 4);
    printf(" | |L/D|="); print_fixed(stdout, m_bow.ld_ratio_q10000, 10000, 4);
    printf(" | R2="); print_fixed(stdout, m_bow.poiseuille_r2_q10000, 10000, 4);
    printf(" | F3-F9="); print_fixed(stdout, m_bow.f3_f9_mean_q100, 100, 2); printf("\n");

    if (export_csv) {
        FILE *fp = fopen("data/test4_asymmetric_22deg.csv", "w");
        if (fp) {
            fprintf(fp, "regime,fx_q10000,abs_fy_q10000,ld_q10000,u_mean_q10000,vy_wake_q100000,r2_q10000,f3_f9_q100,rho_bow_q1000\n");
            fprintf(fp, "classic_180,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                    (long)m_classic.fx_mean_q10000, (long)abs_fy_c, (long)m_classic.ld_ratio_q10000,
                    (long)m_classic.u_mean_q10000, (long)m_classic.vy_wake_q100000,
                    (long)m_classic.poiseuille_r2_q10000, (long)m_classic.f3_f9_mean_q100,
                    (long)m_classic.rho_bow_q1000);
            fprintf(fp, "full_skin_3g,%ld,%ld,0,%ld,%ld,%ld,%ld,%ld\n",
                    (long)m_full.fx_mean_q10000, (long)abs_fy_f,
                    (long)m_full.u_mean_q10000, (long)m_full.vy_wake_q100000,
                    (long)m_full.poiseuille_r2_q10000, (long)m_full.f3_f9_mean_q100,
                    (long)m_full.rho_bow_q1000);
            fprintf(fp, "bow_only_3g,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
                    (long)m_bow.fx_mean_q10000, (long)abs_fy_b, (long)m_bow.ld_ratio_q10000,
                    (long)m_bow.u_mean_q10000, (long)m_bow.vy_wake_q100000,
                    (long)m_bow.poiseuille_r2_q10000, (long)m_bow.f3_f9_mean_q100,
                    (long)m_bow.rho_bow_q1000);
            fclose(fp);
        }
    }
    printf("  [PASS] TEST 4 verified.\n");
}

/* =========================================================================
 * TEST 5 — CLOSED-LOOP F3-F9 CONTROLLER (+22 deg -> 0 -> -18 deg @ t=1200)
 * ========================================================================= */

static void run_test5_closed_loop_disturbance(int export_csv)
{
    static FhpBowSystem open_sys;
    static FhpBowSystem closed_sys;
    StateSet dc_open;
    StateSet dc_closed;
    int64_t sum_fy_open_h1 = 0, sum_fy_open_h2 = 0;
    int64_t sum_fy_closed_h1 = 0, sum_fy_closed_h2 = 0;
    uint64_t sum_fy2_open = 0u;
    uint64_t sum_fy2_closed = 0u;
    int32_t theta_open_1180 = 0;
    int32_t theta_closed_1180 = 0;
    int32_t f3f9_open_1180 = 0;
    int32_t f3f9_closed_1180 = 0;
    uint32_t t;
    FILE *fp = NULL;

    printf("\n=== TEST 5: Closed-Loop F3-F9 Disturbance Rejection (+22 -> -18 deg @ t=1200) ===\n");

    fhp_bow_init(&open_sys,   FHP_SKIN_BOW_ONLY, 22, 0u, 0x31415926u);
    fhp_bow_init(&closed_sys, FHP_SKIN_BOW_ONLY, 22, 1u, 0x31415926u);
    state_set_reset(&dc_open);
    state_set_reset(&dc_closed);

    if (export_csv) {
        fp = fopen("data/test5_closed_loop.csv", "w");
        if (fp) {
            fprintf(fp, "tick,theta_open,theta_closed,f3_f9_open_q100,f3_f9_closed_q100,fy_open_milli,fy_closed_milli\n");
        }
    }

    for (t = 1u; t <= 2400u; ++t) {
        if (t == 1200u) {
            /* Inject sudden external disturbance to -18 deg in both loops */
            fhp_bow_set_angle_conservative(&open_sys, -18);
            fhp_bow_set_angle_conservative(&closed_sys, -18);
        }

        fhp_bow_step(&open_sys);
        fhp_bow_step(&closed_sys);

        assert(open_sys.max_particle_delta   == 0 && open_sys.ctrl.max_abs_delta   == 0);
        assert(closed_sys.max_particle_delta == 0 && closed_sys.ctrl.max_abs_delta == 0);
        assert(luct_3grid_guards_ok(&open_sys.ctrl)   == 1u);
        assert(luct_3grid_guards_ok(&closed_sys.ctrl) == 1u);

        state_set_add(&dc_open,
                      luct_read_dc28(&open_sys.ctrl.grid[LUCT_GRID_COMPENSATOR],
                                     (uint8_t)((open_sys.ctrl.f6_fired_mask >> 2) & 1u)) ^
                      ((uint32_t)(open_sys.theta_deg + 40) << 20));
        state_set_add(&dc_closed,
                      luct_read_dc28(&closed_sys.ctrl.grid[LUCT_GRID_COMPENSATOR],
                                     (uint8_t)((closed_sys.ctrl.f6_fired_mask >> 2) & 1u)) ^
                      ((uint32_t)(closed_sys.theta_deg + 40) << 20));

        if (t <= 1200u) {
            sum_fy_open_h1   += (int64_t)open_sys.tick_fy_milli;
            sum_fy_closed_h1 += (int64_t)closed_sys.tick_fy_milli;
        } else {
            sum_fy_open_h2   += (int64_t)open_sys.tick_fy_milli;
            sum_fy_closed_h2 += (int64_t)closed_sys.tick_fy_milli;
        }
        sum_fy2_open   += (uint64_t)((int64_t)open_sys.tick_fy_milli * (int64_t)open_sys.tick_fy_milli);
        sum_fy2_closed += (uint64_t)((int64_t)closed_sys.tick_fy_milli * (int64_t)closed_sys.tick_fy_milli);

        if (t == 1180u) {
            theta_open_1180   = open_sys.theta_deg;
            theta_closed_1180 = closed_sys.theta_deg;
            f3f9_open_1180    = open_sys.last_f3_f9_q100;
            f3f9_closed_1180  = closed_sys.last_f3_f9_q100;
        }

        if (fp && (t % 20u == 0u || t == 1u || t == 1180u || t == 1200u)) {
            fprintf(fp, "%lu,%ld,%ld,%ld,%ld,%ld,%ld\n",
                    (unsigned long)t,
                    (long)open_sys.theta_deg,
                    (long)closed_sys.theta_deg,
                    (long)open_sys.last_f3_f9_q100,
                    (long)closed_sys.last_f3_f9_q100,
                    (long)open_sys.tick_fy_milli,
                    (long)closed_sys.tick_fy_milli);
        }
    }

    if (fp) {
        fclose(fp);
    }

    {
        int64_t abs_h1_open   = (sum_fy_open_h1   < 0) ? -sum_fy_open_h1   : sum_fy_open_h1;
        int64_t abs_h2_open   = (sum_fy_open_h2   < 0) ? -sum_fy_open_h2   : sum_fy_open_h2;
        int64_t abs_h1_closed = (sum_fy_closed_h1 < 0) ? -sum_fy_closed_h1 : sum_fy_closed_h1;
        int64_t abs_h2_closed = (sum_fy_closed_h2 < 0) ? -sum_fy_closed_h2 : sum_fy_closed_h2;
        int32_t mean_abs_fy_open   = (int32_t)(((abs_h1_open   + abs_h2_open)   * 10) / 2400);
        int32_t mean_abs_fy_closed = (int32_t)(((abs_h1_closed + abs_h2_closed) * 10) / 2400);
        int32_t rms_fy_open        = (int32_t)luct_isqrt64(sum_fy2_open   / 2400u);
        int32_t rms_fy_closed      = (int32_t)luct_isqrt64(sum_fy2_closed / 2400u);

        printf("  Open-Loop   | t=1180: theta=%+3ld deg (F3-F9=", (long)theta_open_1180);
        print_fixed(stdout, f3f9_open_1180, 100, 2);
        printf(") | t=2400: theta=%+3ld deg (F3-F9=", (long)open_sys.theta_deg);
        print_fixed(stdout, open_sys.last_f3_f9_q100, 100, 2);
        printf(") | |Fy|_reg="); print_fixed(stdout, mean_abs_fy_open, 10000, 4);
        printf(" | Fy_RMS="); print_fixed(stdout, rms_fy_open, 1000, 3);
        printf(" | DC28=%lu\n", (unsigned long)dc_open.count);

        printf("  Closed-Loop | t=1180: theta=%+3ld deg (F3-F9=", (long)theta_closed_1180);
        print_fixed(stdout, f3f9_closed_1180, 100, 2);
        printf(") | t=2400: theta=%+3ld deg (F3-F9=", (long)closed_sys.theta_deg);
        print_fixed(stdout, closed_sys.last_f3_f9_q100, 100, 2);
        printf(") | |Fy|_reg="); print_fixed(stdout, mean_abs_fy_closed, 10000, 4);
        printf(" | Fy_RMS="); print_fixed(stdout, rms_fy_closed, 1000, 3);
        printf(" | DC28=%lu\n", (unsigned long)dc_closed.count);

        /* Core closed-loop assertions required by Phase 1 Test 5 */
        assert(theta_open_1180 == 22);
        assert(open_sys.theta_deg == -18);
        assert(theta_closed_1180 >= -4 && theta_closed_1180 <= 4);  /* Converged prior to hit */
        assert(closed_sys.theta_deg >= -4 && closed_sys.theta_deg <= 4); /* Rejected -18 deg hit */
        assert(mean_abs_fy_closed < mean_abs_fy_open);              /* Per-regime lateral bias reduced */
        assert(dc_closed.count > dc_open.count);                    /* Higher DC28 state resolution */
    }

    printf("  [PASS] TEST 5 verified.\n");
}

int main(int argc, char **argv)
{
    int export_csv = 0;
    int i;
    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--export-csv") == 0) {
            export_csv = 1;
        }
    }

    printf("===================================================================\n");
    printf("LUCT 3-Grid Fixed-Point Differential Balancer & FHP-I Test Suite\n");
    printf("Strict ANSI C99 | 0 float/double | 0 malloc | sizeof(108B) == %lu\n",
           (unsigned long)sizeof(LuctContainer108B));
    printf("===================================================================\n");

    run_test1_boundary_and_injection(export_csv);
    run_test2_low_asymmetric_load(export_csv);
    run_test3_fhp_symmetric(export_csv);
    run_test4_asymmetric_22deg(export_csv);
    run_test5_closed_loop_disturbance(export_csv);

    printf("\nALL 5 TESTS PASSED WITH STRICT DELTA == 0 AND F7 == 0x00.\n");
    return 0;
}
