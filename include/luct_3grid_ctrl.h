/**
 * @file luct_3grid_ctrl.h
 * @brief 3-Grid Fixed-Point Differential Balancer (3x108B), Dual-Cross 28-bit
 *        Telemetry/State Mask (DC28), C9 Parity Flow Routing, Bow-Only
 *        Boundary Gate (FHP-I), and Closed-Loop Integer Attitude Controller.
 *
 * Strict ANSI C99:
 *  - Zero floating-point operations (no float, no double).
 *  - Zero dynamic memory allocation (no malloc, calloc, realloc, free).
 *  - Zero external dependencies beyond standard C99 headers.
 *  - Target platforms: FPU-less MCUs (ESP32-S3, STM32F103, RP2040, Cortex-M0/M3).
 */

#ifndef LUCT_3GRID_CTRL_H
#define LUCT_3GRID_CTRL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. CANONICAL 108-BYTE CONTAINER CONSTANTS & COMPILE-TIME INVARIANTS
 * ========================================================================= */

#define LUCT_ROWS                 12u
#define LUCT_COLS                  9u
#define LUCT_CONTAINER_BYTES     108u  /* 12 x 9 bytes, 54/54 dipolar split */

/* Zero-based row indices (F1..F12 -> 0..11) */
#define LUCT_ROW_F1                0u
#define LUCT_ROW_F3                2u  /* Upper Dual-Cross sync bar (F3)    */
#define LUCT_ROW_F5                4u
#define LUCT_ROW_F6                5u  /* Equatorial transit / SWAP row     */
#define LUCT_ROW_F7                6u  /* Strict 0x00 guard band            */
#define LUCT_ROW_F8                7u
#define LUCT_ROW_F9                8u  /* Lower Dual-Cross sync bar (F9)    */
#define LUCT_ROW_F12              11u

/* Zero-based column indices (C1..C9 -> 0..8) */
#define LUCT_COL_C1                0u
#define LUCT_COL_C2                1u  /* Left exterior wing                */
#define LUCT_COL_C3                2u  /* Left link / valence duct          */
#define LUCT_COL_C4                3u  /* Left interior matter column       */
#define LUCT_COL_C5                4u  /* Central axis column               */
#define LUCT_COL_C6                5u  /* Right link / valence duct         */
#define LUCT_COL_C7                6u  /* Right interior matter column      */
#define LUCT_COL_C8                7u  /* Right exterior wing               */
#define LUCT_COL_C9                8u  /* Temporal clock column (mod 7)     */

/* Thresholds and timing invariants */
#define LUCT_POLE_THRESHOLD       36u
#define LUCT_F6_CEILING           54u
#define LUCT_F6_CORE              27u
#define LUCT_REST_THRESHOLD       60u
#define LUCT_BOUNDARY_GATE_MAX    63u  /* occA + occB <= 63 -> permeable    */

#define LUCT_CLK_C9_MOD            7u
#define LUCT_CLK_FAST_MOD         20u  /* 21/20 cadence window              */
#define LUCT_CLK_SLOW_MOD         21u  /* 20/21 cadence window              */
#define LUCT_CYCLE_SYNC_TICKS    420u  /* lcm(20, 21) = 420 = 60 * 7        */
#define LUCT_CYCLE_RAW_TICKS    1260u  /* lcm(60, 63) = 1260                */

/* 3-Layer selector masks (on the same 108B chassis) */
#define LUCT_ADN20_MASK   0x000FFFFFu  /* 20-bit equatorial C5 U F6 mask    */
#define LUCT_DC28_MASK    0x0FFFFFFFu  /* 28-bit Dual-Cross C5 U F3 U F9    */
#define LUCT_DC28_F6_BIT  (1u << 28)   /* Bit 28: (F6, C5) discharge flag   */

/* 3-Grid balancer indices */
#define LUCT_GRID_POLE_A           0u
#define LUCT_GRID_POLE_B           1u
#define LUCT_GRID_COMPENSATOR      2u
#define LUCT_NUM_GRIDS             3u

/**
 * @brief Physical 108-byte state container (12 rows x 9 columns).
 *        Row F7 (index 6) is strictly maintained at 0x00 as a guard band.
 *        Column C9 (index 8) holds the mod-7 temporal clock (excluded from mass).
 */
typedef struct {
    uint8_t cell[LUCT_ROWS][LUCT_COLS];
} LuctContainer108B;

/* ANSI C99 compile-time size verification: sizeof(LuctContainer108B) == 108 */
typedef char luct_assert_container_is_108b[
    (sizeof(LuctContainer108B) == LUCT_CONTAINER_BYTES) ? 1 : -1
];

/**
 * @brief Logical view layer selector over the 108-byte container.
 */
typedef enum {
    LUCT_LAYER_ADN20 = 0, /* Layer 1: 20-bit equatorial signature (C5 U F6) */
    LUCT_LAYER_108B  = 1, /* Layer 2: Full 12x9 materialized grid           */
    LUCT_LAYER_DC28  = 2  /* Layer 3: 28-bit Dual-Cross (C5 U F3 U F9)+b28  */
} LuctLayerMode;

/**
 * @brief Routing mode for the 3-Grid Differential Balancer.
 */
typedef enum {
    LUCT_ROUTE_BASELINE = 0, /* Legacy q >> 1 split, no direct F3/F9 link   */
    LUCT_ROUTE_C9_F3F9  = 1  /* C9 parity duct split + F3/F9 gated link     */
} LuctRouteMode;

/**
 * @brief 3-Grid Fixed-Point Differential Balancer (3 x 108B = 324B core).
 */
typedef struct {
    LuctContainer108B grid[LUCT_NUM_GRIDS];
    LuctRouteMode route_mode;
    LuctLayerMode active_layer;

    uint32_t tick;
    uint8_t  clk_c9;         /* tick % 7  */
    uint8_t  clk_mod20;      /* tick % 20 */
    uint8_t  clk_mod21;      /* tick % 21 */
    uint8_t  swap_state;     /* 54 (rest), 55 (SWAP in F6), 56 (release) */
    uint8_t  gate_open;      /* 1 if occA + occB <= 63 else 0            */
    uint8_t  rebound_phase;  /* 2-tick conservative rebound phase        */
    uint8_t  f6_fired_mask;  /* Bitmask per grid if (F6, C5) fired       */
    uint8_t  reserved_pad;

    /* Exact integer telemetry counters (zero floating point) */
    uint32_t total_crossings;
    uint32_t total_rebounds;
    uint32_t total_f6_discharges;
    uint32_t total_expelled_mass;
    uint32_t wing_c2c8_activity; /* Accumulated u*tick in C2 & C8 wings  */
    uint32_t initial_mass;       /* Conserved reference mass             */
    uint32_t cumulative_injected;
    int32_t  max_abs_delta;      /* Maximum |delta| mass error observed  */
} LuctThreeGridCtrl;

/* =========================================================================
 * 2. PUBLIC API — 3-GRID FIXED-POINT DIFFERENTIAL BALANCER (3x108B)
 * ========================================================================= */

/** Initialize a single 108-byte container to zero with F7 guard intact. */
void luct_container_init(LuctContainer108B *c);

/** Compute total conserved mass in C1..C8 (excluding F7 guard and C9 clock). */
uint32_t luct_container_mass(const LuctContainer108B *c);

/** Compute sum of matter columns C1..C8 on a given row (0..11). */
uint32_t luct_container_row_mass(const LuctContainer108B *c, uint8_t row);

/** Verify strict F7 == 0x00 guard band across all 9 bytes of row 6. */
uint8_t luct_container_guard_ok(const LuctContainer108B *c);

/** Extract Layer 1 equatorial signature ADN20 (20-bit mask, 0x000FFFFF). */
uint32_t luct_read_adn20(const LuctContainer108B *c);

/**
 * @brief Extract Layer 3 Dual-Cross telemetry word DC28.
 *        Bits 0..27: occupancy mask of C5 U F3 U F9 (0x0FFFFFFF).
 *        Bit  28   : (F6, C5) discharge trigger flag.
 */
uint32_t luct_read_dc28(const LuctContainer108B *c, uint8_t f6_fired_flag);

/** Compute signed integer differential F3 - F9 on a container. */
int32_t luct_read_f3_minus_f9(const LuctContainer108B *c);

/** Inject conserved integer load into a container row centered at C5. */
uint32_t luct_container_inject_row(LuctContainer108B *c, uint8_t row, uint32_t amount);

/**
 * @brief Execute one conservative internal step on a single 108B container.
 * @param c           Target 108B container.
 * @param route_mode  Baseline (q >> 1) or C9 parity routing.
 * @param clk_c9      Current global C9 clock (0..6).
 * @param swap_en     1 if equatorial SWAP cadence tick is active.
 * @param f6_fired    Optional output: 1 if (F6, C5) discharged this tick.
 * @param expelled    Optional output: mass discharged out of (F6, C5).
 * @param wing_act    Optional output: mass currently held in C2 and C8 wings.
 */
void luct_container_step(LuctContainer108B *c,
                         LuctRouteMode route_mode,
                         uint8_t clk_c9,
                         uint8_t swap_en,
                         uint8_t *f6_fired,
                         uint32_t *expelled,
                         uint32_t *wing_act);

/** Initialize 3-Grid Differential Balancer with initial loads in Pole A and Pole B. */
void luct_3grid_init(LuctThreeGridCtrl *ctrl,
                     LuctRouteMode route_mode,
                     uint32_t init_pole_a,
                     uint32_t init_pole_b);

/**
 * @brief Evaluate boolean boundary gate between two occupancies.
 * @return 1 (permeable) if occ_a + occ_b <= 63, else 0 (saturated/rebound).
 */
uint8_t luct_boundary_gate(uint32_t occ_a, uint32_t occ_b);

/** Inject mass into a specific pole row (e.g., F6 or F3/F9) updating mass ledger. */
void luct_3grid_inject(LuctThreeGridCtrl *ctrl,
                       uint8_t grid_idx,
                       uint8_t row,
                       uint32_t amount);

/**
 * @brief Execute one complete tick of the 3-Grid Differential Balancer.
 *        Updates clocks (C9, mod 20, mod 21), runs internal steps with C9 parity,
 *        evaluates the occA + occB <= 63 boundary gate, routes F3/F9 links,
 *        and checks strict mass conservation (delta == 0) and F7 == 0x00.
 */
void luct_3grid_step(LuctThreeGridCtrl *ctrl);

/**
 * @brief Execute a standalone boundary gate tick with explicit external occupancies.
 *        Used to test exact occA + occB = 63 vs >= 64 transition over 420 ticks.
 */
void luct_3grid_boundary_probe_step(LuctThreeGridCtrl *ctrl,
                                    uint32_t external_occ_a,
                                    uint32_t external_occ_b);

/** Check strict F7 == 0x00 guard band across all 3 grids. */
uint8_t luct_3grid_guards_ok(const LuctThreeGridCtrl *ctrl);

/** Current mass difference: mass(Pole A) - mass(Pole B). */
int32_t luct_3grid_imbalance(const LuctThreeGridCtrl *ctrl);

/** Current differential F3 - F9 in the Central Compensator. */
int32_t luct_3grid_comp_f3_f9(const LuctThreeGridCtrl *ctrl);

/* =========================================================================
 * 3. FHP-I (Z7*) BOW-ONLY BOUNDARY GATE & CLOSED-LOOP ATTITUDE CONTROLLER
 * ========================================================================= */

#define FHP_WIDTH                120u
#define FHP_HEIGHT                36u
#define FHP_NODES               (FHP_WIDTH * FHP_HEIGHT) /* 4,320 nodes */
#define FHP_OBSTACLE_CX           42
#define FHP_OBSTACLE_CY           18
#define FHP_VEL_SCALE           1000  /* Fixed-point milli-units (1.000 = 1000) */
#define FHP_CTRL_WINDOW_TICKS     20u /* mod-20 accumulation window             */
#define FHP_CTRL_DEADBAND          2  /* +-2 u deadband on mean(F3 - F9)        */
#define FHP_CTRL_STEP_DEG          2  /* +-2 deg discrete angular actuation     */
#define FHP_CTRL_MAX_ANGLE_DEG    30

/**
 * @brief Obstacle skin coupling regime for FHP-I.
 */
typedef enum {
    FHP_SKIN_CLASSIC_180 = 0, /* Classic passive 180-degree bounce-back    */
    FHP_SKIN_FULL_3GRID  = 1, /* 3-Grid tangential routing on entire skin  */
    FHP_SKIN_BOW_ONLY    = 2  /* 3-Grid tangential routing on bow x <= CX  */
} FhpSkinMode;

/**
 * @brief Static fixed-point FHP-I lattice + 3-Grid Bow-Only Controller.
 *        Zero heap allocation; all arrays live statically inside the struct.
 */
typedef struct {
    uint8_t buf_a[FHP_NODES];     /* Double buffer A: 6-bit directional mask */
    uint8_t buf_b[FHP_NODES];     /* Double buffer B: 6-bit directional mask */
    uint8_t solid[FHP_NODES];     /* 1 = obstacle/wall, 0 = fluid            */
    uint8_t skin_zone[FHP_NODES]; /* 0=none, 1=bow_up, 2=bow_lo, 3=stern_up, 4=stern_lo */

    LuctThreeGridCtrl ctrl;       /* Coupled 3x108B Differential Balancer    */
    FhpSkinMode skin_mode;

    uint32_t tick;
    uint32_t initial_particles;
    int32_t  max_particle_delta;
    int32_t  theta_deg;           /* Discrete obstacle angle in degrees      */
    uint8_t  active_buf;          /* 0 = buf_a, 1 = buf_b                    */
    uint8_t  closed_loop_en;      /* 1 = F3-F9 closed-loop attitude active   */
    uint8_t  ctrl_window_cnt;     /* 0..19 tick counter inside mod-20 window */
    uint8_t  reserved_pad;

    int32_t  ctrl_f3_f9_accum;    /* Integer accumulator for mod-20 window   */
    int32_t  last_f3_f9_q100;     /* Last window mean(F3 - F9) * 100         */
    uint32_t tangential_deflections;

    /* Instantaneous tick force & hydrodynamic telemetry (milli-units) */
    int32_t  tick_fx_milli;       /* Drag force Fx * 1000                    */
    int32_t  tick_fy_milli;       /* Lateral/lift force Fy * 1000            */
    int32_t  bow_impacts_upper;
    int32_t  bow_impacts_lower;
} FhpBowSystem;

/**
 * @brief Aggregate fixed-point metrics over a simulation window (scaled integers).
 */
typedef struct {
    int32_t  u_mean_q10000;       /* Mean channel x-velocity * 10000         */
    int32_t  rho_bow_q1000;       /* Mean particle density upstream of bow * 1000 */
    int32_t  rho_wake_q1000;      /* Mean particle density in wake * 1000    */
    int32_t  u_wake_q10000;       /* Mean wake x-velocity * 10000            */
    int32_t  vy_wake_q100000;     /* Mean wake y-velocity * 100000           */
    int32_t  fx_mean_q10000;      /* Mean drag Fx * 10000                    */
    int32_t  fy_mean_q10000;      /* Mean signed Fy * 10000                  */
    int32_t  abs_fy_mean_q10000;  /* Mean |Fy| * 10000                       */
    int32_t  fy_rms_q1000;        /* RMS(Fy) * 1000                          */
    int32_t  ld_ratio_q10000;     /* |Fy| / Fx * 10000 (0 if Fx <= 0)        */
    int32_t  poiseuille_r2_q10000;/* Downstream parabolic R^2 * 10000        */
    int32_t  f3_f9_mean_q100;     /* Mean (F3 - F9) * 100                    */
    uint32_t tangential_deflections;
    int32_t  max_particle_delta;
    int32_t  max_3g_delta;
    uint32_t unique_dc28_states;
} FhpRunMetrics;

/** Initialize the FHP-I lattice (120x36), diamond profile at theta_deg, and 3x108B balancer. */
void fhp_bow_init(FhpBowSystem *sys,
                  FhpSkinMode skin_mode,
                  int32_t theta_deg,
                  uint8_t closed_loop_en,
                  uint32_t seed);

/** Count total particles currently in the active FHP-I lattice buffer. */
uint32_t fhp_count_particles(const FhpBowSystem *sys);

/**
 * @brief Conservatively rotate obstacle to new_theta_deg while evacuating
 *        any trapped bits into free fluid channels (guarantees delta_particles == 0).
 */
void fhp_bow_set_angle_conservative(FhpBowSystem *sys, int32_t new_theta_deg);

/**
 * @brief Execute one complete FHP-I + 3-Grid Bow-Only Gate tick.
 *        Enforces strict T0 intra-cell bit permutation (never destructive copy).
 */
void fhp_bow_step(FhpBowSystem *sys);

/**
 * @brief Compute downstream parabolic Poiseuille R^2 * 10000 using pure 64-bit integers.
 *        Evaluates mean x-velocity profile across x in [88..112], y in [1..34].
 */
int32_t fhp_compute_poiseuille_r2_q10000(const int64_t row_vx_sum[FHP_HEIGHT],
                                         uint32_t sample_ticks);

/** Integer square root floor(sqrt(n)) for 64-bit unsigned integers (zero FPU). */
uint64_t luct_isqrt64(uint64_t n);

#ifdef __cplusplus
}
#endif

#endif /* LUCT_3GRID_CTRL_H */
