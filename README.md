# luct-3grid-ctrl

**Deterministic Fixed-Point 3-Grid Differential Balancer (`3x108B`), Dual-Cross 28-Bit Telemetry Mask (`DC28`), and Bow-Only Boundary Gate (`FHP-I`) in Strict ANSI C99**

[![CI](https://img.shields.io/badge/C99-strict%20-0F4C81.svg)](#quick-start)
[![Zero Float](https://img.shields.io/badge/float%2Fdouble-0-0E8A6D.svg)](#engineering-invariants)
[![Zero Heap](https://img.shields.io/badge/malloc%2Fcalloc-0-0E8A6D.svg)](#engineering-invariants)
[![License: MIT](https://img.shields.io/badge/License-MIT-334155.svg)](LICENSE)

---

## 1. Engineering Problem & Target Hardware

Lightweight micro-UAVs, miniature autonomous underwater/surface vehicles, and low-power robotic actuators frequently run on FPU-less or RAM-constrained microcontrollers (**ESP32-S3**, **STM32F103**, **RP2040**, **Cortex-M0/M3**). Standard floating-point PID/Kalman control loops suffer from three recurring embedded issues:

1. **Software-emulated floating-point latency** on integer-only MCUs and non-deterministic rounding drift across platforms.
2. **Dead-zone stalling under low asymmetric sensor loads**, where integer halving (`q >> 1`) truncates small differentials and freezes compensation.
3. **Boundary-actuation passivity violations** in discrete fluid/flow control models, where applying tangential boundary deflection across both bow and stern injects spurious net forward thrust (`Fx < 0`).

`luct-3grid-ctrl` solves these problems using a **zero-float, zero-heap ANSI C99** integer control architecture built around a static **3-Grid Fixed-Point Differential Balancer (`3 × 108 B = 324 B` raw state; `376 B` controller struct)** paired with a strictly conservative **Bow-Only Boundary Gate (`FHP-I`)** and a **Closed-Loop Integer Attitude Controller**.

---

## 2. Architecture & Engineering Invariants

### Core Components

| Module | File | Role |
| :--- | :--- | :--- |
| **3-Grid Fixed-Point Differential Balancer (`3x108B`)** | `include/luct_3grid_ctrl.h`, `src/luct_3grid_ctrl.c` | Two counter-phased `108 B` poles (`20/21` and `21/20` cadences) plus a central `108 B` differential compensator grid (`12 × 9` bytes each, `54/54` bipolar partition, strict guard row `F7 == 0x00`). |
| **C9 Parity Flow Routing** | `src/luct_3grid_ctrl.c` | Replaces lossy `q >> 1` splits with exact integer parity routing (`C9` column parity): `q_ext + q_int == q` (`0` mass loss) and non-zero `C2/C8` differential routing even at `q = 1 u`. |
| **Direct `F3/F9` Gated Link & Boundary Valve** | `src/luct_3grid_ctrl.c` | Enables direct conservative balancing across rows `F3` (upper pole) and `F9` (lower pole) below the `54 u` saturation threshold while enforcing the strict boundary valve `occA + occB <= 63` (open) vs. `>= 64` (2-tick conservative rebound). |
| **Dual-Cross 28-bit Telemetry/State Mask (`DC28`)** | `include/luct_3grid_ctrl.h`, `src/luct_3grid_ctrl.c` | 3-layer bitmask selector: `ADN20` (20 bits, low-bandwidth), `108 B` (full state), and `DC28` (`0x0FFFFFFF` over rows `F3, F9` and columns `C2, C8`, plus bit `28` flagging the `(F6, C5)` discharge intersection). |
| **Bow-Only Boundary Gate (`FHP-I`) & Closed-Loop Attitude Controller** | `src/fhp_bow_gate.c` | `120 × 36` `Z7*` hexagonal lattice gas (`1 byte/node`), strict `T0` intra-cell bit permutation to free velocity channels (`ΔP == 0`), active bow-only gate (`x <= CX`) with passive stern (`x > CX`), and closed-loop integer attitude control (`F3 - F9`, `mod 20` window, `±2 u` deadband, `±2°` conservative rotation step). |

### Compile-Time & Runtime Invariants

- **Strict ANSI C99**: compiles cleanly with `gcc -std=c99 -O3 -Wall -Wextra -Werror` (`0` warnings, `0` external dependencies).
- **Zero floating point & zero dynamic allocation**: `0` `float`/`double` variables and `0` `malloc`/`calloc`/`realloc` calls across `include/` and `src/`.
- **Exact container size**: compile-time assertion `sizeof(LuctContainer108B) == 108` (`12 × 9` bytes).
- **Exact discrete conservation**: `max|Δ| == 0` across all `3x108B` transfers, `ΔP == 0` across all FHP-I ticks and body rotations, and `F7 == 0x00` guard row untouched on every tick.
- **Simultaneous harmonic closure**: `(C9, tick mod 20, tick mod 21) == (0, 0, 0)` at `t = 420` (`lcm(20, 21)`) and raw period `1,260`.

---

## 3. Quick Start (2 Commands)

```bash
make test
make bench
```

To regenerate all CSV datasets (`data/*.csv`) and 240 DPI figures (`docs/figures/*.png`):

```bash
make export-data
python3 scripts/plot_results.py --dpi 240
```

---

## 4. Real-Silicon Benchmark & RAM Footprint

Measured directly from `./build/bench_c99` compiled with `gcc 12.2.0 -std=c99 -O3 -Wall -Wextra -Werror` on `x86_64` Linux (single-threaded, `CLOCK_MONOTONIC`, after warmup). Every number below is a direct measurement from the compiled binary.

### Static RAM Footprint (Exact `sizeof`)

| Structure | Exact Size (Decimal) | Notes |
| :--- | ---: | :--- |
| `LuctContainer108B` | `108 B` | Single `12 × 9` byte container (`54/54` bipolar partition, `F7 == 0x00`) |
| `3 × LuctContainer108B` | `324 B` | Raw state of Pole A + Pole B + Differential Compensator |
| `LuctThreeGridCtrl` | `376 B` | Complete 3-Grid fixed-point controller struct (fits in MCU L1/SRAM registers) |
| `FhpBowSystem` | `17,708 B` (`17.29 KB`) | Full `120 × 36` FHP-I lattice + obstacle masks + integrated `LuctThreeGridCtrl` |
| `FhpRunMetrics` | `64 B` | Integer fixed-point telemetry summary |

### Execution Latency & Throughput

| Benchmark Workload | Measured Iterations | Median Latency | Min Latency | P95 Latency | Median Throughput | Mean Throughput | Ledger |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **`3x108B` Differential Balancer** | `20,000` | **`0.455 µs/tick`** | `0.428 µs/tick` | `0.563 µs/tick` | **`2,197,802 ticks/s`** | `1,992,530 ticks/s` | `max\|Δ\| = 0` |
| **`FHP-I 120×36` + Bow-Only Closed-Loop** | `10,000` | **`95.787 µs/tick`** | `93.872 µs/tick` | `115.626 µs/tick` | **`10,439 ticks/s`** | `9,872 ticks/s` | `ΔP = 0, Δ3G = 0` |

---

## 5. Automated Verification Results (`./build/test_suite`)

All 5 `assert`-verified engineering tests pass with strict `Δ = 0` and `F7 = 0x00` (hexadecimal).

### Test 1 — Boundary Valve (`63` vs. `>= 64`) & `480 u` Pole Injection (`420` Ticks)

| Case | Gate Open | Crossings | Rebounds | `F6` Fires | Expelled Mass | Telemetry States | Conservation & Closure |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | :--- |
| `occA = 20 + occB = 43 = 63` | `1` | `42` | `0` | — | — | — | `max\|Δ\| = 0`, `F7 = 0x00`, `(0,0,0)` |
| `occA = 21 + occB = 42 = 63` | `1` | `42` | `0` | — | — | — | `max\|Δ\| = 0`, `F7 = 0x00`, `(0,0,0)` |
| `occA = 32 + occB = 32 = 64` | `0` | `0` | `140` | — | — | — | `max\|Δ\| = 0`, `F7 = 0x00`, `(0,0,0)` |
| `occA = 40 + occB = 30 = 70` | `0` | `0` | `140` | — | — | — | `max\|Δ\| = 0`, `F7 = 0x00`, `(0,0,0)` |
| `480 u` Direct `F6` Injection | — | — | — | `12` | `429 u` | `15` (`ADN20`) | `max\|Δ\| = 0`, `F7 = 0x00` |
| `480 u` `F3 = 8, F9 = 4` Injection | — | — | — | **`1` (`-91.7%`)** | **`28 u` (`-93.5%`)** | **`40` (`DC28`, `+166.7%`)** | `max\|Δ\| = 0`, `F7 = 0x00` |

### Test 2 — Sub-Threshold Asymmetric Balancing (`30 + 12 = 42 u < 54 u`, `420` Ticks)

| Configuration | Final Imbalance | `C2/C8` Activity | `F3/F9` Crossings | Compensator Mass | Distinct `DC28` States | Distinct `ADN20` States | Conservation |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| Baseline (`q >> 1`, no `F3/F9`) | `18 u` (frozen) | `0` | `0` | `0 u` | `3` | `2` | `max\|Δ\| = 0` |
| **Enhanced (`C9` Parity + `F3/F9`)** | **`0 u` (`-100%`)** | **`1,922`** | **`29`** | **`14 u` (range `2..14 u`)** | **`36` (`12.0×`)** | `3` | `max\|Δ\| = 0`, `(0,0,0)` |

![Sub-Threshold Differential Balancing](docs/figures/fig1_low_load_balancing.png)

### Test 3 — FHP-I (`120 × 36`, `2,400` Ticks) Symmetric Diamond Profile

| Regime | `u_mean` | `ρ_bow` | `ρ_wake` | `u_wake` | Poiseuille `R²` | Tangential Deflections | Conservation |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| Classic `180°` Bounce-Back | `0.2090` | `1.885` | `1.660` | `0.2484` | `0.9563` | `0` | `ΔP = 0, Δ3G = 0` |
| Full-Skin 3-Grid (Bow + Stern) | `0.3837` | `1.690` | `1.807` | `0.5288` | `0.9607` | `49,336` | `ΔP = 0, Δ3G = 0` |
| **Bow-Only (`x <= CX = 48`)** | **`0.3002`** | **`1.744`** | **`1.712`** | **`0.3635`** | **`0.9414`** | **`29,118` (`-41.0%`)** | `ΔP = 0, Δ3G = 0` |

![FHP-I Velocity Fields](docs/figures/fig2_fhp_bow_vs_full_skin.png)

### Test 4 — Inclined `22°` Profile Aerodynamic Audit (`2,400` Ticks)

| Regime | Streamwise Drag `Fx` | Lateral Force `\|Fy\|` | Efficiency `\|L/D\|` | Poiseuille `R²` | Mean `F3 - F9` | Physical Passivity Audit |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Classic `180°` Bounce-Back | `+3.8212` | `1.0695` | `0.2798` | `0.8840` | `0.00 u` | Passive reference |
| Full-Skin 3-Grid (Bow + Stern) | **`-2.1621`** | `4.0122` | `N/A (Fx < 0)` | `0.9834` | `+13.77 u` | **Rejected: spurious net thrust (`Fx < 0`)** |
| **Bow-Only (`x <= CX = 48`)** | **`+0.7746` (`-79.7%`)** | **`3.0531`** | **`3.9415` (`14.1×`)** | **`0.9565`** | **`+13.76 u`** | **PASS: strictly passive (`Fx > 0`)** |

![Inclined 22 deg Profile Comparison](docs/figures/fig3_asymmetric_22deg_ld.png)

### Test 5 — Closed-Loop Integer Attitude Controller (`+22° -> -18° @ t = 1,200`, `2,400` Ticks)

| Control Mode | `θ` at `t = 1,180` | `θ` at `t = 2,400` | Per-Regime `\|Fy\|_reg` | Single-Tick `Fy_RMS` | Distinct `DC28` States | Conservation |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Open-Loop (`Bow-Only`) | `+22°` (`F3 - F9 = +13.90`) | `-18°` (`F3 - F9 = -15.90`) | `2.6001` | `7.125` | `60` | `ΔP = 0, Δ3G = 0` |
| **Closed-Loop (`F3 - F9`)** | **`0°` (`[-4°, +4°]`)** | **`-2°` (`[-4°, +4°]`)** | **`0.5520` (`-78.8%`)** | `7.537` | **`322` (`5.37×`)** | `ΔP = 0, Δ3G = 0` |

![Closed-Loop Attitude Control](docs/figures/fig4_closed_loop_f3_f9.png)

---

## 6. Repository Layout

```text
luct-3grid-ctrl/
├── include/
│   └── luct_3grid_ctrl.h         # Public ANSI C99 API & static structs (0 float, 0 malloc)
├── src/
│   ├── luct_3grid_ctrl.c         # 3x108B balancer, C9 parity split, F3/F9 link, DC28 mask
│   └── fhp_bow_gate.c            # FHP-I Z7* 120x36 lattice, Bow-Only gate, closed-loop controller
├── tests/
│   └── test_suite.c              # 5 assert-verified tests + CSV exporter
├── benchmarks/
│   └── bench_c99.c               # Real-silicon latency & RAM footprint benchmark
├── scripts/
│   └── plot_results.py           # Zero-dependency 240 DPI PNG figure generator
├── docs/
│   └── figures/                  # Generated 240 DPI PNG figures (fig1..fig4)
├── .github/workflows/
│   └── ci.yml                    # GitHub Actions strict C99 CI
├── Makefile                      # all, test, bench, export-data, clean
├── LICENSE                       # MIT License
└── README.md
```

---

## 7. Declared Engineering Limits

1. **2D Lattice-Gas Regime (FHP-I)**: The fluid verification harness models a 2D hexagonal `Z7*` lattice gas (`120 × 36`, low Reynolds number, `1 byte/node`). Real 3D compressible/turbulent aerodynamics require hardware-in-the-loop sensor calibration rather than direct extrapolation of FHP-I force coefficients.
2. **Quantized 1-LSB Limit Cycle**: With a discrete `±2°` rotation step and integer `±2 u` deadband sampled every `20` ticks, steady-state trim exhibits a bounded 1-step limit cycle (`0° / -2°`), and raw single-tick lattice collision impulse RMS (`Fy_RMS = 7.537`) reflects discrete lattice shot noise plus step-reallocation transients even while per-regime mean lateral bias drops by `78.8%` (`2.6001 -> 0.5520`).
3. **Host vs. MCU Timing**: The `0.455 µs/tick` (`3x108B`) and `95.787 µs/tick` (`FHP-I`) measurements are real single-threaded `x86_64` C99 `-O3` timings. Cycle counts on Cortex-M3 (`STM32F103 @ 72 MHz`), `RP2040 @ 133 MHz`, or `ESP32-S3 @ 240 MHz` scale linearly with integer ALU/memory bandwidth and should be profiled with on-chip `DWT->CYCCNT` / `esp_timer_get_time()` prior to hard-real-time deployment.

---

## License

Released under the [MIT License](LICENSE).
