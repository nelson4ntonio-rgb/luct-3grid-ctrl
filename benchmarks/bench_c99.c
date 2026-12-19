/**
 * @file bench_c99.c
 * @brief Real-silicon latency and RAM footprint benchmark for the C99
 *        3-Grid Fixed-Point Differential Balancer (3x108B) and the
 *        FHP-I 120x36 Bow-Only Gate + Closed-Loop Attitude Controller.
 *
 * Uses clock_gettime(CLOCK_MONOTONIC) with zero floating-point arithmetic,
 * zero malloc, warmup cycles, and >= 10,000 measured iterations.
 */

#define _POSIX_C_SOURCE 199309L

#include "luct_3grid_ctrl.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define BENCH_3GRID_WARMUP   2000u
#define BENCH_3GRID_ITERS   20000u
#define BENCH_FHP_WARMUP      500u
#define BENCH_FHP_ITERS     10000u

static uint64_t samples_3grid_ns[BENCH_3GRID_ITERS];
static uint64_t samples_fhp_ns[BENCH_FHP_ITERS];
static FhpBowSystem bench_fhp;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int cmp_u64(const void *a, const void *b)
{
    uint64_t va = *(const uint64_t *)a;
    uint64_t vb = *(const uint64_t *)b;
    if (va < vb) {
        return -1;
    }
    if (va > vb) {
        return 1;
    }
    return 0;
}

static void print_us_from_ns(uint64_t ns)
{
    uint64_t whole = ns / 1000ULL;
    uint64_t frac  = ns % 1000ULL;
    printf("%lu.%03lu us", (unsigned long)whole, (unsigned long)frac);
}

int main(int argc, char **argv)
{
    LuctThreeGridCtrl ctrl;
    uint32_t i;
    uint64_t t0, t1, total_3g_ns, total_fhp_ns;
    uint64_t med_3g_ns, min_3g_ns, p95_3g_ns, tps_3g_med, tps_3g_mean;
    uint64_t med_fhp_ns, min_fhp_ns, p95_fhp_ns, tps_fhp_med, tps_fhp_mean;
    volatile uint32_t sink = 0u;
    int export_csv = 0;

    for (i = 1u; i < (uint32_t)argc; ++i) {
        if (strcmp(argv[i], "--export-csv") == 0) {
            export_csv = 1;
        }
    }

    printf("===================================================================\n");
    printf("LUCT C99 Real-Silicon Latency & RAM Footprint Benchmark (-O3)\n");
    printf("===================================================================\n");
    printf("RAM Footprint (exact sizeof):\n");
    printf("  sizeof(LuctContainer108B) = %6lu B\n", (unsigned long)sizeof(LuctContainer108B));
    printf("  3 x LuctContainer108B     = %6lu B\n", (unsigned long)(3u * sizeof(LuctContainer108B)));
    printf("  sizeof(LuctThreeGridCtrl) = %6lu B\n", (unsigned long)sizeof(LuctThreeGridCtrl));
    printf("  sizeof(FhpBowSystem)      = %6lu B (%lu.%02lu KB)\n",
           (unsigned long)sizeof(FhpBowSystem),
           (unsigned long)(sizeof(FhpBowSystem) / 1024u),
           (unsigned long)(((sizeof(FhpBowSystem) % 1024u) * 100u) / 1024u));
    printf("  sizeof(FhpRunMetrics)     = %6lu B\n", (unsigned long)sizeof(FhpRunMetrics));

    /* --- Benchmark A: Isolated 3x108B Differential Balancer (20,000 iters) --- */
    luct_3grid_init(&ctrl, LUCT_ROUTE_C9_F3F9, 30u, 12u);
    for (i = 0u; i < BENCH_3GRID_WARMUP; ++i) {
        luct_3grid_step(&ctrl);
    }

    total_3g_ns = 0ULL;
    for (i = 0u; i < BENCH_3GRID_ITERS; ++i) {
        t0 = now_ns();
        luct_3grid_step(&ctrl);
        t1 = now_ns();
        samples_3grid_ns[i] = (t1 >= t0) ? (t1 - t0) : 0ULL;
        total_3g_ns += samples_3grid_ns[i];
        sink ^= luct_read_dc28(&ctrl.grid[LUCT_GRID_COMPENSATOR],
                               (uint8_t)(ctrl.f6_fired_mask & 1u));
    }

    qsort(samples_3grid_ns, BENCH_3GRID_ITERS, sizeof(uint64_t), cmp_u64);
    min_3g_ns = samples_3grid_ns[0];
    med_3g_ns = samples_3grid_ns[BENCH_3GRID_ITERS / 2u];
    p95_3g_ns = samples_3grid_ns[(BENCH_3GRID_ITERS * 95u) / 100u];
    tps_3g_med  = (med_3g_ns > 0ULL) ? (1000000000ULL / med_3g_ns) : 0ULL;
    tps_3g_mean = (total_3g_ns > 0ULL)
                  ? (((uint64_t)BENCH_3GRID_ITERS * 1000000000ULL) / total_3g_ns)
                  : 0ULL;

    /* --- Benchmark B: Full FHP-I 120x36 + Bow-Only Gate + Closed-Loop (10,000 iters) --- */
    fhp_bow_init(&bench_fhp, FHP_SKIN_BOW_ONLY, 22, 1u, 0xCAFEBABEu);
    for (i = 0u; i < BENCH_FHP_WARMUP; ++i) {
        fhp_bow_step(&bench_fhp);
    }

    total_fhp_ns = 0ULL;
    for (i = 0u; i < BENCH_FHP_ITERS; ++i) {
        t0 = now_ns();
        fhp_bow_step(&bench_fhp);
        t1 = now_ns();
        samples_fhp_ns[i] = (t1 >= t0) ? (t1 - t0) : 0ULL;
        total_fhp_ns += samples_fhp_ns[i];
        sink ^= (uint32_t)bench_fhp.theta_deg;
    }

    qsort(samples_fhp_ns, BENCH_FHP_ITERS, sizeof(uint64_t), cmp_u64);
    min_fhp_ns = samples_fhp_ns[0];
    med_fhp_ns = samples_fhp_ns[BENCH_FHP_ITERS / 2u];
    p95_fhp_ns = samples_fhp_ns[(BENCH_FHP_ITERS * 95u) / 100u];
    tps_fhp_med  = (med_fhp_ns > 0ULL) ? (1000000000ULL / med_fhp_ns) : 0ULL;
    tps_fhp_mean = (total_fhp_ns > 0ULL)
                   ? (((uint64_t)BENCH_FHP_ITERS * 1000000000ULL) / total_fhp_ns)
                   : 0ULL;

    printf("\nLatency Measurements (after warmup, single-threaded C99 -O3):\n");
    printf("  [A] 3x108B Balancer (%lu iters):\n", (unsigned long)BENCH_3GRID_ITERS);
    printf("      Median: "); print_us_from_ns(med_3g_ns);
    printf("/tick | Min: "); print_us_from_ns(min_3g_ns);
    printf("/tick | P95: "); print_us_from_ns(p95_3g_ns);
    printf("/tick\n");
    printf("      Throughput (median-based): %lu ticks/s | (mean-based): %lu ticks/s\n",
           (unsigned long)tps_3g_med, (unsigned long)tps_3g_mean);

    printf("  [B] FHP-I 120x36 + Bow-Only Closed-Loop (%lu iters):\n", (unsigned long)BENCH_FHP_ITERS);
    printf("      Median: "); print_us_from_ns(med_fhp_ns);
    printf("/tick | Min: "); print_us_from_ns(min_fhp_ns);
    printf("/tick | P95: "); print_us_from_ns(p95_fhp_ns);
    printf("/tick\n");
    printf("      Throughput (median-based): %lu ticks/s | (mean-based): %lu ticks/s\n",
           (unsigned long)tps_fhp_med, (unsigned long)tps_fhp_mean);
    printf("  [Ledger] sink=0x%08lx | 3G_max_delta=%ld | FHP_max_delta=%ld\n",
           (unsigned long)sink,
           (long)ctrl.max_abs_delta,
           (long)bench_fhp.max_particle_delta);

    if (export_csv) {
        FILE *fp = fopen("data/benchmark_c99.csv", "w");
        if (fp) {
            fprintf(fp, "component,iters,sizeof_bytes,median_ns,min_ns,p95_ns,ticks_per_sec_median,ticks_per_sec_mean\n");
            fprintf(fp, "three_grid_3x108b,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    (unsigned long)BENCH_3GRID_ITERS,
                    (unsigned long)sizeof(LuctThreeGridCtrl),
                    (unsigned long)med_3g_ns, (unsigned long)min_3g_ns, (unsigned long)p95_3g_ns,
                    (unsigned long)tps_3g_med, (unsigned long)tps_3g_mean);
            fprintf(fp, "fhp_120x36_bow_closed_loop,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                    (unsigned long)BENCH_FHP_ITERS,
                    (unsigned long)sizeof(FhpBowSystem),
                    (unsigned long)med_fhp_ns, (unsigned long)min_fhp_ns, (unsigned long)p95_fhp_ns,
                    (unsigned long)tps_fhp_med, (unsigned long)tps_fhp_mean);
            fclose(fp);
        }
    }

    return 0;
}
