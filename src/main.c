#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "config.h"
#include "traffic.h"
#include "sync.h"

void scenario_populate(GridWorld *w);

static void print_usage(const char *prog) {
    printf("Usage: %s [options]\n", prog);
    printf("Options:\n");
    printf("  -n <size>     Grid size N (N x N intersections, default: 16)\n");
    printf("  -v <vehicles> Total number of vehicles (default: 4000)\n");
    printf("  -s <steps>    Number of simulation steps (default: 500)\n");
    printf("  -t <threads>  Number of Pthreads workers (default: 4)\n");
    printf("  --hotspot     Use Gaussian downtown hotspot scenario (default: uniform)\n");
    printf("  --verify      Run sequential baseline too and verify FNV-1a checksum parity\n");
    printf("  --seed <val>  RNG seed (default: 42)\n");
    printf("  -h, --help    Show this help message\n");
}

int main(int argc, char **argv) {
    SimConfig cfg;
    cfg.grid_n = 16;
    cfg.num_vehicles = 4000;
    cfg.num_steps = 500;
    cfg.num_threads = 4;
    cfg.scenario = SCENARIO_UNIFORM;
    cfg.seed = 42;
    int verify = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-n") == 0 && i + 1 < argc) {
            cfg.grid_n = atoi(argv[++i]);
        } else if (strcmp(argv[i], "-v") == 0 && i + 1 < argc) {
            cfg.num_vehicles = atoi(argv[++i]);
        } else if (strcmp(argv[i], "-s") == 0 && i + 1 < argc) {
            cfg.num_steps = atoi(argv[++i]);
        } else if (strcmp(argv[i], "-t") == 0 && i + 1 < argc) {
            cfg.num_threads = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            cfg.seed = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--hotspot") == 0) {
            cfg.scenario = SCENARIO_HOTSPOT;
        } else if (strcmp(argv[i], "--verify") == 0) {
            verify = 1;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    printf("=== Parallel Urban Traffic Simulator ===\n");
    printf("Grid: %dx%d | Vehicles: %d | Steps: %d | Threads: %d | Scenario: %s | Seed: %u\n",
           cfg.grid_n, cfg.grid_n, cfg.num_vehicles, cfg.num_steps, cfg.num_threads,
           cfg.scenario == SCENARIO_HOTSPOT ? "hotspot" : "uniform", cfg.seed);

    double seq_sec = 0.0;
    uint64_t seq_chk = 0;
    double seq_avg_q = 0.0;

    if (verify || cfg.num_threads <= 1) {
        GridWorld w_seq;
        world_init(&w_seq, cfg);
        scenario_populate(&w_seq);
        run_sequential_sim(&w_seq, &seq_sec);
        seq_chk = world_checksum(&w_seq);
        seq_avg_q = world_avg_queue(&w_seq);
        world_free(&w_seq);

        printf("[SEQ] Time: %8.2f ms | AvgQueue: %.4f | Checksum: 0x%016llx\n",
               seq_sec * 1000.0, seq_avg_q, (unsigned long long)seq_chk);
    }

    if (cfg.num_threads > 1) {
        double par_sec = 0.0;
        double bar_sec = 0.0;

        GridWorld w_par;
        world_init(&w_par, cfg);
        scenario_populate(&w_par);
        run_parallel_sim(&w_par, &par_sec, &bar_sec);
        uint64_t par_chk = world_checksum(&w_par);
        double par_avg_q = world_avg_queue(&w_par);
        world_free(&w_par);

        printf("[PAR] Time: %8.2f ms | BarrierAvg: %6.2f ms | AvgQueue: %.4f | Checksum: 0x%016llx (T=%d)\n",
               par_sec * 1000.0, bar_sec * 1000.0, par_avg_q,
               (unsigned long long)par_chk, cfg.num_threads);

        if (verify) {
            double speedup = (par_sec > 0.0) ? (seq_sec / par_sec) : 0.0;
            printf("Speedup: %.2fx | Determinism: %s\n",
                   speedup, (seq_chk == par_chk) ? "PASS (exact match)" : "FAIL (mismatch!)");
        }
    }

    return 0;
}