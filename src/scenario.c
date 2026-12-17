#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "scenario.h"

// Local deterministic PRNG for reproducible vehicle spawning
static inline uint32_t scen_rng(uint32_t *state) {
    uint32_t x = *state;
    if (x == 0) x = 2463534242u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static inline double scen_uniform(uint32_t *state) {
    return (double)(scen_rng(state) >> 8) / 16777216.0;
}

void scenario_populate(GridWorld *w) {
    int n = w->cfg.grid_n;
    int total_cars = w->cfg.num_vehicles;
    int max_possible = w->num_roads * (MAX_LANE_CAP - 1);

    if (total_cars > max_possible) {
        fprintf(stderr, "Clamping num_vehicles from %d to max capacity %d\n",
                total_cars, max_possible);
        total_cars = max_possible;
    }

    // Compute per-road spawn weights based on scenario type
    double *weights = malloc((size_t)w->num_roads * sizeof(double));
    if (!weights) {
        fprintf(stderr, "Failed to allocate scenario weights\n");
        exit(1);
    }

    double center = 0.5 * (double)(n - 1);
    double sigma = fmax(1.0, (double)n * 0.25);
    double weight_sum = 0.0;

    for (int r = 0; r < w->num_roads; r++) {
        if (w->cfg.scenario == SCENARIO_HOTSPOT) {
            int dst = w->roads[r].to_node;
            double dr = (double)w->intersections[dst].row - center;
            double dc = (double)w->intersections[dst].col - center;
            double dist_sq = dr * dr + dc * dc;
            // Gaussian peak in downtown center + baseline suburban traffic 
            weights[r] = 0.15 + exp(-dist_sq / (2.0 * sigma * sigma));
        } else { // SCEN_UNIFORM
            weights[r] = 1.0;
        }
        weight_sum += weights[r];
    }

    // Distribute vehicles across roads proportionally to weights
    int *target_counts = calloc((size_t)w->num_roads, sizeof(int));
    if (!target_counts) {
        fprintf(stderr, "Failed to allocate target_counts\n");
        free(weights);
        exit(1);
    }

    uint32_t rng = w->cfg.seed ^ 0x9E3779B9u;
    int assigned = 0;

    // First pass: deterministic floor allocation
    for (int r = 0; r < w->num_roads && assigned < total_cars; r++) {
        int share = (int)((weights[r] / weight_sum) * (double)total_cars);
        if (share > MAX_LANE_CAP - 1) share = MAX_LANE_CAP - 1;
        target_counts[r] = share;
        assigned += share;
    }

    // Second pass: distribute remaining cars via weighted random draws 
    while (assigned < total_cars) {
        double pick = scen_uniform(&rng) * weight_sum;
        double acc = 0.0;
        int chosen = w->num_roads - 1;
        for (int r = 0; r < w->num_roads; r++) {
            acc += weights[r];
            if (pick <= acc) {
                chosen = r;
                break;
            }
        }
        if (target_counts[chosen] < MAX_LANE_CAP - 1) {
            target_counts[chosen]++;
            assigned++;
        }
    }

    // Spawn vehicles front-to-back on each road with safe spacing
    int next_id = 1;
    for (int r = 0; r < w->num_roads; r++) {
        Road *rd = &w->roads[r];
        int k = target_counts[r];
        if (k <= 0) continue;

        double spacing = (ROAD_LENGTH - 5.0) / (double)k;
        if (spacing < 5.0) spacing = 5.0;

        for (int i = 0; i < k; i++) {
            Vehicle v;
            v.id = next_id++;
            // Place index 0 closest to stop line, descending backward
            v.pos = (ROAD_LENGTH - 3.0) - (double)i * spacing;
            if (v.pos < 0.0) v.pos = 0.0;
            v.vel = 0.0;
            v.next_turn = (int)(scen_rng(&rng) % 3u);
            rd->vehicles[rd->count++] = v;
        }
        rd->spillback_full = (rd->count >= MAX_LANE_CAP - 1) ? 1 : 0;
    }

    free(target_counts);
    free(weights);
}