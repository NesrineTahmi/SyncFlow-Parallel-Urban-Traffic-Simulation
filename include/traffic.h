#ifndef TRAFFIC_H
#define TRAFFIC_H

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <pthread.h>
#include "config.h"

typedef struct {
    int id;
    double pos;             // Position along current road [0, ROAD_LENGTH]
    double vel;             // Current velocity (m/s)
    int next_turn;          // 0: straight, 1: left, 2: right
} Vehicle;

typedef struct {
    int id;
    int from_node;
    int to_node;
    int dir; // 0: N, 1: S, 2: E, 3: W
    Vehicle vehicles[MAX_LANE_CAP];
    int count;
    int spillback_full;  // 1 if count >= MAX_LANE_CAP - 1

    // Parallel handoff buffer (move -> merge -> next road)
    Vehicle incoming[MAX_LANE_CAP];
    int incoming_count;
    pthread_mutex_t lock;
} Road;

typedef struct {
    int id;
    int row, col;
    int in_roads[4]; // Indices into global roads array (-1 if boundary)
    int out_roads[4];
    int phase; // 0: NS-Green, 1: EW-Green
    int prev_state;   
    uint32_t rng_state;     // Per-intersection deterministic PRNG (seed ^ id)
    double q_table[NUM_STATES][NUM_ACTIONS];
} Intersection;

typedef struct {
    SimConfig cfg;
    int num_intersections;
    int num_roads;
    Intersection *intersections;
    Road *roads;
} GridWorld;

void world_init(GridWorld *w, SimConfig cfg);
void world_free(GridWorld *w);
void scenario_spawn_vehicles(GridWorld *w);
uint64_t world_checksum(const GridWorld *w);
double world_avg_queue(const GridWorld *w);

// Shared per-element kernels used by both sim_seq and sim_par
void step_decide_intersection(GridWorld *w, int inter_idx);
void step_move_road(GridWorld *w, int road_idx, int use_locks);
void step_merge_road(GridWorld *w, int road_idx);

#endif