#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

typedef enum {
    SCENARIO_UNIFORM = 0,
    SCENARIO_HOTSPOT = 1
} ScenarioType;

typedef enum {
    SCHED_STATIC  = 0,
    SCHED_DYNAMIC = 1
} SchedStrategy;

typedef struct {
    int grid_n;             // N x N intersections
    int num_vehicles;       // Total vehicles spawned
    int num_steps;          // Total simulation steps
    int num_threads;        // Worker threads (1 for sequential)
    int chunk_size;         // Chunk size for dynamic atomic counter
    uint32_t seed;          // Base deterministic RNG seed
    ScenarioType scenario;  // Uniform vs CBD hotspot
    SchedStrategy strategy; // Static rows vs dynamic atomic chunks
    int verify;             // 1 = print deterministic state checksum
} SimConfig;

// Traffic & IDM Physics Constants
#define MAX_LANE_CAP 32
#define ROAD_LENGTH 100.0
#define DT 0.5
#define V_MAX 15.0
#define IDM_A 2.0 // Acceleration
#define IDM_B 3.0 // Comfortable braking
#define IDM_S0 2.0  // Minimum gap between vehicles
#define IDM_T 1.2 // Safe time headway

// Tabular Q-Learning Constants
#define NUM_STATES 32 // (NS_queue[4] x EW_queue[4] x spillback[2])
#define NUM_ACTIONS 2 // 0: NS-Green, 1: EW-Green
#define RL_ALPHA 0.1
#define RL_GAMMA 0.9
#define RL_EPSILON 0.1

#endif