#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "traffic.h"
#include "rl.h"

void world_init(GridWorld *w, SimConfig cfg) {
    w->cfg = cfg;
    int n = cfg.grid_n;
    w->num_intersections = n * n;
    w->num_roads = 4 * n * (n - 1); // Directed edges between horizontal and vertical neighbors: 4N(N - 1)

    w->intersections = calloc((size_t)w->num_intersections, sizeof(Intersection));
    w->roads = calloc((size_t)w->num_roads, sizeof(Road));
    if (!w->intersections || !w->roads) {
        fprintf(stderr, "Failed to allocate GridWorld memory\n");
        exit(1);
    }

    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++) {
            int idx = r * n + c;
            Intersection *inter = &w->intersections[idx];
            inter->id = idx;
            inter->row = r;
            inter->col = c;
            inter->phase = (r + c) & 1;
            inter->prev_state = 0;
            inter->rng_state = cfg.seed ^ (uint32_t)(idx + 1);
            for (int d = 0; d < 4; d++) {
                inter->in_roads[d] = -1;
                inter->out_roads[d] = -1;
            }
        }
    }

    //directed roads: dir 0=N (up), 1=S (down), 2=E (right), 3=W (left)
    int road_id = 0;
    const int dr[4] = {-1, 1, 0, 0}; // row offsets for N, S, E, W
    const int dc[4] = {0, 0, 1, -1}; // column offsets for N, S, E, W

    for (int r = 0; r < n; r++) {
        for (int c = 0; c < n; c++) {
            int u = r * n + c; // intersection index
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d]; // neighbor row
                int nc = c + dc[d]; // neighbor column
                if (nr >= 0 && nr < n && nc >= 0 && nc < n) {
                    int v = nr * n + nc;
                    Road *rd = &w->roads[road_id];
                    rd->id = road_id;
                    rd->from_node = u;
                    rd->to_node = v;
                    rd->dir = d;
                    rd->count = 0;
                    rd->spillback_full = 0;
                    rd->incoming_count = 0;
                    pthread_mutex_init(&rd->lock, NULL);

                    w->intersections[u].out_roads[d] = road_id;
                    w->intersections[v].in_roads[d] = road_id;
                    road_id++;
                }
            }
        }
    }
}

void world_free(GridWorld *w) {
    if (w->roads) {
        for (int i = 0; i < w->num_roads; i++) {
            pthread_mutex_destroy(&w->roads[i].lock);
        }
        free(w->roads);
    }
    free(w->intersections);
    w->roads = NULL;
    w->intersections = NULL;
}

void step_decide_intersection(GridWorld *w, int inter_idx) {
    int next_state = rl_encode_state(w, inter_idx);
    double reward = rl_compute_reward(w, inter_idx);
    rl_update_and_act(&w->intersections[inter_idx], next_state, reward);
}

static inline int pick_outgoing_road(const Intersection *inter, int in_dir, int turn) {  //turn (next turn): 0=straight, 1=left, 2=right
                                                                                        // in_dir: 0=N, 1=S, 2=E, 3=W (where vehicle is going to)
    static const int straight[4] = {0, 1, 2, 3};
    static const int left[4] = {3, 2, 0, 1};
    static const int right[4] = {2, 3, 1, 0};

    int candidates[3];
    if (turn == 1) { //backup order: left, straight, right
        candidates[0] = left[in_dir];
        candidates[1] = straight[in_dir]; 
        candidates[2] = right[in_dir];
    } else if (turn == 2) { //backup order: right, straight, left
        candidates[0] = right[in_dir];
        candidates[1] = straight[in_dir];
        candidates[2] = left[in_dir];
    } else { //backup order: straight, right, left
        candidates[0] = straight[in_dir];
        candidates[1] = right[in_dir];
        candidates[2] = left[in_dir];
    }

    for (int i = 0; i < 3; i++) {
        int r_idx = inter->out_roads[candidates[i]];
        if (r_idx >= 0) return r_idx;
    }
    // Dead-end corner fallback: U-turn back along opposite direction
    static const int reverse[4] = {1, 0, 3, 2};
    return inter->out_roads[reverse[in_dir]];
}

//phase 2 of the process 
void step_move_road(GridWorld *w, int road_idx, int use_locks) {
    Road *rd = &w->roads[road_idx];
    if (rd->count == 0) return;

    // check traffic light state at destination intersection 
    Intersection *dest_inter = &w->intersections[rd->to_node];
    int has_green = ((rd->dir <= 1 && dest_inter->phase == 0) || (rd->dir >= 2 && dest_inter->phase == 1));

    int kept = 0; //for tracking vehicles that remain on the road moving  
    for (int i = 0; i < rd->count; i++) {
        Vehicle v = rd->vehicles[i];

        // Gap to vehicle immediately ahead (or stop line if front vehicle)
        double gap;
        double delta_v;
        if (kept > 0) { //following another vehicle
            gap = rd->vehicles[kept - 1].pos - v.pos - 4.5; // distance between this car's front bumper and the car ahead
            delta_v = v.vel - rd->vehicles[kept - 1].vel;
        } else {
            gap = ROAD_LENGTH - v.pos; //distance to the stop line
            delta_v = v.vel; // Treat red light as stationary obstacle
        }
        if (gap < 0.1) gap = 0.1;

        // Simplified Intelligent Driver Model (IDM) acceleration
        double s_star = IDM_S0 + v.vel * IDM_T +
                        (v.vel * delta_v) / (2.0 * sqrt(IDM_A * IDM_B));
        if (s_star < IDM_S0) s_star = IDM_S0;

        double free_term = 1.0 - pow(v.vel / V_MAX, 4.0);
        double int_term = (s_star / gap) * (s_star / gap);
        double acc = IDM_A * (free_term - int_term);

        v.vel += acc * DT;
        if (v.vel < 0.0) v.vel = 0.0;
        if (v.vel > V_MAX) v.vel = V_MAX;

        // If front vehicle has green light and clear downstream road, allow free approach
        if (kept == 0 && has_green && (ROAD_LENGTH - v.pos) < 15.0) {
            v.vel = fmin(V_MAX, v.vel + IDM_A * DT);
        }

        v.pos += v.vel * DT;

        // Check if front vehicle reaches intersection stop line
        if (kept == 0 && v.pos >= ROAD_LENGTH) {
            if (has_green) {
                int next_r_idx = pick_outgoing_road(dest_inter, rd->dir, v.next_turn);
                if (next_r_idx >= 0) {
                    Road *next_rd = &w->roads[next_r_idx];
                    int transferred = 0;

                    if (use_locks) pthread_mutex_lock(&next_rd->lock); // two threads may try to transfer vehicles into the same downstream road, so we need to lock it
                    if (!next_rd->spillback_full &&
                        (next_rd->count + next_rd->incoming_count) < MAX_LANE_CAP - 1) {
                        v.pos = 0.0;
                        v.next_turn = (v.next_turn + 1) % 3;
                        next_rd->incoming[next_rd->incoming_count++] = v;
                        transferred = 1;
                    }
                    if (use_locks) pthread_mutex_unlock(&next_rd->lock);

                    if (transferred) {
                        continue; // Vehicle left current road cleanly
                    }
                }
            }
            // Blocked by red light or downstream spillback: hold at stop line
            v.pos = ROAD_LENGTH - 0.1;
            v.vel = 0.0;
        } else if (kept > 0 && v.pos >= rd->vehicles[kept - 1].pos - 4.5) {
            v.pos = rd->vehicles[kept - 1].pos - 4.5;
            v.vel = fmin(v.vel, rd->vehicles[kept - 1].vel);
        }

        rd->vehicles[kept++] = v;
    }

    rd->count = kept;
}

// phase 3 of the process: merge incoming vehicles into the road's main vehicle buffer
void step_merge_road(GridWorld *w, int road_idx) {
    Road *rd = &w->roads[road_idx];

    if (rd->incoming_count > 0) {
        // Insertion sort incoming buffer by Vehicle.id for bit-for-bit determinism
        for (int i = 1; i < rd->incoming_count; i++) {
            Vehicle key = rd->incoming[i];
            int j = i - 1;
            while (j >= 0 && rd->incoming[j].id > key.id) {
                rd->incoming[j + 1] = rd->incoming[j];
                j--;
            }
            rd->incoming[j + 1] = key;
        }

        for (int i = 0; i < rd->incoming_count; i++) {
            if (rd->count < MAX_LANE_CAP) {
                Vehicle v = rd->incoming[i];
                if (rd->count > 0 && v.pos >= rd->vehicles[rd->count - 1].pos - 4.5) {
                    v.pos = fmax(0.0, rd->vehicles[rd->count - 1].pos - 4.5);
                }
                rd->vehicles[rd->count++] = v;
            }
        }
        rd->incoming_count = 0;
    }

    rd->spillback_full = (rd->count >= MAX_LANE_CAP - 1) ? 1 : 0;
}

// Compute a simple checksum of the world state for debugging and verification (seq_checksum=par_checksum)
uint64_t world_checksum(const GridWorld *w) {
    uint64_t hash = 1469598103934665603ULL; // FNV-1a 64-bit offset basis
    for (int i = 0; i < w->num_intersections; i++) {
        hash ^= (uint64_t)w->intersections[i].phase;
        hash *= 1099511628211ULL;
    }
    for (int r = 0; r < w->num_roads; r++) {
        const Road *rd = &w->roads[r];
        hash ^= (uint64_t)rd->count;
        hash *= 1099511628211ULL;
        for (int v = 0; v < rd->count; v++) {
            hash ^= (uint64_t)rd->vehicles[v].id;
            hash *= 1099511628211ULL;
            hash ^= (uint64_t)(rd->vehicles[v].pos * 1000.0);
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

//average number of cars sitting on each road segment across the entire city grid.
double world_avg_queue(const GridWorld *w) {
    long total = 0;
    for (int r = 0; r < w->num_roads; r++) {
        total += w->roads[r].count;
    }
    return (double)total / (double)w->num_roads;
}