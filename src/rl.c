#include "rl.h"

// here we choose (13, 17, 5) as the shift parameters because it achieves the maximum period of 2^32 - 1 (Marsaglia proved it)
static inline uint32_t xorshift32(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

// returns a uniform random number in [0, 1)
static inline double rand_uniform(uint32_t *state) {
    return (double)(xorshift32(state) & 0x00FFFFFFu) / (double)0x01000000u;
}

static inline int queue_bucket(int cars) {
    if (cars <= 0)  return 0;
    if (cars <= 4)  return 1;
    if (cars <= 10) return 2;
    return 3;
}

int rl_encode_state(const GridWorld *w, int inter_idx) {
    const Intersection *inter = &w->intersections[inter_idx];

    int ns_cars = 0;
    if (inter->in_roads[0] >= 0) ns_cars += w->roads[inter->in_roads[0]].count;
    if (inter->in_roads[1] >= 0) ns_cars += w->roads[inter->in_roads[1]].count;

    int ew_cars = 0;
    if (inter->in_roads[2] >= 0) ew_cars += w->roads[inter->in_roads[2]].count;
    if (inter->in_roads[3] >= 0) ew_cars += w->roads[inter->in_roads[3]].count;

    int spillback = 0;
    for (int d = 0; d < 4; d++) {
        int r_idx = inter->out_roads[d];
        if (r_idx >= 0 && w->roads[r_idx].spillback_full) {
            spillback = 1;
            break;
        }   
    }    

    int ns_queue = queue_bucket(ns_cars);
    int ew_queue = queue_bucket(ew_cars);

    return (ns_queue << 3) | (ew_queue << 1) | spillback;
}

double rl_compute_reward(const GridWorld *w, int inter_idx) {
    const Intersection *inter = &w->intersections[inter_idx];

    int total_waiting = 0;
    for (int d = 0; d < 4; d++) {
        int r_idx = inter->in_roads[d];
        if (r_idx >= 0) {
            total_waiting += w->roads[r_idx].count;
        }
    }

    double reward = -(double)total_waiting;

    // penalize feeding traffic into an already jammed downstream road
    int active_start = (inter->phase == 0) ? 0 : 2; //0: NS, 2: EW
    for (int d = active_start; d < active_start + 2; d++) {
        int out_idx = inter->out_roads[d];
        if (out_idx >= 0 && w->roads[out_idx].spillback_full) {
            reward -= 10.0;
        }
    }

    return reward;
}

// Bellman update and epsilon-greedy action selection
void rl_update_and_act(Intersection *inter, int next_state, double reward) {
    int s = inter->prev_state;
    int a = inter->phase;

    double max_next_q = inter->q_table[next_state][0];
    if (inter->q_table[next_state][1] > max_next_q) {
        max_next_q = inter->q_table[next_state][1];
    }

    double td_target = reward + RL_GAMMA * max_next_q;
    inter->q_table[s][a] += RL_ALPHA * (td_target - inter->q_table[s][a]);

    // Epsilon-greedy action selection using private per-intersection RNG
    int next_action;
    if (rand_uniform(&inter->rng_state) < RL_EPSILON) {
        next_action = (int)(xorshift32(&inter->rng_state) & 1u); //explore : random action
    } else {
        next_action = (inter->q_table[next_state][1] > inter->q_table[next_state][0]) ? 1 : 0; //exploit : best action
    }

    inter->prev_state = next_state;
    inter->phase = next_action;
}