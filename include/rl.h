#ifndef RL_H
#define RL_H

#include "traffic.h"

int rl_encode_state(const GridWorld *w, int inter_idx); // GridWorld is immutable, so we can pass a const pointer
double rl_compute_reward(const GridWorld *w, int inter_idx);
void rl_update_and_act(Intersection *inter, int next_state, double reward);

#endif