#ifndef SYNC_H
#define SYNC_H

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <pthread.h>
#include "traffic.h"

typedef struct {
    GridWorld *world;
    pthread_barrier_t barrier_decide;
    pthread_barrier_t barrier_move;
    pthread_barrier_t barrier_merge;

    // Shared atomic counters for Dynamic Scheduling
    int next_inter_idx;
    int next_road_idx;

    // Timing breakdown for report analysis
    double barrier_wait_time;
} ParContext;

typedef struct {
    int tid;
    ParContext *ctx;
} ThreadArg;

void run_sequential_sim(GridWorld *w, double *elapsed_sec);
void run_parallel_sim(GridWorld *w, double *elapsed_sec, double *barrier_sec);

#endif