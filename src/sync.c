#define _POSIX_C_SOURCE 200809L
#include <stdlib.h>
#include <stdio.h>
#include <time.h>
#include <pthread.h>
#include "sync.h"
#include "rl.h"
#include "traffic.h"

typedef struct {
    int tid;
    int num_threads;
    int num_steps;
    GridWorld *world;
    pthread_barrier_t *bar_decide;
    pthread_barrier_t *bar_move;
    pthread_barrier_t *bar_merge;
    double bar_wait_sec;
} WorkerArgs;

// returns elapsed time in milliseconds, it is unaffected by system clock changes, making it reliable for benchmarking.
static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

// Compute contiguous block range [start, end) for worker tid, elements could be intersections or roads
static void block_range(int total, int tid, int nthreads, int *start, int *end) {
    int base = total / nthreads;
    int rem = total % nthreads;
    *start = tid * base + (tid < rem ? tid : rem);
    *end = *start + base + (tid < rem ? 1 : 0);
}

static void *worker_fn(void *arg) {
    WorkerArgs *a = (WorkerArgs *)arg;
    GridWorld *w = a->world;

    int i_start, i_end;
    int r_start, r_end;
    block_range(w->num_intersections, a->tid, a->num_threads, &i_start, &i_end);
    block_range(w->num_roads, a->tid, a->num_threads, &r_start, &r_end);

    double wait_acc = 0.0;

    for (int t = 0; t < a->num_steps; t++) {
        // Phase 1: Independent RL decision per intersection
        for (int i = i_start; i < i_end; i++) {
            step_decide_intersection(w, i);
        }
        double bw0 = now_sec();
        pthread_barrier_wait(a->bar_decide);
        wait_acc += now_sec() - bw0;

        // Phase 2: IDM physics update + mutex-protected cross-road handoff
        for (int r = r_start; r < r_end; r++) {
            step_move_road(w, r, 1);
        }
        bw0 = now_sec();
        pthread_barrier_wait(a->bar_move);
        wait_acc += now_sec() - bw0;

        // Phase 3: Deterministic sort & merge incoming vehicles per road
        for (int r = r_start; r < r_end; r++) {
            step_merge_road(w, r);
        }
        bw0 = now_sec();
        pthread_barrier_wait(a->bar_merge);
        wait_acc += now_sec() - bw0;
    }

    a->bar_wait_sec = wait_acc;
    return NULL;
}

void run_sequential_sim(GridWorld *w, double *elapsed_sec) {
    int num_steps = w->cfg.num_steps;
    double t0 = now_sec();

    for (int t = 0; t < num_steps; t++) {
        for (int i = 0; i < w->num_intersections; i++) {
            step_decide_intersection(w, i);
        }
        for (int r = 0; r < w->num_roads; r++) {
            step_move_road(w, r, 0);
        }
        for (int r = 0; r < w->num_roads; r++) {
            step_merge_road(w, r);
        }
    }

    if (elapsed_sec) {
        *elapsed_sec = now_sec() - t0;
    }
}

void run_parallel_sim(GridWorld *w, double *elapsed_sec, double *barrier_sec) {
    int num_steps = w->cfg.num_steps;
    int num_threads = w->cfg.num_threads;

    if (num_threads <= 1) {
        run_sequential_sim(w, elapsed_sec);
        if (barrier_sec) {
            *barrier_sec = 0.0;
        }
        return;
    }

    pthread_barrier_t bar_decide, bar_move, bar_merge;
    pthread_barrier_init(&bar_decide, NULL, (unsigned)num_threads);
    pthread_barrier_init(&bar_move, NULL, (unsigned)num_threads);
    pthread_barrier_init(&bar_merge, NULL, (unsigned)num_threads);

    pthread_t *threads = malloc((size_t)num_threads * sizeof(pthread_t));
    WorkerArgs *args = malloc((size_t)num_threads * sizeof(WorkerArgs));
    if (!threads || !args) {
        fprintf(stderr, "Failed to allocate thread structures\n");
        free(threads);
        free(args);
        exit(1);
    }

    double t0 = now_sec();

    for (int t = 0; t < num_threads; t++) {
        args[t].tid = t;
        args[t].num_threads = num_threads;
        args[t].num_steps = num_steps;
        args[t].world = w;
        args[t].bar_decide = &bar_decide;
        args[t].bar_move = &bar_move;
        args[t].bar_merge = &bar_merge;
        args[t].bar_wait_sec = 0.0;
        pthread_create(&threads[t], NULL, worker_fn, &args[t]);
    }

    double total_bar_wait = 0.0;
    for (int t = 0; t < num_threads; t++) {
        pthread_join(threads[t], NULL);
        total_bar_wait += args[t].bar_wait_sec;
    }

    double elapsed = now_sec() - t0;

    free(args);
    free(threads);
    pthread_barrier_destroy(&bar_decide);
    pthread_barrier_destroy(&bar_move);
    pthread_barrier_destroy(&bar_merge);

    if (elapsed_sec) {
        *elapsed_sec = elapsed;
    }
    if (barrier_sec) {
        // Average barrier wait time per thread
        *barrier_sec = total_bar_wait / (double)num_threads;
    }
}