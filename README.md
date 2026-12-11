# Parallel Traffic-Signal Learning on an N×N Road Grid with Pthreads

A zero-dependency C/POSIX Threads (`pthreads`) parallel simulation engine modeling coupled traffic intersections with per-intersection Tabular Q-Learning. Designed to evaluate synchronization overhead, deterministic parallel execution, and static vs. dynamic load balancing across shared-memory multi-core CPUs.

## Overview

Each simulation step models an $N \times N$ grid of signalized intersections connected by directed road segments populated by continuous-physics vehicles following a simplified **Intelligent Driver Model (IDM)**. Every intersection acts as an independent Q-learning agent selecting between `NS-Green` and `EW-Green` based on incoming queue lengths and downstream spillback congestion. When a downstream road reaches capacity, it blocks upstream vehicles—creating causal graph dependencies across the network.

### Three-Phase Tick Execution
Each simulation tick executes in three barrier-synchronized phases:

1. **Decide:** Each intersection updates its Q-table from the previous step's queue reward and selects a signal phase using an $\epsilon$-greedy policy driven by a per-intersection deterministic PRNG (`seed ^ id`).
2. **Move:** Each road advances its vehicles via IDM car-following kinematics. Vehicles crossing a green intersection into a non-full outgoing road are pushed into that destination road's incoming buffer, protected by a per-road `pthread_mutex_t`.
3. **Merge:** Each road drains its incoming buffer **sorted by vehicle ID**, appends vehicles to its active lane, and updates queue counts and spillback flags. Sorting incoming arrivals removes thread-scheduling non-determinism so parallel runs match sequential output bit-for-bit.

## Parallelization & Synchronization Design

| Primitive / Mechanism | Role in Simulation | Failure Mode Without It |
| :--- | :--- | :--- |
| **`pthread_barrier_t` (3 per tick)** | Separates `Decide`, `Move`, and `Merge` phases | Vehicles move using half-updated signal phases or stale spillback flags |
| **Per-Road `pthread_mutex_t`** | Guards each road's `incoming[]` handoff buffer during Phase 2 | Concurrent pushes from neighboring roads corrupt the buffer or lose vehicles |
| **Atomic Counter (`__atomic_fetch_add`)** | Dynamic chunk allocation of intersections/roads across threads | Static row partitioning leaves outer threads idle during CBD hotspot congestion |
| **Sorted Incoming Merge** | Orders incoming buffer by `Vehicle.id` before appending in Phase 3 | Non-deterministic arrival order causes floating-point/state divergence across runs |

### Scheduling & Workload Scenarios
* **Partitioning Strategies:** Compares **Static** partitioning (contiguous blocks of rows/roads per thread) against **Dynamic** scheduling (`__atomic_fetch_add` chunk grabbing).
* **Traffic Scenarios:** Evaluates **Uniform** traffic distribution against a **Hotspot (CBD)** distribution where vehicles concentrate in the city center, exposing static load imbalance vs. dynamic atomic overhead.

## Repository Structure

```text
parallel-traffic-hmarl/
├── Makefile                 # Builds sim_seq, sim_par (-O3 -pthread -lm), and TSan debug target
├── README.md                # Project documentation and build/run instructions
├── include/
│   ├── config.h             # Grid size, physics/RL constants, and CLI configuration structs
│   ├── traffic.h            # Road, Vehicle, Intersection, and GridWorld definitions
│   ├── rl.h                 # State encoding, reward calculation, and Q-table update interface
│   └── sync.h             # Pthreads barriers, atomic counters, and timing context
├── src/
│   ├── main.c               # CLI parsing, execution timing, and --verify checksum output
│   ├── traffic.c            # Grid topology initialization, IDM kinematics, and sorted merge
│   ├── rl.c                 # Discretized queue/spillback state encoding and Q-learning updates
│   ├── scenario.c           # Uniform and CBD Hotspot vehicle spawning distributions
│   ├── engine_seq.c         # Single-threaded baseline simulation loop (T_1)
│   └── engine_par.c         # Multi-threaded Pthreads engine (static & dynamic scheduling)
├── scripts/
│   ├── benchmark.sh         # Runs scaling matrix (1, 2, 4, 6, 8, 16 threads; grids; scenarios)
│   └── plot.py              # Generates speedup, efficiency, and barrier-overhead plots
├── results/
│   ├── timings.csv          # Benchmark timing measurements
│   └── screenshots/         # Terminal execution & verification captures
└── report/                  # Final 10-page HPC lab report and appendices
```

## Build & Run

### Compilation
```bash
# Build optimized sequential and parallel binaries
make

# Build ThreadSanitizer (TSan) binary to verify zero data races
make tsan
```

### Usage Examples
```bash
# Run sequential baseline on a 32x32 grid with 10,000 vehicles for 500 ticks
./bin/sim_seq --grid 32 --cars 10000 --steps 500 --scenario uniform --verify

# Run parallel engine (8 threads, dynamic scheduling, CBD hotspot) and verify checksum
./bin/sim_par --threads 8 --grid 32 --cars 10000 --steps 500 --scenario hotspot --strategy dynamic --verify

# Run full benchmark suite
./scripts/benchmark.sh
```

## Verification & Benchmarking
* **Bit-for-Bit Correctness:** Passing `--verify` prints a deterministic 64-bit state checksum (`world_checksum`) at the end of execution, confirming identical simulation states between `./bin/sim_seq` and `./bin/sim_par` across all thread counts and scheduling strategies.
* **Metrics Logged:** Wall-clock execution time ($T_p$), speedup ($S_p = T_1 / T_p$), parallel efficiency ($E_p = S_p / P$), and barrier synchronization overhead share.