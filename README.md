# SyncFlow: Parallel Urban Traffic Simulation with Tabular Q-Learning

**Deterministic Parallel Urban Traffic Simulator with Tabular Q-Learning Control**

SyncFlow is a multi-threaded microscopic urban traffic simulator written in C (`pthreads`) that couples an Intelligent Driver Model (IDM) car-following engine with decentralized tabular Q-learning traffic signal controllers. It guarantees **bit-exact reproducibility** between sequential and parallel executions across arbitrary thread counts, validated via 64-bit FNV-1a checksums and byte-for-byte CSV trace parity.

![Pygame Demo](assets/demo.gif)
<!-- Replace `assets/syncflow_demo.gif` with your recorded Pygame execution GIF -->

---

## Key Features

- **3-Phase Barrier Synchronization (`Decide → Move → Merge`)**: Eliminates data races across worker threads without serializing vehicle updates.
- **Bit-Exact Determinism**: Uses per-intersection deterministic PRNGs (`xorshift32`, seeded via `seed ^ id`) and double-buffered road handoffs (`incoming[]` queues) so final state is independent of thread scheduling.
- **Built-In Verification**: Supports 64-bit FNV-1a world-state checksum verification (`--verify`) against a sequential baseline, plus byte-for-byte CSV trace parity checks.
- **Decentralized Tabular Q-Learning**: Each intersection operates as an independent TD(0) agent with ε-greedy exploration, minimizing incoming queue lengths.
- **Configurable Traffic Scenarios**: Supports both `uniform` and `hotspot` spawning distributions on arbitrary $N \times N$ grids.
- **Benchmarking & Visualization**: Automated scaling scripts (`scripts/benchmark.sh`, `scripts/plot.py`) and an interactive 2D Pygame visualizer (`scripts/animate_traffic.py`) with a live Q-learning inspector.

---

## Architecture Overview

To parallelize urban traffic simulation without introducing race conditions or non-determinism, each simulation step executes across three barrier-synchronized phases:

1. **Decide (Intersections)**: Worker threads process disjoint subsets of intersections. Each intersection reads incoming queue counts (immutable during this phase), updates its local `q_table[NUM_STATES][NUM_ACTIONS]`, and selects the next signal phase (`0`: NS-Green, `1`: EW-Green) using its isolated `rng_state`.
2. **Move (Roads)**: Worker threads advance vehicles along disjoint subsets of roads using IDM kinematics. Vehicles crossing an intersection boundary are appended to the destination road's `incoming[]` buffer protected by that road's `pthread_mutex_t lock`, leaving active `vehicles[]` arrays untouched.
3. **Merge (Roads)**: Worker threads drain the `incoming[]` buffer into the active lane for their assigned roads using deterministic ordering, ensuring the resulting memory layout is independent of thread execution order.

### Reinforcement Learning Formulation
- **State Space**: Discretized from incoming North–South queue length, East–West queue length, and current signal phase.
- **Action Space**: Binary control (`0`: keep phase, `1`: switch phase).
- **Reward Function**: Negative total incoming queue length, $r_t = -(q_{\text{NS}} + q_{\text{EW}})$, penalizing congestion.
- **Update Rule**: Off-policy TD(0) update with learning rate α, discount factor γ, and ε-greedy exploration.

---

## Project Structure

```text
Parallel-Urban-Traffic-Simulation/
├── assets/
│   └── demo.gif               # Recorded Pygame visualizer execution GIF
├── include/
│   └── traffic.h              # Core structs (Vehicle, Road, Intersection, GridWorld)
│   └── config.h
│   └── rl.h
│   └── scenario.h
│   └── sync.h
├── src/
│   ├── main.c                 # CLI parsing, simulation runner, FNV-1a verification
│   ├── sync.c                 # 3-phase pthread worker loop & barrier synchronization
│   ├── traffic.c              # IDM car-following kinematics & road handoff/merge logic
│   ├── rl.c                   # Tabular Q-learning TD(0) update & ε-greedy selection
│   └── scenario.c             # Grid initialization & uniform/hotspot spawning
├── scripts/
│   ├── benchmark.sh           # Automated scaling benchmark suite
│   ├── plot.py                # Generates performance plots from results/bench.csv
│   └── animate_traffic.py     # Interactive 2D Pygame visualizer & RL inspector
├── results/                   # Generated CSV traces, benchmark data, and plots
└── report/                    # Technical report (PDF)
```

---

## Build

Requires `gcc`, `pthreads`, and `libm` on Linux. For plotting and visualization, Python 3 with `pandas`, `matplotlib`, and `pygame` is required.

```bash
mkdir -p results assets
gcc -O3 -Wall -Wextra -pthread -Iinclude \
    src/main.c src/sync.c src/traffic.c src/rl.c src/scenario.c \
    -lm -o traffic_sim
```

---

## Usage

### Run a Simulation
```bash
# Basic run: 6x6 grid, 120 vehicles, 1000 steps, 4 threads
./traffic_sim -n 6 -v 120 -s 1000 -t 4

# Enable hotspot scenario and export CSV trace every 5 steps
./traffic_sim -n 6 -v 120 -s 1000 -t 4 --hotspot \
    --dump-csv results/rl_hotspot.csv --dump-every 5
```

### Verify Determinism (Parallel vs. Sequential)
```bash
# FNV-1a checksum parity across thread counts and scenarios
./traffic_sim -n 6 -v 120 -s 1000 -t 2 --verify
./traffic_sim -n 6 -v 120 -s 1000 -t 4 --hotspot --verify
./traffic_sim -n 10 -v 400 -s 500 -t 8 --hotspot --verify

# Byte-for-byte CSV trace parity (diff should produce empty output)
./traffic_sim -n 6 -v 120 -s 300 -t 1 --hotspot --dump-csv results/seq.csv --dump-every 5
./traffic_sim -n 6 -v 120 -s 300 -t 4 --hotspot --dump-csv results/par.csv --dump-every 5
diff -u results/seq.csv results/par.csv
```

### CLI Flags
| Flag | Description |
| :--- | :--- |
| `-n <int>` | Grid dimension ($N \times N$ intersections) |
| `-v <int>` | Number of vehicles |
| `-s <int>` | Number of simulation steps |
| `-t <int>` | Number of worker threads |
| `--hotspot` | Use hotspot traffic spawning (default: `uniform`) |
| `--verify` | Verify parallel FNV-1a checksum against sequential baseline |
| `--dump-csv <path>` | Export simulation trace to CSV |
| `--dump-every <int>` | Sampling interval for CSV export |

---

## Benchmarking & Performance

```bash
# 1. Run scaling benchmarks (writes results/bench.csv)
chmod +x scripts/benchmark.sh
./scripts/benchmark.sh

# 2. Generate plots (strong/weak scaling, efficiency, density, barrier overhead)
source .venv/bin/activate
python3 scripts/plot.py
```

The benchmark suite evaluates:
- **Strong scaling**: Execution time and speedup ($S_p = T_1 / T_p$) vs. thread count.
- **Parallel efficiency**: $E_p = S_p / p$.
- **Weak scaling**: Runtime with constant work per thread.
- **Grid-size & density scaling**: Sequential vs. parallel crossover points.
- **Barrier overhead**: Time spent waiting at `pthread_barrier_wait` across phases.

---

## Interactive 2D Visualization

```bash
# Export a trace and launch the Pygame visualizer
./traffic_sim -n 6 -v 120 -s 300 -t 1 --hotspot \
    --dump-csv results/trace.csv --dump-every 1
python3 scripts/animate_traffic.py
```

Click any intersection in the Pygame window to open its live side-panel inspector showing:
- Current signal `phase` (NS-Green / EW-Green)
- `Q(keep)` and `Q(switch)` values
- Instantaneous `reward`
- Current exploration rate `epsilon`

---

## License

This project is open source and available under the [MIT License](LICENSE).