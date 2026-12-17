import csv
from collections import defaultdict
import os
import matplotlib.pyplot as plt
import numpy as np

CSV_PATH = "results/bench.csv"
OUT_DIR = "results/screenshots"
os.makedirs(OUT_DIR, exist_ok=True)

# Color palette
C_UNI = "#1f77b4"   # Blue
C_HOT = "#ff7f0e"   # Orange
C_COMP = "#2ca02c"  # Green (compute)
C_BAR = "#d62728"   # Red (barrier wait)
C_IDEAL = "#7f7f7f" # Gray

plt.rcParams.update({"font.size": 11, "font.family": "serif"})

# Load CSV
data = defaultdict(lambda: defaultdict(list))
with open(CSV_PATH, newline="") as f:
    reader = csv.DictReader(f)
    for row in reader:
        exp = row["experiment"]
        scen = row["scenario"]
        data[exp][scen].append({
            "grid_n": int(row["grid_n"]),
            "vehicles": int(row["vehicles"]),
            "steps": int(row["steps"]),
            "threads": int(row["threads"]),
            "seq_ms": float(row["seq_ms"]),
            "par_ms": float(row["par_ms"]),
            "barrier_ms": float(row["barrier_ms"]),
            "speedup": float(row["speedup"]),
            "efficiency": float(row["efficiency"]),
        })

def get_arr(exp, scen, key):
    return np.array([r[key] for r in data[exp][scen]])

# 1. Strong Scaling: Execution Time vs Threads
u_t = get_arr("strong", "uniform", "threads")
u_time = get_arr("strong", "uniform", "par_ms")
h_time = get_arr("strong", "hotspot", "par_ms")

plt.figure(figsize=(6.5, 4.2))
plt.plot(u_t, u_time, color=C_UNI, marker="o", linewidth=2, label="Uniform")
plt.plot(u_t, h_time, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
plt.xlabel("Number of Threads (T)")
plt.ylabel("Execution Time (ms)")
plt.title("Strong Scaling: Execution Time vs. Threads")
plt.xticks(u_t)
plt.grid(True, linestyle=":", alpha=0.6)
plt.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/time_vs_threads.png", dpi=300)
plt.close()

# 2. Strong Scaling: Speedup vs Threads
u_sp = get_arr("strong", "uniform", "speedup")
h_sp = get_arr("strong", "hotspot", "speedup")

plt.figure(figsize=(6.5, 4.2))
plt.plot(u_t, u_sp, color=C_UNI, marker="o", linewidth=2, label="Uniform")
plt.plot(u_t, h_sp, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
plt.plot(u_t, u_t, color=C_IDEAL, linestyle="-.", linewidth=1.4, label="Ideal Linear")
plt.xlabel("Number of Threads (T)")
plt.ylabel("Speedup ($T_1 / T_p$)")
plt.title("Strong Scaling: Speedup vs. Threads")
plt.xticks(u_t)
plt.ylim(0, max(u_t) + 0.5)
plt.grid(True, linestyle=":", alpha=0.6)
plt.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/speedup_vs_threads.png", dpi=300)
plt.close()

# 3. Parallel Efficiency vs Threads
u_eff = get_arr("strong", "uniform", "efficiency") * 100.0
h_eff = get_arr("strong", "hotspot", "efficiency") * 100.0

plt.figure(figsize=(6.5, 4.2))
plt.plot(u_t, u_eff, color=C_UNI, marker="o", linewidth=2, label="Uniform")
plt.plot(u_t, h_eff, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
plt.axhline(100, color=C_IDEAL, linestyle="-.", linewidth=1.2, label="Ideal (100%)")
plt.xlabel("Number of Threads (T)")
plt.ylabel("Parallel Efficiency (%)")
plt.title("Parallel Efficiency ($S_p / T$) vs. Threads")
plt.xticks(u_t)
plt.ylim(0, 110)
plt.grid(True, linestyle=":", alpha=0.6)
plt.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/efficiency_vs_threads.png", dpi=300)
plt.close()

# 4. Stacked Breakdown: Compute vs Barrier Wait (Strong Scaling)
u_bar = get_arr("strong", "uniform", "barrier_ms")
h_bar = get_arr("strong", "hotspot", "barrier_ms")
u_comp = np.maximum(u_time - u_bar, 0.0)
h_comp = np.maximum(h_time - h_bar, 0.0)

x = np.arange(len(u_t))
w = 0.36
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)

ax1.bar(x, u_comp, w, color=C_COMP, edgecolor="black", linewidth=0.6, label="Compute")
ax1.bar(x, u_bar, w, bottom=u_comp, color=C_BAR, edgecolor="black", linewidth=0.6, label="Barrier Wait")
ax1.set_title("Uniform: Compute vs. Barrier")
ax1.set_xticks(x)
ax1.set_xticklabels(u_t)
ax1.set_xlabel("Threads (T)")
ax1.set_ylabel("Time (ms)")
ax1.grid(True, axis="y", linestyle=":", alpha=0.6)
ax1.legend()

ax2.bar(x, h_comp, w, color=C_COMP, edgecolor="black", linewidth=0.6, label="Compute")
ax2.bar(x, h_bar, w, bottom=h_comp, color=C_BAR, edgecolor="black", linewidth=0.6, label="Barrier Wait")
ax2.set_title("Hotspot: Compute vs. Barrier")
ax2.set_xticks(x)
ax2.set_xticklabels(u_t)
ax2.set_xlabel("Threads (T)")
ax2.grid(True, axis="y", linestyle=":", alpha=0.6)
ax2.legend()

fig.tight_layout()
plt.savefig(f"{OUT_DIR}/barrier_overhead.png", dpi=300)
plt.close()

# 5. Grid Size Scaling: Speedup at T=8
if "grid_scale" in data:
    g_n = get_arr("grid_scale", "uniform", "grid_n")
    g_u_sp = get_arr("grid_scale", "uniform", "speedup")
    g_h_sp = get_arr("grid_scale", "hotspot", "speedup")

    plt.figure(figsize=(6.5, 4.2))
    plt.plot(g_n, g_u_sp, color=C_UNI, marker="o", linewidth=2, label="Uniform (T=8)")
    plt.plot(g_n, g_h_sp, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot (T=8)")
    plt.xlabel("Grid Dimension N (N x N intersections)")
    plt.ylabel("Speedup ($T_1 / T_8$)")
    plt.title("Grid Size Scaling: Speedup at T=8")
    plt.xticks(g_n)
    plt.grid(True, linestyle=":", alpha=0.6)
    plt.legend()
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/grid_scaling_speedup.png", dpi=300)
    plt.close()

# 6. Vehicle Density Scaling: Speedup & Runtime at T=8
if "density" in data:
    d_v = get_arr("density", "uniform", "vehicles") / 1000.0
    d_u_sp = get_arr("density", "uniform", "speedup")
    d_h_sp = get_arr("density", "hotspot", "speedup")
    d_u_ms = get_arr("density", "uniform", "par_ms")
    d_h_ms = get_arr("density", "hotspot", "par_ms")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
    ax1.plot(d_v, d_u_ms, color=C_UNI, marker="o", linewidth=2, label="Uniform")
    ax1.plot(d_v, d_h_ms, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
    ax1.set_title("Runtime vs. Vehicle Count (T=8)")
    ax1.set_xlabel("Vehicles (thousands)")
    ax1.set_ylabel("Parallel Time (ms)")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend()

    ax2.plot(d_v, d_u_sp, color=C_UNI, marker="o", linewidth=2, label="Uniform")
    ax2.plot(d_v, d_h_sp, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
    ax2.set_title("Speedup vs. Vehicle Count (T=8)")
    ax2.set_xlabel("Vehicles (thousands)")
    ax2.set_ylabel("Speedup ($T_1 / T_8$)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend()

    fig.tight_layout()
    plt.savefig(f"{OUT_DIR}/density_scaling.png", dpi=300)
    plt.close()

# 7. Weak Scaling: Execution Time vs Threads
if "weak" in data:
    w_t = get_arr("weak", "uniform", "threads")
    w_u_ms = get_arr("weak", "uniform", "par_ms")
    w_h_ms = get_arr("weak", "hotspot", "par_ms")

    plt.figure(figsize=(6.5, 4.2))
    plt.plot(w_t, w_u_ms, color=C_UNI, marker="o", linewidth=2, label="Uniform")
    plt.plot(w_t, w_h_ms, color=C_HOT, marker="s", linestyle="--", linewidth=2, label="Hotspot")
    plt.xlabel("Number of Threads (T)")
    plt.ylabel("Execution Time (ms)")
    plt.title("Weak Scaling (~2k Vehicles/Thread)")
    plt.xticks(w_t)
    plt.grid(True, linestyle=":", alpha=0.6)
    plt.legend()
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/weak_scaling.png", dpi=300)
    plt.close()

print(f"All plots saved to {OUT_DIR}/")