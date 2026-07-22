#!/usr/bin/env python3
"""Clearer convergence plots for the ACO-ALNS/EP-FFD solver.

Reads the CSVs produced by experiment_runs.cpp and writes a set of
high-clarity "objective vs. iteration" graphs:

  <prefix>_clear.png   -> single representative run: global-best step curve +
                          per-iteration exploration cloud, annotated with the
                          initial value, final value, and total improvement.
  <prefix>_band.png     -> all seeds: mean global-best with a min-max envelope
                          (only when more than one seed is present).
  convergence_grid.png  -> all instances in one panel grid.
  convergence_normalized.png -> every instance on one axis, normalized to
                          "% above the best value found", so curves of very
                          different magnitude are comparable.

Usage:
    plot_convergence_clear.py <out_dir> <label:prefix:nodes> [...]
e.g.
    plot_convergence_clear.py /tmp/conv "paper32:paper32:32" "g3 (40n):g3_n40_long:40"
"""
import csv
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({
    "figure.dpi": 150,
    "font.size": 12,
    "axes.titlesize": 14,
    "axes.titleweight": "bold",
    "axes.labelsize": 12,
    "axes.grid": True,
    "grid.alpha": 0.30,
    "grid.linestyle": "--",
    "legend.fontsize": 10,
    "legend.framealpha": 0.92,
    "axes.spines.top": False,
    "axes.spines.right": False,
})

BLUE = "#1f4e9c"
ORANGE = "#e8820c"
GREEN = "#2ca02c"
GREY = "#9aa0a6"


def read_summary(path):
    init_Z = None
    finals = []
    with open(path) as f:
        for line in f:
            if line.startswith("run,") or line.startswith("#") or not line.strip():
                continue
            p = line.strip().split(",")
            init_Z = float(p[2])
            finals.append(float(p[3]))
    return init_Z, finals


def read_convergence(path):
    runs = defaultdict(list)  # run -> [(iter, best_Z, iter_best_Z)]
    with open(path) as f:
        for row in csv.DictReader(f):
            runs[int(row["run"])].append(
                (int(row["iter"]), float(row["best_Z"]), float(row["iter_best_Z"])))
    for k in runs:
        runs[k].sort()
    return runs


def representative_run(runs):
    """Pick the run with the largest total descent (most interesting curve)."""
    best_run, best_drop = None, -1.0
    for rid, data in runs.items():
        drop = data[0][1] - data[-1][1]
        if drop >= best_drop:
            best_drop, best_run = drop, rid
    return best_run


def plot_clear(out_dir, label, prefix, nodes, init_Z, runs):
    rid = representative_run(runs)
    data = runs[rid]
    its = [0] + [d[0] for d in data]
    best = [init_Z] + [d[1] for d in data]
    explore = [init_Z] + [d[2] for d in data]
    final = best[-1]
    it_best = next(i for i, v in zip(its, best) if v == final)
    improv = init_Z - final
    improv_pct = 100.0 * improv / init_Z if init_Z else 0.0

    fig, ax = plt.subplots(figsize=(9, 5.2))
    # exploration cloud (best ant within each iteration)
    ax.plot(its, explore, color=GREY, lw=1.0, marker="o", ms=4, alpha=0.7,
            label="best ant of iteration (exploration)")
    # global best so far as a step function (it is monotone)
    ax.step(its, best, where="post", color=BLUE, lw=2.8,
            label="global best so far")
    ax.plot(its, best, color=BLUE, lw=0, marker="o", ms=5)
    ax.axhline(final, color=GREEN, ls="--", lw=1.4)

    # annotations
    ax.annotate(f"start  {init_Z:.2f}", xy=(0, init_Z),
                xytext=(0.06, 0.92), textcoords="axes fraction",
                fontsize=11, color=BLUE,
                arrowprops=dict(arrowstyle="->", color=BLUE, lw=1.2))
    ax.annotate(f"best  {final:.2f}\n(iter {it_best})", xy=(it_best, final),
                xytext=(0.55, 0.30), textcoords="axes fraction",
                fontsize=11, color=GREEN,
                arrowprops=dict(arrowstyle="->", color=GREEN, lw=1.2))

    ax.set_xlabel("iteration")
    ax.set_ylabel("objective value  Z  (total cost)")
    ax.set_title(f"Convergence — {label}  ·  {nodes} nodes\n"
                 f"start {init_Z:.2f} → best {final:.2f}   "
                 f"(improvement -{improv:.2f}, -{improv_pct:.2f}%)",
                 fontsize=13)
    ax.set_xlim(left=-max(0.4, 0.02 * its[-1]))
    ax.legend(loc="upper right")
    fig.tight_layout()
    p = os.path.join(out_dir, f"{prefix}_clear.png")
    fig.savefig(p)
    plt.close(fig)
    return p


def plot_band(out_dir, label, prefix, nodes, init_Z, runs):
    if len(runs) < 2:
        return None
    # align on common iteration grid
    maxit = max(d[-1][0] for d in runs.values())
    grid = list(range(0, maxit + 1))
    series = []
    for rid, data in runs.items():
        m = {0: init_Z}
        for it, b, _ in data:
            m[it] = b
        last = init_Z
        row = []
        for g in grid:
            last = m.get(g, last)
            row.append(last)
        series.append(row)
    mean = [sum(col) / len(col) for col in zip(*series)]
    lo = [min(col) for col in zip(*series)]
    hi = [max(col) for col in zip(*series)]

    fig, ax = plt.subplots(figsize=(9, 5.2))
    ax.fill_between(grid, lo, hi, color=BLUE, alpha=0.18,
                    label="min-max over seeds")
    ax.plot(grid, mean, color=BLUE, lw=2.8, marker="o", ms=4,
            label=f"mean global best ({len(runs)} seeds)")
    ax.axhline(mean[-1], color=GREEN, ls="--", lw=1.2,
               label=f"final mean = {mean[-1]:.2f}")
    ax.set_xlabel("iteration")
    ax.set_ylabel("global best objective  Z")
    ax.set_title(f"Convergence band — {label}  ·  {nodes} nodes  ·  {len(runs)} seeds")
    ax.legend(loc="upper right")
    fig.tight_layout()
    p = os.path.join(out_dir, f"{prefix}_band.png")
    fig.savefig(p)
    plt.close(fig)
    return p


def plot_grid(out_dir, items):
    n = len(items)
    cols = 2
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(13, 4.4 * rows))
    axes = axes.flatten()
    for ax, (label, prefix, nodes, init_Z, runs) in zip(axes, items):
        rid = representative_run(runs)
        data = runs[rid]
        its = [0] + [d[0] for d in data]
        best = [init_Z] + [d[1] for d in data]
        ax.step(its, best, where="post", color=BLUE, lw=2.4)
        ax.plot(its, best, color=BLUE, lw=0, marker="o", ms=4)
        ax.axhline(best[-1], color=GREEN, ls="--", lw=1.0)
        drop = 100.0 * (init_Z - best[-1]) / init_Z if init_Z else 0.0
        ax.set_title(f"{label} ({nodes}n)  -{drop:.2f}%")
        ax.set_xlabel("iteration")
        ax.set_ylabel("Z")
    for ax in axes[len(items):]:
        ax.set_visible(False)
    fig.suptitle("Objective vs. iteration — all instances",
                 fontsize=15, fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    p = os.path.join(out_dir, "convergence_grid.png")
    fig.savefig(p)
    plt.close(fig)
    return p


def plot_normalized(out_dir, items):
    fig, ax = plt.subplots(figsize=(9.5, 5.6))
    colors = plt.cm.viridis([i / max(1, len(items) - 1) for i in range(len(items))])
    for (label, prefix, nodes, init_Z, runs), c in zip(items, colors):
        rid = representative_run(runs)
        data = runs[rid]
        final = data[-1][1]
        its = [0] + [d[0] for d in data]
        best = [init_Z] + [d[1] for d in data]
        if final <= 0:
            continue
        norm = [100.0 * (v - final) / final for v in best]  # % above best found
        ax.step(its, norm, where="post", lw=2.4, color=c,
                label=f"{label} ({nodes}n)", marker="o", ms=4)
    ax.axhline(0, color=GREEN, ls="--", lw=1.2)
    ax.set_xlabel("iteration")
    ax.set_ylabel("% above best value found")
    ax.set_title("Normalized convergence — all instances comparable")
    ax.legend(loc="upper right")
    fig.tight_layout()
    p = os.path.join(out_dir, "convergence_normalized.png")
    fig.savefig(p)
    plt.close(fig)
    return p


def main():
    out_dir = sys.argv[1]
    specs = sys.argv[2:]
    items = []
    made = []
    for spec in specs:
        label, prefix, nodes = spec.split(":")
        init_Z, _ = read_summary(os.path.join(out_dir, f"{prefix}_summary.csv"))
        runs = read_convergence(os.path.join(out_dir, f"{prefix}_convergence.csv"))
        items.append((label, prefix, nodes, init_Z, runs))
        made.append(plot_clear(out_dir, label, prefix, nodes, init_Z, runs))
        b = plot_band(out_dir, label, prefix, nodes, init_Z, runs)
        if b:
            made.append(b)
    made.append(plot_grid(out_dir, items))
    made.append(plot_normalized(out_dir, items))
    for m in made:
        print("wrote", m)


if __name__ == "__main__":
    main()
