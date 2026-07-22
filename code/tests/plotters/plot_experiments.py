#!/usr/bin/env python3
"""Plot convergence + multi-run summary from experiment_runs CSV output.

Usage:
    plot_experiments.py <out_dir> <prefix1> [<prefix2> ...]

For each prefix it expects <prefix>_summary.csv and <prefix>_convergence.csv
in <out_dir>, and writes PNGs back into <out_dir>.
"""
import csv
import sys
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def read_summary(path):
    rows = []
    init_Z = None
    with open(path) as f:
        for line in f:
            if line.startswith("run,") or line.startswith("#") or not line.strip():
                continue
            p = line.strip().split(",")
            rows.append(dict(run=int(p[0]), seed=int(p[1]),
                             init_Z=float(p[2]), final_Z=float(p[3]),
                             feasible=int(p[8])))
            init_Z = float(p[2])
    return rows, init_Z


def read_convergence(path):
    runs = defaultdict(list)  # run -> list of (iter, best_Z, iter_best_Z)
    with open(path) as f:
        r = csv.DictReader(f)
        for row in r:
            runs[int(row["run"])].append(
                (int(row["iter"]), float(row["best_Z"]), float(row["iter_best_Z"])))
    for k in runs:
        runs[k].sort()
    return runs


def plot_single_run(out_dir, prefix, runs, init_Z, run_id=1):
    data = runs[run_id]
    its = [0] + [d[0] for d in data]
    best = [init_Z] + [d[1] for d in data]
    iterbest = [init_Z] + [d[2] for d in data]

    fig, ax = plt.subplots(figsize=(8, 4.8))
    ax.plot(its, iterbest, color="#c0c0c0", lw=1.0, marker="o", ms=2,
            label="best of iteration (exploration)")
    ax.plot(its, best, color="#1f77b4", lw=2.2, marker="o", ms=3,
            label="global best so far")
    ax.axhline(best[-1], color="#2ca02c", ls="--", lw=1,
               label=f"final = {best[-1]:.2f}")
    ax.set_xlabel("iteration")
    ax.set_ylabel("objective value  Z")
    ax.set_title(f"{prefix}: objective vs. iteration (single run, seed {run_id})")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    p = os.path.join(out_dir, f"{prefix}_convergence_single.png")
    fig.savefig(p, dpi=130)
    plt.close(fig)
    return p


def plot_all_runs(out_dir, prefix, runs, init_Z):
    fig, ax = plt.subplots(figsize=(8, 4.8))
    for run_id, data in sorted(runs.items()):
        its = [0] + [d[0] for d in data]
        best = [init_Z] + [d[1] for d in data]
        ax.plot(its, best, lw=1.2, alpha=0.7, label=f"run {run_id}")
    ax.set_xlabel("iteration")
    ax.set_ylabel("global best objective  Z")
    ax.set_title(f"{prefix}: global-best convergence over {len(runs)} runs")
    if len(runs) <= 10:
        ax.legend(loc="upper right", fontsize=7, ncol=2)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    p = os.path.join(out_dir, f"{prefix}_convergence_allruns.png")
    fig.savefig(p, dpi=130)
    plt.close(fig)
    return p


def plot_summary(out_dir, prefixes, summaries):
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    labels, inits, means, mins, maxs, feas, nrun = [], [], [], [], [], [], []
    for pref in prefixes:
        rows, init_Z = summaries[pref]
        finals = [r["final_Z"] for r in rows]
        labels.append(pref)
        inits.append(init_Z)
        m = sum(finals) / len(finals)
        means.append(m)
        mins.append(min(finals))
        maxs.append(max(finals))
        feas.append(sum(r["feasible"] for r in rows))
        nrun.append(len(rows))
    x = range(len(labels))
    ax.bar([i - 0.2 for i in x], inits, width=0.4, color="#aec7e8", label="initial Z")
    yerr = [[max(0.0, m - lo) for m, lo in zip(means, mins)],
            [max(0.0, hi - m) for m, hi in zip(means, maxs)]]
    ax.bar([i + 0.2 for i in x], means, width=0.4, color="#1f77b4",
           yerr=yerr, capsize=5, label="final Z (mean, min-max)")
    for i, (m, n, nr) in enumerate(zip(means, feas, nrun)):
        ax.text(i + 0.2, m, f"{m:.1f}\n{n}/{nr} feas",
                ha="center", va="bottom", fontsize=8)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels)
    ax.set_ylabel("objective value  Z")
    ax.set_title("Initial vs. final objective over multiple runs")
    ax.legend(loc="upper left", fontsize=9)
    ax.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    p = os.path.join(out_dir, "summary_multirun.png")
    fig.savefig(p, dpi=130)
    plt.close(fig)
    return p


def main():
    out_dir = sys.argv[1]
    prefixes = sys.argv[2:]
    summaries = {}
    made = []
    for pref in prefixes:
        srows, init_Z = read_summary(os.path.join(out_dir, f"{pref}_summary.csv"))
        runs = read_convergence(os.path.join(out_dir, f"{pref}_convergence.csv"))
        summaries[pref] = (srows, init_Z)
        made.append(plot_single_run(out_dir, pref, runs, init_Z))
        made.append(plot_all_runs(out_dir, pref, runs, init_Z))
    made.append(plot_summary(out_dir, prefixes, summaries))
    for m in made:
        print("wrote", m)


if __name__ == "__main__":
    main()
