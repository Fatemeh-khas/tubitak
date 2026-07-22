#!/usr/bin/env python3
"""Presentation figures for the 2026-06-20 sprint:
 (1) swarm-on vs swarm-off ablation (LS off, eval-matched) -> honest 'no quality gain'
 (2) infeasibility vs tightness -> graceful degradation (crash -> clean verdict)
Data are the measured RESULT lines from param_sweep (see 2026-06-20_Swarm_Ablation.md /
2026-06-20_BigInstance_Testing.md). Saves PNGs to the path given as argv[1]."""
import sys, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

outdir = sys.argv[1] if len(sys.argv) > 1 else "."
os.makedirs(outdir, exist_ok=True)

# ---- Figure 1: swarm ablation (LS off, eval-matched) --------------------------
# (instance, config) -> best, mean, std, seeds
data = {
    ("g2 (20 nodes)", "Swarm ON\n(10 ants + pheromone)"):  (414.52, 416.90, 2.17, 5),
    ("g2 (20 nodes)", "Swarm OFF\n(1 ant, no pheromone)"): (414.52, 416.48, 2.20, 5),
    ("g3 (40 nodes)", "Swarm ON\n(10 ants + pheromone)"):  (755.46, 768.68, 13.22, 2),
    ("g3 (40 nodes)", "Swarm OFF\n(1 ant, no pheromone)"): (739.34, 763.82, 15.37, 5),
}
insts = ["g2 (20 nodes)", "g3 (40 nodes)"]
fig, axes = plt.subplots(1, 2, figsize=(11, 4.8))
colA, colB = "#4C72B0", "#C44E52"
for ax, inst in zip(axes, insts):
    labels = ["Swarm ON\n(10 ants + pheromone)", "Swarm OFF\n(1 ant, no pheromone)"]
    means = [data[(inst, l)][1] for l in labels]
    stds  = [data[(inst, l)][2] for l in labels]
    bests = [data[(inst, l)][0] for l in labels]
    seeds = [data[(inst, l)][3] for l in labels]
    x = np.arange(2)
    bars = ax.bar(x, means, yerr=stds, capsize=6, width=0.55,
                  color=[colA, colB], alpha=0.85, edgecolor="black", linewidth=0.6)
    ax.plot(x, bests, "kD", markersize=8, label="best of runs")
    for i, (m, b, n) in enumerate(zip(means, bests, seeds)):
        ax.text(i, m + stds[i] + (max(means)-min(means))*0.04 + 0.6,
                f"mean {m:.1f}\nbest {b:.1f}\n(n={n})", ha="center", va="bottom", fontsize=8.5)
    ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=9)
    ax.set_title(inst, fontsize=12, fontweight="bold")
    ax.set_ylabel("Objective Z  (lower = better)")
    lo = min(means) - max(stds) - 4; hi = max(means) + max(stds) + (max(means)-min(means))*0.5 + 4
    ax.set_ylim(lo, hi)
    ax.grid(axis="y", alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
fig.suptitle("Swarm ablation (local search OFF, equal ant-evaluations):  swarm gives no quality gain",
             fontsize=12.5, fontweight="bold")
fig.text(0.5, 0.005,
         "Honest finding: with the LS disabled and the search effort matched, multiple ants + pheromone do not beat a single ant. "
         "The local search is the quality driver; the swarm provides diversification/robustness and faithfulness to the 1001 proposal.",
         ha="center", fontsize=8.2, style="italic", wrap=True)
fig.tight_layout(rect=[0, 0.06, 1, 0.95])
f1 = os.path.join(outdir, "swarm_ablation.png")
fig.savefig(f1, dpi=150); plt.close(fig)

# ---- Figure 2: infeasibility vs tightness (graceful degradation) ---------------
tights = ["0\n(loose)", "1\n(moderate)", "2\n(tight)", "3\n(very tight)"]
feas_rate = [100, 0, 0, 0]   # % feasible over runs
tpmax = [None, 514.2, 308.5, 214.2]
fig2, ax = plt.subplots(figsize=(8.2, 4.8))
plot_h = [r if r > 0 else 6 for r in feas_rate]   # give infeasible bars a small visible stub
colors = ["#55A868" if r > 0 else "#C44E52" for r in feas_rate]
bars = ax.bar(range(4), plot_h, width=0.6, color=colors, edgecolor="black", linewidth=0.6, alpha=0.9,
              hatch=["", "//", "//", "//"])
ax.set_xticks(range(4)); ax.set_xticklabels(tights)
ax.set_ylabel("Feasible runs (%)")
ax.set_xlabel("Instance tightness (16-node tight set)")
ax.set_ylim(0, 118)
ax.set_title("Infeasibility handling: tight instances now degrade gracefully (no crash)",
             fontsize=12, fontweight="bold")
ax.text(0, 102, "100% feasible\nZ=550.9", ha="center", va="bottom", fontsize=9, color="#2f6b43", fontweight="bold")
for i in (1, 2, 3):
    ax.text(i, 8, "0% feasible\n→ clean\nINFEASIBLE\nverdict\n(was: crash)", ha="center", va="bottom",
            fontsize=8.3, color="#7a1f24", fontweight="bold")
ax.annotate("Before fix: all of tightness 1-3 ABORTED the process\n"
            "(SavingsInitializer: 'could not absorb orphan node N', exit 134).\n"
            "After fix: construction records the node as unplaced and marks\n"
            "the solution infeasible -> clean verdict, search can continue.",
            xy=(0.98, 0.62), xycoords="axes fraction", ha="right", va="top", fontsize=8.3,
            bbox=dict(boxstyle="round", fc="#fff3cd", ec="#b8860b", alpha=0.95))
ax.grid(axis="y", alpha=0.3)
fig2.tight_layout()
f2 = os.path.join(outdir, "infeasibility_tightness.png")
fig2.savefig(f2, dpi=150); plt.close(fig2)
print("wrote:", f1, "|", f2)
