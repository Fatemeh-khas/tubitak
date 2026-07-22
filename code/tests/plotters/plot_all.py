#!/usr/bin/env python3
"""Plot improvement (convergence) curves, size-scaling, and parameter sweeps
for the thesis-progress deck. Reads CSV/RESULT files from a runs directory."""
import csv, glob, os, sys, re
from collections import defaultdict
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RUN = sys.argv[1] if len(sys.argv) > 1 else "."
plt.rcParams.update({"figure.dpi": 130, "font.size": 11, "axes.grid": True,
                     "grid.alpha": 0.3, "axes.axisbelow": True})

def conv_path(inst): return os.path.join(RUN, f"{inst}_convergence.csv")

def load_conv(inst):
    """returns dict run-> (iters[], best[]) """
    p = conv_path(inst)
    if not os.path.exists(p): return {}
    runs = defaultdict(lambda: ([], []))
    with open(p) as f:
        for row in csv.DictReader(f):
            r = int(row["run"]); runs[r][0].append(int(row["iter"])); runs[r][1].append(float(row["best_Z"]))
    return runs

# ---------------- 1. Convergence curves (per instance) ----------------
def plot_convergence(inst, title):
    runs = load_conv(inst)
    if not runs:
        print("skip convergence", inst); return None
    fig, ax = plt.subplots(figsize=(7,4.3))
    maxlen = max(len(v[0]) for v in runs.values())
    # align by iteration index; pad with last value (post-convergence flat)
    mat = []
    for r,(it,bz) in sorted(runs.items()):
        arr = list(bz) + [bz[-1]]*(maxlen-len(bz))
        mat.append(arr)
        ax.plot(range(1,maxlen+1), arr, color="0.75", lw=0.8, zorder=1)
    mat = np.array(mat)
    mean = mat.mean(axis=0); lo = mat.min(axis=0); hi = mat.max(axis=0)
    x = range(1, maxlen+1)
    ax.fill_between(x, lo, hi, color="tab:blue", alpha=0.15, zorder=2, label="min–max over seeds")
    ax.plot(x, mean, color="tab:blue", lw=2.2, zorder=3, label="mean global-best")
    ax.set_xlabel("iteration"); ax.set_ylabel("global-best objective Z")
    ax.set_title(title)
    ax.legend(loc="upper right", fontsize=9)
    out = os.path.join(RUN, f"{inst}_convergence.png")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)
    print("wrote", out); return out

# ---------------- 2. RESULT parsing for sweeps & scaling ----------------
def parse_result_file(path):
    rows = []
    if not os.path.exists(path): return rows
    for line in open(path):
        if not line.startswith("RESULT"): continue
        d = {}
        for tok in line.split()[1:]:
            if "=" in tok:
                k,v = tok.split("=",1); d[k]=v
        rows.append(d)
    return rows

def fnum(x):
    try: return float(x)
    except: return float("nan")

def plot_sweep(fname, param, xlabel, title, logx=False):
    rows = parse_result_file(os.path.join(RUN, fname))
    if not rows: print("skip sweep", fname); return None
    rows = sorted(rows, key=lambda d: fnum(d[param]))
    xs = [fnum(d[param]) for d in rows]
    best = [fnum(d["best"]) for d in rows]
    mean = [fnum(d["mean"]) for d in rows]
    worst= [fnum(d["worst"]) for d in rows]
    std  = [fnum(d["std"]) for d in rows]
    fig, ax = plt.subplots(figsize=(6.6,4.3))
    yerr = [np.array(mean)-np.array(best), np.array(worst)-np.array(mean)]
    ax.errorbar(xs, mean, yerr=yerr, fmt="o-", color="tab:blue", capsize=4,
                lw=2, label="mean (whiskers = best…worst)")
    for x,m,s in zip(xs,mean,std):
        ax.annotate(f"σ={s:.2g}", (x,m), textcoords="offset points", xytext=(6,8), fontsize=8, color="0.4")
    if logx: ax.set_xscale("log")
    ax.set_xlabel(xlabel); ax.set_ylabel("final objective Z over 10 seeds")
    ax.set_title(title); ax.legend(fontsize=9)
    out = os.path.join(RUN, f"plot_{param}.png")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)
    print("wrote", out); return out

# ---------------- 3. Size scaling ----------------
def plot_scaling():
    """Graded family g1-g5 share a generator => connect them. paper32 is a
    different (real-case) instance, so it is shown as a standalone marker, NOT
    connected into the g-series (that would imply a misleading trend)."""
    rows = parse_result_file(os.path.join(RUN, "baselines.txt"))
    if not rows: print("skip scaling"); return None
    size = {"g1_n10":10,"g2_n20":20,"g3_n40":40,"g4_n80":80,"g5_n120":120}
    g = {}; paper = None
    for d in rows:
        inst = os.path.basename(d["instance"]).replace(".dat","")
        if inst in size: g[inst] = (size[inst], fnum(d["mean"]), fnum(d["mean_wall_s"]))
        elif inst == "paper32": paper = (32, fnum(d["mean"]), fnum(d["mean_wall_s"]))
    pts = sorted(g.values())
    if not pts: return None
    ns=[p[0] for p in pts]; Z=[p[1] for p in pts]; W=[p[2] for p in pts]
    fig, (a1,a2) = plt.subplots(1,2, figsize=(11,4.4))
    a1.plot(ns, Z, "o-", color="tab:blue", lw=2, label="graded set g1-g5 (same generator)")
    for n,z in zip(ns,Z): a1.annotate(f"n={n}",(n,z),textcoords="offset points",xytext=(5,6),fontsize=8)
    if paper: a1.scatter([paper[0]],[paper[1]],color="tab:green",marker="D",s=55,zorder=5,label="paper32 (real case, diff. structure)")
    a1.set_xlabel("instance size (nodes)"); a1.set_ylabel("mean final objective Z")
    a1.set_title("Solution cost vs instance size"); a1.legend(fontsize=8)
    a2.plot(ns, W, "s-", color="tab:red", lw=2)
    for n,w in zip(ns,W): a2.annotate(f"{w:.1f}s",(n,w),textcoords="offset points",xytext=(5,6),fontsize=8)
    a2.set_xlabel("instance size (nodes)"); a2.set_ylabel("mean wall-clock per run (s)")
    a2.set_title("Runtime vs instance size (EP-FFD construction dominates at large n)")
    fig.tight_layout(); out=os.path.join(RUN,"plot_size_scaling.png"); fig.savefig(out); plt.close(fig)
    print("wrote", out); return out

if __name__ == "__main__":
    for inst,title in [("g1_n10","Convergence — g1 (10 nodes), 10 seeds"),
                       ("g2_n20","Convergence — g2 (20 nodes), 10 seeds"),
                       ("g3_n40","Convergence — g3 (40 nodes), 10 seeds"),
                       ("paper32","Convergence — paper32 (HepsiJet case), 10 seeds"),
                       ("g4_n80","Convergence — g4 (80 nodes), 5 seeds")]:
        plot_convergence(inst, title)
    plot_sweep("sweep_nants.txt","n_ants","number of ants (swarm size)","Swarm size vs solution quality (g2, 20 nodes)")
    plot_sweep("sweep_rho.txt","rho","evaporation rate ρ","Pheromone evaporation ρ vs quality (g2, 20 nodes)")
    plot_sweep("sweep_wpher.txt","w_pher","pheromone influence on repair w_pher","Pheromone weight vs quality (g2, 20 nodes)")
    plot_sweep("sweep_theta.txt","theta0","initial acceptance threshold θ₀","Acceptance threshold θ₀ vs quality (g2, 20 nodes)")
    plot_sweep("sweep_lsprob.txt","ls_prob","local-search probability","Local-search probability vs quality (g2, 20 nodes)")
    plot_scaling()
    print("PLOTTING DONE")
