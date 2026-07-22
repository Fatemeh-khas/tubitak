#!/usr/bin/env python3
"""Plots for the simple-vs-detailed EP-FFD loading benchmark."""
import csv, sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BUDGET = 500000
csv_path = sys.argv[1] if len(sys.argv) > 1 else "experiments/loading_bench_2026-06-18/bench_results.csv"
outdir   = sys.argv[2] if len(sys.argv) > 2 else "experiments/loading_bench_2026-06-18"
os.makedirs(outdir, exist_ok=True)

rows = list(csv.DictReader(open(csv_path)))
for r in rows:
    r["N"]=int(r["N"]); r["fill"]=float(r["fill"])
    r["sf"]=int(r["simple_feasible"]); r["df"]=int(r["detailed_feasible"])
    r["sus"]=float(r["simple_us"]); r["dus"]=float(r["detailed_us"])
    r["nodes"]=int(r["detailed_nodes"]); r["nfrag"]=int(r["n_frag"]); r["ng"]=int(r["n_groups"])
    r["budget_hit"] = (r["nodes"]>=BUDGET)

C_SIMPLE="#d9534f"; C_DETAIL="#3fb950"; C_BOTH="#58a6ff"; C_NEITHER="#8b949e"; C_BUDGET="#f0883e"
plt.rcParams.update({"figure.dpi":120,"font.size":10,"axes.grid":True,"grid.alpha":0.25})

# ---- 1. Feasibility category bars (paper32 vs synthetic) ----------------
def category(r):
    if r["sf"] and r["df"]: return "Both feasible"
    if not r["sf"] and r["df"]: return "Detailed only"
    if r["sf"] and not r["df"]: return "Simple only(!)"
    return "Both fail"
cats=["Both feasible","Detailed only","Simple only(!)","Both fail"]
colors=[C_BOTH,C_DETAIL,C_SIMPLE,C_NEITHER]
fams=["paper32","synthetic"]
counts={f:[0,0,0,0] for f in fams}
for r in rows: counts[r["family"]][cats.index(category(r))]+=1
fig,ax=plt.subplots(figsize=(8,4.5))
x=np.arange(len(cats)); w=0.38
ax.bar(x-w/2,counts["paper32"],w,label="paper32 (real routes)",color="#1f6feb",edgecolor="k",lw=0.4)
ax.bar(x+w/2,counts["synthetic"],w,label="synthetic",color="#a371f7",edgecolor="k",lw=0.4)
for i,c in enumerate(cats):
    ax.text(x[i]-w/2,counts["paper32"][i]+0.1,counts["paper32"][i],ha="center",fontsize=9)
    ax.text(x[i]+w/2,counts["synthetic"][i]+0.1,counts["synthetic"][i],ha="center",fontsize=9)
ax.set_xticks(x); ax.set_xticklabels(cats); ax.set_ylabel("# instances")
ax.set_title("Feasibility: simple vs detailed EP-FFD  (52 instances)")
ax.legend()
plt.tight_layout(); plt.savefig(f"{outdir}/01_feasibility_categories.png"); plt.close()

# ---- 2. Feasibility rate vs fill bins -----------------------------------
bins=[0,0.4,0.5,0.6,0.7,0.8,0.9,1.0]
labels=[f"{int(bins[i]*100)}-{int(bins[i+1]*100)}%" for i in range(len(bins)-1)]
sr=[]; dr=[]; ns=[]
for i in range(len(bins)-1):
    grp=[r for r in rows if bins[i]<=r["fill"]<bins[i+1]]
    ns.append(len(grp))
    sr.append(100*np.mean([r["sf"] for r in grp]) if grp else 0)
    dr.append(100*np.mean([r["df"] for r in grp]) if grp else 0)
fig,ax=plt.subplots(figsize=(8,4.5))
x=np.arange(len(labels)); w=0.38
ax.bar(x-w/2,sr,w,label="simple EP-FFD",color=C_SIMPLE,edgecolor="k",lw=0.4)
ax.bar(x+w/2,dr,w,label="detailed EP-FFD",color=C_DETAIL,edgecolor="k",lw=0.4)
for i in range(len(labels)): ax.text(x[i],-7,f"n={ns[i]}",ha="center",fontsize=8,color="#555")
ax.set_xticks(x); ax.set_xticklabels(labels); ax.set_ylim(-10,109)
ax.set_xlabel("vehicle fill ratio (box volume / container volume)")
ax.set_ylabel("feasible instances (%)")
ax.set_title("Detailed EP-FFD recovers feasibility at moderate fill")
ax.legend()
plt.tight_layout(); plt.savefig(f"{outdir}/02_feasibility_vs_fill.png"); plt.close()

# ---- 3. Runtime vs N (log) ----------------------------------------------
fig,ax=plt.subplots(figsize=(8,4.5))
Ns=sorted(set(r["N"] for r in rows))
ax.scatter([r["N"] for r in rows],[r["sus"] for r in rows],c=C_SIMPLE,s=24,alpha=0.6,label="simple (per call)")
ax.scatter([r["N"] for r in rows],[r["dus"] for r in rows],c=C_DETAIL,s=24,alpha=0.6,label="detailed (per call)")
# median lines
for col,key,lab in [(C_SIMPLE,"sus","simple median"),(C_DETAIL,"dus","detailed median")]:
    med=[np.median([r[key] for r in rows if r["N"]==n]) for n in Ns]
    ax.plot(Ns,med,color=col,lw=2,marker="o",ms=4)
ax.set_yscale("log"); ax.set_xlabel("number of boxes N"); ax.set_ylabel("runtime per pack call (microseconds, log)")
ax.set_title("Runtime: simple is ~flat & sub-microsecond; detailed grows with N & tightness")
ax.legend()
plt.tight_layout(); plt.savefig(f"{outdir}/03_runtime_vs_N.png"); plt.close()

# ---- 4. Detailed DFS nodes vs N (feasible vs budget-hit) ----------------
fig,ax=plt.subplots(figsize=(8,4.5))
feas=[r for r in rows if r["df"]]; bh=[r for r in rows if r["budget_hit"]]
other=[r for r in rows if not r["df"] and not r["budget_hit"]]
ax.scatter([r["N"] for r in feas],[r["nodes"] for r in feas],c=C_DETAIL,s=30,label="detailed feasible",edgecolor="k",lw=0.3)
ax.scatter([r["N"] for r in other],[r["nodes"] for r in other],c=C_NEITHER,s=30,label="infeasible (search complete)",edgecolor="k",lw=0.3)
ax.scatter([r["N"] for r in bh],[r["nodes"] for r in bh],c=C_BUDGET,s=34,marker="^",label=f"budget hit ({BUDGET:,})",edgecolor="k",lw=0.3)
ax.set_yscale("symlog"); ax.set_xlabel("number of boxes N"); ax.set_ylabel("DFS nodes explored (detailed, symlog)")
ax.set_title("Detailed search effort: cheap when feasible, explodes on hard/infeasible cases")
ax.legend(fontsize=8)
plt.tight_layout(); plt.savefig(f"{outdir}/04_nodes_vs_N.png"); plt.close()

# ---- 5. Runtime scatter simple vs detailed (log-log) --------------------
fig,ax=plt.subplots(figsize=(6.2,6))
def mk(r):
    if r["sf"] and r["df"]: return C_BOTH,"both feasible"
    if not r["sf"] and r["df"]: return C_DETAIL,"detailed only"
    return C_NEITHER,"both fail"
seen=set()
for r in rows:
    c,lab=mk(r)
    ax.scatter(r["sus"],r["dus"],c=c,s=30,alpha=0.75,edgecolor="k",lw=0.3,
               label=lab if lab not in seen else None); seen.add(lab)
lim=[min(r["sus"] for r in rows)*0.5, max(r["dus"] for r in rows)*2]
ax.plot(lim,lim,"--",color="#888",lw=1,label="equal runtime")
ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xlim(lim); ax.set_ylim(lim)
ax.set_xlabel("simple EP-FFD runtime (us)"); ax.set_ylabel("detailed EP-FFD runtime (us)")
ax.set_title("Cost of detailed: per-call runtime\n(above diagonal = detailed slower)")
ax.legend(fontsize=8,loc="lower right")
plt.tight_layout(); plt.savefig(f"{outdir}/05_runtime_scatter.png"); plt.close()

print("wrote 5 PNGs to", outdir)
for f in sorted(os.listdir(outdir)):
    if f.endswith(".png"): print("  ",f)
