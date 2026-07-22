#!/usr/bin/env python3
"""Generate a TIGHT / HARD small 3L-MVRPCD instance (same .dat format as gen_instance.py).

Unlike gen_instance.py (non-binding TW, generous fleet -> always feasible, LS-easy),
this generator makes small instances that are COMBINATORIALLY HARD on purpose, so that:
  * time windows + fleet limits FORCE infeasibility -> exercises R1/R2 feasibility repair
    and reproduces the SavingsInitializer::absorb_orphans path,
  * many fast iterations run -> the ACO swarm/pheromone actually has room to matter.

Tightness is a single graded knob (0..3):
  0 = loose      (baseline feasible, like p04)
  1 = moderate   (binding-ish TW, slightly reduced fleet)
  2 = tight      (tight TW + reduced fleet + heavier boxes -> forces repair)
  3 = very tight (over-constrained -> often infeasible / stresses construction)

Usage:
  gen_tight_instance.py <name> <n_pickup> <n_delivery> <seed> <tightness> <out_path>
"""
import random, sys, math

name   = sys.argv[1]
npk    = int(sys.argv[2])
ndl    = int(sys.argv[3])
seed   = int(sys.argv[4])
tight  = int(sys.argv[5])
out    = sys.argv[6]
rng = random.Random(seed)

# --- catalogues (reuse p04's, but tightness biases box choice toward big ones) ---
BOX_TYPES = [  # id, L, W, H, weight, fragile-flag
    (1, 0.60, 0.40, 0.40, 15.0, 0),
    (2, 0.80, 0.60, 0.50, 25.0, 1),
    (3, 1.00, 0.70, 0.60, 40.0, 0),
]
VEH_TYPES = [  # id, L, W, H, wcap, fixed, var
    (1, 4.0, 2.2, 2.2, 1500, 80.0, 0.50),
    (2, 6.0, 2.4, 2.6, 3000, 140.0, 0.75),
    (3, 7.0, 2.5, 2.8, 4000, 180.0, 0.90),
]
SVC = [5.0, 8.0, 10.0]

# tightness-driven knobs ------------------------------------------------------
TW_FACTOR   = {0: 1.0e6, 1: 3.0, 2: 1.8, 3: 1.25}[tight]  # latest = TW_FACTOR * radial reach proxy
FLEET_SCALE = {0: 1.0,   1: 0.7, 2: 0.5, 3: 0.35}[tight]  # multiplies per-type vehicle counts
# box-count per R link: heavier as tightness rises
BOX_MIN, BOX_MAX = {0:(1,3), 1:(1,4), 2:(2,5), 3:(3,6)}[tight]
# bias toward bigger box types under tightness
BTYPE_WEIGHTS = {0:[3,2,1], 1:[2,2,2], 2:[1,2,3], 3:[1,2,4]}[tight]
tau, speed = 30.0, 1.0

def coord():
    return round(rng.uniform(-50, 50), 1)

pk_xy = {i: (coord(), coord()) for i in range(1, npk + 1)}
dl_xy = {j: (coord(), coord()) for j in range(npk + 1, npk + ndl + 1)}

def reach(x, y):
    # round-trip-ish proxy: depot->node->depot at given speed, plus service buffer
    return 2.0 * math.hypot(x, y) / speed + tau

def latest_for(x, y):
    if tight == 0:
        return 100000.0
    return round(TW_FACTOR * reach(x, y), 1)

def btype():
    return rng.choices([1, 2, 3], weights=BTYPE_WEIGHTS, k=1)[0]

lines = []
lines.append(f"# {name}.dat -- TIGHT/HARD 3L-MVRPCD instance ({npk}+{ndl}={npk+ndl} nodes, tightness={tight})")
lines.append("")
lines.append("[META]")
lines.append(f"name             = {name}")
lines.append(f"n_pickup         = {npk}")
lines.append(f"n_delivery       = {ndl}")
lines.append("n_box_types      = 3")
lines.append("n_vehicle_types  = 3")
TPMAX = 100000.0 if tight == 0 else round(TW_FACTOR * (2.0 * 70.7 / speed + tau), 1)
lines.append(f"T_pickup_max     = {TPMAX}")
lines.append(f"T_delivery_max   = {TPMAX}")
lines.append(f"tau              = {tau}")
lines.append(f"speed            = {speed}")
lines.append("")
lines.append("[DEPOT]")
lines.append(f"0     0.0    0.0    0.0   0.0   {TPMAX}")
lines.append("")
lines.append("[PICKUP_NODES]")
for i in range(1, npk + 1):
    x, y = pk_xy[i]
    lines.append(f"{i:<6} {x:8.1f} {y:8.1f} {rng.choice(SVC):5.1f} 0.0   {latest_for(x,y):.1f}")
lines.append("")
lines.append("[DELIVERY_NODES]")
for j in range(npk + 1, npk + ndl + 1):
    x, y = dl_xy[j]
    lines.append(f"{j:<6} {x:8.1f} {y:8.1f} {rng.choice(SVC):5.1f} 0.0   {latest_for(x,y):.1f}")
lines.append("")
lines.append("[BOX_TYPES]")
for b in BOX_TYPES:
    lines.append(f"{b[0]:<5} {b[1]:.2f}  {b[2]:.2f}  {b[3]:.2f}   {b[4]:.1f}   {b[5]}")
lines.append("")
lines.append("[R_MATRIX]")
rows = []
for i in range(1, npk + 1):
    d = npk + ((i - 1) % ndl) + 1
    rows.append((i, d, btype(), rng.randint(BOX_MIN, BOX_MAX)))
referenced = {r[1] for r in rows}
for d in range(npk + 1, npk + ndl + 1):
    if d not in referenced:
        rows.append((rng.randint(1, npk), d, btype(), rng.randint(BOX_MIN, BOX_MAX)))
for _ in range(int(0.35 * npk)):
    rows.append((rng.randint(1, npk), npk + rng.randint(1, ndl), btype(), rng.randint(BOX_MIN, BOX_MAX)))
rows.sort()
for r in rows:  # columns: pickup_id  delivery_id  box_type_id(1..3)  count
    lines.append(f"{r[0]:<8} {r[1]:<8} {r[2]:<8} {r[3]}")
lines.append("")
lines.append("[VEHICLE_TYPES]")
for v in VEH_TYPES:
    lines.append(f"{v[0]:<5} {v[1]:.1f}   {v[2]:.1f}   {v[3]:.1f}   {v[4]:<8} {v[5]:.1f}  {v[6]:.2f}")
lines.append("")
lines.append("[FLEET]")
cap = max(npk, ndl)
def fc(n):  # scaled fleet count, at least 1
    return max(1, int(round(n * FLEET_SCALE)))
for role in ("pickup", "delivery"):
    lines.append(f"{role:<11} 1      {fc(cap)}")
    lines.append(f"{role:<11} 2      {fc(max(2, cap//2))}")
    lines.append(f"{role:<11} 3      {fc(max(2, cap//3))}")
lines.append("")

open(out, "w").write("\n".join(lines))
print("wrote", out, "tightness", tight, "TPMAX", TPMAX)
