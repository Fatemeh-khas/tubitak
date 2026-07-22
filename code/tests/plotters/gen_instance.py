#!/usr/bin/env python3
"""Generate a graded random 3L-MVRPCD instance in the p04 .dat format.
Usage: gen_instance.py <name> <n_pickup> <n_delivery> <seed> <out_path>
Reuses p04's box-type and vehicle-type catalogues; coordinates uniform in
[-50,50]; wide time windows (non-binding, like p04). Every pickup and every
delivery is referenced in the R-matrix (guaranteed positive demand)."""
import random, sys

name, npk, ndl, seed, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]
rng = random.Random(seed)

BOX_TYPES = [  # id, L, W, H, weight, flag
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
TWMAX = 100000.0

def coord():
    return round(rng.uniform(-50, 50), 1)

lines = []
lines.append(f"# {name}.dat -- graded random 3L-MVRPCD instance ({npk}+{ndl}={npk+ndl} nodes)")
lines.append("")
lines.append("[META]")
lines.append(f"name             = {name}")
lines.append(f"n_pickup         = {npk}")
lines.append(f"n_delivery       = {ndl}")
lines.append("n_box_types      = 3")
lines.append("n_vehicle_types  = 3")
lines.append(f"T_pickup_max     = {TWMAX}")
lines.append(f"T_delivery_max   = {TWMAX}")
lines.append("tau              = 30.0")
lines.append("speed            = 1.0")
lines.append("")
lines.append("[DEPOT]")
lines.append(f"0     0.0    0.0    0.0   0.0   {TWMAX}")
lines.append("")
lines.append("[PICKUP_NODES]")
for i in range(1, npk + 1):
    lines.append(f"{i:<6} {coord():8.1f} {coord():8.1f} {rng.choice(SVC):5.1f} 0.0   {TWMAX}")
lines.append("")
lines.append("[DELIVERY_NODES]")
for j in range(npk + 1, npk + ndl + 1):
    lines.append(f"{j:<6} {coord():8.1f} {coord():8.1f} {rng.choice(SVC):5.1f} 0.0   {TWMAX}")
lines.append("")
lines.append("[BOX_TYPES]")
for b in BOX_TYPES:
    lines.append(f"{b[0]:<5} {b[1]:.2f}  {b[2]:.2f}  {b[3]:.2f}   {b[4]:.1f}   {b[5]}")
lines.append("")
lines.append("[R_MATRIX]")
# guarantee coverage: one box per pickup to a paired delivery
rows = []
for i in range(1, npk + 1):
    d = npk + ((i - 1) % ndl) + 1
    rows.append((i, d, rng.randint(1, 3), 1))
# ensure every delivery referenced
referenced = {r[1] for r in rows}
for d in range(npk + 1, npk + ndl + 1):
    if d not in referenced:
        rows.append((rng.randint(1, npk), d, rng.randint(1, 3), 1))
# ~35% extra links for richer demand
for _ in range(int(0.35 * npk)):
    rows.append((rng.randint(1, npk), npk + rng.randint(1, ndl), rng.randint(1, 3), 1))
rows.sort()
for r in rows:
    lines.append(f"{r[0]:<8} {r[1]:<8} {r[2]:<8} {r[3]}")
lines.append("")
lines.append("[VEHICLE_TYPES]")
for v in VEH_TYPES:
    lines.append(f"{v[0]:<5} {v[1]:.1f}   {v[2]:.1f}   {v[3]:.1f}   {v[4]:<8} {v[5]:.1f}  {v[6]:.2f}")
lines.append("")
lines.append("[FLEET]")
cap = max(npk, ndl)
for role in ("pickup", "delivery"):
    lines.append(f"{role:<11} 1      {cap}")
    lines.append(f"{role:<11} 2      {max(2, cap//2)}")
    lines.append(f"{role:<11} 3      {max(2, cap//3)}")
lines.append("")

open(out, "w").write("\n".join(lines))
print(f"wrote {out}: {npk}+{ndl}={npk+ndl} nodes, {len(rows)} R-matrix rows")
