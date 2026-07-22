# problem_set — varied 3L-MVRPCD instance library

**108 instances** that vary the five problem dimensions independently, for broad
experimentation. Same `.dat` format the C++ `Problem::load()` parses. Reproducible:
`python July02_Experiments/tools/make_problem_set.py` regenerates the whole set
bit-for-bit (fixed seeds). Per-instance properties are in **`manifest.csv`**.

This complements the other instance sets: the g-series (g1–g7), the 26 MM
instances (`from_mm/`), and the `benchmark100/` comparison set.

## Dimensions varied (the columns in `manifest.csv`)
`n_pickup, n_delivery, n_nodes, n_box_types, n_vehicle_types, max_per_order
(boxes per order line), fleet_tightness, seed`, plus derived
`n_orders, total_boxes, total_volume_m3, total_weight_kg, fleet_capacity_m3,
vol_utilization`.

## Families (one dimension varied at a time)

| Family | Folder | Count | Varies | Range |
|--------|--------|-------|--------|-------|
| Size | `size/` | 30 | nodes | 10, 20, 40, 60, 80, 120, 160, 200, 300, 400 (×3 seeds) |
| Box types | `boxtypes/` | 15 | n_box_types | 1, 2, 3, 4, 5 (×3 seeds, n=60) |
| Vehicles | `vehicles/` | 15 | n_vehicle_types | 1 (homogeneous) … 5 (heterogeneous) (×3, n=60) |
| Density | `density/` | 15 | max boxes per order | 1, 2, 3, 4, 6 (×3, n=60) |
| Fleet | `fleet/` | 9 | fleet_tightness | loose, normal, tight (×3, n=60) |
| Mixed | `mixed/` | 24 | all dimensions | random combinations |

Totals: 108 instances; **10–400 nodes**, **1–5 box types**, **1–5 vehicle types**,
**13–744 boxes** per instance (mean ≈ 164).

## Catalogues (drawn from, first *k* used)
- **Box types** (id; L×W×H m; kg; fragile): 1: .40×.30×.30, 8, no · 2: .60×.40×.40,
  15, no · 3: .80×.60×.50, 25, **yes** · 4: 1.0×.70×.60, 40, no · 5: 1.2×.80×.70,
  55, **yes**.
- **Vehicle types** (id; L×W×H m; wcap kg; fixed; var): 1: 3×2×2, 1000, 60, .40 ·
  2: 4×2.2×2.2, 1500, 80, .50 · 3: 6×2.4×2.6, 3000, 140, .75 · 4: 7×2.5×2.8, 4000,
  180, .90 · 5: 9×2.6×3.0, 6000, 240, 1.10.

## Feasibility (by construction)
Every instance is constructible: per-node demand is capped at 0.85× the largest
available vehicle (volume **and** weight), and the largest vehicle type is stocked
with ≥ one unit per node, so the savings "one-vehicle-per-node" start always
succeeds. Time windows are wide (non-binding), like the g-series.

## Validation status (2026-06-29)
- Size family (n10/n20/n40, default config): solver returns **feasible**.
- Vehicles extreme (homogeneous single vehicle type, n60): **feasible** (~7 s).
- Other dimensions are feasible by the construction guarantee above.
- ⚠ **High-density and large instances are slow to initialize** (savings init is
  not bounded by `time_budget`; see [[Complexity_Analysis]]). Before a big
  campaign on `density/m6`, `size/n200+`, or heavy `mixed` instances, run a quick
  feasibility/timing probe (1 run, `--max_iter 1`).

## Using the set
```bash
# one instance
experiment_driver --instance code/instances/problem_set/size/ps_size_n60_s1.dat --n_runs 5
# a whole family
for f in code/instances/problem_set/boxtypes/*.dat; do
  experiment_driver --instance "$f" --n_runs 10 --prefix results/box/$(basename "$f" .dat)
done
```
To drive it from the runner, point a topic's `instances_override` at chosen files
(see `July02_Experiments/configs/topics.json`).
