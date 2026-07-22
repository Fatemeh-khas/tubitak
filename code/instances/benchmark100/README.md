# benchmark100 — 100-instance comparison set

100 graded 3L-MVRPCD instances for the July-02 **comparison study** (committee
request: "build a benchmark set of 100 instances").

**Composition:** 5 sizes × 20 seeds = 100 instances.

| size (nodes) | pickup+delivery | seeds | count |
|--------------|-----------------|-------|-------|
| 20  | 10+10 | 1..20 | 20 |
| 40  | 20+20 | 1..20 | 20 |
| 60  | 30+30 | 1..20 | 20 |
| 80  | 40+40 | 1..20 | 20 |
| 100 | 50+50 | 1..20 | 20 |

Files: `bench_n<N>_s<seed>.dat`. Same `.dat` format and catalogue as the g-series
(so `Problem::load` reads them unchanged). Sizes are kept ≤100 nodes so each
instance can be run 10–20 times within a reasonable budget; the larger scale
study uses g6_n200 / g7_n400 separately.

**Reproducible:** `python July02_Experiments/tools/make_instances.py` regenerates
this set bit-for-bit (fixed seeds via `gen_big_instance.py`).

**Using it in a run:** point a topic's `instances_override` at these files, or run
the driver directly over the folder, e.g.:

```bash
for f in code/instances/benchmark100/*.dat; do
  experiment_driver --instance "$f" --n_runs 10 --prefix results/bench/$(basename "$f" .dat)
done
```
