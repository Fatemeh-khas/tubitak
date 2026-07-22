// =============================================================================
// LoadingValidator.cpp — Implementation of the EP-FFD 3D packing validator
// =============================================================================
#include "acoalns/LoadingValidator.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <ostream>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>

namespace acoalns {

// =============================================================================
// Free helper: orient(BoxType, Orientation) -> OrientedBox
// =============================================================================
OrientedBox orient(const BoxType& bt, Orientation o) {
    OrientedBox r{};
    switch (o) {
        case Orientation::LWH: r = {bt.L, bt.W, bt.H}; break;
        case Orientation::LHW: r = {bt.L, bt.H, bt.W}; break;
        case Orientation::WLH: r = {bt.W, bt.L, bt.H}; break;
        case Orientation::WHL: r = {bt.W, bt.H, bt.L}; break;
        case Orientation::HLW: r = {bt.H, bt.L, bt.W}; break;
        case Orientation::HWL: r = {bt.H, bt.W, bt.L}; break;
    }
    return r;
}

// =============================================================================
// assign_visit_groups
// =============================================================================
//   Delivery [d_1..d_m]:  d_k -> group (k-1)            (group 0 = first to be
//                                                        unloaded = nearest door)
//   Pickup   [p_1..p_m]:  p_k -> group (m-k)            (so the LAST pickup
//                                                        ends up at group 0,
//                                                        i.e. shallowest)
// Returns a vector indexed parallel to route.nodes().
// =============================================================================
std::vector<int> assign_visit_groups(const Route& route) {
    const int m = route.size();
    std::vector<int> g(m, 0);
    if (route.stage() == Stage::Delivery) {
        for (int k = 0; k < m; ++k) g[k] = k;
    } else {
        for (int k = 0; k < m; ++k) g[k] = m - 1 - k;
    }
    return g;
}

// =============================================================================
// Geometry primitives (anonymous helpers)
// =============================================================================
namespace {

inline bool overlaps_1d(double a0, double a1, double b0, double b1, double eps) {
    // Intervals [a0, a1] and [b0, b1] overlap with strict positive measure
    // (endpoints touching is NOT overlap).
    return (a0 + eps < b1) && (b0 + eps < a1);
}

inline bool overlap_3d(double x, double y, double z,
                       double dx, double dy, double dz,
                       const PackedItem& q, double eps) {
    return overlaps_1d(x, x + dx, q.x, q.x + q.dx, eps) &&
           overlaps_1d(y, y + dy, q.y, q.y + q.dy, eps) &&
           overlaps_1d(z, z + dz, q.z, q.z + q.dz, eps);
}

}  // namespace

// =============================================================================
// LoadingValidator member implementations
// =============================================================================
LoadingValidator::LoadingValidator(const Problem& problem)
    : problem_(&problem), params_() {}

LoadingValidator::LoadingValidator(const Problem& problem, const Params& params)
    : problem_(&problem), params_(params) {}

std::vector<Orientation> LoadingValidator::enumerate_orientations() const {
    if (params_.allow_all_orientations) {
        return {Orientation::LWH, Orientation::LHW,
                Orientation::WLH, Orientation::WHL,
                Orientation::HLW, Orientation::HWL};
    }
    // "This side up" -- keep H as the vertical axis.
    return {Orientation::LWH, Orientation::WLH};
}

// -----------------------------------------------------------------------------
// stable: at least stability_alpha of the bottom face (dx * dy) is supported.
// -----------------------------------------------------------------------------
bool LoadingValidator::stable(double x, double y, double z,
                              double dx, double dy,
                              const std::vector<PackedItem>& placed) const {
    if (z <= params_.eps) return true;  // resting on floor

    const double total_area = dx * dy;
    if (total_area <= params_.eps) return false;

    // Sweep-line area: collect rectangular intersections with the top faces
    // of every placed box whose top is at z (within eps). Sum their union by
    // rectangle decomposition.
    struct Rect { double x0, y0, x1, y1; };
    std::vector<Rect> rects;
    rects.reserve(placed.size());
    for (const auto& q : placed) {
        const double q_top = q.z + q.dz;
        if (std::fabs(q_top - z) > params_.eps) continue;
        const double rx0 = std::max(x,        q.x);
        const double ry0 = std::max(y,        q.y);
        const double rx1 = std::min(x + dx,   q.x + q.dx);
        const double ry1 = std::min(y + dy,   q.y + q.dy);
        if (rx0 + params_.eps < rx1 && ry0 + params_.eps < ry1) {
            rects.push_back({rx0, ry0, rx1, ry1});
        }
    }
    if (rects.empty()) return false;

    // Compute the union area by coordinate compression + cell sweep. n is
    // small (rarely > a few dozen), so O(n^3) is fine.
    std::vector<double> xs, ys;
    xs.reserve(rects.size() * 2);
    ys.reserve(rects.size() * 2);
    for (const auto& r : rects) {
        xs.push_back(r.x0); xs.push_back(r.x1);
        ys.push_back(r.y0); ys.push_back(r.y1);
    }
    std::sort(xs.begin(), xs.end());
    std::sort(ys.begin(), ys.end());
    xs.erase(std::unique(xs.begin(), xs.end(),
                         [&](double a, double b){ return std::fabs(a-b) < params_.eps; }),
             xs.end());
    ys.erase(std::unique(ys.begin(), ys.end(),
                         [&](double a, double b){ return std::fabs(a-b) < params_.eps; }),
             ys.end());

    double covered = 0.0;
    for (size_t i = 0; i + 1 < xs.size(); ++i) {
        for (size_t j = 0; j + 1 < ys.size(); ++j) {
            const double cx = 0.5 * (xs[i] + xs[i+1]);
            const double cy = 0.5 * (ys[j] + ys[j+1]);
            for (const auto& r : rects) {
                if (cx > r.x0 - params_.eps && cx < r.x1 + params_.eps &&
                    cy > r.y0 - params_.eps && cy < r.y1 + params_.eps) {
                    covered += (xs[i+1] - xs[i]) * (ys[j+1] - ys[j]);
                    break;
                }
            }
        }
    }
    return covered >= params_.stability_alpha * total_area - params_.eps;
}

// -----------------------------------------------------------------------------
// feasible_placement: full per-(orientation, EP) feasibility check
// -----------------------------------------------------------------------------
bool LoadingValidator::feasible_placement(
        double x, double y, double z,
        double dx, double dy, double dz,
        int    visit_group,
        bool   fragile,
        const VehicleType& vt,
        const std::vector<PackedItem>& placed,
        std::string* why) const {

    auto fail = [&](const char* msg) -> bool {
        if (why) *why = msg;
        return false;
    };

    // 1. Container fit
    if (x < -params_.eps || y < -params_.eps || z < -params_.eps)
        return fail("origin outside container");
    if (x + dx > vt.L_int + params_.eps) return fail("exceeds L_int");
    if (y + dy > vt.W_int + params_.eps) return fail("exceeds W_int");
    if (z + dz > vt.H_int + params_.eps) return fail("exceeds H_int");

    // 2. No overlap with placed items
    for (const auto& q : placed) {
        if (overlap_3d(x, y, z, dx, dy, dz, q, params_.eps))
            return fail("overlap with placed item");
    }

    // 3. Stability
    if (!stable(x, y, z, dx, dy, placed))
        return fail("insufficient support area");

    // 4. Fragility:  no non-fragile box may be stacked on top of a fragile one.
    //    For the new candidate box, check if it would be sitting on any
    //    fragile box (i.e. resting on its top face). If the new box is not
    //    fragile, that violates the rule.
    if (params_.enforce_fragility && !fragile) {
        for (const auto& q : placed) {
            if (!q.fragile) continue;
            const double q_top = q.z + q.dz;
            if (std::fabs(z - q_top) > params_.eps) continue;
            // Top face of q overlaps bottom face of new box?
            if (overlaps_1d(x, x + dx, q.x, q.x + q.dx, params_.eps) &&
                overlaps_1d(y, y + dy, q.y, q.y + q.dy, params_.eps)) {
                return fail("non-fragile stacked on fragile");
            }
        }
    }
    // Conversely: if the candidate IS fragile, we still need to ensure no
    // non-fragile item gets placed on top of it later. We can't predict the
    // future, but stack-on-fragile is policed at the moment a non-fragile
    // candidate is checked — symmetrically. Nothing to do here at insertion
    // time except *flag* this box as fragile so future checks see it.

    // 5. LIFO. Door is at Y = W_int; items unloaded EARLIER (lower
    //    visit_group) must be at HIGHER Y. For a pair (A=earlier, B=later)
    //    with X- and Z-projection overlap, the rule is A.y >= B.y, otherwise
    //    B is in front of A and physically blocks A's extraction.
    //
    //    In the placement check below, q is the already-placed item and
    //    "new" is the candidate box.
    //      - gQ < gNew  ->  q is the earlier one. Require q.y >= new.y.
    //                       Violation: q.y < new.y.
    //      - gQ > gNew  ->  new is the earlier one. Require new.y >= q.y.
    //                       Violation: q.y > new.y.
    if (params_.enforce_lifo) {
        for (const auto& q : placed) {
            const bool x_overlap = overlaps_1d(x, x + dx, q.x, q.x + q.dx,
                                               params_.eps);
            const bool z_overlap = overlaps_1d(z, z + dz, q.z, q.z + q.dz,
                                               params_.eps);
            if (!x_overlap || !z_overlap) continue;
            if (q.visit_group < visit_group) {
                // q unloaded earlier; q should be at higher Y than new box.
                if (q.y < y - params_.eps)
                    return fail("LIFO: earlier-group item is behind new box");
            } else if (q.visit_group > visit_group) {
                // q unloaded later; new box should be at higher Y than q.
                if (q.y > y + params_.eps)
                    return fail("LIFO: later-group item is in front of new box");
            }
            // same group: no LIFO constraint between them
        }
    }

    return true;
}

// -----------------------------------------------------------------------------
// EP list housekeeping
// -----------------------------------------------------------------------------
bool LoadingValidator::same_ep(const ExtremePoint& a, const ExtremePoint& b) const {
    return std::fabs(a.x - b.x) < params_.eps &&
           std::fabs(a.y - b.y) < params_.eps &&
           std::fabs(a.z - b.z) < params_.eps;
}

void LoadingValidator::sort_eps(std::vector<ExtremePoint>& eps) const {
    std::sort(eps.begin(), eps.end(), [](const ExtremePoint& a, const ExtremePoint& b) {
        if (a.z != b.z) return a.z < b.z;
        if (a.y != b.y) return a.y < b.y;
        return a.x < b.x;
    });
}

void LoadingValidator::update_eps(std::vector<ExtremePoint>& eps,
                                   const PackedItem& last) const {
    // 1. Drop any EP that is now strictly inside the new box.
    eps.erase(std::remove_if(eps.begin(), eps.end(),
        [&](const ExtremePoint& e) {
            return e.x > last.x + params_.eps && e.x < last.x + last.dx - params_.eps &&
                   e.y > last.y + params_.eps && e.y < last.y + last.dy - params_.eps &&
                   e.z > last.z + params_.eps && e.z < last.z + last.dz - params_.eps;
        }), eps.end());

    // 2. Generate three new EPs at the three obvious corners.
    const std::vector<ExtremePoint> candidates = {
        {last.x + last.dx, last.y,             last.z            },
        {last.x,           last.y + last.dy,   last.z            },
        {last.x,           last.y,             last.z + last.dz  }
    };
    for (const auto& c : candidates) {
        bool dup = false;
        for (const auto& e : eps) if (same_ep(e, c)) { dup = true; break; }
        if (!dup) eps.push_back(c);
    }
    sort_eps(eps);
}

// -----------------------------------------------------------------------------
// pack: the workhorse
// -----------------------------------------------------------------------------
LoadingPlan LoadingValidator::pack(const std::vector<int>& item_ids,
                                   const std::vector<int>& visit_groups,
                                   const VehicleType& vt) const {
    // -------------------------------------------------------------------------
    // Mode dispatch. When mode == DeepFreeGrid AND the route is small enough,
    // we either try greedy first then fall back to deep, or jump straight to
    // deep (deep_try_greedy_first controls this). Otherwise the original
    // greedy code path below runs unchanged — the ALNS hot path is preserved.
    // -------------------------------------------------------------------------
    if ((params_.mode == SearchMode::DeepFreeGrid ||
         params_.mode == SearchMode::EpBacktrack) &&
        static_cast<int>(item_ids.size()) <= params_.max_items_for_deep) {
        if (params_.deep_try_greedy_first) {
            // Run greedy first; if feasible, that's the answer (it's faster
            // and the deep result would not be better for a feasibility-only
            // objective).
            LoadingValidator greedy_v(*problem_, params_);
            greedy_v.params_.mode = SearchMode::Greedy;  // local override
            const auto greedy_plan = greedy_v.pack(item_ids, visit_groups, vt);
            if (greedy_plan.feasible) return greedy_plan;
        }
        // Tiered fallback: EpBacktrack is the light, position-preserving search
        // (recovers Mode-1 greedy lock-in); DeepFreeGrid is the heavier free-
        // position search (also recovers Mode-2). Pick per the mode.
        if (params_.mode == SearchMode::EpBacktrack)
            return pack_backtrack(item_ids, visit_groups, vt);
        return pack_deep(item_ids, visit_groups, vt);
    }

    LoadingPlan plan;
    plan.n_attempted = static_cast<int>(item_ids.size());

    // -------------------------------------------------------------------------
    // 1. Sort items: visit_group asc, fragile asc, base_area desc, volume desc.
    //    Sorting fragile asc means "non-fragile first" so heavier-load items
    //    go down (more support coverage); fragile items go on top.
    // -------------------------------------------------------------------------
    struct Entry {
        int    item_id;
        int    visit_group;
        int    box_type;
        bool   fragile;
        double base_area;   // L * W of the largest face
        double volume;
    };
    std::vector<Entry> entries;
    entries.reserve(item_ids.size());
    const auto& items = problem_->items();
    const auto& bts   = problem_->box_types();
    for (size_t i = 0; i < item_ids.size(); ++i) {
        const int iid = item_ids[i];
        const auto& it = items[iid];
        const auto& bt = bts[it.box_type];
        const double base_area = std::max({bt.L * bt.W, bt.L * bt.H, bt.W * bt.H});
        const double volume    = bt.L * bt.W * bt.H;
        entries.push_back({iid, visit_groups[i], it.box_type, bt.fragile,
                            base_area, volume});
    }
    // Sort key depends on the chosen strategy. Visit-group is ALWAYS the
    // primary key (LIFO requirement). Within a group, the strategies differ
    // in how they break ties.
    const auto strategy = params_.sort_strategy;
    std::sort(entries.begin(), entries.end(), [strategy](const Entry& a, const Entry& b) {
        if (a.visit_group != b.visit_group) return a.visit_group < b.visit_group;
        switch (strategy) {
            case SortStrategy::NonFragileFirst:
                if (a.fragile   != b.fragile)   return !a.fragile;
                if (a.base_area != b.base_area) return a.base_area > b.base_area;
                return a.volume > b.volume;
            case SortStrategy::FragileFirst:
                if (a.fragile   != b.fragile)   return a.fragile;
                if (a.base_area != b.base_area) return a.base_area > b.base_area;
                return a.volume > b.volume;
            case SortStrategy::VolumeFirstNoFrag:
                if (a.volume    != b.volume)    return a.volume > b.volume;
                if (a.base_area != b.base_area) return a.base_area > b.base_area;
                return !a.fragile;
            case SortStrategy::BaseAreaFirst:
                if (a.base_area != b.base_area) return a.base_area > b.base_area;
                if (a.fragile   != b.fragile)   return !a.fragile;
                return a.volume > b.volume;
            case SortStrategy::FragileFirstThenVolume:
                if (a.fragile   != b.fragile)   return a.fragile;
                if (a.volume    != b.volume)    return a.volume > b.volume;
                return a.base_area > b.base_area;
        }
        return false;
    });

    // -------------------------------------------------------------------------
    // 2. Initialize EP list.
    // -------------------------------------------------------------------------
    std::vector<ExtremePoint> eps = {ExtremePoint{0.0, 0.0, 0.0}};

    // -------------------------------------------------------------------------
    // 3. Iterate items, place each.
    // -------------------------------------------------------------------------
    auto orientations = enumerate_orientations();
    for (const auto& e : entries) {
        const auto& bt = bts[e.box_type];

        bool placed_ok = false;
        for (const auto& ep : eps) {
            for (const auto& o : orientations) {
                OrientedBox ob = orient(bt, o);
                std::string why;
                if (feasible_placement(ep.x, ep.y, ep.z,
                                       ob.dx, ob.dy, ob.dz,
                                       e.visit_group,
                                       e.fragile,
                                       vt,
                                       plan.items,
                                       &why)) {
                    PackedItem pi;
                    pi.item_id     = e.item_id;
                    pi.box_type    = e.box_type;
                    pi.x           = ep.x;
                    pi.y           = ep.y;
                    pi.z           = ep.z;
                    pi.dx          = ob.dx;
                    pi.dy          = ob.dy;
                    pi.dz          = ob.dz;
                    pi.orientation = o;
                    pi.visit_group = e.visit_group;
                    pi.fragile     = e.fragile;
                    plan.items.push_back(pi);

                    update_eps(eps, pi);
                    placed_ok = true;
                    break;
                }
            }
            if (placed_ok) break;
        }
        if (!placed_ok) {
            std::ostringstream oss;
            oss << "could not place item " << e.item_id
                << " (box_type=" << bt.id
                << ", visit_group=" << e.visit_group << ")";
            plan.fail_reason = oss.str();
            plan.feasible    = false;
            plan.n_placed    = static_cast<int>(plan.items.size());
            plan.remaining_eps = eps;
            return plan;
        }
    }

    plan.feasible    = true;
    plan.n_placed    = static_cast<int>(plan.items.size());
    plan.remaining_eps = eps;
    return plan;
}

// =============================================================================
// pack_backtrack — exhaustive DFS over (item ordering, orientation, original
// 3-EP candidate set). Reuses feasible_placement() so the accepted packing
// satisfies exactly the same constraints as the greedy/solver paths. Removes
// only the greedy lock-in (Mode 1); the position set is NOT widened.
// =============================================================================
LoadingPlan LoadingValidator::pack_backtrack(
        const std::vector<int>& item_ids,
        const std::vector<int>& visit_groups,
        const VehicleType& vt) const {

    LoadingPlan plan;
    plan.used_deep   = true;   // produced by a non-greedy search
    plan.n_attempted = static_cast<int>(item_ids.size());

    const auto& items_ref = problem_->items();
    const auto& bts       = problem_->box_types();
    const auto orientations = enumerate_orientations();

    const size_t N = item_ids.size();
    if (N == 0) { plan.feasible = true; return plan; }

    // Per-item static data.
    struct Item { int item_id; int box_type; int visit_group; bool fragile; };
    std::vector<Item> its(N);
    for (size_t i = 0; i < N; ++i) {
        const auto& it = items_ref[item_ids[i]];
        its[i] = { item_ids[i], it.box_type, visit_groups[i],
                   bts[it.box_type].fragile };
    }

    // Local EP-spawn mirroring update_eps() but functional (for backtracking):
    // drop the used EP, drop candidates swallowed by ANY placed box, add the
    // three corner candidates of `last`, dedup, keep in-container only.
    auto spawn = [&](const std::vector<ExtremePoint>& cur, size_t used_idx,
                     const PackedItem& last,
                     const std::vector<PackedItem>& placed) {
        std::vector<ExtremePoint> next;
        next.reserve(cur.size() + 3);
        for (size_t i = 0; i < cur.size(); ++i)
            if (i != used_idx) next.push_back(cur[i]);
        const ExtremePoint cand[3] = {
            {last.x + last.dx, last.y,            last.z           },
            {last.x,           last.y + last.dy,  last.z           },
            {last.x,           last.y,            last.z + last.dz }
        };
        for (const auto& c : cand) {
            if (c.x > vt.L_int + params_.eps ||
                c.y > vt.W_int + params_.eps ||
                c.z > vt.H_int + params_.eps) continue;
            bool swallowed = false;
            for (const auto& p : placed) {
                if (c.x > p.x + params_.eps && c.x < p.x + p.dx - params_.eps &&
                    c.y > p.y + params_.eps && c.y < p.y + p.dy - params_.eps &&
                    c.z > p.z + params_.eps && c.z < p.z + p.dz - params_.eps) {
                    swallowed = true; break;
                }
            }
            if (swallowed) continue;
            bool dup = false;
            for (const auto& e : next) if (same_ep(e, c)) { dup = true; break; }
            if (!dup) next.push_back(c);
        }
        return next;
    };

    std::vector<bool>       used(N, false);
    std::vector<PackedItem> placed;
    placed.reserve(N);
    uint64_t nodes = 0;
    bool budget_hit = false;
    const uint64_t budget = params_.max_dfs_nodes;

    std::function<bool(std::vector<ExtremePoint>&)> dfs =
        [&](std::vector<ExtremePoint>& eps) -> bool {
        if (nodes >= budget) { budget_hit = true; return false; }
        ++nodes;
        if (placed.size() == N) return true;   // feasible_placement enforced all

        for (size_t i = 0; i < N; ++i) {
            if (used[i]) continue;
            const auto& bt = bts[its[i].box_type];
            for (const auto& o : orientations) {
                const OrientedBox ob = orient(bt, o);
                for (size_t k = 0; k < eps.size(); ++k) {
                    if (nodes >= budget) { budget_hit = true; return false; }
                    if (!feasible_placement(eps[k].x, eps[k].y, eps[k].z,
                                            ob.dx, ob.dy, ob.dz,
                                            its[i].visit_group, its[i].fragile,
                                            vt, placed, nullptr))
                        continue;
                    PackedItem pi;
                    pi.item_id = its[i].item_id; pi.box_type = its[i].box_type;
                    pi.x = eps[k].x; pi.y = eps[k].y; pi.z = eps[k].z;
                    pi.dx = ob.dx;   pi.dy = ob.dy;   pi.dz = ob.dz;
                    pi.orientation = o; pi.visit_group = its[i].visit_group;
                    pi.fragile = its[i].fragile;

                    used[i] = true;
                    placed.push_back(pi);
                    std::vector<ExtremePoint> next = spawn(eps, k, pi, placed);
                    if (dfs(next)) return true;
                    placed.pop_back();
                    used[i] = false;
                }
            }
        }
        return false;
    };

    std::vector<ExtremePoint> eps0 = {ExtremePoint{0.0, 0.0, 0.0}};
    const bool ok = dfs(eps0);

    plan.dfs_nodes      = nodes;
    plan.dfs_budget_hit = budget_hit;
    plan.n_placed       = static_cast<int>(placed.size());
    plan.items          = placed;
    plan.feasible       = ok;
    if (!ok) {
        plan.fail_reason = budget_hit
            ? "pack_backtrack: node budget exhausted"
            : "pack_backtrack: no feasible packing exists under 3-EP rule";
    }
    return plan;
}

// =============================================================================
// build_axis_grid — free-position grid generator (one axis).
// -----------------------------------------------------------------------------
// Given a multiset of box-side lengths that could land on this axis, returns
// every subset sum in [0, limit] sorted ascending. This is the same search
// space the paper's MILP uses for the box-origin coordinates.
//
// Implementation: classic subset-sum DP over a set<double> keyed with eps-
// tolerant comparator. Worst-case set size grows multiplicatively; we truncate
// at `params_.max_grid_per_axis` by uniform thinning if the set explodes
// (extremely unlikely for the small instances this is intended for).
// =============================================================================
std::vector<double> LoadingValidator::build_axis_grid(
        const std::vector<double>& side_lengths, double limit) const {
    const double EPS = params_.eps;

    // Use a sorted vector and dedup with EPS tolerance.
    auto canon = [&](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end(),
                            [&](double a, double b){ return std::fabs(a - b) < EPS; }),
                v.end());
    };

    std::vector<double> grid = {0.0};
    for (double d : side_lengths) {
        if (d <= EPS) continue;
        const size_t pre = grid.size();
        grid.reserve(pre * 2);
        for (size_t i = 0; i < pre; ++i) {
            const double s = grid[i] + d;
            if (s <= limit + EPS) grid.push_back(s);
        }
        canon(grid);
        if (static_cast<int>(grid.size()) > params_.max_grid_per_axis * 4) {
            // Drastic blow-up. Truncate keeping endpoints + uniform stride.
            std::vector<double> thinned;
            thinned.reserve(static_cast<size_t>(params_.max_grid_per_axis));
            const double step = static_cast<double>(grid.size() - 1) /
                                (params_.max_grid_per_axis - 1);
            for (int k = 0; k < params_.max_grid_per_axis; ++k) {
                const size_t idx = std::min(grid.size() - 1,
                                            static_cast<size_t>(k * step));
                thinned.push_back(grid[idx]);
            }
            canon(thinned);
            grid = std::move(thinned);
        }
    }

    // Always include 0 and limit (rounded to limit exactly).
    if (grid.empty() || grid.front() > EPS) grid.insert(grid.begin(), 0.0);
    return grid;
}

// =============================================================================
// pack_deep — exhaustive DFS over (item ordering, free-position grid,
// orientation). Returns the first feasible packing found, or the best partial
// packing if the search budget is exhausted.
//
// Algorithm sketch:
//   1. Same sort as pack() to seed the visit-group order (LIFO).
//   2. For each axis, build the free-position grid from box side lengths.
//   3. Recursive DFS:
//        state = (next-index, set of remaining indices within current visit
//                 group, placed[])
//        try each remaining item in the same visit group as the next slot,
//        then for that item try every (grid x grid x grid, orientation)
//        that is feasible_placement().
//        On success, recurse; on full success, return.
//      When visit group exhausts, advance to next group.
//   4. If no permutation succeeds, return best partial result.
// =============================================================================
LoadingPlan LoadingValidator::pack_deep(
        const std::vector<int>& item_ids,
        const std::vector<int>& visit_groups,
        const VehicleType& vt) const {

    LoadingPlan plan;
    plan.used_deep    = true;
    plan.n_attempted  = static_cast<int>(item_ids.size());

    const auto& items_ref = problem_->items();
    const auto& bts       = problem_->box_types();
    const auto orientations = enumerate_orientations();

    // Build "Entry" list mirroring pack().
    struct Entry {
        int    item_id;
        int    visit_group;
        int    box_type;
        bool   fragile;
        double base_area;
        double volume;
    };
    std::vector<Entry> entries;
    entries.reserve(item_ids.size());
    for (size_t i = 0; i < item_ids.size(); ++i) {
        const int iid = item_ids[i];
        const auto& it = items_ref[iid];
        const auto& bt = bts[it.box_type];
        const double base_area = std::max({bt.L * bt.W, bt.L * bt.H, bt.W * bt.H});
        const double volume    = bt.L * bt.W * bt.H;
        entries.push_back({iid, visit_groups[i], it.box_type, bt.fragile,
                            base_area, volume});
    }
    // Sort by visit_group, then heuristic (helps DFS find feasible early).
    std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
        if (a.visit_group != b.visit_group) return a.visit_group < b.visit_group;
        if (a.fragile     != b.fragile)     return !a.fragile;
        if (a.base_area   != b.base_area)   return a.base_area > b.base_area;
        return a.volume > b.volume;
    });

    // Collect side lengths from all entries × all orientations -> per-axis sets.
    std::vector<double> dims_x, dims_y, dims_z;
    dims_x.reserve(entries.size() * 6);
    dims_y.reserve(entries.size() * 6);
    dims_z.reserve(entries.size() * 6);
    for (const auto& e : entries) {
        const auto& bt = bts[e.box_type];
        for (auto o : orientations) {
            OrientedBox ob = orient(bt, o);
            dims_x.push_back(ob.dx);
            dims_y.push_back(ob.dy);
            dims_z.push_back(ob.dz);
        }
    }
    // Dedup before subset-sum DP to keep grid size manageable.
    auto dedup = [&](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end(),
                            [&](double a, double b){ return std::fabs(a - b) < params_.eps; }),
                v.end());
    };
    dedup(dims_x); dedup(dims_y); dedup(dims_z);

    const auto grid_x = build_axis_grid(dims_x, vt.L_int);
    const auto grid_y = build_axis_grid(dims_y, vt.W_int);
    const auto grid_z = build_axis_grid(dims_z, vt.H_int);

    // Determine visit-group blocks.
    std::vector<std::pair<int,int>> blocks;   // [lo, hi) per visit_group
    if (!entries.empty()) {
        int lo = 0;
        for (int i = 1; i <= static_cast<int>(entries.size()); ++i) {
            if (i == static_cast<int>(entries.size()) ||
                entries[i].visit_group != entries[lo].visit_group) {
                blocks.emplace_back(lo, i);
                lo = i;
            }
        }
    }

    // DFS state.
    std::vector<PackedItem> placed;
    placed.reserve(entries.size());
    std::vector<bool> used(entries.size(), false);
    LoadingPlan best;
    best.used_deep   = true;
    best.n_attempted = plan.n_attempted;
    uint64_t nodes   = 0;
    bool     budget_hit = false;

    // Recursive lambda via std::function to allow self-reference. We capture
    // by reference and use careful manual undo on backtrack.
    std::function<bool(size_t)> dfs = [&](size_t block_idx) -> bool {
        if (budget_hit) return false;
        if (block_idx >= blocks.size()) return true;  // all groups packed

        const auto [lo, hi] = blocks[block_idx];

        // Enumerate which item to place next within this block. If
        // deep_permute_items is false, force linear order (always lo).
        const int n_in_block = hi - lo;

        // Build candidate items list (only those not yet used in this block).
        std::vector<int> candidates;
        candidates.reserve(static_cast<size_t>(n_in_block));
        for (int i = lo; i < hi; ++i) if (!used[i]) candidates.push_back(i);

        if (candidates.empty()) return dfs(block_idx + 1);

        // If not permuting, just try the first candidate.
        if (!params_.deep_permute_items) {
            int i = candidates.front();
            const auto& e = entries[i];
            const auto& bt = bts[e.box_type];
            for (size_t gz = 0; gz < grid_z.size(); ++gz) {
                for (size_t gy = 0; gy < grid_y.size(); ++gy) {
                    for (size_t gx = 0; gx < grid_x.size(); ++gx) {
                        for (auto o : orientations) {
                            if (++nodes >= params_.max_dfs_nodes) {
                                budget_hit = true;
                                return false;
                            }
                            OrientedBox ob = orient(bt, o);
                            if (!feasible_placement(grid_x[gx], grid_y[gy], grid_z[gz],
                                                    ob.dx, ob.dy, ob.dz,
                                                    e.visit_group, e.fragile,
                                                    vt, placed)) continue;
                            PackedItem pi;
                            pi.item_id     = e.item_id;
                            pi.box_type    = e.box_type;
                            pi.x = grid_x[gx]; pi.y = grid_y[gy]; pi.z = grid_z[gz];
                            pi.dx = ob.dx; pi.dy = ob.dy; pi.dz = ob.dz;
                            pi.orientation = o;
                            pi.visit_group = e.visit_group;
                            pi.fragile     = e.fragile;
                            placed.push_back(pi);
                            used[i] = true;
                            if (static_cast<int>(placed.size()) > best.n_placed) {
                                best.items    = placed;
                                best.n_placed = static_cast<int>(placed.size());
                            }
                            if (dfs(block_idx)) return true;
                            placed.pop_back();
                            used[i] = false;
                            if (budget_hit) return false;
                        }
                    }
                }
            }
            return false;
        }

        // Permute items: try every still-unused item at this position.
        for (int i : candidates) {
            const auto& e = entries[i];
            const auto& bt = bts[e.box_type];
            for (size_t gz = 0; gz < grid_z.size(); ++gz) {
                for (size_t gy = 0; gy < grid_y.size(); ++gy) {
                    for (size_t gx = 0; gx < grid_x.size(); ++gx) {
                        for (auto o : orientations) {
                            if (++nodes >= params_.max_dfs_nodes) {
                                budget_hit = true;
                                return false;
                            }
                            OrientedBox ob = orient(bt, o);
                            if (!feasible_placement(grid_x[gx], grid_y[gy], grid_z[gz],
                                                    ob.dx, ob.dy, ob.dz,
                                                    e.visit_group, e.fragile,
                                                    vt, placed)) continue;
                            PackedItem pi;
                            pi.item_id     = e.item_id;
                            pi.box_type    = e.box_type;
                            pi.x = grid_x[gx]; pi.y = grid_y[gy]; pi.z = grid_z[gz];
                            pi.dx = ob.dx; pi.dy = ob.dy; pi.dz = ob.dz;
                            pi.orientation = o;
                            pi.visit_group = e.visit_group;
                            pi.fragile     = e.fragile;
                            placed.push_back(pi);
                            used[i] = true;
                            if (static_cast<int>(placed.size()) > best.n_placed) {
                                best.items    = placed;
                                best.n_placed = static_cast<int>(placed.size());
                            }
                            if (dfs(block_idx)) return true;
                            placed.pop_back();
                            used[i] = false;
                            if (budget_hit) return false;
                        }
                    }
                }
            }
        }
        return false;
    };

    const bool ok = dfs(0);
    plan.dfs_nodes      = nodes;
    plan.dfs_budget_hit = budget_hit;

    if (ok) {
        plan.feasible = true;
        plan.items    = placed;
        plan.n_placed = static_cast<int>(placed.size());
    } else {
        plan.feasible = false;
        plan.items    = best.items;
        plan.n_placed = best.n_placed;
        std::ostringstream oss;
        oss << "deep DFS exhausted: placed " << plan.n_placed << "/"
            << plan.n_attempted << " (nodes=" << nodes
            << (budget_hit ? ", budget hit" : ", search complete") << ")";
        plan.fail_reason = oss.str();
    }
    return plan;
}

// -----------------------------------------------------------------------------
// pack_with_restarts: if greedy pack fails, try shuffling items WITHIN the
// same visit_group (LIFO order is preserved across groups) and re-pack.
// -----------------------------------------------------------------------------
LoadingPlan LoadingValidator::pack_with_restarts(
        const std::vector<int>&    item_ids,
        const std::vector<int>&    visit_groups,
        const VehicleType&         vt,
        int                        n_restarts) const {
    auto best = pack(item_ids, visit_groups, vt);
    if (best.feasible) return best;
    if (n_restarts <= 0) return best;

    std::mt19937_64 rng(params_.restart_seed);
    std::vector<std::vector<size_t>> by_group;
    int max_g = 0;
    for (int g : visit_groups) max_g = std::max(max_g, g);
    by_group.assign(max_g + 1, {});
    for (size_t i = 0; i < item_ids.size(); ++i)
        by_group[visit_groups[i]].push_back(i);

    for (int t = 0; t < n_restarts; ++t) {
        std::vector<int> shuf_ids, shuf_groups;
        shuf_ids.reserve(item_ids.size());
        shuf_groups.reserve(item_ids.size());
        for (auto& g : by_group) {
            std::shuffle(g.begin(), g.end(), rng);
            for (size_t idx : g) {
                shuf_ids.push_back(item_ids[idx]);
                shuf_groups.push_back(visit_groups[idx]);
            }
        }
        auto plan = pack(shuf_ids, shuf_groups, vt);
        if (plan.feasible) return plan;
        if (plan.n_placed > best.n_placed) best = plan;
    }
    return best;
}

// -----------------------------------------------------------------------------
// validate(Route)  -- wraps pack() with item collection + visit-group setup
// -----------------------------------------------------------------------------
LoadingPlan LoadingValidator::validate(const Route& route) const {
    LoadingPlan plan;
    if (route.empty()) {
        plan.feasible = true;
        return plan;
    }

    const auto& P = *problem_;
    const auto& vt = P.vehicle_types()[
        P.fleet()[route.vehicle_id()].type_id];

    const auto stop_groups = assign_visit_groups(route);

    std::vector<int> item_ids;
    std::vector<int> visit_groups;
    item_ids.reserve(64);
    visit_groups.reserve(64);

    std::unordered_map<int,int> node_to_stop;
    for (int k = 0; k < route.size(); ++k) {
        node_to_stop[route.nodes()[k]] = k;
    }

    for (int k = 0; k < route.size(); ++k) {
        const int node_id = route.nodes()[k];
        for (int iid : P.items_at(node_id)) {
            const auto& it = P.items()[iid];
            const bool relevant = (route.stage() == Stage::Pickup
                                   ? it.from_node == node_id
                                   : it.to_node   == node_id);
            if (!relevant) continue;
            item_ids.push_back(iid);
            visit_groups.push_back(stop_groups[k]);
        }
    }

    plan = pack(item_ids, visit_groups, vt);
    return plan;
}

// -----------------------------------------------------------------------------
// print
// -----------------------------------------------------------------------------
void LoadingValidator::print(const LoadingPlan& plan, std::ostream& os) {
    os << "LoadingPlan(feasible=" << (plan.feasible ? "yes" : "no")
       << ", placed=" << plan.n_placed << "/" << plan.n_attempted;
    if (!plan.fail_reason.empty()) os << ", reason=\"" << plan.fail_reason << "\"";
    os << ")\n";
    for (const auto& p : plan.items) {
        os << "  item " << p.item_id
           << " bt=" << p.box_type
           << " group=" << p.visit_group
           << (p.fragile ? " [FRAGILE]" : "")
           << "  origin=(" << p.x << ", " << p.y << ", " << p.z << ")"
           << "  dims=(" << p.dx << ", " << p.dy << ", " << p.dz << ")"
           << "  orient=" << static_cast<int>(p.orientation) << "\n";
    }
}

}  // namespace acoalns
