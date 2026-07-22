// =============================================================================
// SavingsInitializer.cpp — Clarke-Wright savings + EP-FFD bootstrap
// =============================================================================
#include "acoalns/SavingsInitializer.h"

#include "acoalns/LoadingValidator.h"

#include <algorithm>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace acoalns {

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------
SavingsInitializer::SavingsInitializer(const Problem& p)
    : problem_(&p) {}

SavingsInitializer::SavingsInitializer(const Problem& p, const Params& params)
    : problem_(&p), params_(params) {}

// ---------------------------------------------------------------------------
// Pool construction
// ---------------------------------------------------------------------------
std::vector<std::vector<int>> SavingsInitializer::build_pool(Stage s) const {
    std::vector<std::vector<int>> pool(problem_->vehicle_types().size());
    for (const auto& v : problem_->fleet()) {
        if (v.stage == s) pool[v.type_id].push_back(v.id);
    }
    return pool;
}

// ---------------------------------------------------------------------------
// Demand helpers
// ---------------------------------------------------------------------------
double SavingsInitializer::sum_weight(const std::vector<int>& nodes) const {
    double w = 0.0;
    for (int n : nodes) w += problem_->weight_at(n);
    return w;
}
double SavingsInitializer::sum_volume(const std::vector<int>& nodes) const {
    double v = 0.0;
    for (int n : nodes) v += problem_->volume_at(n);
    return v;
}

// ---------------------------------------------------------------------------
// alloc_vehicle: cheapest fitting type. Pops and returns vehicle_id, or -1.
// Only checks weight + volume here; EP-FFD is checked by make_route().
// ---------------------------------------------------------------------------
int SavingsInitializer::alloc_vehicle(double demand_w, double demand_v,
                                      Stage /*s*/,
                                      std::vector<std::vector<int>>& pool) const {
    const auto& types = problem_->vehicle_types();

    // Sort type indices by f_cost ascending (cheapest first).
    std::vector<int> order(types.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(),
              [&](int a, int b){ return types[a].f_cost < types[b].f_cost; });

    for (int t : order) {
        if (pool[t].empty()) continue;
        const auto& vt = types[t];
        if (demand_w > vt.Q + 1e-9) continue;
        const double V_int = vt.L_int * vt.W_int * vt.H_int;
        if (demand_v > V_int + 1e-9) continue;
        // Pop the LAST (LIFO over stack) — cache friendlier than front.
        const int id = pool[t].back();
        pool[t].pop_back();
        return id;
    }
    return -1;
}

void SavingsInitializer::release_vehicle(int vehicle_id, Stage /*s*/,
                                         std::vector<std::vector<int>>& pool) const {
    const int t = problem_->fleet()[vehicle_id].type_id;
    pool[t].push_back(vehicle_id);
}

// ---------------------------------------------------------------------------
// make_route: try to build & validate a route for `nodes` from the pool.
// On success: writes `out`, sets `vehicle_used`, returns true; pool no
// longer contains the vehicle.
// On failure: returns false; pool unchanged.
// ---------------------------------------------------------------------------
bool SavingsInitializer::make_route(const std::vector<int>& nodes,
                                    Stage s, double t_start,
                                    std::vector<std::vector<int>>& pool,
                                    Route& out, int* vehicle_used) const {
    const double dw = sum_weight(nodes);
    const double dv = sum_volume(nodes);

    // We may need to try several vehicle types because an EP-FFD failure on
    // a small vehicle should fall back to the next-cheapest. Repeatedly call
    // alloc_vehicle, validate, release-on-failure, until we succeed or pool
    // is exhausted.
    std::vector<int> tried;
    LoadingValidator lv(*problem_);
    while (true) {
        int vid = alloc_vehicle(dw, dv, s, pool);
        if (vid < 0) {
            // Restore everything we tried.
            for (int v : tried) release_vehicle(v, s, pool);
            return false;
        }
        Route r(*problem_, vid, s);
        r.set_t_start(t_start);
        r.set_nodes(nodes);
        if (!r.is_feasible()) {
            tried.push_back(vid);
            continue;
        }
        auto plan = lv.validate(r);
        if (!plan.feasible) {
            tried.push_back(vid);
            continue;
        }
        // Success. Restore the failed-attempt vehicles.
        for (int v : tried) release_vehicle(v, s, pool);
        if (vehicle_used) *vehicle_used = vid;
        out = std::move(r);
        return true;
    }
}

// ---------------------------------------------------------------------------
// Singletons
// ---------------------------------------------------------------------------
void SavingsInitializer::build_singletons(StageContext& ctx,
                                          const std::vector<double>& t_start_per_node,
                                          Util& rng) const {
    // Sort nodes by demand weight descending (heaviest first — easier to
    // place in dedicated big vehicles before pool depletion). When
    // shuffle_ties is on, randomize ties so different ants get different
    // initial allocations.
    std::vector<int> order = ctx.node_ids;
    if (params_.shuffle_ties) rng.shuffle(order);
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b){ return problem_->weight_at(a) > problem_->weight_at(b); });

    for (int n : order) {
        Route r;
        int vid = -1;
        if (make_route({n}, ctx.stage, t_start_per_node[n], ctx.pool, r, &vid)) {
            ctx.routes.push_back(std::move(r));
            ctx.route_for_node[n] = static_cast<int>(ctx.routes.size()) - 1;
        }
        // Else: this node is an "orphan" for now. absorb_orphans will handle it.
    }
}

// ---------------------------------------------------------------------------
// absorb_orphans: insert each orphan into an existing route at the
// best-cost feasible position.
// ---------------------------------------------------------------------------
void SavingsInitializer::absorb_orphans(StageContext& ctx,
                                        const std::vector<int>&    orphan_nodes,
                                        const std::vector<double>& t_start_per_node) const {
    LoadingValidator lv(*problem_);
    for (int n : orphan_nodes) {
        double  best_cost = std::numeric_limits<double>::infinity();
        int     best_route = -1;
        std::vector<int> best_seq;
        double  best_t_start = 0.0;

        for (size_t r_idx = 0; r_idx < ctx.routes.size(); ++r_idx) {
            const auto& R = ctx.routes[r_idx];
            // Try inserting n at every position.
            for (int p = 0; p <= R.size(); ++p) {
                std::vector<int> cand = R.nodes();
                cand.insert(cand.begin() + p, n);

                // CRITICAL FIX: the new route may have a LATER effective
                // t_start than the existing route, because the inserted
                // delivery node n brings its own feeder pickups. We must
                // test feasibility against the merged-route t_start, which
                // is the max over all delivery nodes in `cand` of their
                // per-node t_start_per_node[].
                double new_t_start = R.t_start();
                for (int x : cand) {
                    if (x >= 0 && x < static_cast<int>(t_start_per_node.size()))
                        new_t_start = std::max(new_t_start, t_start_per_node[x]);
                }

                // Check whether the existing vehicle still fits (cheap path).
                Route trial(*problem_, R.vehicle_id(), R.stage());
                trial.set_t_start(new_t_start);
                trial.set_nodes(cand);
                if (!trial.is_feasible()) continue;
                auto plan = lv.validate(trial);
                if (!plan.feasible) continue;

                // Cost: change in route's variable distance.
                const auto& vt = problem_->vehicle_types()[
                    problem_->fleet()[R.vehicle_id()].type_id];
                const double delta_cost = vt.v_cost *
                    (trial.total_distance() - R.total_distance());
                if (delta_cost < best_cost) {
                    best_cost = delta_cost;
                    best_route = static_cast<int>(r_idx);
                    best_seq   = cand;
                    best_t_start = new_t_start;
                }
            }
        }

        if (best_route < 0) {
            // Graceful degradation: no existing route (and no spare vehicle in
            // the pool) can hold this node. Instead of aborting the whole run,
            // record it as unplaced and continue; build() marks the resulting
            // Solution infeasible so R1/R2 repair + penalty acceptance can act.
            ctx.unplaced.push_back(n);
            continue;
        }
        Route& R = ctx.routes[best_route];
        R.set_t_start(best_t_start);    // commit the updated start time
        R.set_nodes(best_seq);
        ctx.route_for_node[n] = best_route;
    }
}

// ---------------------------------------------------------------------------
// merge_orientations: candidate concatenations of A and B
//
// We try BOTH directions (A first, then B; and B first, then A) along with
// every reverse permutation of each side. For single-element routes the four
// "standard" orientations (A+B, A+revB, revA+B, revA+revB) all collapse to
// the same sequence — so without the B-first variants we'd miss half of the
// search space (a real bug we observed on the paper32 instance: the only
// time-window-feasible delivery merge was F'→E' rather than E'→F').
// ---------------------------------------------------------------------------
std::vector<std::vector<int>>
SavingsInitializer::merge_orientations(const std::vector<int>& A,
                                       const std::vector<int>& B) const {
    std::vector<int> Arev(A.rbegin(), A.rend());
    std::vector<int> Brev(B.rbegin(), B.rend());

    auto cat = [](const std::vector<int>& X, const std::vector<int>& Y) {
        std::vector<int> r;
        r.reserve(X.size() + Y.size());
        r.insert(r.end(), X.begin(), X.end());
        r.insert(r.end(), Y.begin(), Y.end());
        return r;
    };
    return {
        // A first
        cat(A,    B),
        cat(A,    Brev),
        cat(Arev, B),
        cat(Arev, Brev),
        // B first
        cat(B,    A),
        cat(B,    Arev),
        cat(Brev, A),
        cat(Brev, Arev)
    };
}

// ---------------------------------------------------------------------------
// run_savings: classic Clarke-Wright over the current routes
// ---------------------------------------------------------------------------
void SavingsInitializer::run_savings(StageContext& ctx, Util& rng,
                                     const std::vector<double>& t_start_per_node) const {
    // Build savings for all unique node pairs in this stage.
    struct SavPair {
        int    i, j;
        double s;
    };
    std::vector<SavPair> savings;
    savings.reserve(ctx.node_ids.size() * (ctx.node_ids.size() - 1) / 2);
    for (size_t a = 0; a < ctx.node_ids.size(); ++a) {
        for (size_t b = a + 1; b < ctx.node_ids.size(); ++b) {
            const int i = ctx.node_ids[a], j = ctx.node_ids[b];
            const double s = problem_->distance(0, i)
                           + problem_->distance(0, j)
                           - problem_->distance(i, j);
            if (s > params_.min_savings_threshold)
                savings.push_back({i, j, s});
        }
    }
    std::sort(savings.begin(), savings.end(),
              [](const SavPair& a, const SavPair& b){ return a.s > b.s; });
    if (params_.shuffle_ties) {
        // Optional: shuffle within constant-savings groups for diversification.
        size_t l = 0;
        while (l < savings.size()) {
            size_t r = l + 1;
            while (r < savings.size() && savings[r].s == savings[l].s) ++r;
            if (r - l > 1) std::shuffle(savings.begin() + l, savings.begin() + r,
                                         rng.rng());
            l = r;
        }
    }

    LoadingValidator lv(*problem_);

    bool changed = true;
    while (changed) {
        changed = false;
        for (const auto& sp : savings) {
            const int ri = ctx.route_for_node[sp.i];
            const int rj = ctx.route_for_node[sp.j];
            if (ri < 0 || rj < 0 || ri == rj) continue;

            const Route& A = ctx.routes[ri];
            const Route& B = ctx.routes[rj];

            // Both endpoints i and j must be at the boundary of their route
            // (first or last customer) for a Clarke-Wright merge.
            const bool i_at_start = (A.size() > 0 && A.nodes().front() == sp.i);
            const bool i_at_end   = (A.size() > 0 && A.nodes().back()  == sp.i);
            const bool j_at_start = (B.size() > 0 && B.nodes().front() == sp.j);
            const bool j_at_end   = (B.size() > 0 && B.nodes().back()  == sp.j);
            if (!(i_at_start || i_at_end) || !(j_at_start || j_at_end))
                continue;

            // Try all 4 orientations; pick the cheapest feasible improvement.
            auto candidates = merge_orientations(A.nodes(), B.nodes());

            // Old cost contribution (just for this pair):
            const auto& vtA = problem_->vehicle_types()[
                problem_->fleet()[A.vehicle_id()].type_id];
            const auto& vtB = problem_->vehicle_types()[
                problem_->fleet()[B.vehicle_id()].type_id];
            const double Z_AB = vtA.f_cost + vtA.v_cost * A.total_distance()
                              + vtB.f_cost + vtB.v_cost * B.total_distance();

            // The merged t_start: pickup -> 0; delivery -> max over every
            // node in the merged sequence of its per-node t_start (the
            // tightest envelope incorporating ALL feeders of the merged
            // route, not just the two old t_starts which may miss a feeder
            // that wasn't relevant to either parent route alone).
            double merged_t_start = 0.0;
            if (ctx.stage == Stage::Delivery) {
                merged_t_start = std::max(A.t_start(), B.t_start());
                for (int n : A.nodes())
                    if (n >= 0 && n < (int)t_start_per_node.size())
                        merged_t_start = std::max(merged_t_start, t_start_per_node[n]);
                for (int n : B.nodes())
                    if (n >= 0 && n < (int)t_start_per_node.size())
                        merged_t_start = std::max(merged_t_start, t_start_per_node[n]);
            }

            double best_Z   = Z_AB;
            Route  best_route;
            int    best_vid = -1;
            std::vector<int> best_seq;

            // We need to "lend" the merge two pool slots — release A and B
            // back into the pool first, then try to alloc; then either keep
            // (consuming the new slot) or restore (releasing the new vehicle
            // and re-popping A and B's original vehicles).
            std::vector<std::vector<int>> trial_pool = ctx.pool;
            release_vehicle(A.vehicle_id(), ctx.stage, trial_pool);
            release_vehicle(B.vehicle_id(), ctx.stage, trial_pool);

            for (const auto& cand : candidates) {
                std::vector<std::vector<int>> sub_pool = trial_pool;
                Route r;
                int   vid;
                if (!make_route(cand, ctx.stage, merged_t_start, sub_pool, r, &vid))
                    continue;
                const auto& vtR = problem_->vehicle_types()[
                    problem_->fleet()[r.vehicle_id()].type_id];
                const double Z_new = vtR.f_cost + vtR.v_cost * r.total_distance();
                if (Z_new < best_Z - 1e-9) {
                    // Release any previously-tracked candidate's vehicle.
                    if (best_vid >= 0)
                        release_vehicle(best_vid, ctx.stage, trial_pool);
                    best_Z   = Z_new;
                    best_route = std::move(r);
                    best_vid = vid;
                    best_seq = cand;
                    // Note: sub_pool already has vid removed; we want
                    // trial_pool to reflect this on the way out, but only if
                    // we keep it. Defer: rebuild trial_pool below.
                    trial_pool = sub_pool;  // commit the current candidate's pool state
                } else {
                    // Discard this candidate — vid is in sub_pool's "consumed"
                    // bucket; we just drop sub_pool (don't apply).
                }
            }

            if (best_vid < 0) {
                // No improving merge: leave routes intact (pool already has
                // a stale view in trial_pool but we never assigned it back).
                continue;
            }

            // Commit: replace routes ri and rj with the merged one.
            ctx.pool = trial_pool;
            // Remove the two old routes from ctx.routes; we need to be
            // careful with indices.
            const int lo = std::min(ri, rj), hi = std::max(ri, rj);
            ctx.routes.erase(ctx.routes.begin() + hi);
            ctx.routes.erase(ctx.routes.begin() + lo);
            ctx.routes.push_back(std::move(best_route));
            // Recompute route_for_node from scratch (sizes are tiny).
            std::fill(ctx.route_for_node.begin(), ctx.route_for_node.end(), -1);
            for (size_t i = 0; i < ctx.routes.size(); ++i)
                for (int n : ctx.routes[i].nodes())
                    ctx.route_for_node[n] = static_cast<int>(i);
            changed = true;
            break;          // restart savings scan
        }
    }
}

// ---------------------------------------------------------------------------
// build_stage: orchestrator for one stage
// ---------------------------------------------------------------------------
void SavingsInitializer::build_stage(Stage s,
                                     const std::vector<double>& t_start_per_node,
                                     StageContext& ctx,
                                     Util& rng) const {
    ctx.stage = s;
    ctx.pool  = build_pool(s);
    ctx.route_for_node.assign(problem_->n_nodes(), -1);
    ctx.routes.clear();

    // node_ids = stage nodes
    if (s == Stage::Pickup) {
        for (int i = 1; i <= problem_->n_pickup(); ++i) ctx.node_ids.push_back(i);
    } else {
        for (int i = 1 + problem_->n_pickup(); i < problem_->n_nodes(); ++i)
            ctx.node_ids.push_back(i);
    }

    // 1. Singletons
    build_singletons(ctx, t_start_per_node, rng);

    // 2. Orphans: any stage node with no route yet.
    std::vector<int> orphans;
    for (int n : ctx.node_ids)
        if (ctx.route_for_node[n] < 0) orphans.push_back(n);
    if (!orphans.empty()) {
        absorb_orphans(ctx, orphans, t_start_per_node);
    }

    // Any node still without a route is unplaced (tight fleet). Do not abort;
    // record it so build() can flag the Solution infeasible.
    for (int n : ctx.node_ids) {
        if (ctx.route_for_node[n] < 0 &&
            std::find(ctx.unplaced.begin(), ctx.unplaced.end(), n) == ctx.unplaced.end())
            ctx.unplaced.push_back(n);
    }

    // 3. Consolidate according to the chosen construction strategy.
    switch (params_.method) {
        case Method::Savings:
            run_savings(ctx, rng, t_start_per_node);
            break;
        case Method::RandomMerge:
            run_random_merge(ctx, rng, t_start_per_node);
            break;
        case Method::Singletons:
            // no consolidation: keep one vehicle per node
            break;
    }
}

// ---------------------------------------------------------------------------
// run_random_merge: random-order feasible merges (alternative construction)
// ---------------------------------------------------------------------------
void SavingsInitializer::run_random_merge(StageContext& ctx, Util& rng,
                                          const std::vector<double>& t_start_per_node) const {
    // All unordered node pairs, visited in random order.
    std::vector<std::pair<int,int>> pairs;
    pairs.reserve(ctx.node_ids.size() * (ctx.node_ids.size() - 1) / 2);
    for (size_t a = 0; a < ctx.node_ids.size(); ++a)
        for (size_t b = a + 1; b < ctx.node_ids.size(); ++b)
            pairs.emplace_back(ctx.node_ids[a], ctx.node_ids[b]);
    std::shuffle(pairs.begin(), pairs.end(), rng.rng());

    bool changed = true;
    int  passes  = 0;
    while (changed && passes < 3) {       // bounded; randomized init needn't be exhaustive
        changed = false;
        ++passes;
        for (const auto& pr : pairs) {
            const int i = pr.first, j = pr.second;
            const int ri = ctx.route_for_node[i];
            const int rj = ctx.route_for_node[j];
            if (ri < 0 || rj < 0 || ri == rj) continue;

            const Route& A = ctx.routes[ri];
            const Route& B = ctx.routes[rj];
            const bool i_bound = (A.size() > 0 && (A.nodes().front() == i || A.nodes().back() == i));
            const bool j_bound = (B.size() > 0 && (B.nodes().front() == j || B.nodes().back() == j));
            if (!i_bound || !j_bound) continue;

            auto candidates = merge_orientations(A.nodes(), B.nodes());

            double merged_t_start = 0.0;
            if (ctx.stage == Stage::Delivery) {
                merged_t_start = std::max(A.t_start(), B.t_start());
                for (int n : A.nodes())
                    if (n >= 0 && n < (int)t_start_per_node.size())
                        merged_t_start = std::max(merged_t_start, t_start_per_node[n]);
                for (int n : B.nodes())
                    if (n >= 0 && n < (int)t_start_per_node.size())
                        merged_t_start = std::max(merged_t_start, t_start_per_node[n]);
            }

            std::vector<std::vector<int>> trial_pool = ctx.pool;
            release_vehicle(A.vehicle_id(), ctx.stage, trial_pool);
            release_vehicle(B.vehicle_id(), ctx.stage, trial_pool);

            // Accept the cheapest FEASIBLE orientation (no improvement gate).
            double best_Z = std::numeric_limits<double>::infinity();
            Route  best_route;
            int    best_vid = -1;
            std::vector<std::vector<int>> best_pool;
            for (const auto& cand : candidates) {
                std::vector<std::vector<int>> sub_pool = trial_pool;
                Route r;
                int   vid;
                if (!make_route(cand, ctx.stage, merged_t_start, sub_pool, r, &vid))
                    continue;
                const auto& vtR = problem_->vehicle_types()[
                    problem_->fleet()[r.vehicle_id()].type_id];
                const double Z_new = vtR.f_cost + vtR.v_cost * r.total_distance();
                if (Z_new < best_Z) {
                    best_Z     = Z_new;
                    best_route = std::move(r);
                    best_vid   = vid;
                    best_pool  = sub_pool;
                }
            }
            if (best_vid < 0) continue;

            ctx.pool = best_pool;
            const int lo = std::min(ri, rj), hi = std::max(ri, rj);
            ctx.routes.erase(ctx.routes.begin() + hi);
            ctx.routes.erase(ctx.routes.begin() + lo);
            ctx.routes.push_back(std::move(best_route));
            std::fill(ctx.route_for_node.begin(), ctx.route_for_node.end(), -1);
            for (size_t k = 0; k < ctx.routes.size(); ++k)
                for (int n : ctx.routes[k].nodes())
                    ctx.route_for_node[n] = static_cast<int>(k);
            changed = true;
        }
    }
}

// ---------------------------------------------------------------------------
// delivery_starts: t_start for every delivery node based on pickup arrivals
// ---------------------------------------------------------------------------
std::vector<double>
SavingsInitializer::delivery_starts(const StageContext& pickup_ctx) const {
    std::vector<double> ts(problem_->n_nodes(), problem_->tau());
    for (int d = 1 + problem_->n_pickup(); d < problem_->n_nodes(); ++d) {
        double max_arr = 0.0;
        const auto& feeders_p = problem_->pickups_serving_delivery(d);
        for (int p : feeders_p) {
            const int r_idx = pickup_ctx.route_for_node[p];
            if (r_idx < 0) continue;
            const Route& R = pickup_ctx.routes[r_idx];
            max_arr = std::max(max_arr, R.arrival_at_depot());
        }
        ts[d] = max_arr + problem_->tau();
    }
    return ts;
}

// ---------------------------------------------------------------------------
// build: full initial Solution
// ---------------------------------------------------------------------------
Solution SavingsInitializer::build(Util& rng) const {
    Solution sol(*problem_);

    // Pickup t_start = 0 for all pickup nodes; the per-node array is for
    // uniformity.
    std::vector<double> ts_pickup(problem_->n_nodes(), 0.0);

    StageContext pickup_ctx;
    build_stage(Stage::Pickup, ts_pickup, pickup_ctx, rng);

    // Compute delivery t_starts from pickup arrivals.
    auto ts_delivery = delivery_starts(pickup_ctx);

    StageContext delivery_ctx;
    build_stage(Stage::Delivery, ts_delivery, delivery_ctx, rng);

    // Move routes into the Solution and re-sync cross-dock at the Solution
    // level (the per-node t_starts may have been a worst-case envelope).
    for (auto& r : pickup_ctx.routes)   sol.add_pickup_route(std::move(r));
    for (auto& r : delivery_ctx.routes) sol.add_delivery_route(std::move(r));
    sol.sync_cross_dock();
    sol.compute_objective();
    sol.recompute_feasibility();
    // Flag coverage-infeasibility from any nodes the fleet could not hold.
    // Must be after recompute_feasibility() so it is not overwritten.
    const int n_unplaced = static_cast<int>(pickup_ctx.unplaced.size() +
                                            delivery_ctx.unplaced.size());
    sol.set_unplaced(n_unplaced);
    return sol;
}

}  // namespace acoalns
