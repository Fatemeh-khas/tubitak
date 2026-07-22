// =============================================================================
// DestroyOperators.cpp — implementations of the 5 ALNS destroy operators
// =============================================================================
#include "acoalns/Operators.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace acoalns {

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
namespace {

// Pick a random non-empty route from a stage; return -1 if none.
int pick_nonempty_route(const std::vector<Route>& rs, Util& rng) {
    std::vector<int> idx;
    idx.reserve(rs.size());
    for (size_t i = 0; i < rs.size(); ++i)
        if (!rs[i].empty()) idx.push_back(static_cast<int>(i));
    if (idx.empty()) return -1;
    return idx[rng.uniform_int(0, static_cast<int>(idx.size()) - 1)];
}

// Iterate every (route_idx, position) currently served in either stage.
struct Loc { Stage s; int route_idx; int pos; int node_id; };

std::vector<Loc> all_served(const Solution& sol) {
    std::vector<Loc> v;
    for (size_t r = 0; r < sol.pickup_routes().size(); ++r) {
        const auto& route = sol.pickup_routes()[r];
        for (int p = 0; p < route.size(); ++p)
            v.push_back({Stage::Pickup, static_cast<int>(r), p, route.nodes()[p]});
    }
    for (size_t r = 0; r < sol.delivery_routes().size(); ++r) {
        const auto& route = sol.delivery_routes()[r];
        for (int p = 0; p < route.size(); ++p)
            v.push_back({Stage::Delivery, static_cast<int>(r), p, route.nodes()[p]});
    }
    return v;
}

std::vector<Route>& routes_of(Solution& sol, Stage s) {
    return s == Stage::Pickup ? sol.pickup_routes() : sol.delivery_routes();
}

}  // namespace

// =============================================================================
// 1. randomRemoval
// =============================================================================
RandomRemoval::RandomRemoval() : params_() {}
RandomRemoval::RandomRemoval(const Params& p) : params_(p) {}

RemovedList RandomRemoval::apply(Solution& sol, Util& rng) const {
    RemovedList removed;
    for (int i = 0; i < params_.num_remove; ++i) {
        // Sample stage uniformly among non-empty stages
        const bool p_has = pick_nonempty_route(sol.pickup_routes(),   rng) >= 0;
        const bool d_has = pick_nonempty_route(sol.delivery_routes(), rng) >= 0;
        if (!p_has && !d_has) break;
        Stage s;
        if      (p_has && !d_has) s = Stage::Pickup;
        else if (d_has && !p_has) s = Stage::Delivery;
        else                      s = rng.bernoulli(0.5) ? Stage::Pickup : Stage::Delivery;
        auto& rs = routes_of(sol, s);
        int r = pick_nonempty_route(rs, rng);
        if (r < 0) continue;
        int pos = rng.uniform_int(0, rs[r].size() - 1);
        const int node_id = rs[r].nodes()[pos];
        rs[r].remove(pos);
        removed.push_back({s, node_id});
    }
    return removed;
}

// =============================================================================
// 2. randomWorstRemoval — biased pick from the sorted-by-delta list
// =============================================================================
RandomWorstRemoval::RandomWorstRemoval() : params_() {}
RandomWorstRemoval::RandomWorstRemoval(const Params& p) : params_(p) {}

RemovedList RandomWorstRemoval::apply(Solution& sol, Util& rng) const {
    RemovedList removed;
    for (int i = 0; i < params_.num_remove; ++i) {
        // Compute delta = total_time - check_remove(pos).new_total_time for
        // every served node.
        struct Delta {
            double v;
            Stage  s;
            int    r;
            int    p;
            int    node;
        };
        std::vector<Delta> dl;
        const auto served = all_served(sol);
        dl.reserve(served.size());
        for (const auto& l : served) {
            const auto& route = routes_of(sol, l.s)[l.route_idx];
            auto resp = route.check_remove(l.pos);
            const double delta = route.total_time() - resp.new_total_time;
            dl.push_back({delta, l.s, l.route_idx, l.pos, l.node_id});
        }
        if (dl.empty()) break;
        std::sort(dl.begin(), dl.end(),
                  [](const Delta& a, const Delta& b){ return a.v > b.v; });
        if (dl.front().v <= 0) break;
        // Biased index: floor(beta^eta * |dl|) — eta>=1 biases toward top.
        const double beta = rng.uniform_real(0.0, 1.0);
        int idx = static_cast<int>(std::floor(std::pow(beta, params_.eta) *
                                              static_cast<double>(dl.size())));
        if (idx < 0) idx = 0;
        if (idx >= static_cast<int>(dl.size())) idx = static_cast<int>(dl.size()) - 1;
        // Find positions to ensure no stale shift across iterations.
        const auto& chosen = dl[idx];
        auto& rs = routes_of(sol, chosen.s);
        // chosen.p is the position when we computed; valid because we
        // recompute on each loop iteration. Apply remove.
        rs[chosen.r].remove(chosen.p);
        removed.push_back({chosen.s, chosen.node});
    }
    return removed;
}

// =============================================================================
// 3. randomRelatedRemoval — Shaw-style cluster removal
// =============================================================================
RandomRelatedRemoval::RandomRelatedRemoval() : params_() {}
RandomRelatedRemoval::RandomRelatedRemoval(const Params& p) : params_(p) {}

RemovedList RandomRelatedRemoval::apply(Solution& sol, Util& rng) const {
    RemovedList removed;
    const auto& P = sol.problem();

    auto served_in_stage = [&](Stage s) {
        std::vector<Loc> v;
        const auto& rs = (s == Stage::Pickup) ? sol.pickup_routes()
                                              : sol.delivery_routes();
        for (size_t r = 0; r < rs.size(); ++r)
            for (int p = 0; p < rs[r].size(); ++p)
                v.push_back({s, static_cast<int>(r), p, rs[r].nodes()[p]});
        return v;
    };

    for (int it = 0; it < params_.n_iterations; ++it) {
        Stage s = rng.bernoulli(0.5) ? Stage::Pickup : Stage::Delivery;
        auto served = served_in_stage(s);
        if (served.empty()) {
            s = (s == Stage::Pickup) ? Stage::Delivery : Stage::Pickup;
            served = served_in_stage(s);
            if (served.empty()) break;
        }
        // Pick seed
        int seed_idx = rng.uniform_int(0, static_cast<int>(served.size()) - 1);
        const Loc seed = served[seed_idx];

        // Score every other served node in same stage
        struct Sc { double v; Loc l; };
        std::vector<Sc> scores;
        scores.reserve(served.size());
        for (const auto& l : served) {
            if (l.node_id == seed.node_id) continue;
            const double score =
                  params_.w_dist   * P.distance(seed.node_id, l.node_id)
                + params_.w_center * P.distance(0,            l.node_id)
                + params_.w_demand * std::fabs(P.weight_at(seed.node_id) -
                                               P.weight_at(l.node_id));
            scores.push_back({score, l});
        }
        std::sort(scores.begin(), scores.end(),
                  [](const Sc& a, const Sc& b){ return a.v < b.v; });

        // Build the to-remove set: seed + top related_k - 1 by ascending score
        std::vector<Loc> to_remove;
        to_remove.push_back(seed);
        for (int i = 0; i < params_.related_k - 1 &&
                        i < static_cast<int>(scores.size()); ++i) {
            to_remove.push_back(scores[i].l);
        }

        // Remove nodes by node_id (positions become stale once we modify).
        std::unordered_set<int> rid;
        for (const auto& l : to_remove) rid.insert(l.node_id);
        auto& rs = routes_of(sol, s);
        for (auto& route : rs) {
            for (int p = route.size() - 1; p >= 0; --p) {
                if (rid.count(route.nodes()[p])) {
                    removed.push_back({s, route.nodes()[p]});
                    route.remove(p);
                }
            }
        }
    }
    return removed;
}

// =============================================================================
// 4. routeDestruction — empty one entire route
// =============================================================================
RouteDestruction::RouteDestruction() : params_() {}
RouteDestruction::RouteDestruction(const Params& p) : params_(p) {}

RemovedList RouteDestruction::apply(Solution& sol, Util& rng) const {
    RemovedList removed;
    const bool p_has = pick_nonempty_route(sol.pickup_routes(),   rng) >= 0;
    const bool d_has = pick_nonempty_route(sol.delivery_routes(), rng) >= 0;
    if (!p_has && !d_has) return removed;
    Stage s = (p_has && d_has) ? (rng.bernoulli(0.5) ? Stage::Pickup : Stage::Delivery)
              : (p_has ? Stage::Pickup : Stage::Delivery);
    auto& rs = routes_of(sol, s);
    int r = pick_nonempty_route(rs, rng);
    if (r < 0) return removed;
    while (!rs[r].empty()) {
        const int node = rs[r].nodes()[0];
        rs[r].remove(0);
        removed.push_back({s, node});
    }
    return removed;
}

// =============================================================================
// 5. randomSequentialRemoval — m consecutive nodes
// =============================================================================
RandomSequentialRemoval::RandomSequentialRemoval() : params_() {}
RandomSequentialRemoval::RandomSequentialRemoval(const Params& p) : params_(p) {}

RemovedList RandomSequentialRemoval::apply(Solution& sol, Util& rng) const {
    RemovedList removed;
    const bool p_has = pick_nonempty_route(sol.pickup_routes(),   rng) >= 0;
    const bool d_has = pick_nonempty_route(sol.delivery_routes(), rng) >= 0;
    if (!p_has && !d_has) return removed;
    Stage s = (p_has && d_has) ? (rng.bernoulli(0.5) ? Stage::Pickup : Stage::Delivery)
              : (p_has ? Stage::Pickup : Stage::Delivery);
    auto& rs = routes_of(sol, s);
    int r = pick_nonempty_route(rs, rng);
    if (r < 0) return removed;
    const int n = rs[r].size();
    int start = rng.uniform_int(0, n - 1);
    int max_take = std::min(n - start, params_.max_seq_length);
    int m        = rng.uniform_int(1, max_take);
    for (int i = 0; i < m; ++i) {
        // Removing at start shifts the next node into start
        const int node = rs[r].nodes()[start];
        rs[r].remove(start);
        removed.push_back({s, node});
    }
    return removed;
}

}  // namespace acoalns
