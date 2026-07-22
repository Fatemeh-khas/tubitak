// =============================================================================
// RepairOperators.cpp — implementations of the 3 ALNS repair operators
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Operators.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace acoalns {

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
namespace {

inline std::vector<Route>& routes_of(Solution& sol, Stage s) {
    return s == Stage::Pickup ? sol.pickup_routes() : sol.delivery_routes();
}

// Endpoints from the perspective of an inserted node at position p in route r.
//   prev = r.nodes[p-1]     if p > 0      else 0 (depot)
//   next = r.nodes[p]       if p < |r|    else 0 (depot)
inline int prev_node(const Route& r, int p) {
    return (p > 0) ? r.nodes()[p - 1] : 0;
}
inline int next_node(const Route& r, int p) {
    return (p < r.size()) ? r.nodes()[p] : 0;
}

// Shared loading validator instance — stateless. Constructed either with the
// default (Greedy) params or with the operator's configured loading params so
// the Off/Static/Dynamic EP-FFD policy reaches the repair-path packing checks.
struct LV {
    LoadingValidator v;
    LV(const Problem& p) : v(p) {}
    LV(const Problem& p, const LoadingValidator::Params& lp) : v(p, lp) {}
};

}  // namespace

// =============================================================================
// 1. randomInsertion
// =============================================================================
RandomInsertion::RandomInsertion() : params_() {}
RandomInsertion::RandomInsertion(const Params& p) : params_(p) {}

bool RandomInsertion::apply(Solution& sol, const RemovedList& removed,
                            const PheromoneProvider& /*pher*/, Util& rng) const {
    LV lv(sol.problem(), load_params_);
    // Process removed in a shuffled order
    RemovedList order = removed;
    rng.shuffle(order);

    for (const auto& [s, node] : order) {
        auto& rs = routes_of(sol, s);
        if (rs.empty()) return false;
        bool placed = false;
        for (int attempt = 0; attempt < params_.max_attempts_per_node && !placed;
             ++attempt) {
            int r = rng.uniform_int(0, static_cast<int>(rs.size()) - 1);
            int p = rng.uniform_int(0, rs[r].size());
            auto resp = rs[r].check_add(p, node);
            if (!resp.feasible) continue;
            // Loading validation: build a trial Route and run EP-FFD.
            Route trial = rs[r];
            trial.apply(resp);
            if (!lv.v.validate(trial).feasible) continue;
            rs[r].apply(resp);
            placed = true;
        }
        if (!placed) return false;
    }
    return true;
}

// =============================================================================
// 2. deepGreedyInsertion — pheromone-weighted greedy
// =============================================================================
DeepGreedyInsertion::DeepGreedyInsertion() : params_() {}
DeepGreedyInsertion::DeepGreedyInsertion(const Params& p) : params_(p) {}

bool DeepGreedyInsertion::apply(Solution& sol, const RemovedList& removed,
                                const PheromoneProvider& pher, Util& rng) const {
    LV lv(sol.problem(), load_params_);
    RemovedList order = removed;
    rng.shuffle(order);

    for (const auto& [s, node] : order) {
        auto& rs = routes_of(sol, s);
        if (rs.empty()) return false;
        double best_score = std::numeric_limits<double>::infinity();
        int    best_r = -1;
        AddRemoveResponse best_resp;
        for (size_t r = 0; r < rs.size(); ++r) {
            for (int p = 0; p <= rs[r].size(); ++p) {
                auto resp = rs[r].check_add(p, node);
                if (!resp.feasible) continue;
                Route trial = rs[r];
                trial.apply(resp);
                if (!lv.v.validate(trial).feasible) continue;
                const int prev = prev_node(rs[r], p);
                const int next = next_node(rs[r], p);
                const double pher_avg = 0.5 *
                    (pher.tau(s, prev, node) + pher.tau(s, node, next));
                const double time_diff = resp.delta_time;
                const double denom = std::pow(std::max(pher_avg, 1e-9),
                                              params_.w_pher);
                const double score = time_diff / denom;
                if (score < best_score) {
                    best_score = score;
                    best_r = static_cast<int>(r);
                    best_resp = resp;
                }
            }
        }
        if (best_r < 0) return false;
        rs[best_r].apply(best_resp);
    }
    return true;
}

// =============================================================================
// 3. regretKInsertion — lookahead, repeatedly pick the node with highest regret
// =============================================================================
RegretKInsertion::RegretKInsertion() : params_() {}
RegretKInsertion::RegretKInsertion(const Params& p) : params_(p) {}

bool RegretKInsertion::apply(Solution& sol, const RemovedList& removed,
                             const PheromoneProvider& pher, Util& rng) const {
    LV lv(sol.problem(), load_params_);
    // Working set: copy of removed; shrinks as we insert.
    RemovedList pending = removed;
    rng.shuffle(pending);    // for tie-breaking variety

    while (!pending.empty()) {
        // For each pending node, compute all feasible insertion options +
        // regret. Pick highest-regret node and insert at its best position.
        struct Cand {
            double effective_diff;
            int    route_idx;
            int    pos;
            AddRemoveResponse resp;
        };
        struct Entry {
            int    pending_index;
            double regret;
            Cand   best;
            int    n_options;
        };
        std::vector<Entry> entries;
        entries.reserve(pending.size());

        for (size_t i = 0; i < pending.size(); ++i) {
            const Stage s = pending[i].first;
            const int   node = pending[i].second;
            auto& rs = routes_of(sol, s);
            std::vector<Cand> opts;
            for (size_t r = 0; r < rs.size(); ++r) {
                for (int p = 0; p <= rs[r].size(); ++p) {
                    auto resp = rs[r].check_add(p, node);
                    if (!resp.feasible) continue;
                    Route trial = rs[r];
                    trial.apply(resp);
                    if (!lv.v.validate(trial).feasible) continue;
                    const int prev = prev_node(rs[r], p);
                    const int next = next_node(rs[r], p);
                    const double pher_avg = 0.5 *
                        (pher.tau(s, prev, node) + pher.tau(s, node, next));
                    const double denom = std::pow(std::max(pher_avg, 1e-9),
                                                  params_.w_pher);
                    const double eff = resp.delta_time / denom;
                    opts.push_back({eff, static_cast<int>(r), p, resp});
                }
            }
            if (opts.empty()) {
                // No feasible option for this node — repair fails as a whole.
                return false;
            }
            std::sort(opts.begin(), opts.end(),
                      [](const Cand& a, const Cand& b){
                          return a.effective_diff < b.effective_diff;
                      });
            const int K = std::max(1, params_.K);
            double regret = 0.0;
            for (int k = 1; k < K; ++k) {
                if (k < static_cast<int>(opts.size())) {
                    regret += opts[k].effective_diff - opts[0].effective_diff;
                } else {
                    // Fewer options than K: penalize so this node is picked
                    // sooner (high regret).
                    regret += 1e9;
                }
            }
            entries.push_back({static_cast<int>(i), regret, opts.front(),
                               static_cast<int>(opts.size())});
        }

        // Pick highest regret; tie-break by smallest effective_diff.
        std::sort(entries.begin(), entries.end(),
                  [](const Entry& a, const Entry& b){
                      if (a.regret != b.regret) return a.regret > b.regret;
                      return a.best.effective_diff < b.best.effective_diff;
                  });
        const Entry& winner = entries.front();
        const Stage s = pending[winner.pending_index].first;
        auto& rs = routes_of(sol, s);
        rs[winner.best.route_idx].apply(winner.best.resp);
        // Remove winner from pending.
        pending.erase(pending.begin() + winner.pending_index);
    }
    return true;
}

// =============================================================================
// Convenience: default suites
// =============================================================================
std::vector<std::unique_ptr<DestroyOperator>> default_destroy_suite() {
    std::vector<std::unique_ptr<DestroyOperator>> v;
    v.emplace_back(std::make_unique<RandomRemoval>());
    v.emplace_back(std::make_unique<RandomWorstRemoval>());
    v.emplace_back(std::make_unique<RandomRelatedRemoval>());
    v.emplace_back(std::make_unique<RouteDestruction>());
    v.emplace_back(std::make_unique<RandomSequentialRemoval>());
    return v;
}

std::vector<std::unique_ptr<RepairOperator>> default_repair_suite() {
    std::vector<std::unique_ptr<RepairOperator>> v;
    v.emplace_back(std::make_unique<RandomInsertion>());
    v.emplace_back(std::make_unique<DeepGreedyInsertion>());
    v.emplace_back(std::make_unique<RegretKInsertion>());
    return v;
}

std::vector<std::unique_ptr<RepairOperator>> default_repair_suite(double w_pher) {
    std::vector<std::unique_ptr<RepairOperator>> v;
    v.emplace_back(std::make_unique<RandomInsertion>());
    DeepGreedyInsertion::Params dg; dg.w_pher = w_pher;
    v.emplace_back(std::make_unique<DeepGreedyInsertion>(dg));
    RegretKInsertion::Params rk; rk.w_pher = w_pher;
    v.emplace_back(std::make_unique<RegretKInsertion>(rk));
    return v;
}

std::vector<std::unique_ptr<RepairOperator>> default_repair_suite(
    double w_pher, const LoadingValidator::Params& load_params) {
    auto v = default_repair_suite(w_pher);
    for (auto& op : v) op->set_loading_params(load_params);
    return v;
}

}  // namespace acoalns
