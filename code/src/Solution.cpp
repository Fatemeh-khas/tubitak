// =============================================================================
// Solution.cpp — Implementation of the Solution class
// =============================================================================
#include "acoalns/Solution.h"

#include <algorithm>
#include <ostream>
#include <set>
#include <unordered_set>

namespace acoalns {

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------
namespace {

// Set of pickup nodes visited by a pickup route.
std::unordered_set<int> pickup_nodes_in(const Route& r) {
    return std::unordered_set<int>(r.nodes().begin(), r.nodes().end());
}

}  // namespace

// ----------------------------------------------------------------------------
// Cross-dock feeder computation
// ----------------------------------------------------------------------------
std::vector<std::vector<int>> Solution::compute_feeders() const {
    const auto& P = *problem_;
    const int   nD = static_cast<int>(delivery_.size());
    std::vector<std::vector<int>> feeders(nD);

    // Build, for each pickup route, the set of pickup nodes it visits.
    std::vector<std::unordered_set<int>> pickup_sets(pickup_.size());
    for (size_t i = 0; i < pickup_.size(); ++i)
        pickup_sets[i] = pickup_nodes_in(pickup_[i]);

    for (int d_idx = 0; d_idx < nD; ++d_idx) {
        const Route& dr = delivery_[d_idx];
        // Aggregate across all delivery nodes served by this route the set
        // of pickup ids that feed any of them (precomputed on Problem).
        std::set<int> needed_pickups;
        for (int dn : dr.nodes()) {
            const auto& list = P.pickups_serving_delivery(dn);
            needed_pickups.insert(list.begin(), list.end());
        }
        // For each pickup route, mark it as a feeder if its pickup-node set
        // intersects needed_pickups.
        for (size_t i = 0; i < pickup_.size(); ++i) {
            for (int p : needed_pickups) {
                if (pickup_sets[i].count(p)) {
                    feeders[d_idx].push_back(static_cast<int>(i));
                    break;
                }
            }
        }
    }
    return feeders;
}

// ----------------------------------------------------------------------------
// Cross-dock sync: t_start for every delivery route
// ----------------------------------------------------------------------------
std::vector<double> Solution::sync_cross_dock() {
    const auto& P = *problem_;
    const auto feeders = compute_feeders();
    std::vector<double> starts(delivery_.size(), 0.0);

    for (size_t d = 0; d < delivery_.size(); ++d) {
        // If a delivery route has no feeders (e.g. it is empty or no items
        // are routed to it from any active pickup route), we still set
        // t_start = tau as a sane default so the depot is open.
        double max_arr = 0.0;
        for (int f : feeders[d]) {
            max_arr = std::max(max_arr, pickup_[f].arrival_at_depot());
        }
        const double t_start = max_arr + P.tau();
        starts[d] = t_start;
        delivery_[d].set_t_start(t_start);
    }
    return starts;
}

// ----------------------------------------------------------------------------
// Objective: fixed + variable cost over used routes
// ----------------------------------------------------------------------------
double Solution::compute_objective() {
    const auto& P = *problem_;
    double Z = 0.0;
    auto consume = [&](const std::vector<Route>& rs) {
        for (const auto& r : rs) {
            if (r.empty()) continue;       // unused vehicle
            const auto& vt = P.vehicle_types()[
                P.fleet()[r.vehicle_id()].type_id];
            Z += vt.f_cost;                // fixed cost
            Z += vt.v_cost * r.total_distance();
        }
    };
    consume(pickup_);
    consume(delivery_);
    objective_value_ = Z;
    return Z;
}

// ----------------------------------------------------------------------------
// Feasibility
// ----------------------------------------------------------------------------
void Solution::recompute_feasibility() {
    feasible_ = true;
    for (const auto& r : pickup_)   if (!r.empty() && !r.is_feasible()) feasible_ = false;
    for (const auto& r : delivery_) if (!r.empty() && !r.is_feasible()) feasible_ = false;

    // Also: every R-matrix demand must be served. Every pickup node in 1..nP
    // must appear in exactly one pickup route, every delivery node in
    // (nP, nP+nD] must appear in exactly one delivery route.
    if (!feasible_) return;
    const auto& P = *problem_;
    auto count_visits = [&](const std::vector<Route>& rs,
                            int lo, int hi) -> bool {
        std::vector<int> count(P.n_nodes(), 0);
        for (const auto& r : rs) for (int n : r.nodes()) ++count[n];
        for (int i = lo; i <= hi; ++i)
            if (count[i] != 1) return false;
        return true;
    };
    if (!count_visits(pickup_,   1, P.n_pickup()))                 feasible_ = false;
    if (!count_visits(delivery_, 1 + P.n_pickup(), P.n_nodes() - 1)) feasible_ = false;
}

int Solution::n_pickup_used() const {
    int n = 0; for (const auto& r : pickup_)   if (!r.empty()) ++n; return n;
}
int Solution::n_delivery_used() const {
    int n = 0; for (const auto& r : delivery_) if (!r.empty()) ++n; return n;
}

// ----------------------------------------------------------------------------
// Diagnostics
// ----------------------------------------------------------------------------
void Solution::print(std::ostream& os) const {
    os << "Solution(Z=" << objective_value_
       << ", feasible=" << (feasible_ ? "yes" : "no")
       << ", pickup_used=" << n_pickup_used()
       << "/" << pickup_.size()
       << ", delivery_used=" << n_delivery_used()
       << "/" << delivery_.size() << ")\n";
    int idx = 0;
    for (const auto& r : pickup_) {
        os << "  P" << idx++ << " ";
        r.print(os); os << "\n";
    }
    idx = 0;
    for (const auto& r : delivery_) {
        os << "  D" << idx++ << " ";
        r.print(os); os << "\n";
    }
}

}  // namespace acoalns
