// =============================================================================
// acoalns/Solution.h — One ant: pickup routes + delivery routes + objective
// -----------------------------------------------------------------------------
// Cross-dock synchronisation: a delivery vehicle k_d cannot leave the depot
// until every pickup vehicle that feeds at least one of its delivery nodes
// has arrived AND the transshipment dwell tau has elapsed. This is recomputed
// by sync_cross_dock() whenever any pickup route changes.
// =============================================================================
#ifndef ACOALNS_SOLUTION_H
#define ACOALNS_SOLUTION_H

#include "Problem.h"
#include "Route.h"
#include "Types.h"

#include <iosfwd>
#include <vector>

namespace acoalns {

class Solution {
public:
    Solution() = default;
    explicit Solution(const Problem& problem) : problem_(&problem) {}

    // -------------------------------------------------------------------------
    // Population access
    // -------------------------------------------------------------------------
    const Problem& problem() const { return *problem_; }

    std::vector<Route>&       pickup_routes()         { return pickup_; }
    const std::vector<Route>& pickup_routes()  const  { return pickup_; }
    std::vector<Route>&       delivery_routes()       { return delivery_; }
    const std::vector<Route>& delivery_routes() const { return delivery_; }

    // -------------------------------------------------------------------------
    // Lifecycle
    // -------------------------------------------------------------------------
    void add_pickup_route(Route r)   { pickup_.push_back(std::move(r)); }
    void add_delivery_route(Route r) { delivery_.push_back(std::move(r)); }

    void clear() {
        pickup_.clear();
        delivery_.clear();
        objective_value_ = 0.0;
        feasible_        = true;
        unplaced_        = 0;
    }

    // -------------------------------------------------------------------------
    // Cross-dock arithmetic
    // -------------------------------------------------------------------------
    // Identify, for every delivery route, which pickup routes feed it.
    // Returned: feeders[d_idx] = vector<int> of pickup route indices.
    std::vector<std::vector<int>> compute_feeders() const;

    // Set t_start on every delivery route as
    //     max over feeders f of pickup_routes_[f].arrival_at_depot()  +  tau
    // and return the per-delivery start times.
    std::vector<double> sync_cross_dock();

    // -------------------------------------------------------------------------
    // Objective: sum of fixed + variable cost over USED routes (non-empty).
    // -------------------------------------------------------------------------
    double compute_objective();
    double objective_value() const noexcept { return objective_value_; }

    // -------------------------------------------------------------------------
    // Feasibility — requires sync_cross_dock + recomputed routes. Loading
    // (3D) is checked elsewhere from Phase 3 onward.
    // -------------------------------------------------------------------------
    bool is_feasible() const noexcept { return feasible_; }
    void recompute_feasibility();

    // Number of nodes the constructor could not place (e.g. fleet too tight).
    // >0 means the solution is infeasible by coverage, independent of the
    // route-level (TW / loading) feasibility flag. Set AFTER
    // recompute_feasibility() so it is not overwritten.
    int  n_unplaced() const noexcept { return unplaced_; }
    void set_unplaced(int u) noexcept { unplaced_ = u; if (u > 0) feasible_ = false; }

    // Counts non-empty routes in each stage.
    int n_pickup_used()   const;
    int n_delivery_used() const;

    // -------------------------------------------------------------------------
    // Diagnostics
    // -------------------------------------------------------------------------
    void print(std::ostream& os) const;

private:
    const Problem*       problem_ = nullptr;
    std::vector<Route>   pickup_;
    std::vector<Route>   delivery_;
    double               objective_value_ = 0.0;
    bool                 feasible_        = true;
    int                  unplaced_        = 0;
};

}  // namespace acoalns

#endif  // ACOALNS_SOLUTION_H
