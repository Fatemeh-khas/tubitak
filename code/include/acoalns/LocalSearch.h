// =============================================================================
// acoalns/LocalSearch.h — Intensification operators
// -----------------------------------------------------------------------------
// Decisions are made strictly on the FULL objective change
// (fixed_cost + variable_cost) — never on time or distance alone, since a
// route-eliminating / vehicle-swapping move can save a fixed cost while
// increasing total distance.
//
// coupledRelocate
//   For every served node, try every (target_route, target_position) in the
//   same stage. After each candidate the cross-dock is re-synced.
//
// routeEliminationLS
//   For every route (smallest first) attempt to redistribute every node into
//   the other routes of the same stage at the cheapest feasible position.
//
// reverseSegmentLS
//   2-opt-style segment reversal (matters for asymmetric cost matrices).
//
// vehicleDowngradeLS (LS1, 1001 proposal)
//   Replace a route's vehicle with a smaller unused vehicle to cut fixed cost.
//
// mergeRoutesLS (LS2, 1001 proposal)
//   Merge two routes of the same stage into one to drop a fixed cost.
// =============================================================================
#ifndef ACOALNS_LOCAL_SEARCH_H
#define ACOALNS_LOCAL_SEARCH_H

#include "Problem.h"
#include "Solution.h"

namespace acoalns {

class LocalSearch {
public:
    struct Params {
        int    max_passes      = 5;     // hard upper bound on coupledRelocate
        bool   first_improvement = false;
        double eps             = 1e-9;
        // Per-move enable flags (for ablation of each LS move, incl. the 1001
        // LS1/LS2). All true == default behaviour (every move runs).
        bool   enable_coupled_relocate  = true;
        bool   enable_reverse_segment   = true;
        bool   enable_merge_routes      = true;   // LS2 (1001)
        bool   enable_vehicle_downgrade = true;   // LS1 (1001)
        bool   enable_route_elimination = true;
    };

    explicit LocalSearch(const Problem& p);
    LocalSearch(const Problem& p, const Params& params);

    // Returns true iff at least one improvement was applied.
    bool coupledRelocate    (Solution& sol) const;
    bool routeEliminationLS (Solution& sol) const;

    // 2-opt-style: try reversing every contiguous segment of every route
    // and accept reversals that strictly improve the objective. Crucial
    // for asymmetric cost matrices (like real road networks) where
    // direction matters.
    bool reverseSegmentLS   (Solution& sol) const;

    // -------------------------------------------------------------------------
    // 1001-proposal local-improvement methods
    // -------------------------------------------------------------------------
    // LS1 — vehicleDowngradeLS
    //   Replace a route's vehicle with a smaller, currently-UNUSED vehicle that
    //   still holds the route's demand, whenever the swap strictly lowers the
    //   objective (lower fixed cost). Faithful to the proposal: "bir aracı
    //   kullanılmayan daha küçük bir araç ile değiştirmek".
    bool vehicleDowngradeLS (Solution& sol) const;

    // LS2 — mergeRoutesLS
    //   Merge two routes of the same stage into a single route whenever the
    //   merged route stays time + loading feasible and strictly lowers the
    //   objective (one fewer fixed cost). Faithful to the proposal: "iki ya da
    //   daha fazla araç rotasını tek araç rotasında birleştirmek".
    bool mergeRoutesLS      (Solution& sol) const;

    // One pass of LS, repeated until no operator reports improvement or
    // max_passes is reached.
    bool apply(Solution& sol) const;

    const Params& params() const noexcept { return params_; }

private:
    const Problem* problem_ = nullptr;
    Params         params_;
};

}  // namespace acoalns

#endif  // ACOALNS_LOCAL_SEARCH_H
