// =============================================================================
// acoalns/FeasibilityRepair.h — 1001-proposal "repair" methods (R1, R2)
// -----------------------------------------------------------------------------
// These are the novel routing<->loading repair methods described in the
// TÜBİTAK 1001 proposal. They are applied to a solution that is NOT yet
// fully feasible after a standard destroy+repair step (typically because one
// or more customer nodes could not be inserted into any existing route
// without violating loading/time constraints, so they are left UNPLACED).
//
//   R1 — vehicleUpgrade
//        Replace a route's vehicle with a larger, currently-UNUSED vehicle so
//        that an unplaced node fits (more weight/volume capacity → EP-FFD can
//        pack it). Faithful to the proposal: "bir aracı kullanılmayan daha
//        büyük araçla değiştirmek".
//
//   R2 — ejectReinsert
//        Place an unplaced node either by (a) opening a previously-UNUSED
//        vehicle as a fresh route, or (b) ejecting some node(s) from an
//        existing route onto an unused/other vehicle to free room, then
//        inserting the unplaced node. Faithful to the proposal: "rotadaki
//        bazı noktaları çıkarıp kullanılmayan bir araca ya da farklı bir
//        araç rotasına eklemek".
//
// Both methods always re-check time-window AND EP-FFD loading feasibility for
// every affected route, and never drop coverage. The orchestrator repair()
// returns true iff the whole solution ends up fully feasible.
// =============================================================================
#ifndef ACOALNS_FEASIBILITY_REPAIR_H
#define ACOALNS_FEASIBILITY_REPAIR_H

#include "Operators.h"   // RemovedList
#include "Problem.h"
#include "Solution.h"

namespace acoalns {

class FeasibilityRepair {
public:
    struct Params {
        bool enable_vehicle_upgrade = true;  // R1
        bool enable_eject_reinsert  = true;  // R2
        int  max_eject_per_route    = 2;     // R2(b): how many nodes to try ejecting
    };

    explicit FeasibilityRepair(const Problem& p);
    FeasibilityRepair(const Problem& p, const Params& params);

    // Make `sol` fully feasible by placing any customer node that is currently
    // unplaced (served by no route). Tries R1 then R2 for each missing node.
    // Returns true iff, on return, every customer node is placed and the whole
    // solution is time + loading feasible.
    bool repair(Solution& sol) const;

    // R1: try to place `node` by upgrading some route's vehicle to a larger
    // unused vehicle and inserting the node there. Returns true on success
    // (sol mutated), false otherwise (sol unchanged).
    bool vehicleUpgrade(Solution& sol, Stage s, int node) const;

    // R2: try to place `node` by opening an unused vehicle, or by ejecting a
    // node from an existing route onto an unused/other vehicle to free room.
    // Returns true on success (sol mutated), false otherwise (sol unchanged).
    bool ejectReinsert(Solution& sol, Stage s, int node) const;

    const Params& params() const noexcept { return params_; }

    // Loading-search configuration used by R1/R2 when they EP-FFD-validate the
    // routes they rebuild. Default ({}) == Greedy. The Solver stamps this from
    // Solver::Params::loading_search so the Off/Static/Dynamic policy also
    // governs the feasibility-repair packing checks.
    void set_loading_params(const LoadingValidator::Params& p) { load_params_ = p; }
    const LoadingValidator::Params& loading_params() const noexcept { return load_params_; }

private:
    const Problem*           problem_ = nullptr;
    Params                   params_;
    LoadingValidator::Params load_params_{};
};

}  // namespace acoalns

#endif  // ACOALNS_FEASIBILITY_REPAIR_H
