// =============================================================================
// acoalns/MoveTypes.h — Add/Remove move requests and their precomputed effects
// -----------------------------------------------------------------------------
// An operator never mutates a Route directly. It builds an AddRemoveRequest,
// asks the Route for an AddRemoveResponse (which contains the would-be new
// caches and a feasibility verdict), evaluates several alternatives, and
// finally applies the chosen Response. This avoids redundant arithmetic.
// =============================================================================
#ifndef ACOALNS_MOVE_TYPES_H
#define ACOALNS_MOVE_TYPES_H

#include "Types.h"

#include <cstdint>
#include <vector>

namespace acoalns {

enum class MoveType : uint8_t {
    Add    = 0,
    Remove = 1
};

inline const char* to_string(MoveType m) {
    return m == MoveType::Add ? "add" : "remove";
}

// -----------------------------------------------------------------------------
// A request describes the *intent* of a move. It refers to a route by index
// inside a Solution; the Route itself accepts requests that only depend on
// its own indices, so route_index is mostly metadata for the operator that
// produced it.
// -----------------------------------------------------------------------------
struct AddRemoveRequest {
    MoveType move_type   = MoveType::Add;
    Stage    stage       = Stage::Pickup;
    int      route_index = -1;
    int      place_index = -1;     // 0..|nodes|  for Add ; 0..|nodes|-1 for Remove
    int      node_id     = -1;     // ignored for Remove
};

// -----------------------------------------------------------------------------
// An evaluated response. If `feasible` is false, only the feasibility flag
// and the failure reason are meaningful.
// -----------------------------------------------------------------------------
enum class InfeasReason : uint8_t {
    None = 0,
    TimeWindowViolated,
    StageTimeLimitExceeded,
    WeightCapacityExceeded,
    VolumeCapacityExceeded,
    LoadingValidatorRejected,   // EP-FFD rejection (Phase 3+)
    Other
};

struct AddRemoveResponse {
    bool                feasible            = false;
    InfeasReason        reason              = InfeasReason::None;

    // The would-be new state after applying the move.
    std::vector<int>    new_nodes;
    double              new_total_distance  = 0.0;
    double              new_total_time      = 0.0;
    double              new_total_weight    = 0.0;
    double              new_total_volume    = 0.0;
    std::vector<double> new_arrival;        // size = new_nodes.size() + 2
    std::vector<double> new_wait;
    std::vector<double> new_service_start;
    std::vector<double> new_depart;

    // Convenience: change vs. previous total. Useful for repair/destroy
    // scoring without dereferencing the Route.
    double              delta_distance      = 0.0;
    double              delta_time          = 0.0;
};

}  // namespace acoalns

#endif  // ACOALNS_MOVE_TYPES_H
