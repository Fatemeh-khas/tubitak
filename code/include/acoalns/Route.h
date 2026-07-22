// =============================================================================
// acoalns/Route.h — One vehicle's route with cached travel + time metrics
// -----------------------------------------------------------------------------
// Storage convention: nodes_ holds ONLY the customer ids in visit order.
// The depot is implicit at both ends. arrival_, wait_, service_start_,
// depart_ are sized nodes_.size() + 2 and indexed as
//     [0]                      = depot departure (== t_start_)
//     [1 .. nodes_.size()]     = customer slots (one per node in visit order)
//     [nodes_.size() + 1]      = depot return  (= arrival back at depot)
// Loading feasibility (3D) is the responsibility of LoadingValidator (Phase
// 3); a Route only checks weight, volume and time. EP-FFD will be wired in
// later as an additional filter.
// =============================================================================
#ifndef ACOALNS_ROUTE_H
#define ACOALNS_ROUTE_H

#include "MoveTypes.h"
#include "Problem.h"
#include "Types.h"

#include <iosfwd>
#include <vector>

namespace acoalns {

class Route {
public:
    // -------------------------------------------------------------------------
    // Construction. The route starts empty (depot -> depot, zero distance).
    // -------------------------------------------------------------------------
    Route() = default;
    Route(const Problem& problem, int vehicle_id, Stage stage);

    // -------------------------------------------------------------------------
    // Identity
    // -------------------------------------------------------------------------
    int    vehicle_id() const noexcept { return vehicle_id_; }
    Stage  stage()      const noexcept { return stage_; }

    const Problem&     problem()        const { return *problem_; }
    const VehicleType& vehicle_type()   const;
    const Vehicle&     vehicle()        const { return problem_->fleet()[vehicle_id_]; }

    // -------------------------------------------------------------------------
    // Sequence
    // -------------------------------------------------------------------------
    const std::vector<int>& nodes() const noexcept { return nodes_; }
    int  size()    const noexcept                  { return static_cast<int>(nodes_.size()); }
    bool empty()   const noexcept                  { return nodes_.empty(); }

    // -------------------------------------------------------------------------
    // Cached metrics
    // -------------------------------------------------------------------------
    double total_distance() const noexcept { return total_distance_; }
    double total_time()     const noexcept { return total_time_; }      // duration depot->depot
    double total_weight()   const noexcept { return total_weight_; }
    double total_volume()   const noexcept { return total_volume_; }

    double t_start()        const noexcept { return t_start_; }         // departure from depot
    double arrival_at_depot() const noexcept {
        return arrival_.empty() ? t_start_ : arrival_.back();
    }

    const std::vector<double>& arrival()       const noexcept { return arrival_; }
    const std::vector<double>& wait()          const noexcept { return wait_; }
    const std::vector<double>& service_start() const noexcept { return service_start_; }
    const std::vector<double>& depart()        const noexcept { return depart_; }

    // -------------------------------------------------------------------------
    // Feasibility flags (refreshed after every recompute / apply)
    // -------------------------------------------------------------------------
    bool         is_time_feasible()    const noexcept { return time_feasible_; }
    bool         is_weight_feasible()  const noexcept { return weight_feasible_; }
    bool         is_volume_feasible()  const noexcept { return volume_feasible_; }
    bool         is_feasible()         const noexcept {
        return time_feasible_ && weight_feasible_ && volume_feasible_;
    }
    InfeasReason last_reason() const noexcept { return reason_; }

    // -------------------------------------------------------------------------
    // Mutations
    // -------------------------------------------------------------------------
    // Set the depot departure time. Triggers a full recompute of arrivals.
    void set_t_start(double t_start);

    // Insert / remove without precomputed Response. Convenient for tests and
    // for the initialization phase.
    void add(int place_index, int node_id);
    void remove(int place_index);

    // Replace nodes wholesale (used by destructive operators).
    void set_nodes(std::vector<int> new_nodes);

    // -------------------------------------------------------------------------
    // Move evaluation (without mutation)
    // -------------------------------------------------------------------------
    // Return the would-be new state after inserting node_id at place_index.
    AddRemoveResponse check_add(int place_index, int node_id) const;

    // Return the would-be new state after removing the node currently at
    // place_index.
    AddRemoveResponse check_remove(int place_index) const;

    // Apply a Response that was previously produced by check_add / check_remove
    // on *this* route. Asserts that the sequence size matches (i.e. nothing
    // else has touched the route in between).
    void apply(const AddRemoveResponse& resp);

    // -------------------------------------------------------------------------
    // Diagnostics
    // -------------------------------------------------------------------------
    void print(std::ostream& os) const;

private:
    // Full recompute of all caches given the current nodes_ and t_start_.
    void recompute_caches();

    // Build a Response by simulating a candidate sequence with the same vehicle
    // and t_start_, without touching this Route.
    AddRemoveResponse simulate(const std::vector<int>& cand_nodes) const;

    // ---- State ---------------------------------------------------------------
    const Problem*       problem_     = nullptr;
    int                  vehicle_id_  = -1;
    Stage                stage_       = Stage::Pickup;

    std::vector<int>     nodes_;
    double               t_start_     = 0.0;

    // Caches
    double               total_distance_ = 0.0;
    double               total_time_     = 0.0;
    double               total_weight_   = 0.0;
    double               total_volume_   = 0.0;
    std::vector<double>  arrival_;
    std::vector<double>  wait_;
    std::vector<double>  service_start_;
    std::vector<double>  depart_;

    bool                 time_feasible_   = true;
    bool                 weight_feasible_ = true;
    bool                 volume_feasible_ = true;
    InfeasReason         reason_          = InfeasReason::None;
};

}  // namespace acoalns

#endif  // ACOALNS_ROUTE_H
