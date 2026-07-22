// =============================================================================
// Route.cpp — Implementation of the Route class
// =============================================================================
#include "acoalns/Route.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <ostream>
#include <stdexcept>

namespace acoalns {

// ----------------------------------------------------------------------------
// Construction
// ----------------------------------------------------------------------------
Route::Route(const Problem& problem, int vehicle_id, Stage stage)
    : problem_(&problem), vehicle_id_(vehicle_id), stage_(stage) {
    if (vehicle_id < 0 ||
        vehicle_id >= static_cast<int>(problem.fleet().size())) {
        throw std::out_of_range("Route: vehicle_id out of range");
    }
    if (problem.fleet()[vehicle_id].stage != stage) {
        throw std::invalid_argument("Route: vehicle.stage != route.stage");
    }
    recompute_caches();
}

const VehicleType& Route::vehicle_type() const {
    const auto& v = problem_->fleet()[vehicle_id_];
    return problem_->vehicle_types()[v.type_id];
}

// ----------------------------------------------------------------------------
// Mutations
// ----------------------------------------------------------------------------
void Route::set_t_start(double t_start) {
    t_start_ = t_start;
    recompute_caches();
}

void Route::add(int place_index, int node_id) {
    if (place_index < 0 || place_index > size())
        throw std::out_of_range("Route::add: place_index out of range");
    nodes_.insert(nodes_.begin() + place_index, node_id);
    recompute_caches();
}

void Route::remove(int place_index) {
    if (place_index < 0 || place_index >= size())
        throw std::out_of_range("Route::remove: place_index out of range");
    nodes_.erase(nodes_.begin() + place_index);
    recompute_caches();
}

void Route::set_nodes(std::vector<int> new_nodes) {
    nodes_ = std::move(new_nodes);
    recompute_caches();
}

void Route::apply(const AddRemoveResponse& resp) {
    nodes_           = resp.new_nodes;
    total_distance_  = resp.new_total_distance;
    total_time_      = resp.new_total_time;
    total_weight_    = resp.new_total_weight;
    total_volume_    = resp.new_total_volume;
    arrival_         = resp.new_arrival;
    wait_            = resp.new_wait;
    service_start_   = resp.new_service_start;
    depart_          = resp.new_depart;
    time_feasible_   = (resp.reason != InfeasReason::TimeWindowViolated &&
                        resp.reason != InfeasReason::StageTimeLimitExceeded);
    weight_feasible_ = (resp.reason != InfeasReason::WeightCapacityExceeded);
    volume_feasible_ = (resp.reason != InfeasReason::VolumeCapacityExceeded);
    reason_          = resp.reason;
}

// ----------------------------------------------------------------------------
// Move evaluation
// ----------------------------------------------------------------------------
AddRemoveResponse Route::check_add(int place_index, int node_id) const {
    if (place_index < 0 || place_index > size()) {
        AddRemoveResponse r;
        r.feasible = false;
        r.reason   = InfeasReason::Other;
        return r;
    }
    std::vector<int> cand = nodes_;
    cand.insert(cand.begin() + place_index, node_id);
    return simulate(cand);
}

AddRemoveResponse Route::check_remove(int place_index) const {
    if (place_index < 0 || place_index >= size()) {
        AddRemoveResponse r;
        r.feasible = false;
        r.reason   = InfeasReason::Other;
        return r;
    }
    std::vector<int> cand = nodes_;
    cand.erase(cand.begin() + place_index);
    return simulate(cand);
}

// ----------------------------------------------------------------------------
// simulate: forward-propagate arrivals over an arbitrary candidate sequence,
// using the same vehicle and t_start. Honours waits if vehicle arrives early
// and flags any time-window violation. Computes total weight/volume from the
// cached per-node aggregates on Problem.
// ----------------------------------------------------------------------------
AddRemoveResponse Route::simulate(const std::vector<int>& cand_nodes) const {
    AddRemoveResponse r;
    r.new_nodes = cand_nodes;

    const auto& P = *problem_;
    const auto& vt = vehicle_type();
    const int   m  = static_cast<int>(cand_nodes.size());

    // Allocate cache arrays of size m + 2 (depot at both ends).
    r.new_arrival.assign(m + 2, 0.0);
    r.new_wait.assign(m + 2, 0.0);
    r.new_service_start.assign(m + 2, 0.0);
    r.new_depart.assign(m + 2, 0.0);

    // Index 0: departure from depot at t_start.
    r.new_arrival[0]       = t_start_;
    r.new_service_start[0] = t_start_;
    r.new_depart[0]        = t_start_;

    int  prev_node    = 0;        // depot
    bool time_ok      = true;
    InfeasReason rsn  = InfeasReason::None;

    double total_dist = 0.0;
    double total_w    = 0.0;
    double total_v    = 0.0;

    for (int i = 0; i < m; ++i) {
        const int curr = cand_nodes[i];
        const double dij  = P.distance(prev_node, curr);
        const double tij  = P.time(prev_node, curr);
        total_dist += dij;
        total_w    += P.weight_at(curr);
        total_v    += P.volume_at(curr);

        const double arr  = r.new_depart[i] + tij;
        const auto& node  = P.node(curr);
        const double svc_start = std::max(arr, node.a);
        if (svc_start > node.b + 1e-9) {
            time_ok = false;
            rsn     = InfeasReason::TimeWindowViolated;
        }
        const double dep  = svc_start + node.service_time;

        r.new_arrival[i + 1]       = arr;
        r.new_wait[i + 1]          = svc_start - arr;
        r.new_service_start[i + 1] = svc_start;
        r.new_depart[i + 1]        = dep;

        prev_node = curr;
    }

    // Last leg back to depot.
    const double dij_back = P.distance(prev_node, 0);
    const double tij_back = P.time(prev_node, 0);
    total_dist += dij_back;
    const double final_arr = r.new_depart[m] + tij_back;
    r.new_arrival[m + 1]       = final_arr;
    r.new_service_start[m + 1] = final_arr;
    r.new_depart[m + 1]        = final_arr;

    // Stage completion deadline (b_p / b_d). This is an ABSOLUTE clock time,
    // not a maximum route duration: a delivery route departs the cross-dock at
    // t_start_ > 0 (after pickup + handling), so the cap must apply to the
    // absolute return time, not to (return - t_start). Checking the duration
    // let delivery routes finish after b_d (e.g. start 115, return 263 < 240+115)
    // and be wrongly accepted.
    const double duration = final_arr - t_start_;          // kept for reporting
    const double T_max    = (stage_ == Stage::Pickup)
                          ? P.T_pickup_max()
                          : P.T_delivery_max();
    if (final_arr > T_max + 1e-9) {
        time_ok = false;
        if (rsn == InfeasReason::None) rsn = InfeasReason::StageTimeLimitExceeded;
    }

    // Capacity (weight + volume).
    bool weight_ok = (total_w <= vt.Q + 1e-9);
    if (!weight_ok && rsn == InfeasReason::None)
        rsn = InfeasReason::WeightCapacityExceeded;
    const double V_int = vt.L_int * vt.W_int * vt.H_int;
    bool volume_ok = (total_v <= V_int + 1e-9);
    if (!volume_ok && rsn == InfeasReason::None)
        rsn = InfeasReason::VolumeCapacityExceeded;

    r.new_total_distance = total_dist;
    r.new_total_time     = duration;
    r.new_total_weight   = total_w;
    r.new_total_volume   = total_v;
    r.delta_distance     = total_dist - total_distance_;
    r.delta_time         = duration   - total_time_;
    r.feasible           = time_ok && weight_ok && volume_ok;
    r.reason             = rsn;
    return r;
}

void Route::recompute_caches() {
    AddRemoveResponse r = simulate(nodes_);
    apply(r);
    // After apply, nodes_ is already nodes_; no-op.
}

// ----------------------------------------------------------------------------
// print
// ----------------------------------------------------------------------------
void Route::print(std::ostream& os) const {
    os << "Route(vehicle=" << vehicle_id_
       << ", stage=" << to_string(stage_)
       << ", t_start=" << t_start_
       << ", nodes=[0";
    for (int n : nodes_) os << "," << n;
    os << ",0]"
       << ", dist=" << total_distance_
       << ", time=" << total_time_
       << ", weight=" << total_weight_
       << ", volume=" << total_volume_
       << ", feasible=" << (is_feasible() ? "yes" : "no");
    if (!is_feasible()) os << " reason=" << static_cast<int>(reason_);
    os << ")";
}

}  // namespace acoalns
