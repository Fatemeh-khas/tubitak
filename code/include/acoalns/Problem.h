// =============================================================================
// acoalns/Problem.h — Central immutable data container for one .dat instance
// -----------------------------------------------------------------------------
// Owns:
//   - meta data (sizes, time limits, transshipment time, speed)
//   - the depot, pickup and delivery nodes
//   - box types, vehicle types and the concrete fleet
//   - the unrolled R-tensor as a flat list of Items
//   - the precomputed distance and time matrices over all nodes
// All accessors are const; the Problem is built once at startup and never
// mutated by the solver.
// =============================================================================
#ifndef ACOALNS_PROBLEM_H
#define ACOALNS_PROBLEM_H

#include "Types.h"

#include <iosfwd>
#include <stdexcept>
#include <string>
#include <vector>

namespace acoalns {

// Thrown by the parser on any structural or semantic input error.
class ParseError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Problem {
public:
    // ----- Construction ---------------------------------------------------
    Problem() = default;

    // Build from a .dat file path.
    static Problem load(const std::string& path);

    // Build from an already opened input stream (handy for tests).
    static Problem parse(std::istream& in,
                         const std::string& origin = "<stream>");

    // ----- Meta accessors -------------------------------------------------
    const std::string& name() const noexcept                     { return name_; }
    int    n_pickup() const noexcept                             { return n_pickup_; }
    int    n_delivery() const noexcept                           { return n_delivery_; }
    int    n_nodes() const noexcept                              { return 1 + n_pickup_ + n_delivery_; }
    int    n_box_types() const noexcept                          { return static_cast<int>(box_types_.size()); }
    int    n_vehicle_types() const noexcept                      { return static_cast<int>(vehicle_types_.size()); }
    double T_pickup_max() const noexcept                         { return T_pickup_max_; }
    double T_delivery_max() const noexcept                       { return T_delivery_max_; }
    double tau() const noexcept                                  { return tau_; }
    double speed() const noexcept                                { return speed_; }

    // ----- Node accessors -------------------------------------------------
    const Node&              depot() const noexcept              { return nodes_[0]; }
    const std::vector<Node>& nodes() const noexcept              { return nodes_; }
    const Node&              node(int id) const                  { return nodes_.at(id); }

    // ----- Catalog accessors ---------------------------------------------
    const std::vector<BoxType>&     box_types()      const noexcept { return box_types_; }
    const std::vector<VehicleType>& vehicle_types()  const noexcept { return vehicle_types_; }
    const std::vector<Vehicle>&     fleet()          const noexcept { return fleet_; }
    const std::vector<Item>&        items()          const noexcept { return items_; }

    // Convenience: indexing by 1-based ids declared in the .dat.
    const BoxType&     box_type_by_id(int id) const;
    const VehicleType& vehicle_type_by_id(int id) const;

    // ----- Matrices -------------------------------------------------------
    // distance(i, j) and time(i, j) are precomputed for every (i, j) pair
    // i, j in [0, n_nodes()). Diagonal is 0.
    double distance(int i, int j) const                          { return dist_[idx(i, j)]; }
    double time(int i, int j) const                              { return time_[idx(i, j)]; }
    const std::vector<double>& distance_matrix() const noexcept  { return dist_; }
    const std::vector<double>& time_matrix() const noexcept      { return time_; }

    // ----- Per-node aggregates (precomputed) -----------------------------
    // weight_at(node):
    //   * for a pickup node p   -> sum of weights of items with from_node == p
    //   * for a delivery node d -> sum of weights of items with to_node   == d
    //   * for the depot         -> 0
    double weight_at(int node_id)  const { return weight_at_.at(node_id); }
    double volume_at(int node_id)  const { return volume_at_.at(node_id); }

    // Indices into items() for items associated with a node (same convention
    // as weight_at: pickup-side for pickup nodes, delivery-side for delivery
    // nodes).
    const std::vector<int>& items_at(int node_id) const { return items_at_.at(node_id); }

    // For each delivery node d, the set of pickup nodes p such that
    // R[p][d] > 0 — i.e. the pickup nodes that source any cargo destined
    // to d. Used for cross-dock feeder linking.
    const std::vector<int>& pickups_serving_delivery(int delivery_id) const {
        return pickups_for_delivery_.at(delivery_id);
    }

    // ----- Diagnostics ----------------------------------------------------
    // Pretty multi-line summary of the loaded instance.
    void print_summary(std::ostream& os) const;

    // Re-emit the instance in the canonical .dat format. Useful for
    // round-trip parser tests.
    void dump(std::ostream& os) const;

private:
    // ----- Internal helpers ----------------------------------------------
    int  idx(int i, int j) const                                 { return i * n_nodes() + j; }
    void precompute_matrices();
    void validate_after_parse();

    // Parser is implemented in Problem.cpp.
    friend class Parser;

    // ----- Data ----------------------------------------------------------
    std::string                 name_;
    int                         n_pickup_   = 0;
    int                         n_delivery_ = 0;
    double                      T_pickup_max_   = 0.0;
    double                      T_delivery_max_ = 0.0;
    double                      tau_   = 0.0;
    double                      speed_ = 1.0;

    std::vector<Node>           nodes_;          // index 0 is depot
    std::vector<BoxType>        box_types_;
    std::vector<VehicleType>    vehicle_types_;
    std::vector<FleetEntry>     fleet_entries_;
    std::vector<Vehicle>        fleet_;          // concrete vehicles, one per slot
    std::vector<Item>           items_;          // unrolled R-tensor

    std::vector<double>         dist_;           // n_nodes^2 row-major
    std::vector<double>         time_;           // n_nodes^2 row-major

    // Per-node aggregates (size = n_nodes()).
    std::vector<double>             weight_at_;
    std::vector<double>             volume_at_;
    std::vector<std::vector<int>>   items_at_;
    std::vector<std::vector<int>>   pickups_for_delivery_;  // size = n_nodes()

    // -------------------------------------------------------------------------
    // Optional EXPLICIT distance / time matrices (e.g. real-world OD tables
    // from a GIS service). When set during parsing, precompute_matrices()
    // copies them into dist_ / time_ instead of computing Euclidean values
    // from coordinates. Coordinates remain available for diagnostics /
    // visualization.
    //
    // The pickup sub-matrix is (1+nP) x (1+nP), indexed as:
    //   row/col 0          = depot
    //   row/col 1..nP      = pickup nodes 1..nP
    // The delivery sub-matrix is (1+nD) x (1+nD), indexed as:
    //   row/col 0          = depot
    //   row/col 1..nD      = delivery nodes (nP+1..nP+nD)
    // Cross-stage pairs (pickup ↔ delivery) are NEVER used by the algorithm
    // (operators stay within a stage); they default to Euclidean from
    // coordinates so that any defensive use still gives a sensible value.
    // -------------------------------------------------------------------------
    std::vector<double>     explicit_dist_pickup_;     // size (1+nP)^2 if set
    std::vector<double>     explicit_time_pickup_;
    std::vector<double>     explicit_dist_delivery_;   // size (1+nD)^2 if set
    std::vector<double>     explicit_time_delivery_;
    bool                    has_explicit_pickup_   = false;
    bool                    has_explicit_delivery_ = false;
};

}  // namespace acoalns

#endif  // ACOALNS_PROBLEM_H
