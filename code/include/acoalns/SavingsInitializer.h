// =============================================================================
// acoalns/SavingsInitializer.h — Build a feasible initial Solution
// -----------------------------------------------------------------------------
// Per-stage Clarke-Wright savings, followed by a fallback "insert any
// orphan node" pass when the fleet pool is too small for one vehicle per
// node. Every constructed route is validated against:
//   - time windows (Route::check_*)
//   - 3D loading        (LoadingValidator)
// Delivery routes have their t_start set from the pickup arrivals through
// the cross-dock sync formula.
// =============================================================================
#ifndef ACOALNS_SAVINGS_INITIALIZER_H
#define ACOALNS_SAVINGS_INITIALIZER_H

#include "LoadingValidator.h"
#include "Problem.h"
#include "Route.h"
#include "Solution.h"
#include "Types.h"
#include "Util.h"

#include <iosfwd>
#include <vector>

namespace acoalns {

class SavingsInitializer {
public:
    // Construction strategy (the "is the initial solution random?" question).
    //   Savings     — Clarke-Wright savings (default; unchanged behaviour).
    //   RandomMerge — random-order feasible merges: a randomized construction
    //                 that reuses the same merge/validation machinery but visits
    //                 node pairs in random order and accepts the cheapest
    //                 feasible orientation (no strict-improvement requirement).
    //   Singletons  — no consolidation: one vehicle per node (+ orphan absorb).
    //                 The "no construction heuristic" baseline.
    enum class Method { Savings, RandomMerge, Singletons };

    struct Params {
        bool   shuffle_ties           = true;   // randomly break savings ties
                                                // (default true for diverse
                                                // initial population across
                                                // ants)
        double min_savings_threshold  = 0.0;    // ignore pairs below this
        Method method                 = Method::Savings;  // construction strategy
    };

    explicit SavingsInitializer(const Problem& p);
    SavingsInitializer(const Problem& p, const Params& params);

    // Build a feasible initial Solution. Throws std::runtime_error if no
    // feasible initial solution exists (e.g. fleet too small overall).
    Solution build(Util& rng) const;

    const Params& params() const noexcept { return params_; }

private:
    // -------------------------------------------------------------------------
    // Internal context for a single stage.
    // -------------------------------------------------------------------------
    struct StageContext {
        Stage                            stage;
        std::vector<int>                 node_ids;                // 1..nP   or  nP+1..nP+nD
        std::vector<std::vector<int>>    pool;                    // pool[type_idx] = available vehicle ids
        std::vector<Route>               routes;
        std::vector<int>                 route_for_node;          // size = n_nodes(); -1 if no route
        std::vector<int>                 unplaced;                // nodes no vehicle could hold (tight fleet)
    };

    // Build a stage end-to-end. The function may throw if it cannot place
    // every node.
    void build_stage(Stage s,
                     const std::vector<double>& t_start_per_node,
                     StageContext& ctx,
                     Util& rng) const;

    // Step 1: assign one route per node in descending demand order using
    // the cheapest fitting vehicle from the pool. With params_.shuffle_ties
    // = true, tied weights are randomly tie-broken so different ants get
    // different singleton allocations.
    void build_singletons(StageContext& ctx,
                          const std::vector<double>& t_start_per_node,
                          Util& rng) const;

    // Step 2: greedy insertion of any nodes that did not get a singleton
    // (because the fleet pool ran out).
    void absorb_orphans(StageContext& ctx,
                        const std::vector<int>&    orphan_nodes,
                        const std::vector<double>& t_start_per_node) const;

    // Step 3: classic Clarke-Wright savings on the current routes.
    void run_savings(StageContext& ctx, Util& rng,
                     const std::vector<double>& t_start_per_node) const;

    // Step 3 (alternative): random-order feasible merges. Reuses make_route /
    // merge_orientations but visits pairs in random order and accepts the
    // cheapest feasible orientation without requiring an improvement over the
    // unmerged cost. Bounded to a few passes.
    void run_random_merge(StageContext& ctx, Util& rng,
                          const std::vector<double>& t_start_per_node) const;

    // -------------------------------------------------------------------------
    // Atomic operations
    // -------------------------------------------------------------------------
    // Given a candidate sequence of nodes, try to allocate the cheapest
    // fitting vehicle from the pool, build the Route, and validate it.
    // Returns true and writes to `out` and `vehicle_used` on success;
    // returns false on failure (no allocation made, pool unchanged).
    bool make_route(const std::vector<int>&             nodes,
                    Stage                                s,
                    double                               t_start,
                    std::vector<std::vector<int>>&       pool,
                    Route&                               out,
                    int*                                 vehicle_used) const;

    // Cheapest fitting vehicle by f_cost; checks weight + volume + EP-FFD
    // through validate().
    int  alloc_vehicle(double demand_w, double demand_v,
                       Stage s, std::vector<std::vector<int>>& pool) const;

    void release_vehicle(int vehicle_id, Stage s,
                         std::vector<std::vector<int>>& pool) const;

    // Aggregated demand for a list of nodes (uses Problem::weight_at /
    // volume_at, which already include the right items per stage).
    double sum_weight(const std::vector<int>& nodes) const;
    double sum_volume(const std::vector<int>& nodes) const;

    // The 4 reverse/concat orientations of two sequences.
    // Returns vector of candidate concatenated sequences.
    std::vector<std::vector<int>> merge_orientations(const std::vector<int>& A,
                                                     const std::vector<int>& B) const;

    // After pickup is built, compute t_start for every delivery node by
    // looking up its feeders' arrivals.
    std::vector<double> delivery_starts(const StageContext& pickup_ctx) const;

    // Build the full vehicle pool for a stage as available[type_idx].
    std::vector<std::vector<int>> build_pool(Stage s) const;

    const Problem* problem_ = nullptr;
    Params         params_;
};

}  // namespace acoalns

#endif  // ACOALNS_SAVINGS_INITIALIZER_H
