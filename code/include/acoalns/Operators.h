// =============================================================================
// acoalns/Operators.h — ALNS destroy + repair operators
// -----------------------------------------------------------------------------
// All operators share a small uniform interface so the Solver (Phase 8) can
// hold a vector of them and pick one by roulette.
//
// Pheromone integration:
//   Repair operators consume a PheromoneProvider*. In Phase 5 we use
//   UniformPheromone (returns 1 everywhere); Phase 6 supplies the real
//   PheromoneManager.
// =============================================================================
#ifndef ACOALNS_OPERATORS_H
#define ACOALNS_OPERATORS_H

#include "LoadingValidator.h"   // LoadingValidator::Params (search-mode config)
#include "Problem.h"
#include "Route.h"
#include "Solution.h"
#include "Util.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace acoalns {

// -----------------------------------------------------------------------------
// PheromoneProvider — Phase 5 placeholder; Phase 6 replaces with real
// PheromoneManager via inheritance.
// -----------------------------------------------------------------------------
class PheromoneProvider {
public:
    virtual ~PheromoneProvider() = default;
    virtual double tau(Stage s, int from_node, int to_node) const = 0;
};

class UniformPheromone : public PheromoneProvider {
public:
    double tau(Stage, int, int) const override { return 1.0; }
};

// -----------------------------------------------------------------------------
// Removed = (stage, node_id) pairs returned by destroy operators
// -----------------------------------------------------------------------------
using RemovedList = std::vector<std::pair<Stage, int>>;

// -----------------------------------------------------------------------------
// Destroy operator interface
// -----------------------------------------------------------------------------
class DestroyOperator {
public:
    virtual ~DestroyOperator() = default;
    virtual std::string name() const = 0;
    // Destroy nodes from sol. After return:
    //   - Each removed node is no longer in any route
    //   - Cross-dock sync is NOT recomputed; caller must invoke
    //     Solution::sync_cross_dock() if desired
    //   - Returns the (stage, node_id) list that was removed
    virtual RemovedList apply(Solution& sol, Util& rng) const = 0;
};

// -----------------------------------------------------------------------------
// Repair operator interface
// -----------------------------------------------------------------------------
class RepairOperator {
public:
    virtual ~RepairOperator() = default;
    virtual std::string name() const = 0;
    // Insert each removed node back into sol.
    //   - On success: returns true; sol is fully repopulated
    //   - On failure (no feasible insert exists for at least one node):
    //     returns false; sol may be partially repaired
    // Caller is responsible for sync_cross_dock + objective recompute.
    virtual bool apply(Solution& sol,
                       const RemovedList& removed,
                       const PheromoneProvider& pher,
                       Util& rng) const = 0;

    // Loading-search configuration used when a repair operator validates a
    // candidate route's 3-D packing. Default ({}) == Greedy EP-FFD (the hot
    // path). The Solver sets this from Solver::Params::loading_search so the
    // Off/Static/Dynamic policy reaches every EP-FFD call on the repair path.
    void set_loading_params(const LoadingValidator::Params& p) { load_params_ = p; }
    const LoadingValidator::Params& loading_params() const { return load_params_; }

protected:
    LoadingValidator::Params load_params_{};
};

// =============================================================================
// Concrete destroy operators
// =============================================================================
class RandomRemoval : public DestroyOperator {
public:
    struct Params { int num_remove = 4; };
    RandomRemoval();
    explicit RandomRemoval(const Params& p);
    std::string name() const override { return "randomRemoval"; }
    RemovedList apply(Solution& sol, Util& rng) const override;
private:
    Params params_;
};

class RandomWorstRemoval : public DestroyOperator {
public:
    struct Params { int num_remove = 4; double eta = 3.0; };
    RandomWorstRemoval();
    explicit RandomWorstRemoval(const Params& p);
    std::string name() const override { return "randomWorstRemoval"; }
    RemovedList apply(Solution& sol, Util& rng) const override;
private:
    Params params_;
};

class RandomRelatedRemoval : public DestroyOperator {
public:
    struct Params {
        int    related_k     = 4;
        int    n_iterations  = 1;
        double w_dist        = 1.0;
        double w_center      = 0.5;
        double w_demand      = 0.5;
    };
    RandomRelatedRemoval();
    explicit RandomRelatedRemoval(const Params& p);
    std::string name() const override { return "randomRelatedRemoval"; }
    RemovedList apply(Solution& sol, Util& rng) const override;
private:
    Params params_;
};

class RouteDestruction : public DestroyOperator {
public:
    struct Params {};
    RouteDestruction();
    explicit RouteDestruction(const Params& p);
    std::string name() const override { return "routeDestruction"; }
    RemovedList apply(Solution& sol, Util& rng) const override;
private:
    Params params_;
};

class RandomSequentialRemoval : public DestroyOperator {
public:
    struct Params { int max_seq_length = 5; };
    RandomSequentialRemoval();
    explicit RandomSequentialRemoval(const Params& p);
    std::string name() const override { return "randomSequentialRemoval"; }
    RemovedList apply(Solution& sol, Util& rng) const override;
private:
    Params params_;
};

// =============================================================================
// Concrete repair operators
// =============================================================================
class RandomInsertion : public RepairOperator {
public:
    struct Params { int max_attempts_per_node = 50; };
    RandomInsertion();
    explicit RandomInsertion(const Params& p);
    std::string name() const override { return "randomInsertion"; }
    bool apply(Solution& sol, const RemovedList& removed,
               const PheromoneProvider& pher, Util& rng) const override;
private:
    Params params_;
};

class DeepGreedyInsertion : public RepairOperator {
public:
    struct Params { double w_pher = 1.0; };
    DeepGreedyInsertion();
    explicit DeepGreedyInsertion(const Params& p);
    std::string name() const override { return "deepGreedyInsertion"; }
    bool apply(Solution& sol, const RemovedList& removed,
               const PheromoneProvider& pher, Util& rng) const override;
private:
    Params params_;
};

class RegretKInsertion : public RepairOperator {
public:
    struct Params { int K = 3; double w_pher = 1.0; };
    RegretKInsertion();
    explicit RegretKInsertion(const Params& p);
    std::string name() const override { return "regretKInsertion"; }
    bool apply(Solution& sol, const RemovedList& removed,
               const PheromoneProvider& pher, Util& rng) const override;
private:
    Params params_;
};

// -----------------------------------------------------------------------------
// Convenience: build the default operator suite
// -----------------------------------------------------------------------------
std::vector<std::unique_ptr<DestroyOperator>> default_destroy_suite();
std::vector<std::unique_ptr<RepairOperator>>  default_repair_suite();
// Variant that sets the pheromone-influence exponent w_pher on the
// pheromone-aware repair operators (deep-greedy & regret-k).
std::vector<std::unique_ptr<RepairOperator>>  default_repair_suite(double w_pher);
// Variant that also stamps a loading-search configuration onto every repair
// operator (so the Solver's Off/Static/Dynamic EP-FFD policy is honoured).
std::vector<std::unique_ptr<RepairOperator>>  default_repair_suite(
    double w_pher, const LoadingValidator::Params& load_params);

}  // namespace acoalns

#endif  // ACOALNS_OPERATORS_H
