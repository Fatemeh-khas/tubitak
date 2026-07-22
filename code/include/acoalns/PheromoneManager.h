// =============================================================================
// acoalns/PheromoneManager.h — Two-layer pheromone bookkeeping for ACO-ALNS
// -----------------------------------------------------------------------------
// Layer 1 — node-pair pheromones tau[stage][i][j], read by repair operators
//           through the inherited PheromoneProvider interface.
// Layer 2 — operator pheromones (one per destroy / repair op), used by the
//           Solver's roulette-wheel operator selection together with adaptive
//           score lists.
//
// Update cycle (per Solver iteration):
//   1.  evaporate()                                  -> all tau *= (1 - rho)
//   2.  deposit(X_iter_best, scale = 1)              -> reinforce iter best
//   3.  deposit(X_global_best, scale = alpha_global) -> reinforce X*
//   4.  Operator rewards happen in line via reward_destroy / reward_repair
//
// MAX-MIN clamping (Stuetzle & Hoos) keeps node-pair pheromones in
// [tau_min, tau_max] to prevent stagnation and runaway dominance.
// =============================================================================
#ifndef ACOALNS_PHEROMONE_MANAGER_H
#define ACOALNS_PHEROMONE_MANAGER_H

#include "Operators.h"        // for PheromoneProvider
#include "Problem.h"
#include "Solution.h"
#include "Types.h"
#include "Util.h"

#include <iosfwd>
#include <vector>

namespace acoalns {

class PheromoneManager : public PheromoneProvider {
public:
    struct Params {
        double rho           = 0.10;   // evaporation rate
        double Q             = 1.0;    // deposit constant
        double alpha_global  = 2.0;    // multiplier on X* deposit
        double tau_0         = 0.0;    // 0 -> auto from L_avg
        double tau_min_ratio = 0.05;   // tau_min = ratio * tau_0
        double tau_max_ratio = 5.0;    // tau_max = ratio * tau_0
    };

    // Standard reward magnitudes (Shaw 1998, Ropke & Pisinger 2006).
    static constexpr double REWARD_GLOBAL_BEST = 5.0;
    static constexpr double REWARD_FEASIBLE    = 2.0;
    static constexpr double REWARD_NONE        = 0.0;

    PheromoneManager(const Problem& p, int n_destroy, int n_repair);
    PheromoneManager(const Problem& p, int n_destroy, int n_repair,
                     const Params& params);

    // -------------------------------------------------------------------------
    // PheromoneProvider override
    // -------------------------------------------------------------------------
    double tau(Stage s, int from_node, int to_node) const override;

    // -------------------------------------------------------------------------
    // Lifecycle
    // -------------------------------------------------------------------------
    // Initialize tau_0 from the average route length L_avg of an initial
    // solution: tau_0 = 1 / (n * L_avg).  L_avg <= 0 falls back to 1.0.
    void initialize_from_L_avg(double L_avg);

    // Set tau_0 directly (e.g. for tests).
    void set_tau_0(double v);

    // Evaporation pass on every node-pair tau and operator pheromone.
    void evaporate();

    // Deposit Q / Z(sol) on every (i, j) edge used by sol, scaled by `scale`.
    // Pickup edges go to tau[Pickup], delivery edges to tau[Delivery].
    void deposit(const Solution& sol, double scale = 1.0);

    // Operator pheromones / scores
    void reward_destroy(int i, double r);
    void reward_repair (int i, double r);

    double op_pheromone_destroy(int i) const { return op_destroy_phi_.at(i); }
    double op_pheromone_repair (int i) const { return op_repair_phi_.at(i); }
    double op_score_destroy    (int i) const { return op_destroy_score_.at(i); }
    double op_score_repair     (int i) const { return op_repair_score_.at(i); }

    int n_destroy() const noexcept { return n_destroy_; }
    int n_repair()  const noexcept { return n_repair_; }

    // -------------------------------------------------------------------------
    // Operator selection: roulette on score * pheromone^w_op
    // -------------------------------------------------------------------------
    int choose_destroy(Util& rng, double w_op = 1.0) const;
    int choose_repair (Util& rng, double w_op = 1.0) const;

    // -------------------------------------------------------------------------
    // Direct read-only access for diagnostics
    // -------------------------------------------------------------------------
    double tau_0()         const noexcept { return tau_0_; }
    double tau_min()       const noexcept { return tau_min_; }
    double tau_max()       const noexcept { return tau_max_; }
    const Params& params() const noexcept { return params_; }

    void print_summary(std::ostream& os) const;

private:
    int  idx(int i, int j) const { return i * n_nodes_ + j; }
    void recompute_clamps();

    const Problem*                problem_     = nullptr;
    Params                        params_;
    int                           n_destroy_   = 0;
    int                           n_repair_    = 0;
    int                           n_nodes_     = 0;

    // node-pair tau matrices, one per stage; row-major n_nodes^2.
    std::vector<std::vector<double>> tau_;

    // operator pheromones + scores
    std::vector<double>           op_destroy_phi_;
    std::vector<double>           op_repair_phi_;
    std::vector<double>           op_destroy_score_;
    std::vector<double>           op_repair_score_;

    double                        tau_0_       = 1.0;
    double                        tau_min_     = 0.05;
    double                        tau_max_     = 5.0;
};

}  // namespace acoalns

#endif  // ACOALNS_PHEROMONE_MANAGER_H
