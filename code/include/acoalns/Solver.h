// =============================================================================
// acoalns/Solver.h — Top-level ACO-ALNS / EP-FFD orchestrator
// -----------------------------------------------------------------------------
// Brings together:
//   - SavingsInitializer    -> initial population (one Solution per ant)
//   - PheromoneManager      -> two-layer pheromones, decay/deposit/reward
//   - DestroyOperator suite -> 5 operators
//   - RepairOperator suite  -> 3 operators (pheromone-aware)
//   - FeasibilityRepair     -> 1001 R1/R2 feasibility-repair fallback
//   - LocalSearch           -> coupledRelocate + routeEliminationLS + LS1/LS2
//
// Main loop pseudocode (per blueprint §17):
//   1.  initialize population: every ant gets X_0^k via SavingsInitializer
//       with a distinct RNG seed; X* = argmin_k Z(X^k)
//   2.  initialize pheromones from L_avg
//   3.  for iter in 1..max_iter:
//          for each ant k:
//             D = roulette_select destroy on (score * pher^w_op)
//             R = roulette_select repair  on (score * pher^w_op)
//             X' <- D.apply(X^k); X' <- R.apply(X', removed, pher)
//             sync_cross_dock; recompute_feasibility; check EP-FFD on every
//             route; reject infeasibles.
//             with probability ls_prob: X' <- LocalSearch.apply(X')
//             reward = 5 if new global best ; 2 if feasible improvement ;
//                      else 0
//             if accept(X^k, X'):  X^k <- X'
//             update X*
//          evaporate pheromones; deposit on iter-best and X*
//          stopping checks (max_iter / stagnation_limit / time_budget)
//   4.  return X*
// =============================================================================
#ifndef ACOALNS_SOLVER_H
#define ACOALNS_SOLVER_H

#include "LocalSearch.h"
#include "Operators.h"
#include "PheromoneManager.h"
#include "Problem.h"
#include "SavingsInitializer.h"
#include "Solution.h"

#include <iosfwd>
#include <memory>
#include <vector>

namespace acoalns {

class Solver {
public:
    // -------------------------------------------------------------------------
    // Loading-search policy (EP-FFD comprehensiveness).
    //
    // The 3-D packing check has three search modes in LoadingValidator:
    //   Greedy        — original first-fit EP-FFD (fast, hot path; can suffer
    //                   "greedy lock-in" false rejects on tight routes);
    //   EpBacktrack   — DFS over (item order x orientation x original 3-EP set),
    //                   recovers greedy lock-in (Mode 1) without widening
    //                   positions — verified to reach paper32 Z*=1293 (7/7);
    //   DeepFreeGrid  — heavier DFS over a free-position grid (also widens the
    //                   candidate positions, Mode 2).
    //
    // This policy decides WHEN the solver escalates beyond Greedy, mirroring the
    // penalty-acceptance design (Off / Static / Dynamic), with every knob kept
    // here in Solver::Params so the sweep/ablation harness can flip it:
    //   Off     — always Greedy (today's default; identical results).
    //   Static  — fixed size-tier: routes with <= static_max_items items get
    //             the deeper search (greedy first, deep on reject), regardless
    //             of instance size.
    //   Dynamic — instance-size-aware: enable the deeper search only when the
    //             whole instance is small/tight (n_nodes <= dynamic_max_nodes),
    //             using dynamic_max_items as the per-route tier; large instances
    //             stay Greedy to protect runtime.
    // -------------------------------------------------------------------------
    struct LoadingSearch {
        enum class Mode { Off, Static, Dynamic };
        Mode     mode             = Mode::Off;
        // Which deeper search to escalate to (EpBacktrack recommended).
        LoadingValidator::SearchMode escalation =
            LoadingValidator::SearchMode::EpBacktrack;
        int      static_max_items  = 10;       // Static: per-route item tier
        int      dynamic_max_nodes = 36;       // Dynamic: "small instance" gate
        int      dynamic_max_items = 12;       // Dynamic: per-route item tier
        uint64_t max_dfs_nodes     = 2000000;  // DFS budget for the deep search
        bool     try_greedy_first  = true;     // greedy fast-path, deep fallback
    };

    struct Params {
        int      n_ants                 = 10;
        int      max_iter               = 100;
        int      stagnation_limit       = 50;
        double   time_budget_s          = 60.0;
        double   ls_prob                = 0.30;
        double   w_op                   = 1.0;     // pheromone exp in op selection
        double   rho                    = 0.10;    // pheromone evaporation rate
        double   w_pher                 = 1.0;     // pheromone influence on repair insertion
        double   accept_threshold_0     = 0.05;    // threshold-accept margin (start)
        double   accept_threshold_final = 0.0;
        uint64_t seed                   = 42;
        bool     verbose                = false;
        bool     run_local_search       = true;
        LoadingSearch loading_search    = {};      // EP-FFD search policy (Off by default)

        // ---- ablation / exposure knobs (added 2026-06-29) -------------------
        // Master pheromone switch. When false the run is a pure ALNS: operator
        // selection is uniform-random, node-pair pheromone has no influence
        // (w_pher forced to 0 internally), and no evaporate/deposit/reward is
        // performed. Lets the swarm × pheromone{on,off} ablation flip cleanly.
        bool     use_pheromone          = true;
        // Operator reward magnitudes (were hardcoded constants in
        // PheromoneManager). Exposed so the reward-design ablation can sweep them.
        double   reward_global_best     = 5.0;     // new global best
        double   reward_feasible        = 2.0;     // feasible improvement
        double   reward_none            = 0.0;     // otherwise
        // Savings-initializer tie-break randomization (init-method question).
        bool     shuffle_ties           = true;
        // Per-operator enable masks for leave-one-out ablation. EMPTY == all
        // enabled (default behaviour). Otherwise lists the indices to KEEP, in
        // the default-suite order:
        //   destroy 0=random 1=worst 2=related 3=routeDestruction 4=sequential
        //   repair  0=random 1=deepGreedy 2=regretK
        std::vector<int> destroy_enabled = {};
        std::vector<int> repair_enabled  = {};

        // ---- infeasibility acceptance (penalty design, added 2026-06-29) ----
        // Master switch. When false (default) the solver behaves exactly as
        // before: any candidate that fails coverage / time-windows / EP-FFD is
        // discarded. When true, infeasible candidates are NOT discarded; instead
        // they compete on a PENALIZED objective Z + penalty_lambda * violation,
        // so the search may traverse infeasible regions. The global best (X*) is
        // still only ever updated by a genuinely feasible solution, so the
        // returned result is always feasible.
        bool     allow_infeasible       = false;
        // Penalty weight per unit of violation. Violation is a count:
        //   (# unserved customer nodes) + (# routes failing TW or EP-FFD).
        // Objective Z is vehicle cost (order of hundreds-1300 on our instances),
        // so a per-unit penalty ~1000 makes infeasibility strongly disfavoured
        // yet still explorable when it unlocks a large improvement.
        double   penalty_lambda         = 1000.0;

        // ---- initialization method (added 2026-06-29) -----------------------
        // The "is the initial solution random?" question. Maps to
        // SavingsInitializer::Method:
        //   0 = Savings (default), 1 = RandomMerge, 2 = Singletons.
        int      init_method            = 0;

        // ---- tabu mechanism (added 2026-06-29) ------------------------------
        // Attribute-based tabu search element to prevent cycling. When a move is
        // accepted, every node it touched (the destroy operator's removed set)
        // becomes tabu for tabu_tenure iterations. A *non-improving* move that
        // re-touches a tabu node is forbidden. Aspiration: a move that sets a new
        // global best is always allowed regardless of tabu. Off by default, so
        // behaviour is identical unless explicitly enabled.
        bool     use_tabu               = false;
        int      tabu_tenure            = 15;   // iterations a moved node stays tabu

        // ---- 1001 method ablation toggles (added 2026-06-29) ----------------
        // Individual contribution of the novel routing<->loading methods.
        // R1/R2 feasibility-repair methods (FeasibilityRepair):
        bool     repair_r1_vehicle_upgrade = true;   // R1
        bool     repair_r2_eject_reinsert  = true;   // R2
        // Local-search moves (LocalSearch), incl. LS1/LS2 from the proposal:
        bool     ls_coupled_relocate    = true;
        bool     ls_reverse_segment     = true;
        bool     ls_merge_routes        = true;      // LS2
        bool     ls_vehicle_downgrade   = true;      // LS1
        bool     ls_route_elimination   = true;
    };

    struct Stats {
        int    iterations_run        = 0;
        int    iter_of_best          = 0;
        double best_objective        = 0.0;
        double initial_best_objective = 0.0;
        double wall_clock_s          = 0.0;
        // Operator usage counters
        std::vector<int> destroy_calls;
        std::vector<int> repair_calls;
        std::vector<int> destroy_accepted;
        std::vector<int> repair_accepted;
        // Convergence trace: one entry per completed iteration.
        //   best_history[i]      = global-best objective after iteration i
        //   iter_best_history[i] = best feasible objective produced in iteration i
        std::vector<double> best_history;
        std::vector<double> iter_best_history;
    };

    explicit Solver(const Problem& p);
    Solver(const Problem& p, const Params& params);

    // Main entry point. Returns the global best Solution found.
    Solution run();

    const Stats& stats() const noexcept { return stats_; }
    const Params& params() const noexcept { return params_; }

    void print_stats(std::ostream& os) const;

private:
    bool   accept(double Z_old, double Z_new, int iter) const;
    double average_route_length(const std::vector<Solution>& pop) const;
    // Count-based infeasibility measure used by the penalty path: number of
    // unserved customer nodes plus number of routes failing TW or EP-FFD.
    // Returns 0.0 for a fully feasible solution.
    double solution_violation(const Solution& sol, LoadingValidator& lv) const;
    // Translate params_.loading_search (+ instance size) into the concrete
    // LoadingValidator::Params handed to the repair operators and R1/R2.
    LoadingValidator::Params build_loading_params() const;

    const Problem*  problem_ = nullptr;
    Params          params_;
    Stats           stats_;
};

}  // namespace acoalns

#endif  // ACOALNS_SOLVER_H
