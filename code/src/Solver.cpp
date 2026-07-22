// =============================================================================
// Solver.cpp — main ACO-ALNS / EP-FFD orchestrator
// =============================================================================
#include "acoalns/Solver.h"

#include "acoalns/FeasibilityRepair.h"
#include "acoalns/LoadingValidator.h"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <ostream>
#include <type_traits>
#include <utility>

namespace acoalns {

Solver::Solver(const Problem& p) : problem_(&p) {}
Solver::Solver(const Problem& p, const Params& params)
    : problem_(&p), params_(params) {}

// ---------------------------------------------------------------------------
// build_loading_params: turn the Off/Static/Dynamic policy + instance size
// into the concrete LoadingValidator::Params used on the repair hot path.
// Off (and any unmatched case) returns default params == Greedy, so behaviour
// is byte-for-byte identical to before unless the policy is explicitly enabled.
// ---------------------------------------------------------------------------
LoadingValidator::Params Solver::build_loading_params() const {
    LoadingValidator::Params lp;                 // default: Greedy
    const auto& cfg = params_.loading_search;
    using Mode = LoadingSearch::Mode;

    if (cfg.mode == Mode::Static) {
        lp.mode                  = cfg.escalation;
        lp.max_items_for_deep    = cfg.static_max_items;
        lp.max_dfs_nodes         = cfg.max_dfs_nodes;
        lp.deep_try_greedy_first = cfg.try_greedy_first;
    } else if (cfg.mode == Mode::Dynamic) {
        // Only escalate on small/tight instances; large ones stay Greedy.
        if (problem_->n_nodes() <= cfg.dynamic_max_nodes) {
            lp.mode                  = cfg.escalation;
            lp.max_items_for_deep    = cfg.dynamic_max_items;
            lp.max_dfs_nodes         = cfg.max_dfs_nodes;
            lp.deep_try_greedy_first = cfg.try_greedy_first;
        }
    }
    return lp;                                    // Off -> Greedy default
}

// ---------------------------------------------------------------------------
// accept: threshold-accepting (linear cooling)
// ---------------------------------------------------------------------------
bool Solver::accept(double Z_old, double Z_new, int iter) const {
    if (Z_new < Z_old) return true;  // strictly better always accepted
    // Linear interpolation of threshold
    const double t = (params_.max_iter > 1)
                   ? static_cast<double>(iter) /
                     static_cast<double>(params_.max_iter - 1)
                   : 1.0;
    const double theta = params_.accept_threshold_0
                       + (params_.accept_threshold_final - params_.accept_threshold_0) * t;
    return Z_new <= Z_old * (1.0 + theta);
}

// ---------------------------------------------------------------------------
// average_route_length: arithmetic mean of total_distance over used routes
// across the whole population (used for tau_0 init).
// ---------------------------------------------------------------------------
double Solver::average_route_length(const std::vector<Solution>& pop) const {
    double sum = 0.0;
    int    n   = 0;
    for (const auto& s : pop) {
        for (const auto& r : s.pickup_routes())
            if (!r.empty()) { sum += r.total_distance(); ++n; }
        for (const auto& r : s.delivery_routes())
            if (!r.empty()) { sum += r.total_distance(); ++n; }
    }
    return (n > 0) ? sum / n : 1.0;
}

// ---------------------------------------------------------------------------
// Solution-level health check after a candidate move.
// ---------------------------------------------------------------------------
namespace {
bool fully_feasible(const Solution& sol, LoadingValidator& lv) {
    if (!sol.is_feasible()) return false;
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && !lv.validate(r).feasible) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && !lv.validate(r).feasible) return false;
    return true;
}
}

// ---------------------------------------------------------------------------
// solution_violation: count-based infeasibility magnitude for the penalty path.
//   (# unserved customer nodes) + (# routes failing TW or EP-FFD).
// Returns 0.0 when the solution is fully feasible.
// ---------------------------------------------------------------------------
double Solver::solution_violation(const Solution& sol, LoadingValidator& lv) const {
    double v = 0.0;
    const int n = problem_->n_nodes();
    std::vector<char> served(static_cast<size_t>(n), 0);
    for (const auto& r : sol.pickup_routes())
        for (int nd : r.nodes()) if (nd > 0 && nd < n) served[static_cast<size_t>(nd)] = 1;
    for (const auto& r : sol.delivery_routes())
        for (int nd : r.nodes()) if (nd > 0 && nd < n) served[static_cast<size_t>(nd)] = 1;
    for (int i = 1; i < n; ++i) if (!served[static_cast<size_t>(i)]) v += 1.0;
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) v += 1.0;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) v += 1.0;
    return v;
}

// ---------------------------------------------------------------------------
// run: main loop
// ---------------------------------------------------------------------------
Solution Solver::run() {
    using clk = std::chrono::steady_clock;
    const auto t_start = clk::now();

    // ----- 1. Build operator suites and shared services -----------------
    // Loading-search policy (Off/Static/Dynamic) resolved once for this run.
    const LoadingValidator::Params load_params = build_loading_params();

    // Pheromone master switch: when off, node-pair pheromone is neutralised by
    // forcing the repair-insertion exponent to 0 (tau^0 == 1).
    const double w_pher_eff = params_.use_pheromone ? params_.w_pher : 0.0;

    auto destroy_full = default_destroy_suite();
    auto repair_full  = default_repair_suite(w_pher_eff, load_params);

    // Apply per-operator enable masks (leave-one-out ablation). Empty == keep all.
    auto filter = [](auto& full, const std::vector<int>& keep) {
        using T = typename std::decay<decltype(full)>::type;
        if (keep.empty()) return std::move(full);
        T out;
        for (int idx : keep)
            if (idx >= 0 && idx < static_cast<int>(full.size()))
                out.emplace_back(std::move(full[static_cast<size_t>(idx)]));
        return out;
    };
    auto destroy_ops = filter(destroy_full, params_.destroy_enabled);
    auto repair_ops  = filter(repair_full,  params_.repair_enabled);

    const int n_destroy = static_cast<int>(destroy_ops.size());
    const int n_repair  = static_cast<int>(repair_ops.size());

    PheromoneManager::Params phi_params;
    phi_params.rho = params_.rho;
    PheromoneManager  phi(*problem_, n_destroy, n_repair, phi_params);
    LocalSearch::Params ls_params;
    ls_params.enable_coupled_relocate  = params_.ls_coupled_relocate;
    ls_params.enable_reverse_segment   = params_.ls_reverse_segment;
    ls_params.enable_merge_routes      = params_.ls_merge_routes;
    ls_params.enable_vehicle_downgrade = params_.ls_vehicle_downgrade;
    ls_params.enable_route_elimination = params_.ls_route_elimination;
    LocalSearch       ls(*problem_, ls_params);
    LoadingValidator  lv(*problem_, load_params);   // same policy for the final gate
    SavingsInitializer::Params init_params;
    init_params.shuffle_ties = params_.shuffle_ties;
    init_params.method = static_cast<SavingsInitializer::Method>(params_.init_method);
    SavingsInitializer init(*problem_, init_params);
    FeasibilityRepair::Params fr_params;            // 1001 R1 + R2
    fr_params.enable_vehicle_upgrade = params_.repair_r1_vehicle_upgrade;
    fr_params.enable_eject_reinsert  = params_.repair_r2_eject_reinsert;
    FeasibilityRepair  feas_repair(*problem_, fr_params);
    feas_repair.set_loading_params(load_params);

    stats_                  = {};
    stats_.destroy_calls    .assign(n_destroy, 0);
    stats_.repair_calls     .assign(n_repair, 0);
    stats_.destroy_accepted .assign(n_destroy, 0);
    stats_.repair_accepted  .assign(n_repair, 0);

    // ----- 2. Initial population ----------------------------------------
    std::vector<Solution> ants;
    ants.reserve(params_.n_ants);
    Util seed_rng(params_.seed);
    for (int k = 0; k < params_.n_ants; ++k) {
        Util rng(seed_rng.uniform_int(0, 1 << 30));
        ants.push_back(init.build(rng));
    }
    // Best ant
    Solution best = ants.front();
    for (const auto& a : ants)
        if (a.objective_value() < best.objective_value()) best = a;
    stats_.initial_best_objective = best.objective_value();

    // Per-ant penalized objective (== raw objective while feasible). The initial
    // population is feasible, so initialise from the raw objective values.
    std::vector<double> ant_pen(static_cast<size_t>(params_.n_ants));
    for (int k = 0; k < params_.n_ants; ++k)
        ant_pen[static_cast<size_t>(k)] = ants[static_cast<size_t>(k)].objective_value();

    // ----- 3. Initialize pheromones -------------------------------------
    const double L_avg = average_route_length(ants);
    phi.initialize_from_L_avg(L_avg);
    if (params_.verbose) {
        std::cout << "Solver: init done, n_ants=" << params_.n_ants
                  << " best Z=" << best.objective_value()
                  << " L_avg=" << L_avg << "\n";
    }

    // ----- 4. Main loop -------------------------------------------------
    Util rng(params_.seed ^ 0xDEADBEEFULL);
    int iter_of_best = 0;
    int stagnation   = 0;
    int iter         = 0;

    // Tabu state: tabu_until[node] = last iteration on which `node` is tabu.
    // Only used when params_.use_tabu is true.
    std::vector<int> tabu_until(static_cast<size_t>(problem_->n_nodes()), -1);

    for (iter = 0; iter < params_.max_iter; ++iter) {
        // Time-budget check
        const auto now = clk::now();
        const double dt = std::chrono::duration<double>(now - t_start).count();
        if (dt >= params_.time_budget_s) break;

        Solution iter_best;
        bool     have_iter_best = false;

        for (int k = 0; k < params_.n_ants; ++k) {
            // ----- 4a. Operator selection ------------------------------
            // Pheromone on: roulette on score*pher^w_op. Pheromone off: uniform.
            int di = params_.use_pheromone ? phi.choose_destroy(rng, params_.w_op) : -1;
            int ri = params_.use_pheromone ? phi.choose_repair (rng, params_.w_op) : -1;
            if (di < 0) di = rng.uniform_int(0, n_destroy - 1);
            if (ri < 0) ri = rng.uniform_int(0, n_repair  - 1);

            ++stats_.destroy_calls[di];
            ++stats_.repair_calls [ri];

            // ----- 4b. Apply destroy + repair -------------------------
            Solution X_prime = ants[k];
            auto removed = destroy_ops[di]->apply(X_prime, rng);
            X_prime.sync_cross_dock();

            const bool ok_repair =
                repair_ops[ri]->apply(X_prime, removed, phi, rng);
            X_prime.sync_cross_dock();
            X_prime.compute_objective();
            X_prime.recompute_feasibility();

            // ----- 4b'. 1001 feasibility repair (R1 upgrade, R2 eject) -
            // If the standard repair could not place every node (loading/time
            // forced a node out), try the proposal's repair methods before
            // giving up on this ant.
            if (!ok_repair || !fully_feasible(X_prime, lv)) {
                feas_repair.repair(X_prime);
                X_prime.sync_cross_dock();
                X_prime.compute_objective();
                X_prime.recompute_feasibility();
            }

            // ----- 4c. Feasibility gate -------------------------------
            bool feas = fully_feasible(X_prime, lv);
            if (!feas && !params_.allow_infeasible) {
                // Default behaviour: discard infeasible candidate (reward 0).
                continue;
            }

            // ----- 4d. Local search (probabilistic, feasible only) ----
            // LS is an improvement step; only polish feasible candidates and
            // roll back if a move would break feasibility.
            if (feas && params_.run_local_search && rng.bernoulli(params_.ls_prob)) {
                Solution polished = X_prime;
                ls.apply(polished);
                polished.sync_cross_dock();
                polished.compute_objective();
                polished.recompute_feasibility();
                if (fully_feasible(polished, lv)) {
                    X_prime = polished;          // keep the improvement
                } else if (!params_.allow_infeasible) {
                    continue;                    // old behaviour: discard
                }
                // allow_infeasible && LS broke feasibility -> keep pre-LS X_prime
            }

            // ----- 4e. Penalized objective + reward + acceptance ------
            const double viol      = feas ? 0.0 : solution_violation(X_prime, lv);
            const double Z_new_raw = X_prime.objective_value();
            const double Z_new_eff = Z_new_raw + params_.penalty_lambda * viol;
            const double Z_old_eff = ant_pen[static_cast<size_t>(k)];

            // Global best (X*) is updated ONLY by feasible solutions, so the
            // returned result is always feasible.
            const bool improved_global = feas && (Z_new_raw < best.objective_value());

            // ----- Tabu gate (aspiration = a new global best) ---------
            // Forbid a NON-improving move that re-touches a recently moved
            // (tabu) node; this prevents cycling. A new global best always
            // passes (aspiration). Touched nodes = the destroy removed set.
            if (params_.use_tabu && !improved_global) {
                bool touches_tabu = false;
                for (const auto& sp : removed) {
                    const int node = sp.second;
                    if (node >= 0 && node < static_cast<int>(tabu_until.size())
                        && tabu_until[static_cast<size_t>(node)] >= iter) {
                        touches_tabu = true;
                        break;
                    }
                }
                if (touches_tabu) continue;   // move is tabu -> reject
            }

            double reward = feas ? params_.reward_feasible : params_.reward_none;
            if (improved_global) {
                reward = params_.reward_global_best;
                best   = X_prime;
                iter_of_best = iter;
                stagnation   = 0;
                if (params_.verbose) {
                    std::cout << "  iter " << iter << " ant " << k
                              << " new best Z=" << Z_new_raw << "\n";
                }
            }
            if (params_.use_pheromone) {
                phi.reward_destroy(di, reward);
                phi.reward_repair (ri, reward);
            }

            if (accept(Z_old_eff, Z_new_eff, iter)) {
                ants[k]                       = X_prime;
                ant_pen[static_cast<size_t>(k)] = Z_new_eff;
                ++stats_.destroy_accepted[di];
                ++stats_.repair_accepted [ri];
                // Make the moved nodes tabu for the next tabu_tenure iterations.
                if (params_.use_tabu) {
                    for (const auto& sp : removed) {
                        const int node = sp.second;
                        if (node >= 0 && node < static_cast<int>(tabu_until.size()))
                            tabu_until[static_cast<size_t>(node)] = iter + params_.tabu_tenure;
                    }
                }
            }

            // iter-best (used for pheromone deposit) stays feasible-only so we
            // never reinforce infeasible structure.
            if (feas && (!have_iter_best || Z_new_raw < iter_best.objective_value())) {
                iter_best       = X_prime;
                have_iter_best  = true;
            }
        }

        // ----- 4e. Pheromone evaporation + deposit ----------------------
        if (params_.use_pheromone) {
            phi.evaporate();
            if (have_iter_best) phi.deposit(iter_best, /*scale=*/1.0);
            phi.deposit(best, /*scale=*/phi.params().alpha_global);
        }

        // ----- record convergence trace ---------------------------------
        stats_.best_history.push_back(best.objective_value());
        stats_.iter_best_history.push_back(
            have_iter_best ? iter_best.objective_value() : best.objective_value());

        // ----- 4f. Stopping checks --------------------------------------
        ++stagnation;
        if (params_.stagnation_limit > 0 &&
            stagnation >= params_.stagnation_limit) {
            if (params_.verbose)
                std::cout << "  stopping: stagnation_limit reached\n";
            ++iter;
            break;
        }
    }

    const auto t_end = clk::now();
    stats_.wall_clock_s   = std::chrono::duration<double>(t_end - t_start).count();
    stats_.iterations_run = iter;
    stats_.iter_of_best   = iter_of_best;
    stats_.best_objective = best.objective_value();

    return best;
}

// ---------------------------------------------------------------------------
// print_stats
// ---------------------------------------------------------------------------
void Solver::print_stats(std::ostream& os) const {
    os << "Solver stats: iterations=" << stats_.iterations_run
       << "  iter_of_best=" << stats_.iter_of_best
       << "  initial_Z=" << stats_.initial_best_objective
       << "  final_Z=" << stats_.best_objective
       << "  improvement=" << (stats_.initial_best_objective - stats_.best_objective)
       << "  wall=" << std::fixed << std::setprecision(3) << stats_.wall_clock_s
       << "s\n" << std::resetiosflags(std::ios::fixed);

    auto print_op = [&](const char* label, const std::vector<int>& calls,
                        const std::vector<int>& acc) {
        os << "  " << label << ":";
        for (size_t i = 0; i < calls.size(); ++i) {
            os << " [" << i << "] " << acc[i] << "/" << calls[i];
        }
        os << "\n";
    };
    print_op("destroy ops accepted/calls", stats_.destroy_calls,
             stats_.destroy_accepted);
    print_op("repair ops  accepted/calls", stats_.repair_calls,
             stats_.repair_accepted);
}

}  // namespace acoalns
