// =============================================================================
// experiment_driver.cpp — full-exposure multi-run driver for the July-02 study
// -----------------------------------------------------------------------------
// Successor to param_sweep.cpp: EVERY Solver::Params knob is set through a named
// --flag, including the knobs exposed on 2026-06-29 (pheromone on/off, reward
// values, per-operator enable masks, savings tie-break, loading-search policy).
// Runs the SAME instance N times with N seeds and reports best/mean/std/worst of
// the final objective + the feasibility count, and (optionally) writes the two
// CSVs the plotting scripts consume:
//
//   <prefix>_summary.csv      run,seed,init_Z,final_Z,improvement,iter_of_best,
//                             iterations,wall_s,feasible
//   <prefix>_convergence.csv  run,seed,iter,best_Z,iter_best_Z
//
// A one-line machine-readable digest is printed last, prefixed "RESULT ", so a
// wrapper script can append it straight to a master results table.
//
// Usage (all flags optional except --instance). Defaults match Solver::Params:
//   experiment_driver --instance instances/g3_n40.dat
//       [--n_runs 10] [--seed_base 0] [--prefix out] [--csv 1] [--label name]
//       --- search budget ---
//       [--max_iter 100] [--n_ants 10] [--time_budget 60] [--stagnation 50]
//       --- moves ---
//       [--ls_prob 0.30] [--run_ls 1]
//       --- acceptance ---
//       [--theta0 0.05] [--theta_f 0.0]
//       --- pheromone ---
//       [--use_pheromone 1] [--rho 0.10] [--w_pher 1.0] [--w_op 1.0]
//       [--reward_best 5.0] [--reward_feas 2.0]
//       --- init ---
//       [--shuffle_ties 1]
//       --- operator ablation (comma lists of indices to KEEP; empty = all) ---
//       [--destroy_enabled 0,1,2,3,4] [--repair_enabled 0,1,2]
//       --- loading-search (EP-FFD escalation) policy ---
//       [--loading_mode off|static|dynamic]
//       [--loading_escalation greedy|backtrack|deep]
//       [--static_max_items 10] [--dynamic_max_nodes 36] [--dynamic_max_items 12]
//       [--max_dfs_nodes 2000000]
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace acoalns;

namespace {

bool full_coverage(const Solution& sol, const Problem& P) {
    std::set<int> served;
    for (const auto& r : sol.pickup_routes())   for (int n : r.nodes()) served.insert(n);
    for (const auto& r : sol.delivery_routes()) for (int n : r.nodes()) served.insert(n);
    for (int i = 1; i < P.n_nodes(); ++i) if (!served.count(i)) return false;
    return true;
}
bool route_feasible(const Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    return true;
}

// Parse "0,1,3" -> {0,1,3}. Empty string -> {} (meaning "all enabled").
std::vector<int> parse_int_list(const std::string& s) {
    std::vector<int> out;
    if (s.empty()) return out;
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        if (!tok.empty()) out.push_back(std::atoi(tok.c_str()));
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    // ---- parse --key value flags -------------------------------------------
    std::map<std::string, std::string> a;
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string k = argv[i];
        if (k.rfind("--", 0) == 0) a[k.substr(2)] = argv[i + 1];
    }
    auto sv = [&](const char* k, const std::string& d) {
        auto it = a.find(k); return it == a.end() ? d : it->second; };
    auto iv = [&](const char* k, int d) {
        auto it = a.find(k); return it == a.end() ? d : std::atoi(it->second.c_str()); };
    auto dv = [&](const char* k, double d) {
        auto it = a.find(k); return it == a.end() ? d : std::atof(it->second.c_str()); };

    const std::string path = sv("instance", "");
    if (path.empty()) { std::cerr << "error: --instance required\n"; return 1; }

    const int         n_runs    = iv("n_runs", 10);
    const uint64_t    seed_base = static_cast<uint64_t>(
                                    std::strtoull(sv("seed_base","0").c_str(), nullptr, 10));
    const std::string prefix    = sv("prefix", "exp");
    const std::string label     = sv("label", "");
    const bool        write_csv = iv("csv", 1) != 0;

    Solver::Params base;
    // search budget
    base.max_iter               = iv("max_iter", 100);
    base.n_ants                 = iv("n_ants", 10);
    base.time_budget_s          = dv("time_budget", 60.0);
    base.stagnation_limit       = iv("stagnation", 50);
    // moves
    base.ls_prob                = dv("ls_prob", 0.30);
    base.run_local_search       = iv("run_ls", 1) != 0;
    // acceptance
    base.accept_threshold_0     = dv("theta0", 0.05);
    base.accept_threshold_final = dv("theta_f", 0.0);
    // pheromone
    base.use_pheromone          = iv("use_pheromone", 1) != 0;
    base.rho                    = dv("rho", 0.10);
    base.w_pher                 = dv("w_pher", 1.0);
    base.w_op                   = dv("w_op", 1.0);
    base.reward_global_best     = dv("reward_best", 5.0);
    base.reward_feasible        = dv("reward_feas", 2.0);
    // init
    base.shuffle_ties           = iv("shuffle_ties", 1) != 0;
    // operator ablation
    base.destroy_enabled        = parse_int_list(sv("destroy_enabled", ""));
    base.repair_enabled         = parse_int_list(sv("repair_enabled", ""));
    // infeasibility acceptance (penalty design)
    base.allow_infeasible       = iv("allow_infeasible", 0) != 0;
    base.penalty_lambda         = dv("penalty_lambda", 1000.0);
    // initialization method: savings | random | singletons
    const std::string imethod = sv("init_method", "savings");
    if      (imethod == "random"     || imethod == "1") base.init_method = 1;
    else if (imethod == "singletons" || imethod == "2") base.init_method = 2;
    else                                                base.init_method = 0;
    // tabu mechanism
    base.use_tabu               = iv("use_tabu", 0) != 0;
    base.tabu_tenure            = iv("tabu_tenure", 15);
    // 1001 method ablation toggles (R1/R2 repair; LS moves incl. LS1/LS2)
    base.repair_r1_vehicle_upgrade = iv("r1", 1) != 0;
    base.repair_r2_eject_reinsert  = iv("r2", 1) != 0;
    base.ls_coupled_relocate    = iv("ls_coupled",   1) != 0;
    base.ls_reverse_segment     = iv("ls_reverse",   1) != 0;
    base.ls_merge_routes        = iv("ls_merge",     1) != 0;   // LS2
    base.ls_vehicle_downgrade   = iv("ls_downgrade", 1) != 0;   // LS1
    base.ls_route_elimination   = iv("ls_route_elim",1) != 0;

    // loading-search policy
    const std::string lmode = sv("loading_mode", "off");
    if      (lmode == "static")  base.loading_search.mode = Solver::LoadingSearch::Mode::Static;
    else if (lmode == "dynamic") base.loading_search.mode = Solver::LoadingSearch::Mode::Dynamic;
    else                         base.loading_search.mode = Solver::LoadingSearch::Mode::Off;
    const std::string lesc = sv("loading_escalation", "backtrack");
    if      (lesc == "greedy")   base.loading_search.escalation = LoadingValidator::SearchMode::Greedy;
    else if (lesc == "deep")     base.loading_search.escalation = LoadingValidator::SearchMode::DeepFreeGrid;
    else                         base.loading_search.escalation = LoadingValidator::SearchMode::EpBacktrack;
    base.loading_search.static_max_items  = iv("static_max_items", 10);
    base.loading_search.dynamic_max_nodes = iv("dynamic_max_nodes", 36);
    base.loading_search.dynamic_max_items = iv("dynamic_max_items", 12);
    base.loading_search.max_dfs_nodes     =
        static_cast<uint64_t>(std::strtoull(sv("max_dfs_nodes","2000000").c_str(), nullptr, 10));

    Problem P = Problem::load(path);

    std::ofstream sum, conv;
    if (write_csv) {
        sum.open(prefix + "_summary.csv");
        sum << "run,seed,init_Z,final_Z,improvement,iter_of_best,iterations,wall_s,feasible\n";
        conv.open(prefix + "_convergence.csv");
        conv << "run,seed,iter,best_Z,iter_best_Z\n";
    }

    std::vector<double> finals, walls;
    std::vector<int>    iters_of_best;
    finals.reserve(n_runs);
    int n_feasible = 0;

    auto enabled_str = [](const std::vector<int>& v) {
        if (v.empty()) return std::string("all");
        std::string s; for (size_t i=0;i<v.size();++i){ if(i) s+=","; s+=std::to_string(v[i]); }
        return s; };

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Instance=" << path << (label.empty()? "" : "  label="+label)
              << "\n  runs=" << n_runs << " n_ants=" << base.n_ants
              << " max_iter=" << base.max_iter << " tb=" << base.time_budget_s << "s"
              << " stag=" << base.stagnation_limit
              << "\n  use_pher=" << base.use_pheromone << " rho=" << base.rho
              << " w_pher=" << base.w_pher << " w_op=" << base.w_op
              << " reward=" << base.reward_global_best << "/" << base.reward_feasible
              << "\n  ls_prob=" << base.ls_prob << " run_ls=" << base.run_local_search
              << " theta0=" << base.accept_threshold_0 << " shuffle_ties=" << base.shuffle_ties
              << "\n  destroy_enabled=" << enabled_str(base.destroy_enabled)
              << " repair_enabled=" << enabled_str(base.repair_enabled)
              << " allow_infeasible=" << base.allow_infeasible
              << " penalty_lambda=" << base.penalty_lambda
              << " init_method=" << imethod
              << " use_tabu=" << base.use_tabu << " tabu_tenure=" << base.tabu_tenure
              << "\n  r1=" << base.repair_r1_vehicle_upgrade << " r2=" << base.repair_r2_eject_reinsert
              << " ls_coupled=" << base.ls_coupled_relocate << " ls_reverse=" << base.ls_reverse_segment
              << " ls_merge=" << base.ls_merge_routes << " ls_downgrade=" << base.ls_vehicle_downgrade
              << " ls_route_elim=" << base.ls_route_elimination
              << "\n  loading_mode=" << lmode << " escalation=" << lesc << "\n";
    std::cout << "run  seed     init_Z     final_Z    improv   it*   wall_s  feas\n";

    for (int r = 1; r <= n_runs; ++r) {
        Solver::Params pp = base;
        pp.seed = seed_base + static_cast<uint64_t>(r);

        Solver solver(P, pp);
        Solution best = solver.run();
        const auto& st = solver.stats();

        const bool feas = full_coverage(best, P) && route_feasible(best);
        if (feas) ++n_feasible;
        finals.push_back(st.best_objective);
        walls.push_back(st.wall_clock_s);
        iters_of_best.push_back(st.iter_of_best);

        if (write_csv) {
            sum << r << "," << pp.seed << "," << st.initial_best_objective << ","
                << st.best_objective << ","
                << (st.initial_best_objective - st.best_objective) << ","
                << st.iter_of_best << "," << st.iterations_run << ","
                << st.wall_clock_s << "," << (feas ? 1 : 0) << "\n";
            for (size_t i = 0; i < st.best_history.size(); ++i)
                conv << r << "," << pp.seed << "," << (i + 1) << ","
                     << st.best_history[i] << "," << st.iter_best_history[i] << "\n";
        }

        std::cout << std::setw(3) << r << "  " << std::setw(4) << pp.seed << "  "
                  << std::setw(10) << st.initial_best_objective << "  "
                  << std::setw(10) << st.best_objective << "  "
                  << std::setw(7) << (st.initial_best_objective - st.best_objective) << "  "
                  << std::setw(4) << st.iter_of_best << "  "
                  << std::setw(7) << st.wall_clock_s << "  "
                  << (feas ? "yes" : "NO") << "\n";
    }

    const double best  = *std::min_element(finals.begin(), finals.end());
    const double worst = *std::max_element(finals.begin(), finals.end());
    const double mean  = std::accumulate(finals.begin(), finals.end(), 0.0) / finals.size();
    double var = 0.0;
    for (double f : finals) var += (f - mean) * (f - mean);
    var /= finals.size();
    const double sd = std::sqrt(var);
    const double mean_wall = std::accumulate(walls.begin(), walls.end(), 0.0) / walls.size();
    const double mean_itb  = std::accumulate(iters_of_best.begin(), iters_of_best.end(), 0.0)
                           / iters_of_best.size();

    std::cout << "\n----- final objective over " << n_runs << " runs -----\n";
    std::cout << "best=" << best << " mean=" << mean << " std=" << sd
              << " worst=" << worst << " feasible=" << n_feasible << "/" << n_runs
              << " mean_wall_s=" << mean_wall << " mean_iter_of_best=" << mean_itb << "\n";

    // machine-readable digest line (single line, key=value, space separated)
    std::cout << "RESULT"
              << " label=" << (label.empty()? "-" : label)
              << " instance=" << path
              << " n_ants=" << base.n_ants
              << " use_pher=" << base.use_pheromone
              << " rho=" << base.rho
              << " w_pher=" << base.w_pher
              << " w_op=" << base.w_op
              << " reward_best=" << base.reward_global_best
              << " reward_feas=" << base.reward_feasible
              << " theta0=" << base.accept_threshold_0
              << " ls_prob=" << base.ls_prob
              << " run_ls=" << base.run_local_search
              << " shuffle_ties=" << base.shuffle_ties
              << " destroy_enabled=" << enabled_str(base.destroy_enabled)
              << " repair_enabled=" << enabled_str(base.repair_enabled)
              << " allow_infeasible=" << base.allow_infeasible
              << " penalty_lambda=" << base.penalty_lambda
              << " init_method=" << imethod
              << " use_tabu=" << base.use_tabu
              << " tabu_tenure=" << base.tabu_tenure
              << " r1=" << base.repair_r1_vehicle_upgrade
              << " r2=" << base.repair_r2_eject_reinsert
              << " ls_coupled=" << base.ls_coupled_relocate
              << " ls_reverse=" << base.ls_reverse_segment
              << " ls_merge=" << base.ls_merge_routes
              << " ls_downgrade=" << base.ls_vehicle_downgrade
              << " ls_route_elim=" << base.ls_route_elimination
              << " loading_mode=" << lmode
              << " loading_escalation=" << lesc
              << " max_iter=" << base.max_iter
              << " time_budget=" << base.time_budget_s
              << " stagnation=" << base.stagnation_limit
              << " n_runs=" << n_runs
              << " best=" << best
              << " mean=" << mean
              << " std=" << sd
              << " worst=" << worst
              << " feasible=" << n_feasible
              << " mean_wall_s=" << mean_wall
              << " mean_iter_of_best=" << mean_itb
              << "\n";
    return 0;
}
