// =============================================================================
// param_sweep.cpp — multi-seed solver driver with named flags
// -----------------------------------------------------------------------------
// Like experiment_runs.cpp but every solver parameter is set through a named
// flag, so a shell loop can sweep one factor at a time. Runs the SAME instance
// N times with N seeds, reports best/mean/std/worst of the final objective and
// the feasibility count, and (optionally) writes the two CSVs used by the
// plotting scripts:
//
//   <prefix>_summary.csv      run,seed,init_Z,final_Z,improvement,iter_of_best,
//                             iterations,wall_s,feasible
//   <prefix>_convergence.csv  run,seed,iter,best_Z,iter_best_Z
//
// Usage (all flags optional except --instance):
//   param_sweep --instance instances/g3_n40.dat --n_runs 10 --max_iter 120
//               --n_ants 10 --time_budget 5 --ls_prob 0.30 --run_ls 1
//               --rho 0.10 --w_pher 1.0 --w_op 1.0 --theta0 0.05 --theta_f 0.0
//               --seed_base 0 --prefix out --csv 1
//
// A one-line machine-readable digest is printed last, prefixed "RESULT ":
//   RESULT instance=... param sweep fields ... best=.. mean=.. std=.. ...
// so a wrapper script can append it straight to a results table.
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

    const int    n_runs    = iv("n_runs", 10);
    Solver::Params base;
    base.max_iter              = iv("max_iter", 120);
    base.n_ants                = iv("n_ants", 10);
    base.time_budget_s         = dv("time_budget", 10.0);
    base.ls_prob               = dv("ls_prob", 0.30);
    base.run_local_search      = iv("run_ls", 1) != 0;
    base.rho                   = dv("rho", 0.10);
    base.w_pher                = dv("w_pher", 1.0);
    base.w_op                  = dv("w_op", 1.0);
    base.accept_threshold_0    = dv("theta0", 0.05);
    base.accept_threshold_final= dv("theta_f", 0.0);
    base.stagnation_limit      = iv("stagnation", 50);
    const uint64_t seed_base   = static_cast<uint64_t>(std::strtoull(sv("seed_base","0").c_str(), nullptr, 10));
    const std::string prefix   = sv("prefix", "exp");
    const bool write_csv       = iv("csv", 1) != 0;

    Problem P = Problem::load(path);

    std::ofstream sum, conv;
    if (write_csv) {
        sum.open(prefix + "_summary.csv");
        sum << "run,seed,init_Z,final_Z,improvement,iter_of_best,iterations,wall_s,feasible\n";
        conv.open(prefix + "_convergence.csv");
        conv << "run,seed,iter,best_Z,iter_best_Z\n";
    }

    std::vector<double> finals;
    std::vector<double> walls;
    std::vector<int>    iters_of_best;
    finals.reserve(n_runs);
    int n_feasible = 0;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Instance=" << path << " runs=" << n_runs
              << " n_ants=" << base.n_ants << " rho=" << base.rho
              << " w_pher=" << base.w_pher << " w_op=" << base.w_op
              << " theta0=" << base.accept_threshold_0
              << " ls_prob=" << base.ls_prob << " run_ls=" << base.run_local_search
              << " max_iter=" << base.max_iter << " tb=" << base.time_budget_s << "s\n";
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
    const double mean_itb  = std::accumulate(iters_of_best.begin(), iters_of_best.end(), 0.0) / iters_of_best.size();

    std::cout << "\n----- final objective over " << n_runs << " runs -----\n";
    std::cout << "best=" << best << " mean=" << mean << " std=" << sd
              << " worst=" << worst << " feasible=" << n_feasible << "/" << n_runs
              << " mean_wall_s=" << mean_wall << " mean_iter_of_best=" << mean_itb << "\n";

    // machine-readable digest line
    std::cout << "RESULT"
              << " instance=" << path
              << " n_ants=" << base.n_ants
              << " rho=" << base.rho
              << " w_pher=" << base.w_pher
              << " w_op=" << base.w_op
              << " theta0=" << base.accept_threshold_0
              << " ls_prob=" << base.ls_prob
              << " run_ls=" << base.run_local_search
              << " max_iter=" << base.max_iter
              << " time_budget=" << base.time_budget_s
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
