// =============================================================================
// experiment_runs.cpp — multi-run statistics + convergence trace exporter
// -----------------------------------------------------------------------------
// Because the solver has random components (ant RNG seeds, savings tie-breaks,
// roulette operator selection), a single run is not representative. This tool
// solves the SAME instance N times with N different seeds and reports the
// best / mean / std / worst of the final objective. It also exports two CSVs:
//
//   <prefix>_summary.csv      one row per run: seed, init_Z, final_Z, gap,
//                             iter_of_best, iterations, wall_s, feasible
//   <prefix>_convergence.csv  long format: run, seed, iter, best_Z, iter_best_Z
//                             (the global-best-so-far after each iteration —
//                              this is the "iterations vs objective" curve)
//
// Usage:
//   experiment_runs <instance.dat> [n_runs=10] [max_iter=120] [n_ants=10]
//                   [time_budget_s=30] [ls_prob=0.30] [seed_base=0]
//                   [out_prefix=exp]
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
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
    if (argc < 2) {
        std::cerr << "usage: " << argv[0]
                  << " <instance.dat> [n_runs=10] [max_iter=120] [n_ants=10]"
                     " [time_budget_s=30] [ls_prob=0.30] [seed_base=0] [out_prefix=exp]\n";
        return 1;
    }
    const std::string path   = argv[1];
    const int    n_runs      = (argc > 2) ? std::atoi(argv[2]) : 10;
    const int    max_iter    = (argc > 3) ? std::atoi(argv[3]) : 120;
    const int    n_ants      = (argc > 4) ? std::atoi(argv[4]) : 10;
    const double time_budget = (argc > 5) ? std::atof(argv[5]) : 30.0;
    const double ls_prob     = (argc > 6) ? std::atof(argv[6]) : 0.30;
    const uint64_t seed_base = (argc > 7) ? std::strtoull(argv[7], nullptr, 10) : 0ull;
    const std::string prefix = (argc > 8) ? argv[8] : "exp";

    Problem P = Problem::load(path);

    std::ofstream sum(prefix + "_summary.csv");
    sum << "run,seed,init_Z,final_Z,improvement,iter_of_best,iterations,wall_s,feasible\n";
    std::ofstream conv(prefix + "_convergence.csv");
    conv << "run,seed,iter,best_Z,iter_best_Z\n";

    std::vector<double> finals;
    finals.reserve(n_runs);
    int n_feasible = 0;

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Instance: " << path << "  runs=" << n_runs
              << "  max_iter=" << max_iter << "  n_ants=" << n_ants
              << "  time_budget=" << time_budget << "s  ls_prob=" << ls_prob << "\n";
    std::cout << "run  seed     init_Z     final_Z    improv   it*   wall_s  feas\n";

    for (int r = 1; r <= n_runs; ++r) {
        Solver::Params pp;
        pp.n_ants        = n_ants;
        pp.max_iter      = max_iter;
        pp.time_budget_s = time_budget;
        pp.ls_prob       = ls_prob;
        pp.seed          = seed_base + static_cast<uint64_t>(r);

        Solver solver(P, pp);
        Solution best = solver.run();
        const auto& st = solver.stats();

        const bool feas = full_coverage(best, P) && route_feasible(best);
        if (feas) ++n_feasible;
        finals.push_back(st.best_objective);

        sum << r << "," << pp.seed << "," << st.initial_best_objective << ","
            << st.best_objective << ","
            << (st.initial_best_objective - st.best_objective) << ","
            << st.iter_of_best << "," << st.iterations_run << ","
            << st.wall_clock_s << "," << (feas ? 1 : 0) << "\n";

        for (size_t i = 0; i < st.best_history.size(); ++i) {
            conv << r << "," << pp.seed << "," << (i + 1) << ","
                 << st.best_history[i] << ","
                 << st.iter_best_history[i] << "\n";
        }

        std::cout << std::setw(3) << r << "  "
                  << std::setw(4) << pp.seed << "  "
                  << std::setw(10) << st.initial_best_objective << "  "
                  << std::setw(10) << st.best_objective << "  "
                  << std::setw(7) << (st.initial_best_objective - st.best_objective) << "  "
                  << std::setw(4) << st.iter_of_best << "  "
                  << std::setw(7) << st.wall_clock_s << "  "
                  << (feas ? "yes" : "NO") << "\n";
    }

    // ----- aggregate statistics -----
    const double best  = *std::min_element(finals.begin(), finals.end());
    const double worst = *std::max_element(finals.begin(), finals.end());
    const double mean  = std::accumulate(finals.begin(), finals.end(), 0.0) / finals.size();
    double var = 0.0;
    for (double f : finals) var += (f - mean) * (f - mean);
    var /= finals.size();
    const double sd = std::sqrt(var);

    std::cout << "\n----- final objective over " << n_runs << " runs -----\n";
    std::cout << "best  = " << best  << "\n";
    std::cout << "mean  = " << mean  << "\n";
    std::cout << "std   = " << sd    << "\n";
    std::cout << "worst = " << worst << "\n";
    std::cout << "feasible runs = " << n_feasible << "/" << n_runs << "\n";
    std::cout << "CSV: " << prefix << "_summary.csv , " << prefix << "_convergence.csv\n";

    // Also append the aggregate line to summary for convenience.
    sum << "# best," << best << ",mean," << mean << ",std," << sd
        << ",worst," << worst << ",feasible," << n_feasible << "/" << n_runs << "\n";
    return 0;
}
