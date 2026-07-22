// =============================================================================
// bench.cpp — Multi-seed benchmark for the ACO-ALNS / EP-FFD solver
// -----------------------------------------------------------------------------
// Usage:
//   ./bench INSTANCE.dat [n_seeds] [n_ants] [max_iter]
//
// Defaults: n_seeds=10, n_ants=10, max_iter=100.
// Runs the solver `n_seeds` times with seeds 1..n_seeds, prints per-run
// objective + iter + wall, then aggregate statistics (mean / std / min / max).
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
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
    for (const auto& r : sol.pickup_routes())
        for (int n : r.nodes()) served.insert(n);
    for (const auto& r : sol.delivery_routes())
        for (int n : r.nodes()) served.insert(n);
    for (int i = 1; i < P.n_nodes(); ++i) if (!served.count(i)) return false;
    return true;
}

bool route_feasible(const Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    return true;
}

struct AggStats {
    double mean   = 0.0;
    double stddev = 0.0;
    double min    = 0.0;
    double max    = 0.0;
};

AggStats aggregate(const std::vector<double>& xs) {
    AggStats a;
    if (xs.empty()) return a;
    a.min = *std::min_element(xs.begin(), xs.end());
    a.max = *std::max_element(xs.begin(), xs.end());
    a.mean = std::accumulate(xs.begin(), xs.end(), 0.0) / xs.size();
    double s2 = 0.0;
    for (double x : xs) s2 += (x - a.mean) * (x - a.mean);
    a.stddev = std::sqrt(s2 / xs.size());
    return a;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                  << " INSTANCE.dat [n_seeds] [n_ants] [max_iter]\n";
        return 2;
    }
    const std::string path = argv[1];
    const int n_seeds = (argc > 2) ? std::atoi(argv[2]) : 10;
    const int n_ants  = (argc > 3) ? std::atoi(argv[3]) : 10;
    const int max_it  = (argc > 4) ? std::atoi(argv[4]) : 100;

    Problem P;
    try { P = Problem::load(path); }
    catch (const std::exception& e) {
        std::cerr << "Cannot load " << path << ": " << e.what() << "\n";
        return 1;
    }

    std::cout << "=== Benchmark ===\n";
    std::cout << "instance      : " << P.name()
              << "  (" << P.n_pickup() << " pickup + "
              << P.n_delivery() << " delivery, "
              << P.items().size() << " items, "
              << P.fleet().size() << " vehicles)\n";
    std::cout << "n_seeds       : " << n_seeds << "\n";
    std::cout << "n_ants        : " << n_ants  << "\n";
    std::cout << "max_iter      : " << max_it  << "\n";
    std::cout << std::string(72, '-') << "\n";
    std::cout << std::left
              << std::setw(6) << "seed"
              << std::setw(12) << "init_Z"
              << std::setw(12) << "final_Z"
              << std::setw(10) << "delta"
              << std::setw(10) << "iters"
              << std::setw(10) << "wall_s"
              << std::setw(8)  << "feas"
              << "\n";
    std::cout << std::string(72, '-') << "\n";

    std::vector<double> finals, inits, walls;
    int feasible_count = 0;
    int infeasible_count = 0;

    for (int s = 1; s <= n_seeds; ++s) {
        Solver::Params pp;
        pp.n_ants            = n_ants;
        pp.max_iter          = max_it;
        pp.stagnation_limit  = std::max(20, max_it);
        pp.time_budget_s     = 120.0;
        pp.seed              = static_cast<uint64_t>(s);
        pp.verbose           = false;
        Solver solver(P, pp);
        Solution sol = solver.run();
        const auto& st = solver.stats();
        const bool feas = full_coverage(sol, P) && route_feasible(sol);
        if (feas) ++feasible_count; else ++infeasible_count;

        std::cout << std::left
                  << std::setw(6)  << s
                  << std::setw(12) << std::fixed << std::setprecision(2) << st.initial_best_objective
                  << std::setw(12) << st.best_objective
                  << std::setw(10) << (st.initial_best_objective - st.best_objective)
                  << std::setw(10) << st.iterations_run
                  << std::setw(10) << std::setprecision(2) << st.wall_clock_s
                  << std::setw(8)  << (feas ? "yes" : "NO")
                  << "\n";
        finals.push_back(st.best_objective);
        inits .push_back(st.initial_best_objective);
        walls .push_back(st.wall_clock_s);
    }

    auto print_agg = [](const std::string& label, const AggStats& a) {
        std::cout << "  " << std::left << std::setw(14) << label
                  << "mean=" << std::fixed << std::setprecision(2) << a.mean
                  << "  std=" << a.stddev
                  << "  min=" << a.min
                  << "  max=" << a.max
                  << "\n";
    };

    std::cout << std::string(72, '-') << "\n";
    std::cout << "Aggregate (n=" << n_seeds << "):\n";
    print_agg("init Z",    aggregate(inits));
    print_agg("final Z",   aggregate(finals));
    print_agg("wall (s)",  aggregate(walls));
    std::cout << "  feasible runs : " << feasible_count
              << " / " << n_seeds << "\n";
    if (infeasible_count > 0)
        std::cout << "  WARNING: " << infeasible_count
                  << " runs returned an infeasible best!\n";
    std::cout << std::resetiosflags(std::ios::fixed);

    return (infeasible_count == 0) ? 0 : 3;
}
