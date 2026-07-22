// =============================================================================
// loading_mode_demo.cpp — compare the EP-FFD loading-search policy modes
// -----------------------------------------------------------------------------
// Runs the full ACO-ALNS solver on one instance under each loading-search
// policy (Off / Static / Dynamic) and prints final Z, feasibility and wall
// time. This is the driver behind the "EP-FFD comprehensiveness" experiments:
//   Off     = always Greedy EP-FFD (baseline, the historical default)
//   Static  = EpBacktrack for routes with <= static_max_items items
//   Dynamic = EpBacktrack only when the instance is small (n_nodes <= gate)
//
// Usage:
//   loading_mode_demo <instance.dat> [max_iter=120] [n_ants=10]
//                     [time_budget_s=30] [ls_prob=0.30] [seed=1]
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <iomanip>
#include <iostream>
#include <set>
#include <string>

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
    LoadingValidator lv(sol.problem());          // greedy check (strict)
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    return true;
}
const char* mode_name(Solver::LoadingSearch::Mode m) {
    using M = Solver::LoadingSearch::Mode;
    switch (m) { case M::Off: return "Off    "; case M::Static: return "Static "; case M::Dynamic: return "Dynamic"; }
    return "?";
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: " << argv[0]
                  << " <instance.dat> [max_iter=120] [n_ants=10]"
                     " [time_budget_s=30] [ls_prob=0.30] [seed=1]\n";
        return 1;
    }
    const std::string path   = argv[1];
    const int    max_iter    = (argc > 2) ? std::atoi(argv[2]) : 120;
    const int    n_ants      = (argc > 3) ? std::atoi(argv[3]) : 10;
    const double time_budget = (argc > 4) ? std::atof(argv[4]) : 30.0;
    const double ls_prob     = (argc > 5) ? std::atof(argv[5]) : 0.30;
    const uint64_t seed      = (argc > 6) ? std::strtoull(argv[6], nullptr, 10) : 1ull;

    Problem P = Problem::load(path);
    std::cout << "Instance: " << path << "  n_nodes=" << P.n_nodes()
              << "  seed=" << seed << "  max_iter=" << max_iter
              << "  n_ants=" << n_ants << "  budget=" << time_budget << "s\n";
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "mode     final_Z     wall_s  feasible\n";

    using M = Solver::LoadingSearch::Mode;
    for (M m : {M::Off, M::Static, M::Dynamic}) {
        Solver::Params pp;
        pp.n_ants        = n_ants;
        pp.max_iter      = max_iter;
        pp.time_budget_s = time_budget;
        pp.ls_prob       = ls_prob;
        pp.seed          = seed;
        pp.loading_search.mode = m;

        Solver solver(P, pp);
        Solution best = solver.run();
        const auto& st = solver.stats();
        const bool feas = full_coverage(best, P) && route_feasible(best);

        std::cout << mode_name(m) << "  "
                  << std::setw(10) << st.best_objective << "  "
                  << std::setw(7) << st.wall_clock_s << "  "
                  << (feas ? "yes" : "NO") << "\n";
    }
    return 0;
}
