// =============================================================================
// main_phase8.cpp — End-to-end Solver tests
// -----------------------------------------------------------------------------
// Runs the full ACO-ALNS / EP-FFD pipeline on p01.dat with a few different
// configurations and verifies:
//   1. Final solution is fully feasible (coverage + TW + 3D loading)
//   2. Final objective is at most the initial best (non-regression)
//   3. Stats are populated coherently
//   4. Determinism: same seed -> same answer
//   5. Larger n_ants doesn't worsen the answer (statistical, single seed
//      sanity)
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <cmath>
#include <iostream>
#include <set>
#include <string>

using namespace acoalns;

namespace {
int  failures = 0, checks = 0;
void check(bool ok, const std::string& label) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "  [FAIL] " << label << "\n"; }
    else                   std::cout << "  [ ok ] " << label << "\n";
}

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
}

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";
    Problem P = Problem::load(path);

    // -----------------------------------------------------------------------
    // 1. Default-config short run
    // -----------------------------------------------------------------------
    std::cout << "==> 1. Default-config short run\n";
    {
        Solver::Params pp;
        pp.n_ants            = 5;
        pp.max_iter          = 30;
        pp.stagnation_limit  = 30;
        pp.time_budget_s     = 30.0;
        pp.seed              = 42;
        pp.verbose           = false;
        Solver solver(P, pp);
        Solution best = solver.run();
        const auto& s = solver.stats();
        std::cout << "  initial Z=" << s.initial_best_objective
                  << "  final Z=" << s.best_objective
                  << "  iters=" << s.iterations_run
                  << "  wall=" << s.wall_clock_s << "s\n";
        check(full_coverage(best, P),                "final coverage complete");
        check(route_feasible(best),                  "every route feasible");
        check(s.best_objective <= s.initial_best_objective + 1e-9,
              "Solver never regresses below initial best");
        check(s.iterations_run > 0,                  "ran at least one iteration");
    }

    // -----------------------------------------------------------------------
    // 2. Determinism: same seed -> same final objective
    // -----------------------------------------------------------------------
    std::cout << "\n==> 2. Determinism (same seed)\n";
    {
        Solver::Params pp;
        pp.n_ants = 5; pp.max_iter = 25; pp.seed = 7777; pp.time_budget_s = 30.0;
        Solver s1(P, pp); auto sol1 = s1.run();
        Solver s2(P, pp); auto sol2 = s2.run();
        check(std::fabs(sol1.objective_value() - sol2.objective_value()) < 1e-9,
              "deterministic seed reproduces objective");
    }

    // -----------------------------------------------------------------------
    // 3. Different seeds give different (but valid) results
    // -----------------------------------------------------------------------
    std::cout << "\n==> 3. Seed diversity\n";
    {
        Solver::Params pp;
        pp.n_ants = 5; pp.max_iter = 25; pp.time_budget_s = 30.0;
        std::vector<double> Zs;
        for (uint64_t s = 1; s <= 4; ++s) {
            pp.seed = s * 13;
            Solver solver(P, pp);
            auto sol = solver.run();
            check(full_coverage(sol, P),    "seed " + std::to_string(s) + ": coverage");
            check(route_feasible(sol),      "seed " + std::to_string(s) + ": feasible");
            Zs.push_back(sol.objective_value());
        }
        std::cout << "  seed-space Z values:";
        for (double z : Zs) std::cout << "  " << z;
        std::cout << "\n";
    }

    // -----------------------------------------------------------------------
    // 4. Stats coherence
    // -----------------------------------------------------------------------
    std::cout << "\n==> 4. Stats coherence\n";
    {
        Solver::Params pp;
        pp.n_ants = 4; pp.max_iter = 20; pp.seed = 99; pp.time_budget_s = 30.0;
        Solver solver(P, pp);
        solver.run();
        const auto& s = solver.stats();
        check(static_cast<int>(s.destroy_calls.size()) == 5,
              "5 destroy operators tracked");
        check(static_cast<int>(s.repair_calls.size()) == 3,
              "3 repair operators tracked");
        int total_destroy_calls = 0;
        for (int c : s.destroy_calls) total_destroy_calls += c;
        check(total_destroy_calls == s.iterations_run * pp.n_ants,
              "total destroy calls == iterations * n_ants");
        // Print breakdown for visual inspection
        solver.print_stats(std::cout);
    }

    // -----------------------------------------------------------------------
    // 5. Longer run gives better-or-equal objective (single seed)
    // -----------------------------------------------------------------------
    std::cout << "\n==> 5. More iterations -> better-or-equal (one seed)\n";
    {
        Solver::Params pp;
        pp.n_ants = 5; pp.seed = 12345; pp.time_budget_s = 30.0;
        pp.max_iter = 5;
        Solver short_run(P, pp);
        const double Z_short = short_run.run().objective_value();
        pp.max_iter = 50;
        Solver long_run(P, pp);
        const double Z_long  = long_run.run().objective_value();
        std::cout << "  Z(5 iters)=" << Z_short
                  << "  Z(50 iters)=" << Z_long << "\n";
        check(Z_long <= Z_short + 1e-9,
              "longer run is no worse (best-of-history is monotone)");
    }

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
