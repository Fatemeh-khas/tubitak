// Fast correctness check for the new 1001 repair (R1/R2) + LS (LS1/LS2).
// Runs the full solver on every bundled instance with a couple of seeds and
// asserts: full coverage, time+loading feasibility, and final Z <= init Z.
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <iostream>
#include <set>
#include <string>
#include <vector>

using namespace acoalns;

static int failures = 0, checks = 0;
static void check(bool ok, const std::string& label) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "  [FAIL] " << label << "\n"; }
    else                   std::cout << "  [ ok ] " << label << "\n";
}

static bool full_coverage(const Solution& sol, const Problem& P) {
    std::set<int> served;
    for (const auto& r : sol.pickup_routes())   for (int n : r.nodes()) served.insert(n);
    for (const auto& r : sol.delivery_routes()) for (int n : r.nodes()) served.insert(n);
    for (int i = 1; i < P.n_nodes(); ++i) if (!served.count(i)) return false;
    return true;
}
static bool route_feasible(const Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    return true;
}

int main() {
    const std::vector<std::string> insts = {
        "instances/p01.dat","instances/p02.dat","instances/p03.dat",
        "instances/p04.dat","instances/p05.dat","instances/p06.dat",
        "instances/paper32.dat"
    };
    for (const auto& path : insts) {
        Problem P = Problem::load(path);
        for (uint64_t seed : {1ull, 7ull}) {
            Solver::Params pp;
            pp.n_ants = 6; pp.max_iter = 60; pp.time_budget_s = 4.0; pp.seed = seed;
            Solver s(P, pp);
            Solution best = s.run();
            const auto& st = s.stats();
            const std::string tag = path + " seed=" + std::to_string(seed);
            check(full_coverage(best, P), tag + " coverage");
            check(route_feasible(best),   tag + " feasible");
            check(st.best_objective <= st.initial_best_objective + 1e-6,
                  tag + " final<=init");
        }
    }
    std::cout << "\n" << (checks - failures) << "/" << checks << " checks passed\n";
    return failures == 0 ? 0 : 1;
}
