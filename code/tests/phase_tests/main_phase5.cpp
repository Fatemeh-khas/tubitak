// =============================================================================
// main_phase5.cpp — ALNS operator tests
// -----------------------------------------------------------------------------
// We start from a Savings-initialized solution on p01.dat, then for every
// destroy operator + every repair operator we:
//   - apply destroy
//   - check that nodes were actually removed
//   - apply repair
//   - check that all removed nodes are back, the solution is feasible, and
//     the objective is finite
//
// We also run a long round-trip loop (50 iterations) with random combinations
// to stress-test feasibility preservation.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Operators.h"
#include "acoalns/Problem.h"
#include "acoalns/SavingsInitializer.h"
#include "acoalns/Solution.h"
#include "acoalns/Util.h"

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

std::set<int> served_nodes_in(const Solution& sol) {
    std::set<int> s;
    for (const auto& r : sol.pickup_routes())
        for (int n : r.nodes()) s.insert(n);
    for (const auto& r : sol.delivery_routes())
        for (int n : r.nodes()) s.insert(n);
    return s;
}

bool full_coverage(const Solution& sol, const Problem& P) {
    auto served = served_nodes_in(sol);
    for (int i = 1; i < P.n_nodes(); ++i) if (!served.count(i)) return false;
    return true;
}

bool all_routes_feasible(const Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// One destroy/repair round-trip on a fresh init
// ---------------------------------------------------------------------------
static void test_round_trip(const Problem& P,
                            const std::string& d_name, DestroyOperator& dop,
                            const std::string& r_name, RepairOperator& rop,
                            uint64_t seed) {
    Util rng(seed);
    SavingsInitializer init(P);
    Solution sol = init.build(rng);
    UniformPheromone uphi;
    const int n_before = static_cast<int>(served_nodes_in(sol).size());

    auto removed = dop.apply(sol, rng);
    sol.sync_cross_dock();
    const int n_after_destroy = static_cast<int>(served_nodes_in(sol).size());
    const std::string label = d_name + " -> " + r_name + " (seed=" + std::to_string(seed) + ")";
    check(n_after_destroy == n_before - static_cast<int>(removed.size()),
          label + ": destroy node count consistent");

    bool ok = rop.apply(sol, removed, uphi, rng);
    sol.sync_cross_dock();
    sol.recompute_feasibility();
    sol.compute_objective();
    if (!ok) {
        // Repair failed -- this is allowed but the solution is partial
        std::cout << "  [info] " << label << ": repair returned false (partial solution allowed)\n";
        return;
    }
    check(full_coverage(sol, P),       label + ": all nodes re-inserted");
    check(all_routes_feasible(sol),    label + ": every route feasible after repair");
    check(sol.objective_value() > 0,   label + ": objective positive");
}

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";

    Problem P = Problem::load(path);
    Util rng_main(/*seed=*/123);

    // -----------------------------------------------------------------------
    // Single-operator smoke tests
    // -----------------------------------------------------------------------
    std::cout << "==> Destroy operator smoke tests\n";
    {
        SavingsInitializer init(P);
        Solution s = init.build(rng_main);
        const int n_before = static_cast<int>(served_nodes_in(s).size());

        RandomRemoval rr({/*num_remove=*/3});
        auto rem = rr.apply(s, rng_main);
        check(rem.size() == 3,                "randomRemoval removed 3");
        check(static_cast<int>(served_nodes_in(s).size()) == n_before - 3,
              "randomRemoval coverage shrank by 3");
    }
    {
        SavingsInitializer init(P);
        Solution s = init.build(rng_main);
        RandomWorstRemoval rw({/*num_remove=*/2, /*eta=*/3.0});
        auto rem = rw.apply(s, rng_main);
        check(rem.size() <= 2,    "randomWorstRemoval removed up to 2");
    }
    {
        SavingsInitializer init(P);
        Solution s = init.build(rng_main);
        RandomRelatedRemoval rrr({/*related_k=*/2, /*n_iterations=*/1});
        auto rem = rrr.apply(s, rng_main);
        check(rem.size() == 2,    "randomRelatedRemoval removed related_k=2");
    }
    {
        SavingsInitializer init(P);
        Solution s = init.build(rng_main);
        RouteDestruction rd;
        auto rem = rd.apply(s, rng_main);
        check(rem.size() >= 1,    "routeDestruction removed >= 1 node");
        // The targeted route should now be empty
        bool any_empty = false;
        for (const auto& r : s.pickup_routes())   if (r.empty()) { any_empty = true; break; }
        for (const auto& r : s.delivery_routes()) if (r.empty()) { any_empty = true; break; }
        check(any_empty,          "routeDestruction left at least one empty route");
    }
    {
        SavingsInitializer init(P);
        Solution s = init.build(rng_main);
        RandomSequentialRemoval rs({/*max_seq_length=*/3});
        auto rem = rs.apply(s, rng_main);
        check(rem.size() >= 1 && rem.size() <= 3,
              "randomSequentialRemoval: in [1, max_seq]");
    }

    // -----------------------------------------------------------------------
    // Repair operator smoke tests (use simple destroy then repair)
    // -----------------------------------------------------------------------
    std::cout << "\n==> Round-trip: every destroy x every repair\n";
    auto d_suite = default_destroy_suite();
    auto r_suite = default_repair_suite();
    check(d_suite.size() == 5, "5 destroy operators");
    check(r_suite.size() == 3, "3 repair operators");

    uint64_t seed = 1;
    for (auto& d : d_suite) {
        for (auto& r : r_suite) {
            test_round_trip(P, d->name(), *d, r->name(), *r, seed++);
        }
    }

    // -----------------------------------------------------------------------
    // Stress test: 50 random destroy/repair cycles, no feasibility regressions
    // -----------------------------------------------------------------------
    std::cout << "\n==> Stress: 50 random ALNS cycles\n";
    Util rng_stress(/*seed=*/7777);
    SavingsInitializer init(P);
    Solution sol = init.build(rng_stress);
    UniformPheromone uphi;

    int feasible_after = 0;
    int repair_failures = 0;
    for (int it = 0; it < 50; ++it) {
        // Snapshot in case we have to roll back.
        Solution snapshot = sol;

        const int di = rng_stress.uniform_int(0, static_cast<int>(d_suite.size()) - 1);
        const int ri = rng_stress.uniform_int(0, static_cast<int>(r_suite.size()) - 1);

        auto removed = d_suite[di]->apply(sol, rng_stress);
        sol.sync_cross_dock();
        bool ok = r_suite[ri]->apply(sol, removed, uphi, rng_stress);
        sol.sync_cross_dock();
        sol.recompute_feasibility();
        sol.compute_objective();
        if (!ok || !full_coverage(sol, P) || !all_routes_feasible(sol)) {
            sol = snapshot;
            ++repair_failures;
        } else {
            ++feasible_after;
        }
    }
    check(feasible_after > 0,
          "at least some random ALNS cycles produced a feasible offspring");
    std::cout << "  feasible / failed-and-rolled-back: "
              << feasible_after << " / " << repair_failures << "\n";

    // Final solution is still feasible
    check(full_coverage(sol, P),    "stress: final solution covers all nodes");
    check(all_routes_feasible(sol), "stress: final solution route-feasible");

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
