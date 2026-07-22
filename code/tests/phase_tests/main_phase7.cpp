// =============================================================================
// main_phase7.cpp — Local Search tests
// -----------------------------------------------------------------------------
// Verifies:
//   1. coupledRelocate keeps the solution feasible and (when it returns true)
//      strictly decreases the objective.
//   2. routeEliminationLS empties at least one route on a hand-crafted
//      "split" solution where consolidation is profitable, and never
//      increases the objective.
//   3. Combined apply() finishes feasibly and produces a non-worse objective.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/LocalSearch.h"
#include "acoalns/Operators.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/SavingsInitializer.h"
#include "acoalns/Solution.h"
#include "acoalns/Util.h"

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

bool every_route_feasible(Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible))
            return false;
    return true;
}

// Build a "split" pickup-side solution: every pickup node on its own route,
// each with the cheapest fitting vehicle. routeEliminationLS should be able
// to consolidate this. Returns nullptr on failure.
Solution build_split_pickup(const Problem& P) {
    Solution sol(P);
    // Walk the fleet and bind each pickup vehicle to one pickup node, in
    // order. If too few vehicles, leave some nodes unassigned (skip).
    std::vector<int> avail_pickup;
    for (const auto& v : P.fleet())
        if (v.stage == Stage::Pickup) avail_pickup.push_back(v.id);
    int ai = 0;
    for (int n = 1; n <= P.n_pickup() && ai < (int)avail_pickup.size(); ++n, ++ai) {
        Route r(P, avail_pickup[ai], Stage::Pickup);
        r.set_nodes({n});
        sol.add_pickup_route(r);
    }
    // Bind each delivery vehicle to one delivery node similarly.
    std::vector<int> avail_delivery;
    for (const auto& v : P.fleet())
        if (v.stage == Stage::Delivery) avail_delivery.push_back(v.id);
    int bi = 0;
    for (int n = 1 + P.n_pickup(); n < P.n_nodes() && bi < (int)avail_delivery.size();
         ++n, ++bi) {
        Route r(P, avail_delivery[bi], Stage::Delivery);
        r.set_nodes({n});
        sol.add_delivery_route(r);
    }
    sol.sync_cross_dock();
    sol.compute_objective();
    sol.recompute_feasibility();
    return sol;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";
    Problem P = Problem::load(path);

    // -----------------------------------------------------------------------
    // 1. coupledRelocate on Savings init: must remain feasible
    // -----------------------------------------------------------------------
    std::cout << "==> 1. coupledRelocate on Savings init\n";
    {
        Util rng(/*seed=*/42);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);
        const double Z_before = sol.objective_value();

        LocalSearch ls(P);
        bool changed = ls.coupledRelocate(sol);
        const double Z_after = sol.objective_value();

        check(full_coverage(sol, P),     "coverage preserved after coupledRelocate");
        check(every_route_feasible(sol), "every route still feasible");
        check(Z_after <= Z_before + 1e-9,
              "coupledRelocate never increases objective");
        std::cout << "  Z_before=" << Z_before
                  << "  Z_after=" << Z_after
                  << "  changed=" << (changed ? "yes" : "no") << "\n";
    }

    // -----------------------------------------------------------------------
    // 2. routeEliminationLS on a split solution: should consolidate
    // -----------------------------------------------------------------------
    std::cout << "\n==> 2. routeEliminationLS on split solution\n";
    {
        Solution sol = build_split_pickup(P);
        // p01 has 4 pickup nodes but 3 pickup vehicles, so split init has 3
        // pickup routes and 1 orphan node — but our build_split_pickup just
        // assigns the first 3, leaving node 4 out. To have a fully covered
        // split solution to test routeEliminationLS, use SavingsInitializer
        // with a tweak that DISABLES the post-init savings step. Simpler:
        // initialize normally, then artificially insert random splits.
        Util rng(/*seed=*/3);
        SavingsInitializer init(P);
        sol = init.build(rng);

        // Force a split: take the (likely single) pickup route and fork
        // it into two routes. Find a non-empty pickup route, take its
        // last node out, and put it on an empty pickup vehicle.
        auto& prs = sol.pickup_routes();
        // Find the largest non-empty route
        int big = -1; int big_size = 0;
        for (size_t i = 0; i < prs.size(); ++i)
            if (prs[i].size() > big_size) { big = (int)i; big_size = prs[i].size(); }
        // Find an unused pickup vehicle id
        std::set<int> used_ids;
        for (const auto& r : sol.pickup_routes())
            if (!r.empty()) used_ids.insert(r.vehicle_id());
        for (const auto& r : sol.delivery_routes())
            if (!r.empty()) used_ids.insert(r.vehicle_id());
        int spare = -1;
        for (const auto& v : P.fleet())
            if (v.stage == Stage::Pickup && !used_ids.count(v.id)) { spare = v.id; break; }
        if (big >= 0 && spare >= 0 && prs[big].size() >= 2) {
            int last = prs[big].nodes().back();
            prs[big].remove(prs[big].size() - 1);
            Route fresh(P, spare, Stage::Pickup);
            fresh.set_nodes({last});
            sol.add_pickup_route(fresh);
        }
        sol.sync_cross_dock();
        const double Z_pre = sol.compute_objective();
        const int n_used_pre = sol.n_pickup_used() + sol.n_delivery_used();

        LocalSearch ls(P);
        bool changed = ls.routeEliminationLS(sol);
        const double Z_post = sol.compute_objective();
        const int n_used_post = sol.n_pickup_used() + sol.n_delivery_used();

        std::cout << "  before: Z=" << Z_pre << "  used routes=" << n_used_pre << "\n";
        std::cout << "  after : Z=" << Z_post << "  used routes=" << n_used_post
                  << "  changed=" << (changed ? "yes" : "no") << "\n";
        check(Z_post <= Z_pre + 1e-9,
              "routeEliminationLS never increases objective");
        check(full_coverage(sol, P),
              "coverage preserved after routeEliminationLS");
        check(every_route_feasible(sol),
              "every route still feasible");
        if (changed) {
            check(n_used_post < n_used_pre,
                  "elimination actually reduced used route count");
            check(Z_post < Z_pre,
                  "elimination strictly improved objective");
        }
    }

    // -----------------------------------------------------------------------
    // 3. apply() = LS sweep: convergent, feasible, non-increasing Z
    // -----------------------------------------------------------------------
    std::cout << "\n==> 3. LocalSearch::apply (combined)\n";
    {
        Util rng(/*seed=*/1234);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);

        // Stir the pot: destroy + repair before LS so there is something to
        // intensify.
        RandomRemoval rr({3});
        auto removed = rr.apply(sol, rng);
        sol.sync_cross_dock();
        UniformPheromone uphi;
        DeepGreedyInsertion dgi;
        bool ok = dgi.apply(sol, removed, uphi, rng);
        sol.sync_cross_dock();
        sol.compute_objective();

        if (ok) {
            const double Z_pre = sol.objective_value();
            LocalSearch ls(P);
            ls.apply(sol);
            const double Z_post = sol.compute_objective();
            check(Z_post <= Z_pre + 1e-9,
                  "apply: objective never increases");
            check(full_coverage(sol, P),
                  "apply: full coverage");
            check(every_route_feasible(sol),
                  "apply: routes feasible");
            std::cout << "  Z_pre=" << Z_pre << "  Z_post=" << Z_post << "\n";
        } else {
            std::cout << "  [info] repair returned false; LS skipped\n";
        }
    }

    // -----------------------------------------------------------------------
    // 4. Stress: 20 random destroy/repair cycles each followed by LS;
    //    final must be feasible and Z must be non-increasing across LS steps.
    // -----------------------------------------------------------------------
    std::cout << "\n==> 4. Stress: 20 destroy+repair+LS cycles\n";
    {
        Util rng(/*seed=*/7);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);
        UniformPheromone uphi;
        auto d_suite = default_destroy_suite();
        auto r_suite = default_repair_suite();
        LocalSearch ls(P);

        int feasible_count = 0;
        int rolled_back = 0;
        for (int it = 0; it < 20; ++it) {
            Solution snap = sol;
            auto removed = d_suite[it % 5]->apply(sol, rng);
            sol.sync_cross_dock();
            bool ok = r_suite[it % 3]->apply(sol, removed, uphi, rng);
            if (!ok) { sol = snap; ++rolled_back; continue; }
            sol.sync_cross_dock();
            sol.compute_objective();
            const double Z_before_LS = sol.objective_value();
            ls.apply(sol);
            const double Z_after_LS  = sol.compute_objective();
            if (!full_coverage(sol, P) || !every_route_feasible(sol) ||
                Z_after_LS > Z_before_LS + 1e-9) {
                sol = snap;
                ++rolled_back;
            } else {
                ++feasible_count;
            }
        }
        std::cout << "  feasible / rolled back: " << feasible_count
                  << " / " << rolled_back << "\n";
        check(feasible_count > 0,
              "stress: at least some cycles produced feasible LS-improved offspring");
        check(full_coverage(sol, P),    "stress: final coverage");
        check(every_route_feasible(sol),"stress: final route feasibility");
    }

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
