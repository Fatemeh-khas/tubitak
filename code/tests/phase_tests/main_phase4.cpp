// =============================================================================
// main_phase4.cpp — Savings-based initialization tests
// -----------------------------------------------------------------------------
// Builds an initial solution on p01.dat and checks:
//   - every node is placed exactly once
//   - every used route is feasible (TW + EP-FFD)
//   - cross-dock sync is honoured
//   - the savings step actually reduces the route count when beneficial
//   - the objective is finite and consistent with the route caches
// =============================================================================
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/SavingsInitializer.h"
#include "acoalns/Solution.h"
#include "acoalns/LoadingValidator.h"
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
bool near(double a, double b, double eps = 1e-6) {
    return std::fabs(a - b) <= eps;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";

    Problem P = Problem::load(path);
    Util rng(/*seed=*/42);
    SavingsInitializer init(P);

    Solution sol;
    try {
        sol = init.build(rng);
    } catch (const std::exception& e) {
        std::cerr << "FATAL: SavingsInitializer threw: " << e.what() << "\n";
        return 1;
    }

    std::cout << "==> Solution\n";
    sol.print(std::cout);

    // -----------------------------------------------------------------------
    // Coverage: every pickup / delivery node visited exactly once
    // -----------------------------------------------------------------------
    std::cout << "\n==> Coverage\n";
    std::vector<int> visit_count(P.n_nodes(), 0);
    for (const auto& r : sol.pickup_routes())
        for (int n : r.nodes()) ++visit_count[n];
    bool all_pickups_once = true;
    for (int i = 1; i <= P.n_pickup(); ++i)
        if (visit_count[i] != 1) all_pickups_once = false;
    check(all_pickups_once, "every pickup node visited exactly once");

    std::vector<int> dvisit(P.n_nodes(), 0);
    for (const auto& r : sol.delivery_routes())
        for (int n : r.nodes()) ++dvisit[n];
    bool all_deliveries_once = true;
    for (int i = 1 + P.n_pickup(); i < P.n_nodes(); ++i)
        if (dvisit[i] != 1) all_deliveries_once = false;
    check(all_deliveries_once, "every delivery node visited exactly once");

    // -----------------------------------------------------------------------
    // Per-route feasibility
    // -----------------------------------------------------------------------
    std::cout << "\n==> Per-route feasibility\n";
    LoadingValidator lv(P);
    bool all_routes_feasible = true;
    for (const auto& r : sol.pickup_routes()) {
        if (r.empty()) continue;
        if (!r.is_feasible()) all_routes_feasible = false;
        if (!lv.validate(r).feasible) all_routes_feasible = false;
    }
    for (const auto& r : sol.delivery_routes()) {
        if (r.empty()) continue;
        if (!r.is_feasible()) all_routes_feasible = false;
        if (!lv.validate(r).feasible) all_routes_feasible = false;
    }
    check(all_routes_feasible,
          "every used route satisfies TW + EP-FFD");

    // -----------------------------------------------------------------------
    // Vehicle uniqueness: no vehicle id appears twice
    // -----------------------------------------------------------------------
    std::cout << "\n==> Vehicle uniqueness\n";
    std::set<int> ids;
    bool all_unique = true;
    for (const auto& r : sol.pickup_routes())
        if (!r.empty()) {
            if (!ids.insert(r.vehicle_id()).second) all_unique = false;
        }
    for (const auto& r : sol.delivery_routes())
        if (!r.empty()) {
            if (!ids.insert(r.vehicle_id()).second) all_unique = false;
        }
    check(all_unique,
          "every used vehicle id appears at most once");

    // -----------------------------------------------------------------------
    // Fleet limits: # used pickup vehicles <= # available, same for delivery
    // -----------------------------------------------------------------------
    int n_p_used = 0, n_d_used = 0;
    int n_p_avail = 0, n_d_avail = 0;
    for (const auto& v : P.fleet()) {
        if (v.stage == Stage::Pickup)   ++n_p_avail;
        else                            ++n_d_avail;
    }
    for (const auto& r : sol.pickup_routes())   if (!r.empty()) ++n_p_used;
    for (const auto& r : sol.delivery_routes()) if (!r.empty()) ++n_d_used;
    std::cout << "  pickup used   : " << n_p_used << " / " << n_p_avail << "\n";
    std::cout << "  delivery used : " << n_d_used << " / " << n_d_avail << "\n";
    check(n_p_used <= n_p_avail,    "pickup fleet limit respected");
    check(n_d_used <= n_d_avail,    "delivery fleet limit respected");

    // -----------------------------------------------------------------------
    // Cross-dock sync correctness: every used delivery route's t_start equals
    // max over feeders of pickup arrival, plus tau.
    // -----------------------------------------------------------------------
    std::cout << "\n==> Cross-dock sync\n";
    bool sync_ok = true;
    for (const auto& dr : sol.delivery_routes()) {
        if (dr.empty()) continue;
        double max_arr = 0.0;
        std::set<int> needed_p;
        for (int dn : dr.nodes())
            for (int p : P.pickups_serving_delivery(dn)) needed_p.insert(p);
        for (size_t pi = 0; pi < sol.pickup_routes().size(); ++pi) {
            const auto& pr = sol.pickup_routes()[pi];
            for (int p : needed_p) {
                bool covers = false;
                for (int n : pr.nodes()) if (n == p) { covers = true; break; }
                if (covers) {
                    max_arr = std::max(max_arr, pr.arrival_at_depot());
                    break;
                }
            }
        }
        const double expected = max_arr + P.tau();
        if (!near(dr.t_start(), expected, 1e-6)) sync_ok = false;
    }
    check(sync_ok, "delivery t_start = max(feeder arrivals) + tau");

    // -----------------------------------------------------------------------
    // Objective consistency: recomputing should give the same number
    // -----------------------------------------------------------------------
    std::cout << "\n==> Objective consistency\n";
    const double Z1 = sol.objective_value();
    const double Z2 = sol.compute_objective();
    check(near(Z1, Z2),  "objective_value() stable across recompute");
    check(Z2 > 0,        "objective is positive");
    std::cout << "  Z = " << Z2 << "\n";

    // -----------------------------------------------------------------------
    // Manual check: with 4 pickup nodes and only 3 pickup vehicles, savings
    // MUST consolidate — n_p_used should be at most 3.
    // -----------------------------------------------------------------------
    check(n_p_used <= 3, "p01: pickup consolidated into <= 3 routes");
    check(n_d_used <= 3, "p01: delivery consolidated into <= 3 routes");

    // -----------------------------------------------------------------------
    // Solution-level feasibility
    // -----------------------------------------------------------------------
    sol.recompute_feasibility();
    check(sol.is_feasible(), "Solution::is_feasible reports true");

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
