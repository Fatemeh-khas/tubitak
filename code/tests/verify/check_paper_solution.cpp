// =============================================================================
// check_paper_solution.cpp — Take the paper's optimal Z*=1293 solution from
// Cebeci & Samanlioglu (2024), construct it manually in our model, and check
// each feasibility dimension separately:
//
//   1. Routing       — every node visited exactly once
//   2. Time Windows  — every arrival within [a_i, b_i]
//   3. Stage limits  — pickup ≤ 120, delivery ≤ 240
//   4. Cross-dock    — delivery t_start ≥ max(feeder arrivals) + tau
//   5. 3D Loading    — EP-FFD passes for every used route
//   6. Cost          — recomputed cost matches paper's 1293
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Solution.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <vector>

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
}

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    std::cout << "============================================================\n";
    std::cout << "  Checking paper Z* = 1293 solution against our algorithm\n";
    std::cout << "============================================================\n";

    // -----------------------------------------------------------------------
    // PAPER'S OPTIMAL ROUTES (from Tables 10, 11)
    // Pickup nodes:    A=1, B=2, C=3, D=4, E=5, F=6
    // Delivery nodes:  A'=7, B'=8, C'=9, D'=10, E'=11, F'=12
    //
    // Vehicle assignment (paper Table 14 — implied vehicle types):
    //   - Pickup 1, 2 are type-1 (large)
    //   - Pickup 3, 4 are type-2 (small)
    //   Verify: Tablo 6 says Lp1=370 (large), Lp3=217 (small). All 4 pickup
    //   vehicles in use. Our fleet has 4 pickup: ids 0,1=type1, 2,3=type2.
    //   Paper V1 (route C-E) — by Table 14 has 4+1+2 = 7 boxes — type-1 large
    //   Paper V2 (route A-F) — has 5+2 = 7 boxes — type-1 large
    //   Paper V3 (route B)   — 3 boxes type-2 — small
    //   Paper V4 (route D)   — 1 box type-2 — small
    //
    // Pickup t_start = 0 for all.
    // Delivery t_start (from paper Table 11):
    //   V2: 115, V3: 98, V4: 98
    // -----------------------------------------------------------------------

    Solution sol(P);

    // ---- Pickup routes ------------------------------------------------------
    // P_V1: vehicle 0 (type-1, large), C(3) → E(5)
    Route p1(P, 0, Stage::Pickup);
    p1.set_t_start(0.0);
    p1.set_nodes({3, 5});
    sol.add_pickup_route(p1);

    // P_V2: vehicle 1 (type-1, large), A(1) → F(6)
    Route p2(P, 1, Stage::Pickup);
    p2.set_t_start(0.0);
    p2.set_nodes({1, 6});
    sol.add_pickup_route(p2);

    // P_V3: vehicle 2 (type-2, small), B(2)
    Route p3(P, 2, Stage::Pickup);
    p3.set_t_start(0.0);
    p3.set_nodes({2});
    sol.add_pickup_route(p3);

    // P_V4: vehicle 3 (type-2, small), D(4)
    Route p4(P, 3, Stage::Pickup);
    p4.set_t_start(0.0);
    p4.set_nodes({4});
    sol.add_pickup_route(p4);

    // ---- Delivery routes ----------------------------------------------------
    // We use the paper's exact t_start values. Vehicle types: paper's Table 14
    // shows V2 carries 8 boxes (large), V3 carries 5 (small), V4 carries 5
    // (small). Our delivery fleet: ids 4,5=type1, 6,7=type2. So:
    //   D_V2 = vehicle 4 (type-1)
    //   D_V3 = vehicle 6 (type-2)
    //   D_V4 = vehicle 7 (type-2)

    // D_V2: t_start=115, X→C'(9)→B'(8)→X
    Route d2(P, 4, Stage::Delivery);
    d2.set_t_start(115.0);
    d2.set_nodes({9, 8});
    sol.add_delivery_route(d2);

    // D_V3: t_start=98, X→F'(12)→E'(11)→X
    Route d3(P, 6, Stage::Delivery);
    d3.set_t_start(98.0);
    d3.set_nodes({12, 11});
    sol.add_delivery_route(d3);

    // D_V4: t_start=98, X→D'(10)→A'(7)→X
    Route d4(P, 7, Stage::Delivery);
    d4.set_t_start(98.0);
    d4.set_nodes({10, 7});
    sol.add_delivery_route(d4);

    // -----------------------------------------------------------------------
    // 1. ROUTING — every node visited exactly once
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 1 — ROUTING (coverage)\n";
    {
        std::vector<int> pickup_count(P.n_nodes(), 0);
        std::vector<int> deliv_count (P.n_nodes(), 0);
        for (const auto& r : sol.pickup_routes())
            for (int n : r.nodes()) ++pickup_count[n];
        for (const auto& r : sol.delivery_routes())
            for (int n : r.nodes()) ++deliv_count[n];

        bool all_pickup_once = true;
        for (int i = 1; i <= P.n_pickup(); ++i)
            if (pickup_count[i] != 1) all_pickup_once = false;
        check(all_pickup_once, "every pickup node visited exactly once");

        bool all_delivery_once = true;
        for (int i = 1+P.n_pickup(); i < P.n_nodes(); ++i)
            if (deliv_count[i] != 1) all_delivery_once = false;
        check(all_delivery_once, "every delivery node visited exactly once");
    }

    // -----------------------------------------------------------------------
    // 2. TIME WINDOWS — for each route, simulate forward and compare arrivals
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 2 — TIME WINDOWS (every arrival in [a_i, b_i])\n";
    auto check_route_tw = [&](const Route& r, const std::string& label) {
        if (r.empty()) return true;
        bool ok = r.is_time_feasible();
        std::cout << "    " << label << " ";
        if (ok) std::cout << " [ok]";
        else    std::cout << " [FAIL: reason=" << static_cast<int>(r.last_reason()) << "]";
        // Print arrivals
        std::cout << " arrivals=[";
        for (size_t i = 0; i < r.arrival().size(); ++i) {
            std::cout << std::fixed << std::setprecision(1) << r.arrival()[i];
            if (i + 1 < r.arrival().size()) std::cout << ", ";
        }
        std::cout << "]\n";
        return ok;
    };
    bool tw_ok = true;
    tw_ok &= check_route_tw(sol.pickup_routes()[0], "P_V1 (C,E)  ");
    tw_ok &= check_route_tw(sol.pickup_routes()[1], "P_V2 (A,F)  ");
    tw_ok &= check_route_tw(sol.pickup_routes()[2], "P_V3 (B)    ");
    tw_ok &= check_route_tw(sol.pickup_routes()[3], "P_V4 (D)    ");
    tw_ok &= check_route_tw(sol.delivery_routes()[0], "D_V2 (C',B')");
    tw_ok &= check_route_tw(sol.delivery_routes()[1], "D_V3 (F',E')");
    tw_ok &= check_route_tw(sol.delivery_routes()[2], "D_V4 (D',A')");
    check(tw_ok, "all routes pass time-window check");

    // -----------------------------------------------------------------------
    // 3. STAGE TIME LIMITS
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 3 — STAGE TIME LIMITS\n";
    bool pickup_in_limit = true;
    for (const auto& r : sol.pickup_routes()) {
        if (r.empty()) continue;
        const double dur = r.total_time();
        std::cout << "    pickup duration: " << std::fixed << std::setprecision(1)
                  << dur << " ≤ " << P.T_pickup_max();
        if (dur > P.T_pickup_max() + 1e-6) {
            pickup_in_limit = false;
            std::cout << " [FAIL]\n";
        } else {
            std::cout << " [ok]\n";
        }
    }
    check(pickup_in_limit, "all pickup routes within T_pickup_max=120");

    bool delivery_in_limit = true;
    for (const auto& r : sol.delivery_routes()) {
        if (r.empty()) continue;
        const double dur = r.total_time();
        std::cout << "    delivery duration: " << std::fixed << std::setprecision(1)
                  << dur << " ≤ " << P.T_delivery_max();
        if (dur > P.T_delivery_max() + 1e-6) {
            delivery_in_limit = false;
            std::cout << " [FAIL]\n";
        } else {
            std::cout << " [ok]\n";
        }
    }
    check(delivery_in_limit, "all delivery routes within T_delivery_max=240");

    // -----------------------------------------------------------------------
    // 4. CROSS-DOCK SYNC — delivery t_start ≥ max(feeder arrivals) + tau
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 4 — CROSS-DOCK SYNC (t_start ≥ max feeder + τ)\n";
    auto feeders = sol.compute_feeders();
    bool sync_ok = true;
    for (size_t d = 0; d < sol.delivery_routes().size(); ++d) {
        const auto& dr = sol.delivery_routes()[d];
        if (dr.empty()) continue;
        double max_arr = 0.0;
        for (int f : feeders[d])
            max_arr = std::max(max_arr, sol.pickup_routes()[f].arrival_at_depot());
        const double required = max_arr + P.tau();
        const std::string lbl = std::string("D_V") + std::to_string(d == 0 ? 2 : (d == 1 ? 3 : 4));
        std::cout << "    " << lbl << ": t_start=" << dr.t_start()
                  << ", max(feeder arr)=" << max_arr
                  << ", required (+ τ=10) = " << required;
        if (dr.t_start() + 1e-6 < required) {
            std::cout << " [FAIL — paper's t_start violates our cross-dock model]\n";
            sync_ok = false;
        } else {
            std::cout << " [ok]\n";
        }
    }
    check(sync_ok, "all delivery routes respect cross-dock sync");

    // -----------------------------------------------------------------------
    // 5. 3D LOADING (EP-FFD)
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 5 — 3D LOADING (EP-FFD validation)\n";
    LoadingValidator lv(P);
    auto check_loading = [&](const Route& r, const std::string& label) {
        if (r.empty()) return true;
        auto plan = lv.validate(r);
        std::cout << "    " << label << "  items=" << plan.n_attempted
                  << "  placed=" << plan.n_placed
                  << "  feasible=" << (plan.feasible ? "yes" : "NO");
        if (!plan.feasible) std::cout << " [reason: " << plan.fail_reason << "]";
        std::cout << "\n";
        return plan.feasible;
    };
    bool load_ok = true;
    load_ok &= check_loading(sol.pickup_routes()[0],   "P_V1 (C,E)   ");
    load_ok &= check_loading(sol.pickup_routes()[1],   "P_V2 (A,F)   ");
    load_ok &= check_loading(sol.pickup_routes()[2],   "P_V3 (B)     ");
    load_ok &= check_loading(sol.pickup_routes()[3],   "P_V4 (D)     ");
    load_ok &= check_loading(sol.delivery_routes()[0], "D_V2 (C',B')");
    load_ok &= check_loading(sol.delivery_routes()[1], "D_V3 (F',E')");
    load_ok &= check_loading(sol.delivery_routes()[2], "D_V4 (D',A')");
    check(load_ok, "all routes pass EP-FFD 3D loading");

    // -----------------------------------------------------------------------
    // 6. COST RECOMPUTE
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 6 — COST RECOMPUTE\n";
    const double Z = sol.compute_objective();
    std::cout << "    Our recomputed Z = " << Z << "\n";
    std::cout << "    Paper Z*         = 1293\n";
    check(near(Z, 1293.0, 1.0), "recomputed cost matches paper Z*=1293");

    // Decompose
    double pf = 0, pv = 0, df = 0, dv = 0;
    for (const auto& r : sol.pickup_routes()) {
        if (r.empty()) continue;
        const auto& vt = P.vehicle_types()[P.fleet()[r.vehicle_id()].type_id];
        pf += vt.f_cost; pv += vt.v_cost * r.total_distance();
    }
    for (const auto& r : sol.delivery_routes()) {
        if (r.empty()) continue;
        const auto& vt = P.vehicle_types()[P.fleet()[r.vehicle_id()].type_id];
        df += vt.f_cost; dv += vt.v_cost * r.total_distance();
    }
    std::cout << "    pickup   fixed=" << pf << " var=" << pv << " sub=" << pf+pv << "\n";
    std::cout << "    delivery fixed=" << df << " var=" << dv << " sub=" << df+dv << "\n";

    // -----------------------------------------------------------------------
    std::cout << "\n============================================================\n";
    std::cout << "  Summary: " << (checks - failures) << " / " << checks
              << " feasibility checks passed";
    if (failures == 0) std::cout << "  ALL OK — paper's solution is fully feasible.\n";
    else               std::cout << "\n  " << failures
                                 << " checks failed — see above.\n";
    std::cout << "============================================================\n";
    return failures == 0 ? 0 : 1;
}
