// =============================================================================
// verify_backtrack_paper.cpp — Re-run check_paper_solution's 3D-loading check
// (the only check that fails with greedy EP-FFD) using the new size-tiered
// EpBacktrack validator. If all 7 routes now pass, the loading is no longer the
// blocker and the paper's Z*=1293 solution is fully reachable by our model.
//
// USAGE: verify_backtrack_paper [instances/paper32.dat] [mode]
//   mode = greedy | backtrack | deep   (default: backtrack)
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Solution.h"

#include <iomanip>
#include <iostream>
#include <string>

using namespace acoalns;

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    const std::string mode = (argc > 2) ? argv[2] : "backtrack";
    Problem P = Problem::load(path);

    // ---- Paper's optimal 7 routes (identical to check_paper_solution.cpp) ----
    Solution sol(P);
    auto mkP = [&](int veh, std::vector<int> nodes) {
        Route r(P, veh, Stage::Pickup); r.set_t_start(0.0); r.set_nodes(nodes);
        sol.add_pickup_route(r);
    };
    mkP(0, {3, 5});   // P_V1 C->E
    mkP(1, {1, 6});   // P_V2 A->F
    mkP(2, {2});      // P_V3 B
    mkP(3, {4});      // P_V4 D
    auto mkD = [&](int veh, double ts, std::vector<int> nodes) {
        Route r(P, veh, Stage::Delivery); r.set_t_start(ts); r.set_nodes(nodes);
        sol.add_delivery_route(r);
    };
    mkD(4, 115.0, {9, 8});   // D_V2 C'->B'
    mkD(6,  98.0, {12, 11}); // D_V3 F'->E'
    mkD(7,  98.0, {10, 7});  // D_V4 D'->A'

    // ---- Configure validator ------------------------------------------------
    LoadingValidator::Params pp;
    pp.max_items_for_deep    = 12;          // size tier: deep search only when N<=12
    pp.max_dfs_nodes         = 5'000'000;
    pp.deep_try_greedy_first = true;        // greedy fast-path, search on reject
    if (mode == "backtrack")   pp.mode = LoadingValidator::SearchMode::EpBacktrack;
    else if (mode == "deep")   pp.mode = LoadingValidator::SearchMode::DeepFreeGrid;
    else                       pp.mode = LoadingValidator::SearchMode::Greedy;
    LoadingValidator lv(P, pp);

    std::cout << "============================================================\n";
    std::cout << "  Paper Z*=1293 loading check  —  validator mode = " << mode << "\n";
    std::cout << "============================================================\n";

    struct Row { const Route* r; const char* label; };
    Row rows[] = {
        {&sol.pickup_routes()[0],   "P_V1 (C,E)  "},
        {&sol.pickup_routes()[1],   "P_V2 (A,F)  "},
        {&sol.pickup_routes()[2],   "P_V3 (B)    "},
        {&sol.pickup_routes()[3],   "P_V4 (D)    "},
        {&sol.delivery_routes()[0], "D_V2 (C',B')"},
        {&sol.delivery_routes()[1], "D_V3 (F',E')"},
        {&sol.delivery_routes()[2], "D_V4 (D',A')"},
    };

    int ok_count = 0, n = 0;
    for (auto& row : rows) {
        if (row.r->empty()) continue;
        ++n;
        auto plan = lv.validate(*row.r);
        std::cout << "  " << row.label
                  << "  items=" << plan.n_attempted
                  << "  placed=" << plan.n_placed
                  << "  feasible=" << (plan.feasible ? "yes" : "NO ")
                  << "  dfs_nodes=" << plan.dfs_nodes
                  << (plan.dfs_budget_hit ? " [BUDGET HIT]" : "");
        if (!plan.feasible) std::cout << "  [" << plan.fail_reason << "]";
        std::cout << "\n";
        if (plan.feasible) ++ok_count;
    }

    const double Z = sol.compute_objective();
    std::cout << "------------------------------------------------------------\n";
    std::cout << "  Loading feasible: " << ok_count << " / " << n << " routes\n";
    std::cout << "  Recomputed Z    : " << std::fixed << std::setprecision(1) << Z
              << "   (paper Z* = 1293)\n";
    std::cout << "============================================================\n";
    if (ok_count == n) {
        std::cout << "  ALL ROUTES PACK -> Z*=1293 is reachable. \n";
        return 0;
    }
    std::cout << "  Still " << (n - ok_count) << " route(s) failing.\n";
    return 1;
}
