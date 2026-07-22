// =============================================================================
// deep_search_test.cpp -- Compare Greedy EP-FFD vs Deep Free-Grid search on
// every paper32 route. For each route we run BOTH modes and report whether the
// deep search recovers packings that the greedy heuristic misses.
//
// This is the test that closes the "Mode 1 / Mode 2" gap described in
// EP_FFD_Limitation.md: deep mode widens the candidate position set to the
// MILP's free-position grid AND backtracks over item ordering and orientation.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Solution.h"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace acoalns;

namespace {

struct RouteSpec {
    std::string  label;
    int          vehicle_id;
    Stage        stage;
    std::vector<int> nodes;
};

LoadingPlan run_one(const Problem& P, const RouteSpec& rs,
                    LoadingValidator::SearchMode mode,
                    double& elapsed_ms) {
    Route r(P, rs.vehicle_id, rs.stage);
    r.set_t_start(0.0);
    r.set_nodes(rs.nodes);

    LoadingValidator::Params params;
    params.mode                  = mode;
    params.max_items_for_deep    = 20;
    params.max_dfs_nodes         = 4'000'000;
    params.deep_try_greedy_first = false;  // for honest comparison, run pure deep
    LoadingValidator lv(P, params);

    auto t0 = std::chrono::steady_clock::now();
    auto plan = lv.validate(r);
    auto t1 = std::chrono::steady_clock::now();
    elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return plan;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    std::cout << "===========================================================\n";
    std::cout << "  EP-FFD: Greedy vs Deep Free-Grid search comparison\n";
    std::cout << "  Instance: " << P.name() << "\n";
    std::cout << "===========================================================\n\n";

    // The 7 paper-Z* routes (same as check_paper_solution.cpp).
    const std::vector<RouteSpec> routes = {
        {"P_V1 (C,E)",   0, Stage::Pickup,   {3, 5}},
        {"P_V2 (A,F)",   1, Stage::Pickup,   {1, 6}},
        {"P_V3 (B)",     2, Stage::Pickup,   {2}},
        {"P_V4 (D)",     3, Stage::Pickup,   {4}},
        {"D_V2 (C',B')", 4, Stage::Delivery, {9, 8}},
        {"D_V3 (F',E')", 6, Stage::Delivery, {12, 11}},
        {"D_V4 (D',A')", 7, Stage::Delivery, {10, 7}},
    };

    int greedy_ok = 0, deep_ok = 0;
    int deep_recoveries = 0;

    std::cout << std::left
              << std::setw(14) << "route"
              << std::setw(8)  << "items"
              << std::setw(12) << "greedy"
              << std::setw(12) << "deep"
              << std::setw(12) << "greedy_ms"
              << std::setw(12) << "deep_ms"
              << std::setw(14) << "deep_nodes"
              << "verdict\n";
    std::cout << std::string(100, '-') << "\n";

    for (const auto& rs : routes) {
        double g_ms = 0, d_ms = 0;
        auto g = run_one(P, rs, LoadingValidator::SearchMode::Greedy,       g_ms);
        auto d = run_one(P, rs, LoadingValidator::SearchMode::DeepFreeGrid, d_ms);

        if (g.feasible) ++greedy_ok;
        if (d.feasible) ++deep_ok;
        if (!g.feasible && d.feasible) ++deep_recoveries;

        std::string verdict;
        if (g.feasible && d.feasible)        verdict = "both feasible";
        else if (!g.feasible && d.feasible)  verdict = ">>> DEEP RECOVERED";
        else if (g.feasible && !d.feasible)  verdict = "deep slower (budget)";
        else                                 verdict = "infeasible both";

        std::cout << std::left
                  << std::setw(14) << rs.label
                  << std::setw(8)  << g.n_attempted
                  << std::setw(12) << (g.feasible ? "FEASIBLE" : "fail")
                  << std::setw(12) << (d.feasible ? "FEASIBLE" : "fail")
                  << std::setw(12) << std::fixed << std::setprecision(2) << g_ms
                  << std::setw(12) << std::fixed << std::setprecision(2) << d_ms
                  << std::setw(14) << d.dfs_nodes
                  << verdict << "\n";
    }

    std::cout << "\n";
    std::cout << "Greedy total:  " << greedy_ok << " / " << routes.size() << " feasible\n";
    std::cout << "Deep total:    " << deep_ok   << " / " << routes.size() << " feasible\n";
    std::cout << "Deep recoveries (greedy failed, deep succeeded): " << deep_recoveries << "\n";
    if (deep_ok > greedy_ok) {
        std::cout << "\n>>> Deep search found additional feasible packings the greedy "
                  << "EP-FFD missed.\n>>> Free-position grid + DFS works.\n";
    } else if (deep_ok == greedy_ok && deep_ok == static_cast<int>(routes.size())) {
        std::cout << "\n>>> Both modes pack every route. Try tighter constraints to see deep mode pay off.\n";
    }
    return 0;
}
