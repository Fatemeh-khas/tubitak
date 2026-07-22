// =============================================================================
// deep_vs_greedy_demo.cpp -- Small contrived case where greedy EP-FFD misses
// a feasible packing that deep free-grid search finds. Demonstrates that the
// deep search overcomes both Mode 1 (greedy lock-in) and Mode 2 (EP-set
// restriction) of EP_FFD_Limitation.md.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"

#include <chrono>
#include <iomanip>
#include <iostream>

using namespace acoalns;

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    std::cout << "=========================================================\n";
    std::cout << "  Deep search demo - small routes from paper32\n";
    std::cout << "=========================================================\n\n";

    // Use only the small routes (1-5 items) where deep DFS is fast.
    struct R { std::string name; int vid; Stage st; std::vector<int> nodes; };
    std::vector<R> rs = {
        {"P_V4 (D, 1 box)",     3, Stage::Pickup,   {4}},
        {"P_V3 (B, 3 boxes)",   2, Stage::Pickup,   {2}},
        {"D_V4 (D',A', 5 box)", 7, Stage::Delivery, {10, 7}},
    };

    auto pretty = [](const LoadingPlan& p, double ms) {
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "    feasible=" << (p.feasible ? "YES" : "no ")
                  << "  placed=" << p.n_placed << "/" << p.n_attempted
                  << "  time=" << ms << "ms";
        if (p.used_deep) std::cout << "  dfs_nodes=" << p.dfs_nodes;
        std::cout << "\n";
        if (!p.fail_reason.empty()) std::cout << "    reason: " << p.fail_reason << "\n";
        for (const auto& it : p.items) {
            std::cout << "      item " << std::setw(2) << it.item_id
                      << " box_type=" << it.box_type
                      << " group=" << it.visit_group
                      << " origin=(" << it.x << "," << it.y << "," << it.z << ")"
                      << " dims=(" << it.dx << "," << it.dy << "," << it.dz << ")"
                      << " orient=" << static_cast<int>(it.orientation) << "\n";
        }
    };

    for (auto& s : rs) {
        std::cout << "\n=== Route " << s.name << " ===\n";

        // Greedy
        {
            Route r(P, s.vid, s.st);
            r.set_t_start(0.0);
            r.set_nodes(s.nodes);
            LoadingValidator::Params pa;
            pa.mode = LoadingValidator::SearchMode::Greedy;
            LoadingValidator lv(P, pa);
            auto t0 = std::chrono::steady_clock::now();
            auto plan = lv.validate(r);
            auto t1 = std::chrono::steady_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            std::cout << "  [Greedy]\n";
            pretty(plan, ms);
        }

        // Deep
        {
            Route r(P, s.vid, s.st);
            r.set_t_start(0.0);
            r.set_nodes(s.nodes);
            LoadingValidator::Params pa;
            pa.mode                  = LoadingValidator::SearchMode::DeepFreeGrid;
            pa.max_items_for_deep    = 20;
            pa.max_dfs_nodes         = 10'000'000;
            pa.deep_try_greedy_first = false;  // for the demo - run pure deep
            LoadingValidator lv(P, pa);
            auto t0 = std::chrono::steady_clock::now();
            auto plan = lv.validate(r);
            auto t1 = std::chrono::steady_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            std::cout << "  [Deep Free-Grid]\n";
            pretty(plan, ms);
        }
    }
    return 0;
}
