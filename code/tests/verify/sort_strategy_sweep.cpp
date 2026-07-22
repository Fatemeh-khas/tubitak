// =============================================================================
// sort_strategy_sweep.cpp — Try every EP-FFD sort strategy + restart count
// on paper32 and report per-route feasibility on paper's exact routes.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Solution.h"

#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace acoalns;

namespace {

const char* name_of(LoadingValidator::SortStrategy s) {
    using S = LoadingValidator::SortStrategy;
    switch (s) {
        case S::NonFragileFirst:        return "NonFragileFirst";
        case S::FragileFirst:           return "FragileFirst";
        case S::VolumeFirstNoFrag:      return "VolumeFirstNoFrag";
        case S::BaseAreaFirst:          return "BaseAreaFirst";
        case S::FragileFirstThenVolume: return "FragileFirstThenVolume";
    }
    return "?";
}

Solution build_paper_routes(const Problem& P) {
    Solution sol(P);
    auto add_p = [&](int vid, std::vector<int> nodes) {
        Route r(P, vid, Stage::Pickup);
        r.set_t_start(0.0);
        r.set_nodes(std::move(nodes));
        sol.add_pickup_route(r);
    };
    auto add_d = [&](int vid, double t_start, std::vector<int> nodes) {
        Route r(P, vid, Stage::Delivery);
        r.set_t_start(t_start);
        r.set_nodes(std::move(nodes));
        sol.add_delivery_route(r);
    };
    add_p(0, {3, 5});           add_p(1, {1, 6});
    add_p(2, {2});              add_p(3, {4});
    add_d(4, 115.0, {9, 8});
    add_d(6,  98.0, {12, 11});
    add_d(7,  98.0, {10, 7});
    return sol;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    using S = LoadingValidator::SortStrategy;
    std::vector<S> strategies = {
        S::NonFragileFirst,
        S::FragileFirst,
        S::VolumeFirstNoFrag,
        S::BaseAreaFirst,
        S::FragileFirstThenVolume,
    };

    Solution paper = build_paper_routes(P);
    auto& prs = paper.pickup_routes();
    auto& drs = paper.delivery_routes();
    std::vector<const Route*> all_routes = {
        &prs[0], &prs[1], &prs[2], &prs[3],
        &drs[0], &drs[1], &drs[2]
    };
    std::vector<std::string> route_labels = {
        "P_V1", "P_V2", "P_V3", "P_V4", "D_V2", "D_V3", "D_V4"
    };

    auto run = [&](int n_restarts, const std::string& title) {
        std::cout << "\n=================================================================\n";
        std::cout << "  " << title << "\n";
        std::cout << "=================================================================\n";
        std::cout << std::left << std::setw(28) << "Sort strategy";
        for (auto& l : route_labels) std::cout << std::setw(8) << l;
        std::cout << "Total\n";
        std::cout << std::string(85, '-') << "\n";

        for (auto strat : strategies) {
            LoadingValidator::Params pp;
            pp.sort_strategy = strat;
            LoadingValidator lv(P, pp);

            int ok = 0;
            std::vector<std::string> tags;
            for (size_t k = 0; k < all_routes.size(); ++k) {
                const Route& r = *all_routes[k];
                if (r.empty()) { tags.push_back(" -  "); continue; }

                const auto& vt = P.vehicle_types()[
                    P.fleet()[r.vehicle_id()].type_id];
                const auto stop_groups = assign_visit_groups(r);
                std::vector<int> item_ids, vgs;
                for (int t = 0; t < r.size(); ++t) {
                    const int node_id = r.nodes()[t];
                    for (int iid : P.items_at(node_id)) {
                        const auto& it = P.items()[iid];
                        const bool relevant = (r.stage() == Stage::Pickup
                                               ? it.from_node == node_id
                                               : it.to_node   == node_id);
                        if (!relevant) continue;
                        item_ids.push_back(iid);
                        vgs.push_back(stop_groups[t]);
                    }
                }
                auto plan = (n_restarts > 0)
                          ? lv.pack_with_restarts(item_ids, vgs, vt, n_restarts)
                          : lv.pack(item_ids, vgs, vt);
                if (plan.feasible) { tags.push_back("yes "); ++ok; }
                else                tags.push_back(std::to_string(plan.n_placed) + "/" +
                                                    std::to_string(plan.n_attempted));
            }
            std::cout << std::left << std::setw(28) << name_of(strat);
            for (auto& t : tags) std::cout << std::setw(8) << t;
            std::cout << ok << "/7\n";
        }
    };

    run(0,    "Part A1 — pure greedy (R=0)");
    run(50,   "Part A2 — restart with shuffle, R=50");
    run(500,  "Part A3 — heavy restart, R=500");

    return 0;
}
