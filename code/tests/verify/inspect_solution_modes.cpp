// =============================================================================
// inspect_solution_modes.cpp — full-solution dump + INDEPENDENT feasibility
// re-validation under each EP-FFD loading policy (Off / Static).
// -----------------------------------------------------------------------------
// Built for the 2026-06-22 "sub-1293" investigation (see vault note
// Loading_Search_Modes §4 and Open_Questions Q-012). For each mode it solves
// paper32 and re-checks, from scratch, every constraint the model enforces:
//   - per-route time feasibility + time windows (service start within [a,b])
//   - cross-dock synchronization (delivery t_start >= max feeder arrival + tau)
//   - full coverage of all customer nodes
//   - 3-D loading under greedy AND backtrack validators
// and prints route structure (vehicle id/type, nodes, t_start, distance).
//
// Manual build (no cmake needed):
//   g++ -O2 -std=c++17 -I code/include tests/verify/inspect_solution_modes.cpp
//       <build>/libacoalns_core.a -o inspect_solution_modes
//   ./inspect_solution_modes code/instances/paper32.dat
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <iomanip>
#include <iostream>
#include <set>

using namespace acoalns;

static void dump(const char* tag, Solution& best, const Problem& P) {
    std::cout << "\n===== " << tag << "  Z=" << best.objective_value() << " =====\n";
    LoadingValidator::Params bp; bp.mode = LoadingValidator::SearchMode::EpBacktrack;
    bp.max_items_for_deep = 64; bp.deep_try_greedy_first = true;
    LoadingValidator bt(P, bp), greedy(P);
    auto feeders = best.compute_feeders();
    std::cout << std::fixed << std::setprecision(1);

    auto show = [&](const std::vector<Route>& rs, const char* st) {
        int idx = 0;
        for (const auto& r : rs) {
            if (r.empty()) { ++idx; continue; }
            bool tw_ok = true; const auto& ss = r.service_start();
            for (size_t k = 0; k < r.nodes().size(); ++k) {
                const auto& nd = P.node(r.nodes()[k]);
                double s = (k + 1 < ss.size()) ? ss[k + 1] : -1;
                if (s < nd.a - 1e-6 || s > nd.b + 1e-6) tw_ok = false;
            }
            std::cout << "  " << st << idx << " veh=" << r.vehicle_id()
                      << " type=" << P.fleet()[r.vehicle_id()].type_id << " nodes=[";
            for (int n : r.nodes()) std::cout << n << " ";
            std::cout << "] t_start=" << r.t_start() << " dist=" << r.total_distance()
                      << " time=" << (r.is_time_feasible() ? "Y" : "N")
                      << " greedy=" << (greedy.validate(r).feasible ? "Y" : "N")
                      << " backtrack=" << (bt.validate(r).feasible ? "Y" : "N")
                      << " TW=" << (tw_ok ? "Y" : "N") << "\n";
            ++idx;
        }
    };
    std::cout << "PICKUP:\n";   show(best.pickup_routes(),   "P");
    std::cout << "DELIVERY:\n"; show(best.delivery_routes(), "D");

    std::cout << "CROSS-DOCK SYNC (tau=" << P.tau() << "):\n";
    for (size_t d = 0; d < best.delivery_routes().size(); ++d) {
        const auto& dr = best.delivery_routes()[d];
        if (dr.empty()) continue;
        double mfa = 0; for (int f : feeders[d]) mfa = std::max(mfa, best.pickup_routes()[f].arrival_at_depot());
        double need = mfa + P.tau();
        std::cout << "  D" << d << " t_start=" << dr.t_start() << " need>=" << need
                  << " -> " << (dr.t_start() + 1e-6 >= need ? "OK" : "VIOLATION") << "\n";
    }
    std::set<int> sv;
    for (auto& r : best.pickup_routes())   for (int n : r.nodes()) sv.insert(n);
    for (auto& r : best.delivery_routes()) for (int n : r.nodes()) sv.insert(n);
    bool cov = true; for (int i = 1; i < P.n_nodes(); ++i) if (!sv.count(i)) cov = false;
    std::cout << "COVERAGE: " << (cov ? "OK" : "MISSING")
              << "   is_feasible()=" << (best.is_feasible() ? "Y" : "N") << "\n";
}

int main(int argc, char** argv) {
    if (argc < 2) { std::cerr << "usage: " << argv[0] << " <instance.dat>\n"; return 1; }
    Problem P = Problem::load(argv[1]);
    std::cout << "n_pickup=" << P.n_pickup() << " n_delivery=" << P.n_delivery()
              << " tau=" << P.tau() << "\n";
    using M = Solver::LoadingSearch::Mode;
    for (auto m : {M::Off, M::Static}) {
        Solver::Params pp; pp.n_ants = 7; pp.max_iter = 15; pp.time_budget_s = 20;
        pp.ls_prob = 0.30; pp.seed = 1; pp.loading_search.mode = m;
        Solver sv(P, pp); Solution b = sv.run();
        dump(m == M::Off ? "OFF (greedy)" : "STATIC (backtrack)", b, P);
    }
    return 0;
}
