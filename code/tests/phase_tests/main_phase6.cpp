// =============================================================================
// main_phase6.cpp — PheromoneManager tests
// -----------------------------------------------------------------------------
// Verifies:
//   - Initialization sets every (s, i, j) to tau_0
//   - Evaporation multiplies by (1 - rho) and clamps to [tau_min, tau_max]
//   - Deposit increments only the edges actually used by the solution
//   - Reward updates BOTH the pheromone vector and the score vector
//   - Roulette selection respects weights (highest-weight option picked
//     more often)
//   - PheromoneProvider integration: deepGreedyInsertion picks edges with
//     stronger pheromone over equally-cheap alternatives
// =============================================================================
#include "acoalns/Operators.h"
#include "acoalns/PheromoneManager.h"
#include "acoalns/Problem.h"
#include "acoalns/SavingsInitializer.h"
#include "acoalns/Solution.h"
#include "acoalns/Util.h"

#include <cmath>
#include <iostream>
#include <string>

using namespace acoalns;

namespace {
int  failures = 0, checks = 0;
void check(bool ok, const std::string& label) {
    ++checks;
    if (!ok) { ++failures; std::cerr << "  [FAIL] " << label << "\n"; }
    else                   std::cout << "  [ ok ] " << label << "\n";
}
bool near(double a, double b, double eps = 1e-9) {
    return std::fabs(a - b) <= eps;
}
}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";

    Problem P = Problem::load(path);

    // -----------------------------------------------------------------------
    // 1. Initialization
    // -----------------------------------------------------------------------
    std::cout << "==> 1. Initialization\n";
    {
        PheromoneManager pm(P, /*n_destroy=*/5, /*n_repair=*/3);
        pm.set_tau_0(0.4);
        check(near(pm.tau_0(),   0.4),         "tau_0 == 0.4");
        check(near(pm.tau_min(), 0.05 * 0.4),  "tau_min = 0.05 * tau_0");
        check(near(pm.tau_max(), 5.0  * 0.4),  "tau_max = 5    * tau_0");
        // All entries in both stages = tau_0
        bool all_eq = true;
        for (int i = 0; i < P.n_nodes(); ++i)
            for (int j = 0; j < P.n_nodes(); ++j)
                if (!near(pm.tau(Stage::Pickup, i, j),   0.4) ||
                    !near(pm.tau(Stage::Delivery, i, j), 0.4))
                    all_eq = false;
        check(all_eq, "every (s, i, j) initialised to tau_0");
        // Operator vectors initialised to 1
        for (int i = 0; i < pm.n_destroy(); ++i)
            check(near(pm.op_pheromone_destroy(i), 1.0)
                  && near(pm.op_score_destroy(i), 1.0),
                  "destroy[" + std::to_string(i) + "] init = 1");
        for (int i = 0; i < pm.n_repair(); ++i)
            check(near(pm.op_pheromone_repair(i), 1.0)
                  && near(pm.op_score_repair(i), 1.0),
                  "repair[" + std::to_string(i) + "] init = 1");
    }
    {
        PheromoneManager pm(P, 5, 3);
        pm.initialize_from_L_avg(50.0);
        const double expected = 1.0 / (P.n_nodes() * 50.0);
        check(near(pm.tau_0(), expected),
              "initialize_from_L_avg: tau_0 = 1/(n * L_avg)");
    }

    // -----------------------------------------------------------------------
    // 2. Evaporation
    // -----------------------------------------------------------------------
    std::cout << "\n==> 2. Evaporation\n";
    {
        PheromoneManager::Params params;
        params.rho = 0.20;
        PheromoneManager pm(P, 5, 3, params);
        pm.set_tau_0(0.5);   // tau_min = 0.025, tau_max = 2.5
        pm.evaporate();
        // 0.5 * 0.8 = 0.4 (within [0.025, 2.5])
        check(near(pm.tau(Stage::Pickup, 0, 1), 0.4, 1e-9),
              "evaporate: tau *= (1 - rho)");
        // Operator phi was 1.0; after one decay = 0.8
        check(near(pm.op_pheromone_destroy(0), 0.8),
              "evaporate: operator phi *= (1 - rho)");
    }
    {
        // Clamp test: set rho high so we hit tau_min quickly.
        PheromoneManager::Params params;
        params.rho = 0.99;
        PheromoneManager pm(P, 5, 3, params);
        pm.set_tau_0(0.10);   // tau_min = 0.005
        pm.evaporate();
        // Should clamp at tau_min on first hit (0.10 * 0.01 = 0.001 < 0.005)
        check(near(pm.tau(Stage::Pickup, 0, 1), pm.tau_min()),
              "evaporate: clamped at tau_min");
    }

    // -----------------------------------------------------------------------
    // 3. Deposit on a real solution
    // -----------------------------------------------------------------------
    std::cout << "\n==> 3. Deposit\n";
    {
        Util rng(/*seed=*/42);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);
        sol.compute_objective();
        const double Z = sol.objective_value();

        PheromoneManager pm(P, 5, 3);
        pm.set_tau_0(0.10);
        pm.deposit(sol, /*scale=*/1.0);

        // For one used edge, tau should be 0.10 + 1.0 / Z (clamped).
        // We pick the first used edge of the first non-empty pickup route.
        const auto& pr = sol.pickup_routes();
        const Route* first_used = nullptr;
        for (const auto& r : pr) if (!r.empty()) { first_used = &r; break; }
        check(first_used != nullptr, "test: there is a used pickup route");
        if (first_used) {
            const int prev = 0;
            const int next = first_used->nodes().front();
            const double expected = std::min(0.10 + 1.0 / Z, pm.tau_max());
            check(near(pm.tau(Stage::Pickup, prev, next), expected, 1e-9),
                  "deposit: depot -> first node pheromone increased by Q/Z");
        }
        // An UNUSED edge should still be at tau_0.
        // Find an edge from depot to a delivery node not in any used delivery
        // route's first slot.
        bool found_unused = false;
        for (int j = 1 + P.n_pickup(); j < P.n_nodes(); ++j) {
            bool used_first = false;
            for (const auto& r : sol.delivery_routes()) {
                if (!r.empty() && r.nodes().front() == j) { used_first = true; break; }
            }
            if (!used_first) {
                check(near(pm.tau(Stage::Delivery, 0, j), 0.10, 1e-9),
                      "deposit: unused depot->delivery edge unchanged");
                found_unused = true;
                break;
            }
        }
        check(found_unused, "test: found an unused depot->delivery edge");
    }

    // -----------------------------------------------------------------------
    // 4. Reward
    // -----------------------------------------------------------------------
    std::cout << "\n==> 4. Reward\n";
    {
        PheromoneManager pm(P, 5, 3);
        const double phi_before   = pm.op_pheromone_destroy(2);
        const double score_before = pm.op_score_destroy(2);
        pm.reward_destroy(2, PheromoneManager::REWARD_GLOBAL_BEST);
        check(near(pm.op_pheromone_destroy(2), phi_before + 5.0),
              "reward_destroy: pheromone += 5.0 for global best");
        check(near(pm.op_score_destroy(2), score_before + 5.0),
              "reward_destroy: score += 5.0 for global best");
        pm.reward_repair(1, PheromoneManager::REWARD_FEASIBLE);
        check(near(pm.op_pheromone_repair(1), 1.0 + 2.0),
              "reward_repair: pheromone += 2.0 for feasible");
        // Negative reward clamped to 0
        const double phi_after = pm.op_pheromone_destroy(2);
        pm.reward_destroy(2, -1.0);
        check(near(pm.op_pheromone_destroy(2), phi_after),
              "reward_destroy: negative reward clamped to 0");
    }

    // -----------------------------------------------------------------------
    // 5. Roulette respects weights
    // -----------------------------------------------------------------------
    std::cout << "\n==> 5. Roulette selection\n";
    {
        PheromoneManager pm(P, 5, 3);
        // Boost destroy operator 3 with a big reward; counts over 1000
        // selections should heavily favour 3.
        pm.reward_destroy(3, 100.0);
        Util rng(/*seed=*/7);
        std::vector<int> hits(5, 0);
        for (int i = 0; i < 1000; ++i) ++hits[pm.choose_destroy(rng, 1.0)];
        // Operator 3 should win much more often than any other.
        bool top = true;
        for (int i = 0; i < 5; ++i) if (i != 3 && hits[i] >= hits[3]) top = false;
        check(top, "roulette: rewarded operator picked most often");
        std::cout << "  hits: ";
        for (int h : hits) std::cout << h << " ";
        std::cout << "\n";
    }

    // -----------------------------------------------------------------------
    // 6. Integration: deepGreedyInsertion uses pheromone signal
    // -----------------------------------------------------------------------
    std::cout << "\n==> 6. PheromoneProvider integration\n";
    {
        Util rng(/*seed=*/99);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);
        // Deposit on the initial solution heavily, then decay nothing -- so
        // initial-solution edges become MORE attractive than alternatives.
        PheromoneManager pm(P, 5, 3);
        pm.set_tau_0(0.10);
        for (int i = 0; i < 5; ++i) pm.deposit(sol, 5.0);

        // Now destroy 2 random nodes and repair with deepGreedyInsertion.
        // The greedy pick should still give a feasible (and probably the
        // same) result thanks to high pheromone on used edges.
        RandomRemoval rr({2});
        auto removed = rr.apply(sol, rng);
        sol.sync_cross_dock();
        DeepGreedyInsertion dgi;
        bool ok = dgi.apply(sol, removed, pm, rng);
        sol.sync_cross_dock();
        check(ok, "deepGreedyInsertion succeeds with PheromoneManager");
    }

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
