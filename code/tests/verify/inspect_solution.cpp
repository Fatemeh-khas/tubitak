// Inspect the structure of our best solution and compare with paper's.
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"
#include "acoalns/LoadingValidator.h"
#include "acoalns/LocalSearch.h"

#include <iomanip>
#include <iostream>

using namespace acoalns;

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    Solver::Params pp;
    pp.n_ants            = 30;
    pp.max_iter          = 1000;
    pp.stagnation_limit  = 1000;
    pp.time_budget_s     = 60.0;
    pp.ls_prob           = 0.5;
    pp.w_op              = 0.3;
    pp.accept_threshold_0 = 0.20;
    pp.seed              = 42;

    Solver solver(P, pp);
    Solution sol = solver.run();

    // Force a final LS pass
    {
        LocalSearch ls(P);
        std::cout << "==> Forcing final reverseSegmentLS pass...\n";
        bool changed1 = ls.reverseSegmentLS(sol);
        bool changed2 = ls.coupledRelocate(sol);
        bool changed3 = ls.routeEliminationLS(sol);
        std::cout << "    reverse: " << (changed1 ? "improved!" : "no change")
                  << "  relocate: " << (changed2 ? "improved!" : "no change")
                  << "  elim: " << (changed3 ? "improved!" : "no change") << "\n";
        sol.compute_objective();
    }

    std::cout << "=========================================\n";
    std::cout << "OUR BEST SOLUTION\n";
    std::cout << "=========================================\n";
    sol.print(std::cout);

    // Decompose cost
    double pickup_var = 0, pickup_fix = 0, delivery_var = 0, delivery_fix = 0;
    for (const auto& r : sol.pickup_routes()) {
        if (r.empty()) continue;
        const auto& vt = P.vehicle_types()[P.fleet()[r.vehicle_id()].type_id];
        pickup_fix += vt.f_cost;
        pickup_var += vt.v_cost * r.total_distance();
    }
    for (const auto& r : sol.delivery_routes()) {
        if (r.empty()) continue;
        const auto& vt = P.vehicle_types()[P.fleet()[r.vehicle_id()].type_id];
        delivery_fix += vt.f_cost;
        delivery_var += vt.v_cost * r.total_distance();
    }
    std::cout << "\nCost decomposition:\n";
    std::cout << "  pickup   fixed=" << pickup_fix << "  var=" << pickup_var
              << "  total=" << (pickup_fix + pickup_var) << "\n";
    std::cout << "  delivery fixed=" << delivery_fix << "  var=" << delivery_var
              << "  total=" << (delivery_fix + delivery_var) << "\n";
    std::cout << "  TOTAL Z=" << sol.objective_value() << "\n\n";

    std::cout << "=========================================\n";
    std::cout << "PAPER'S OPTIMAL (Z* = 1293)\n";
    std::cout << "=========================================\n";
    std::cout << "Pickup routes (4 vehicles, all type 1):\n";
    std::cout << "  V1 X-C-E-X    : 35+18+17 = 70\n";
    std::cout << "  V2 X-A-F-X    : 34+18+35 = 87\n";
    std::cout << "  V3 X-B-X      : 49+51    = 100\n";
    std::cout << "  V4 X-D-X      : 16+17    = 33\n";
    std::cout << "  pickup total  : 4*100 + 70+87+100+33 = 400+290 = 690\n\n";
    std::cout << "Delivery routes (3 vehicles):\n";
    std::cout << "  V2 X-C'-B'-X  : 34+18+19 = 71\n";
    std::cout << "  V3 X-F'-E'-X  : 71+61+11 = 143\n";
    std::cout << "  V4 X-D'-A'-X  : 45+15+29 = 89\n";
    std::cout << "  delivery total: 3*100 + 71+143+89 = 300+303 = 603\n\n";
    std::cout << "  PAPER Z* = 690 + 603 = 1293\n";
    std::cout << "  GAP = " << sol.objective_value() << " - 1293 = "
              << (sol.objective_value() - 1293) << "\n";

    return 0;
}
