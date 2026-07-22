// =============================================================================
// main_paper32.cpp — Verify paper32.dat parses correctly with explicit
// distance / time matrices (no Euclidean fallback for in-stage pairs).
// =============================================================================
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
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
bool near(double a, double b, double eps = 1e-6) {
    return std::fabs(a - b) <= eps;
}
}

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";

    Problem P;
    try { P = Problem::load(path); }
    catch (const std::exception& e) {
        std::cerr << "FATAL: " << e.what() << "\n"; return 1;
    }

    std::cout << "==> Paper32 instance summary\n";
    P.print_summary(std::cout);

    std::cout << "\n==> Structural checks\n";
    check(P.name() == "paper32",   "name == paper32");
    check(P.n_pickup() == 6,       "n_pickup == 6");
    check(P.n_delivery() == 6,     "n_delivery == 6");
    check(P.n_nodes() == 13,       "n_nodes == 13 (1 + 6 + 6)");
    check(P.box_types().size() == 2u,     "n_box_types == 2");
    check(P.vehicle_types().size() == 2u, "n_vehicle_types == 2");
    check(P.fleet().size() == 8u,         "fleet total == 8 vehicles");
    check(P.tau() == 10.0,                "tau == 10");

    // -----------------------------------------------------------------------
    // Items: 18 boxes total (11 type-1 + 7 type-2)
    // -----------------------------------------------------------------------
    check(P.items().size() == 18u, "items == 18 (11 type-1 + 7 type-2)");
    int n_type1 = 0, n_type2 = 0;
    for (const auto& it : P.items()) {
        if (it.box_type == 0) ++n_type1; else ++n_type2;
    }
    check(n_type1 == 11, "11 boxes of type 1");
    check(n_type2 == 7,  "7 boxes of type 2");

    // -----------------------------------------------------------------------
    // EXPLICIT DISTANCE MATRIX — paper Table 2 (pickup)
    // -----------------------------------------------------------------------
    // d(X, A) = d(0, 1) = 34
    // d(A, X) = d(1, 0) = 36   (asymmetric!)
    // d(B, C) = d(2, 3) = 79
    // d(F, A) = d(6, 1) = 18
    std::cout << "\n==> Pickup distance matrix (Table 2)\n";
    check(near(P.distance(0, 1), 34.0), "d(X, A) = 34");
    check(near(P.distance(1, 0), 36.0), "d(A, X) = 36 (asymmetric)");
    check(near(P.distance(2, 3), 79.0), "d(B, C) = 79");
    check(near(P.distance(6, 1), 18.0), "d(F, A) = 18");

    // EXPLICIT TIME MATRIX — paper Table 4 (pickup)
    // t(X, A) = t(0, 1) = 28
    // t(A, X) = 31
    // t(B, C) = 58
    std::cout << "\n==> Pickup time matrix (Table 4)\n";
    check(near(P.time(0, 1), 28.0), "t(X, A) = 28");
    check(near(P.time(1, 0), 31.0), "t(A, X) = 31");
    check(near(P.time(2, 3), 58.0), "t(B, C) = 58");

    // EXPLICIT DISTANCE MATRIX — paper Table 3 (delivery)
    // d(X, A') = d(0, 7) = 30
    // d(A', X) = d(7, 0) = 29
    // d(B', F') = d(8, 12) = 95
    // d(F', X) = d(12, 0) = 71
    std::cout << "\n==> Delivery distance matrix (Table 3)\n";
    check(near(P.distance(0, 7),  30.0), "d(X, A') = 30");
    check(near(P.distance(7, 0),  29.0), "d(A', X) = 29");
    check(near(P.distance(8, 12), 95.0), "d(B', F') = 95");
    check(near(P.distance(12, 0), 71.0), "d(F', X) = 71");

    // EXPLICIT TIME MATRIX — paper Table 5 (delivery)
    // t(X, F') = t(0, 12) = 50
    // t(F', X) = 52
    // t(C', D') = t(9, 10) = 58
    std::cout << "\n==> Delivery time matrix (Table 5)\n";
    check(near(P.time(0, 12), 50.0), "t(X, F') = 50");
    check(near(P.time(12, 0), 52.0), "t(F', X) = 52");
    check(near(P.time(9, 10), 58.0), "t(C', D') = 58");

    // -----------------------------------------------------------------------
    // Time windows
    // -----------------------------------------------------------------------
    std::cout << "\n==> Time windows (Table 8)\n";
    check(P.node(1).a == 0   && P.node(1).b == 60,  "A: [0, 60]");
    check(P.node(2).a == 60  && P.node(2).b == 120, "B: [60, 120]");
    check(P.node(7).a == 120 && P.node(7).b == 180, "A': [120, 180]");
    check(P.node(10).a == 90 && P.node(10).b == 150, "D': [90, 150]");

    // -----------------------------------------------------------------------
    // Stage time limits
    // -----------------------------------------------------------------------
    check(P.T_pickup_max()   == 120.0, "T_pickup_max = 120");
    check(P.T_delivery_max() == 240.0, "T_delivery_max = 240");

    // -----------------------------------------------------------------------
    // Per-node supply/demand totals (from Table 7)
    //   Supply: A=5(t1), B=3(t2), C=4(t1)+1(t2), D=1(t2), E=2(t1), F=2(t2)
    //   Demand: A'=2(t1), B'=2(t1)+3(t2), C'=2(t1)+1(t2), D'=2(t1)+1(t2),
    //           E'=3(t1), F'=2(t2)
    // We can count items_at(node) for each.
    // -----------------------------------------------------------------------
    std::cout << "\n==> Supply/demand counts (Table 7)\n";
    check(P.items_at(1).size() == 5u, "A supplies 5 boxes");      // 5 type-1
    check(P.items_at(2).size() == 3u, "B supplies 3 boxes");      // 3 type-2
    check(P.items_at(3).size() == 5u, "C supplies 5 boxes");      // 4 type-1 + 1 type-2
    check(P.items_at(4).size() == 1u, "D supplies 1 box");        // 1 type-2
    check(P.items_at(5).size() == 2u, "E supplies 2 boxes");      // 2 type-1
    check(P.items_at(6).size() == 2u, "F supplies 2 boxes");      // 2 type-2
    check(P.items_at(7).size()  == 2u, "A' demands 2 boxes");
    check(P.items_at(8).size()  == 5u, "B' demands 5 boxes (2 t1 + 3 t2)");
    check(P.items_at(9).size()  == 3u, "C' demands 3 boxes (2 t1 + 1 t2)");
    check(P.items_at(10).size() == 3u, "D' demands 3 boxes (2 t1 + 1 t2)");
    check(P.items_at(11).size() == 3u, "E' demands 3 boxes (3 t1)");
    check(P.items_at(12).size() == 2u, "F' demands 2 boxes (2 t2)");

    // -----------------------------------------------------------------------
    // Cross-stage pairs (pickup ↔ delivery): Euclidean fallback (since paper
    // doesn't provide them). We just check distance is non-zero and finite.
    // -----------------------------------------------------------------------
    check(P.distance(1, 7) > 0.0, "d(A, A') > 0 (Euclidean fallback)");

    // -----------------------------------------------------------------------
    // SAVINGS INIT — verify a feasible initial solution can be built
    // -----------------------------------------------------------------------
    std::cout << "\n==> Building Savings init on paper32\n";
    try {
        Util rng(/*seed=*/42);
        SavingsInitializer init(P);
        Solution sol = init.build(rng);
        std::cout << "  Init solution:\n";
        sol.print(std::cout);
        check(sol.is_feasible(), "Savings init produced a feasible solution");
        check(sol.objective_value() > 0,
              "Objective is positive (" + std::to_string(sol.objective_value()) + ")");
        // Compare with CPLEX optimum 1293
        std::cout << "  Paper CPLEX optimum: Z* = 1293\n";
        std::cout << "  Our init Z         : " << sol.objective_value() << "\n";
    } catch (const std::exception& e) {
        std::cerr << "  Savings init threw: " << e.what() << "\n";
        ++failures;
    }

    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
