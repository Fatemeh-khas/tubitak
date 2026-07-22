// =============================================================================
// main_phase1.cpp — Phase 1 verification harness
// -----------------------------------------------------------------------------
// Reads the p01.dat instance, prints a summary, runs a parser round-trip
// (dump -> reparse -> compare summary), and validates a couple of
// hand-computed distance values.
// Exit code 0 on success, 1 on any check failure.
// =============================================================================
#include "acoalns/Problem.h"

#include <cmath>
#include <iostream>
#include <sstream>
#include <string>

using acoalns::Problem;
using acoalns::Stage;

namespace {

int  failures = 0;
int  checks   = 0;

void check(bool ok, const std::string& label) {
    ++checks;
    if (!ok) {
        ++failures;
        std::cerr << "  [FAIL] " << label << "\n";
    } else {
        std::cout << "  [ ok ] " << label << "\n";
    }
}

bool nearly_equal(double a, double b, double eps = 1e-6) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";

    std::cout << "==> Loading " << path << "\n";
    Problem p;
    try {
        p = Problem::load(path);
    } catch (const std::exception& e) {
        std::cerr << "FATAL: " << e.what() << "\n";
        return 1;
    }

    std::cout << "\n==> Summary\n";
    p.print_summary(std::cout);

    std::cout << "\n==> Structural checks\n";
    check(p.name() == "p01",                  "name parsed");
    check(p.n_pickup()   == 4,                "n_pickup");
    check(p.n_delivery() == 4,                "n_delivery");
    check(p.n_nodes()    == 9,                "n_nodes");
    check(p.box_types().size()     == 2u,     "n_box_types");
    check(p.vehicle_types().size() == 2u,     "n_vehicle_types");
    check(p.fleet().size()         == 6u,     "fleet total = 6 vehicles");
    check(p.depot().id == 0,                  "depot id == 0");
    check(p.depot().pos.x == 0.0 && p.depot().pos.y == 0.0,
          "depot at origin");

    // Hand-computed: distance(0, 1) where node 1 is at (-10, 5)
    //                = sqrt(100 + 25) = sqrt(125) ≈ 11.180339887
    double d01 = p.distance(0, 1);
    check(nearly_equal(d01, std::sqrt(125.0)),
          "distance(depot, pickup 1) ≈ sqrt(125)");

    // Symmetry: d(i, j) == d(j, i)
    bool symmetric = true;
    for (int i = 0; i < p.n_nodes() && symmetric; ++i)
        for (int j = 0; j < p.n_nodes(); ++j)
            if (!nearly_equal(p.distance(i, j), p.distance(j, i))) {
                symmetric = false; break;
            }
    check(symmetric, "distance matrix is symmetric");

    // Diagonal zero
    bool diag_zero = true;
    for (int i = 0; i < p.n_nodes(); ++i)
        if (p.distance(i, i) != 0.0) { diag_zero = false; break; }
    check(diag_zero, "distance(i, i) == 0 for all i");

    // time = distance / speed; with speed = 1 they should match
    check(nearly_equal(p.time(0, 1), p.distance(0, 1) / p.speed()),
          "time(0,1) == distance(0,1)/speed");

    // Item count from R_MATRIX
    // 4+2+3+5+1+6+2+3+4 = 30 items
    check(p.items().size() == 30u, "items unrolled = 30");

    // Every pickup node has at least one item
    bool all_pickups_have_items = true;
    for (int i = 1; i <= p.n_pickup(); ++i) {
        bool found = false;
        for (const auto& it : p.items())
            if (it.from_node == i) { found = true; break; }
        if (!found) { all_pickups_have_items = false; break; }
    }
    check(all_pickups_have_items, "every pickup node sources an item");

    // Round-trip: dump -> reparse -> sizes match
    std::cout << "\n==> Round-trip parser test\n";
    std::ostringstream buf;
    p.dump(buf);
    Problem q;
    try {
        std::istringstream re(buf.str());
        q = Problem::parse(re, "<round-trip>");
    } catch (const std::exception& e) {
        std::cerr << "  [FAIL] round-trip parse: " << e.what() << "\n";
        ++failures;
    }
    check(q.n_nodes()         == p.n_nodes(),         "RT: n_nodes");
    check(q.fleet().size()    == p.fleet().size(),    "RT: fleet size");
    check(q.items().size()    == p.items().size(),    "RT: item count");
    check(q.box_types().size()     == p.box_types().size(),     "RT: box types");
    check(q.vehicle_types().size() == p.vehicle_types().size(), "RT: vehicle types");
    check(nearly_equal(q.distance(0, 1), p.distance(0, 1)),
          "RT: distance preserved");
    check(nearly_equal(q.tau(), p.tau()),    "RT: tau preserved");
    check(nearly_equal(q.speed(), p.speed()), "RT: speed preserved");

    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";

    return failures == 0 ? 0 : 1;
}
