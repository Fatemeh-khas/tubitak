// =============================================================================
// main_phase2.cpp — Phase 2 verification harness
// -----------------------------------------------------------------------------
// Builds a solution by hand on top of p01.dat, exercises:
//   - Route construction, set_nodes, add, remove
//   - check_add / check_remove / apply round-trips
//   - Time window arithmetic (arrivals, waits, service starts)
//   - Cross-dock sync formula (delivery t_start = max feeder arrival + tau)
//   - Objective computation (fixed + variable)
//   - Util RNG: roulette and uniform sampling
// =============================================================================
#include "acoalns/MoveTypes.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"
#include "acoalns/Solution.h"
#include "acoalns/Util.h"

#include <cmath>
#include <iostream>
#include <numeric>
#include <sstream>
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
}  // namespace

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/p01.dat";

    Problem P;
    try { P = Problem::load(path); }
    catch (const std::exception& e) {
        std::cerr << "FATAL: " << e.what() << "\n"; return 1;
    }

    // -------------------------------------------------------------------------
    // 1. Route — build, mutate, recompute
    // -------------------------------------------------------------------------
    std::cout << "==> Route basics\n";

    // Vehicle 0 is the first pickup vehicle in p01.dat (type 1 -- L=4, W=2.2,
    // H=2.2, Q=1500, f=80, v=0.5).
    Route rp(P, /*vehicle_id=*/0, Stage::Pickup);
    check(rp.empty(),                     "fresh route is empty");
    check(near(rp.total_distance(), 0.0), "fresh route dist == 0");
    check(near(rp.total_time(),     0.0), "fresh route time == 0");
    check(rp.is_feasible(),               "fresh route is feasible");

    rp.set_nodes({1, 2});                 // depot -> 1 -> 2 -> depot
    // Distances: depot(0,0) -> n1(-10,5) = sqrt(125) = 11.180...
    //            n1 -> n2(-8,-7) = sqrt(4 + 144) = sqrt(148) = 12.166...
    //            n2 -> depot = sqrt(64 + 49) = sqrt(113) = 10.630...
    const double d_expected = std::sqrt(125.0) + std::sqrt(148.0) + std::sqrt(113.0);
    check(near(rp.total_distance(), d_expected),
          "route 0->1->2->0 distance matches sum of legs");

    // Time = distance / speed (speed = 1) plus service times (10 + 10).
    const double t_expected = d_expected + 10.0 + 10.0;
    // BUT pickup nodes 1 and 2 have a = 0, so no wait. Vehicle leaves depot
    // at t_start = 0. Service start at n1 = arrival(n1) ≥ 0. OK.
    check(near(rp.total_time(), t_expected),
          "route time = distance + service times");

    // Weight: pickup node 1 sources items 1->5 (4 boxes type1, 15kg each)
    //         and 1->6 (2 boxes type2, 25kg each). Total at n1 = 60 + 50 = 110.
    //         Pickup node 2 sources 2->5 (3 box type1 = 45) + 2->7 (5 type1 = 75)
    //         + 2->8 (1 type2 = 25). Total at n2 = 145.
    const double w_expected = 110.0 + 145.0;
    check(near(rp.total_weight(), w_expected),
          "route weight = sum of item weights at visited pickups");

    // -------------------------------------------------------------------------
    // 2. check_add / check_remove / apply
    // -------------------------------------------------------------------------
    std::cout << "==> check_add / check_remove\n";

    // Try inserting node 3 at the end. This should be feasible.
    AddRemoveResponse add_resp = rp.check_add(/*place=*/2, /*node=*/3);
    check(add_resp.feasible,                  "check_add(2,3) feasible");
    check(add_resp.new_nodes.size() == 3,     "check_add new_nodes size = 3");
    check(add_resp.new_nodes[2] == 3,         "check_add inserted at right slot");
    check(add_resp.new_total_distance > rp.total_distance(),
          "check_add increased distance");
    check(near(add_resp.delta_distance,
               add_resp.new_total_distance - rp.total_distance()),
          "delta_distance matches");

    // Apply, then verify.
    rp.apply(add_resp);
    check(rp.size() == 3,                     "apply: route now has 3 customers");
    check(near(rp.total_distance(), add_resp.new_total_distance),
          "apply: distance committed");
    check(rp.is_feasible(),                   "apply: still feasible");

    // Now remove node at place 1 (which is node 2).
    AddRemoveResponse rem_resp = rp.check_remove(1);
    check(rem_resp.feasible,                  "check_remove(1) feasible");
    check(rem_resp.new_nodes.size() == 2,     "after remove: 2 customers");
    check(rem_resp.new_total_distance < rp.total_distance(),
          "remove decreased distance");
    rp.apply(rem_resp);
    check(rp.nodes()[0] == 1 && rp.nodes()[1] == 3,
          "after remove: sequence is [1, 3]");

    // Round-trip: insert back at the same position, distance should match.
    const double d_before_round_trip = std::sqrt(125.0) + std::sqrt(148.0) +
                                       std::sqrt(113.0);
    rp.set_nodes({1, 2});
    check(near(rp.total_distance(), d_before_round_trip),
          "set_nodes round-trip preserves distance");

    // -------------------------------------------------------------------------
    // 3. Time-window violation detection
    // -------------------------------------------------------------------------
    std::cout << "==> Time-window enforcement\n";

    // Force a violation: set vehicle 0 to visit only delivery node 5 (in
    // pickup stage that's nonsense, but we want a tight window). Use a
    // pickup node 4 -- its window is [30, 300]. Our depot is at origin, so
    // arriving early at 4 means waiting until 30 — feasible. Now build a
    // violation by setting t_start way past b.
    Route rv(P, 0, Stage::Pickup);
    rv.set_nodes({4});
    check(rv.is_feasible(), "node 4 alone is feasible");
    rv.set_t_start(1000.0);   // way past every window
    check(!rv.is_feasible() &&
          rv.last_reason() == InfeasReason::TimeWindowViolated,
          "huge t_start -> time-window violation flagged");

    // -------------------------------------------------------------------------
    // 4. Solution + cross-dock sync
    // -------------------------------------------------------------------------
    std::cout << "==> Solution & cross-dock sync\n";

    Solution S(P);
    Route p0(P, 0, Stage::Pickup);   p0.set_nodes({1, 2});
    Route p1(P, 1, Stage::Pickup);   p1.set_nodes({3, 4});
    // Allocate one big pickup vehicle and leave it empty for now.
    Route p2(P, 2, Stage::Pickup);
    S.add_pickup_route(p0);
    S.add_pickup_route(p1);
    S.add_pickup_route(p2);

    // Fleet: 3 pickup + 3 delivery (vehicles 0..5). Delivery vehicles are 3,4,5.
    Route d0(P, 3, Stage::Delivery); d0.set_nodes({5, 6});  // deliveries fed by p1, p3, p4
    Route d1(P, 4, Stage::Delivery); d1.set_nodes({7, 8});
    Route d2(P, 5, Stage::Delivery);                          // unused
    S.add_delivery_route(d0);
    S.add_delivery_route(d1);
    S.add_delivery_route(d2);

    // Sync. Expected: every delivery route's t_start is max over its feeder
    // pickup routes' arrival_at_depot, plus tau.
    auto starts = S.sync_cross_dock();
    check(starts.size() == 3, "sync produced 3 t_start values");

    // Hand-compute the expected t_start of d0 (deliveries 5, 6).
    // pickups serving 5: from items_ -> {1, 2, 4}
    // pickups serving 6: {1, 3}
    // union: {1, 2, 3, 4}
    // p0 visits {1,2}, p1 visits {3,4}, p2 visits {} -> p2 is NOT a feeder.
    // p0 and p1 are both feeders. t_start(d0) = max(p0.arr, p1.arr) + tau.
    const double p0_arr = S.pickup_routes()[0].arrival_at_depot();
    const double p1_arr = S.pickup_routes()[1].arrival_at_depot();
    const double exp_d0 = std::max(p0_arr, p1_arr) + P.tau();
    check(near(starts[0], exp_d0),
          "d0 t_start = max(p0.arr, p1.arr) + tau");

    // d2 is empty -> compute_feeders returns empty list -> t_start = 0 + tau = tau.
    check(near(starts[2], P.tau()), "empty d2 t_start = tau");

    // After sync, delivery routes' arrivals start from their t_start.
    check(near(S.delivery_routes()[0].t_start(), exp_d0),
          "d0 route t_start updated by sync");

    // -------------------------------------------------------------------------
    // 5. Objective
    // -------------------------------------------------------------------------
    std::cout << "==> Objective\n";

    double Z = S.compute_objective();
    // Manual: used vehicles = p0, p1, d0, d1 (4 vehicles).
    // Pickup type 1: f=80, v=0.5. Two pickup vehicles of type 1 (vehicles 0 and 1).
    // Delivery type 1: f=80, v=0.5. One delivery vehicle of type 1 (vehicle 3).
    // Delivery type 2: f=140, v=0.75. One delivery vehicle of type 2 (vehicle 4).
    // Wait — let's check the fleet ordering from p01.dat:
    //   pickup type 1 count 2  -> ids 0, 1
    //   pickup type 2 count 1  -> id  2
    //   delivery type 1 count 2 -> ids 3, 4
    //   delivery type 2 count 1 -> id  5
    // So d0 = vehicle 3 = delivery type 1; d1 = vehicle 4 = delivery type 1.
    // d2 = vehicle 5 = delivery type 2 (unused).
    const auto& vt1 = P.vehicle_type_by_id(1);
    const double Z_expected =
        2 * vt1.f_cost                                                       // p0, p1
      + 2 * vt1.f_cost                                                       // d0, d1
      + vt1.v_cost * (S.pickup_routes()[0].total_distance() +
                       S.pickup_routes()[1].total_distance() +
                       S.delivery_routes()[0].total_distance() +
                       S.delivery_routes()[1].total_distance());
    check(near(Z, Z_expected),
          "objective = sum of fixed + variable for used routes");

    // Empty routes contribute zero.
    Route empty(P, 2, Stage::Pickup);
    Solution S2(P);
    S2.add_pickup_route(empty);
    check(near(S2.compute_objective(), 0.0),
          "empty solution objective = 0");

    // -------------------------------------------------------------------------
    // 6. Util — RNG and roulette
    // -------------------------------------------------------------------------
    std::cout << "==> Util\n";

    Util u(/*seed=*/42);
    int  in_range = 0;
    for (int i = 0; i < 1000; ++i) {
        int x = u.uniform_int(0, 9);
        if (x >= 0 && x <= 9) ++in_range;
    }
    check(in_range == 1000, "uniform_int(0,9) stays in range");

    // Roulette on {0, 1, 0, 0, 0} -> always picks index 1.
    std::vector<double> w = {0.0, 1.0, 0.0, 0.0, 0.0};
    bool only_1 = true;
    for (int i = 0; i < 100; ++i) if (u.roulette(w) != 1) { only_1 = false; break; }
    check(only_1, "roulette respects single non-zero weight");

    // Roulette on {1,1,1} -> all three indices appear over 1000 calls.
    std::vector<double> w3 = {1.0, 1.0, 1.0};
    std::vector<int> hits(3, 0);
    for (int i = 0; i < 1000; ++i) ++hits[u.roulette(w3)];
    check(hits[0] > 0 && hits[1] > 0 && hits[2] > 0,
          "roulette hits all equal-weight options");

    // sample_without_replacement
    auto s = u.sample_without_replacement(10, 5);
    check(s.size() == 5,                      "sample size = 5");
    std::vector<int> ss = s;
    std::sort(ss.begin(), ss.end());
    bool unique = true;
    for (size_t i = 1; i < ss.size(); ++i) if (ss[i] == ss[i - 1]) { unique = false; break; }
    check(unique, "sample has no duplicates");

    // -------------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";

    return failures == 0 ? 0 : 1;
}
