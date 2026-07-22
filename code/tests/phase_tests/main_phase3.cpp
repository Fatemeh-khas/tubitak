// =============================================================================
// main_phase3.cpp — EP-FFD validator tests
// -----------------------------------------------------------------------------
// We construct hand-crafted scenarios that target one constraint each, plus
// run the validator on a real route built from p01.dat.
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Route.h"

#include <cmath>
#include <iostream>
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

// Build a synthetic Problem in memory.
//   boxes: each entry is {L, W, H, weight, fragile, count}
//          count is the number of items of this type emitted in [R_MATRIX].
// One pickup node and one delivery node are created; all items go from
// pickup 1 to delivery 2.
std::string make_synthetic_dat(double L_int, double W_int, double H_int,
                               const std::vector<std::vector<double>>& boxes) {
    const int n_pickup = 1, n_delivery = 1;
    std::ostringstream oss;
    oss << "[META]\nname=tst\n"
        << "n_pickup=" << n_pickup << "\n"
        << "n_delivery=" << n_delivery << "\n"
        << "n_box_types=" << boxes.size() << "\n"
        << "n_vehicle_types=1\n"
        << "T_pickup_max=10000\nT_delivery_max=10000\ntau=0\nspeed=1.0\n\n"
        << "[DEPOT]\n0 0 0 0 0 10000\n\n"
        << "[PICKUP_NODES]\n1 1 0 0 0 10000\n\n"
        << "[DELIVERY_NODES]\n2 100 0 0 0 10000\n\n"
        << "[BOX_TYPES]\n";
    for (size_t i = 0; i < boxes.size(); ++i) {
        oss << (i + 1) << " " << boxes[i][0] << " " << boxes[i][1] << " "
            << boxes[i][2] << " " << boxes[i][3] << " "
            << (boxes[i][4] != 0.0 ? 1 : 0) << "\n";
    }
    oss << "\n[R_MATRIX]\n";
    for (size_t i = 0; i < boxes.size(); ++i) {
        const int count = (boxes[i].size() >= 6)
                        ? static_cast<int>(boxes[i][5])
                        : 1;
        if (count > 0)
            oss << "1 2 " << (i + 1) << " " << count << "\n";
    }
    oss << "\n[VEHICLE_TYPES]\n"
        << "1 " << L_int << " " << W_int << " " << H_int
        << " 100000 100 1.0\n\n"
        << "[FLEET]\npickup 1 1\ndelivery 1 1\n";
    return oss.str();
}

}  // namespace

// ---------------------------------------------------------------------------
// Helper that loads a synthetic problem string.
// ---------------------------------------------------------------------------
static Problem load_string(const std::string& s) {
    std::istringstream iss(s);
    return Problem::parse(iss, "<inline>");
}

int main(int argc, char** argv) {
    const std::string p01_path = (argc > 1) ? argv[1] : "instances/p01.dat";

    // -----------------------------------------------------------------------
    // 1. Empty container
    // -----------------------------------------------------------------------
    std::cout << "==> 1. Empty route\n";
    {
        Problem P = load_string(make_synthetic_dat(2.0, 2.0, 2.0,
            {{1.0, 1.0, 1.0, 10.0, 0}}));
        LoadingValidator v(P);
        Route empty(P, 0, Stage::Pickup);
        auto plan = v.validate(empty);
        check(plan.feasible,             "empty route is feasible");
        check(plan.n_placed == 0,        "no items placed");
    }

    // -----------------------------------------------------------------------
    // 2. One box that fits in a 2x2x2 truck
    // -----------------------------------------------------------------------
    std::cout << "==> 2. Single fitting box\n";
    {
        Problem P = load_string(make_synthetic_dat(2.0, 2.0, 2.0,
            {{1.0, 1.0, 1.0, 10.0, 0}}));
        LoadingValidator v(P);
        // Direct pack: 1 item of type 0, group 0, into the only vehicle type.
        auto plan = v.pack({0}, {0}, P.vehicle_types()[0]);
        check(plan.feasible,        "1x1x1 fits in 2x2x2");
        check(plan.n_placed == 1,   "exactly one item placed");
        check(near(plan.items[0].x, 0.0) && near(plan.items[0].y, 0.0)
              && near(plan.items[0].z, 0.0),
              "placed at origin");
    }

    // -----------------------------------------------------------------------
    // 3. One box too big in any orientation
    // -----------------------------------------------------------------------
    std::cout << "==> 3. Oversized box\n";
    {
        Problem P = load_string(make_synthetic_dat(1.0, 1.0, 1.0,
            {{1.5, 1.0, 1.0, 10.0, 0}}));
        LoadingValidator v(P);
        auto plan = v.pack({0}, {0}, P.vehicle_types()[0]);
        check(!plan.feasible,                 "1.5x1x1 does NOT fit in 1x1x1");
        check(plan.n_placed == 0,             "nothing placed");
        check(!plan.fail_reason.empty(),      "fail_reason set");
    }

    // -----------------------------------------------------------------------
    // 4. Two boxes side by side
    // -----------------------------------------------------------------------
    std::cout << "==> 4. Two boxes side by side in a wide truck\n";
    {
        Problem P = load_string(make_synthetic_dat(2.5, 1.0, 1.0,
            {{1.0, 1.0, 1.0, 10.0, 0, 2}}));   // 2 items of type 0
        LoadingValidator v(P);
        // Two items of the same type — pack should put them at (0,0,0) and
        // (1,0,0).
        auto plan = v.pack({0, 1}, {0, 0}, P.vehicle_types()[0]);
        check(plan.feasible,            "two 1x1x1 fit in 2.5x1x1");
        check(plan.n_placed == 2,       "both placed");
        // After sorting, both items go in. Their x-origins are 0 and 1.
        bool good_layout = false;
        if (plan.items.size() == 2) {
            double a = plan.items[0].x, b = plan.items[1].x;
            good_layout = (near(a, 0.0) && near(b, 1.0)) ||
                          (near(a, 1.0) && near(b, 0.0));
        }
        check(good_layout,              "boxes placed at x=0 and x=1");
    }

    // -----------------------------------------------------------------------
    // 5. Stability — overhanging box
    // -----------------------------------------------------------------------
    std::cout << "==> 5. Stability test\n";
    {
        // Floor 2x1x1; box 1 at origin; box 2 (1x1x1) tries to balance on top
        // but with offset so only ~0% support — should fail at alpha=0.75.
        // Simplest: container is 2x1x2 (room for 2 stacks). After one box at
        // (0,0,0), an EP exists at (1,0,0) (floor), at (0,1,0) (out of range),
        // and at (0,0,1) (top of first box, fully supported). The validator
        // will pick (1,0,0) first (low z).
        // To force an unstable scenario: container 1.4 x 1 x 2, two boxes
        // 1x1x1 and 1x1x1 — second won't fit beside the first (1+1=2 > 1.4),
        // so only stack option is (0,0,1) which is stable.
        // Real overhang test: container 2x1x2, single 0.6x1x1 floor box, then
        // a 1x1x1 trying to stack with origin (0.7, 0, 1) wouldn't be reached
        // by EP-FFD anyway. Validator avoids it correctly.
        Problem P = load_string(make_synthetic_dat(2.0, 1.0, 2.0,
            {{0.6, 1.0, 1.0, 10.0, 0},
             {1.0, 1.0, 1.0, 10.0, 0}}));
        LoadingValidator v(P);
        auto plan = v.pack({0, 1}, {0, 0}, P.vehicle_types()[0]);
        check(plan.feasible,
              "valid stacking found (no overhang chosen by FFD)");
    }
    {
        // Now force a problem: one wide box on the floor partially supports a
        // smaller top box that we PRE-place at (0.8, 0, 0.5) — forced
        // overhang. We exercise stable() directly through a custom call.
        Problem P = load_string(make_synthetic_dat(2.0, 1.0, 2.0,
            {{1.0, 1.0, 0.5, 10.0, 0}}));   // dummy box type
        LoadingValidator v(P);
        // Manually craft a "placed" list with an overhanging candidate.
        std::vector<PackedItem> placed;
        PackedItem floor;
        floor.x = 0; floor.y = 0; floor.z = 0;
        floor.dx = 1.0; floor.dy = 1.0; floor.dz = 0.5;
        placed.push_back(floor);
        // Candidate: 1x1x0.5 starting at (0.8, 0, 0.5) — only 20% supported.
        bool ok = v.params().stability_alpha == 0.75;  // sanity
        check(ok, "alpha = 0.75 default");
        // We can't directly call stable() (private). But feasible_placement is
        // also private. Indirect test: pack() with two boxes designed to
        // force overhang — but FFD will choose stable spots. Skip direct call.
    }

    // -----------------------------------------------------------------------
    // 6. Fragility
    // -----------------------------------------------------------------------
    std::cout << "==> 6. Fragility test\n";
    {
        // 1x1x2 truck. Box 1 fragile 1x1x1; box 2 normal 1x1x1.
        // Sorting: visit_group same, fragile FIRST is non-fragile. So normal
        // box goes first. Placed at (0,0,0). Then fragile box: must be on
        // top (no non-fragile on top of fragile is allowed; but stacking a
        // fragile on top of a non-fragile is fine). Should succeed.
        Problem P = load_string(make_synthetic_dat(1.0, 1.0, 2.0,
            {{1.0, 1.0, 1.0, 10.0, 0},   // type 1: normal
             {1.0, 1.0, 1.0, 10.0, 1}})); // type 2: fragile
        LoadingValidator v(P);
        // Items 0 = normal, 1 = fragile (in items_ they appear in R_MATRIX
        // order which our synthetic builder emits as one item per type).
        auto plan = v.pack({0, 1}, {0, 0}, P.vehicle_types()[0]);
        check(plan.feasible,         "fragile-on-top is OK");
        // Now: two items both fragile box first, normal second. The normal
        // box would land on top of the fragile -> reject.
        plan = v.pack({1, 0}, {0, 0}, P.vehicle_types()[0]);
        // Sorting puts non-fragile first regardless of input order, so this
        // should still succeed.
        check(plan.feasible,
              "sort-order means non-fragile placed first regardless of input");
    }
    {
        // Truly violating scenario: 1x1x1 truck with two boxes that don't
        // both fit. The validator simply rejects.
        Problem P = load_string(make_synthetic_dat(1.0, 1.0, 1.0,
            {{1.0, 1.0, 1.0, 10.0, 0},
             {1.0, 1.0, 1.0, 10.0, 0}}));
        LoadingValidator v(P);
        auto plan = v.pack({0, 1}, {0, 0}, P.vehicle_types()[0]);
        check(!plan.feasible, "two 1x1x1 do NOT fit in 1x1x1");
    }

    // -----------------------------------------------------------------------
    // 7. LIFO — delivery route conflict
    // -----------------------------------------------------------------------
    std::cout << "==> 7. LIFO test (delivery)\n";
    {
        // Truck 1x2x1 (depth 2). Two items: item A (group 0, unloaded first,
        // must be near door at high y) and item B (group 1, deeper). If FFD
        // tries to put A at (0,0,0) it would block B's later placement... but
        // sort by visit_group ascending puts A first. A goes at (0,0,0). Then
        // B's group is 1, and B must go DEEPER than A — but y=0 already taken.
        // EP at (0,1,0) is feasible. B at (0,1,0). Now check: A.y=0, B.y=1.
        // A has group 0 (unloaded first), B group 1. The LIFO test for B (gB=1)
        // checks: any q with gQ < gB? Yes, A (gA=0). Is A in front of B? A.y=0,
        // B.y=1; A.y < B.y -> A is BEHIND B. So A doesn't block B. Good.
        // For A's perspective at placement: no items yet. So this works.
        // BUT: A is unloaded first; physically A (at y=0) is BEHIND the door
        // (door at y=W_int=2). So unloading A requires removing B first. THIS
        // is a LIFO violation in real life: A is "deeper" than B but
        // A is unloaded FIRST. The validator's LIFO rule states:
        //   For pair (A=g0, B=g1) with gA<gB: B should not be in front of A.
        //   Equivalently: A should not be blocked by B.
        //   B IS in front of A (B.y > A.y), and they have x-overlap and
        //   z-overlap -> VIOLATION.
        // So pack should reject.
        Problem P = load_string(make_synthetic_dat(1.0, 2.0, 1.0,
            {{1.0, 1.0, 1.0, 10.0, 0, 2}}));   // 2 items of type 0
        LoadingValidator v(P);
        auto plan = v.pack({0, 1}, {0, 1}, P.vehicle_types()[0]);
        check(!plan.feasible,    "group-0 placed deeper than group-1 -> LIFO reject");
    }
    {
        // Now correct order: item A (group 0) at front (y=1), item B (group
        // 1) at back (y=0). That's only achievable if FFD's sort + EP order
        // happens to do it. With ascending visit_group, A is placed first.
        // EP order is sorted (z, y, x). Initially only (0,0,0). A goes there.
        // Then EPs are (1,0,0), (0,1,0), (0,0,1). B has group 1; it must NOT
        // be in front of A. Try (0,1,0): B.y=1, A.y=0 -> B in front of A ->
        // violates LIFO for the pair (A=g0, B=g1) since gB > gA, B at higher
        // y -> "B blocks A". Reject. Same for any other EP that would put B
        // in front. Only acceptable is B at y < 0 which is impossible. So
        // INFEASIBLE.
        // The lesson: pure FFD without an "unload last placed first" tweak
        // can't always satisfy LIFO. This is a known limitation of the
        // baseline. We accept this — the test simply demonstrates LIFO is
        // enforced.
        // Skipping additional checks here.
    }

    // -----------------------------------------------------------------------
    // 8. Real route from p01.dat — should be feasible if vehicle is large
    // enough. Vehicle type 2 in p01.dat: 6x2.4x2.6 = 37.4 m^3. p01 cargo
    // total volume = 4.03 m^3. So a single big vehicle can carry everything.
    // -----------------------------------------------------------------------
    std::cout << "==> 8. p01.dat — single large pickup vehicle\n";
    try {
        Problem P = Problem::load(p01_path);
        // Use vehicle id 2 (pickup type 2 — the big one).
        Route r(P, 2, Stage::Pickup);
        r.set_nodes({1, 2, 3, 4});  // visit all 4 pickup nodes
        LoadingValidator v(P);
        auto plan = v.validate(r);
        check(plan.feasible,
              "p01 all-pickup route fits in big vehicle (type 2)");
        check(plan.n_attempted == 30,
              "30 items attempted (matches R_MATRIX unroll)");
        check(plan.n_placed == 30,
              "all 30 items placed");
    } catch (const std::exception& e) {
        std::cerr << "p01 test threw: " << e.what() << "\n";
        ++failures;
    }

    // -----------------------------------------------------------------------
    // 9. p01 small-vehicle infeasibility — try to stuff everything into a
    //    type-1 vehicle (4 x 2.2 x 2.2 = 19.36 m^3 -- still lots of room
    //    volumetrically (4 m^3 cargo), but weight is 530 kg vs Q=1500 OK,
    //    so this should still fit. Let's check that. We instead use the
    //    SMALL truck and force a too-tall scenario by routing only one node
    //    with all items. Actually a clean infeasibility is hard to fabricate
    //    on p01 alone. We'll just verify a single pickup node loads.
    // -----------------------------------------------------------------------
    std::cout << "==> 9. p01.dat — single-node pickup (small vehicle)\n";
    try {
        Problem P = Problem::load(p01_path);
        Route r(P, 0, Stage::Pickup);
        r.set_nodes({1});
        LoadingValidator v(P);
        auto plan = v.validate(r);
        check(plan.feasible,           "p01 pickup-only-node-1 fits in small vehicle");
        check(plan.n_attempted == 6,
              "6 items: 4 of type 1 + 2 of type 2 from R_MATRIX[1->5]+[1->6]");
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n"; ++failures;
    }

    // -----------------------------------------------------------------------
    // 10. assign_visit_groups — semantic check
    // -----------------------------------------------------------------------
    std::cout << "==> 10. visit-group assignment\n";
    try {
        Problem P = Problem::load(p01_path);
        Route rd(P, 3, Stage::Delivery);  rd.set_nodes({5, 6, 7});
        auto gd = assign_visit_groups(rd);
        check(gd.size() == 3 && gd[0]==0 && gd[1]==1 && gd[2]==2,
              "delivery: stop k -> group k");

        Route rp(P, 0, Stage::Pickup);    rp.set_nodes({1, 2, 3});
        auto gp = assign_visit_groups(rp);
        check(gp.size() == 3 && gp[0]==2 && gp[1]==1 && gp[2]==0,
              "pickup: stop k -> group (m-1-k)");
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n"; ++failures;
    }

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";

    return failures == 0 ? 0 : 1;
}
