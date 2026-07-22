// =============================================================================
// verify_paper_loading.cpp — Take paper Tablo 14's exact (x, y, z, rotation)
// placements for ONE failing route (P_V1 = pickup vehicle 1, C→E) and check
// each loading constraint INDIVIDUALLY.
//
// Goal: answer "is paper's loading plan actually feasible by our model's
// constraint definitions, or does paper have a hidden inconsistency?"
//
// Paper P_V1 placements (Tablo 14, for pickup vehicle 1 visiting C then E):
//   row | node | type | rot | x   | y  | z
//   ----|------|------|-----|-----|----|---
//    1  | C    |  1   |  1  |  10 |  0 |  0
//    2  | C    |  2   |  1  | 100 | 60 |  0   <-- fragile (type 2)
//    3  | C    |  1   |  1  | 160 |  0 |  0
//    4  | C    |  1   |  1  | 230 |  0 |  0
//    5  | C    |  1   |  1  | 300 |  0 |  0
//    6  | E    |  1   |  0  | 230 |  0 | 70
//    7  | E    |  1   |  0  | 230 | 70 | 70
//
// Coordinates and dimensions are in CENTIMETERS in paper. We convert to
// meters to match our paper32.dat units.
// =============================================================================
#include "acoalns/Problem.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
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

constexpr double EPS = 1e-6;

// Manual "placed item" struct
struct Placed {
    int    item_idx;     // index in our list (0..6)
    char   src;          // 'C' or 'E'
    int    box_type;     // 1 or 2
    bool   fragile;
    int    visit_group;  // C → 1, E → 0 (pickup convention)
    double x, y, z;      // origin in meters
    double dx, dy, dz;   // oriented dimensions in meters
    int    rotation;     // 0 = not rotated, 1 = rotated 90° around z
};

// Build paper's exact P_V1 placements
std::vector<Placed> build_paper_pv1() {
    // Box dims (m): type 1 = 1.40×0.70×0.70, type 2 = 1.20×0.60×0.70
    auto orient = [](int type, int rot) -> std::tuple<double,double,double> {
        double L = (type == 1) ? 1.40 : 1.20;
        double W = (type == 1) ? 0.70 : 0.60;
        double H = 0.70;
        if (rot == 1) std::swap(L, W);  // 90° around z swaps L and W
        return {L, W, H};
    };

    auto cm2m = [](double v) { return v / 100.0; };

    std::vector<Placed> v;

    // (item_idx, src, type, rot, x_cm, y_cm, z_cm)
    struct Spec { int idx; char src; int type; int rot; double x, y, z; };
    std::vector<Spec> spec = {
        {0, 'C', 1, 1,  10,  0,  0},
        {1, 'C', 2, 1, 100, 60,  0},   // fragile
        {2, 'C', 1, 1, 160,  0,  0},
        {3, 'C', 1, 1, 230,  0,  0},
        {4, 'C', 1, 1, 300,  0,  0},
        {5, 'E', 1, 0, 230,  0, 70},
        {6, 'E', 1, 0, 230, 70, 70},
    };
    for (const auto& s : spec) {
        auto [L, W, H] = orient(s.type, s.rot);
        Placed p;
        p.item_idx     = s.idx;
        p.src          = s.src;
        p.box_type     = s.type;
        p.fragile      = (s.type == 2);
        p.visit_group  = (s.src == 'C') ? 1 : 0;   // pickup: C(stop0)=group 1, E(stop1)=group 0
        p.x = cm2m(s.x); p.y = cm2m(s.y); p.z = cm2m(s.z);
        p.dx = L; p.dy = W; p.dz = H;
        p.rotation = s.rot;
        v.push_back(p);
    }
    return v;
}

// Strict 1D interval overlap (not just touching)
bool overlaps_1d(double a0, double a1, double b0, double b1) {
    return (a0 + EPS < b1) && (b0 + EPS < a1);
}

bool boxes_overlap(const Placed& a, const Placed& b) {
    return overlaps_1d(a.x, a.x + a.dx, b.x, b.x + b.dx) &&
           overlaps_1d(a.y, a.y + a.dy, b.y, b.y + b.dy) &&
           overlaps_1d(a.z, a.z + a.dz, b.z, b.z + b.dz);
}

}  // namespace

int main() {
    std::cout << "============================================================\n";
    std::cout << "  Verifying paper's P_V1 loading plan (pickup C->E)\n";
    std::cout << "  Vehicle type 1 = 3.70 x 1.87 x 1.93 m\n";
    std::cout << "============================================================\n\n";

    const double Lv = 3.70, Wv = 1.87, Hv = 1.93;
    const auto items = build_paper_pv1();

    // Print the placement for verification
    std::cout << "Paper's placements (converted to meters):\n";
    std::cout << std::left
              << std::setw(4) << "#"
              << std::setw(5) << "src"
              << std::setw(6) << "type"
              << std::setw(6) << "frag"
              << std::setw(7) << "group"
              << std::setw(8) << "rot"
              << std::setw(28) << "origin (x, y, z)"
              << std::setw(26) << "dims (dx, dy, dz)"
              << "\n";
    for (const auto& p : items) {
        std::cout << std::left
                  << std::setw(4) << p.item_idx
                  << std::setw(5) << p.src
                  << std::setw(6) << p.box_type
                  << std::setw(6) << (p.fragile ? "yes" : "no")
                  << std::setw(7) << p.visit_group
                  << std::setw(8) << p.rotation
                  << std::fixed << std::setprecision(2)
                  << "(" << p.x << ", " << p.y << ", " << p.z << ")  "
                  << "(" << p.dx << ", " << p.dy << ", " << p.dz << ")"
                  << "\n";
    }
    std::cout << "\n";

    // -----------------------------------------------------------------------
    // 1. GEOMETRY — every box must fit within the container [0, L]×[0, W]×[0, H]
    // -----------------------------------------------------------------------
    std::cout << ">>> Check 1 — GEOMETRY (every box within container)\n";
    bool all_in_container = true;
    for (const auto& p : items) {
        const double x_end = p.x + p.dx, y_end = p.y + p.dy, z_end = p.z + p.dz;
        const bool ok = (p.x >= -EPS) && (p.y >= -EPS) && (p.z >= -EPS)
                     && (x_end <= Lv + EPS)
                     && (y_end <= Wv + EPS)
                     && (z_end <= Hv + EPS);
        std::cout << "    Box " << p.item_idx
                  << "  origin=(" << p.x << "," << p.y << "," << p.z << ")"
                  << "  end=(" << x_end << "," << y_end << "," << z_end << ")"
                  << "  " << (ok ? "[ok]" : "[FAIL: out of container]") << "\n";
        if (!ok) all_in_container = false;
    }
    check(all_in_container, "all boxes within container bounds");

    // -----------------------------------------------------------------------
    // 2. NO OVERLAP (pairwise)
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 2 — NO OVERLAP (pairwise box intersection)\n";
    bool no_overlap = true;
    for (size_t i = 0; i < items.size(); ++i) {
        for (size_t j = i + 1; j < items.size(); ++j) {
            if (boxes_overlap(items[i], items[j])) {
                std::cout << "    Box " << i << " vs Box " << j
                          << "  [FAIL: overlap detected]\n";
                no_overlap = false;
            }
        }
    }
    if (no_overlap)
        std::cout << "    All " << items.size() * (items.size() - 1) / 2
                  << " pairs are disjoint  [ok]\n";
    check(no_overlap, "no two boxes overlap");

    // -----------------------------------------------------------------------
    // 3. STABILITY (≥75% of bottom face supported)
    //    Floor counts as support; a placed box's top face counts where it
    //    overlaps the new box's bottom face.
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 3 — STABILITY (>= 75% of bottom area supported)\n";
    bool all_stable = true;
    for (const auto& p : items) {
        const double base_area = p.dx * p.dy;
        if (p.z <= EPS) {
            // On floor → fully supported
            std::cout << "    Box " << p.item_idx << "  on floor (z=0)  [ok]\n";
            continue;
        }
        // Sum overlap area with top faces of placed boxes whose top z = p.z
        double covered = 0.0;
        std::vector<std::tuple<double,double,double,double>> support_rects;
        for (const auto& q : items) {
            if (&q == &p) continue;
            const double q_top = q.z + q.dz;
            if (std::fabs(q_top - p.z) > EPS) continue;
            const double rx0 = std::max(p.x,        q.x);
            const double ry0 = std::max(p.y,        q.y);
            const double rx1 = std::min(p.x + p.dx, q.x + q.dx);
            const double ry1 = std::min(p.y + p.dy, q.y + q.dy);
            if (rx0 + EPS < rx1 && ry0 + EPS < ry1) {
                support_rects.push_back({rx0, ry0, rx1, ry1});
            }
        }
        // Compute union area by coordinate compression
        std::vector<double> xs, ys;
        for (const auto& r : support_rects) {
            xs.push_back(std::get<0>(r));
            xs.push_back(std::get<2>(r));
            ys.push_back(std::get<1>(r));
            ys.push_back(std::get<3>(r));
        }
        std::sort(xs.begin(), xs.end()); xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
        std::sort(ys.begin(), ys.end()); ys.erase(std::unique(ys.begin(), ys.end()), ys.end());
        for (size_t i = 0; i + 1 < xs.size(); ++i)
            for (size_t j = 0; j + 1 < ys.size(); ++j) {
                const double cx = 0.5 * (xs[i] + xs[i+1]);
                const double cy = 0.5 * (ys[j] + ys[j+1]);
                for (const auto& r : support_rects) {
                    if (cx > std::get<0>(r) - EPS && cx < std::get<2>(r) + EPS &&
                        cy > std::get<1>(r) - EPS && cy < std::get<3>(r) + EPS) {
                        covered += (xs[i+1] - xs[i]) * (ys[j+1] - ys[j]);
                        break;
                    }
                }
            }
        const double frac = (base_area > 0) ? (covered / base_area) : 0;
        const bool ok = frac >= 0.75 - EPS;
        std::cout << "    Box " << p.item_idx
                  << "  base_area=" << base_area
                  << "  supported=" << covered
                  << "  fraction=" << std::fixed << std::setprecision(2) << (100*frac) << "%"
                  << "  " << (ok ? "[ok]" : "[FAIL: < 75%]") << "\n";
        if (!ok) all_stable = false;
    }
    check(all_stable, "every elevated box has >= 75% support");

    // -----------------------------------------------------------------------
    // 4. FRAGILITY (no non-fragile sitting on top of a fragile)
    //    "On top of A" = directly above A: bottom of B touches top of A AND
    //    X-Y projection overlap with A.
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 4 — FRAGILITY (no non-fragile on a fragile)\n";
    bool fragility_ok = true;
    for (const auto& A : items) {
        if (!A.fragile) continue;          // only check fragile A
        const double A_top = A.z + A.dz;
        for (const auto& B : items) {
            if (&A == &B || B.fragile) continue;
            // Is B directly on top of A?
            if (std::fabs(B.z - A_top) > EPS) continue;
            const bool overlap_x = overlaps_1d(A.x, A.x + A.dx, B.x, B.x + B.dx);
            const bool overlap_y = overlaps_1d(A.y, A.y + A.dy, B.y, B.y + B.dy);
            if (overlap_x && overlap_y) {
                std::cout << "    Box " << B.item_idx << " (non-fragile) is ON TOP OF Box "
                          << A.item_idx << " (fragile)  [FAIL]\n";
                fragility_ok = false;
            }
        }
    }
    if (fragility_ok)
        std::cout << "    No non-fragile is stacked on a fragile  [ok]\n";
    check(fragility_ok, "fragility constraint respected");

    // -----------------------------------------------------------------------
    // 5. LIFO / EASY-LOADING
    // For pickup [C, E]:  C(visited stop 0) -> group 1 (deeper), E(stop 1) -> group 0 (shallower).
    // Convention: door at Y = W_int. Lower group = closer to door.
    // For any pair (A, B) with X-Z projection overlap and gA < gB:
    //   require A.y >= B.y    (earlier-removed must be at higher Y, near door)
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 5 — LIFO / EASY-LOADING\n";
    std::cout << "    (door at y=W_int=" << Wv << "; group 0 = shallowest = high Y)\n";
    bool lifo_ok = true;
    for (size_t i = 0; i < items.size(); ++i) {
        for (size_t j = 0; j < items.size(); ++j) {
            if (i == j) continue;
            const auto& A = items[i];
            const auto& B = items[j];
            if (A.visit_group >= B.visit_group) continue;   // only pairs gA < gB
            const bool ox = overlaps_1d(A.x, A.x + A.dx, B.x, B.x + B.dx);
            const bool oz = overlaps_1d(A.z, A.z + A.dz, B.z, B.z + B.dz);
            if (!ox || !oz) continue;
            // Need A.y >= B.y (A unloaded earlier, must be in front)
            if (A.y + EPS < B.y) {
                std::cout << "    [FAIL] Box " << A.item_idx
                          << " (group " << A.visit_group << ", y=" << A.y << ")"
                          << " is BEHIND Box " << B.item_idx
                          << " (group " << B.visit_group << ", y=" << B.y << ")"
                          << "; XZ overlap exists\n";
                lifo_ok = false;
            }
        }
    }
    if (lifo_ok)
        std::cout << "    All cross-group XZ-overlapping pairs respect Y ordering  [ok]\n";
    check(lifo_ok, "LIFO/easy-loading constraint respected");

    // -----------------------------------------------------------------------
    // 6. WEIGHT — no individual weight info in paper. Skip (paper says model
    //    is volume-based).
    // -----------------------------------------------------------------------
    std::cout << "\n>>> Check 6 — WEIGHT — N/A (paper model is volume-based)\n";

    // -----------------------------------------------------------------------
    // 7. SUMMARY
    // -----------------------------------------------------------------------
    std::cout << "\n============================================================\n";
    std::cout << "  Result: " << (checks - failures) << " / " << checks
              << " constraints satisfied\n";
    if (failures == 0) {
        std::cout << "  CONCLUSION: Paper's P_V1 loading plan is FULLY FEASIBLE\n";
        std::cout << "  by every constraint definition in our model.\n";
        std::cout << "\n  This means our greedy EP-FFD MISSES this configuration.\n";
        std::cout << "  Paper's plan is correct; the gap is in our heuristic, not\n";
        std::cout << "  in our model. Adding backtracking or a smarter sort key\n";
        std::cout << "  would close this gap.\n";
    } else {
        std::cout << "  CONCLUSION: " << failures << " constraint(s) violated\n";
        std::cout << "  by paper's plan. Either paper has an inconsistency, or\n";
        std::cout << "  our constraint definitions differ from the paper's.\n";
    }
    std::cout << "============================================================\n";
    return failures == 0 ? 0 : 1;
}
