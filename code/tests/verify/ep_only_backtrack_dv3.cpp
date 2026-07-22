// =============================================================================
// ep_only_backtrack_dv3.cpp
//
// PURPOSE
// -------
// Definitive empirical answer to the question:
//
//   "If EP-FFD is given UNLIMITED backtracking — i.e. it tries every
//    permutation of items, every orientation, every available extreme
//    point at every step — can it find ANY feasible packing for the
//    D_V3 route of the Cebeci & Samanlioglu (2024) paper?"
//
// This isolates Mode 1 (greedy lock-in, which we cure by exhaustive
// backtracking) from Mode 2 (EP-set restriction — the EP-rule itself
// is too narrow). If the answer is "no, even unbounded backtracking
// cannot find a feasible packing", then Mode 2 is structurally
// responsible for the D_V3 failure on this route — exactly as the
// theory predicts.
//
// INSTANCE
// --------
//   Vehicle: V_TYPE2 = 217 x 171 x 155 cm
//   5 boxes:
//      #27  F' fragile  type 2  g=0
//      #28  F' fragile  type 2  g=0
//      #29  E' nonfrag  type 1  g=1
//      #30  E' nonfrag  type 1  g=1
//      #31  E' nonfrag  type 1  g=1
//   Constraints: geometry, no-overlap, stability ≥ 75%, fragility,
//                LIFO (X- or Y-axis OK).
//
// EP RULE (UNCHANGED from original EP-FFD)
// ----------------------------------------
//   Initial EP set = { (0,0,0) }.
//   When a box of oriented size (dx,dy,dz) is placed at EP (x,y,z):
//     - The used EP is removed from the set.
//     - Three new EPs are added: (x+dx, y, z), (x, y+dy, z), (x, y, z+dz).
//     - Out-of-container EPs are filtered.
//     - Swallowed EPs (inside the newly placed box) are filtered.
//   No free positions, no MECR, no CPT projection.
//
// SEARCH
// ------
//   Full DFS: at every level, try every remaining item × every
//   orientation (0 or 1) × every EP currently in the set.
//   Incremental pruning: geometry, overlap, fragility-on-this-box,
//   stability-of-this-box. LIFO is checked at the end (cheap on 5
//   boxes; trying both axes).
//
// OUTPUT
// ------
//   If a feasible packing exists: print coordinates and how many DFS
//   nodes were explored.
//   If none exists: confirm with the total node count, time spent,
//   and the breakdown of where pruning fired.
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <tuple>
#include <vector>

namespace {

constexpr double EPS = 1e-6;

// ---- Vehicle ---------------------------------------------------------------
struct Vehicle { double Lv, Wv, Hv; };
const Vehicle V_TYPE2{217.0, 171.0, 155.0};

// ---- Box definition --------------------------------------------------------
struct BoxDef {
    int  idx;
    char src;          // 'F' or 'E' (only labels; F' = F, E' = E)
    int  type;         // 1 or 2
    int  group;        // visit group (0 = nearer door, 1 = deeper)
};

const std::array<BoxDef, 5> BOXES = {{
    {27, 'F', 2, 0},   // fragile
    {28, 'F', 2, 0},   // fragile
    {29, 'E', 1, 1},
    {30, 'E', 1, 1},
    {31, 'E', 1, 1},
}};

// type 1 (L,W,H) = (140,70,70); type 2 = (120,60,70). Rot 1 swaps L<->W.
inline std::tuple<double,double,double> dims_of(int type, int rot) {
    double L = (type == 1) ? 140.0 : 120.0;
    double W = (type == 1) ? 70.0  : 60.0;
    double H = 70.0;
    if (rot == 1) std::swap(L, W);
    return {L, W, H};
}

// ---- Placed box (with concrete coordinates) -------------------------------
struct Placed {
    int    idx;
    int    type;
    int    group;
    int    rot;
    double x, y, z;       // origin (bottom-front-left corner)
    double dx, dy, dz;    // oriented dimensions
};

// ---- 1D / 3D primitives ----------------------------------------------------
inline bool overlap1d(double a0, double a1, double b0, double b1) {
    return (a0 + EPS < b1) && (b0 + EPS < a1);
}
inline bool overlap3d(const Placed& a, const Placed& b) {
    return overlap1d(a.x, a.x+a.dx, b.x, b.x+b.dx)
        && overlap1d(a.y, a.y+a.dy, b.y, b.y+b.dy)
        && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
}

// ---- Incremental checks for "place this box now" --------------------------

inline bool fits_container(const Placed& p, const Vehicle& v) {
    return p.x >= -EPS && p.y >= -EPS && p.z >= -EPS
        && p.x + p.dx <= v.Lv + EPS
        && p.y + p.dy <= v.Wv + EPS
        && p.z + p.dz <= v.Hv + EPS;
}

// Does the new box collide with anyone already placed?
inline bool collides_any(const Placed& p, const std::vector<Placed>& placed) {
    for (const auto& q : placed)
        if (overlap3d(p, q)) return true;
    return false;
}

// Fragility check, considering BOTH directions involving the new box.
//  - If new is fragile (type 2) and an existing non-fragile sits on its top  -> violation
//  - If new is non-fragile (type 1) and it sits on an existing fragile box's top -> violation
inline bool violates_fragility(const Placed& p, const std::vector<Placed>& placed) {
    // case 1: new is fragile, check if any non-fragile already sits on top of p
    if (p.type == 2) {
        const double pTop = p.z + p.dz;
        for (const auto& q : placed) {
            if (q.type == 2) continue;
            if (std::fabs(q.z - pTop) > EPS) continue;
            if (overlap1d(p.x, p.x+p.dx, q.x, q.x+q.dx) &&
                overlap1d(p.y, p.y+p.dy, q.y, q.y+q.dy)) return true;
        }
    }
    // case 2: new is non-fragile, check if any fragile already sits below p
    if (p.type == 1) {
        for (const auto& q : placed) {
            if (q.type != 2) continue;
            const double qTop = q.z + q.dz;
            if (std::fabs(qTop - p.z) > EPS) continue;
            if (overlap1d(p.x, p.x+p.dx, q.x, q.x+q.dx) &&
                overlap1d(p.y, p.y+p.dy, q.y, q.y+q.dy)) return true;
        }
    }
    return false;
}

// Vertical support: the new box sits at z = p.z. If p.z == 0, it's on the floor
// and is fully supported. Otherwise we need ≥ 75% of its base area to be covered
// by the union of top faces of placed boxes at exactly z = p.z.
bool insufficient_support(const Placed& p, const std::vector<Placed>& placed, double alpha = 0.75) {
    if (p.z <= EPS) return false;
    const double base_area = p.dx * p.dy;
    if (base_area <= EPS) return false;

    std::vector<std::tuple<double,double,double,double>> rects;
    rects.reserve(placed.size());
    for (const auto& q : placed) {
        if (std::fabs(q.z + q.dz - p.z) > EPS) continue;
        const double rx0 = std::max(p.x, q.x);
        const double ry0 = std::max(p.y, q.y);
        const double rx1 = std::min(p.x + p.dx, q.x + q.dx);
        const double ry1 = std::min(p.y + p.dy, q.y + q.dy);
        if (rx0 + EPS < rx1 && ry0 + EPS < ry1)
            rects.emplace_back(rx0, ry0, rx1, ry1);
    }
    if (rects.empty()) return true;

    // coordinate compression for union-area
    std::vector<double> xs, ys;
    for (const auto& r : rects) {
        xs.push_back(std::get<0>(r)); xs.push_back(std::get<2>(r));
        ys.push_back(std::get<1>(r)); ys.push_back(std::get<3>(r));
    }
    std::sort(xs.begin(), xs.end()); xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
    std::sort(ys.begin(), ys.end()); ys.erase(std::unique(ys.begin(), ys.end()), ys.end());

    double covered = 0.0;
    for (size_t i = 0; i + 1 < xs.size(); ++i)
        for (size_t j = 0; j + 1 < ys.size(); ++j) {
            const double cx = 0.5 * (xs[i] + xs[i+1]);
            const double cy = 0.5 * (ys[j] + ys[j+1]);
            for (const auto& r : rects)
                if (cx > std::get<0>(r) - EPS && cx < std::get<2>(r) + EPS &&
                    cy > std::get<1>(r) - EPS && cy < std::get<3>(r) + EPS) {
                    covered += (xs[i+1] - xs[i]) * (ys[j+1] - ys[j]);
                    break;
                }
        }
    return (covered + EPS < alpha * base_area);
}

// LIFO check on a single axis. Pass if no violation found.
bool lifo_ok(const std::vector<Placed>& placed, char axis) {
    auto depth     = [&](const Placed& b) { return axis == 'x' ? b.x : b.y; };
    auto overlap_o = [&](const Placed& a, const Placed& b) {
        if (axis == 'x') {
            return overlap1d(a.y, a.y+a.dy, b.y, b.y+b.dy)
                && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
        } else {
            return overlap1d(a.x, a.x+a.dx, b.x, b.x+b.dx)
                && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
        }
    };
    for (const auto& A : placed)
        for (const auto& B : placed) {
            if (&A == &B) continue;
            if (A.group >= B.group) continue;
            if (!overlap_o(A, B)) continue;
            if (depth(A) + EPS < depth(B)) return false;
        }
    return true;
}

// ---- Extreme-point management (ORIGINAL 3-EP rule only) -------------------
struct EP { double x, y, z; };

inline bool ep_inside_box(const EP& e, const Placed& b) {
    return e.x > b.x - EPS && e.x < b.x + b.dx - EPS
        && e.y > b.y - EPS && e.y < b.y + b.dy - EPS
        && e.z > b.z - EPS && e.z < b.z + b.dz - EPS;
}

void add_ep_unique(std::vector<EP>& set, const EP& e) {
    for (const auto& f : set)
        if (std::fabs(f.x - e.x) < EPS && std::fabs(f.y - e.y) < EPS
            && std::fabs(f.z - e.z) < EPS) return;
    set.push_back(e);
}

std::vector<EP> spawn_eps(const std::vector<EP>& current,
                         size_t used_index,
                         const Placed& b,
                         const Vehicle& v,
                         const std::vector<Placed>& all_placed)
{
    std::vector<EP> next;
    next.reserve(current.size() + 3);
    for (size_t i = 0; i < current.size(); ++i) {
        if (i == used_index) continue;
        next.push_back(current[i]);
    }
    const std::array<EP, 3> candidates = {{
        {b.x + b.dx, b.y, b.z},
        {b.x, b.y + b.dy, b.z},
        {b.x, b.y, b.z + b.dz},
    }};
    for (const auto& c : candidates) {
        if (c.x > v.Lv + EPS || c.y > v.Wv + EPS || c.z > v.Hv + EPS) continue;
        // drop swallowed
        bool swallowed = false;
        for (const auto& p : all_placed) if (ep_inside_box(c, p)) { swallowed = true; break; }
        if (swallowed) continue;
        add_ep_unique(next, c);
    }
    return next;
}

// ---- DFS counters ---------------------------------------------------------
struct Counters {
    uint64_t nodes        = 0;   // dfs invocations
    uint64_t tries        = 0;   // (item, rot, ep) attempts
    uint64_t prune_geom   = 0;
    uint64_t prune_over   = 0;
    uint64_t prune_frag   = 0;
    uint64_t prune_supp   = 0;
    uint64_t prune_lifo   = 0;
    uint64_t leaf_pass    = 0;
};

// ---- Search ---------------------------------------------------------------
struct Result {
    bool ok = false;
    std::vector<Placed> placed;
};

bool dfs(std::vector<bool>& used,
         std::vector<EP>&   eps,
         std::vector<Placed>& placed,
         const Vehicle& v,
         Counters& c,
         Result& out)
{
    ++c.nodes;
    bool any_remaining = false;
    for (bool u : used) if (!u) { any_remaining = true; break; }
    if (!any_remaining) {
        // All 5 placed — verify LIFO (X or Y axis).
        if (lifo_ok(placed, 'x') || lifo_ok(placed, 'y')) {
            ++c.leaf_pass;
            out.ok = true;
            out.placed = placed;
            return true;
        }
        ++c.prune_lifo;
        return false;
    }

    for (size_t i = 0; i < used.size(); ++i) {
        if (used[i]) continue;
        const BoxDef& def = BOXES[i];
        // For type 2 dimensions (120,60,70) and type 1 (140,70,70) both
        // have distinct rot 0 vs rot 1 — try both.
        for (int rot : {0, 1}) {
            auto [dx, dy, dz] = dims_of(def.type, rot);
            for (size_t k = 0; k < eps.size(); ++k) {
                ++c.tries;
                Placed p{def.idx, def.type, def.group, rot,
                         eps[k].x, eps[k].y, eps[k].z, dx, dy, dz};
                if (!fits_container(p, v))            { ++c.prune_geom; continue; }
                if (collides_any(p, placed))          { ++c.prune_over; continue; }
                if (violates_fragility(p, placed))    { ++c.prune_frag; continue; }
                if (insufficient_support(p, placed))  { ++c.prune_supp; continue; }

                // Apply
                used[i] = true;
                placed.push_back(p);
                auto eps_next = spawn_eps(eps, k, p, v, placed);
                std::vector<EP> eps_saved = eps;
                eps = std::move(eps_next);

                if (dfs(used, eps, placed, v, c, out)) return true;

                // Undo
                eps = std::move(eps_saved);
                placed.pop_back();
                used[i] = false;
            }
        }
    }
    return false;
}

}  // namespace

int main() {
    std::cout << "================================================================\n";
    std::cout << " EP-FFD exhaustive backtracking — D_V3 (X -> F' -> E' -> X)\n";
    std::cout << " Vehicle V_TYPE2  =  217 x 171 x 155 cm   |   5 items\n";
    std::cout << " EP rule: original 3-EP only (no MECR, no free-grid, no CPT).\n";
    std::cout << "================================================================\n";

    Vehicle v = V_TYPE2;
    std::vector<bool> used(5, false);
    std::vector<EP> eps = { {0.0, 0.0, 0.0} };
    std::vector<Placed> placed;
    Counters c;
    Result out;

    auto t0 = std::chrono::steady_clock::now();
    bool found = dfs(used, eps, placed, v, c, out);
    auto t1 = std::chrono::steady_clock::now();
    double sec = std::chrono::duration<double>(t1 - t0).count();

    std::cout << "\n--- Search statistics ---\n";
    std::cout << "  DFS nodes explored   : " << c.nodes      << "\n";
    std::cout << "  (item,rot,ep) tries  : " << c.tries      << "\n";
    std::cout << "  Pruned by geometry   : " << c.prune_geom << "\n";
    std::cout << "  Pruned by overlap    : " << c.prune_over << "\n";
    std::cout << "  Pruned by fragility  : " << c.prune_frag << "\n";
    std::cout << "  Pruned by support    : " << c.prune_supp << "\n";
    std::cout << "  Pruned by LIFO       : " << c.prune_lifo << " (final-stage rejects)\n";
    std::cout << "  Leaves that passed   : " << c.leaf_pass  << "\n";
    std::cout << "  Wall time            : " << std::fixed << std::setprecision(4) << sec << " s\n";

    std::cout << "\n--- Verdict ---\n";
    if (found) {
        std::cout << "  >>> FEASIBLE packing FOUND <<<\n";
        std::cout << "  ID   src  type  rot  group   pos (x,y,z)         dims (dx,dy,dz)\n";
        for (const auto& p : out.placed) {
            std::printf("  %-4d %-4c %-4d  %-3d  %-5d  (%6.1f,%6.1f,%6.1f)   (%5.1f,%5.1f,%5.1f)\n",
                        p.idx, BOXES[ (size_t)std::distance(BOXES.begin(),
                            std::find_if(BOXES.begin(), BOXES.end(),
                                [&](const BoxDef& b){return b.idx==p.idx;}))].src,
                        p.type, p.rot, p.group, p.x, p.y, p.z, p.dx, p.dy, p.dz);
        }
        std::cout << "\n  This proves Mode-1 alone (greedy lock-in) explains the\n";
        std::cout << "  D_V3 EP-FFD failure: a feasible EP-rule packing exists,\n";
        std::cout << "  but the default greedy choice does not reach it.\n";
    } else {
        std::cout << "  >>> NO feasible packing exists under the original EP rule. <<<\n";
        std::cout << "  Every permutation × rotation × EP-choice tried, all rejected.\n";
        std::cout << "\n  CONCLUSION: The D_V3 failure is STRUCTURAL (Mode 2). Even\n";
        std::cout << "  with unbounded backtracking, the 3-EP corner-spawn rule\n";
        std::cout << "  cannot generate the candidate set required for feasibility.\n";
        std::cout << "  The only fix is to widen the EP-generation rule (CPT 6-EP,\n";
        std::cout << "  MECR, or free-position grid).\n";
    }
    std::cout << "================================================================\n";
    return found ? 0 : 1;
}
