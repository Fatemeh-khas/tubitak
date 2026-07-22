// =============================================================================
// ep_backtrack_routes.cpp
//
// Per-route audit of paper32's 4 EP-FFD-failing routes: P_V1, P_V2, D_V2, D_V3.
// For each route, run unbounded backtracking on the ORIGINAL 3-EP rule and
// answer:  Is the route's EP-FFD failure Mode 1 (greedy lock-in, curable by
// backtracking) or Mode 2 (EP-set restriction, requires widening)?
//
// USAGE:
//   ep_backtrack_routes [pv1|pv2|dv2|dv3|all] [node_budget]
// Defaults: all, budget = 200'000'000 (200M).
//
// Same constraint set as verify_full_paper.cpp: geometry, no-overlap,
// stability ≥75%, fragility, LIFO (X- or Y-axis OK).
// Same EP rule as the original EP-FFD: 3 corner spawns per placement;
// out-of-container + swallowed EPs filtered; deduplicated.
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <tuple>
#include <vector>

namespace {

constexpr double EPS = 1e-6;

struct Vehicle { double Lv, Wv, Hv; const char* tag; };
const Vehicle V_TYPE1{370.0, 187.0, 193.0, "V_TYPE1"};
const Vehicle V_TYPE2{217.0, 171.0, 155.0, "V_TYPE2"};

struct BoxDef {
    int  idx;
    char src;          // identification letter
    int  type;         // 1 or 2
    int  group;        // visit group
};

struct RouteSetup {
    std::string name;
    Vehicle     vehicle;
    std::vector<BoxDef> boxes;
};

RouteSetup setup_pv1() {
    return { "P_V1  (pickup X -> C -> E)", V_TYPE1, {
        {1,'C',1,1}, {2,'C',2,1}, {3,'C',1,1}, {4,'C',1,1}, {5,'C',1,1},
        {6,'E',1,0}, {7,'E',1,0}
    }};
}
RouteSetup setup_pv2() {
    return { "P_V2  (pickup X -> A -> F)", V_TYPE1, {
        {8,'A',1,1}, {9,'A',1,1}, {10,'A',1,1}, {11,'A',1,1}, {12,'A',1,1},
        {13,'F',2,0}, {14,'F',2,0}
    }};
}
RouteSetup setup_dv2() {
    return { "D_V2  (delivery X -> C' -> B')", V_TYPE1, {
        {19,'C',1,0}, {20,'C',1,0}, {21,'C',2,0},
        {22,'B',2,1}, {23,'B',2,1}, {24,'B',2,1},
        {25,'B',1,1}, {26,'B',1,1}
    }};
}
RouteSetup setup_dv3() {
    return { "D_V3  (delivery X -> F' -> E')", V_TYPE2, {
        {27,'F',2,0}, {28,'F',2,0}, {29,'E',1,1}, {30,'E',1,1}, {31,'E',1,1}
    }};
}

inline std::tuple<double,double,double> dims_of(int type, int rot) {
    double L = (type == 1) ? 140.0 : 120.0;
    double W = (type == 1) ?  70.0 :  60.0;
    double H = 70.0;
    if (rot == 1) std::swap(L, W);
    return {L, W, H};
}

struct Placed {
    int    idx, type, group, rot;
    double x, y, z, dx, dy, dz;
};

inline bool overlap1d(double a0, double a1, double b0, double b1) {
    return (a0 + EPS < b1) && (b0 + EPS < a1);
}
inline bool overlap3d(const Placed& a, const Placed& b) {
    return overlap1d(a.x, a.x+a.dx, b.x, b.x+b.dx)
        && overlap1d(a.y, a.y+a.dy, b.y, b.y+b.dy)
        && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
}
inline bool fits_container(const Placed& p, const Vehicle& v) {
    return p.x >= -EPS && p.y >= -EPS && p.z >= -EPS
        && p.x + p.dx <= v.Lv + EPS
        && p.y + p.dy <= v.Wv + EPS
        && p.z + p.dz <= v.Hv + EPS;
}
inline bool collides_any(const Placed& p, const std::vector<Placed>& placed) {
    for (const auto& q : placed) if (overlap3d(p, q)) return true;
    return false;
}
inline bool violates_fragility(const Placed& p, const std::vector<Placed>& placed) {
    if (p.type == 2) {
        const double pTop = p.z + p.dz;
        for (const auto& q : placed) {
            if (q.type == 2) continue;
            if (std::fabs(q.z - pTop) > EPS) continue;
            if (overlap1d(p.x, p.x+p.dx, q.x, q.x+q.dx) &&
                overlap1d(p.y, p.y+p.dy, q.y, q.y+q.dy)) return true;
        }
    }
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
        if (rx0 + EPS < rx1 && ry0 + EPS < ry1) rects.emplace_back(rx0, ry0, rx1, ry1);
    }
    if (rects.empty()) return true;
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

bool lifo_ok(const std::vector<Placed>& placed, char axis) {
    auto depth = [&](const Placed& b){ return axis=='x'? b.x : b.y; };
    auto overlap_o = [&](const Placed& a, const Placed& b) {
        if (axis == 'x') {
            return overlap1d(a.y, a.y+a.dy, b.y, b.y+b.dy)
                && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
        } else {
            return overlap1d(a.x, a.x+a.dx, b.x, b.x+b.dx)
                && overlap1d(a.z, a.z+a.dz, b.z, b.z+b.dz);
        }
    };
    for (const auto& A : placed) for (const auto& B : placed) {
        if (&A == &B) continue;
        if (A.group >= B.group) continue;
        if (!overlap_o(A, B)) continue;
        if (depth(A) + EPS < depth(B)) return false;
    }
    return true;
}

struct EP { double x, y, z; };
inline bool ep_inside_box(const EP& e, const Placed& b) {
    return e.x > b.x - EPS && e.x < b.x + b.dx - EPS
        && e.y > b.y - EPS && e.y < b.y + b.dy - EPS
        && e.z > b.z - EPS && e.z < b.z + b.dz - EPS;
}
void add_ep_unique(std::vector<EP>& set, const EP& e) {
    for (const auto& f : set)
        if (std::fabs(f.x - e.x) < EPS && std::fabs(f.y - e.y) < EPS &&
            std::fabs(f.z - e.z) < EPS) return;
    set.push_back(e);
}
std::vector<EP> spawn_eps(const std::vector<EP>& current, size_t used_index,
                         const Placed& b, const Vehicle& v,
                         const std::vector<Placed>& all_placed)
{
    std::vector<EP> next;
    next.reserve(current.size() + 3);
    for (size_t i = 0; i < current.size(); ++i)
        if (i != used_index) next.push_back(current[i]);
    const std::array<EP, 3> cand = {{
        {b.x + b.dx, b.y, b.z},
        {b.x, b.y + b.dy, b.z},
        {b.x, b.y, b.z + b.dz},
    }};
    for (const auto& c : cand) {
        if (c.x > v.Lv + EPS || c.y > v.Wv + EPS || c.z > v.Hv + EPS) continue;
        bool swallowed = false;
        for (const auto& p : all_placed) if (ep_inside_box(c, p)) { swallowed = true; break; }
        if (swallowed) continue;
        add_ep_unique(next, c);
    }
    return next;
}

struct Counters {
    uint64_t nodes = 0, tries = 0;
    uint64_t prune_geom = 0, prune_over = 0, prune_frag = 0, prune_supp = 0;
    uint64_t prune_lifo = 0, leaf_pass = 0;
    uint64_t budget = 0;
    bool budget_hit = false;
};

struct Result { bool ok = false; std::vector<Placed> placed; };

bool dfs(std::vector<bool>& used, std::vector<EP>& eps,
         std::vector<Placed>& placed, const Vehicle& v,
         const std::vector<BoxDef>& boxes,
         Counters& c, Result& out)
{
    if (c.nodes >= c.budget) { c.budget_hit = true; return false; }
    ++c.nodes;
    bool any = false;
    for (bool u : used) if (!u) { any = true; break; }
    if (!any) {
        if (lifo_ok(placed, 'x') || lifo_ok(placed, 'y')) {
            ++c.leaf_pass;
            out.ok = true; out.placed = placed;
            return true;
        }
        ++c.prune_lifo; return false;
    }
    for (size_t i = 0; i < used.size(); ++i) {
        if (used[i]) continue;
        const BoxDef& def = boxes[i];
        for (int rot : {0, 1}) {
            auto [dx, dy, dz] = dims_of(def.type, rot);
            for (size_t k = 0; k < eps.size(); ++k) {
                if (c.nodes >= c.budget) { c.budget_hit = true; return false; }
                ++c.tries;
                Placed p{def.idx, def.type, def.group, rot,
                         eps[k].x, eps[k].y, eps[k].z, dx, dy, dz};
                if (!fits_container(p, v))           { ++c.prune_geom; continue; }
                if (collides_any(p, placed))         { ++c.prune_over; continue; }
                if (violates_fragility(p, placed))   { ++c.prune_frag; continue; }
                if (insufficient_support(p, placed)) { ++c.prune_supp; continue; }
                used[i] = true;
                placed.push_back(p);
                std::vector<EP> eps_saved = eps;
                eps = spawn_eps(eps_saved, k, p, v, placed);
                if (dfs(used, eps, placed, v, boxes, c, out)) return true;
                eps = std::move(eps_saved);
                placed.pop_back();
                used[i] = false;
            }
        }
    }
    return false;
}

void run_one(const RouteSetup& r, uint64_t budget) {
    std::cout << "\n================================================================\n";
    std::cout << " Route: " << r.name << "\n";
    std::cout << " Vehicle: " << r.vehicle.tag << " ("
              << r.vehicle.Lv << " x " << r.vehicle.Wv << " x " << r.vehicle.Hv << " cm)\n";
    std::cout << " Items:   " << r.boxes.size() << "\n";
    std::cout << " Budget:  " << budget << " DFS nodes\n";
    std::cout << "----------------------------------------------------------------\n";

    std::vector<bool> used(r.boxes.size(), false);
    std::vector<EP> eps = { {0.0, 0.0, 0.0} };
    std::vector<Placed> placed;
    Counters c; c.budget = budget;
    Result out;

    auto t0 = std::chrono::steady_clock::now();
    bool found = dfs(used, eps, placed, r.vehicle, r.boxes, c, out);
    auto t1 = std::chrono::steady_clock::now();
    double sec = std::chrono::duration<double>(t1 - t0).count();

    std::cout << "  nodes=" << c.nodes
              << "  tries=" << c.tries
              << "  time=" << std::fixed << std::setprecision(4) << sec << "s\n";
    std::cout << "  pruned: geom=" << c.prune_geom
              << " over=" << c.prune_over
              << " frag=" << c.prune_frag
              << " supp=" << c.prune_supp
              << " lifo=" << c.prune_lifo
              << " leaf_pass=" << c.leaf_pass << "\n";
    if (found) {
        std::cout << "\n  >>> FEASIBLE packing FOUND  ->  MODE 1 (greedy lock-in) <<<\n";
        std::cout << "  ID  src  type  rot  g    pos (x,y,z)          dims\n";
        for (const auto& p : out.placed) {
            std::printf("  %-3d  %c    %-3d   %-3d  %-3d  (%6.1f,%6.1f,%6.1f)   (%5.1f,%5.1f,%5.1f)\n",
                        p.idx,
                        // find original src letter by idx
                        [&]{ for(const auto& b : r.boxes) if (b.idx==p.idx) return b.src; return '?'; }(),
                        p.type, p.rot, p.group, p.x, p.y, p.z, p.dx, p.dy, p.dz);
        }
    } else if (c.budget_hit) {
        std::cout << "\n  >>> BUDGET EXHAUSTED  ->  inconclusive (need more nodes) <<<\n";
    } else {
        std::cout << "\n  >>> NO feasible packing exists  ->  MODE 2 (EP-set restriction) <<<\n";
        std::cout << "  Every permutation x rotation x EP rejected under original 3-EP rule.\n";
    }
    std::cout << "================================================================\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string which = (argc >= 2) ? argv[1] : "all";
    uint64_t budget = (argc >= 3) ? std::stoull(argv[2]) : 200'000'000ULL;

    std::cout << "==========================================================================\n";
    std::cout << " EP-FFD exhaustive backtracking — paper32 4 failing routes audit\n";
    std::cout << " (Original 3-EP rule, full backtracking, all 5 constraints)\n";
    std::cout << "==========================================================================\n";

    if (which == "pv1" || which == "all") run_one(setup_pv1(), budget);
    if (which == "pv2" || which == "all") run_one(setup_pv2(), budget);
    if (which == "dv2" || which == "all") run_one(setup_dv2(), budget);
    if (which == "dv3" || which == "all") run_one(setup_dv3(), budget);

    std::cout << "\nDone.\n";
    return 0;
}
