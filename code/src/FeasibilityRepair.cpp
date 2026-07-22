// =============================================================================
// FeasibilityRepair.cpp — R1 (vehicleUpgrade) + R2 (ejectReinsert)
// -----------------------------------------------------------------------------
// Performance note: these methods run on the ALNS hot path (every ant whose
// standard repair left a node unplaced), so they validate ONLY the routes they
// actually change with EP-FFD — never the whole solution — and bound the
// number of candidates they try.
// =============================================================================
#include "acoalns/FeasibilityRepair.h"

#include "acoalns/LoadingValidator.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <set>
#include <vector>

namespace acoalns {

FeasibilityRepair::FeasibilityRepair(const Problem& p) : problem_(&p) {}
FeasibilityRepair::FeasibilityRepair(const Problem& p, const Params& params)
    : problem_(&p), params_(params) {}

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int    kMaxMissing = 6;   // bail cheaply if a repair looks hopeless

inline std::vector<Route>& routes_of(Solution& sol, Stage s) {
    return s == Stage::Pickup ? sol.pickup_routes() : sol.delivery_routes();
}

inline double vtvol(const VehicleType& vt) {
    return vt.L_int * vt.W_int * vt.H_int;
}

std::set<int> used_ids(Solution& sol, Stage s) {
    std::set<int> u;
    for (const auto& r : routes_of(sol, s)) u.insert(r.vehicle_id());
    return u;
}

// Cheapest UNUSED vehicle of stage s that can hold (w, v); -1 if none.
int cheapest_free_vehicle(const Problem& P, Solution& sol, Stage s,
                          double w, double v) {
    auto used = used_ids(sol, s);
    int    best  = -1;
    double bestf = kInf;
    for (const auto& veh : P.fleet()) {
        if (veh.stage != s)        continue;
        if (used.count(veh.id))    continue;
        const VehicleType& vt = P.vehicle_types()[veh.type_id];
        if (vt.Q + 1e-9 < w)       continue;
        if (vtvol(vt) + 1e-9 < v)  continue;
        if (vt.f_cost < bestf) { bestf = vt.f_cost; best = veh.id; }
    }
    return best;
}

// Route-level time/weight/volume feasibility over all used routes (NO coverage
// and NO EP-FFD — coverage may be transiently incomplete during repair).
bool routes_time_ok(const Solution& sol) {
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && !r.is_feasible()) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && !r.is_feasible()) return false;
    return true;
}

// Insert `node` into the cheapest feasible (time + EP-FFD) position across all
// routes of stage s, optionally excluding one route index. Applies on success
// and returns the recipient route index; -1 on failure.
int insert_cheapest_idx(Solution& sol, Stage s, int node, int exclude,
                        LoadingValidator& lv) {
    auto&  rs    = routes_of(sol, s);
    double best  = kInf;
    int    br    = -1;
    AddRemoveResponse bresp;
    for (size_t r = 0; r < rs.size(); ++r) {
        if (static_cast<int>(r) == exclude) continue;
        for (int p = 0; p <= rs[r].size(); ++p) {
            auto resp = rs[r].check_add(p, node);
            if (!resp.feasible) continue;
            Route trial = rs[r];
            trial.apply(resp);
            if (!lv.validate(trial).feasible) continue;
            if (resp.delta_distance < best) {
                best = resp.delta_distance; br = static_cast<int>(r); bresp = resp;
            }
        }
    }
    if (br < 0) return -1;
    rs[br].apply(bresp);
    return br;
}

}  // namespace

// ---------------------------------------------------------------------------
// R1 — vehicleUpgrade
// For each route, try ONLY the cheapest larger unused vehicle, rebuild the
// route on it and insert `node`. Only the rebuilt route's loading changes, so
// just it is validated; time is rechecked at route level after the sync.
// ---------------------------------------------------------------------------
bool FeasibilityRepair::vehicleUpgrade(Solution& sol, Stage s, int node) const {
    LoadingValidator lv(*problem_, load_params_);
    const Problem&   P = *problem_;

    const int n_routes = static_cast<int>(routes_of(sol, s).size());
    for (int r = 0; r < n_routes; ++r) {
        const VehicleType curvt = routes_of(sol, s)[r].vehicle_type();

        // Cheapest larger UNUSED vehicle (≥ in both dims, strictly > in one).
        auto used = used_ids(sol, s);
        int    pick   = -1;
        double pickf  = kInf;
        for (const auto& veh : P.fleet()) {
            if (veh.stage != s)     continue;
            if (used.count(veh.id)) continue;
            const VehicleType& vt = P.vehicle_types()[veh.type_id];
            const bool larger = vt.Q >= curvt.Q && vtvol(vt) >= vtvol(curvt) &&
                                (vt.Q > curvt.Q || vtvol(vt) > vtvol(curvt));
            if (larger && vt.f_cost < pickf) { pickf = vt.f_cost; pick = veh.id; }
        }
        if (pick < 0) continue;

        Route up(P, pick, s);
        up.set_t_start(routes_of(sol, s)[r].t_start());
        up.set_nodes(routes_of(sol, s)[r].nodes());

        double best = kInf;
        AddRemoveResponse bresp;
        bool ok = false;
        for (int p = 0; p <= up.size(); ++p) {
            auto resp = up.check_add(p, node);
            if (!resp.feasible) continue;
            Route trial = up;
            trial.apply(resp);
            if (!lv.validate(trial).feasible) continue;
            if (resp.delta_distance < best) { best = resp.delta_distance; bresp = resp; ok = true; }
        }
        if (!ok) continue;

        up.apply(bresp);
        Route backup = routes_of(sol, s)[r];
        routes_of(sol, s)[r] = up;
        sol.sync_cross_dock();

        if (routes_time_ok(sol) && lv.validate(routes_of(sol, s)[r]).feasible)
            return true;

        routes_of(sol, s)[r] = backup;     // rollback
        sol.sync_cross_dock();
    }
    return false;
}

// ---------------------------------------------------------------------------
// R2 — ejectReinsert
// ---------------------------------------------------------------------------
bool FeasibilityRepair::ejectReinsert(Solution& sol, Stage s, int node) const {
    LoadingValidator lv(*problem_, load_params_);
    const Problem&   P = *problem_;

    // (A) Open an UNUSED vehicle as a fresh single-node route.
    {
        const int vid =
            cheapest_free_vehicle(P, sol, s, P.weight_at(node), P.volume_at(node));
        if (vid >= 0) {
            Route nr(P, vid, s);
            nr.set_t_start(0.0);
            nr.set_nodes({node});
            routes_of(sol, s).push_back(nr);
            sol.sync_cross_dock();
            if (routes_time_ok(sol) && lv.validate(routes_of(sol, s).back()).feasible)
                return true;
            routes_of(sol, s).pop_back();     // rollback
            sol.sync_cross_dock();
        }
    }

    // (B) Eject a node x from an existing route, place x on an unused/other
    //     vehicle to free room, then insert `node` into that route. Only the
    //     touched routes are EP-FFD-validated.
    const int n_routes = static_cast<int>(routes_of(sol, s).size());
    for (int r = 0; r < n_routes; ++r) {
        if (routes_of(sol, s)[r].empty()) continue;

        // Eject the largest-volume node (frees the most room).
        int kbest = -1; double vbest = -1.0;
        for (int p = 0; p < routes_of(sol, s)[r].size(); ++p) {
            const double vv = P.volume_at(routes_of(sol, s)[r].nodes()[p]);
            if (vv > vbest) { vbest = vv; kbest = p; }
        }
        if (kbest < 0) continue;
        const int x = routes_of(sol, s)[r].nodes()[kbest];

        Solution backup = sol;

        // Remove x from route r.
        routes_of(sol, s)[r].remove(kbest);

        // Insert `node` into route r at the cheapest feasible position.
        bool ins = false;
        {
            auto& rr = routes_of(sol, s)[r];
            double best = kInf;
            AddRemoveResponse bresp;
            for (int p = 0; p <= rr.size(); ++p) {
                auto resp = rr.check_add(p, node);
                if (!resp.feasible) continue;
                Route trial = rr;
                trial.apply(resp);
                if (!lv.validate(trial).feasible) continue;
                if (resp.delta_distance < best) { best = resp.delta_distance; bresp = resp; ins = true; }
            }
            if (ins) rr.apply(bresp);
        }
        if (!ins) { sol = backup; continue; }

        // Place x: prefer another existing route, else open an unused vehicle.
        int x_recip = insert_cheapest_idx(sol, s, x, /*exclude=*/r, lv);
        bool x_new  = false;
        if (x_recip < 0) {
            const int vid =
                cheapest_free_vehicle(P, sol, s, P.weight_at(x), P.volume_at(x));
            if (vid >= 0) {
                Route nx(P, vid, s);
                nx.set_t_start(0.0);
                nx.set_nodes({x});
                routes_of(sol, s).push_back(nx);
                x_new = true;
            }
        }
        if (x_recip < 0 && !x_new) { sol = backup; continue; }

        sol.sync_cross_dock();

        // Validate only the touched routes' loading (route r and x's recipient).
        bool load_ok = lv.validate(routes_of(sol, s)[r]).feasible;
        if (load_ok && x_recip >= 0)
            load_ok = lv.validate(routes_of(sol, s)[x_recip]).feasible;
        if (load_ok && x_new)
            load_ok = lv.validate(routes_of(sol, s).back()).feasible;

        if (routes_time_ok(sol) && load_ok)
            return true;

        sol = backup;     // rollback
    }
    return false;
}

// ---------------------------------------------------------------------------
// repair: orchestrate R1 then R2 for every unplaced customer node
// ---------------------------------------------------------------------------
bool FeasibilityRepair::repair(Solution& sol) const {
    const Problem& P = *problem_;

    std::vector<char> present(P.n_nodes(), 0);
    for (const auto& r : sol.pickup_routes())   for (int n : r.nodes()) present[n] = 1;
    for (const auto& r : sol.delivery_routes()) for (int n : r.nodes()) present[n] = 1;

    std::vector<std::pair<Stage, int>> missing;
    for (int id = 1; id < P.n_nodes(); ++id)
        if (!present[id]) missing.push_back({P.node(id).stage, id});

    // Too many holes → standard repair failed badly; bail cheaply.
    if (static_cast<int>(missing.size()) > kMaxMissing) return false;

    bool all_ok = true;
    for (auto [s, node] : missing) {
        bool placed = false;
        if (params_.enable_vehicle_upgrade) placed = vehicleUpgrade(sol, s, node);
        if (!placed && params_.enable_eject_reinsert) placed = ejectReinsert(sol, s, node);
        if (!placed) all_ok = false;
    }

    sol.sync_cross_dock();
    sol.recompute_feasibility();
    sol.compute_objective();
    return all_ok && sol.is_feasible();}

}  // namespace acoalns

