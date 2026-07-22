// =============================================================================
// LocalSearch.cpp — coupledRelocate + routeEliminationLS + reverseSegmentLS
//                   + vehicleDowngradeLS (LS1) + mergeRoutesLS (LS2)
// =============================================================================
#include "acoalns/LocalSearch.h"

#include "acoalns/LoadingValidator.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <set>

namespace acoalns {

LocalSearch::LocalSearch(const Problem& p) : problem_(&p) {}
LocalSearch::LocalSearch(const Problem& p, const Params& params)
    : problem_(&p), params_(params) {}

namespace {

inline std::vector<Route>& routes_of(Solution& sol, Stage s) {
    return s == Stage::Pickup ? sol.pickup_routes() : sol.delivery_routes();
}

inline double vtvol(const VehicleType& vt) {
    return vt.L_int * vt.W_int * vt.H_int;
}

// Re-validate every used route in sol with EP-FFD. (Time-window feasibility
// is already maintained by Route's caches.)
bool all_loading_feasible(Solution& sol, LoadingValidator& lv) {
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && !lv.validate(r).feasible) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && !lv.validate(r).feasible) return false;
    return true;
}

// Refresh sol's cross-dock + objective + feasibility flag.
double refresh(Solution& sol) {
    sol.sync_cross_dock();
    sol.recompute_feasibility();
    return sol.compute_objective();
}

}  // namespace

// ---------------------------------------------------------------------------
// coupledRelocate
// ---------------------------------------------------------------------------
bool LocalSearch::coupledRelocate(Solution& sol) const {
    LoadingValidator lv(*problem_);
    bool any_improvement = false;

    int passes = 0;
    bool keep_going = true;
    while (keep_going && passes < params_.max_passes) {
        keep_going = false;
        ++passes;

        const double current_Z = refresh(sol);
        if (!sol.is_feasible()) return any_improvement;

        struct BestMove {
            Stage  s;
            int    ri, pi;
            int    rj, pj;
            int    node;
            double new_Z;
        };
        BestMove best{};
        bool   have_best = false;
        double best_dZ  = -params_.eps;   // strictly < 0 to accept

        for (Stage s : {Stage::Pickup, Stage::Delivery}) {
            const int n_routes = static_cast<int>(routes_of(sol, s).size());

            for (int ri = 0; ri < n_routes; ++ri) {
                const int route_size = routes_of(sol, s)[ri].size();
                for (int pi = 0; pi < route_size; ++pi) {
                    const int n = routes_of(sol, s)[ri].nodes()[pi];

                    // Snapshot once; we'll restore after each candidate.
                    Solution backup = sol;

                    for (int rj = 0; rj < n_routes; ++rj) {
                        const int target_size = routes_of(backup, s)[rj].size();
                        for (int pj = 0; pj <= target_size; ++pj) {
                            // Skip the no-op: re-inserting at the same place
                            // (when ri == rj, both pj == pi and pj == pi+1
                            // produce the same sequence after the remove).
                            if (rj == ri && (pj == pi || pj == pi + 1))
                                continue;

                            // Apply the candidate move on `sol` directly.
                            auto& rs = routes_of(sol, s);
                            rs[ri].remove(pi);
                            int adj_pj = (ri == rj && pj > pi) ? (pj - 1) : pj;
                            auto resp = rs[rj].check_add(adj_pj, n);
                            bool ok = resp.feasible;
                            Route trial;
                            if (ok) {
                                trial = rs[rj];
                                trial.apply(resp);
                                ok = lv.validate(trial).feasible;
                            }
                            if (!ok) {
                                sol = backup;
                                continue;
                            }
                            rs[rj].apply(resp);
                            const double new_Z = refresh(sol);

                            if (sol.is_feasible() && all_loading_feasible(sol, lv)) {
                                const double dZ = new_Z - current_Z;
                                if (dZ < best_dZ) {
                                    best_dZ   = dZ;
                                    best     = {s, ri, pi, rj, pj, n, new_Z};
                                    have_best = true;
                                    if (params_.first_improvement) {
                                        // leave sol as-is and exit early
                                        any_improvement = true;
                                        keep_going      = true;
                                        goto pass_done;
                                    }
                                }
                            }
                            sol = backup;   // rollback for the next candidate
                        }
                    }
                }
            }
        }

        if (have_best) {
            // Apply best move on sol.
            auto& rs = routes_of(sol, best.s);
            rs[best.ri].remove(best.pi);
            int adj_pj = (best.ri == best.rj && best.pj > best.pi)
                       ? (best.pj - 1) : best.pj;
            auto resp = rs[best.rj].check_add(adj_pj, best.node);
            rs[best.rj].apply(resp);
            refresh(sol);
            any_improvement = true;
            keep_going = true;
        }
        pass_done:;
    }
    return any_improvement;
}

// ---------------------------------------------------------------------------
// routeEliminationLS
// ---------------------------------------------------------------------------
bool LocalSearch::routeEliminationLS(Solution& sol) const {
    LoadingValidator lv(*problem_);
    bool any_improvement = false;

    int passes = 0;
    bool keep_going = true;
    while (keep_going && passes < params_.max_passes) {
        keep_going = false;
        ++passes;

        for (Stage s : {Stage::Pickup, Stage::Delivery}) {
            const auto& rs_const = routes_of(sol, s);
            // Sort indices by route size ascending (skip empties)
            std::vector<int> order;
            for (size_t i = 0; i < rs_const.size(); ++i)
                if (!rs_const[i].empty()) order.push_back(static_cast<int>(i));
            std::sort(order.begin(), order.end(),
                      [&](int a, int b){ return rs_const[a].size() < rs_const[b].size(); });

            for (int ci : order) {
                Solution backup = sol;
                const double old_Z = refresh(backup);

                auto& rs = routes_of(sol, s);
                if (rs[ci].empty()) continue;

                // Snapshot the candidate's nodes; clear it.
                std::vector<int> nodes_to_move = rs[ci].nodes();
                rs[ci].set_nodes({});

                bool all_placed = true;
                for (int n : nodes_to_move) {
                    auto& rs_in = routes_of(sol, s);
                    double best_delta = std::numeric_limits<double>::infinity();
                    int    best_rj = -1;
                    AddRemoveResponse best_resp;
                    for (size_t rj = 0; rj < rs_in.size(); ++rj) {
                        if (static_cast<int>(rj) == ci) continue;
                        for (int pj = 0; pj <= rs_in[rj].size(); ++pj) {
                            auto resp = rs_in[rj].check_add(pj, n);
                            if (!resp.feasible) continue;
                            Route trial = rs_in[rj];
                            trial.apply(resp);
                            if (!lv.validate(trial).feasible) continue;
                            if (resp.delta_distance < best_delta) {
                                best_delta = resp.delta_distance;
                                best_rj    = static_cast<int>(rj);
                                best_resp  = resp;
                            }
                        }
                    }
                    if (best_rj < 0) {
                        all_placed = false;
                        break;
                    }
                    rs_in[best_rj].apply(best_resp);
                }

                if (!all_placed) {
                    sol = backup;
                    continue;
                }
                const double new_Z = refresh(sol);
                if (!sol.is_feasible() || new_Z >= old_Z - params_.eps) {
                    sol = backup;
                    continue;
                }
                any_improvement = true;
                keep_going      = true;
                break;     // restart the per-stage scan because indices
                           // changed (an empty route opened up)
            }
            if (keep_going) break;
        }
    }
    return any_improvement;
}

// ---------------------------------------------------------------------------
// reverseSegmentLS: try reversing contiguous segments of each route. This is
// crucial for ASYMMETRIC cost matrices because the same set of nodes visited
// in opposite order can have very different total cost (e.g. on real road
// networks where d(A->B) != d(B->A)).
// ---------------------------------------------------------------------------
bool LocalSearch::reverseSegmentLS(Solution& sol) const {
    LoadingValidator lv(*problem_);
    bool any_improvement = false;

    int passes = 0;
    bool keep_going = true;
    while (keep_going && passes < params_.max_passes) {
        keep_going = false;
        ++passes;

        const double current_Z = refresh(sol);
        if (!sol.is_feasible()) return any_improvement;

        struct BestMove {
            Stage  s;
            int    r, lo, hi;
            std::vector<int> reversed;
            double new_Z;
        };
        BestMove best{};
        bool   have_best = false;
        double best_dZ  = -params_.eps;

        for (Stage s : {Stage::Pickup, Stage::Delivery}) {
            auto& rs = routes_of(sol, s);
            for (size_t r = 0; r < rs.size(); ++r) {
                const int sz = rs[r].size();
                if (sz < 2) continue;
                // Try every (lo, hi) pair with lo < hi
                for (int lo = 0; lo < sz - 1; ++lo) {
                    for (int hi = lo + 1; hi < sz; ++hi) {
                        std::vector<int> cand = rs[r].nodes();
                        std::reverse(cand.begin() + lo, cand.begin() + hi + 1);
                        Route trial(*problem_, rs[r].vehicle_id(), s);
                        trial.set_t_start(rs[r].t_start());
                        trial.set_nodes(cand);
                        if (!trial.is_feasible()) continue;
                        if (!lv.validate(trial).feasible) continue;
                        // Apply tentatively to sol, sync, evaluate
                        Solution backup = sol;
                        rs[r] = trial;  // local mutation
                        const double new_Z = refresh(sol);
                        if (sol.is_feasible() &&
                            new_Z < current_Z + best_dZ) {
                            best_dZ   = new_Z - current_Z;
                            best     = {s, (int)r, lo, hi, cand, new_Z};
                            have_best = true;
                        }
                        sol = backup;
                    }
                }
            }
        }

        if (have_best) {
            auto& rs = routes_of(sol, best.s);
            std::vector<int> reversed = rs[best.r].nodes();
            std::reverse(reversed.begin() + best.lo,
                         reversed.begin() + best.hi + 1);
            rs[best.r].set_nodes(reversed);
            refresh(sol);
            any_improvement = true;
            keep_going = true;
        }
    }
    return any_improvement;
}

// ---------------------------------------------------------------------------
// LS1 — vehicleDowngradeLS
// For every used route, try replacing its vehicle with a smaller UNUSED
// vehicle that still holds the route's demand. Accept the swap if the full
// objective strictly drops (a smaller vehicle has a lower fixed cost).
//
// Only route r's vehicle changes, so only route r's loading can change — and
// it is validated below before the swap. Every OTHER route is untouched, so
// we do NOT re-run EP-FFD over the whole solution (that was the hot-path
// bottleneck); time feasibility is rechecked via sol.is_feasible() because a
// pickup change can shift delivery cross-dock starts.
// ---------------------------------------------------------------------------
bool LocalSearch::vehicleDowngradeLS(Solution& sol) const {
    LoadingValidator lv(*problem_);
    const Problem&   P = *problem_;
    bool any_improvement = false;

    int  passes = 0;
    bool keep_going = true;
    while (keep_going && passes < params_.max_passes) {
        keep_going = false;
        ++passes;

        double Z0 = refresh(sol);
        if (!sol.is_feasible()) return any_improvement;

        for (Stage s : {Stage::Pickup, Stage::Delivery}) {
            auto& rs = routes_of(sol, s);
            for (size_t r = 0; r < rs.size(); ++r) {
                if (rs[r].empty()) continue;
                const VehicleType curvt = rs[r].vehicle_type();
                const double need_w = rs[r].total_weight();
                const double need_v = rs[r].total_volume();

                std::set<int> used;
                for (const auto& rr : rs) used.insert(rr.vehicle_id());

                std::vector<int> cands;
                for (const auto& veh : P.fleet()) {
                    if (veh.stage != s)     continue;
                    if (used.count(veh.id)) continue;
                    const VehicleType& vt = P.vehicle_types()[veh.type_id];
                    const bool smaller = vt.Q <= curvt.Q && vtvol(vt) <= vtvol(curvt) &&
                                         (vt.Q < curvt.Q || vtvol(vt) < vtvol(curvt));
                    if (smaller && vt.Q + 1e-9 >= need_w && vtvol(vt) + 1e-9 >= need_v)
                        cands.push_back(veh.id);
                }
                std::sort(cands.begin(), cands.end(), [&](int a, int b) {
                    return P.vehicle_types()[P.fleet()[a].type_id].f_cost
                         < P.vehicle_types()[P.fleet()[b].type_id].f_cost;
                });

                for (int vid : cands) {
                    Route down(P, vid, s);
                    down.set_t_start(rs[r].t_start());
                    down.set_nodes(rs[r].nodes());
                    if (!down.is_feasible())         continue;
                    if (!lv.validate(down).feasible) continue;

                    Solution backup = sol;
                    rs[r] = down;
                    const double Zn = refresh(sol);
                    if (sol.is_feasible() && Zn < Z0 - params_.eps) {
                        any_improvement = true;
                        keep_going      = true;
                        Z0              = Zn;
                        break;          // first-improvement for this route
                    }
                    sol = backup;
                }
            }
        }
    }
    return any_improvement;
}

// ---------------------------------------------------------------------------
// LS2 — mergeRoutesLS
// Merge two used routes (same stage) into one. Two node orderings (A+B, B+A)
// and the two routes' vehicles are tried; a cheap capacity prefilter skips
// vehicles that cannot hold the combined demand. The merged route is the only
// route whose loading changes, so we validate just it (others are untouched);
// time feasibility is rechecked via sol.is_feasible(). The full objective must
// strictly drop (we save one fixed cost by emptying a vehicle).
// ---------------------------------------------------------------------------
bool LocalSearch::mergeRoutesLS(Solution& sol) const {
    LoadingValidator lv(*problem_);
    const Problem&   P = *problem_;
    bool any_improvement = false;

    int  passes = 0;
    bool keep_going = true;
    while (keep_going && passes < params_.max_passes) {
        keep_going = false;
        ++passes;

        const double Z0 = refresh(sol);
        if (!sol.is_feasible()) return any_improvement;

        bool done = false;
        for (Stage s : {Stage::Pickup, Stage::Delivery}) {
            auto& rs = routes_of(sol, s);
            for (size_t i = 0; i < rs.size() && !done; ++i) {
                if (rs[i].empty()) continue;
                for (size_t j = i + 1; j < rs.size() && !done; ++j) {
                    if (rs[j].empty()) continue;

                    const double cw = rs[i].total_weight() + rs[j].total_weight();
                    const double cv = rs[i].total_volume() + rs[j].total_volume();

                    const std::vector<int> A = rs[i].nodes();
                    const std::vector<int> B = rs[j].nodes();
                    std::vector<std::vector<int>> orders;
                    { auto ab = A; ab.insert(ab.end(), B.begin(), B.end()); orders.push_back(ab); }
                    { auto ba = B; ba.insert(ba.end(), A.begin(), A.end()); orders.push_back(ba); }

                    const int vehs[2] = { rs[i].vehicle_id(), rs[j].vehicle_id() };

                    for (const auto& seq : orders) {
                        for (int vid : vehs) {
                            const VehicleType& vt =
                                P.vehicle_types()[P.fleet()[vid].type_id];
                            if (vt.Q + 1e-9 < cw)       continue;   // capacity prefilter
                            if (vtvol(vt) + 1e-9 < cv)  continue;

                            Route m(P, vid, s);
                            m.set_t_start(0.0);
                            m.set_nodes(seq);
                            if (!m.is_feasible())         continue;
                            if (!lv.validate(m).feasible) continue;

                            Solution backup = sol;
                            rs[i] = m;
                            rs[j].set_nodes({});
                            const double Zn = refresh(sol);
                            if (sol.is_feasible() && Zn < Z0 - params_.eps) {
                                any_improvement = true;
                                keep_going      = true;
                                done            = true;
                                break;
                            }
                            sol = backup;
                        }
                        if (done) break;
                    }
                }
            }
            if (done) break;
        }
    }
    return any_improvement;
}

// ---------------------------------------------------------------------------
// apply: alternating sweep
// ---------------------------------------------------------------------------
bool LocalSearch::apply(Solution& sol) const {
    bool any = false;
    bool changed = true;
    int passes = 0;
    while (changed && passes < params_.max_passes) {
        ++passes;
        changed = false;
        if (params_.enable_coupled_relocate  && coupledRelocate(sol))    { any = true; changed = true; }
        if (params_.enable_reverse_segment   && reverseSegmentLS(sol))   { any = true; changed = true; }
        if (params_.enable_merge_routes      && mergeRoutesLS(sol))      { any = true; changed = true; }
        if (params_.enable_vehicle_downgrade && vehicleDowngradeLS(sol)) { any = true; changed = true; }
        if (params_.enable_route_elimination && routeEliminationLS(sol)) { any = true; changed = true; }
    }
    return any;
}

}  // namespace acoalns
