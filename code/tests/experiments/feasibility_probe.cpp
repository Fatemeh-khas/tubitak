// =============================================================================
// feasibility_probe.cpp — "can the ACO-ALNS heuristic find ANY feasible
// solution for this instance?" harness, used for the MM-instance feasibility
// study (see vault: Mathematical Model / Feasibility_Analysis).
//
// For one instance it tries several seeds. Each seed is wrapped in try/catch so
// a constructor/solver exception (e.g. the known "SavingsInitializer: could not
// absorb orphan node N") is RECORDED rather than aborting the whole batch.
//
// Per-instance outcome (printed + appended to the CSV given by --csv):
//   FEASIBLE    : at least one seed produced a full-coverage, route-feasible
//                 solution; best_Z is the best objective among feasible seeds.
//   INFEASIBLE  : every seed ran but none yielded a feasible+covering solution.
//   ERROR       : every seed threw (construction failed); msg = first exception.
//
// CSV columns:
//   instance,n_pickup,n_delivery,seeds,feasible_seeds,error_seeds,status,best_Z,note
//
// Usage:
//   feasibility_probe <instance.dat> [n_seeds=5] [max_iter=80] [n_ants=10]
//                     [time_budget_s=15] [ls_prob=0.30] [--csv path] [--name NM]
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <fstream>
#include <iostream>
#include <limits>
#include <set>
#include <string>
#include <vector>

using namespace acoalns;

namespace {
bool full_coverage(const Solution& sol, const Problem& P) {
    std::set<int> served;
    for (const auto& r : sol.pickup_routes())   for (int n : r.nodes()) served.insert(n);
    for (const auto& r : sol.delivery_routes()) for (int n : r.nodes()) served.insert(n);
    for (int i = 1; i < P.n_nodes(); ++i) if (!served.count(i)) return false;
    return true;
}
bool route_feasible(const Solution& sol) {
    LoadingValidator lv(sol.problem());
    for (const auto& r : sol.pickup_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    for (const auto& r : sol.delivery_routes())
        if (!r.empty() && (!r.is_feasible() || !lv.validate(r).feasible)) return false;
    return true;
}
std::string csv_escape(const std::string& s) {
    if (s.find(',') == std::string::npos && s.find('"') == std::string::npos) return s;
    std::string out = "\"";
    for (char c : s) { if (c == '"') out += '"'; out += c; }
    out += '"';
    return out;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: " << argv[0]
                  << " <instance.dat> [n_seeds=5] [max_iter=80] [n_ants=10]"
                     " [time_budget_s=15] [ls_prob=0.30] [--csv path] [--name NM]\n";
        return 2;
    }
    const std::string path = argv[1];
    int    n_seeds   = 5;
    int    max_iter  = 80;
    int    n_ants    = 10;
    double time_bud  = 15.0;
    double ls_prob   = 0.30;
    std::string csv_path, name;

    // positional (until a flag) then flags
    int pos = 0;
    for (int i = 2; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--csv" && i + 1 < argc) { csv_path = argv[++i]; continue; }
        if (arg == "--name" && i + 1 < argc) { name = argv[++i]; continue; }
        switch (pos++) {
            case 0: n_seeds  = std::atoi(arg.c_str()); break;
            case 1: max_iter = std::atoi(arg.c_str()); break;
            case 2: n_ants   = std::atoi(arg.c_str()); break;
            case 3: time_bud = std::atof(arg.c_str()); break;
            case 4: ls_prob  = std::atof(arg.c_str()); break;
            default: break;
        }
    }
    if (name.empty()) {
        size_t s = path.find_last_of("/\\");
        size_t d = path.find_last_of('.');
        name = path.substr(s == std::string::npos ? 0 : s + 1,
                           (d == std::string::npos ? path.size() : d) -
                           (s == std::string::npos ? 0 : s + 1));
    }

    int n_pickup = -1, n_delivery = -1;
    int feasible_seeds = 0, error_seeds = 0, ran_seeds = 0;
    double best_Z = std::numeric_limits<double>::infinity();
    std::string first_error;

    // Load once (a parse error here is a hard failure for the whole instance).
    try {
        Problem P = Problem::load(path);
        n_pickup = P.n_pickup();
        n_delivery = P.n_delivery();

        for (int s = 1; s <= n_seeds; ++s) {
            try {
                Solver::Params pp;
                pp.n_ants = n_ants;
                pp.max_iter = max_iter;
                pp.time_budget_s = time_bud;
                pp.ls_prob = ls_prob;
                pp.seed = static_cast<uint64_t>(s);
                Solver solver(P, pp);
                Solution best = solver.run();
                ++ran_seeds;
                if (full_coverage(best, P) && route_feasible(best)) {
                    ++feasible_seeds;
                    if (solver.stats().best_objective < best_Z)
                        best_Z = solver.stats().best_objective;
                }
            } catch (const std::exception& e) {
                ++error_seeds;
                if (first_error.empty()) first_error = e.what();
            }
        }
    } catch (const std::exception& e) {
        first_error = std::string("LOAD: ") + e.what();
    }

    std::string status, note;
    if (feasible_seeds > 0) {
        status = "FEASIBLE";
    } else if (error_seeds == n_seeds && ran_seeds == 0) {
        status = "ERROR";
        note = first_error;
    } else {
        status = "INFEASIBLE";
        if (!first_error.empty()) note = std::string("partial errors: ") + first_error;
    }
    const std::string bestZ_str =
        (feasible_seeds > 0) ? std::to_string(best_Z) : "";

    std::cout << name << "  p=" << n_pickup << " d=" << n_delivery
              << "  status=" << status
              << "  feasible_seeds=" << feasible_seeds << "/" << n_seeds
              << "  error_seeds=" << error_seeds;
    if (feasible_seeds > 0) std::cout << "  best_Z=" << best_Z;
    if (!note.empty()) std::cout << "  note=" << note;
    std::cout << "\n";

    if (!csv_path.empty()) {
        std::ofstream f(csv_path, std::ios::app);
        f << csv_escape(name) << "," << n_pickup << "," << n_delivery << ","
          << n_seeds << "," << feasible_seeds << "," << error_seeds << ","
          << status << "," << bestZ_str << "," << csv_escape(note) << "\n";
    }
    return 0;
}
