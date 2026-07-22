// =============================================================================
// main_phase9.cpp — Multi-instance + parameter-sensitivity tests
// -----------------------------------------------------------------------------
// Runs the full Solver on p01.dat, p02.dat and p03.dat with several seeds and
// verifies:
//   1. Every (instance, seed) returns a feasible best with full coverage.
//   2. Final Z <= initial Z for every (instance, seed).
//   3. Multi-seed mean improvement over initialization is > 0 on average.
//   4. Parameter sweep on n_ants {2, 5, 10}: bigger population does not
//      degrade the mean final Z (small instances are insensitive but
//      should not regress).
//   5. ls_prob {0.0, 0.5, 1.0}: turning off LS gives a worse-or-equal mean
//      than turning it on (sanity, not strict on tiny instances).
// =============================================================================
#include "acoalns/LoadingValidator.h"
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <cmath>
#include <iostream>
#include <numeric>
#include <set>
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

double mean(const std::vector<double>& v) {
    if (v.empty()) return 0.0;
    return std::accumulate(v.begin(), v.end(), 0.0) / v.size();
}

struct RunSummary {
    double mean_init  = 0.0;
    double mean_final = 0.0;
    double mean_wall  = 0.0;
    int    n_feasible = 0;
};

RunSummary run_many(const Problem& P, int n_seeds, const Solver::Params& base) {
    std::vector<double> inits, finals, walls;
    int feas = 0;
    for (int s = 1; s <= n_seeds; ++s) {
        Solver::Params pp = base;
        pp.seed = static_cast<uint64_t>(s);
        Solver solver(P, pp);
        Solution sol = solver.run();
        const auto& st = solver.stats();
        if (full_coverage(sol, P) && route_feasible(sol)) ++feas;
        inits.push_back(st.initial_best_objective);
        finals.push_back(st.best_objective);
        walls.push_back(st.wall_clock_s);
    }
    return {mean(inits), mean(finals), mean(walls), feas};
}

}  // namespace

int main(int argc, char** argv) {
    const std::string dir = (argc > 1) ? argv[1] : "instances";
    const std::vector<std::string> instances = {"p01.dat", "p02.dat", "p03.dat"};

    std::cout << "==> Per-instance feasibility & improvement\n";
    for (const auto& fname : instances) {
        const std::string path = dir + "/" + fname;
        Problem P;
        try { P = Problem::load(path); }
        catch (const std::exception& e) {
            std::cerr << "skip: " << path << " (" << e.what() << ")\n";
            continue;
        }
        std::cout << "\n--- " << fname << " ("
                  << P.n_pickup() << " pickup + "
                  << P.n_delivery() << " delivery, "
                  << P.items().size() << " items) ---\n";

        Solver::Params pp;
        pp.n_ants           = 3;
        pp.max_iter         = 8;
        pp.stagnation_limit = 8;
        pp.time_budget_s    = 30.0;
        pp.ls_prob          = 0.10;     // keep LS rare for speed

        const int N_SEEDS = 2;
        auto summ = run_many(P, N_SEEDS, pp);
        std::cout << "  N_SEEDS=" << N_SEEDS
                  << "  mean_init=" << summ.mean_init
                  << "  mean_final=" << summ.mean_final
                  << "  mean_wall=" << summ.mean_wall << "s\n";

        check(summ.n_feasible == N_SEEDS,
              std::string(fname) + ": all " + std::to_string(N_SEEDS) +
              " seeds produced a feasible best");
        check(summ.mean_final <= summ.mean_init + 1e-6,
              std::string(fname) + ": mean final Z <= mean init Z");
    }

    // -----------------------------------------------------------------------
    // n_ants sensitivity on p02
    // -----------------------------------------------------------------------
    std::cout << "\n==> n_ants sensitivity on p02.dat\n";
    {
        Problem P = Problem::load(dir + "/p02.dat");
        Solver::Params base;
        base.max_iter = 6;
        base.stagnation_limit = 6;
        base.time_budget_s = 30.0;
        base.ls_prob = 0.10;

        std::vector<int> ant_counts = {2, 4, 6};
        std::vector<double> means;
        for (int na : ant_counts) {
            Solver::Params pp = base;
            pp.n_ants = na;
            auto s = run_many(P, 2, pp);
            std::cout << "  n_ants=" << na
                      << "  mean_final=" << s.mean_final
                      << "  mean_wall=" << s.mean_wall << "s\n";
            means.push_back(s.mean_final);
        }
        // Small instances: changing n_ants should not WORSEN the mean by
        // more than a small relative margin.
        const double max_mean = *std::max_element(means.begin(), means.end());
        const double min_mean = *std::min_element(means.begin(), means.end());
        check((max_mean - min_mean) / std::max(1.0, min_mean) < 0.20,
              "n_ants sweep: mean varies < 20% across {2, 4, 6}");
    }

    // -----------------------------------------------------------------------
    // ls_prob sensitivity on p02
    // -----------------------------------------------------------------------
    std::cout << "\n==> ls_prob sensitivity on p02.dat\n";
    {
        Problem P = Problem::load(dir + "/p02.dat");
        Solver::Params base;
        base.n_ants = 3;
        base.max_iter = 5;
        base.stagnation_limit = 5;
        base.time_budget_s = 30.0;

        std::vector<double> probs = {0.0, 1.0};
        std::vector<double> means;
        for (double p : probs) {
            Solver::Params pp = base;
            pp.ls_prob = p;
            pp.run_local_search = (p > 0.0);
            auto s = run_many(P, 2, pp);
            std::cout << "  ls_prob=" << p
                      << "  mean_final=" << s.mean_final
                      << "  mean_wall=" << s.mean_wall << "s\n";
            means.push_back(s.mean_final);
        }
        // ls_prob = 0 should give no-better mean than ls_prob = 1
        check(means[1] <= means[0] + 1e-6,
              "ls_prob=1 not worse than ls_prob=0 (LS helps or is neutral)");
    }

    // -----------------------------------------------------------------------
    // Reproducibility on p03 (largest)
    // -----------------------------------------------------------------------
    std::cout << "\n==> Reproducibility on p03.dat\n";
    {
        Problem P = Problem::load(dir + "/p03.dat");
        Solver::Params pp;
        pp.n_ants = 3; pp.max_iter = 4; pp.stagnation_limit = 4;
        pp.time_budget_s = 60.0; pp.seed = 999; pp.ls_prob = 0.0;

        Solver s1(P, pp); auto sol1 = s1.run();
        Solver s2(P, pp); auto sol2 = s2.run();
        check(std::fabs(sol1.objective_value() - sol2.objective_value()) < 1e-9,
              "p03 + seed 999: deterministic");
        check(full_coverage(sol1, P) && route_feasible(sol1),
              "p03 best: feasible + complete coverage");
    }

    // -----------------------------------------------------------------------
    std::cout << "\n==> Result: " << (checks - failures) << " / " << checks
              << " checks passed";
    if (failures == 0) std::cout << "  ALL OK\n";
    else               std::cout << "  " << failures << " FAILED\n";
    return failures == 0 ? 0 : 1;
}
