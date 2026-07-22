// Aggressive search on paper32 — try several parameter configs to push down Z.
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"

#include <iomanip>
#include <iostream>
#include <vector>

using namespace acoalns;

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    struct Config {
        std::string label;
        int n_ants;
        int max_iter;
        double ls_prob;
        double w_op;
        double theta0;
    };

    std::vector<Config> configs = {
        {"baseline",            5,   100, 0.30, 1.0, 0.05},
        {"more_ants",          30,   200, 0.30, 1.0, 0.05},
        {"high_LS",             10,  300, 1.00, 1.0, 0.05},
        {"high_threshold",      10,  500, 0.50, 1.0, 0.20},
        {"lock_in_fix",         10,  500, 0.50, 0.3, 0.20},   // w_op low
        {"all_buttons",         20, 1000, 0.80, 0.3, 0.30},
    };

    std::cout << std::left
              << std::setw(20) << "config"
              << std::setw(10) << "best_Z"
              << std::setw(10) << "mean_Z"
              << std::setw(10) << "wall(s)"
              << "\n";
    std::cout << std::string(60, '-') << "\n";

    for (const auto& c : configs) {
        const int n_seeds = 10;
        double best = 1e18;
        double sum  = 0;
        double tsum = 0;
        for (int s = 1; s <= n_seeds; ++s) {
            Solver::Params pp;
            pp.n_ants            = c.n_ants;
            pp.max_iter          = c.max_iter;
            pp.stagnation_limit  = c.max_iter;
            pp.time_budget_s     = 60.0;
            pp.ls_prob           = c.ls_prob;
            pp.w_op              = c.w_op;
            pp.accept_threshold_0 = c.theta0;
            pp.seed              = static_cast<uint64_t>(s);
            Solver solver(P, pp);
            Solution sol = solver.run();
            const auto& st = solver.stats();
            best = std::min(best, st.best_objective);
            sum  += st.best_objective;
            tsum += st.wall_clock_s;
        }
        std::cout << std::left
                  << std::setw(20) << c.label
                  << std::setw(10) << std::fixed << std::setprecision(2) << best
                  << std::setw(10) << (sum / n_seeds)
                  << std::setw(10) << (tsum / n_seeds)
                  << "\n";
    }

    return 0;
}
