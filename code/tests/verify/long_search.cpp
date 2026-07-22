// Long search trying many seeds with extreme parameter combinations.
#include "acoalns/Problem.h"
#include "acoalns/Solver.h"
#include <iomanip>
#include <iostream>

using namespace acoalns;

int main(int argc, char** argv) {
    const std::string path = (argc > 1) ? argv[1] : "instances/paper32.dat";
    Problem P = Problem::load(path);

    double global_best = 1e18;
    int    best_seed = -1;
    std::string best_config;

    // Aggressive sweep — many seeds + many configs.
    struct Config {
        const char* name;
        double w_op;
        double theta0;
        double ls_prob;
    };
    std::vector<Config> configs = {
        {"low_pher",  0.0, 0.30, 0.7},
        {"high_div",  0.1, 0.50, 0.9},
        {"balanced",  0.5, 0.20, 0.5},
    };

    for (const auto& c : configs) {
        for (int seed = 1; seed <= 20; ++seed) {
            Solver::Params pp;
            pp.n_ants            = 8;
            pp.max_iter          = 300;
            pp.stagnation_limit  = 300;
            pp.time_budget_s     = 5.0;
            pp.ls_prob           = c.ls_prob;
            pp.w_op              = c.w_op;
            pp.accept_threshold_0 = c.theta0;
            pp.seed              = static_cast<uint64_t>(seed);
            Solver solver(P, pp);
            Solution sol = solver.run();
            const auto& st = solver.stats();
            if (st.best_objective < global_best) {
                global_best = st.best_objective;
                best_seed = seed;
                best_config = c.name;
                std::cout << "  [new best] config=" << c.name
                          << " seed=" << seed
                          << " Z=" << st.best_objective
                          << " wall=" << std::fixed << std::setprecision(2)
                          << st.wall_clock_s << "s\n";
            }
        }
    }

    std::cout << "\n========================================\n";
    std::cout << "GLOBAL BEST OVER 90 RUNS:\n";
    std::cout << "  Z = " << global_best << "\n";
    std::cout << "  config = " << best_config << "\n";
    std::cout << "  seed = " << best_seed << "\n";
    std::cout << "  paper optimum Z* = 1293\n";
    std::cout << "  gap = " << (global_best - 1293) << " ("
              << (100.0 * (global_best - 1293) / 1293) << "%)\n";

    return 0;
}
