// =============================================================================
// PheromoneManager.cpp — Implementation of the ACO-ALNS pheromone bookkeeping
// =============================================================================
#include "acoalns/PheromoneManager.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <ostream>
#include <stdexcept>

namespace acoalns {

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------
PheromoneManager::PheromoneManager(const Problem& p, int n_destroy, int n_repair)
    : PheromoneManager(p, n_destroy, n_repair, Params()) {}

PheromoneManager::PheromoneManager(const Problem& p, int n_destroy, int n_repair,
                                   const Params& params)
    : problem_(&p),
      params_(params),
      n_destroy_(n_destroy),
      n_repair_(n_repair),
      n_nodes_(p.n_nodes()),
      tau_(2),
      op_destroy_phi_(n_destroy, 1.0),
      op_repair_phi_(n_repair, 1.0),
      op_destroy_score_(n_destroy, 1.0),
      op_repair_score_(n_repair, 1.0)
{
    if (n_destroy <= 0 || n_repair <= 0)
        throw std::invalid_argument("PheromoneManager: operator count must be > 0");
    tau_[0].assign(n_nodes_ * n_nodes_, 0.0);
    tau_[1].assign(n_nodes_ * n_nodes_, 0.0);
    set_tau_0(params_.tau_0 > 0.0 ? params_.tau_0 : 1.0);
}

// ---------------------------------------------------------------------------
// PheromoneProvider override
// ---------------------------------------------------------------------------
double PheromoneManager::tau(Stage s, int from_node, int to_node) const {
    return tau_[static_cast<int>(s)][idx(from_node, to_node)];
}

// ---------------------------------------------------------------------------
// initialize_from_L_avg / set_tau_0
// ---------------------------------------------------------------------------
void PheromoneManager::initialize_from_L_avg(double L_avg) {
    const double base = (L_avg > 0.0) ? L_avg : 1.0;
    const double t0   = 1.0 / (static_cast<double>(n_nodes_) * base);
    set_tau_0(t0);
}

void PheromoneManager::set_tau_0(double v) {
    if (v <= 0.0) throw std::invalid_argument("tau_0 must be positive");
    tau_0_ = v;
    recompute_clamps();
    std::fill(tau_[0].begin(), tau_[0].end(), tau_0_);
    std::fill(tau_[1].begin(), tau_[1].end(), tau_0_);
}

void PheromoneManager::recompute_clamps() {
    tau_min_ = params_.tau_min_ratio * tau_0_;
    tau_max_ = params_.tau_max_ratio * tau_0_;
    if (tau_min_ < 0.0) tau_min_ = 0.0;
    if (tau_max_ < tau_min_) tau_max_ = tau_min_;
}

// ---------------------------------------------------------------------------
// Evaporation
// ---------------------------------------------------------------------------
void PheromoneManager::evaporate() {
    const double k = 1.0 - params_.rho;
    auto decay_clamp = [&](std::vector<double>& v) {
        for (double& x : v) {
            x *= k;
            if (x < tau_min_) x = tau_min_;
            else if (x > tau_max_) x = tau_max_;
        }
    };
    decay_clamp(tau_[0]);
    decay_clamp(tau_[1]);
    // Operator pheromones and scores both decay (no clamp needed — they
    // can't go negative since rewards are >= 0 and k <= 1).
    for (double& x : op_destroy_phi_)  x *= k;
    for (double& x : op_repair_phi_)   x *= k;
    for (double& x : op_destroy_score_) x *= k;
    for (double& x : op_repair_score_)  x *= k;
}

// ---------------------------------------------------------------------------
// Deposit on the edges of a solution
// ---------------------------------------------------------------------------
void PheromoneManager::deposit(const Solution& sol, double scale) {
    const double Z = sol.objective_value();
    if (Z <= 0.0) return;
    const double inc = scale * params_.Q / Z;

    auto walk = [&](const std::vector<Route>& rs, Stage s) {
        auto& mat = tau_[static_cast<int>(s)];
        for (const auto& r : rs) {
            if (r.empty()) continue;
            int prev = 0;        // depot
            for (int n : r.nodes()) {
                double& cell = mat[idx(prev, n)];
                cell += inc;
                if (cell > tau_max_) cell = tau_max_;
                prev = n;
            }
            // Last leg back to depot
            double& cell = mat[idx(prev, 0)];
            cell += inc;
            if (cell > tau_max_) cell = tau_max_;
        }
    };
    walk(sol.pickup_routes(),   Stage::Pickup);
    walk(sol.delivery_routes(), Stage::Delivery);
}

// ---------------------------------------------------------------------------
// Operator reward
// ---------------------------------------------------------------------------
void PheromoneManager::reward_destroy(int i, double r) {
    if (r < 0.0) r = 0.0;
    op_destroy_phi_.at(i)   += r;
    op_destroy_score_.at(i) += r;
}
void PheromoneManager::reward_repair(int i, double r) {
    if (r < 0.0) r = 0.0;
    op_repair_phi_.at(i)   += r;
    op_repair_score_.at(i) += r;
}

// ---------------------------------------------------------------------------
// Roulette over score * pheromone^w_op
// ---------------------------------------------------------------------------
namespace {
int roulette_combined(const std::vector<double>& scores,
                      const std::vector<double>& pher,
                      double w_op, Util& rng) {
    const size_t n = scores.size();
    std::vector<double> w(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const double base = std::max(pher[i], 0.0);
        const double pw   = (w_op == 1.0) ? base : std::pow(base, w_op);
        w[i] = std::max(0.0, scores[i]) * pw;
    }
    return rng.roulette(w);
}
}

int PheromoneManager::choose_destroy(Util& rng, double w_op) const {
    return roulette_combined(op_destroy_score_, op_destroy_phi_, w_op, rng);
}
int PheromoneManager::choose_repair(Util& rng, double w_op) const {
    return roulette_combined(op_repair_score_, op_repair_phi_, w_op, rng);
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------
void PheromoneManager::print_summary(std::ostream& os) const {
    os << "PheromoneManager(rho=" << params_.rho
       << ", Q=" << params_.Q
       << ", alpha_global=" << params_.alpha_global
       << ", tau_0=" << tau_0_
       << ", tau_min=" << tau_min_
       << ", tau_max=" << tau_max_
       << ")\n";
    os << "  destroy ops (n=" << n_destroy_ << "):";
    for (int i = 0; i < n_destroy_; ++i)
        os << "  [" << i << "] phi=" << std::fixed << std::setprecision(3)
           << op_destroy_phi_[i] << " score=" << op_destroy_score_[i];
    os << "\n  repair ops (n=" << n_repair_ << "):";
    for (int i = 0; i < n_repair_; ++i)
        os << "  [" << i << "] phi=" << std::fixed << std::setprecision(3)
           << op_repair_phi_[i] << " score=" << op_repair_score_[i];
    os << "\n";
    os << std::resetiosflags(std::ios::fixed);
}

}  // namespace acoalns
