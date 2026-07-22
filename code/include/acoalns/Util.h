// =============================================================================
// acoalns/Util.h — RNG and small numerical helpers
// -----------------------------------------------------------------------------
// Header-only. The Solver owns one Util instance per ant (or shares one when
// running serially); operators receive a Util& and never call rand() directly.
// =============================================================================
#ifndef ACOALNS_UTIL_H
#define ACOALNS_UTIL_H

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <random>
#include <vector>

namespace acoalns {

class Util {
public:
    explicit Util(uint64_t seed = 0xC0FFEEULL) : rng_(seed) {}

    // Reseed (for reproducible runs).
    void seed(uint64_t s) { rng_.seed(s); }

    // Uniform integer in [lo, hi]. Both endpoints inclusive.
    int uniform_int(int lo, int hi) {
        std::uniform_int_distribution<int> d(lo, hi);
        return d(rng_);
    }

    // Uniform real in [lo, hi).
    double uniform_real(double lo = 0.0, double hi = 1.0) {
        std::uniform_real_distribution<double> d(lo, hi);
        return d(rng_);
    }

    // True with probability p.
    bool bernoulli(double p) {
        return uniform_real(0.0, 1.0) < p;
    }

    // Roulette-wheel selection on a non-negative weight vector. Returns the
    // chosen index, or -1 if all weights are zero.
    int roulette(const std::vector<double>& weights) {
        const double sum = std::accumulate(weights.begin(), weights.end(), 0.0);
        if (sum <= 0.0) return -1;
        double r = uniform_real(0.0, sum);
        double acc = 0.0;
        for (size_t i = 0; i < weights.size(); ++i) {
            acc += weights[i];
            if (r <= acc) return static_cast<int>(i);
        }
        return static_cast<int>(weights.size()) - 1;  // numerical fallback
    }

    // In-place Fisher-Yates shuffle.
    template <class T>
    void shuffle(std::vector<T>& v) {
        std::shuffle(v.begin(), v.end(), rng_);
    }

    // Return k distinct uniform samples from [0, n). Returns {} if k > n.
    std::vector<int> sample_without_replacement(int n, int k) {
        if (k > n || k < 0) return {};
        std::vector<int> idx(n);
        std::iota(idx.begin(), idx.end(), 0);
        std::shuffle(idx.begin(), idx.end(), rng_);
        idx.resize(k);
        return idx;
    }

    std::mt19937_64& rng() { return rng_; }

private:
    std::mt19937_64 rng_;
};

}  // namespace acoalns

#endif  // ACOALNS_UTIL_H
