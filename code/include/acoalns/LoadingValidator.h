#ifndef ACOALNS_LOADING_VALIDATOR_H
#define ACOALNS_LOADING_VALIDATOR_H

#include "Problem.h"
#include "Route.h"
#include "Types.h"

#include <cstdint>
#include <iosfwd>
#include <string>
#include <vector>

namespace acoalns {

enum class Orientation : uint8_t {
    LWH = 0, LHW = 1, WLH = 2, WHL = 3, HLW = 4, HWL = 5
};

struct OrientedBox { double dx; double dy; double dz; };

OrientedBox orient(const BoxType& bt, Orientation o);

struct PackedItem {
    int          item_id     = -1;
    int          box_type    = -1;
    double       x = 0, y = 0, z = 0;
    double       dx = 0, dy = 0, dz = 0;
    Orientation  orientation = Orientation::LWH;
    int          visit_group = 0;
    bool         fragile     = false;
};

struct ExtremePoint { double x = 0, y = 0, z = 0; };

struct LoadingPlan {
    bool                       feasible       = false;
    std::vector<PackedItem>    items;
    std::vector<ExtremePoint>  remaining_eps;
    int                        n_attempted    = 0;
    int                        n_placed       = 0;
    std::string                fail_reason;
    uint64_t                   dfs_nodes      = 0;
    bool                       dfs_budget_hit = false;
    bool                       used_deep      = false;
};

class LoadingValidator {
public:
    enum class SortStrategy {
        NonFragileFirst,
        FragileFirst,
        VolumeFirstNoFrag,
        BaseAreaFirst,
        FragileFirstThenVolume
    };

    // Greedy = original EP-FFD (hot path). DeepFreeGrid = free-position DFS
    // (widens position set, Mode 2). EpBacktrack = DFS over (order, orientation,
    // original 3-EP set) reusing feasible_placement(); removes greedy lock-in
    // (Mode 1) without widening positions. Recommended small/tight-route tier.
    enum class SearchMode {
        Greedy        = 0,
        DeepFreeGrid  = 1,
        EpBacktrack   = 2
    };

    struct Params {
        double       stability_alpha       = 0.75;
        bool         enforce_lifo          = true;
        bool         enforce_fragility     = true;
        bool         allow_all_orientations = true;
        double       eps                   = 1e-6;
        SortStrategy sort_strategy         = SortStrategy::NonFragileFirst;
        int          restart_attempts      = 0;
        uint64_t     restart_seed          = 0xC0FFEEULL;

        SearchMode   mode                  = SearchMode::Greedy;
        int          max_items_for_deep    = 12;
        uint64_t     max_dfs_nodes         = 2000000;
        int          max_grid_per_axis     = 256;
        bool         deep_permute_items    = true;
        bool         deep_try_greedy_first = true;
    };

    explicit LoadingValidator(const Problem& problem);
    LoadingValidator(const Problem& problem, const Params& params);

    LoadingPlan validate(const Route& route) const;

    LoadingPlan pack(const std::vector<int>&    item_ids,
                     const std::vector<int>&    visit_groups,
                     const VehicleType&         vt) const;

    LoadingPlan pack_with_restarts(const std::vector<int>& item_ids,
                                   const std::vector<int>& visit_groups,
                                   const VehicleType&      vt,
                                   int                     n_restarts) const;

    LoadingPlan pack_deep(const std::vector<int>& item_ids,
                          const std::vector<int>& visit_groups,
                          const VehicleType&      vt) const;

    LoadingPlan pack_backtrack(const std::vector<int>& item_ids,
                               const std::vector<int>& visit_groups,
                               const VehicleType&      vt) const;

    const Params& params() const noexcept { return params_; }
    void set_params(Params p) { params_ = p; }

    static void print(const LoadingPlan& plan, std::ostream& os);

private:
    std::vector<Orientation> enumerate_orientations() const;

    bool feasible_placement(double  x, double  y, double  z,
                            double  dx, double dy, double dz,
                            int     visit_group,
                            bool    fragile,
                            const VehicleType&         vt,
                            const std::vector<PackedItem>& placed,
                            std::string* why = nullptr) const;

    bool stable(double x, double y, double z,
                double dx, double dy,
                const std::vector<PackedItem>& placed) const;

    void update_eps(std::vector<ExtremePoint>& eps,
                    const PackedItem&          last) const;

    bool same_ep(const ExtremePoint& a, const ExtremePoint& b) const;

    void sort_eps(std::vector<ExtremePoint>& eps) const;

    std::vector<double> build_axis_grid(const std::vector<double>& side_lengths,
                                        double limit) const;

    const Problem* problem_ = nullptr;
    Params         params_;
};

std::vector<int> assign_visit_groups(const Route& route);

}  // namespace acoalns

#endif  // ACOALNS_LOADING_VALIDATOR_H
