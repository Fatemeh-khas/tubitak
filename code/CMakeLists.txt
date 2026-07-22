# =============================================================================
# CMakeLists.txt — ACO-ALNS / EP-FFD solver for the 3L-MVRPCD problem
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(acoalns CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion
                        -Wno-sign-conversion)
endif()

# -----------------------------------------------------------------------------
# Core library — every later phase will add its own .cpp here.
# -----------------------------------------------------------------------------
add_library(acoalns_core
    src/Problem.cpp
    src/Route.cpp
    src/Solution.cpp
    src/LoadingValidator.cpp
    src/SavingsInitializer.cpp
    src/DestroyOperators.cpp
    src/RepairOperators.cpp
    src/FeasibilityRepair.cpp
    src/PheromoneManager.cpp
    src/LocalSearch.cpp
    src/Solver.cpp
)
target_include_directories(acoalns_core PUBLIC include)

# -----------------------------------------------------------------------------
# Copy instances/ to the build directory so executables can use the default
# relative path "instances/p01.dat" regardless of where they are launched from
# (handy with CLion / Visual Studio's default working directory).
# -----------------------------------------------------------------------------
file(COPY ${CMAKE_SOURCE_DIR}/instances DESTINATION ${CMAKE_BINARY_DIR})

# -----------------------------------------------------------------------------
# Phase 1 / 2 / 3 verification harnesses
# -----------------------------------------------------------------------------
add_executable(phase1_test tests/phase_tests/main_phase1.cpp)
target_link_libraries(phase1_test PRIVATE acoalns_core)

add_executable(phase2_test tests/phase_tests/main_phase2.cpp)
target_link_libraries(phase2_test PRIVATE acoalns_core)

add_executable(phase3_test tests/phase_tests/main_phase3.cpp)
target_link_libraries(phase3_test PRIVATE acoalns_core)

add_executable(phase4_test tests/phase_tests/main_phase4.cpp)
target_link_libraries(phase4_test PRIVATE acoalns_core)

add_executable(phase5_test tests/phase_tests/main_phase5.cpp)
target_link_libraries(phase5_test PRIVATE acoalns_core)

add_executable(phase6_test tests/phase_tests/main_phase6.cpp)
target_link_libraries(phase6_test PRIVATE acoalns_core)

add_executable(phase7_test tests/phase_tests/main_phase7.cpp)
target_link_libraries(phase7_test PRIVATE acoalns_core)

add_executable(phase8_test tests/phase_tests/main_phase8.cpp)
target_link_libraries(phase8_test PRIVATE acoalns_core)

add_executable(phase9_test tests/phase_tests/main_phase9.cpp)
target_link_libraries(phase9_test PRIVATE acoalns_core)

# Fast correctness check for the 1001 repair (R1/R2) + LS (LS1/LS2) methods.
add_executable(quick_check_1001 tests/verify/quick_check_1001.cpp)
target_link_libraries(quick_check_1001 PRIVATE acoalns_core)

add_executable(bench tests/experiments/bench.cpp)
target_link_libraries(bench PRIVATE acoalns_core)

# Deep search (EP-FFD with free-position-grid DFS)
add_executable(deep_search_test tests/verify/deep_search_test.cpp)
target_link_libraries(deep_search_test PRIVATE acoalns_core)

add_executable(deep_vs_greedy_demo tests/verify/deep_vs_greedy_demo.cpp)
target_link_libraries(deep_vs_greedy_demo PRIVATE acoalns_core)

# EP-FFD with full backtracking — D_V3 Mode-1 vs Mode-2 isolation test.
# Stand-alone (no acoalns_core dependency; all data/constraints inlined).
add_executable(ep_only_backtrack_dv3 tests/verify/ep_only_backtrack_dv3.cpp)

# Per-route audit: same backtracking test across all 4 paper32 failing routes.
add_executable(ep_backtrack_routes tests/verify/ep_backtrack_routes.cpp)

enable_testing()
add_test(NAME phase1
    COMMAND phase1_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase2
    COMMAND phase2_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase3
    COMMAND phase3_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase4
    COMMAND phase4_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase5
    COMMAND phase5_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase6
    COMMAND phase6_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase7
    COMMAND phase7_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase8
    COMMAND phase8_test ${CMAKE_SOURCE_DIR}/instances/p01.dat
)
add_test(NAME phase9
    COMMAND phase9_test ${CMAKE_SOURCE_DIR}/instances
)
add_test(NAME quick_check_1001
    COMMAND quick_check_1001
)

# Multi-run statistics + convergence-trace exporter (1001 experiments).
add_executable(experiment_runs tests/experiments/experiment_runs.cpp)
target_link_libraries(experiment_runs PRIVATE acoalns_core)

# Full-exposure multi-run driver for the July-02 study (every Params knob as a
# --flag, incl. pheromone on/off, reward values, operator masks, loading policy).
add_executable(experiment_driver tests/experiments/experiment_driver.cpp)
target_link_libraries(experiment_driver PRIVATE acoalns_core)

# Feasibility probe for the MM-instance study: per-seed try/catch, records
# FEASIBLE / INFEASIBLE / ERROR per instance. See vault Mathematical Model /
# 60_Feasibility / Resume_Here for usage.
# Usage: feasibility_probe <inst.dat> [n_seeds] [max_iter] [n_ants] [time_s] [ls_prob] [--csv f] [--name N]
add_executable(feasibility_probe tests/experiments/feasibility_probe.cpp)
target_link_libraries(feasibility_probe PRIVATE acoalns_core)

# Paper Z*=1293 reachability check under the size-tiered EpBacktrack validator.
# Usage: verify_backtrack_paper instances/paper32.dat [greedy|backtrack|deep]
add_executable(verify_backtrack_paper tests/verify/verify_backtrack_paper.cpp)
target_link_libraries(verify_backtrack_paper PRIVATE acoalns_core)

# Simple vs Detailed EP-FFD loading benchmark (standalone, no core dep).
# Run: ./loading_benchmark <out_prefix>  ; plot: tests/plotters/plot_loading_bench.py
add_executable(loading_benchmark tests/experiments/loading_benchmark.cpp)

# EP-FFD loading-search policy comparison (Off / Static / Dynamic).
# Run: ./loading_mode_demo instances/paper32.dat ; see vault Loading_Search_Modes.
add_executable(loading_mode_demo tests/experiments/loading_mode_demo.cpp)
target_link_libraries(loading_mode_demo PRIVATE acoalns_core)
