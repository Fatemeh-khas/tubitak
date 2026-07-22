# Tubitak — MVRPCD with 3D Loading

C++20 research scaffold for the **Multi-Vehicle Routing Problem with Cross-Docking (MVRPCD)** with **3D loading constraints**, plus a **hybrid metaheuristic** (routing search + DBLF packing check).

Existing papers/data in this OneDrive folder are left untouched. The solver lives in `include/`, `src/`, and `data/instances/`.

## Requirements

- CMake ≥ 3.20
- g++ with C++20 (MSYS2 UCRT64 or MinGW)

## Build (Debug)

```powershell
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=g++
cmake --build build
```

Or use Cursor: **Terminal → Run Build Task** (`CMake: configure` then `CMake: build`).

## Run

```powershell
.\build\tubitak.exe data\instances\sample_mvrpcd.json
```

## Debug (F5)

1. Build once with the tasks above.
2. Press **F5** — launches `build/tubitak.exe` under gdb with the sample instance.
3. Set breakpoints in `src/main.cpp` or `src/hybrid.cpp`.

## Layout

| Path | Role |
|------|------|
| `include/tubitak/` | Public headers (instance, solution, packing, routing, hybrid, io) |
| `src/` | Implementations + `main.cpp` |
| `data/instances/` | Sample / benchmark instances (JSON) |
| `.vscode/` | Build + debug configs for MinGW |

## Hybrid sketch

1. Constructive seed routes (nearest-neighbor style).
2. ALNS-style destroy/repair on routes.
3. For each candidate, run **DBLF** 3D packing; reject if infeasible.
4. Keep the best feasible objective (total distance).

This is a working scaffold—replace operators and packing rules as your novel algorithm develops.
