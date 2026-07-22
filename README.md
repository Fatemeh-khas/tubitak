# Tubitak — MVRPCD with 3D Loading

C++20 research scaffold for the **Multi-Vehicle Routing Problem with Cross-Docking (MVRPCD)** with **3D loading constraints**, plus a **hybrid metaheuristic** (routing search + DBLF packing check).

Existing papers/data in this OneDrive folder are left untouched. The solver lives in `include/`, `src/`, and `data/instances/`.

## Main solver (`code/`)

Your ACO-ALNS / EP-FFD C++ project lives in [`code/`](code/) (kept as-is).

### Build

```powershell
cd code
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe
cmake --build build -j
```

Or in Cursor: **Terminal → Run Build Task** (`CMake: build (code)`).

### Debug (F5)

1. Open the Run and Debug panel and pick a configuration, or press **F5**.
2. Default useful configs (in [`.vscode/launch.json`](.vscode/launch.json)):
   - **Debug phase1_test (p01)** — quick smoke / step into core
   - **Debug phase9_test** — multi-instance solver checks
   - **Debug experiment_driver** — experiment CLI on `p01.dat`
   - **Debug loading_mode_demo (paper32)** — loading search modes
3. Set breakpoints under `code/src/` or `code/include/acoalns/`.
4. Uses MSYS2 UCRT64 `g++` + `gdb`.

Working directory for debug launches is `code/`, so relative `instances/...` paths work.

## Layout

| Path | Role |
|------|------|
| `code/` | Your existing ACO-ALNS solver (CMake project) |
| `.vscode/` | Build + F5 debug configs for `code/` |
| `data/`, `include/` | Optional newer scaffold bits (if present) |
