# CLAUDE.md

## What this is

Crocoddyl (Contact RObot COntrol by Differential DYnamic Library), the optimal-control
library from Mastalli et al., "Crocoddyl: An Efficient and Versatile Framework for
Multi-Contact Optimal Control", ICRA 2020. Its core contribution is the FDDP
(feasibility-driven DDP) solver plus analytical contact/impulse dynamics and their
derivatives (on top of Pinocchio), used to compute legged-robot maneuvers (walking,
trotting, pacing, bounding, jumping, front-flips) in milliseconds per iteration.
The checkout is the current development head (post 3.2.1), not the 2020 code.

## Build

CMake project, C++17, header-heavy templates (`*.hpp` + `*.hxx`) with explicit
instantiations in `src/`. Dependencies: Pinocchio (>= 3.1), Eigen, Boost, eigenpy
(Python bindings), example-robot-data (benchmarks/examples), optional OpenMP
(`BUILD_WITH_MULTITHREADS`, `BUILD_WITH_NTHREADS`), CppADCodeGen, IPOPT, ODYN.
`cmake/` is the jrl-cmakemodules git submodule (empty in this checkout; the system
`jrl-cmakemodules` package is used instead).

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_WITH_MULTITHREADS=ON -DBUILD_WITH_NTHREADS=3
cmake --build build -j3
```
The Python bindings (`bindings/python`) are the most expensive part of the build.

## Run

- C++ benchmarks (`benchmark/*.cpp`, built into `build/benchmark/`):
  `quadrupedal_gaits_optctrl <trials>` (HyQ walking, one FDDP iteration),
  `arm_manipulation_optctrl`, `bipedal_timings` (per-function timings for Talos),
  `all_robots` (needs codegen support).
- Python benchmarks (`benchmark/*.py`) and examples (`examples/*.py`, e.g.
  `quadruped_gaits_fwddyn.py`, `biped_gaits_fwddyn.py`; `plot`/`display` args optional).

## Architecture

- `include/crocoddyl/core`: action models, costs/residuals/activations, states,
  integrators (Euler/RK), shooting problem (`optctrl/shooting.hxx`, OpenMP parallel
  calc/calcDiff over nodes), solvers (`solvers/`: DDP, FDDP, BoxDDP, BoxFDDP, IPOPT,
  KKT), callbacks.
- `include/crocoddyl/multibody`: multibody state, actuation, contact/impulse models,
  contact/impulse forward dynamics, frame residuals, C++ quadruped gait utility.
- `bindings/python/crocoddyl`: Boost.Python bindings + `utils/` (biped, quadruped,
  humanoid gait generators used by the examples).

## Docker (replication)

- `Dockerfile`: Ubuntu 24.04 + robotpkg (Pinocchio 4.1, example-robot-data 5.0,
  eigenpy). Builds the checkout's C++ library and benchmarks with OpenMP (3 threads,
  no Python bindings) into `/build/crocoddyl` / `/opt/crocoddyl-head`, plus the helper
  `docker/fddp_threads_bench.cpp` (per-iteration time vs. threads, iterations to
  convergence). Then installs the robotpkg binary `crocoddyl 3.2.1` Python bindings for
  the Python side (`docker/gaits_solve.py`: the paper's motions walk-2d, jump-2d,
  walk-4f, trot, pace, bound, jump-4f).
- `docker/run_demo.sh` (default CMD) runs everything and prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain --build-arg JOBS=3 -t osrr/loco-3d__crocoddyl:demo .
docker run --rm --cpus=3 --name osrr_crocoddyl osrr/loco-3d__crocoddyl:demo
```
Do not put `/opt/openrobots/lib` on `LD_LIBRARY_PATH` when running the C++ benchmarks:
it would load the binary 3.2.1 library instead of the checkout's.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/loco-3d__crocoddyl:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/loco-3d__crocoddyl:demo osrr/loco-3d__crocoddyl:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
