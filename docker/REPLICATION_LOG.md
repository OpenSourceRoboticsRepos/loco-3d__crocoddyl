---
venue: ICRA
year: 2020
repo: loco-3d__crocoddyl
url: https://github.com/loco-3d/crocoddyl
commit: a71f97d
paper: "Crocoddyl: An Efficient and Versatile Framework for Multi-Contact Optimal Control"
languages: C++, Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/fddp_threads_bench.cpp, docker/bench/CMakeLists.txt, docker/gaits_solve.py
base_image: ubuntu:24.04 (+ robotpkg pinocchio 4.1.0, example-robot-data 5.0.0, crocoddyl 3.2.1 binary for Python)
gpu_required: "no"
data: bundled (robot models from robotpkg example-robot-data)
demo: "checkout's C++ library/benchmarks built with OpenMP: FDDP per-iteration time for 1-3 threads + iterations to convergence (ANYmal/HyQ walk), upstream C++ benchmarks (HyQ, Talos arm, Talos timings); paper motions walk-2d/walk-4f/trot/pace/bound/jump-4f solved with crocoddyl 3.2.1 Python"
run_command: docker build --progress=plain --build-arg JOBS=3 -t osrr/loco-3d__crocoddyl:demo . && docker run --rm --cpus=3 --name osrr_crocoddyl osrr/loco-3d__crocoddyl:demo
result: success
result_detail: "all 7 motions converge in 8-35 FDDP iters (paper 10-36); ANYmal walk-4f (108 nodes) 12.9/10.6/9.8 ms per iter at 1/2/3 threads (about 78-102 Hz; paper PC1 4 threads about 100 Hz); trot/pace/bound/jump-4f 105-133 Hz single-thread (paper about 150-200 Hz at 4 threads); host load 8-12; [demo] RESULT: PASS"
fixes: cmake/ submodule empty -> robotpkg jrl-cmakemodules; C++ quadruped-gaits only supports walking -> extra gaits via Python utils of binary 3.2.1; bipedal_timings segfaults with trials < 100 nodes (empty stats array) -> run with 2000 trials; HEAD Python examples use post-3.2.1 API (setDynamicsSolver) -> own driver gaits_solve.py
image_size: 3.2 GB
build_minutes: 13
work_minutes: 40
date: "2026-12-06"
---

## Summary

Crocoddyl is the multi-contact optimal-control library whose core is the FDDP
(feasibility-driven DDP) solver with analytical contact dynamics and derivatives. The
paper's claims are about efficiency: the benchmark motions (biped walk, ANYmal walk,
trot, pace, bound, jump) converge in 10-36 FDDP iterations (less than 0.5 s), and one
iteration takes a few milliseconds (Fig. 5: about 100-220 Hz on an i7-6700K with 4
threads, up to 859.6 Hz for jump-4f on an i9-9900K with 8 threads); multi-threading
roughly halves the time per iteration with 4-8 threads (Fig. 4).

The replication builds the repository checkout (development head after 3.2.1) as a C++
library with OpenMP (3 threads, at most 3 build jobs, about 10 min) and runs the
upstream C++ benchmarks plus a small driver that measures per-iteration time for 1, 2
and 3 threads. The robotpkg binary crocoddyl 3.2.1 (the release closest to the
checkout) provides the Python bindings used to solve all the paper's motions to
convergence. Everything runs CPU-only, headless, in about 1.5 minutes, and ends with
`[demo] RESULT: PASS`. Iteration counts match the paper. Per-iteration times are in
the same range as the paper's, given a busy host (load 8-12) and the 3-core cap.

## Repository

- Shallow checkout `a71f97d` (2026-11-24), version 3.2.1 plus unreleased changes
  (single-precision instantiations, dynamics-solver types, breaking activation change).
- `include/` + `src/`: templated C++ core (action models, contact dynamics, shooting
  problem with OpenMP over nodes, DDP/FDDP/Box solvers). `bindings/python`: Boost.Python
  bindings + `crocoddyl.utils` gait generators. `benchmark/`: C++ and Python timing
  programs. `examples/`: Python examples (quadruped, biped, humanoid, arm, ...).
- `cmake/` is an empty jrl-cmakemodules submodule. No Dockerfile upstream.

## Steps

1. Read the README/CMake/benchmarks. Found binaries on robotpkg (noble):
   `robotpkg-py312-crocoddyl 3.2.1r1`, `robotpkg-pinocchio 4.1.0`, `example-robot-data 5.0.0`;
   pip has `crocoddyl 3.2.1.1`. The robotpkg binary is built without OpenMP (setting
   `problem.nthreads` prints "multithreading support is not enabled"), so a source build
   was needed to test threads.
2. Read the paper (arXiv 1909.04947v2). It has no tables. Numbers are in Fig. 4
   (walk-2d time per iteration vs threads: about 8.3 ms at 1 thread and 4.5 ms at 4
   threads on i7-6700K; about 3.3 ms at best on i9-9900K) and Fig. 5 (frequency per
   iteration on PC1 i7-6700K/4 threads vs PC3 i9-9900K/8 threads, read off the bars:
   walk-2d about 220/320 Hz, walk-4f about 100/150, trot about 200/310, pace about
   200/300, bound about 150/220, jump-4f about 200/850 Hz). Text: 10-34 iterations, less
   than 0.5 s total.
3. Dockerfile: Ubuntu 24.04 + robotpkg dependencies; the checkout is built with
   `BUILD_PYTHON_INTERFACE=OFF BUILD_WITH_MULTITHREADS=ON BUILD_WITH_NTHREADS=3
   BUILD_BENCHMARK=ON`, IPOPT/ODYN off, `-j3`. The empty `cmake/` submodule is handled by
   CMake's `find_package(jrl-cmakemodules)` (robotpkg-jrl-cmakemodules), so no network
   fetch. The binary `robotpkg-py312-crocoddyl` is installed after the build, so its headers
   in `/opt/openrobots/include` cannot shadow the checkout's headers. The C++
   benchmarks use their build-tree RUNPATH to the checkout's library.
   First build: 596 s for the C++ library and benchmarks, no errors.
4. `docker/fddp_threads_bench.cpp`: the upstream C++ `SimpleQuadrupedGaitProblem` walk
   (ANYmal and HyQ, 108 nodes), full solve from the quasi-static warm start, then the
   one-iteration solve timed for `set_nthreads(1..3)`. The C++ gait utility only has
   walking, so the other gaits use the Python utils.
5. HEAD Python examples call `setDynamicsSolver`/`DynamicsSolverType`, which do not exist in
   3.2.1. Wrote `docker/gaits_solve.py` with the binary's `crocoddyl.utils.biped/quadruped`
   and the example parameters (Talos legs walk/jump at dt=0.03; ANYmal walk/trot/pace/
   bound/jump at dt=0.01).
6. First test run (50 trials): `bipedal_timings 50` segfaulted at "Problem+Euler",
   because it allocates `ArrayXd(T/N)` with N=100 nodes, so the array is empty when
   trials < 100. This is a benchmark quirk, not a library bug; the run now uses 2000
   trials. Also, jump-2d from half-sitting did not converge in 100 iterations; as in
   `examples/biped_gaits_fwddyn.py`, the jump now starts from the final state of the
   walk and converges in 35 iterations.
7. Full run (1000 trials): PASS.

## Result

Host load (uptime) 8.41 at start and 11.94 at end on a 16-core host; container `--cpus=3`.

```
[bench] robot=anymal nq=19 nodes=108 trials=1000
[bench] full-solve robot=anymal converged=1 iters=7 cost=589.818 total_ms=55.0288
[bench] per-iter robot=anymal nthreads=1 mean_ms=12.8937 min_ms=9.73344 freq_hz=77.5575
[bench] per-iter robot=anymal nthreads=2 mean_ms=10.6162 min_ms=8.13916 freq_hz=94.1959
[bench] per-iter robot=anymal nthreads=3 mean_ms=9.82195 min_ms=7.11338 freq_hz=101.813
[bench] robot=hyq nq=19 nodes=108 trials=1000
[bench] full-solve robot=hyq converged=1 iters=7 cost=1413.15 total_ms=74.7408
[bench] per-iter robot=hyq nthreads=1 mean_ms=13.1939 min_ms=9.61156 freq_hz=75.7927
[bench] per-iter robot=hyq nthreads=2 mean_ms=9.09413 min_ms=7.3802 freq_hz=109.961
[bench] per-iter robot=hyq nthreads=3 mean_ms=7.48106 min_ms=6.73483 freq_hz=133.671
=== quadrupedal_gaits_optctrl 1000 (HyQ walk, 108 nodes, 3 threads) ===
  FDDP.solve [ms]: 6.25296 (5.52596-10.0246)
  ShootingProblem.calc [ms]: 0.441088   calcDiff [ms]: 1.71244
=== arm_manipulation_optctrl 1000 (Talos arm, nq=7, 100 nodes) ===
  FDDP.solve [ms]: 1.17506 (1.11884-1.84386)
=== bipedal_timings 2000 (Talos full body nq=39, 100 nodes, 3 threads), us ===
Problem+Euler  calc 1268.9   calcDiff 6968.67
Problem+RK4    calc 5810.03  calcDiff 54088.7
=== python gaits (binary crocoddyl 3.2.1, single thread) ===
[py] walk-2d  nodes=  39 converged=True iters= 13 total_ms=  68.97 iter_ms=5.661 (min 4.951) freq_hz=176.7
[py] jump-2d  nodes=  25 converged=True iters= 35 total_ms= 112.73 iter_ms=4.009 (min 3.459) freq_hz=249.5
[py] walk-4f  nodes= 108 converged=True iters=  9 total_ms= 151.33 iter_ms=19.549 (min 16.103) freq_hz=51.2
[py] trot     nodes=  56 converged=True iters=  8 total_ms=  68.68 iter_ms=8.085 (min 7.212) freq_hz=123.7
[py] pace     nodes=  62 converged=True iters= 14 total_ms= 119.73 iter_ms=9.517 (min 7.737) freq_hz=105.1
[py] bound    nodes=  62 converged=True iters= 23 total_ms= 244.45 iter_ms=9.217 (min 8.311) freq_hz=108.5
[py] jump-4f  nodes=  60 converged=True iters= 32 total_ms= 244.47 iter_ms=7.538 (min 6.723) freq_hz=132.7
[py] ALL_CONVERGED
[demo] RESULT: PASS
```

An earlier run under lower host load (4.4) gave faster numbers: ANYmal walk 10.3 / 13.8
(noisy) / 7.0 ms at 1/2/3 threads, HyQ 10.6 / 7.8 / 7.1 ms; Python walk-2d 3.46 ms,
walk-4f 14.1 ms, trot 6.3 ms, pace 7.3 ms, bound 8.0 ms, jump-4f 5.8 ms per iteration
(same iteration counts).

Comparison with the paper:

| motion | paper iters | ours iters | paper Hz PC1 (4 thr) / PC3 (8 thr) | ours Hz |
|---|---|---|---|---|
| walk-2d | 10-36 overall | 13 | ~220 / ~320 | 177-289 (1 thr, binary) |
| walk-4f | | 7 (C++), 9 (Py) | ~100 / ~150 | 78/94/102 at 1/2/3 thr (C++ HEAD); up to 142 at lower load |
| trot | | 8 | ~200 / ~310 | 124-158 (1 thr) |
| pace | | 14 | ~200 / ~300 | 105-138 (1 thr) |
| bound | | 23 | ~150 / ~220 | 109-125 (1 thr) |
| jump-4f | | 32 | ~200 / ~850 | 133-172 (1 thr) |

- Convergence: all motions converge in 7-35 iterations from the quasi-static warm start
  (paper: 10-34/12-36), with total solve times of 45-245 ms (< 0.5 s): reproduced.
- Per-iteration time: same order of magnitude as the paper. Our single-thread numbers
  for trot/pace/bound/jump are a bit below the paper's PC1 4-thread values. ANYmal walk
  with 3 threads (102-142 Hz) matches PC1 (about 100 Hz). Going from 1 to 3 threads
  cuts the time by about 25-45% (paper: about half with 4-8 threads). The paper's peak
  of 859.6 Hz (jump-4f, i9-9900K, 8 threads) was not tested: it needs more than 3 cores.
- Problems differ from 2019: the current gait generators (e.g. walk-4f has 108 nodes,
  the paper reports 60-115) and the robot models (example-robot-data 5.0) differ, so
  this is a like-for-like workload class, not the identical benchmark.

## How to reproduce

```
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/loco-3d__crocoddyl.git
cd loco-3d__crocoddyl
docker build --progress=plain --build-arg JOBS=3 -t osrr/loco-3d__crocoddyl:demo .
docker run --rm --cpus=3 --name osrr_crocoddyl osrr/loco-3d__crocoddyl:demo
# env: -e DEMO_TRIALS=1000 -e DEMO_THREADS=3 -e DEMO_BIPED_TRIALS=2000
```
Build log: /data/ecervera/replication_scratch/loco-3d__crocoddyl/build.log; demo log:
/data/ecervera/replication_scratch/loco-3d__crocoddyl/demo.log.

## Limitations / notes

- The host was busy (load 8-12 on 16 cores), so timings are noisy: means are well above
  minimums. Treat the speed-up from threads as indicative only.
- Python side: robotpkg binary 3.2.1 (no OpenMP, single thread). The checkout's Python
  bindings were not built, to keep the build short. HEAD Python examples/benchmarks
  using the new `setDynamicsSolver` API therefore were not run.
- `all_robots` (the multi-robot codegen benchmark) was not built (needs CppADCodeGen).
- The paper's thread sweep goes up to 8-36 threads; we only test 1-3 (the 3-core cap).
- There are no baselines in the paper (only qualitative comparisons with refs [33], [34]),
  so no baseline was run. The repo also contains DDP/BoxFDDP, but the paper's claims
  are not FDDP-vs-DDP timings.
- No upstream files were modified. Only untracked files were added.
