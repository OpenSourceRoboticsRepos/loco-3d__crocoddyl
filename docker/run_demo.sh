#!/usr/bin/env bash
# Headless, CPU-only demo of Crocoddyl (ICRA 2020). Run inside osrr/loco-3d__crocoddyl:demo.
#  1. Repository checkout (C++, OpenMP build): FDDP per-iteration time for 1..DEMO_THREADS
#     threads + iterations to convergence (ANYmal and HyQ walking, docker/fddp_threads_bench.cpp).
#  2. Repository C++ benchmarks: quadrupedal_gaits_optctrl (HyQ), arm_manipulation_optctrl
#     (Talos arm), bipedal_timings (Talos, per-function timings).
#  3. Binary crocoddyl 3.2.1 Python bindings: paper motions walk-2d/jump-2d (Talos legs)
#     and walk-4f/trot/pace/bound/jump-4f (ANYmal) solved to convergence (docker/gaits_solve.py).
# Prints "[demo] RESULT: PASS|FAIL".
set -u
TRIALS="${DEMO_TRIALS:-1000}"
THREADS="${DEMO_THREADS:-3}"
B=/build/crocoddyl/benchmark
fail=0
run() { echo; echo "=== $* ==="; "$@" || { echo "[demo] step failed: $*"; fail=1; }; }
echo "[demo] host load: $(cat /proc/loadavg)  nproc=$(nproc)"
run /build/bench/fddp_threads_bench anymal "$TRIALS" "$THREADS"
run /build/bench/fddp_threads_bench hyq "$TRIALS" "$THREADS"
run "$B/quadrupedal_gaits_optctrl" "$TRIALS"
run "$B/arm_manipulation_optctrl" "$TRIALS"
run "$B/bipedal_timings" "${DEMO_BIPED_TRIALS:-2000}"  # needs >= 100 (nodes) trials
echo; echo "=== python gaits (binary crocoddyl) ==="
out=$(env PYTHONPATH=/opt/openrobots/lib/python3.12/site-packages LD_LIBRARY_PATH=/opt/openrobots/lib \
      MPLBACKEND=Agg python3 /src/crocoddyl/docker/gaits_solve.py "$((TRIALS / 5))" 2>&1) || fail=1
echo "$out"
echo "$out" | grep -q "ALL_CONVERGED" || fail=1
echo "[demo] host load: $(cat /proc/loadavg)"
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
