"""Replication helper (not upstream). Solves the paper's benchmark motions with FDDP
(Mastalli et al., ICRA 2020, Sec. IV / Fig. 5) using the installed crocoddyl Python
bindings and the gait utilities shipped with crocoddyl:
  walk-2d (Talos legs walking, dt=0.03), jump-2d (Talos legs jumping),
  walk-4f / trot / pace / bound / jump-4f (ANYmal, dt=0.01).
For each motion: iterations to convergence from the quasi-static warm start,
total solve time, and mean time of one FDDP iteration over TRIALS repetitions.
Usage: python3 gaits_solve.py [TRIALS]
"""

import sys
import time

import example_robot_data
import numpy as np
import pinocchio

import crocoddyl
from crocoddyl.utils.biped import SimpleBipedGaitProblem
from crocoddyl.utils.quadruped import SimpleQuadrupedalGaitProblem

TRIALS = int(sys.argv[1]) if len(sys.argv) > 1 else 200


def anymal_problems():
    anymal = example_robot_data.load("anymal")
    q0 = anymal.model.referenceConfigurations["standing"].copy()
    x0 = np.concatenate([q0, np.zeros(anymal.model.nv)])
    g = SimpleQuadrupedalGaitProblem(
        anymal.model, "LF_FOOT", "RF_FOOT", "LH_FOOT", "RH_FOOT"
    )
    yield "walk-4f", x0, g.createWalkingProblem(x0, 0.25, 0.15, 1e-2, 25, 2)
    yield "trot", x0, g.createTrottingProblem(x0, 0.15, 0.1, 1e-2, 25, 2)
    yield "pace", x0, g.createPacingProblem(x0, 0.15, 0.1, 1e-2, 25, 5)
    yield "bound", x0, g.createBoundingProblem(x0, 0.15, 0.1, 1e-2, 25, 5)
    yield "jump-4f", x0, g.createJumpingProblem(
        x0, 0.15, [0.0, 0.3, 0.0], 1e-2, 10, 20
    )


def talos_problems():
    talos = example_robot_data.load("talos_legs")
    talos.model.velocityLimit *= np.inf
    q0 = talos.model.referenceConfigurations["half_sitting"].copy()
    x0 = np.concatenate([q0, np.zeros(talos.model.nv)])
    g = SimpleBipedGaitProblem(talos.model, "right_sole_link", "left_sole_link")
    xf = yield "walk-2d", x0, g.createWalkingProblem(x0, 0.6, 0.1, 0.03, 15, 4)
    # as in examples/biped_gaits_fwddyn.py, the jump starts where the walk ended
    yield "jump-2d", xf, g.createJumpingProblem(xf, 0.1, [0.0, 0.3, 0.0], 0.03, 9, 6)


print(f"[py] crocoddyl {crocoddyl.__version__}  pinocchio {pinocchio.__version__}")
ok = True
for gen in (talos_problems(), anymal_problems()):
    item = next(gen)
    while True:
        name, x0, problem = item
        T = problem.T
        xs = [x0] * (T + 1)
        us = problem.quasiStatic([x0] * T)
        solver = crocoddyl.SolverFDDP(problem)
        t0 = time.perf_counter()
        conv = solver.solve(xs, us, 100, False, 0.1)
        tot = (time.perf_counter() - t0) * 1e3
        it = solver.iter
        # one-iteration timing (same initial guess every trial)
        s1 = crocoddyl.SolverFDDP(problem)
        d = []
        for _ in range(TRIALS):
            t0 = time.perf_counter()
            s1.solve(xs, us, 1, False, 0.1)
            d.append((time.perf_counter() - t0) * 1e3)
        d = np.array(d)
        ok &= bool(conv) and np.isfinite(solver.cost)
        print(
            f"[py] {name:8s} nodes={T:4d} converged={bool(conv)} iters={it:3d} "
            f"cost={solver.cost:.4g} total_ms={tot:8.2f} "
            f"iter_ms={d.mean():.3f} (min {d.min():.3f}) freq_hz={1e3 / d.mean():.1f} "
            f"nthreads={problem.nthreads}"
        )
        try:
            item = gen.send(solver.xs[-1].copy())
        except StopIteration:
            break
print("[py] ALL_CONVERGED" if ok else "[py] SOME_NOT_CONVERGED")
