// Replication helper (not upstream): FDDP per-iteration timing vs. number of
// threads, and iterations-to-convergence, for the C++ quadruped walking problem
// (SimpleQuadrupedGaitProblem) on ANYmal and HyQ, mirroring the paper's
// "walk-4f" benchmark (Mastalli et al., ICRA 2020, Figs. 4-5).
// Usage: fddp_threads_bench <robot: anymal|hyq> <trials> <max_threads>
#include <pinocchio/parsers/srdf.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <iomanip>
#include <iostream>

#include "crocoddyl/core/solvers/fddp.hpp"
#include "crocoddyl/core/utils/timer.hpp"
#include "crocoddyl/multibody/utils/quadruped-gaits.hpp"

int main(int argc, char* argv[]) {
  std::string robot = argc > 1 ? argv[1] : "anymal";
  unsigned int T = argc > 2 ? atoi(argv[2]) : 1000;
  int maxthreads = argc > 3 ? atoi(argv[3]) : 3;
  pinocchio::Model model;
  std::string lf, rf, lh, rh;
  if (robot == "hyq") {
    pinocchio::urdf::buildModel(EXAMPLE_ROBOT_DATA_MODEL_DIR
                                "/hyq_description/robots/hyq_no_sensors.urdf",
                                pinocchio::JointModelFreeFlyer(), model);
    pinocchio::srdf::loadReferenceConfigurations(
        model, EXAMPLE_ROBOT_DATA_MODEL_DIR "/hyq_description/srdf/hyq.srdf",
        false);
    lf = "lf_foot"; rf = "rf_foot"; lh = "lh_foot"; rh = "rh_foot";
  } else {
    pinocchio::urdf::buildModel(EXAMPLE_ROBOT_DATA_MODEL_DIR
                                "/anymal_b_simple_description/robots/anymal.urdf",
                                pinocchio::JointModelFreeFlyer(), model);
    pinocchio::srdf::loadReferenceConfigurations(
        model,
        EXAMPLE_ROBOT_DATA_MODEL_DIR
        "/anymal_b_simple_description/srdf/anymal.srdf",
        false);
    lf = "LF_FOOT"; rf = "RF_FOOT"; lh = "LH_FOOT"; rh = "RH_FOOT";
  }
  crocoddyl::SimpleQuadrupedGaitProblem gait(model, lf, rf, lh, rh);
  const Eigen::VectorXd& x0 = gait.get_defaultState();
  std::shared_ptr<crocoddyl::ShootingProblem> problem =
      gait.createWalkingProblem(x0, 0.25, 0.15, 1e-2, 25, 2);
  const std::size_t N = problem->get_T();
  std::vector<Eigen::VectorXd> xs(N, x0);
  std::vector<Eigen::VectorXd> us = problem->quasiStatic_xs(xs);
  xs.push_back(x0);
  std::cout << "[bench] robot=" << robot << " nq=" << model.nq
            << " nodes=" << N << " trials=" << T << std::endl;

  {  // convergence from the quasi-static warm start (paper: 10-36 iters)
    crocoddyl::SolverFDDP solver(problem);
    crocoddyl::Timer timer;
    bool conv = solver.solve(xs, us, 100, false, 0.1);
    double ms = timer.get_duration();
    std::cout << "[bench] full-solve robot=" << robot << " converged=" << conv
              << " iters=" << solver.get_iter() << " cost=" << solver.get_cost()
              << " total_ms=" << ms << std::endl;
  }
  for (int nt = 1; nt <= maxthreads; ++nt) {
    problem->set_nthreads(nt);
    crocoddyl::SolverFDDP solver(problem);
    Eigen::ArrayXd d(T);
    for (unsigned int i = 0; i < T; ++i) {
      crocoddyl::Timer timer;
      solver.solve(xs, us, 1, false, 0.1);
      d[i] = timer.get_duration();
    }
    std::cout << "[bench] per-iter robot=" << robot
              << " nthreads=" << problem->get_nthreads()
              << " mean_ms=" << d.mean() << " min_ms=" << d.minCoeff()
              << " freq_hz=" << 1000. / d.mean() << std::endl;
  }
  return 0;
}
