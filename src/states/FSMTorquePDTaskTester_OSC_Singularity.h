#pragma once

#include <mc_control/fsm/State.h>

#include <SpaceVecAlg/SpaceVecAlg>

/** Singularity experiment: OperationalSpaceTask + TorqueJointTask (null space), with the position target moved
 *  along a world direction at constant speed, beyond the reach of the arm, so the arm is driven to the stretched-out
 *  singularity. Change "pinvDamping" in the task GUI (0: exact Lambda) to compare.
 *
 *  Configuration (all optional):
 *  - direction: world direction of the target motion (default [0, 0, 1], straight up)
 *  - speed: target speed in m/s (default 0.05)
 *  - distance: total target displacement in m (default 0.6)
 */
struct FSMTorquePDTaskTester_OSC_Singularity : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  Eigen::Vector3d direction_ = Eigen::Vector3d::UnitZ();
  double speed_ = 0.05;
  double distance_ = 0.6;
  double travelled_ = 0.0;
  sva::PTransformd start_ = sva::PTransformd::Identity();
  double torqueJointWeight_ = 1.0; // weight to restore on teardown
};
