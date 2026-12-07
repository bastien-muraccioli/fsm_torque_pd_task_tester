#pragma once

#include <mc_control/fsm/State.h>

/** Runs the CartesianImpedanceTask with the TorqueJointTask as a lower-priority (null-space) task:
 *  the TorqueJointTask weight is the Cartesian weight divided by
 *  TorqueJointTask::weightRatio (default 1000) */
struct FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration &) override {}

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  double torqueJointWeight_ = 1.0; // weight to restore on teardown
};
