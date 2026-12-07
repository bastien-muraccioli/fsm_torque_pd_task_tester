#pragma once

#include <mc_control/fsm/State.h>

/** Runs only the TorqueJointTask */
struct FSMTorquePDTaskTester_TorqueJoint : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration &) override {}

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;
};
