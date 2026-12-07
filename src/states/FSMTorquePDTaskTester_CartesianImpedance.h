#pragma once

#include <mc_control/fsm/State.h>

/** Runs only the CartesianImpedanceTask */
struct FSMTorquePDTaskTester_CartesianImpedance : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration &) override {}

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;
};
