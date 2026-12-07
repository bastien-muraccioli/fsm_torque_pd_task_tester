#include "FSMTorquePDTaskTester_CartesianImpedance.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_CartesianImpedance::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  // Hold the current configuration when entering the state
  ctl.cartesianImpedanceTask->reset();
  ctl.solver().addTask(ctl.cartesianImpedanceTask);
}

bool FSMTorquePDTaskTester_CartesianImpedance::run(mc_control::fsm::Controller &)
{
  // Never completes: switch to another task with the "Tasks" GUI buttons
  return false;
}

void FSMTorquePDTaskTester_CartesianImpedance::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.cartesianImpedanceTask);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_CartesianImpedance", FSMTorquePDTaskTester_CartesianImpedance)
