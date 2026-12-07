#include "FSMTorquePDTaskTester_OSC.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_OSC::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  // Hold the current configuration when entering the state
  ctl.operationalSpaceTask->reset();
  ctl.solver().addTask(ctl.operationalSpaceTask);
}

bool FSMTorquePDTaskTester_OSC::run(mc_control::fsm::Controller &)
{
  // Never completes: switch to another task with the "Tasks" GUI buttons
  return false;
}

void FSMTorquePDTaskTester_OSC::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.operationalSpaceTask);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_OSC", FSMTorquePDTaskTester_OSC)
