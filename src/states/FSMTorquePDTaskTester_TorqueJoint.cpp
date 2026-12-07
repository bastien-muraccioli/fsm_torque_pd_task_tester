#include "FSMTorquePDTaskTester_TorqueJoint.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_TorqueJoint::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  // Hold the current configuration when entering the state
  ctl.torqueJointTask->reset();
  ctl.solver().addTask(ctl.torqueJointTask);
}

bool FSMTorquePDTaskTester_TorqueJoint::run(mc_control::fsm::Controller &)
{
  // Never completes: switch to another task with the "Tasks" GUI buttons
  return false;
}

void FSMTorquePDTaskTester_TorqueJoint::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.torqueJointTask);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_TorqueJoint", FSMTorquePDTaskTester_TorqueJoint)
