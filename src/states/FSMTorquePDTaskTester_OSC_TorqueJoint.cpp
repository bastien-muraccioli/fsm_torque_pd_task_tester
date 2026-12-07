#include "FSMTorquePDTaskTester_OSC_TorqueJoint.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_OSC_TorqueJoint::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  // Hold the current configuration when entering the state
  ctl.operationalSpaceTask->reset();
  ctl.torqueJointTask->reset();
  // Lower priority for the joint task
  torqueJointWeight_ = ctl.torqueJointTask->weight();
  ctl.torqueJointTask->weight(ctl.operationalSpaceTask->weight() / ctl.torqueJointWeightRatio());
  mc_rtc::log::info("[{}] OperationalSpaceTask weight: {}, TorqueJointTask weight: {}", name(),
                    ctl.operationalSpaceTask->weight(), ctl.torqueJointTask->weight());
  ctl.solver().addTask(ctl.operationalSpaceTask);
  ctl.solver().addTask(ctl.torqueJointTask);
}

bool FSMTorquePDTaskTester_OSC_TorqueJoint::run(mc_control::fsm::Controller &)
{
  return false;
}

void FSMTorquePDTaskTester_OSC_TorqueJoint::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.operationalSpaceTask);
  ctl.solver().removeTask(ctl.torqueJointTask);
  ctl.torqueJointTask->weight(torqueJointWeight_);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_OSC_TorqueJoint", FSMTorquePDTaskTester_OSC_TorqueJoint)
