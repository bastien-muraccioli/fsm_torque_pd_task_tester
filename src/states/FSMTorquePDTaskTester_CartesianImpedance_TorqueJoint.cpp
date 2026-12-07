#include "FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  // Hold the current configuration when entering the state
  ctl.cartesianImpedanceTask->reset();
  ctl.torqueJointTask->reset();
  // Lower priority for the joint task
  torqueJointWeight_ = ctl.torqueJointTask->weight();
  ctl.torqueJointTask->weight(ctl.cartesianImpedanceTask->weight() / ctl.torqueJointWeightRatio());
  mc_rtc::log::info("[{}] CartesianImpedanceTask weight: {}, TorqueJointTask weight: {}", name(),
                    ctl.cartesianImpedanceTask->weight(), ctl.torqueJointTask->weight());
  ctl.solver().addTask(ctl.cartesianImpedanceTask);
  ctl.solver().addTask(ctl.torqueJointTask);
}

bool FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint::run(mc_control::fsm::Controller &)
{
  return false;
}

void FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.cartesianImpedanceTask);
  ctl.solver().removeTask(ctl.torqueJointTask);
  ctl.torqueJointTask->weight(torqueJointWeight_);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint",
                    FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint)
