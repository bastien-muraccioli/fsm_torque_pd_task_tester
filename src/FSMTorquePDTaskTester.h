#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_tasks/CartesianImpedanceTask.h>
#include <mc_tasks/OperationalSpaceTask.h>
#include <mc_tasks/TorqueJointTask.h>
#include "api.h"

struct FSMTorquePDTaskTester_DLLAPI FSMTorquePDTaskTester : public mc_control::fsm::Controller
{
  FSMTorquePDTaskTester(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Turn on the external forces estimator (mc_residual_estimation) if it is loaded and inactive */
  void enableExternalForcesEstimator();

  /** In the Cartesian + TorqueJoint states, TorqueJointTask weight = Cartesian task weight / this ratio */
  double torqueJointWeightRatio() const noexcept
  {
    return torqueJointWeightRatio_;
  }

  // One task per FSM state
  std::shared_ptr<mc_tasks::TorqueJointTask> torqueJointTask; // FSMTorquePDTaskTester_TorqueJoint
  std::shared_ptr<mc_tasks::OperationalSpaceTask> operationalSpaceTask; // FSMTorquePDTaskTester_OSC
  std::shared_ptr<mc_tasks::CartesianImpedanceTask> cartesianImpedanceTask; // FSMTorquePDTaskTester_CartesianImpedance

private:
  mc_rtc::Configuration config_;
  bool isTorqueMode = true;
  bool controlModeChanged = false;
  double torqueError = 0.0;
  double torqueJointWeightRatio_ = 1000.0;

  bool manageModeSwitching();
  void computeTorqueError();
};
