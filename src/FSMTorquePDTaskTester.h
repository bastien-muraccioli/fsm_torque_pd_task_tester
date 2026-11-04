#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_tasks/TorqueJointTask.h>
#include <mc_tasks/TorquePDCartesianTask.h>
#include <mc_tasks/TorquePDRelativeCartesianTask.h>
#include <mc_tasks/TorqueCartesianTask.h>
#include <mc_tasks/TorqueCartesianTask_test.h>
#include <mc_tasks/WrenchTask.h>
#include <mc_tasks/OperationalSpaceTask.h>
#include <mc_tasks/CompliantPostureTask.h>
#include "api.h"

struct FSMTorquePDTaskTester_DLLAPI FSMTorquePDTaskTester : public mc_control::fsm::Controller
{
  FSMTorquePDTaskTester(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  std::shared_ptr<mc_tasks::TorqueJointTask> torqueJointTask;
  // std::shared_ptr<mc_tasks::TorquePDCartesianTask> torquePDCartesianTask;
  // std::shared_ptr<mc_tasks::TorquePDRelativeCartesianTask> torquePDRelativeCartesianTask;
  // std::shared_ptr<mc_tasks::TorqueCartesianTask> torqueCartesianTask;
  // std::shared_ptr<mc_tasks::TorqueCartesianTask_test> torqueCartesianTask_test;
  std::shared_ptr<mc_tasks::WrenchTask> wrenchTask;
  std::shared_ptr<mc_tasks::OperationalSpaceTask> operationalSpaceTask;
  std::shared_ptr<mc_tasks::CompliantPostureTask> compliantPostureTask;
private:
  mc_rtc::Configuration config_;
  bool isTorqueMode = true;
  bool controlModeChanged = false;
  double torqueError = 0.0;

  bool manageModeSwitching();
  void computeTorqueError();
};
