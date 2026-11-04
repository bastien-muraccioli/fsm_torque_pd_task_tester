#include "FSMTorquePDTaskTester_Posture.h"
#include <mc_tvm/RobotFrame.h>
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_Posture::configure(const mc_rtc::Configuration & config) {}

void FSMTorquePDTaskTester_Posture::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().addTask(ctl.compliantPostureTask);
}

bool FSMTorquePDTaskTester_Posture::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);

  return false;
}

void FSMTorquePDTaskTester_Posture::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.compliantPostureTask);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_Posture", FSMTorquePDTaskTester_Posture)
