#include "FSMTorquePDTaskTester_OSC_Singularity.h"
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_OSC_Singularity::configure(const mc_rtc::Configuration & config)
{
  if(config.has("direction"))
  {
    Eigen::Vector3d d = config("direction");
    direction_ = d.normalized();
  }
  config("speed", speed_);
  config("distance", distance_);
}

void FSMTorquePDTaskTester_OSC_Singularity::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.enableExternalForcesEstimator();
  ctl.operationalSpaceTask->reset();
  ctl.torqueJointTask->reset();
  torqueJointWeight_ = ctl.torqueJointTask->weight();
  ctl.torqueJointTask->weight(ctl.operationalSpaceTask->weight() / ctl.torqueJointWeightRatio());
  start_ = ctl.operationalSpaceTask->posTarget();
  travelled_ = 0.0;
  mc_rtc::log::info("[{}] Moving the OSC target by {} m along [{}] at {} m/s (pinvDamping: {})", name(), distance_,
                    direction_.transpose(), speed_, ctl.operationalSpaceTask->pinvDamping());
  ctl.solver().addTask(ctl.operationalSpaceTask);
  ctl.solver().addTask(ctl.torqueJointTask);
  ctl.logger().addLogEntry("OSC_Singularity_travelled", this, [this]() { return travelled_; });
}

bool FSMTorquePDTaskTester_OSC_Singularity::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  if(travelled_ < distance_)
  {
    travelled_ = std::min(distance_, travelled_ + speed_ * ctl.timeStep);
    sva::PTransformd target = start_;
    target.translation() += travelled_ * direction_;
    ctl.operationalSpaceTask->setPosTarget(target);
    ctl.operationalSpaceTask->setVelTarget(
        sva::MotionVecd(Eigen::Vector3d::Zero(),
                        travelled_ < distance_ ? Eigen::Vector3d(speed_ * direction_) : Eigen::Vector3d::Zero()));
  }
  // Keep the target out of reach: the state never ends by itself
  return false;
}

void FSMTorquePDTaskTester_OSC_Singularity::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.operationalSpaceTask);
  ctl.solver().removeTask(ctl.torqueJointTask);
  ctl.torqueJointTask->weight(torqueJointWeight_);
  ctl.operationalSpaceTask->setVelTarget(sva::MotionVecd::Zero());
  ctl.logger().removeLogEntries(this);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_OSC_Singularity", FSMTorquePDTaskTester_OSC_Singularity)
