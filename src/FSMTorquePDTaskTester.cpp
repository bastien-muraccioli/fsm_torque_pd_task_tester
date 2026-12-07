#include "FSMTorquePDTaskTester.h"

#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Label.h>
#include <RBDyn/MultiBodyConfig.h>

namespace
{

/** Read a gain that is either a scalar or a vector of size \p size, falls back to \p def */
Eigen::VectorXd loadGains(const mc_rtc::Configuration & config,
                          const std::string & key,
                          Eigen::Index size,
                          const Eigen::VectorXd & def)
{
  if(!config.has(key))
  {
    return def;
  }
  const auto c = config(key);
  if(c.size() == 0)
  {
    return Eigen::VectorXd::Constant(size, static_cast<double>(c));
  }
  Eigen::VectorXd v = c;
  if(v.size() != size)
  {
    mc_rtc::log::error_and_throw("[FSMTorquePDTaskTester] {} has size {} but {} is expected", key, v.size(), size);
  }
  return v;
}

/** Load 6D gains, given either as a scalar, a 6D vector [rx, ry, rz, tx, ty, tz],
 *  or as {angular: x, linear: y} */
Eigen::Vector6d load6dGains(const mc_rtc::Configuration & config, const std::string & key, const Eigen::Vector6d & def)
{
  if(!config.has(key))
  {
    return def;
  }
  const auto c = config(key);
  if(c.has("angular") || c.has("linear"))
  {
    Eigen::Vector6d v = def;
    if(c.has("angular"))
    {
      v.head<3>() = loadGains(c, "angular", 3, def.head<3>());
    }
    if(c.has("linear"))
    {
      v.tail<3>() = loadGains(c, "linear", 3, def.tail<3>());
    }
    return v;
  }
  return loadGains(config, key, 6, def);
}

} // namespace

FSMTorquePDTaskTester::FSMTorquePDTaskTester(mc_rbdyn::RobotModulePtr rm,
                                             double dt,
                                             const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM), config_(config)
{
  selfCollisionConstraint->setCollisionsDampers(solver(), {1.1, 9.0});
  dynamicsConstraint = mc_rtc::unique_ptr<mc_solver::DynamicsConstraint>(
      new mc_solver::DynamicsConstraint(robots(), 0, {0.1, 0.01, 0.0, 1.8, 70.0}, 0.9, true));
  solver().addConstraintSet(dynamicsConstraint);

  // Remove the default posture task created by the FSM
  solver().removeTask(getPostureTask(robot().name()));

  // Frames
  std::string tool_frame = config("frame_name", std::string{"tool_frame"});
  if(!robot().hasFrame(tool_frame))
  {
    const auto fallback = robot().frames().back();
    mc_rtc::log::warning("[FSMTorquePDTaskTester] Frame {} not found in robot {}, using {} instead", tool_frame,
                         robot().name(), fallback);
    tool_frame = fallback;
  }
  std::string relative_frame = config("relative_frame_name", std::string{"world"});
  if(relative_frame != "world" && !robot().hasFrame(relative_frame))
  {
    mc_rtc::log::warning("[FSMTorquePDTaskTester] Relative frame {} not found in robot {}, using world instead",
                         relative_frame, robot().name());
    relative_frame = "world";
  }

  // TorqueJointTask
  {
    const auto c = config("TorqueJointTask", mc_rtc::Configuration{});
    const auto nJ = static_cast<Eigen::Index>(robot().refJointOrder().size());
    torqueJointTask =
        std::make_shared<mc_tasks::TorqueJointTask>(solver(), robot().robotIndex(), 100.0, c("weight", 1.0));
    torqueJointTask->setStiffness(loadGains(c, "stiffness", nJ, Eigen::VectorXd::Constant(nJ, 40.0)));
    torqueJointTask->setDamping(loadGains(c, "damping", nJ, Eigen::VectorXd::Constant(nJ, 15.0)));
    torqueJointTask->setCompensateGravity(c("compensateGravity", true));
    torqueJointWeightRatio_ = c("weightRatio", 1000.0);
  }

  // OperationalSpaceTask
  {
    const auto c = config("OperationalSpaceTask", mc_rtc::Configuration{});
    operationalSpaceTask = std::make_shared<mc_tasks::OperationalSpaceTask>(solver(), tool_frame, robot().robotIndex(),
                                                                            100.0, c("weight", 1000.0));
    Eigen::Vector6d K, D;
    K << 5.0, 5.0, 5.0, 50.0, 50.0, 50.0;
    D << 4.5, 4.5, 4.5, 15.0, 15.0, 15.0;
    operationalSpaceTask->setStiffness(load6dGains(c, "stiffness", K));
    operationalSpaceTask->setDamping(load6dGains(c, "damping", D));
    operationalSpaceTask->setCompensateGravity(c("compensateGravity", true));
    operationalSpaceTask->setCompensateExternalForces(c("compensateExternalForces", false));
    operationalSpaceTask->pinvDamping(c("pinvDamping", 0.0));
  }

  // CartesianImpedanceTask (expressed in relative_frame_name unless it is "world")
  {
    const auto c = config("CartesianImpedanceTask", mc_rtc::Configuration{});
    const auto & frame = robot().frame(tool_frame);
    if(relative_frame == "world")
    {
      cartesianImpedanceTask = std::make_shared<mc_tasks::CartesianImpedanceTask>(frame, 100.0, c("weight", 1000.0));
    }
    else
    {
      cartesianImpedanceTask = std::make_shared<mc_tasks::CartesianImpedanceTask>(frame, robot().frame(relative_frame),
                                                                                  100.0, c("weight", 1000.0));
    }
    Eigen::Vector6d K, D;
    K << 20.0, 20.0, 20.0, 300.0, 300.0, 300.0;
    D << 2.0, 2.0, 2.0, 30.0, 30.0, 30.0;
    cartesianImpedanceTask->setStiffness(load6dGains(c, "stiffness", K));
    cartesianImpedanceTask->setDamping(load6dGains(c, "damping", D));
    cartesianImpedanceTask->setCompensateGravity(c("compensateGravity", true));
    cartesianImpedanceTask->setCompensateExternalForces(c("compensateExternalForces", false));
  }

  // One button per task-state to switch quickly between them
  gui()->addElement({"Tasks"}, mc_rtc::gui::Label("Current state", [this]() { return executor_.state(); }));
  const std::vector<std::pair<std::string, std::string>> taskStates = {
      {"TorqueJointTask", "FSMTorquePDTaskTester_TorqueJoint"},
      {"OperationalSpaceTask", "FSMTorquePDTaskTester_OSC"},
      {"CartesianImpedanceTask", "FSMTorquePDTaskTester_CartesianImpedance"},
      {"OperationalSpaceTask + TorqueJointTask", "FSMTorquePDTaskTester_OSC_TorqueJoint"},
      {"CartesianImpedanceTask + TorqueJointTask", "FSMTorquePDTaskTester_CartesianImpedance_TorqueJoint"}};
  for(const auto & ts : taskStates)
  {
    const auto state = ts.second;
    gui()->addElement({"Tasks"}, mc_rtc::gui::Button(ts.first, [this, state]() { executor_.resume(state); }));
  }

  gui()->addElement(
      {"ControlMode"},
      mc_rtc::gui::Button("Switch Control Mode",
                          [this]()
                          {
                            controlModeChanged = true;
                            isTorqueMode = !isTorqueMode;
                          }),
      mc_rtc::gui::Label("Current Control Mode", [this]() { return isTorqueMode ? "Torque Mode" : "Position Mode"; }));

  logger().addLogEntry("FSMTorquePDTaskTester_isTorqueMode", [this]() { return isTorqueMode; });
  logger().addLogEntry("FSMTorquePDTaskTester_torqueError", [this]() { return torqueError; });

  datastore().make<std::string>("ControlMode", "Torque");
  datastore().make<std::string>("TorqueMode", "Custom");
  datastore().make_call("getPostureTask", [this]() -> mc_tasks::PostureTaskPtr { return postureTask; });

  mc_rtc::log::success("FSMTorquePDTaskTester init done");
}

bool FSMTorquePDTaskTester::run()
{
  computeTorqueError();
  return manageModeSwitching();
}

void FSMTorquePDTaskTester::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);
}

void FSMTorquePDTaskTester::enableExternalForcesEstimator()
{
  if(!datastore().has("EF_Estimator::isActive"))
  {
    return;
  }
  if(!datastore().call<bool>("EF_Estimator::isActive"))
  {
    datastore().call("EF_Estimator::toggleActive");
  }
}

bool FSMTorquePDTaskTester::manageModeSwitching()
{
  if(controlModeChanged)
  {
    mc_rtc::log::info("Switching to {} Mode", isTorqueMode ? "Torque" : "Position");
    datastore().assign<std::string>("ControlMode", isTorqueMode ? "Torque" : "Position");
    controlModeChanged = false;
  }

  if(isTorqueMode)
  {
    return mc_control::fsm::Controller::run(mc_solver::FeedbackType::ClosedLoopIntegrateReal);
  }
  return mc_control::fsm::Controller::run();
}

void FSMTorquePDTaskTester::computeTorqueError()
{
  const auto & robot_ = robot();
  const auto & real_robot = realRobot(robot_.name());
  const Eigen::VectorXd tau_cmd = rbd::sDofToVector(robot_.mb(), robot_.mbc().jointTorque);
  const Eigen::VectorXd tau_real = rbd::sDofToVector(robot_.mb(), real_robot.mbc().jointTorque);
  torqueError = (tau_cmd - tau_real).norm();
}
