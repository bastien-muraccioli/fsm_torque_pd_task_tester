#include "FSMTorquePDTaskTester.h"
#include <Eigen/src/Core/Matrix.h>

#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/Label.h>
#include <RBDyn/MultiBodyConfig.h>

FSMTorquePDTaskTester::FSMTorquePDTaskTester(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM)
{
  selfCollisionConstraint->setCollisionsDampers(solver(), {1.1, 9.0});
  dynamicsConstraint = mc_rtc::unique_ptr<mc_solver::DynamicsConstraint>(
      new mc_solver::DynamicsConstraint(
          robots(), 0, {0.1, 0.01, 0.0, 1.8, 70.0}, 0.9, true));
  solver().addConstraintSet(dynamicsConstraint);

  // Remove the default posture task created by the FSM
  solver().removeTask(getPostureTask(robot().name()));

  auto & real_robot = realRobot(robots()[0].name());
  // const auto jointNames = real_robot.refJointOrder();
  // const auto nbActuatedJoints = real_robot.mb().nrDof();
  // const auto torqueSize = real_robot.mbc().jointTorque.size();

  // const auto & q_dot_mbc = real_robot.mbc().alpha;
  // const auto q_dot = rbd::sDofToVector(real_robot.mb(), q_dot_mbc);

  // mc_rtc::log::info("Robot has {} dof, {} torque entries, {} joints, {} qdot size", nbActuatedJoints, torqueSize, jointNames.size(), q_dot.size());



  torqueJointTask = std::make_shared<mc_tasks::TorqueJointTask>(
      solver(), robot().robotIndex(), 100.0, 1);

  const int nbActuatedJoints = robots()[0].refJointOrder().size();

  // Kinova:
  Eigen::VectorXd jointStiffness = Eigen::VectorXd::Zero(nbActuatedJoints);
  Eigen::VectorXd jointDamping = Eigen::VectorXd::Zero(nbActuatedJoints);

  jointStiffness << 40.0, 40.0, 40.0, 40.0, 15.0, 15.0, 15.0;
  jointDamping << 15.0, 15.0, 15.0, 15.0, 8.5, 8.5, 8.5;

  // jointStiffness << 2000, 2000, 2000, 2000, 500, 500, 500;
  // jointDamping << 100, 100, 100, 100, 50, 50, 50;


  torqueJointTask->setStiffness(jointStiffness);
  torqueJointTask->setDamping(jointDamping);
  // torqueJointTask->setDeriveVelocityTargetFromPosition(true);
  torqueJointTask->setCompensateGravity(true);

  // Print available frames
  for(const auto & frame : robots()[0].frames())
  {
    mc_rtc::log::info("Frame: {}", frame);
  }

  std::string tool_frame = config("frame_name", (std::string) "tool_frame");
  std::string relative_frame = config("relative_frame_name", (std::string) "world");
  // torqueCartesianTask = std::make_shared<mc_tasks::TorqueCartesianTask>(
  //     solver(), tool_frame, robot().robotIndex(), 200.0, 1000.0);
  // // torqueCartesianTask->setDeriveVelocityTargetFromPosition(true);
  // // torqueCartesianTask->setCompensateGravity(true);
  // solver().addTask(torqueCartesianTask);

  // Check if tool frame is valid if not take the last frame of the robot
  if(!robots()[0].hasFrame(tool_frame))
  {
    mc_rtc::log::warning("Frame {} not found in robot {}, using last frame instead", tool_frame, robots()[0].name());
    tool_frame = robots()[0].frames().back();
    mc_rtc::log::warning("Using frame {} instead", tool_frame);
  }

  operationalSpaceTask = std::make_shared<mc_tasks::OperationalSpaceTask>(
      solver(), tool_frame, robot().robotIndex(), 1000.0);
  operationalSpaceTask->setCompensateGravity(false);
  operationalSpaceTask->setStiffnessTranslational(0.0);
  operationalSpaceTask->setDampingTranslational(0.0);
  operationalSpaceTask->setStiffnessRotational(0.0);
  operationalSpaceTask->setDampingRotational(0.0);

  compliantPostureTask = std::make_shared<mc_tasks::CompliantPostureTask>(
      solver(), robot().robotIndex(), 100.0, 1);
  compliantPostureTask->makeCompliant(true);

  // operationalSpaceTask->setStiffnessTranslational(50.0);
  // operationalSpaceTask->setDampingTranslational(15.0);
  // operationalSpaceTask->setStiffnessRotational(5.0);
  // operationalSpaceTask->setDampingRotational(4.5);
  

  wrenchTask = std::make_shared<mc_tasks::WrenchTask>(
      tool_frame, robots(), robot().robotIndex(), 1000.0);

  // torqueCartesianTask_test = std::make_shared<mc_tasks::TorqueCartesianTask_test>(
  //     solver(), tool_frame, robot().robotIndex(), 50.0, 50000.0);
  // // torqueCartesianTask_test->setCompensateGravity(true);
  // solver().addTask(torqueCartesianTask_test);

  // torquePDCartesianTask = std::make_shared<mc_tasks::TorquePDCartesianTask>(
  //     solver(), tool_frame, robot().robotIndex(), 10.0, 50000.0);
  // torquePDCartesianTask->setDamping(10.0);
  // torquePDCartesianTask->setCompensateGravity(true);
  
  // solver().addTask(torquePDCartesianTask);

  // torquePDRelativeCartesianTask = std::make_shared<mc_tasks::TorquePDRelativeCartesianTask>(
  //     solver(), tool_frame, relative_frame, robots(), robot().robotIndex());
  // torquePDRelativeCartesianTask->setCompensateGravity(true);
  // solver().addTask(torquePDRelativeCartesianTask);

  gui()->addElement({"ControlMode"}, 
    mc_rtc::gui::Button("Switch Control Mode", [this]()
      {
        controlModeChanged = true;
        isTorqueMode = !isTorqueMode;
      }),
      mc_rtc::gui::Label("Current Control Mode", [this]()
        {
          return isTorqueMode ? "Torque Mode" : "Position Mode";
        })
    );

  logger().addLogEntry("FSMTorquePDTaskTester_isTorqueMode", [this]() { return isTorqueMode; });
  logger().addLogEntry("FSMTorquePDTaskTester_torqueError", [this]() { return torqueError; });

  datastore().make<std::string>("ControlMode", "Torque");
  datastore().make<std::string>("TorqueMode", "Custom");
  // datastore().make<std::string>("ControlMode", "Position");
  datastore().make_call("getPostureTask", [this]() -> mc_tasks::PostureTaskPtr { return postureTask; });

  mc_rtc::log::success("FSMTorquePDTaskTester init done ");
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

bool FSMTorquePDTaskTester::manageModeSwitching()
{
  if(controlModeChanged)
  {
    if(isTorqueMode)
    {
      mc_rtc::log::info("Switching to Torque Mode");
      datastore().assign<std::string>("ControlMode", "Torque");
    }
    else
    {
      mc_rtc::log::info("Switching to Position Mode");
      datastore().assign<std::string>("ControlMode", "Position");
    }
    controlModeChanged = false;
  }

  if(isTorqueMode)
  {
    return mc_control::fsm::Controller::run(
          mc_solver::FeedbackType::ClosedLoopIntegrateReal);
  }
  else 
  {
    return mc_control::fsm::Controller::run();
  }
}

void FSMTorquePDTaskTester::computeTorqueError()
{
  auto & robot_ = robots().robot(robot().robotIndex());
  auto & real_robot = realRobot(robot().name());
  auto tau_cmd = robot_.mbc().jointTorque;
  auto tau_real = real_robot.mbc().jointTorque;

  Eigen::VectorXd tau_cmd_vec = rbd::sDofToVector(robot_.mb(), tau_cmd);
  Eigen::VectorXd tau_real_vec = rbd::sDofToVector(robot_.mb(), tau_real);
  torqueError = (tau_cmd_vec - tau_real_vec).norm();
}
