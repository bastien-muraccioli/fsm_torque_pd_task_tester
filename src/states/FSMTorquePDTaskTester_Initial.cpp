#include "FSMTorquePDTaskTester_Initial.h"
#include <mc_tvm/RobotFrame.h>
#include "../FSMTorquePDTaskTester.h"

void FSMTorquePDTaskTester_Initial::configure(const mc_rtc::Configuration & config) {}

void FSMTorquePDTaskTester_Initial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  // Enable feedback from external forces estimator
  if (!ctl.datastore().call<bool>("EF_Estimator::isActive")) {
    ctl.datastore().call("EF_Estimator::toggleActive");
  }
  ctl.solver().addTask(ctl.torqueJointTask);
}

bool FSMTorquePDTaskTester_Initial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  // output("OK");

  // Eigen::VectorXd torqueNullSpace = Eigen::VectorXd::Zero(ctl.robots().robot(0).mb().nrDof());

  // auto & robot_ = ctl.robots().robot(ctl.robot().robotIndex());
  // auto & real_robot = ctl.realRobot(robot_.name());
  // // Jacobian end effector
  // auto & robotFrame = robot_.frame("tool_frame").tvm_frame();
  // auto & Jrbd = robotFrame.rbdJacobian();
  // Eigen::MatrixXd shortJacMat = Eigen::MatrixXd(6, Jrbd.dof());
  // Eigen::MatrixXd jacMat_ = Eigen::MatrixXd(6, robot_.mb().nrDof());


  // // Pseudo-inverse via SVD for numerical safety
  // Eigen::MatrixXd JcJcT = jacMat_ * jacMat_.transpose();
  // Eigen::MatrixXd Jc_pinv = jacMat_.transpose()
  //     * JcJcT.completeOrthogonalDecomposition().pseudoInverse();
  // // Null-space projector: I - Jc^+ Jc
  // Eigen::MatrixXd N = Eigen::MatrixXd::Identity(torqueNullSpace.size(), torqueNullSpace.size())
  //                     - Jc_pinv * jacMat_;

  
  // int nbActuatedJoints = ctl.robots()[0].refJointOrder().size();
  // Eigen::VectorXd jointStiffness = Eigen::VectorXd::Zero(nbActuatedJoints);
  // Eigen::VectorXd jointDamping = Eigen::VectorXd::Zero(nbActuatedJoints);

    
  // jointStiffness << 40.0, 40.0, 40.0, 40.0, 15.0, 15.0, 15.0;
  // jointDamping << 15.0, 15.0, 15.0, 15.0, 8.5, 8.5, 8.5;
  
  // Eigen::VectorXd initPos = Eigen::VectorXd::Zero(robot_.mb().nrDof());

  // const auto & q_mbc = robot_.mbc().q;
  // const auto & q_dot_mbc = robot_.mbc().alpha;

  // Eigen::VectorXd q_dot = rbd::sDofToVector(robot_.mb(), q_dot_mbc);
  // Eigen::VectorXd q = rbd::sDofToVector(robot_.mb(), q_mbc);


  // torqueNullSpace = N * (jointStiffness.asDiagonal() * (initPos - q) - jointDamping.asDiagonal() * q_dot);

  // ctl.torqueJointTask->setTorqueFeedforward(torqueNullSpace);

  return false;
}

void FSMTorquePDTaskTester_Initial::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<FSMTorquePDTaskTester &>(ctl_);
  ctl.solver().removeTask(ctl.torqueJointTask);
}

EXPORT_SINGLE_STATE("FSMTorquePDTaskTester_Initial", FSMTorquePDTaskTester_Initial)
