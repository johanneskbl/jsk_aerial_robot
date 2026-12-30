#include "aerial_robot_control/nmpc/tilt_mt_no_servo_dist_nmpc_controller.h"

using namespace aerial_robot_control;

void nmpc::TiltMtNoServoDistNMPC::initMPCCostW()
{
  /* Solver weights set with dynamic reconfigure */
  // NOTE: Rac describes the difference between the servo angle command and its reference, so it replaces both the state
  // weight Qa and the weight Rac_d in TiltMtServoNMPC
  double Qp_xy, Qp_z, Qv_xy, Qv_z, Qq_xy, Qq_z, Qw_xy, Qw_z, Rt, Rac;
  getParam<double>(mpc_nh_, "Qp_xy", Qp_xy, 300);
  getParam<double>(mpc_nh_, "Qp_z", Qp_z, 400);
  getParam<double>(mpc_nh_, "Qv_xy", Qv_xy, 10);
  getParam<double>(mpc_nh_, "Qv_z", Qv_z, 10);
  getParam<double>(mpc_nh_, "Qq_xy", Qq_xy, 300);
  getParam<double>(mpc_nh_, "Qq_z", Qq_z, 300);
  getParam<double>(mpc_nh_, "Qw_xy", Qw_xy, 5);
  getParam<double>(mpc_nh_, "Qw_z", Qw_z, 5);
  getParam<double>(mpc_nh_, "Rt", Rt, 1);
  getParam<double>(mpc_nh_, "Rac", Rac, 50);

  mpc_solver_ptr_->setCostWDiagElement(0, Qp_xy);
  mpc_solver_ptr_->setCostWDiagElement(1, Qp_xy);
  mpc_solver_ptr_->setCostWDiagElement(2, Qp_z);
  mpc_solver_ptr_->setCostWDiagElement(3, Qv_xy);
  mpc_solver_ptr_->setCostWDiagElement(4, Qv_xy);
  mpc_solver_ptr_->setCostWDiagElement(5, Qv_z);
  mpc_solver_ptr_->setCostWDiagElement(6, 0);
  mpc_solver_ptr_->setCostWDiagElement(7, Qq_xy);
  mpc_solver_ptr_->setCostWDiagElement(8, Qq_xy);
  mpc_solver_ptr_->setCostWDiagElement(9, Qq_z);
  mpc_solver_ptr_->setCostWDiagElement(10, Qw_xy);
  mpc_solver_ptr_->setCostWDiagElement(11, Qw_xy);
  mpc_solver_ptr_->setCostWDiagElement(12, Qw_z);
  for (int i = mpc_solver_ptr_->NX_; i < mpc_solver_ptr_->NX_ + motor_num_; ++i)
    mpc_solver_ptr_->setCostWDiagElement(i, Rt, false);
  for (int i = mpc_solver_ptr_->NX_ + motor_num_; i < mpc_solver_ptr_->NX_ + motor_num_ + joint_num_; ++i)
    mpc_solver_ptr_->setCostWDiagElement(i, Rac, false);
}

void nmpc::TiltMtNoServoDistNMPC::initMPCConstraints()
{
  double body_rate_max, body_rate_min;
  getParam<double>(mpc_nh_, "w_max", body_rate_max, 6.0);
  getParam<double>(mpc_nh_, "w_min", body_rate_min, -6.0);
  getParam<double>(mpc_nh_, "v_max", vel_max_, 1.0);
  getParam<double>(mpc_nh_, "v_min", vel_min_, -1.0);
  getParam<double>(mpc_nh_, "thrust_max", thrust_ctrl_max_, 0.0);
  getParam<double>(mpc_nh_, "thrust_min", thrust_ctrl_min_, 0.0);
  getParam<double>(mpc_nh_, "a_max", servo_angle_max_, 3.1416);
  getParam<double>(mpc_nh_, "a_min", servo_angle_min_, -3.1416);

  /* Sanity checks */
  if (vel_max_ < 0.0 || vel_min_ > 0.0 || vel_min_ > vel_max_ || body_rate_max < 0.0 || body_rate_min > 0.0 ||
      body_rate_min > body_rate_max || servo_angle_max_ <= 0.0 || servo_angle_min_ >= 0.0 ||
      servo_angle_min_ > servo_angle_max_)
  {
    std::string err_msg = "Velocity and servo angle limits must be set such that max > 0 and min < 0 and min < max!";
    ROS_ERROR("%s", err_msg.c_str());
    throw std::runtime_error(err_msg);
  }
  if (thrust_ctrl_min_ < 0.0 || thrust_ctrl_max_ <= thrust_ctrl_min_)
  {
    std::string err_msg = "Thrust limits must be set such that 0 <= min < max!";
    ROS_ERROR("%s", err_msg.c_str());
    throw std::runtime_error(err_msg);
  }

  //  TODO: this should be set in flight_navigation
  getParam<double>(mpc_nh_, "vel_limit_takeoff", vel_limit_takeoff_, 1.0);  // m/s

  // lbx and ubx
  std::vector<int> idxbx = mpc_solver_ptr_->getConstraintsIdxbx();
  std::vector<int> idxbx_desired = { 3, 4, 5, 10, 11, 12 };  // vx, vy, vz, wx, wy, wz
  if (idxbx.size() != idxbx_desired.size() || !std::equal(idxbx.begin(), idxbx.end(), idxbx_desired.begin()))
  {
    ROS_ERROR("idxbx is not equal to idxbx_desired, we cannot set constraints lbx and ubx!");
  }

  std::vector<double> lbx = { vel_min_, vel_min_, vel_min_, body_rate_min, body_rate_min, body_rate_min };
  std::vector<double> ubx = { vel_max_, vel_max_, vel_max_, body_rate_max, body_rate_max, body_rate_max };
  mpc_solver_ptr_->setConstraintsLbx(lbx);
  mpc_solver_ptr_->setConstraintsUbx(ubx);

  // lbxe and ubxe
  std::vector<int> idxbxe = mpc_solver_ptr_->getConstraintsIdxbxe();
  std::vector<int> idxbxe_desired = idxbx_desired;
  if (idxbxe.size() != idxbxe_desired.size() || !std::equal(idxbxe.begin(), idxbxe.end(), idxbxe_desired.begin()))
  {
    ROS_ERROR("idxbx_end is not equal to idxbx_end_desired, we cannot set constraints lbxe and ubxe!");
  }
  mpc_solver_ptr_->setConstraintsLbxe(lbx);
  mpc_solver_ptr_->setConstraintsUbxe(ubx);

  // lbu and ubu
  std::vector<int> idxbu = mpc_solver_ptr_->getConstraintsIdxbu();
  std::vector<int> idxbu_desired(motor_num_ + joint_num_);
  for (int i = 0; i < motor_num_; i++)
  {
    idxbu_desired[i] = i;
  }
  for (int i = 0; i < joint_num_; i++)
  {
    idxbu_desired[motor_num_ + i] = motor_num_ + i;
  }
  if (idxbu.size() != idxbu_desired.size() || !std::equal(idxbu.begin(), idxbu.end(), idxbu_desired.begin()))
  {
    ROS_ERROR("idxbu is not equal to idxbu_desired, we cannot set constraints lbu and ubu!");
  }

  std::vector<double> lbu(motor_num_ + joint_num_, 0.0);
  std::vector<double> ubu(motor_num_ + joint_num_, 0.0);
  for (int i = 0; i < motor_num_; i++)
  {
    lbu[i] = thrust_ctrl_min_;
    ubu[i] = thrust_ctrl_max_;
  }
  for (int i = 0; i < joint_num_; i++)
  {
    lbu[motor_num_ + i] = servo_angle_min_;
    ubu[motor_num_ + i] = servo_angle_max_;
  }
  mpc_solver_ptr_->setConstraintsLbu(lbu);
  mpc_solver_ptr_->setConstraintsUbu(ubu);
}

/**
 * @brief Construct and allocate the state and control inputs from the referenced wrench
 * The servo angles are inputs instead of states, so their references are set in u.
 * @param ref_pos_w Position of the origin of T, expressed in W
 * @param ref_vel_w Linear velocity of the origin of T, expressed in W
 * @param ref_quat_wt Orientation of T w.r.t. W
 * @param ref_omega_t Angular velocity of T w.r.t. W, expressed in T
 * @param ref_wrench_b Reference wrench in the Body frame
 * @param x State vector to be filled
 * @param u Control vector to be filled
 */
void nmpc::TiltMtNoServoDistNMPC::allocateToXU(const tf::Vector3& ref_pos_w, const tf::Vector3& ref_vel_w,
                                               const tf::Quaternion& ref_quat_wt, const tf::Vector3& ref_omega_t,
                                               const Eigen::VectorXd& ref_wrench_b, std::vector<double>& x,
                                               std::vector<double>& u)
{
  // The base class sets the servo angle references in x, so x is extended temporarily to move them to u
  x.resize(13 + joint_num_);
  TiltMtServoDistNMPC::allocateToXU(ref_pos_w, ref_vel_w, ref_quat_wt, ref_omega_t, ref_wrench_b, x, u);

  for (int i = 0; i < joint_num_; i++)
    u.at(motor_num_ + i) = x.at(13 + i);
  x.resize(mpc_solver_ptr_->NX_);
}

std::vector<double> nmpc::TiltMtNoServoDistNMPC::meas2VecX(bool is_ee_centric)
{
  // The base class appends the servo angles to the state, so NBX0_ is extended temporarily to drop them afterwards
  // NOTE: Skip TiltMtServoDistNMPC::meas2VecX() since the model has no external wrench states
  mpc_solver_ptr_->NBX0_ += joint_num_;
  std::vector<double> bx0 = TiltMtServoNMPC::meas2VecX(is_ee_centric);
  mpc_solver_ptr_->NBX0_ -= joint_num_;

  bx0.resize(mpc_solver_ptr_->NBX0_);
  return bx0;
}

/**
 * @brief Fill the reference and predicted trajectory messages without the servo angle states
 * NOTE: Skip TiltMtServoNMPC::populateRecordingMsgs() since it reads the servo angles from the states
 * @param ref_msg Reference trajectory message to be filled
 * @param pred_msg Predicted trajectory message to be filled
 */
void nmpc::TiltMtNoServoDistNMPC::populateRecordingMsgs(aerial_robot_msgs::MPCTrajectory& ref_msg,
                                                        aerial_robot_msgs::MPCTrajectory& pred_msg)
{
  int NN = 3;  // same as in TiltMtServoNMPC to reduce rosbag size

  ref_msg.header.frame_id = "world";
  ref_msg.header.stamp = ros::Time::now();
  ref_msg.states.resize(NN + 1);
  ref_msg.controls.resize(NN);

  pred_msg.header = ref_msg.header;
  pred_msg.states.resize(NN + 1);
  pred_msg.controls.resize(NN);

  /* States */
  for (int i = 0; i <= NN; ++i)
  {
    const std::vector<double>& xr = mpc_solver_ptr_->xr_[i];
    const std::vector<double>& xo = mpc_solver_ptr_->xo_[i];

    // Map the reference from the Tracking frame back to the Body frame to match the predicted states
    // (only for the recording)
    tf::Vector3 pos(xr[0], xr[1], xr[2]);
    tf::Vector3 vel(xr[3], xr[4], xr[5]);
    tf::Quaternion quat(xr[7], xr[8], xr[9], xr[6]);  // (x, y, z, w)
    tf::Vector3 omega(xr[10], xr[11], xr[12]);
    convertFromTToB(pos, vel, quat, omega, pos, vel, quat, omega);

    ref_msg.states[i].position.x = pos.x();
    ref_msg.states[i].position.y = pos.y();
    ref_msg.states[i].position.z = pos.z();
    ref_msg.states[i].linear_velocity.x = vel.x();
    ref_msg.states[i].linear_velocity.y = vel.y();
    ref_msg.states[i].linear_velocity.z = vel.z();
    ref_msg.states[i].orientation.w = quat.w();
    ref_msg.states[i].orientation.x = quat.x();
    ref_msg.states[i].orientation.y = quat.y();
    ref_msg.states[i].orientation.z = quat.z();
    ref_msg.states[i].angular_velocity.x = omega.x();
    ref_msg.states[i].angular_velocity.y = omega.y();
    ref_msg.states[i].angular_velocity.z = omega.z();

    pred_msg.states[i].position.x = xo[0];
    pred_msg.states[i].position.y = xo[1];
    pred_msg.states[i].position.z = xo[2];
    pred_msg.states[i].linear_velocity.x = xo[3];
    pred_msg.states[i].linear_velocity.y = xo[4];
    pred_msg.states[i].linear_velocity.z = xo[5];
    pred_msg.states[i].orientation.w = xo[6];
    pred_msg.states[i].orientation.x = xo[7];
    pred_msg.states[i].orientation.y = xo[8];
    pred_msg.states[i].orientation.z = xo[9];
    pred_msg.states[i].angular_velocity.x = xo[10];
    pred_msg.states[i].angular_velocity.y = xo[11];
    pred_msg.states[i].angular_velocity.z = xo[12];
  }

  /* Thrust and servo angle commands */
  for (int i = 0; i < NN; ++i)
  {
    const std::vector<double>& ur = mpc_solver_ptr_->ur_[i];
    const std::vector<double>& uo = mpc_solver_ptr_->uo_[i];
    ref_msg.controls[i].thrust_cmd.assign(ur.begin(), ur.begin() + motor_num_);
    ref_msg.controls[i].servo_angle_cmd.assign(ur.begin() + motor_num_, ur.begin() + motor_num_ + joint_num_);
    pred_msg.controls[i].thrust_cmd.assign(uo.begin(), uo.begin() + motor_num_);
    pred_msg.controls[i].servo_angle_cmd.assign(uo.begin() + motor_num_, uo.begin() + motor_num_ + joint_num_);
  }
}

void nmpc::TiltMtNoServoDistNMPC::callbackMPCcfg(NMPCConfig& config, uint32_t level)
{
  using Levels = aerial_robot_msgs::DynamicReconfigureLevels;
  if (!config.nmpc_flag)
    return;

  switch (level)
  {
    case Levels::RECONFIGURE_NMPC_R_A: {
      for (int i = mpc_solver_ptr_->NX_ + motor_num_; i < mpc_solver_ptr_->NX_ + motor_num_ + joint_num_; ++i)
        mpc_solver_ptr_->setCostWDiagElement(i, config.Rac, false);
      ROS_INFO_STREAM("Change Rac for NMPC '" << config.Rac << "'");
      break;
    }
    case Levels::RECONFIGURE_NMPC_Q_A:
    case Levels::RECONFIGURE_NMPC_R_AC_D: {
      // Qa and Rac_d are replaced by Rac in this model, so they must not overwrite the weights of the inputs
      ROS_INFO_STREAM("The setting variable is not in the list!");
      break;
    }
    default: {
      TiltMtServoDistNMPC::callbackMPCcfg(config, level);
      break;
    }
  }
}

/* Plugin registration */
#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(aerial_robot_control::nmpc::TiltMtNoServoDistNMPC, aerial_robot_control::ControlBase);
