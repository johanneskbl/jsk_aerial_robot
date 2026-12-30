//
// Created by lijinjie on 23/11/29.
//

#ifndef TILT_MT_SERVO_NMPC_CONTROLLER_H
#define TILT_MT_SERVO_NMPC_CONTROLLER_H

#include "aerial_robot_control/nmpc/base_mpc_controller.h"
#include "aerial_robot_control/control/utils/servo_estimator.h"
#include "aerial_robot_control/control/utils/body_state_estimator.h"

#include <angles/angles.h>

/* Dynamic reconfigure */
#include "aerial_robot_msgs/DynamicReconfigureLevels.h"
#include "aerial_robot_control/NMPCConfig.h"
#include <dynamic_reconfigure/server.h>

/* ROS messages */
#include "trajectory_msgs/MultiDOFJointTrajectory.h"
#include "trajectory_msgs/MultiDOFJointTrajectoryPoint.h"
#include "sensor_msgs/JointState.h"
#include "aerial_robot_msgs/PredXU.h"
#include "aerial_robot_msgs/MPCState.h"
#include "aerial_robot_msgs/MPCControl.h"
#include "aerial_robot_msgs/MPCTrajectory.h"
#include "aerial_robot_msgs/FixRotor.h"
#include "spinal/FourAxisCommand.h"
#include "spinal/DesireCoord.h"

/* Actions */
#include "actionlib/server/simple_action_server.h"
#include "aerial_robot_msgs/TrackTrajAction.h"
#include "aerial_robot_msgs/TrackTrajFeedback.h"
#include "aerial_robot_msgs/TrackTrajGoal.h"
#include "aerial_robot_msgs/TrackTrajResult.h"

using MPCControlDynamicConfig = dynamic_reconfigure::Server<aerial_robot_control::NMPCConfig>;

namespace aerial_robot_control
{

namespace nmpc
{

/**
 * @brief MPC controller with a servo angle model
 * The state is [p, v, q, w, alpha].
 * The input is [thrust, alpha].
 */
class TiltMtServoNMPC : public BaseMPC
{
public:
  TiltMtServoNMPC() = default;  // Note that constructor should not have arguments by rule of rospluginlib
  ~TiltMtServoNMPC() override = default;
  void initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                  boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                  boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator,
                  boost::shared_ptr<aerial_robot_navigation::BaseNavigator> navigator, double ctrl_loop_du) override;
  void activate() override;
  void reset() override;
  bool update() override;

protected:
  ros::Publisher pub_flight_cmd_;      // for rotor control (spinal)
  ros::Publisher pub_gimbal_control_;  // for gimbal control (spinal)
  ros::Publisher pub_record_ref_;      // for recording
  ros::Publisher pub_record_pred_;     // for recording

  std::vector<boost::shared_ptr<MPCControlDynamicConfig>> mpc_reconf_servers_;

  ros::Subscriber sub_joint_states_;
  ros::Subscriber sub_set_rpy_;
  ros::Subscriber sub_set_ref_x_u_;
  ros::Subscriber sub_set_traj_;
  ros::Subscriber sub_set_fixed_rotor_;

  double t_rotor_;
  double thrust_ctrl_max_;
  double thrust_ctrl_min_;
  int joint_num_;
  double t_servo_;
  double servo_angle_max_;
  double servo_angle_min_;
  BodyStateEstimator body_estimator_;
  ServoEstimator joint_estimator_;
  std::vector<double> joint_angles_;
  std::vector<double> joint_angles_est_;
  ros::Time joint_states_time_;
  bool is_gimbal_centered_ = false;

  int idx_p_quat_end_ = 0;
  int idx_p_phys_end_ = 0;

  Eigen::MatrixXd alloc_mat_;
  Eigen::MatrixXd alloc_mat_pinv_;

  aerial_robot_msgs::PredXU x_u_ref_;  // TODO: maybe we should remove x_u_ref_ and use xr_ & ur_ inside mpc_solver_ptr_
  spinal::FourAxisCommand flight_cmd_;
  sensor_msgs::JointState gimbal_ctrl_cmd_;

  bool is_traj_tracking_ = false;  // TODO: tmp value. should be combined with inner traj. tracking in the future
  trajectory_msgs::MultiDOFJointTrajectory last_traj_msg_;

  // Singularity points
  int alloc_type_ = 0;
  double ft_thresh_;
  int rotor_idx_prev_ = -1;
  Eigen::MatrixXd alloc_mat_del_rotor_inv_;

  // Fixing rotor
  bool is_set_fix_rotor_ = false;
  aerial_robot_msgs::FixRotor fix_rotor_msg_;

  // Takeoff and landing velocity limits
  bool has_restored_vel_ = false;  // whether the velocity is restored to set value when hovering
  double vel_max_, vel_min_, vel_limit_takeoff_;
  std::vector<float> touchdown_thrust_;  // last thrust command of the MPC, ramped down during touchdown

  /* Initialization methods */
  virtual void initPlugins() {};
  void initGeneralParams() override;
  void initMPCCostW() override;
  void initMPCConstraints() override;
  virtual inline void initActuatorStates() {
    joint_angles_.resize(joint_num_, 0.0);
    joint_angles_est_.resize(joint_num_, 0.0);
  };

  /* Reset methods */
  virtual void resetPlugins() {};
  void resetSolver() override;

  /* Activate methods */
  virtual void initMPCPhysicalParams();
  virtual void initAllocMat();
  std::vector<double> getPhysicalParams() const;

  /* State methods */
  virtual void estimateJointStates();
  virtual std::vector<double> meas2VecX(bool is_ee_centric);
  inline std::vector<double> meas2VecX() override { return meas2VecX(false); }

  /* Update methods */
  void controlCore() override;
  void sendCmd() override;
  void publishRecording() override;
  virtual void populateRecordingMsgs(aerial_robot_msgs::MPCTrajectory& ref_msg,
                                     aerial_robot_msgs::MPCTrajectory& pred_msg);
  void modifyVelConstraints(double vel_min, double vel_max) const;

  /* Control methods */
  void prepareMPCRef();
  virtual void prepareMPCParams();
  virtual void setXrUrRef(const tf::Vector3& ref_pos_w, const tf::Vector3& ref_vel_w, const tf::Vector3& ref_acc_w,
                          const tf::Quaternion& ref_quat_wt, const tf::Vector3& ref_omega_t,
                          const tf::Vector3& ref_ang_acc_t, const int& horizon_idx);
  virtual void allocateToXU(const tf::Vector3& ref_pos_w, const tf::Vector3& ref_vel_w,
                            const tf::Quaternion& ref_quat_wt, const tf::Vector3& ref_omega_t,
                            const Eigen::VectorXd& ref_wrench_b, std::vector<double>& x, std::vector<double>& u);
  virtual void allocateToXUwOneFixedRotor(int fix_rotor_idx, double fix_ft, double fix_alpha,
                                          const Eigen::VectorXd& ref_wrench_b, std::vector<double>& x,
                                          std::vector<double>& u);

  /* Callback methods */
  virtual void callbackJointStates(const sensor_msgs::JointStateConstPtr& msg);
  void callbackSetRPY(const spinal::DesireCoordConstPtr& msg);
  void callbackSetRefXU(const aerial_robot_msgs::PredXUConstPtr& msg) override;
  void callbackSetRefTraj(const trajectory_msgs::MultiDOFJointTrajectoryConstPtr& msg);
  void callbackSetFixedRotor(const aerial_robot_msgs::FixRotorConstPtr& msg);
  virtual void callbackMPCcfg(NMPCConfig& config, uint32_t level);

  /* Continuity methods */
  double ensureOneServoContinuity(double a_ref, int idx) const;
  std::vector<double> ensureAllServoContinuity(std::vector<double>& a_ref_vec) const;

private:
  /* Continuity variables */
  tf::Quaternion q_prev_;
  tf::Quaternion tracked_target_q_wt_prev_;
  std::vector<tf::Quaternion> quat_ref_prev_;
};

}  // namespace nmpc

}  // namespace aerial_robot_control

#endif  // TILT_MT_SERVO_NMPC_CONTROLLER_H
