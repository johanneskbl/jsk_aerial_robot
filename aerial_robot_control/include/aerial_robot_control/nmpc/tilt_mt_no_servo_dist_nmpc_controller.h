#ifndef TILT_MT_NO_SERVO_DIST_NMPC_CONTROLLER_H
#define TILT_MT_NO_SERVO_DIST_NMPC_CONTROLLER_H

#include "aerial_robot_control/nmpc/tilt_mt_servo_dist_nmpc_controller.h"

namespace aerial_robot_control
{

namespace nmpc
{

/**
 * @brief MPC controller without a servo angle model
 * The servo angle is only an input, i.e., the servos are assumed to follow their command instantaneously.
 * The state is [p, v, q, w].
 * The input is [thrust, alpha].
 * Additionally, an I-term is added as acados parameters but it has no external wrench state.
 */
class TiltMtNoServoDistNMPC : public TiltMtServoDistNMPC
{
protected:
  /* Initialization methods */
  void initMPCCostW() override;
  void initMPCConstraints() override;

  /* State methods */
  using TiltMtServoDistNMPC::meas2VecX;
  std::vector<double> meas2VecX(bool is_ee_centric) override;

  /* Update methods */
  void populateRecordingMsgs(aerial_robot_msgs::MPCTrajectory& ref_msg,
                             aerial_robot_msgs::MPCTrajectory& pred_msg) override;

  /* Control methods */
  void allocateToXU(const tf::Vector3& ref_pos_w, const tf::Vector3& ref_vel_w, const tf::Quaternion& ref_quat_wt,
                    const tf::Vector3& ref_omega_t, const Eigen::VectorXd& ref_wrench_b, std::vector<double>& x,
                    std::vector<double>& u) override;

  /* Callback methods */
  void callbackMPCcfg(NMPCConfig& config, uint32_t level) override;
};

}  // namespace nmpc

}  // namespace aerial_robot_control

#endif  // TILT_MT_NO_SERVO_DIST_NMPC_CONTROLLER_H
