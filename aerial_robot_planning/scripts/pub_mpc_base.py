"""
Created by jinjie on 25/03/21.
"""

from abc import ABC, abstractmethod
import rospy

from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, UInt8
from util import check_first_data_received, TrackingErrorCalculator
from util import get_tracking_frame, get_tracking_frame_height, TRACKING_FRAME_NAMES

NORMAL_LANDING_STATES = (4, 0x10)  # LAND, LOW_BATTERY
LANDING_STATES = NORMAL_LANDING_STATES + (6, 0x11)  # STOP, FORCE_LANDING


##########################################
# Base Class
##########################################
class MPCPubBase(ABC):
    """
    A base class that handles:
      - Robot name / node namespace
      - Parameter loading (T_pred, T_integ, T_samp)
      - Odom subscription of the frame tracked by the MPC & storing latest state
      - Flight state subscription to stop when the robot is landing
      - set_ref_traj publisher
      - Timer callback scaffolding (frequency check, set 'finished' flag)
      - Abstract methods for building the MultiDOFJointTrajectory and checking finish conditions
    """

    def __init__(self, robot_name: str, node_name: str, is_calc_rmse=True):
        # Basic config
        self.robot_name = robot_name
        self.node_name = node_name
        self.namespace = rospy.get_namespace().rstrip("/")
        self.is_finished = False  # Flag to indicate trajectory is complete

        # Load NMPC parameters
        try:
            self.T_horizon = rospy.get_param(f"{robot_name}/controller/nmpc/T_horizon")
            self.T_step = rospy.get_param(f"{robot_name}/controller/nmpc/T_step")
            self.T_samp = rospy.get_param(f"{robot_name}/controller/nmpc/T_samp")
            self.N_nmpc = rospy.get_param(f"{robot_name}/controller/nmpc/NN")
            self.t_nodes = rospy.get_param(f"{robot_name}/controller/nmpc/time_steps")
            self.nx = rospy.get_param(f"{robot_name}/controller/nmpc/NX")
            self.nu = rospy.get_param(f"{robot_name}/controller/nmpc/NU")
        except KeyError:
            raise KeyError("Parameters for NMPC not found! Ensure the NMPC controller is running!")

        # Store latest odometry and flight state here
        self.uav_odom = None
        self.flight_state = None

        # The reference must describe the frame tracked by the MPC cost, so use the odometry of this frame
        # NOTE: The name of the tracked frame is also sent as header.frame_id, which the C++ controller checks.
        self.tracking_frame = get_tracking_frame(robot_name)
        self.tracking_frame_name = TRACKING_FRAME_NAMES[self.tracking_frame]
        self.tracking_frame_height = get_tracking_frame_height(robot_name, self.tracking_frame)
        odom_topic = f"/{robot_name}/uav/{self.tracking_frame_name}/odom"
        rospy.loginfo(f"{self.namespace}/{self.node_name}: Tracking {self.tracking_frame}, using {odom_topic}.")
        self.odom_sub = rospy.Subscriber(odom_topic, Odometry, self._sub_odom_callback)

        self.flight_state_sub = rospy.Subscriber(f"/{robot_name}/flight_state", UInt8, self._sub_flight_state_callback)
        self.pub_land = rospy.Publisher(f"/{robot_name}/teleop_command/land", Empty, queue_size=1)

        check_first_data_received(self, "uav_odom", robot_name)
        check_first_data_received(self, "flight_state", robot_name)

        # Calculate tracking error
        if is_calc_rmse:
            self.track_err_calc = TrackingErrorCalculator()

        # data type for timer
        self.start_time = float()
        self.ts_pt_pub = float()
        self.tmr_pt_pub = None

    def start_timer(self):
        """
        Note: the timer should be manually after everything is set up.
        :return:
        """
        rospy.loginfo(f"{self.namespace}/{self.node_name}: Initialized!")

        # Start time
        self.start_time = rospy.Time.now().to_sec()

        # Timer for publishing
        self.ts_pt_pub = 0.02  # ~50Hz
        self.tmr_pt_pub = rospy.Timer(rospy.Duration.from_sec(self.ts_pt_pub), self._timer_callback)
        rospy.loginfo(f"{self.namespace}/{self.node_name}: Timer started!")

    def _sub_odom_callback(self, msg: Odometry):
        """Store the latest odometry data."""
        self.uav_odom = msg

    def _sub_flight_state_callback(self, msg: UInt8):
        """Store the latest flight state."""
        self.flight_state = msg.data

    def _descend_callback(self, timer_event: rospy.timer.TimerEvent):
        """Send the landing command again to descend, if the robot is still landing normally."""
        if self.flight_state in NORMAL_LANDING_STATES:
            rospy.loginfo(f"{self.namespace}/{self.node_name}: Leveled out. Descend!")
            self.pub_land.publish(Empty())

    def _timer_callback(self, timer_event: rospy.timer.TimerEvent):
        """Common timer callback that handles frequency checking and calls user-defined steps."""
        # 1) Check frequency
        if (timer_event.last_duration is not None) and (self.ts_pt_pub < timer_event.last_duration):
            rospy.logwarn(
                f"{self.namespace}: Control loop too slow! "
                f"ts_pt_pub: {self.ts_pt_pub * 1000:.3f} ms < "
                f"timer event duration: {timer_event.last_duration * 1000:.3f} ms"
            )

        # 2) Stop the trajectory if the robot is landing
        if self.flight_state in LANDING_STATES:
            rospy.logwarn(f"{self.namespace}/{self.node_name}: The robot is landing. Stop the trajectory!")
            self.is_finished = True
            self.tmr_pt_pub.shutdown()

            # NOTE: Without a trajectory, the controller returns to level hover at the current height after 0.5s. This
            # overwrites the landing height, so the robot would not descend. So land again after leveling out.
            if self.flight_state in NORMAL_LANDING_STATES:
                rospy.Timer(rospy.Duration.from_sec(3.0), self._descend_callback, oneshot=True)
            return

        # 3) Fill the trajectory from a child-class method
        t_has_started = rospy.Time.now().to_sec() - self.start_time
        traj_msg = self.fill_trajectory_points(t_has_started)


        # 3.1) Calculate tracking error
        if hasattr(self, "track_err_calc"):
            err_px, err_py, err_pz, err_roll, err_pitch, err_yaw = self.track_err_calc.update(self.uav_odom, traj_msg)

            rospy.loginfo_throttle(
                1,
                f"{self.namespace}/{self.node_name}: Tracking error: "
                f"pos_err = {err_px:.3f} m, {err_py:.3f} m, {err_pz:.3f} m, "
                f"ang_err = {err_roll:.3f} rad, {err_pitch:.3f} rad, {err_yaw:.3f} rad",
            )

        # 4) Publish
        self.pub_trajectory_points(traj_msg)

        # 5) Check if done from a child-class method
        # is_finished can be also set by other function to quit, so we need to check it first
        if self.is_finished:
            rospy.loginfo(f"{self.namespace}/{self.node_name}: is_finished is set to True!")

            if hasattr(self, "track_err_calc"):
                # Calculate RMSE of tracking error
                pos_rmse_norm, pos_rmse, ang_rmse_norm, ang_rmse = self.track_err_calc.get_rmse_error()

                rospy.loginfo(
                    f"\033[1;36m{self.namespace}/{self.node_name}: RMSE of tracking error: \n"
                    f"pos_err_norm = {pos_rmse_norm:.3f} m, \n"
                    f"pos_err = {pos_rmse[0]:.3f} m, {pos_rmse[1]:.3f} m, {pos_rmse[2]:.3f} m, \n"
                    f"ang_err_norm = {ang_rmse_norm:.3f} rad, \n"
                    f"ang_err = {ang_rmse[0]:.3f} rad, {ang_rmse[1]:.3f} rad, {ang_rmse[2]:.3f} rad\033[0m"
                )  # cyan highlight

                self.track_err_calc.reset()

            # Shutdown the timer
            # NOTE: Keep is_finished, since a target check (MPCSinglePtPub) can fail again once the robot leaves the
            # tolerance, which would block the waiting SMACH state forever without any reference.
            self.tmr_pt_pub.shutdown()
            return

        self.is_finished = self.check_finished(t_has_started)

    @abstractmethod
    def fill_trajectory_points(self, t_elapsed: float):
        """
        Construct and return a MultiDOFJointTrajectory or PredXU for the current time.
        Must be implemented by the child class.
        """
        pass

    @abstractmethod
    def pub_trajectory_points(self, traj_msg):
        """
        Publish the MultiDOFJointTrajectory or PredXU message.
        Must be implemented by the child class.
        """
        pass

    @abstractmethod
    def check_finished(self, t_elapsed: float) -> bool:
        """
        Return True if we are done publishing / have reached the target.
        Must be implemented by the child class.
        """
        pass
