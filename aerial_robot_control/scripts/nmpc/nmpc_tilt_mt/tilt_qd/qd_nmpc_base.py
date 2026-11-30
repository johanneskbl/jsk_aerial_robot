import os
from abc import abstractmethod
import numpy as np
import casadi as ca
from acados_template import AcadosModel, AcadosOcpSolver, AcadosSim, AcadosSimSolver
from ..rh_base import RecedingHorizonBase
from .qd_reference_generator import QDNMPCReferenceGenerator


class QDNMPCBase(RecedingHorizonBase):
    """
    Base class for all NMPC controllers for quadrotors.
    Inherits from RecedingHorizonBase which also lays foundations for MHE classes.
    """

    def __init__(self, method: str = "nmpc", build: bool = True):
        # The child classes only have specifications which define the controller specifications and need to set the following flags:
        if not hasattr(self, "model_name"):
            self.model_name = None  # Variable defined here only for type hinting
            raise AttributeError("Model name not set in the child class.")
        if not hasattr(self, "phys"):
            self.phys = None
            raise AttributeError("Physical parameters not set in the child class.")
        if not hasattr(self, "num_servos"):
            self.num_servos = None
            raise AttributeError("Number of servos not set in the child class.")
        if not hasattr(self, "num_rotors"):
            self.num_rotors = None
            raise AttributeError("Number of rotors not set in the child class.")
        # - tilt: Flag to include tiltable rotors. If not included, the quadrotor is assumed to be a fixed quadrotor.
        if not hasattr(self, "tilt"):
            self.tilt = False
            raise AttributeError("Tilt flag not set in the child class.")
        # - include_servo_model: Flag to include the servo model based on the angle alpha (a) between frame E (end of arm) and R (rotor). If not included, angle control is assumed to be equal to angle state.
        if not hasattr(self, "include_servo_model"):
            self.include_servo_model = False
            raise AttributeError("Servo model flag not set in the child class.")
        # - include_servo_derivative: Flag to include the servo angle velocity as control input
        if not hasattr(self, "include_servo_derivative"):
            self.include_servo_derivative = False
        # - include_servo_second_order: Flag to use second-order servo dynamics in state and for the cost function instead of first-order.
        # [!] This means the servo acceleration is predicted. If not included, the angle velocity control is assumed to be equal to the angle velocity state.
        # [!] This does NOT mean that the servo dynamics is modelled as a second-order system!
        if not hasattr(self, "include_servo_second_order"):
            self.include_servo_second_order = False
        # - include_thrust_model: Flag to include dynamics from rotor and use thrust as state. If not included, thrust control is assumed to be equal to thrust state.
        if not hasattr(self, "include_thrust_model"):
            self.include_thrust_model = False
            raise AttributeError("Thrust model flag not set in the child class.")
        # - include_thrust_derivative: Flag to include the thrust velocity as control input
        if not hasattr(self, "include_thrust_derivative"):
            self.include_thrust_derivative = False
        # - include_thrust_second_order: Flag to use second-order thrust dynamics in state and for the cost function instead of first-order
        # [!] This means the thrust acceleration is predicted. If not included, the thrust velocity control is assumed to be equal to the thrust velocity state.
        # [!] This does NOT mean that the thrust dynamics is modelled as a second-order system!
        if not hasattr(self, "include_thrust_second_order"):
            self.include_thrust_second_order = False

        # - include_differential_allocation: Flag to use differential allocation, i.e., to include wrench as a state to set its reference and use it for nullspace control.
        if not hasattr(self, "include_differential_allocation"):
            self.include_differential_allocation = False
        # - include_nullspace_control: Flag to use nullspace projection for differential allocation. Requires both servo and thrust derivatives to be included in the model.
        if not hasattr(self, "include_nullspace_control"):
            self.include_nullspace_control = False

        # Add height constraint to not go below ground level
        if not hasattr(self, "include_floor_bounds"):
            self.include_floor_bounds = False

        # Disturbance on each rotor individually was investigated into but didn't properly work, therefore only disturbance on CoG implemented.
        # include_cog_dist_parameter are for I-term, which accounts for model error. include_cog_dist_model are for disturbances.
        # - include_cog_dist_parameter: Flag to include disturbance on the CoG into the acados model parameters.
        if not hasattr(self, "include_cog_dist_parameter"):
            self.include_cog_dist_parameter = False
            raise AttributeError("CoG disturbance parameter flag not set in the child class.")

        # Small noise on the nominal thrust of each rotor in Body frame.
        # - include_motor_noise_parameter: Flag to include motor noise into the acados model parameters.
        if not hasattr(self, "include_motor_noise_parameter"):
            self.include_motor_noise_parameter = False

        # These two variables are only for impedance control
        # - include_cog_dist_model: Flag to include disturbance on the CoG into the acados model state.
        if not hasattr(self, "include_cog_dist_model"):
            self.include_cog_dist_model = False
        # - include_impedance: Flag to include virtual mass and inertia to calculate impedance cost. Doesn't add any functionality for the model.
        if not hasattr(self, "include_impedance"):
            self.include_impedance = False

        # - include_quaternion_constraint: Flag to include unit quaternion constraint.
        if not hasattr(self, "include_quaternion_constraint"):
            self.include_quaternion_constraint = False

        # - include_soft_constraints: Flag to include soft constraints for the state.
        if not hasattr(self, "include_soft_constraints"):
            self.include_soft_constraints = False

        # Safeguards
        if self.include_servo_model and not self.tilt:
            raise ValueError("Servo model can only be included if tiltable rotors are used.")
        if self.include_servo_derivative and not self.include_servo_model:
            raise ValueError("Servo derivative can only work with servo angle defined as state.")
        if self.include_servo_second_order and not self.include_servo_derivative:
            raise ValueError("Second-order servo dynamics can only work active when servo derivative is included.")
        if self.include_thrust_derivative and not self.include_thrust_model:
            raise ValueError("Thrust derivative can only work with thrust defined as state.")
        if self.include_thrust_second_order and not self.include_thrust_derivative:
            raise ValueError("Second-order thrust dynamics can only work when thrust derivative is included.")
        if self.include_differential_allocation and not (self.include_servo_model or self.include_thrust_model):
            raise ValueError("Differential allocation needs at least servo angle or thrust defined as states.")
        if self.include_differential_allocation and not (self.include_servo_derivative or self.include_thrust_derivative):
            raise ValueError("Differential allocation currently assumes controls to be servo angle and thrust velocity at some points.")
        if self.include_nullspace_control and not self.include_differential_allocation:
            raise ValueError("Nullspace projection can only be used if differential allocation is included.")
        if self.include_impedance and (not self.include_cog_dist_model or not self.include_cog_dist_parameter):
            raise ValueError("Impedance cost can only be calculated if disturbance flags are activated.")

        self.acados_parameters = None  # initial value for parameters in acados. Mainly for physical parameters.

        # Call RecedingHorizon constructor coming as NMPC method
        super().__init__(method, build)

        # Create Reference Generator object
        self._reference_generator = self._create_reference_generator()

    def get_reference_generator(self) -> QDNMPCReferenceGenerator:
        return self._reference_generator

    # fmt: off
    def create_acados_model(self) -> AcadosModel:
        """
        Define generic state-space, acados model parameters, control inputs for kinematics of a quadrotor.
        Calculate transformation matrix from robot's architecture to compute internal wrench.
        Assemble acados model based on given cost function.
        """
        # Standard state-space (Note: store in self to access for cost function in child controller class)
        self.p = ca.MX.sym("p", 3)  # Position
        self.v = ca.MX.sym("v", 3)  # Linear velocity in World frame (inertial reference for Newton's laws)
        self.q = ca.MX.sym("q", 4)  # Quaternion (representing orientation of the Body frame relative to the World frame)
        self.qw = self.q[0]
        self.qx = self.q[1]
        self.qy = self.q[2]
        self.qz = self.q[3]
        self.w = ca.MX.sym("w", 3)  # Angular velocity in Body frame (principal axes, diagonal inertia matrix)
        self.wx = self.w[0]
        self.wy = self.w[1]
        self.wz = self.w[2]
        state = ca.vertcat(self.p, self.v, self.q, self.w)

        # - Extend state-space by dynamics of servo angles (actual)
        # Differentiate between actual angles and control angles
        # Note: If servo angle is not used as control input the model for omnidirectional Quadrotor
        # has been observed to be unstable (see https://arxiv.org/abs/2405.09871).
        if self.include_servo_model:
            self.a_s = ca.MX.sym("a_s", self.num_servos)
            self.servo_start_idx = state.size()[0]
            state = ca.vertcat(state, self.a_s)
            self.servo_end_idx = state.size()[0]

        # - Extend state-space by second-order dynamics of servo angles (modeled)
        if self.include_servo_second_order:
            self.ad_s = ca.MX.sym("ad_s", self.num_servos)
            self.servo_vel_start_idx = state.size()[0]
            state = ca.vertcat(state, self.ad_s)
            self.servo_vel_end_idx = state.size()[0]

        # - Extend state-space by dynamics of rotor (actual)
        # Differentiate between actual thrust and control thrust
        if self.include_thrust_model:
            self.ft_s = ca.MX.sym("ft_s", self.num_rotors)
            self.thrust_start_idx = state.size()[0]
            state = ca.vertcat(state, self.ft_s)
            self.thrust_end_idx = state.size()[0]

        # - Extend state-space by second-order dynamics of rotor (modeled)
        if self.include_thrust_second_order:
            self.ftd_s = ca.MX.sym("ftd_s", self.num_rotors)
            self.thrust_vel_start_idx = state.size()[0]
            state = ca.vertcat(state, self.ftd_s)
            self.thrust_vel_end_idx = state.size()[0]

        # - Extend state-space by internal wrench in Body frame (modeled)
        if self.include_differential_allocation:
            # Forces and torques generated in Body frame as a function of the thrust and servo angles
            self.fu_b_s = ca.MX.sym("fu_b_s", 3)
            self.tau_b_s = ca.MX.sym("tau_b_s", 3)
            self.wrench_state_start_idx = state.size()[0]
            state = ca.vertcat(state, self.fu_b_s, self.tau_b_s)
            self.wrench_state_end_idx = state.size()[0]

        # - Extend state-space by disturbance on CoG (actual)
        # Differentiate between actual disturbance set as state and set as parameter
        if self.include_cog_dist_model:
            # Force disturbance applied to CoG in World frame
            self.fds_w = ca.MX.sym("fds_w", 3)
            # Torque disturbance applied to CoG in Body frame
            self.tau_ds_b = ca.MX.sym("tau_ds_b", 3)
            self.cog_dist_state_start_idx = state.size()[0]
            state = ca.vertcat(state, self.fds_w, self.tau_ds_b)
            self.cog_dist_state_end_idx = state.size()[0]
        else:
            self.fds_w = ca.MX.zeros(3)
            self.tau_ds_b = ca.MX.zeros(3)

        # Control inputs
        # - Forces from thrust at each rotor
        if not self.include_thrust_derivative:
            self.ft_c = ca.MX.sym("ft_c", self.num_rotors)
            controls = ca.vertcat(self.ft_c)
        else:
            self.ftd_c = ca.MX.sym("ftd_c", self.num_rotors)  # Thrust velocity
            controls = ca.vertcat(self.ftd_c)
        # - Servo angle for tiltable rotors (actuated)
        if self.tilt:
            if not self.include_servo_derivative:
                self.a_c = ca.MX.sym("a_c", self.num_servos)
                controls = ca.vertcat(controls, self.a_c)
            else:
                self.ad_c = ca.MX.sym("ad_c", self.num_servos)  # Servo angle velocity
                controls = ca.vertcat(controls, self.ad_c)

        # Model parameters
        self.qwr = ca.MX.sym("qwr")     # Reference for quaternions
        self.qxr = ca.MX.sym("qxr")
        self.qyr = ca.MX.sym("qyr")
        self.qzr = ca.MX.sym("qzr")
        parameters = ca.vertcat(self.qwr, self.qxr, self.qyr, self.qzr)

        # Physical parameters as acados parameters (can be overwritten at runtime!)
        mass = ca.MX.sym("mass")
        gravity = ca.MX.sym("gravity")

        Ixx = ca.MX.sym("Ixx")
        Iyy = ca.MX.sym("Iyy")
        Izz = ca.MX.sym("Izz")

        kq_d_kt = ca.MX.sym("kq_d_kt")  # Coupling factor between thrust and torque

        dr1 = ca.MX.sym("dr1")          # Distance from CoG to rotors
        dr2 = ca.MX.sym("dr2")
        dr3 = ca.MX.sym("dr3")
        dr4 = ca.MX.sym("dr4")
        dr = ca.vertcat(dr1, dr2, dr3, dr4)

        p1_b = ca.MX.sym("p1_b", 3)     # Position of rotors in Body frame
        p2_b = ca.MX.sym("p2_b", 3)
        p3_b = ca.MX.sym("p3_b", 3)
        p4_b = ca.MX.sym("p4_b", 3)
        p_b = ca.horzcat(p1_b, p2_b, p3_b, p4_b).T

        # Rotor geometry for allocation
        self.rotor_p_b = [p1_b, p2_b, p3_b, p4_b]
        self.rotor_dr = [dr1, dr2, dr3, dr4]
        self.kq_d_kt = kq_d_kt

        self.t_rotor = ca.MX.sym("t_rotor")  # Time constant of thrust dynamics
        self.t_servo = ca.MX.sym("t_servo")  # Time constant of servo dynamics

        # added on 2025-07-16: add the pose of end-effector
        # position and quaternion of an end-effector in CoG frame
        self.ee_p = ca.MX.sym("ee_p", 3)
        self.ee_q = ca.MX.sym("ee_qwxyz", 4)  # qw, qx, qy, qz

        phys_params = ca.vertcat(mass, gravity, Ixx, Iyy, Izz, kq_d_kt,
                                dr1, p1_b, dr2, p2_b, dr3, p3_b, dr4, p4_b, self.t_rotor, self.t_servo,
                                self.ee_p, self.ee_q)
        parameters = ca.vertcat(parameters, phys_params)

        # - Extend model parameters by CoG disturbance
        if self.include_cog_dist_parameter:
            # Force disturbance applied to CoG in World frame
            self.fdp_w = ca.MX.sym("fdp_w", 3)
            # Torque disturbance applied to CoG in Body frame
            self.tau_dp_b = ca.MX.sym("tau_dp_b", 3)

            self.cog_dist_param_start_idx = parameters.size()[0]
            parameters = ca.vertcat(parameters, self.fdp_w, self.tau_dp_b)
            self.cog_dist_param_end_idx = parameters.size()[0]
        else:
            self.fdp_w = ca.MX.zeros(3)
            self.tau_dp_b = ca.MX.zeros(3)

        # - Extend model parameters by virtual mass and inertia for impedance cost function
        if self.include_impedance:
            mpx = ca.MX.sym("mpx")  # Virtual mass (p = position)
            mpy = ca.MX.sym("mpy")
            mpz = ca.MX.sym("mpz")
            self.mp = ca.vertcat(mpx, mpy, mpz)

            mqx = ca.MX.sym("mqx")  # Virtual inertia (q = quaternion)
            mqy = ca.MX.sym("mqy")
            mqz = ca.MX.sym("mqz")
            self.mq = ca.vertcat(mqx, mqy, mqz)

            parameters = ca.vertcat(parameters, self.mp, self.mq)

        # - Extend model parameters by noise on the nominal thrust of each rotor in Body frame
        if self.include_motor_noise_parameter:
            self.fnp_b = ca.MX.sym("fnp_b", self.num_rotors)
            if self.tilt:
                self.anp_b = ca.MX.sym("anp_b", self.num_servos)
            else:
                self.anp_b = ca.MX.sym("anp_b", 0)

            self.motor_noise_start_idx = parameters.size()[0]
            parameters = ca.vertcat(parameters, self.fnp_b, self.anp_b)
            self.motor_noise_end_idx = parameters.size()[0]
        else:
            self.fnp_b = ca.MX.zeros(self.num_rotors)
            self.anp_b = ca.MX.zeros(self.num_servos)

        # - Extend model parameters by the duration of the shooting interval for a non-uniform grid
        # NOTE: It must stay the LAST parameter, since the C++ controller sets it per stage (see initMPCPhysicalParams())
        if self.params["N_steps_short"] > 0:
            self.dt = ca.MX.sym("dt")
            parameters = ca.vertcat(parameters, self.dt)
        else:
            self.dt = self.params["T_step"]

        if False:
            # Transformation matrices between coordinate systems World, Body, End-of-arm, Rotor using quaternions
            # - World to Body
            rot_wb = self._get_rot_wb_ca(self.qw, self.qx, self.qy, self.qz)

            # - Body to End-of-arm
            denominator = np.sqrt(p1_b[0] ** 2 + p1_b[1] ** 2)
            rot_be1 = ca.vertcat(
                ca.horzcat(p1_b[0] / denominator, -p1_b[1] / denominator, 0),
                ca.horzcat(p1_b[1] / denominator,  p1_b[0] / denominator, 0),
                ca.horzcat(0, 0, 1)
            )

            denominator = np.sqrt(p2_b[0] ** 2 + p2_b[1] ** 2)
            rot_be2 = ca.vertcat(
                ca.horzcat(p2_b[0] / denominator, -p2_b[1] / denominator, 0),
                ca.horzcat(p2_b[1] / denominator,  p2_b[0] / denominator, 0),
                ca.horzcat(0, 0, 1)
            )

            denominator = np.sqrt(p3_b[0] ** 2 + p3_b[1] ** 2)
            rot_be3 = ca.vertcat(
                ca.horzcat(p3_b[0] / denominator, -p3_b[1] / denominator, 0),
                ca.horzcat(p3_b[1] / denominator,  p3_b[0] / denominator, 0),
                ca.horzcat(0, 0, 1)
            )

            denominator = np.sqrt(p4_b[0] ** 2 + p4_b[1] ** 2)
            rot_be4 = ca.vertcat(
                ca.horzcat(p4_b[0] / denominator, -p4_b[1] / denominator, 0),
                ca.horzcat(p4_b[1] / denominator,  p4_b[0] / denominator, 0),
                ca.horzcat(0, 0, 1)
            )

            # - End-of-arm to Rotor
            # Take tilt rotation with angle alpha (a) of R frame to E frame into account
            if self.tilt:
                # If servo dynamics are modeled, use angle state.
                # Else use angle control which is then assumed to be equal to the angle state at all times.
                if self.include_servo_model:
                    a1 = self.a_s[0]
                    a2 = self.a_s[1]
                    a3 = self.a_s[2]
                    a4 = self.a_s[3]
                else:
                    a1 = self.a_c[0]
                    a2 = self.a_c[1]
                    a3 = self.a_c[2]
                    a4 = self.a_c[3]

                rot_e1r1 = self._get_rot_around_x(a1)
                rot_e2r2 = self._get_rot_around_x(a2)
                rot_e3r3 = self._get_rot_around_x(a3)
                rot_e4r4 = self._get_rot_around_x(a4)

            else:
                rot_e1r1 = ca.MX.eye(3)
                rot_e2r2 = ca.MX.eye(3)
                rot_e3r3 = ca.MX.eye(3)
                rot_e4r4 = ca.MX.eye(3)

            # Wrench in Rotor frame
            # If rotor dynamics are modeled, explicitly use thrust state as force.
            # Else use thrust control which is then assumed to be equal to the thrust state at all times.
            if self.include_thrust_model:
                ft1 = self.ft_s[0]
                ft2 = self.ft_s[1]
                ft3 = self.ft_s[2]
                ft4 = self.ft_s[3]
            else:
                ft1 = self.ft_c[0]
                ft2 = self.ft_c[1]
                ft3 = self.ft_c[2]
                ft4 = self.ft_c[3]

            ft_r1 = ca.vertcat(0, 0, ft1)
            ft_r2 = ca.vertcat(0, 0, ft2)
            ft_r3 = ca.vertcat(0, 0, ft3)
            ft_r4 = ca.vertcat(0, 0, ft4)

            tau_r1 = ca.vertcat(0, 0, -dr1 * ft1 * kq_d_kt)
            tau_r2 = ca.vertcat(0, 0, -dr2 * ft2 * kq_d_kt)
            tau_r3 = ca.vertcat(0, 0, -dr3 * ft3 * kq_d_kt)
            tau_r4 = ca.vertcat(0, 0, -dr4 * ft4 * kq_d_kt)

            # Wrench in Body frame
            if not self.include_differential_allocation:
                fu_b = (
                        ca.mtimes(rot_be1, ca.mtimes(rot_e1r1, ft_r1))
                        + ca.mtimes(rot_be2, ca.mtimes(rot_e2r2, ft_r2))
                        + ca.mtimes(rot_be3, ca.mtimes(rot_e3r3, ft_r3))
                        + ca.mtimes(rot_be4, ca.mtimes(rot_e4r4, ft_r4))
                )
                tau_b = (
                        ca.mtimes(rot_be1, ca.mtimes(rot_e1r1, tau_r1))
                        + ca.mtimes(rot_be2, ca.mtimes(rot_e2r2, tau_r2))
                        + ca.mtimes(rot_be3, ca.mtimes(rot_e3r3, tau_r3))
                        + ca.mtimes(rot_be4, ca.mtimes(rot_e4r4, tau_r4))
                        + ca.cross(p1_b, ca.mtimes(rot_be1, ca.mtimes(rot_e1r1, ft_r1)))
                        + ca.cross(p2_b, ca.mtimes(rot_be2, ca.mtimes(rot_e2r2, ft_r2)))
                        + ca.cross(p3_b, ca.mtimes(rot_be3, ca.mtimes(rot_e3r3, ft_r3)))
                        + ca.cross(p4_b, ca.mtimes(rot_be4, ca.mtimes(rot_e4r4, ft_r4)))
                )
            else:
                fu_b = self.fu_b_s
                tau_b = self.tau_b_s

            # Force in World frame
            fu_w = rot_wb @ fu_b

        else:

            # ===================================================================================================
            # Transformation between coordinate systems World, Body, End-of-arm, Rotor using quaternions
            # - Rotor to End-of-arm
            # Take tilt rotation with angle alpha (a) of R frame to E frame into account
            if self.tilt:
                # If servo dynamics are modeled, use angle state.
                # Else use angle control which is then assumed to be equal to the angle state at all times.
                if self.include_servo_model:
                    a = self.a_s
                else:
                    a = self.a_c

                # Add motor noise if specified
                a += self.anp_b

                # Compute cos and sin of angles
                cos_a = ca.cos(a)
                sin_a = ca.sin(a)

            else:
                cos_a = ca.MX.ones(4,1)
                sin_a = ca.MX.zeros(4,1)

            # - End-of-arm to Body
            # Vectorized rotation matrices rot_be (3x3x4)
            # We'll compute the rotated forces later directly without storing the full rotation matrices
            norm_xy = ca.sqrt(p_b[:, 0] ** 2 + p_b[:, 1] ** 2)    # Avoid using norm_2()
            sin_theta = p_b[:, 1] / norm_xy
            cos_theta = p_b[:, 0] / norm_xy

            # - Body to World
            rot_wb = self._get_rot_wb_ca(self.qw, self.qx, self.qy, self.qz)

            # 0. Wrench in Rotor frame
            # If rotor dynamics are modeled, explicitly use thrust state as force.
            # Else use thrust control which is then assumed to be equal to the thrust state at all times.
            if self.include_thrust_model:
                ft_r_z = self.ft_s
            else:
                ft_r_z = self.ft_c

            # Add motor noise if specified
            ft_r_z += self.fnp_b

            # Torque in Rotor frame from thrust and coupling factor kq_d_kt
            # Torque generated by each rotor around its z-axis (reaction torque)
            tau_r_z = - dr * ft_r_z * kq_d_kt

            # 1. Apply transformation from Rotor to End-of-arm: rot_er @ ft_r:
            # [1,         0,         0]   [    0]   [                0]
            # [0,  cos(a_i), -sin(a_i)] @ [    0] = [(-sin(a_i))*ft_ri]
            # [0,  sin(a_i),  cos(a_i)]   [ft_ri]   [   cos(a_i)*ft_ri]

            ft_e_y = - sin_a * ft_r_z
            ft_e_z =   cos_a * ft_r_z

            tau_e_y = - sin_a * tau_r_z
            tau_e_z =   cos_a * tau_r_z

            # 2. Apply transformation from End-of-arm to Body: rot_be @ ft_e:
            # [cos(theta_i), -sin(theta_i), 0]   [                0]   [(-sin(theta_i))*ft_ri*(-sin(a_i))]   [[(-sin(theta_i))*ft_e_y]
            # [sin(theta_i),  cos(theta_i), 0] @ [ft_ri*(-sin(a_i))] = [   cos(theta_i)*ft_ri*(-sin(a_i))] = [    cos(theta_i)*ft_e_y]
            # [        0,          0,       1]   [   ft_ri*cos(a_i)]   [                   ft_ri*cos(a_i)]   [                 ft_e_z]
            #
            # with sin(theta_i) = pi_b[1] / sqrt(pi_b[0]^2 + pi_b[1]^2)
            # and  cos(theta_i) = pi_b[0] / sqrt(pi_b[0]^2 + pi_b[1]^2)

            ft_b_x = - sin_theta * ft_e_y
            ft_b_y =   cos_theta * ft_e_y
            ft_b_z =   ft_e_z

            tau_b_x = - sin_theta * tau_e_y
            tau_b_y =   cos_theta * tau_e_y
            tau_b_z =   tau_e_z

            # 4. Add cross product terms: p_b × f_b for each rotor position
            cross_tau_b_x = p_b[:, 1] * ft_b_z - p_b[:, 2] * ft_b_y  # p_y * f_z - p_z * f_y
            cross_tau_b_y = p_b[:, 2] * ft_b_x - p_b[:, 0] * ft_b_z  # p_z * f_x - p_x * f_z
            cross_tau_b_z = p_b[:, 0] * ft_b_y - p_b[:, 1] * ft_b_x  # p_x * f_y - p_y * f_x

            # 5. Sum over all rotor contributions
            fu_b_expr = ca.vertcat(
                ca.sum1(ft_b_x),
                ca.sum1(ft_b_y),
                ca.sum1(ft_b_z)
            )

            tau_b_expr = ca.vertcat(
                ca.sum1(tau_b_x + cross_tau_b_x),
                ca.sum1(tau_b_y + cross_tau_b_y),
                ca.sum1(tau_b_z + cross_tau_b_z)
            )

            if not self.include_differential_allocation:
                fu_b = fu_b_expr
                tau_b = tau_b_expr
            else:
                fu_b = self.fu_b_s
                tau_b = self.tau_b_s

            # 6. Apply transformation from Body to World: rot_wb @ ft_b:
            # [1 - 2*qy^2 - 2*qz^2, 2*qx*qy - 2*qw*qz, 2*qx*qz + 2*qw*qy]
            # [2*qx*qy + 2*qw*qz, 1 - 2*qx^2 - 2*qz^2, 2*qy*qz - 2*qw*qx] @ [fu_b] = [fu_w]
            # [2*qx*qz - 2*qw*qy, 2*qy*qz + 2*qw*qx, 1 - 2*qx^2 - 2*qy^2]

            fu_w = rot_wb @ fu_b
            # Note: The torque in World frame is not needed for the dynamics.
            # ===================================================================================================

        # Compute Inertia
        I = ca.diag(ca.vertcat(Ixx, Iyy, Izz))
        I_inv = ca.diag(ca.vertcat(1 / Ixx, 1 / Iyy, 1 / Izz))
        g_w = ca.vertcat(0, 0, -gravity)  # World frame

        # Dynamic model (Time-derivative of state)
        ds = ca.MX.zeros(state.size()[0])
        ds[0:13] = ca.vertcat(
            self.v,
            (fu_w + self.fds_w + self.fdp_w) / mass + g_w,
            (-self.wx * self.qx - self.wy * self.qy - self.wz * self.qz) / 2,   # Convert angular velocity to rotation in World frame
            ( self.wx * self.qw + self.wz * self.qy - self.wy * self.qz) / 2,
            ( self.wy * self.qw - self.wz * self.qx + self.wx * self.qz) / 2,
            ( self.wz * self.qw + self.wy * self.qx - self.wx * self.qy) / 2,
            ca.mtimes(I_inv, (-ca.cross(self.w, ca.mtimes(I, self.w)) + tau_b + self.tau_ds_b + self.tau_dp_b)),  # Stay in Body frame
        )

        # - Extend model by servo angle dynamics
        # Assumption if not included: a_c = a_s
        # First-order system: t_servo * d(a_s)/dt + a_s = K * a_c
        if self.include_servo_model:
            if not self.include_servo_derivative:
                # Use servo first-order dynamics
                ds[self.servo_start_idx:self.servo_end_idx] = (self.a_c - self.a_s) / self.t_servo
            else:
                if not self.include_servo_second_order:
                    # Use servo angle velocity command
                    # Assumed: d(a_s)/dt = self.ad_c, i.e., the servo angle velocity is realized instantaneously.
                    ds[self.servo_start_idx:self.servo_end_idx] = self.ad_c
                else:
                    # Servo angle velocity state
                    ds[self.servo_start_idx:self.servo_end_idx] = self.ad_s
                    # Servo angle velocity dynamics, i.e., servo acceleration:
                    #   t_servo * d(ad_s)/dt + ad_s = K * ad_c
                    ds[self.servo_vel_start_idx:self.servo_vel_end_idx] = (self.ad_c - self.ad_s) / self.t_servo

        # - Extend model by thrust dynamics
        # Assumption if not included: ft_c = ft_s
        # First-order system: t_rotor * d(ft_s)/dt + ft_s = K * ft_c
        if self.include_thrust_model:
            if not self.include_thrust_derivative:
                # Use thrust first-order dynamics (based on time constant of rotor)
                ds[self.thrust_start_idx:self.thrust_end_idx] = (self.ft_c - self.ft_s) / self.t_rotor
            else:
                if not self.include_thrust_second_order:
                    # Use thrust velocity command
                    # Assumed: d(ft_s)/dt = self.ftd_c, i.e., the thrust velocity is realized instantaneously.
                    ds[self.thrust_start_idx:self.thrust_end_idx] = self.ftd_c
                else:
                    # Use thrust velocity state
                    ds[self.thrust_start_idx:self.thrust_end_idx] = self.ftd_s
                    # Second-order thrust dynamics, i.e., thrust acceleration:
                    #   t_rotor * d(ftd_s)/dt + ftd_s = K * ftd_c
                    ds[self.thrust_vel_start_idx:self.thrust_vel_end_idx] = (self.ftd_c - self.ftd_s) / self.t_rotor

        # - Extend model by forces and torques in Body frame for differential allocation
        if self.include_differential_allocation:
            # The wrench state w(ft, a) evolves with the actuator velocities through the allocation
            # dw/dt = dw/d(ft) * d(ft)/dt + dw/da * da/dt
            # Jacobian J = [dw/d(ft), dw/da]
            # dw/dt = J @ (ftd, ad)
            stacked_actuator_states = ca.vertcat(self.ft_s, self.a_s)
            jacobian_fu_b = ca.simplify(ca.jacobian(fu_b_expr, stacked_actuator_states))
            jacobian_tau_b = ca.simplify(ca.jacobian(tau_b_expr, stacked_actuator_states))

            # Actuator velocities d(ft)/dt and da/dt
            # Priority: Use state if possible, else use first-order model
            # NOTE: Command u (ad_c / ftd_c) may not influence the cost function by acados definition, so we cannot use it here
            if self.include_servo_second_order:
                servo_velocity = self.ad_s
            else:
                servo_velocity = (self.a_c - self.a_s) / self.t_servo
            if self.include_thrust_second_order:
                thrust_velocity = self.ftd_s
            else:
                thrust_velocity = (self.ft_c - self.ft_s) / self.t_rotor
            stacked_actuator_velocities = ca.vertcat(thrust_velocity, servo_velocity)

            ds[self.wrench_state_start_idx:self.wrench_state_end_idx] = ca.vertcat(
                ca.mtimes(jacobian_fu_b, stacked_actuator_velocities),
                ca.mtimes(jacobian_tau_b, stacked_actuator_velocities),
            )

            if self.include_nullspace_control:
                # Nullspace projector N = I - pinv(J) @ J of the Jacobian.
                # The null space of J spans the space of actuator velocities that map to zero wrench,
                # i.e. satisfy J @ (ftd, ad) = 0.
                # Actuator velocities in the image of N do not change the wrench to first order
                # (J @ N ~ 0), so they can be spent on secondary objectives without disturbing
                # the pose/wrench tracking task.
                jacobian_wrench = ca.vertcat(jacobian_fu_b, jacobian_tau_b)
                # Weighted pseudo-inverse pinv(J) = W^-1 @ J^T @ (J @ W^-1 @ J^T)^-1 with the cost weights W of the
                # actuator velocities, i.e., N projects in the metric of the residual of the secondary task in the cost.
                # Otherwise (e.g. W = I), thrust [N/s] and servo velocities [rad/s] are mixed differently than in the cost,
                # so the solver lowers the cost by moving to where the weighted target is small instead of following it,
                # e.g., to opposing servo tilts of +-60 deg with twice the thrust or a 6 deg attitude error at 90 deg roll.
                # NOTE: W is fixed at generation, so the weights need a rebuild after changing them.
                weight_thrust = self.params["Qtd"] if self.include_thrust_second_order else self.params["Rtd_c"]
                weight_servo = self.params["Qad"] if self.include_servo_second_order else self.params["Rad_c"]
                weight_inv = ca.diag(ca.vertcat(*[1 / weight_thrust] * self.num_rotors, *[1 / weight_servo] * self.num_servos))
                # Damped pseudo-inverse for numerical stability at singularities
                # (e.g. the servo columns of J vanish when the corresponding thrust is zero)
                # Reference: https://robotics.caltech.edu/~jwb/courses/ME115/handouts/damped.pdf
                damping_factor = 0.1  # 1e-6  # Acts only when close to singularities; change to higher damping to allow for more non-zero thrust values to map to nullspace
                pseudo_inverse_jacobian_wrench = ca.mtimes(
                    ca.mtimes(weight_inv, jacobian_wrench.T),
                    ca.inv(ca.mtimes(jacobian_wrench, ca.mtimes(weight_inv, jacobian_wrench.T)) + damping_factor * ca.MX.eye(jacobian_wrench.shape[0]))
                )
                nullspace_projector = ca.simplify(ca.MX.eye(jacobian_wrench.shape[1]) - ca.mtimes(pseudo_inverse_jacobian_wrench, jacobian_wrench))

                #### FROM EUGENIO FOR ACCELERATION BASED NULLSPACE ####
                # # Time derivative dN/dt = dN/d(ft, a) @ (ftd, ad)
                # jacobian_nullspace_projector = ca.jacobian(nullspace_projector, stacked_actuator_states)
                # nullspace_projector_dot = ca.simplify(ca.mtimes(jacobian_nullspace_projector, stacked_actuator_velocities))
                #######################################################

        # - Extend model by disturbances simply to match state dimensions
        if self.include_cog_dist_model:
            ds[self.cog_dist_state_start_idx:self.cog_dist_state_end_idx] = ca.vertcat(
                ca.MX.zeros(3),
                ca.MX.zeros(3),
            )

        # Assemble acados function
        f = ca.Function("f", [state, controls], [ds], ["state", "control_input"], ["ds"], {"allow_free": True})

        # Store actuator model parameters for discrete dynamics
        # Only states with first-order dynamics (command - state) / time_constant, not the integrators of derivative inputs.
        # Linear actuators enter the dynamics of the other states linearly, unlike the servo angles through sin and cos.
        actuator_models = []  # (start index, end index, command, time constant, is linear)
        if self.include_servo_model and not self.include_servo_derivative:
            actuator_models.append((self.servo_start_idx, self.servo_end_idx, self.a_c, self.t_servo, False))
        if self.include_servo_second_order:
            actuator_models.append((self.servo_vel_start_idx, self.servo_vel_end_idx, self.ad_c, self.t_servo, True))
        if self.include_thrust_model and not self.include_thrust_derivative:
            actuator_models.append((self.thrust_start_idx, self.thrust_end_idx, self.ft_c, self.t_rotor, True))
        if self.include_thrust_second_order:
            actuator_models.append((self.thrust_vel_start_idx, self.thrust_vel_end_idx, self.ftd_c, self.t_rotor, True))

        # Implicit dynamics
        # Note: Used only mainly because of acados template
        x_dot = ca.MX.sym("x_dot", state.size())  # Combined state vector
        f_impl = x_dot - f(state, controls)

        # Get terms of cost function
        if self.include_impedance:
            # Compute linear acceleration (in World frame) and angular acceleration (in Body frame) for impedance cost
            # Note: the wrench from I-term and Wrench Est are all important for this term. If we don't consider I-term,
            # a constant disturbance will be injected.
            lin_acc_w = (ca.mtimes(rot_wb, fu_b) + self.fds_w + self.fdp_w) / mass + g_w
            ang_acc_b = ca.mtimes(
                I_inv, (-ca.cross(self.w, ca.mtimes(I, self.w)) + tau_b + self.tau_ds_b + self.tau_dp_b)
            )

            state_y, state_y_e, control_y = self.get_cost_function(lin_acc_w=lin_acc_w, ang_acc_b=ang_acc_b)
        elif self.include_nullspace_control:
            state_y, state_y_e, control_y = self.get_cost_function(nullspace_proj=nullspace_projector)
        else:
            state_y, state_y_e, control_y = self.get_cost_function()

        # Assemble acados model
        model = AcadosModel()
        model.name = self.model_name
        model.f_expl_expr = f(state, controls)  # CasADi expression for the explicit dynamics
        model.f_impl_expr = f_impl              # CasADi expression for the implicit dynamics
        model.x = state
        model.xdot = x_dot
        model.u = controls
        model.p = parameters
        model.cost_y_expr = ca.vertcat(state_y, control_y)  # NONLINEAR_LS
        model.cost_y_expr_e = state_y_e
        model.disc_dyn_expr = self._get_discrete_dynamics(ds, state, controls, parameters, actuator_models)  # `DISCRETE` integrator of acados

        # Store model properties
        self.nx = state.size()[0]
        self.nu = controls.size()[0]
        self.np = parameters.size()[0]

        # Logging
        print("State variables (x):")
        for i in range(state.size()[0]):
            print(f"x[{i}]: {state[i]}")
        print("\nControl variables (u):")
        for i in range(controls.size()[0]):
            print(f"u[{i}]: {controls[i]}")
        print("Dynamic equations (f_expl_expr):")
        for i in range(ds.size()[0]):
            print(f"ds[{i}]:\n{ds[i]}")

        return model

    def _get_discrete_dynamics(self, ds, state, controls, parameters, actuator_models):
        """
        Discrete dynamics over one shooting interval for the DISCRETE integrator of acados.
        The discrete dynamics allow us to define our own integrator for the system.
        Actuators with a first-order system: d(state)/dt = (command - state) / time_constant, become numerically unstable
        for small time constants when integrated with a 1-step RK4 per shooting interval. It is only stable for time constants
        above T_step / 2.785 and is inaccurate close to it. The rotors and servos are faster, so using RK4 to integrate
        their dynamics would be inaccurate and even unstable!
        Instead, we can use the exact solution of the first-order system to propagate the actuator states over the shooting interval.
        We are able to leverage the fact that we know the solution of the differential equation in
        the first-order model so the actuator states are propagated fast and exactly for any step size
        (kind of by definition since we provide the solution).
        The command is held constant over the interval, so each actuator with first-order dynamics follows exactly
        x(t) = command + (x(0) - command) * exp(-t / time_constant).
        All other states are integrated with one step of the classic Runge-Kutta method (RK4) like the ERK integrator,
        but with the actuator states inserted at the RK4 stages: the exact actuator states at the end of the interval and
        at the midpoint the actuator states for which RK4 integrates them exactly over the interval. RK4 weights the
        stages with the Simpson rule (1, 4, 1) / 6, which overestimates the integral of a fast decay with the exact
        midpoint state, e.g., by 27 % for the rotor with t_rotor = 15 ms and T_step = 100 ms. Thus, the effect of a
        thrust command step on the velocity and angular velocity would be too large. Since the adapted midpoint state
        is only exact for linear actuators, the servo angles acting through sin and cos keep the exact midpoint state,
        which is more accurate for them.
        :param ds: Continuous dynamics, i.e., time-derivative of the state
        :param state: State vector
        :param controls: Control input vector
        :param parameters: Model parameter vector
        :param actuator_models: List of (start index, end index, command, time constant, is linear) per actuator
        :return: State at the end of the shooting interval
        """
        dt = self.dt  # Duration of the shooting interval, a parameter for a non-uniform grid (see create_acados_model())

        # Expanded to SX, which keeps the derivatives generated by acados small and fast to compile
        f = ca.Function("f_sx", [state, controls, parameters], [ds]).expand()

        def integrate_and_insert_actuator_states(x, is_midpoint):
            # Integrate actuator states by the exact solution of their ODE at the midpoint or the end of the interval
            x = ca.MX(x)
            for start_idx, end_idx, command, time_constant, is_linear in actuator_models:
                decay = ca.exp(-dt / time_constant)  # Exact solution of the ODE at the end of the interval
                if is_midpoint and is_linear:
                    # Solves dt / 6 * (1 + 4 * decay_mid + decay) = integral of exp(-t / time_constant) from 0 to dt
                    decay = (6 * time_constant / dt * (1 - decay) - 1 - decay) / 4
                elif is_midpoint:
                    decay = ca.exp(-dt / 2 / time_constant)  # Exact solution of the ODE at the midpoint
                x[start_idx:end_idx] = command + (state[start_idx:end_idx] - command) * decay
            return x

        # Formulate discrete dynamics with one step of RK4, but with the actuator states inserted at the RK4 stages
        k1 = f(state, controls, parameters)
        k2 = f(integrate_and_insert_actuator_states(state + dt / 2 * k1, is_midpoint=True), controls, parameters)
        k3 = f(integrate_and_insert_actuator_states(state + dt / 2 * k2, is_midpoint=True), controls, parameters)
        k4 = f(integrate_and_insert_actuator_states(state + dt * k3, is_midpoint=False), controls, parameters)
        return integrate_and_insert_actuator_states(state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4), is_midpoint=False)

    @abstractmethod
    def get_weights(self):
        # Define Weights
        Q_diag = np.zeros(self.nx)
        Q_diag[0:13] = np.array([
            self.params["Qp_xy"],
            self.params["Qp_xy"],
            self.params["Qp_z"],
            self.params["Qv_xy"],
            self.params["Qv_xy"],
            self.params["Qv_z"],
            0,
            self.params["Qq_xy"],
            self.params["Qq_xy"],
            self.params["Qq_z"],
            self.params["Qw_xy"],
            self.params["Qw_xy"],
            self.params["Qw_z"]
        ])
        if self.include_servo_model:
            Q_diag[self.servo_start_idx:self.servo_end_idx] = np.array(
                [self.params["Qa"]] * self.num_servos
            )
        if self.include_servo_second_order:
            Q_diag[self.servo_vel_start_idx:self.servo_vel_end_idx] = np.array(
                [self.params["Qad"]] * self.num_servos
            )
        if self.include_thrust_model:
            Q_diag[self.thrust_start_idx:self.thrust_end_idx] = np.array(
                [self.params["Qt"]] * self.num_rotors
            )
        if self.include_thrust_second_order:
            Q_diag[self.thrust_vel_start_idx:self.thrust_vel_end_idx] = np.array(
                [self.params["Qtd"]] * self.num_rotors
            )
        if self.include_differential_allocation:
            Q_diag[self.wrench_state_start_idx:self.wrench_state_end_idx] = np.array([
                self.params["Qfu"],
                self.params["Qfu"],
                self.params["Qfu"],
                self.params["Qtau"],
                self.params["Qtau"],
                self.params["Qtau"]]
            )
        if self.include_cog_dist_model:
            Q_diag[self.cog_dist_state_start_idx:self.cog_dist_state_end_idx] = np.array([
                self.params["Qfds"],
                self.params["Qfds"],
                self.params["Qfds"],
                self.params["Qtau_ds"],
                self.params["Qtau_ds"],
                self.params["Qtau_ds"]]
            )

        Q = np.diag(Q_diag)
        print("Q: \n", Q)

        R_diag = np.zeros(self.nu)
        if not self.include_thrust_derivative:
            if not self.include_thrust_model:
                R_diag[:self.num_rotors] = np.array(
                    [self.params["Rt_c"]] * self.num_rotors
                )
            else:
                # Cost function contains difference of thrust cmd and thrust state!
                # NOTE: Care for indices!
                R_diag[:self.num_rotors] = np.array(
                    [self.params["Rtc_d"]] * self.num_rotors
                )
        else:
            R_diag[:self.num_rotors] = np.array(
                [self.params["Rtd_c"]] * self.num_rotors
            )
        if self.tilt:
            if not self.include_servo_derivative:
                if not self.include_servo_model:
                    R_diag[self.num_servos:self.num_servos*2] = np.array(
                        [self.params["Ra_c"]] * self.num_servos
                    )
                else:
                    # Cost function contains difference of servo cmd and servo state!
                    # NOTE: Care for indices!
                    R_diag[self.num_servos:self.num_servos*2] = np.array(
                        [self.params["Rac_d"]] * self.num_servos
                    )
            else:
                R_diag[self.num_servos:self.num_servos*2] = np.array(
                    [self.params["Rad_c"]] * self.num_servos
                )

        R = np.diag(R_diag)
        print("R: \n", R)

        return Q, R

    @abstractmethod
    def get_cost_function(self, lin_acc_w=None, ang_acc_b=None, nullspace_proj=None):
        pass

    def create_acados_ocp_solver(self, build: bool = True) -> AcadosOcpSolver:
        """
        Create generic acados solver for NMPC framework of a quadrotor.
        Generate c code into source folder in aerial_robot_control to be used in workflow.
        """
        # Get OCP object
        ocp = super().get_ocp()

        # Model dimensions
        nx = ocp.model.x.size()[0]
        nu = ocp.model.u.size()[0]
        n_param = ocp.model.p.size()[0]

        # Get weights from parametrization child file
        Q, R = self.get_weights()

        # Cost function options
        # see https://docs.acados.org/python_interface/#acados_template.acados_ocp_cost.AcadosOcpCost for details
        ocp.cost.cost_type = "NONLINEAR_LS"
        ocp.cost.cost_type_e = "NONLINEAR_LS"
        ocp.cost.W = np.block([[Q, np.zeros((nx, nu))], [np.zeros((nu, nx)), R]])
        ocp.cost.W_e = Q  # Weight matrix at terminal shooting node (N)

        # Set constraints
        # - State box constraints bx
        # -- Index for vx, vy, vz, wx, wy, wz
        ocp.constraints.idxbx = np.array([3, 4, 5, 10, 11, 12])

        # -- Index for a1s, a2s, a3s, a4s
        if self.include_servo_model:
            self.servo_constraint_start_idx = ocp.constraints.idxbx.shape[0]
            ocp.constraints.idxbx = np.append(ocp.constraints.idxbx, np.arange(self.servo_start_idx, self.servo_end_idx))
            self.servo_constraint_end_idx = ocp.constraints.idxbx.shape[0]

        # -- Index for ad1s, ad2s, ad3s, ad4s
        if self.include_servo_second_order:
            self.servo_vel_constraint_start_idx = ocp.constraints.idxbx.shape[0]
            ocp.constraints.idxbx = np.append(ocp.constraints.idxbx, np.arange(self.servo_vel_start_idx, self.servo_vel_end_idx))
            self.servo_vel_constraint_end_idx = ocp.constraints.idxbx.shape[0]

        # -- Index for ft1s, ft2s, ft3s, ft4s
        if self.include_thrust_model:
            self.thrust_constraint_start_idx = ocp.constraints.idxbx.shape[0]
            ocp.constraints.idxbx = np.append(ocp.constraints.idxbx, np.arange(self.thrust_start_idx, self.thrust_end_idx))
            self.thrust_constraint_end_idx = ocp.constraints.idxbx.shape[0]

        # -- Index for ftd1s, ftd2s, ftd3s, ftd4s
        if self.include_thrust_second_order:
            self.thrust_vel_constraint_start_idx = ocp.constraints.idxbx.shape[0]
            ocp.constraints.idxbx = np.append(ocp.constraints.idxbx, np.arange(self.thrust_vel_start_idx, self.thrust_vel_end_idx))
            self.thrust_vel_constraint_end_idx = ocp.constraints.idxbx.shape[0]

        # -- Lower State Bound
        ocp.constraints.lbx = np.zeros(ocp.constraints.idxbx.shape[0])
        ocp.constraints.lbx[0:6] = np.array([
            self.params["v_min"],
            self.params["v_min"],
            self.params["v_min"],
            self.params["w_min"],
            self.params["w_min"],
            self.params["w_min"]
        ])

        if self.include_servo_model:
            ocp.constraints.lbx[self.servo_constraint_start_idx:self.servo_constraint_end_idx] = np.array(
                [self.params["a_min"]] * self.num_servos
            )
            
        if self.include_servo_second_order:
            ocp.constraints.lbx[self.servo_vel_constraint_start_idx:self.servo_vel_constraint_end_idx] = np.array(
                [self.params["a_vel_min"]] * self.num_servos
            )

        if self.include_thrust_model:
            ocp.constraints.lbx[self.thrust_constraint_start_idx:self.thrust_constraint_end_idx] = np.array(
                [self.params["thrust_min"]] * self.num_rotors
            )

        if self.include_thrust_second_order:
            ocp.constraints.lbx[self.thrust_vel_constraint_start_idx:self.thrust_vel_constraint_end_idx] = np.array(
                [self.params["thrust_vel_min"]] * self.num_rotors
            )

        # -- Upper State Bound
        ocp.constraints.ubx = np.zeros(ocp.constraints.idxbx.shape[0])
        ocp.constraints.ubx[0:6] = np.array([
            self.params["v_max"],
            self.params["v_max"],
            self.params["v_max"],
            self.params["w_max"],
            self.params["w_max"],
            self.params["w_max"]
        ])

        if self.include_servo_model:
            ocp.constraints.ubx[self.servo_constraint_start_idx:self.servo_constraint_end_idx] = np.array(
                [self.params["a_max"]] * self.num_servos
            )

        if self.include_servo_second_order:
            ocp.constraints.ubx[self.servo_vel_constraint_start_idx:self.servo_vel_constraint_end_idx] = np.array(
                [self.params["a_vel_max"]] * self.num_servos
            )

        if self.include_thrust_model:
            ocp.constraints.ubx[self.thrust_constraint_start_idx:self.thrust_constraint_end_idx] = np.array(
                [self.params["thrust_max"]] * self.num_rotors
            )

        if self.include_thrust_second_order:
            ocp.constraints.ubx[self.thrust_vel_constraint_start_idx:self.thrust_vel_constraint_end_idx] = np.array(
                [self.params["thrust_vel_max"]] * self.num_rotors
            )

        # -- Index for height z --
        if self.include_floor_bounds:
            ocp.constraints.idxbx = np.append([2], ocp.constraints.idxbx)
            ocp.constraints.lbx = np.append([0], ocp.constraints.lbx)
            ocp.constraints.ubx = np.append([1e8], ocp.constraints.ubx)  # TODO there has to be a better way to implement one sided constraint

        # - Terminal state box constraints bx_e
        ocp.constraints.idxbx_e = ocp.constraints.idxbx
        ocp.constraints.lbx_e = ocp.constraints.lbx
        ocp.constraints.ubx_e = ocp.constraints.ubx

        # - Input box constraints bu
        # If using second-order actuator dynamics the actuator velocities are already constrained
        # in the states, and this is enough.
        # -- Index for ft1c, ft2c, ft3c, ft4c
        ocp.constraints.idxbu = np.array([0, 1, 2, 3])
        # -- Index for a1c, a2c, a3c, a4c
        if self.tilt:
            ocp.constraints.idxbu = np.append(ocp.constraints.idxbu, [4, 5, 6, 7])

        # -- Lower Input Bound
        if not self.include_thrust_derivative:
            ocp.constraints.lbu = np.array(
                [self.params["thrust_min"]] * self.num_rotors
            )
        else:
            # The control input is the thrust velocity
            ocp.constraints.lbu = np.array(
                [self.params["thrust_vel_min"]] * self.num_rotors)

        if self.tilt:
            if not self.include_servo_derivative:
                ocp.constraints.lbu = np.append(ocp.constraints.lbu,
                    [self.params["a_min"]] * self.num_servos)
            else:
                # The control input is the servo angle velocity
                ocp.constraints.lbu = np.append(ocp.constraints.lbu,
                    [self.params["a_vel_min"]] * self.num_servos)

        # -- Upper Input Bound
        if not self.include_thrust_derivative:
            ocp.constraints.ubu = np.array(
                [self.params["thrust_max"]] * self.num_rotors
            )
        else:
            # The control input is the thrust velocity
            ocp.constraints.ubu = np.array(
                [self.params["thrust_vel_max"]] * self.num_rotors
            )

        if self.tilt:
            if not self.include_servo_derivative:
                ocp.constraints.ubu = np.append(ocp.constraints.ubu,
                    [self.params["a_max"]] * self.num_servos)
            else:
                # The control input is the servo angle velocity
                ocp.constraints.ubu = np.append(ocp.constraints.ubu,
                    [self.params["a_vel_max"]] * self.num_servos)

        # Nonlinear constraint for quaternions
        if self.include_quaternion_constraint:
            # Note: This is theoretically necessary to ensure that the quaternion stays on the unit sphere
            # and represents a valid rotation but in practice it is typically satisfied indirectly.
            # Including it can actually lead to convergence problems in the solver since it adds additional nonlinearity.
            ocp.model.con_h_expr = self.qw ** 2 + self.qx ** 2 + self.qy ** 2 + self.qz ** 2 - 1.0   # ||q||^2 - 1 = 0
            ocp.model.con_h_expr_e = ocp.model.con_h_expr
            ocp.constraints.lh = np.array([0.0])
            ocp.constraints.uh = np.array([0.0])
            ocp.constraints.lh_e = np.array([0.0])
            ocp.constraints.uh_e = np.array([0.0])

        # - Slack variables to turn hard constraints into soft constraints
        if self.include_soft_constraints:
            # Note: Symmetrically for upper and lower bounds
            # -- Indices of slacked constraints within bx
            ocp.constraints.idxsbx = np.arange(len(ocp.constraints.idxbx))
            ocp.constraints.idxsbx_e = np.arange(len(ocp.constraints.idxbx))
            num_constraints = len(ocp.constraints.idxsbx)
            num_constraints_e = len(ocp.constraints.idxsbx_e)
            if self.include_quaternion_constraint:
                ocp.constraints.idxsh = np.array([0])
                ocp.constraints.idxsh_e = np.array([0])
                num_constraints += 1
                num_constraints_e += 1
            # -- Linear term
            ocp.cost.Zl =   self.params["linear_slack_weight"]*np.ones((num_constraints,))
            ocp.cost.Zu =   self.params["linear_slack_weight"]*np.ones((num_constraints,))
            ocp.cost.Zl_e = self.params["linear_slack_weight"]*np.ones((num_constraints_e,))
            ocp.cost.Zu_e = self.params["linear_slack_weight"]*np.ones((num_constraints_e,))
            # -- Quadratic term
            ocp.cost.zl =   self.params["quadratic_slack_weight"]*np.ones((num_constraints,))
            ocp.cost.zu =   self.params["quadratic_slack_weight"]*np.ones((num_constraints,))
            ocp.cost.zl_e = self.params["quadratic_slack_weight"]*np.ones((num_constraints_e,))
            ocp.cost.zu_e = self.params["quadratic_slack_weight"]*np.ones((num_constraints_e,))
        # fmt: on

        # Initial state and reference: Set all values such that the robot is hovering
        # TODO this should be set in control loop and updated before each solver call
        x_ref = np.zeros(nx)
        x_ref[6] = 1.0  # Quaternion qw
        if self.include_thrust_model:
            x_ref[self.thrust_start_idx:self.thrust_end_idx] = self.phys.mass * self.phys.gravity / 4  # ft1s, ft2s, ft3s, ft4s
        ocp.constraints.x0 = x_ref

        # NOTE: This is not really necessary, since the reference is always updated before solver is called
        u_ref = np.zeros(nu)
        # Obeserved to be worse than zero!
        if not self.include_thrust_derivative:
            u_ref[0:4] = self.phys.mass * self.phys.gravity / 4  # ft1c, ft2c, ft3c, ft4c
        ocp.cost.yref = np.concatenate((x_ref, u_ref))
        ocp.cost.yref_e = x_ref

        # Model parameters
        # same order: phys_params = ca.vertcat(mass, gravity, inertia, kq_d_kt, dr, p1_b, p2_b, p3_b, p4_b, t_rotor, t_servo, ee_p, ee_q)
        self.acados_parameters = np.zeros(n_param)
        self.acados_parameters[0] = x_ref[6]  # qw
        if len(self.phys.physical_param_list) != 31:
            raise ValueError("Physical parameters are not as expected. Please check the physical model.")
        self.acados_parameters[4 : 4 + len(self.phys.physical_param_list)] = np.array(self.phys.physical_param_list)

        ocp.parameter_values = self.acados_parameters

        # Solver options
        ocp.solver_options.tf = self.params["T_horizon"]
        ocp.solver_options.time_steps = np.array(self.params["time_steps"])  # Optionally a non-uniform grid
        ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"  # "IPOPT", "FULL_CONDENSING_HPIPM"
        ocp.solver_options.hpipm_mode = "BALANCE"  # "BALANCE", "SPEED_ABS", "SPEED", "ROBUST". Default: "BALANCE".
        # Start up flags:       [Seems only works for FULL_CONDENSING_QPOASES]
        # 0: no warm start; 1: warm start; 2: hot start. Default: 0
        # ocp.solver_options.qp_solver_warm_start = 1
        ocp.solver_options.hessian_approx = "GAUSS_NEWTON"  # "EXACT", "GAUSS_NEWTON"
        # DISCRETE: exact actuator dynamics and RK4 for the other states, ERK: explicit Runge-Kutta integrator for all states
        # NOTE! Using 1-step ERK with small time constants in the actuator dynamics leads to numerical instability!
        ocp.solver_options.integrator_type = "DISCRETE" # see _get_discrete_dynamics(); "ERK"
        ocp.solver_options.print_level = 0
        ocp.solver_options.nlp_solver_type = "SQP_RTI"
        ocp.solver_options.qp_solver_cond_N = self.params["N_steps"]

        # Build acados ocp into current working directory (which was created in super class)
        json_file_path = os.path.join("./" + ocp.model.name + "_acados_ocp.json")
        if not build and not os.path.isdir(os.path.join(os.getcwd(), "c_generated_code")):
            print("No existing acados solver found. Need to generate a new one.")
            build = True
        solver = AcadosOcpSolver(ocp, json_file=json_file_path, build=build)
        print("Generated C code for acados solver successfully to " + os.getcwd())

        return solver

    @abstractmethod
    def get_reference(self):
        pass

    def _create_reference_generator(self) -> QDNMPCReferenceGenerator:
        # fmt: off
        # Pass the model's and robot's properties to the reference generator
        return QDNMPCReferenceGenerator(self,
                                        self.phys.p1_b,    self.phys.p2_b, self.phys.p3_b, self.phys.p4_b,
                                        self.phys.dr1,     self.phys.dr2,  self.phys.dr3,  self.phys.dr4,
                                        self.phys.kq_d_kt, self.phys.mass, self.phys.gravity)
        # fmt: on

    def create_acados_sim_solver(self, ts_sim: float, build: bool = True) -> AcadosSimSolver:
        ocp_model = super().get_acados_model()

        acados_sim = AcadosSim()
        acados_sim.model = ocp_model

        n_param = ocp_model.p.size()[0]
        # same order: phys_params = ca.vertcat(mass, gravity, inertia, kq_d_kt, dr, p1_b, p2_b, p3_b, p4_b, t_rotor, t_servo, ee_p, ee_q)
        self.acados_parameters = np.zeros(n_param)
        self.acados_parameters[0] = 1.0  # qw
        self.acados_parameters[4 : 4 + len(self.phys.physical_param_list)] = np.array(self.phys.physical_param_list)
        acados_sim.parameter_values = self.acados_parameters

        acados_sim.solver_options.T = ts_sim
        return AcadosSimSolver(acados_sim, json_file=ocp_model.name + "_acados_sim.json", build=build)
