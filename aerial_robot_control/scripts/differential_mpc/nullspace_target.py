#!/usr/bin/env python
# -*- encoding: ascii -*-
"""
Velocity target of the nullspace secondary task of the differential MPC models, which is projected into the nullspace
of the wrench Jacobian in their cost functions.
"""
import casadi as ca


def get_nullspace_velocity_target(ft_s, a_s, p_b, dr, kq_d_kt, params):
    """
    Construct the target for a secondary control objective such that the solver is incentivized to move the actuators
    to satisfy:

        1. Thrust distributed evenly, i.e., there are minimal internal forces
        2. Servo angles pulled towards neutral/zero

    We achieve goal (1) by setting the actuator targets to the pseudo-inverse allocation of the wrench they
    currently generate, i.e., the allocation without internal forces in which every rotor carries its share of
    the wrench. This results in balanced thrusts and servo angles at which each thrust points along its share
    of the force, e.g., 0 in level flight and +-pi upside down.
    By using the same allocation as the reference signal, which produces the same wrench, so it lies on the
    manifold that the projected target moves along and it is the only point on it at which the target vanishes.
    This is more rigorous and stable than simply setting the target to the average thrust and servo angle, which
    may not lie on the allocation manifold.

    Additionally, to achieve goal (2), we apply a bias force to the actuators.
    This bias force, nullspace_recenter_force, fades out as the allocated force increases.
    Rotors with little allocated force, e.g., the upper and lower arms during a cartwheel, are centered toward a
    servo angle of 0 by the bias force along the rotor axis at angle 0. Without it, the angles can wind up to
    the servo limits.

    :param ft_s: Thrust states
    :param a_s: Servo angle states
    :param p_b: Rotor positions in the Body frame
    :param dr: Rotor directions
    :param kq_d_kt: Ratio of rotor torque to thrust coefficient
    :param params: NMPC parameters with nullspace_thrust_gain, nullspace_servo_gain and nullspace_recenter_force
    :return: Velocity target (thrust velocity [N/s], servo angle velocity [rad/s])
    """
    num_rotors = len(p_b)
    k_t = params["nullspace_thrust_gain"]  # [1/s]
    k_a = params["nullspace_servo_gain"]  # [1/s]
    f_0 = params.get("nullspace_recenter_force", 3.0)  # [N]
    eps = 1e-3  # [N] Smooths the norms at zero force

    alloc_mat = compute_alloc_mat_ca(p_b, dr, kq_d_kt)
    alloc_mat_pinv = compute_alloc_mat_pinv_ca(alloc_mat)

    # Virtual forces of the current actuator states and their pseudo-inverse allocation of the same wrench
    # NOTE: The virtual forces are described in the End-of-Arm frame (x along the arm, z aligned with Body z)
    virtual_forces_curr = ca.MX.zeros(2 * num_rotors, 1)
    for i in range(num_rotors):
        ft_e_y = - ft_s[i] * ca.sin(a_s[i])
        ft_e_z = ft_s[i] * ca.cos(a_s[i])
        virtual_forces_curr[2 * i : 2 * i + 2] = ca.vertcat(- ft_e_y, ft_e_z)

    # Pseudo-inverse allocation of the current virtual forces, i.e., the virtual forces of minimum norm that generate
    # the same wrench
    virtual_forces_target = ca.mtimes(alloc_mat_pinv, ca.mtimes(alloc_mat, virtual_forces_curr))

    thrust_velocity_target = ca.MX.zeros(num_rotors, 1)
    servo_velocity_target = ca.MX.zeros(num_rotors, 1)
    for i in range(num_rotors):
        ft_e_y_target = - virtual_forces_target[2 * i]
        ft_e_z_target = virtual_forces_target[2 * i + 1]

        # Thrust: first-order pull toward the magnitude of the allocated force
        ft_target = ca.sqrt(ft_e_y_target ** 2 + ft_e_z_target ** 2 + eps ** 2)
        thrust_velocity_target[i] = k_t * (ft_target - ft_s[i])

        # Servo: k_a * sin(a_target - a) with a_target = atan2(-ft_e_y_target, ft_e_z_target + bias) of the
        # allocated force, i.e., ~ k_a * (a_target - a) for small errors without wrapping at +-pi and without the
        # singularity of atan2 at zero force. The bias fades out with the allocated force.
        bias = f_0 ** 3 / (f_0 ** 2 + ft_target ** 2)  # Formula to smoothly fade out bias with increasing allocated force
        ft_e_z_target += bias
        ft_target = ca.sqrt(ft_e_y_target ** 2 + ft_e_z_target ** 2 + eps ** 2)
        # sin(a_target - a) = sin(a_target) * cos(a) - cos(a_target) * sin(a) with sin(a_target) ~ -ft_e_y_target
        servo_velocity_target[i] = (
            k_a * (- ft_e_y_target * ca.cos(a_s[i]) - ft_e_z_target * ca.sin(a_s[i])) / ft_target
        )

    return ca.vertcat(thrust_velocity_target, servo_velocity_target)


def compute_alloc_mat_ca(p_b, dr, kq_d_kt):
    """
    Allocation matrix, in casadi variables, that maps the virtual forces (ft_i * sin(a_i), ft_i * cos(a_i)) of the rotors
    to the wrench (force, torque) in the Body frame, i.e.,
        wrench_b = alloc_mat @ virtual_forces
    with the columns 2 * i and 2 * i + 1 for rotor i.

    :param p_b: Rotor positions in the Body frame, one 3-vector per rotor
    :param dr: Rotor directions, one per rotor
    :param kq_d_kt: Ratio of rotor torque to thrust coefficient
    :return: Allocation matrix of size 6 x (2 * num_rotors)
    """
    num_rotors = len(p_b)
    alloc_mat = ca.MX.zeros(6, 2 * num_rotors)

    for i in range(num_rotors):
        p, d = p_b[i], dr[i]
        sqrt_p_xy = ca.sqrt(p[0] ** 2 + p[1] ** 2)

        # - Force
        alloc_mat[0, 2 * i] = p[1] / sqrt_p_xy
        alloc_mat[1, 2 * i] = -p[0] / sqrt_p_xy
        alloc_mat[2, 2 * i + 1] = 1

        # - Torque
        alloc_mat[3, 2 * i] = -d * kq_d_kt * p[1] / sqrt_p_xy + p[0] * p[2] / sqrt_p_xy
        alloc_mat[4, 2 * i] = d * kq_d_kt * p[0] / sqrt_p_xy + p[1] * p[2] / sqrt_p_xy
        alloc_mat[5, 2 * i] = -p[0] ** 2 / sqrt_p_xy - p[1] ** 2 / sqrt_p_xy

        alloc_mat[3, 2 * i + 1] = p[1]
        alloc_mat[4, 2 * i + 1] = -p[0]
        alloc_mat[5, 2 * i + 1] = -d * kq_d_kt

    return alloc_mat


def compute_alloc_mat_pinv_ca(alloc_mat):
    """
    Pseudo-inverse pinv(A) = A^T @ (A @ A^T)^-1 of the allocation matrix A, which has full row rank.

    A has more columns than rows, so it has no inverse: A @ pinv(A) = I, but pinv(A) @ A != I.
    It projects virtual forces onto the forces of minimum norm that generate the same wrench, i.e.,
    it removes the internal forces that cancel each other.

    :param alloc_mat: Allocation matrix of size 6 x (2 * num_rotors)
    :return: Pseudo-inverse of size (2 * num_rotors) x 6
    """
    return ca.mtimes(alloc_mat.T, ca.inv(ca.mtimes(alloc_mat, alloc_mat.T)))
