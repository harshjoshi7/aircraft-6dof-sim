"""Rigid-body 6-DOF equations of motion, flat non-rotating Earth, NED inertial frame.

State vector (13):  [xN, yE, zD,  u, v, w,  p, q, r,  q0, q1, q2, q3]
  position in NED [m]; body-axis velocity [m/s]; body rates [rad/s];
  attitude quaternion (scalar first) rotating NED vectors into body axes.

Equations (Stevens, Lewis & Johnson, "Aircraft Control and Simulation", 3rd ed., Ch. 1;
Etkin & Reid, "Dynamics of Flight", Ch. 4):
  m (v_dot + omega x v) = F_body  (aero + thrust + gravity)
  I omega_dot + omega x (I omega) = M_body
  q_dot = 0.5 * Omega(omega) q
  r_dot_NED = C_bn^T v
Euler angles (3-2-1 yaw, pitch, roll) are output quantities only, so the integration
has no gimbal-lock singularity.
"""
import numpy as np

G0 = 9.80665


def quat_from_euler(phi, theta, psi):
    cphi, sphi = np.cos(phi / 2), np.sin(phi / 2)
    cth, sth = np.cos(theta / 2), np.sin(theta / 2)
    cpsi, spsi = np.cos(psi / 2), np.sin(psi / 2)
    return np.array([
        cphi * cth * cpsi + sphi * sth * spsi,
        sphi * cth * cpsi - cphi * sth * spsi,
        cphi * sth * cpsi + sphi * cth * spsi,
        cphi * cth * spsi - sphi * sth * cpsi,
    ])


def euler_from_quat(qt):
    q0, q1, q2, q3 = qt / np.linalg.norm(qt)
    phi = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 ** 2 + q2 ** 2))
    theta = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1.0, 1.0))
    psi = np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 ** 2 + q3 ** 2))
    return phi, theta, psi


def dcm_body_from_ned(qt):
    """Direction-cosine matrix C such that v_body = C @ v_ned."""
    q0, q1, q2, q3 = qt / np.linalg.norm(qt)
    return np.array([
        [q0**2 + q1**2 - q2**2 - q3**2, 2 * (q1*q2 + q0*q3), 2 * (q1*q3 - q0*q2)],
        [2 * (q1*q2 - q0*q3), q0**2 - q1**2 + q2**2 - q3**2, 2 * (q2*q3 + q0*q1)],
        [2 * (q1*q3 + q0*q2), 2 * (q2*q3 - q0*q1), q0**2 - q1**2 - q2**2 + q3**2],
    ])


def inertia_matrix(Ix, Iy, Iz, Ixz=0.0):
    return np.array([[Ix, 0.0, -Ixz], [0.0, Iy, 0.0], [-Ixz, 0.0, Iz]])


def rigid_body_derivative(x, F_body, M_body, m, I, I_inv, gravity=True):
    """Time derivative of the 13-state vector for given body-axis applied force
    (excluding gravity, which is added here) and moment."""
    vel = x[3:6]
    om = x[6:9]
    qt = x[9:13]
    C = dcm_body_from_ned(qt)
    g_body = C @ np.array([0.0, 0.0, G0]) if gravity else np.zeros(3)
    vel_dot = F_body / m + g_body - np.cross(om, vel)
    om_dot = I_inv @ (M_body - np.cross(om, I @ om))
    p, q, r = om
    Om = np.array([[0, -p, -q, -r], [p, 0, r, -q], [q, -r, 0, p], [r, q, -p, 0]])
    # gentle norm-restoring term (Baumgarte-style), k * (1 - |q|^2) q, keeps |q| = 1
    qt_dot = 0.5 * Om @ qt + 1.0 * (1.0 - qt @ qt) * qt
    pos_dot = C.T @ vel
    return np.concatenate([pos_dot, vel_dot, om_dot, qt_dot])
