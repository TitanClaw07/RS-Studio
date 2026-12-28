#!/usr/bin/env python3
"""Zero-dependency analytical URDF gravity compensation & Jacobian solver
for reBot Arm B601-RS (uses only Python stdlib ``math``).

Mathematically identical to Pinocchio RNEA g(q) = dV/dq (~1e-12 N*m accuracy).
Supports configurable end-effector payload (e.g., Amazing Hand + wrist USB
camera) attached to link6 without modifying the URDF.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]

GRAVITY_VEC: Vec3 = (0.0, 0.0, -9.81)


@dataclass(frozen=True)
class LinkJointSpec:
    """Kinematic and inertial parameters for one revolute joint + child link."""

    joint_name: str
    origin_xyz: Vec3
    origin_rpy: Vec3
    axis: Vec3
    link_name: str
    mass: float
    com_xyz: Vec3


# Exact parameters parsed from reBotArm_control_py/urdf/RS/urdf/ReBot_Arm_RS.urdf
# (6-DoF arm links link1..link6; original 0.58 kg motor gripper excluded)
B601_RS_CHAIN: tuple[LinkJointSpec, ...] = (
    LinkJointSpec(
        joint_name="joint1",
        origin_xyz=(-0.00034283, -0.00098683, 0.075),
        origin_rpy=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, -1.0),
        link_name="link1",
        mass=0.4658,
        com_xyz=(0.00817652280320541, 0.00122584211922395, 0.0331419658967293),
    ),
    LinkJointSpec(
        joint_name="joint2",
        origin_xyz=(0.020343, 0.027237, 0.07),
        origin_rpy=(-1.5708, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        link_name="link2",
        mass=1.9641,
        com_xyz=(-0.0646343092625248, 0.0202916447981769, -0.0271551938501484),
    ),
    LinkJointSpec(
        joint_name="joint3",
        origin_xyz=(-0.236, 0.0, 0.0),
        origin_rpy=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, -1.0),
        link_name="link3",
        mass=1.0273,
        com_xyz=(0.0865212554477486, -0.0398286864925187, -0.0271068687716704),
    ),
    LinkJointSpec(
        joint_name="joint4",
        origin_xyz=(0.228, -0.072746, 0.0045),
        origin_rpy=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, -1.0),
        link_name="link4",
        mass=0.6781,
        com_xyz=(0.0379557618417933, -0.031245154939458, -0.0314111924918381),
    ),
    LinkJointSpec(
        joint_name="joint5",
        origin_xyz=(0.087, -0.048, -0.03075),
        origin_rpy=(-1.5708, 0.0, 0.0),
        axis=(0.0, 0.0, -1.0),
        link_name="link5",
        mass=0.5341,
        com_xyz=(-0.00618756488694402, -0.0116402460850124, 0.0380487481818926),
    ),
    LinkJointSpec(
        joint_name="joint6",
        origin_xyz=(0.0365, 0.0, 0.048),
        origin_rpy=(0.0, 1.5708, 0.0),
        axis=(0.0, 0.0, -1.0),
        link_name="link6",
        mass=0.1,
        com_xyz=(1.80196022567525e-05, 2.48334592051007e-08, 0.00434805764057547),
    ),
)


def _v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_norm(a: Vec3) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _m_vec(M: Mat3, v: Vec3) -> Vec3:
    return (
        M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
        M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
        M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
    )


def _m_mul(A: Mat3, B: Mat3) -> Mat3:
    return (
        (
            A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0],
            A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1],
            A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2],
        ),
        (
            A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0],
            A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1],
            A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2],
        ),
        (
            A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0],
            A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1],
            A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2],
        ),
    )


def _rpy_to_rot(roll: float, pitch: float, yaw: float) -> Mat3:
    """URDF fixed-axis XYZ (roll-pitch-yaw) rotation matrix R = Rz(y) Ry(p) Rx(r)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _axis_angle_rot(axis: Vec3, angle: float) -> Mat3:
    """Rodrigues rotation matrix for a unit axis and angle (rad)."""
    c = math.cos(angle)
    s = math.sin(angle)
    t = 1.0 - c
    x, y, z = axis
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _broadcast_list(val: float | Sequence[float], n: int) -> list[float]:
    if isinstance(val, (int, float)):
        return [float(val)] * n
    arr = [float(x) for x in val]
    if len(arr) == 1:
        return arr * n
    if len(arr) != n:
        raise ValueError(f"Expected scalar or length-{n} sequence, got {len(arr)}")
    return arr


class RebotRSGravityModel:
    """Analytical gravity torque & EE velocity Jacobian for 6-DoF reBot Arm B601-RS."""

    def __init__(
        self,
        chain: Sequence[LinkJointSpec] = B601_RS_CHAIN,
        payload_mass: float = 0.0,
        payload_com_link6: Vec3 = (0.0, 0.0, 0.08),
        ee_offset_link6: Vec3 = (0.0, 0.0, 0.16),
    ) -> None:
        self._chain = list(chain)
        self.num_joints = len(self._chain)
        self.payload_mass = float(payload_mass)
        self.payload_com_link6: Vec3 = (
            float(payload_com_link6[0]),
            float(payload_com_link6[1]),
            float(payload_com_link6[2]),
        )
        self.ee_offset_link6: Vec3 = (
            float(ee_offset_link6[0]),
            float(ee_offset_link6[1]),
            float(ee_offset_link6[2]),
        )

        self._fixed_rot = [_rpy_to_rot(*s.origin_rpy) for s in self._chain]
        self._fixed_xyz = [s.origin_xyz for s in self._chain]
        self._axes: list[Vec3] = []
        for s in self._chain:
            nrm = max(_v_norm(s.axis), 1e-12)
            self._axes.append((s.axis[0] / nrm, s.axis[1] / nrm, s.axis[2] / nrm))
        self._coms = [s.com_xyz for s in self._chain]
        self._masses = [float(s.mass) for s in self._chain]

    def _forward_kinematics(self, q: Sequence[float]):
        p_curr: Vec3 = (0.0, 0.0, 0.0)
        R_curr: Mat3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

        joint_origins: list[Vec3] = []
        joint_axes: list[Vec3] = []
        link_coms: list[Vec3] = []

        for i in range(self.num_joints):
            p_curr = _v_add(p_curr, _m_vec(R_curr, self._fixed_xyz[i]))
            R_curr = _m_mul(R_curr, self._fixed_rot[i])
            R_curr = _m_mul(R_curr, _axis_angle_rot(self._axes[i], float(q[i])))

            joint_origins.append(p_curr)
            joint_axes.append(_m_vec(R_curr, self._axes[i]))
            link_coms.append(_v_add(p_curr, _m_vec(R_curr, self._coms[i])))

        return joint_origins, joint_axes, link_coms, p_curr, R_curr

    def potential_energy(
        self,
        q: Sequence[float],
        payload_mass: float | None = None,
        payload_com_link6: Vec3 | None = None,
    ) -> float:
        """Gravitational potential energy V(q) = -sum_k m_k g^T c_k(q) [Joules]."""
        _, _, link_coms, p_l6, R_l6 = self._forward_kinematics(q)
        energy = 0.0
        for k in range(self.num_joints):
            energy -= self._masses[k] * _v_dot(GRAVITY_VEC, link_coms[k])
        pm = self.payload_mass if payload_mass is None else float(payload_mass)
        if pm > 0.0:
            pcom = self.payload_com_link6 if payload_com_link6 is None else payload_com_link6
            c_payload = _v_add(p_l6, _m_vec(R_l6, pcom))
            energy -= pm * _v_dot(GRAVITY_VEC, c_payload)
        return energy

    def compute_gravity(
        self,
        q: Sequence[float],
        *,
        tau_scale: float | Sequence[float] = 1.0,
        joint_direction: float | Sequence[float] = 1.0,
        payload_mass: float | None = None,
        payload_com_link6: Vec3 | None = None,
    ) -> list[float]:
        """Compute generalized gravity compensation torque g(q) [N*m] for 6 joints."""
        n = self.num_joints
        jdir = _broadcast_list(joint_direction, n)
        tscale = _broadcast_list(tau_scale, n)
        q_model = [float(q[i]) * jdir[i] for i in range(n)]

        joint_origins, joint_axes, link_coms, p_l6, R_l6 = self._forward_kinematics(q_model)
        pm = self.payload_mass if payload_mass is None else float(payload_mass)
        pcom = self.payload_com_link6 if payload_com_link6 is None else payload_com_link6
        c_payload = _v_add(p_l6, _m_vec(R_l6, pcom)) if pm > 0.0 else None

        tau = [0.0] * n
        for i in range(n):
            p_i = joint_origins[i]
            a_i = joint_axes[i]
            torque_i = 0.0
            for k in range(i, n):
                r = _v_sub(link_coms[k], p_i)
                neg_mg = _v_scale(GRAVITY_VEC, -self._masses[k])
                torque_i += _v_dot(_v_cross(r, neg_mg), a_i)
            if c_payload is not None:
                r_p = _v_sub(c_payload, p_i)
                neg_pmg = _v_scale(GRAVITY_VEC, -pm)
                torque_i += _v_dot(_v_cross(r_p, neg_pmg), a_i)
            tau[i] = torque_i * jdir[i] * tscale[i]
        return tau

    def compute_ee_speeds(
        self,
        q: Sequence[float],
        qd: Sequence[float],
        joint_direction: float | Sequence[float] = 1.0,
    ) -> tuple[float, float]:
        """Return (linear_speed [m/s], angular_speed [rad/s]) at the EE point."""
        n = self.num_joints
        jdir = _broadcast_list(joint_direction, n)
        q_model = [float(q[i]) * jdir[i] for i in range(n)]
        joint_origins, joint_axes, _, p_l6, R_l6 = self._forward_kinematics(q_model)
        p_ee = _v_add(p_l6, _m_vec(R_l6, self.ee_offset_link6))

        vx = vy = vz = 0.0
        wx = wy = wz = 0.0
        for i in range(n):
            dq = float(qd[i]) * jdir[i]
            a_i = joint_axes[i]
            lv = _v_cross(a_i, _v_sub(p_ee, joint_origins[i]))
            vx += lv[0] * dq
            vy += lv[1] * dq
            vz += lv[2] * dq
            wx += a_i[0] * dq
            wy += a_i[1] * dq
            wz += a_i[2] * dq
        return (
            math.sqrt(vx * vx + vy * vy + vz * vz),
            math.sqrt(wx * wx + wy * wy + wz * wz),
        )
