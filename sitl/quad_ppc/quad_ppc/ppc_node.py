#!/usr/bin/env python3
"""PX4 SITL offboard node: adaptive barrier-Lyapunov / prescribed-performance
position outer loop with a 3-axis acceleration-command inner loop.

The node deliberately uses only PX4 attitude/rate inner loops: it computes a
desired net acceleration u, converts it to a thrust vector / attitude setpoint
and publishes that through the PX4 uXRCE-DDS interface.  The course-report
controller (barrier position loop + adaptive bound velocity loop) is in
compute_ppc_control().
"""
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleAttitude,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
    TrajectorySetpoint,
)

G = 9.80665


def vt(base, msg_type):
    """Topic name with PX4 message-version suffix, if the message defines one."""
    version = int(getattr(msg_type, "MESSAGE_VERSION", 0))
    return base if version == 0 else f"{base}_v{version}"


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def smoothstep(u):
    """5th-order smoothstep and its first two derivatives wrt u."""
    if u <= 0.0:
        return 0.0, 0.0, 0.0
    if u >= 1.0:
        return 1.0, 0.0, 0.0
    s = 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5
    sd = 30.0 * u ** 2 - 60.0 * u ** 3 + 30.0 * u ** 4
    sdd = 60.0 * u - 180.0 * u ** 2 + 120.0 * u ** 3
    return s, sd, sdd


def cross(a, b):
    return np.array([
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ])


def unit(v):
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return np.array([0.0, 0.0, 1.0]), 0.0
    return v / n, n


def quat_from_dcm(x_b, y_b, z_b):
    """Quaternion (w,x,y,z), body->NED, from the DCM columns."""
    r00, r01, r02 = x_b[0], y_b[0], z_b[0]
    r10, r11, r12 = x_b[1], y_b[1], z_b[1]
    r20, r21, r22 = x_b[2], y_b[2], z_b[2]
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s]
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        q = [(r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s]
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        q = [(r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s]
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        q = [(r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s]
    n = math.sqrt(sum(v * v for v in q))
    if n > 1e-12:
        q = [v / n for v in q]
    if q[0] < 0.0:
        q = [-v for v in q]
    return q


def attitude_from_thrust(T, yaw, tilt_max):
    """Desired body->NED quaternion for a thrust-acceleration vector T (NED)."""
    T = np.array(T, dtype=float)
    # tilt limit: horizontal component / |vertical|
    tz = abs(T[2])
    h = math.hypot(T[0], T[1])
    hmax = tz * math.tan(tilt_max)
    if h > hmax and h > 1e-9:
        s = hmax / h
        T[0] *= s
        T[1] *= s
    # PX4 convention: body z is down; thrust points along -body z
    z_b, _ = unit(-T)
    y_c = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    x = cross(y_c, z_b)
    if z_b[2] < 0.0:
        x = -x
    if abs(z_b[2]) < 1e-6:
        x = np.array([0.0, 0.0, 1.0])
    x_b, _ = unit(x)
    y_b = cross(z_b, x_b)
    return quat_from_dcm(x_b, y_b, z_b), T


class QuadPpcNode(Node):
    def __init__(self):
        super().__init__("quad_ppc_node")
        # ---- parameters ----------------------------------------------------
        self.controller = self.declare_parameter("controller", "ppc").value
        self.run_id = self.declare_parameter("run_id", "ppc").value
        self.out_dir = self.declare_parameter("out_dir", "/tmp/quad_ppc").value
        self.hover_alt = float(self.declare_parameter("hover_alt_m", 5.0).value)
        self.mpc_thr_hover = float(self.declare_parameter("mpc_thr_hover", 0.6).value)
        self.tilt_max_deg = float(self.declare_parameter("tilt_max_deg", 45.0).value)
        self.u_xy_max = float(self.declare_parameter("u_xy_max", 6.0).value)
        self.u_up_max = float(self.declare_parameter("u_up_max", 4.0).value)
        self.u_down_max = float(self.declare_parameter("u_down_max", 3.0).value)
        self.kp = float(self.declare_parameter("kp", 2.0).value)
        self.kv = float(self.declare_parameter("kv", 12.0).value)
        self.adapt_gamma = float(self.declare_parameter("gamma", 2.0).value)
        self.adapt_deadzone = float(self.declare_parameter("adapt_deadzone", 0.0).value)
        self.adapt_tau = float(self.declare_parameter("adapt_tau", 0.05).value)
        self.eps = float(self.declare_parameter("eps", 0.05).value)
        self.bhat0 = float(self.declare_parameter("bhat0", 0.1).value)
        self.bhat_max = float(self.declare_parameter("bhat_max", 6.0).value)
        self.rho0 = float(self.declare_parameter("rho0", 0.6).value)
        self.rho_inf = float(self.declare_parameter("rho_inf", 0.15).value)
        self.rho_lambda = float(self.declare_parameter("rho_lambda", 0.15).value)
        self.step_x = float(self.declare_parameter("step_x", 1.5).value)
        self.step_y = float(self.declare_parameter("step_y", 1.0).value)
        self.step_x_start = float(self.declare_parameter("step_x_start", 0.0).value)
        self.step_y_start = float(self.declare_parameter("step_y_start", 8.0).value)
        self.step_duration = float(self.declare_parameter("step_duration", 6.0).value)
        self.run_duration = float(self.declare_parameter("run_duration", 30.0).value)
        self.gain_drop_time = float(self.declare_parameter("gain_drop_time", 18.0).value)
        self.gain_drop_scale = float(self.declare_parameter("gain_drop_scale", 0.8).value)
        self.gain_drop_ramp = float(self.declare_parameter("gain_drop_ramp", 0.0).value)
        self.pid_ki_p = float(self.declare_parameter("pid_ki_p", 0.2).value)
        self.pid_ki_v = float(self.declare_parameter("pid_ki_v", 0.5).value)
        self.pid_i_limit = float(self.declare_parameter("pid_i_limit", 1.0).value)
        self.ppf_abort = float(self.declare_parameter("ppf_abort", 0.99).value)
        self.verbose = bool(self.declare_parameter("verbose", True).value)
        self.max_wait_s = float(self.declare_parameter("max_wait_s", 90.0).value)

        os.makedirs(self.out_dir, exist_ok=True)
        self.csv_path = os.path.join(self.out_dir, f"{self.run_id}.csv")
        self.json_path = os.path.join(self.out_dir, f"{self.run_id}.json")
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "t_node_s", "t_phase_s", "t_run_s", "phase", "controller",
            "x", "y", "z", "vx", "vy", "vz", "ax", "ay", "az",
            "ref_x", "ref_y", "ref_z", "ref_vx", "ref_vy", "ref_vz",
            "ex", "ey", "ez", "rho_x", "rho_y", "rho_z",
            "xi_x", "xi_y", "xi_z", "vdx", "vdy", "vdz",
            "evx", "evy", "evz", "ux", "uy", "uz",
            "bhat_x", "bhat_y", "bhat_z", "thrust", "gain_scale",
            "qw", "qx", "qy", "qz", "act_qw", "act_qx", "act_qy", "act_qz",
            "ppf_ok", "nav_state", "arming_state", "landed",
        ])
        self.csv_file.flush()

        # ---- ROS interface --------------------------------------------------
        qos_sub = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            VehicleLocalPosition, vt("/fmu/out/vehicle_local_position", VehicleLocalPosition),
            self.on_local_pos, qos_sub)
        self.create_subscription(
            VehicleStatus, vt("/fmu/out/vehicle_status", VehicleStatus),
            self.on_status, qos_sub)
        self.create_subscription(
            VehicleAttitude, vt("/fmu/out/vehicle_attitude", VehicleAttitude),
            self.on_attitude, qos_sub)
        self.create_subscription(
            VehicleLandDetected, vt("/fmu/out/vehicle_land_detected", VehicleLandDetected),
            self.on_land, qos_sub)

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, vt("/fmu/in/offboard_control_mode", OffboardControlMode), 10)
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint, vt("/fmu/in/trajectory_setpoint", TrajectorySetpoint), 10)
        self.att_pub = self.create_publisher(
            VehicleAttitudeSetpoint,
            vt("/fmu/in/vehicle_attitude_setpoint", VehicleAttitudeSetpoint), 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, vt("/fmu/in/vehicle_command", VehicleCommand), 10)

        # ---- state ----------------------------------------------------------
        self.t_node0 = time.monotonic()
        self.last_tick = self.t_node0
        self.phase = "WAIT"
        self.phase_t0 = self.t_node0
        self.done = False
        self.success = False
        self.abort_reason = ""
        self.have_lp = False
        self.have_status = False
        self.have_land = False
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.a = np.zeros(3)
        self.heading = 0.0
        self.status = VehicleStatus()
        self.land = VehicleLandDetected()
        self.home = None
        self.ref_p = np.zeros(3)
        self.ref_v = np.zeros(3)
        self.ref_a = np.zeros(3)
        self.yaw_ref = 0.0
        self.t_run0 = None
        self.p0 = None
        self.bhat = np.zeros(3)
        self.int_e = np.zeros(3)
        self.int_ev = np.zeros(3)
        self.vd = np.zeros(3)
        self.ev = np.zeros(3)
        self.u = np.zeros(3)
        self.xi = np.zeros(3)
        self.rho = np.zeros(3)
        self.thrust = float("nan")
        self.q_d = [1.0, 0.0, 0.0, 0.0]
        self.gain_scale = 1.0
        self.ppf_ok = True
        self.max_xi = 0.0
        self.last_mode_cmd = 0.0
        self.last_arm_cmd = 0.0
        self.last_land_cmd = 0.0
        self.mode_cmd_count = 0
        self.arm_cmd_count = 0
        self.stat_ppf_violation = False
        self.stat_u_sat = 0
        self.act_q = np.array([1.0, 0.0, 0.0, 0.0])
        self.ev_f = np.zeros(3)

        self.timer = self.create_timer(0.01, self.tick)
        self.get_logger().info(
            f"quad_ppc: controller={self.controller} run_id={self.run_id} "
            f"rho0={self.rho0} rho_inf={self.rho_inf} -> {self.csv_path}")
        if self.controller not in ("ppc", "pid"):
            raise ValueError("controller must be 'ppc' or 'pid'")

    # ------------------------------------------------------------------ callbacks
    def on_local_pos(self, msg):
        self.p = np.array([msg.x, msg.y, msg.z])
        self.v = np.array([msg.vx, msg.vy, msg.vz])
        self.a = np.array([msg.ax, msg.ay, msg.az])
        self.heading = float(msg.heading)
        self.lp_valid = bool(msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid)
        self.have_lp = True

    def on_status(self, msg):
        self.status = msg
        self.have_status = True

    def on_land(self, msg):
        self.land = msg
        self.have_land = True

    def on_attitude(self, msg):
        self.act_q = np.array(list(msg.q))

    # ------------------------------------------------------------------ helpers
    def now(self):
        return time.monotonic()

    def timestamp_us(self):
        return int(self.get_clock().now().nanoseconds // 1000)

    def set_phase(self, phase):
        if phase != self.phase:
            self.get_logger().info(f"phase {self.phase} -> {phase}")
            self.phase = phase
            self.phase_t0 = self.now()

    def ready(self):
        return (self.have_lp and self.have_status and getattr(self, "lp_valid", False))

    def publish_offboard(self, attitude):
        m = OffboardControlMode()
        m.timestamp = self.timestamp_us()
        m.position = not attitude
        m.velocity = False
        m.acceleration = False
        m.attitude = attitude
        m.body_rate = False
        m.thrust_and_torque = False
        m.direct_actuator = False
        self.offboard_pub.publish(m)

    def publish_position_setpoint(self):
        sp = TrajectorySetpoint()
        sp.timestamp = self.timestamp_us()
        sp.position = [float(self.ref_p[0]), float(self.ref_p[1]), float(self.ref_p[2])]
        sp.velocity = [float("nan"), float("nan"), float("nan")]
        sp.acceleration = [float("nan"), float("nan"), float("nan")]
        sp.jerk = [float("nan"), float("nan"), float("nan")]
        sp.yaw = float(self.yaw_ref)
        sp.yawspeed = float("nan")
        self.traj_pub.publish(sp)

    def publish_attitude_setpoint(self):
        sp = VehicleAttitudeSetpoint()
        sp.timestamp = self.timestamp_us()
        sp.q_d = [float(self.q_d[0]), float(self.q_d[1]),
                  float(self.q_d[2]), float(self.q_d[3])]
        sp.thrust_body = [0.0, 0.0, -float(self.thrust)]
        sp.yaw_sp_move_rate = 0.0
        self.att_pub.publish(sp)

    def command(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0):
        c = VehicleCommand()
        c.timestamp = self.timestamp_us()
        c.command = int(command)
        c.param1 = float(p1)
        c.param2 = float(p2)
        c.param3 = float(p3)
        c.param4 = float(p4)
        c.target_system = 1
        c.target_component = 1
        c.source_system = 1
        c.source_component = 1
        c.from_external = True
        self.cmd_pub.publish(c)

    def send_mode_offboard(self):
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0, 0.0)
        self.mode_cmd_count += 1

    def send_arm(self):
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 21196.0, 0.0)
        self.arm_cmd_count += 1

    def send_auto_land(self):
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 4.0, 6.0)
        self.mode_cmd_count += 1

    def fail(self, reason):
        if self.phase != "LAND":
            self.abort_reason = reason
            self.get_logger().error(f"ABORT: {reason}")
            self.send_auto_land()
            self.set_phase("LAND")

    # ------------------------------------------------------------------ reference
    def reference(self, tr):
        """Smooth two-axis step around the position at RUN start."""
        x0, y0, z0 = self.p0
        T = max(1e-6, self.step_duration)
        sx, sxd, sxdd = smoothstep((tr - self.step_x_start) / T)
        sy, syd, sydd = smoothstep((tr - self.step_y_start) / T)
        pd = np.array([x0 + self.step_x * sx, y0 + self.step_y * sy, z0])
        vd = np.array([self.step_x * sxd / T, self.step_y * syd / T, 0.0])
        ad = np.array([self.step_x * sxdd / T ** 2, self.step_y * sydd / T ** 2, 0.0])
        return pd, vd, ad

    def ppf(self, tr):
        rho = self.rho_inf + (self.rho0 - self.rho_inf) * math.exp(-self.rho_lambda * tr)
        drho = -self.rho_lambda * (self.rho0 - self.rho_inf) * math.exp(-self.rho_lambda * tr)
        ddrho = self.rho_lambda ** 2 * (self.rho0 - self.rho_inf) * math.exp(-self.rho_lambda * tr)
        return rho, drho, ddrho

    # ------------------------------------------------------------------ controllers
    def compute_control(self, tr, dt):
        pd, vref, aref = self.reference(tr)
        self.ref_p, self.ref_v, self.ref_a = pd, vref, aref
        e = self.p - pd

        if self.controller == "ppc":
            rho, drho, ddrho = self.ppf(tr)
            self.rho[:] = rho
            # safety clamp only for evaluation of the algebraic barrier term;
            # |xi| >= 1 is logged and triggers the safety monitor.
            xi = e / rho
            self.xi[:] = xi
            xi_c = np.clip(xi, -0.999, 0.999)
            bxi = xi_c / (1.0 - xi_c ** 2)
            bprime = (1.0 + xi_c ** 2) / (1.0 - xi_c ** 2) ** 2
            vr = vref + xi_c * drho
            v_d = vr - self.kp * bxi
            xi_dot = (self.v - vr) / rho
            v_r_dot = aref + xi_dot * drho + xi_c * ddrho
            v_d_dot = v_r_dot - self.kp * bprime * xi_dot
            e_v = self.v - v_d
            self.vd[:] = v_d
            self.ev[:] = e_v
            u = v_d_dot - self.kv * e_v - self.bhat * np.tanh(e_v / self.eps)
            # adaptive bound law.  The ideal law is bhat_dot=gamma*|e_v|;
            # for the SITL implementation a small deadzone and a first-order
            # filter avoid pumping from inner-loop noise (see report).
            if self.adapt_tau > 1e-6:
                self.ev_f += dt * (e_v - self.ev_f) / self.adapt_tau
            else:
                self.ev_f = e_v.copy()
            growth = np.maximum(np.abs(self.ev_f) - self.adapt_deadzone, 0.0)
            self.bhat = np.clip(
                self.bhat + dt * self.adapt_gamma * growth,
                0.0, self.bhat_max)
            sat_now = (abs(u[0]) > self.u_xy_max + 1e-9 or
                       abs(u[1]) > self.u_xy_max + 1e-9 or
                       u[2] > self.u_down_max + 1e-9 or
                       u[2] < -self.u_up_max - 1e-9)
            self.stat_u_sat += int(sat_now)
            # performance monitor
            ax = float(np.max(np.abs(xi)))
            self.max_xi = max(self.max_xi, ax)
            if ax > self.ppf_abort:
                self.stat_ppf_violation = True
                self.ppf_ok = False
                self.fail(f"PPF boundary approached: max|xi|={ax:.3f}")
            else:
                self.ppf_ok = True
        else:
            # linear cascade + PI inner, no PPF and no adaptation
            rho, drho, ddrho = self.ppf(tr)
            self.rho[:] = rho
            self.xi[:] = e / rho
            e_dot = self.v - vref
            v_d = vref - self.kp * e - self.pid_ki_p * self.int_e
            v_d_dot = aref - self.kp * e_dot - self.pid_ki_p * e
            e_v = self.v - v_d
            self.vd[:] = v_d
            self.ev[:] = e_v
            u = v_d_dot - self.kv * e_v - self.pid_ki_v * self.int_ev
            self.int_e = np.clip(self.int_e + dt * e, -self.pid_i_limit, self.pid_i_limit)
            self.int_ev = np.clip(self.int_ev + dt * e_v, -self.pid_i_limit, self.pid_i_limit)
            self.bhat[:] = np.nan
            self.max_xi = max(self.max_xi, float(np.max(np.abs(self.xi))))
            self.ppf_ok = bool(np.all(np.abs(self.xi) < 1.0))

        # acceleration limits (NED: z negative is up)
        u_lim = np.array([self.u_xy_max, self.u_xy_max, self.u_down_max])
        u_low = np.array([-self.u_xy_max, -self.u_xy_max, -self.u_up_max])
        u = np.clip(u, u_low, u_lim)
        self.u[:] = u

        # thrust vector and attitude
        T_des = u - np.array([0.0, 0.0, G])
        q, T_lim = attitude_from_thrust(T_des, self.yaw_ref, math.radians(self.tilt_max_deg))
        T_actual = self.gain_scale * T_lim
        thrust = float(np.linalg.norm(T_actual) * self.mpc_thr_hover / G)
        self.thrust = clamp(thrust, 0.0, 1.0)
        self.q_d = q
        return u, e

    # ------------------------------------------------------------------ logging
    def log_row(self):
        t = self.now()
        t_node = t - self.t_node0
        t_phase = t - self.phase_t0
        t_run = (t - self.t_run0) if self.t_run0 is not None else float("nan")
        finite = lambda x: x if np.isfinite(x) else float("nan")
        self.csv_writer.writerow([
            f"{t_node:.4f}", f"{t_phase:.4f}",
            f"{t_run:.4f}" if np.isfinite(t_run) else "",
            self.phase, self.controller,
            *[f"{x:.6f}" for x in self.p],
            *[f"{x:.6f}" for x in self.v],
            *[f"{x:.6f}" for x in self.a],
            *[f"{x:.6f}" for x in self.ref_p],
            *[f"{x:.6f}" for x in self.ref_v],
            *[f"{x:.6f}" for x in self.p - self.ref_p],
            *[f"{x:.6f}" for x in self.rho],
            *[f"{x:.6f}" for x in self.xi],
            *[f"{x:.6f}" for x in self.vd],
            *[f"{x:.6f}" for x in self.ev],
            *[f"{x:.6f}" for x in self.u],
            *("" if not np.isfinite(x) else f"{x:.6f}" for x in self.bhat),
            f"{self.thrust:.6f}" if np.isfinite(self.thrust) else "",
            f"{self.gain_scale:.4f}",
            *[f"{x:.6f}" for x in self.q_d],
            *[f"{x:.6f}" for x in self.act_q],
            int(self.ppf_ok),
            int(self.status.nav_state), int(self.status.arming_state), int(self.land.landed),
        ])
        self.csv_file.flush()

    # ------------------------------------------------------------------ main loop
    def tick(self):
        t = self.now()
        dt = t - self.last_tick
        self.last_tick = t
        if dt <= 0.0 or dt > 0.2:
            dt = 0.01
        if self.done:
            return
        if not self.ready():
            return

        now = self.now()
        armed = (self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        offboard = (self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

        if self.phase == "WAIT":
            self.home = self.p.copy()
            self.yaw_ref = 0.0
            self.ref_p = np.array([self.home[0], self.home[1], -self.hover_alt])
            self.ref_v[:] = 0.0
            self.ref_a[:] = 0.0
            self.get_logger().info(
                f"FMU ready: home=({self.home[0]:.2f},{self.home[1]:.2f}) "
                f"alt={-self.home[2]:.2f} yaw={self.heading:.3f}")
            self.set_phase("PRESTREAM")
        elif self.phase == "PRESTREAM":
            self.publish_offboard(False)
            self.publish_position_setpoint()
            if now - self.phase_t0 > 1.5:
                self.set_phase("SET_OFFBOARD")
        elif self.phase == "SET_OFFBOARD":
            self.publish_offboard(False)
            self.publish_position_setpoint()
            if offboard:
                self.get_logger().info("OFFBOARD engaged; arming next")
                self.set_phase("ARM")
            elif now - self.last_mode_cmd > 0.4:
                self.send_mode_offboard()
                self.last_mode_cmd = now
            if now - self.phase_t0 > 12.0:
                self.fail("offboard mode not engaged")
        elif self.phase == "ARM":
            self.publish_offboard(False)
            self.publish_position_setpoint()
            if armed:
                self.set_phase("TAKEOFF")
            else:
                if not offboard:
                    self.send_mode_offboard()
                    self.last_mode_cmd = now
                if now - self.last_arm_cmd > 0.3:
                    self.send_arm()
                    self.last_arm_cmd = now
                if now - self.phase_t0 > 20.0:
                    self.fail("arming denied")
        elif self.phase == "TAKEOFF":
            self.publish_offboard(False)
            self.publish_position_setpoint()
            alt = -self.p[2]
            if (abs(self.p[2] - (-self.hover_alt)) < 0.25
                    and abs(self.v[2]) < 0.25
                    and abs(self.p[0] - self.home[0]) < 0.5
                    and abs(self.p[1] - self.home[1]) < 0.5):
                self.set_phase("HOVER")
            elif now - self.phase_t0 > 30.0:
                self.fail(f"takeoff timeout alt={alt:.2f}")
        elif self.phase == "HOVER":
            self.publish_offboard(False)
            self.publish_position_setpoint()
            if now - self.phase_t0 > 2.0:
                self.t_run0 = self.now()
                self.p0 = self.p.copy()
                self.yaw_ref = self.heading
                self.bhat[:] = self.bhat0
                self.int_e[:] = 0.0
                self.int_ev[:] = 0.0
                self.vd[:] = 0.0
                self.ev[:] = 0.0
                self.ev_f[:] = 0.0
                self.u[:] = 0.0
                self.xi[:] = 0.0
                self.rho[:] = self.rho0
                self.ref_p = self.p0.copy()
                self.ref_v[:] = 0.0
                self.ref_a[:] = 0.0
                self.max_xi = 0.0
                self.ppf_ok = True
                self.get_logger().info(
                    f"attitude-mode RUN start at p=({self.p[0]:.2f},{self.p[1]:.2f},"
                    f"{self.p[2]:.2f}) yaw={self.yaw_ref:.3f}")
                self.set_phase("RUN")
        elif self.phase == "RUN":
            tr = now - self.t_run0
            if tr >= self.run_duration:
                self.get_logger().info("run complete; landing")
                self.send_auto_land()
                self.set_phase("LAND")
            else:
                if tr >= self.gain_drop_time:
                    if self.gain_drop_ramp <= 1e-6:
                        self.gain_scale = self.gain_drop_scale
                    else:
                        frac = min(max((tr - self.gain_drop_time) / self.gain_drop_ramp, 0.0), 1.0)
                        self.gain_scale = 1.0 - (1.0 - self.gain_drop_scale) * frac
                else:
                    self.gain_scale = 1.0
                self.compute_control(tr, dt)
                self.publish_offboard(True)
                self.publish_attitude_setpoint()
                # safety monitors
                if not offboard:
                    self.fail("PX4 left OFFBOARD during RUN")
                elif (self.status.failsafe or
                      np.linalg.norm(self.p - self.ref_p) > 2.0):
                    self.fail("position deviation/failsafe during RUN")
        elif self.phase == "LAND":
            if now - self.last_land_cmd > 1.0:
                self.send_auto_land()
                self.last_land_cmd = now
            if (self.have_land and self.land.landed and
                    self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED):
                self.success = True
                self.get_logger().info("landed and disarmed")
                self.set_phase("DONE")
            elif now - self.phase_t0 > 35.0:
                self.abort_reason = self.abort_reason or "landing timeout"
                self.set_phase("DONE")
        elif self.phase == "DONE":
            self.finish()
            return

        # maximum node runtime guard
        if now - self.t_node0 > 240.0 and self.phase not in ("LAND", "DONE"):
            self.fail("max node runtime exceeded")
        self.log_row()

    def finish(self):
        if self.done:
            return
        self.done = True
        info = {
            "run_id": self.run_id,
            "controller": self.controller,
            "success": bool(self.success),
            "abort_reason": self.abort_reason,
            "ppf_violation": bool(self.stat_ppf_violation),
            "max_abs_xi": float(self.max_xi),
            "u_saturation_ticks": int(self.stat_u_sat),
            "rho0": self.rho0,
            "rho_inf": self.rho_inf,
            "rho_lambda": self.rho_lambda,
            "kp": self.kp,
            "kv": self.kv,
            "gamma": self.adapt_gamma,
            "eps": self.eps,
            "adapt_deadzone": self.adapt_deadzone,
            "adapt_tau": self.adapt_tau,
            "bhat0": self.bhat0,
            "bhat_max": self.bhat_max,
            "u_xy_max": self.u_xy_max,
            "u_up_max": self.u_up_max,
            "u_down_max": self.u_down_max,
            "gain_drop_time": self.gain_drop_time,
            "gain_drop_scale": self.gain_drop_scale,
            "gain_drop_ramp": self.gain_drop_ramp,
            "step_x": self.step_x,
            "step_y": self.step_y,
            "run_duration": self.run_duration,
            "mpc_thr_hover": self.mpc_thr_hover,
            "t_end_node_s": self.now() - self.t_node0,
        }
        with open(self.json_path, "w") as f:
            json.dump(info, f, indent=2)
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:
            pass
        self.get_logger().info(f"finished success={self.success} -> {self.json_path}")

    def destroy_node(self):
        try:
            if not self.csv_file.closed:
                self.csv_file.flush()
                self.csv_file.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = QuadPpcNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
