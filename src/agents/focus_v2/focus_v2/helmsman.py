#!/usr/bin/env python3
#
# Copyright (c) 2025 Naval Group
#
# This program and the accompanying materials are made available under the
# terms of the Eclipse Public License 2.0 which is available at
# https://www.eclipse.org/legal/epl-2.0.
#
# SPDX-License-Identifier: EPL-2.0
"""Closed-loop helmsman for the Focus V2 sailboat.

Reads the vessel pose from Gazebo (gz-transport ``/world/<world>/dynamic_pose/info``),
and publishes sail + rudder set-points on ``/<world>/vessel_cmd_array`` as the JSON
signals ``mainsail(sheet)`` and ``rudder(helm)`` (radians).

Behaviour: sail up to a race mark, then steer tangentially around it (sweeping an
arc) before exiting. The rudder is a P-controller on the course error; the sail is
trimmed by the apparent-wind angle off the course and eased when the boat heels.

This is the first closed-loop, wind-driven, control-surface agent in the project
(``lrauv_propeller`` is open-loop on a thruster). Coefficients in the matching
``focus_v2.yaml`` model are engineering estimates, so the gains here are tuned to
that model, not to the real boat.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from lotusim_msgs.msg import VesselCmd, VesselCmdArray

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_v_pb2 import Pose_V
    _HAVE_GZ = True
except ImportError:  # allow import where gz-transport python is absent
    _HAVE_GZ = False


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Helmsman(Node):
    def __init__(self):
        super().__init__("focus_v2_helmsman")
        p = self.declare_parameter
        self.world = p("world", "lotusim").value
        self.vessel = p("vessel", "focus_v2").value
        self.mark = (p("mark_x", 6.0).value, p("mark_y", 8.0).value)
        self.round_radius = p("round_radius", 2.5).value
        self.round_arc = p("round_arc_deg", 300.0).value
        self.circle_side = p("circle_side", 1.0).value
        self.wind_from = math.radians(p("wind_from_deg", 180.0).value)
        self.kp = p("kp", 2.0).value
        self.max_helm = p("max_helm_deg", 22.0).value
        self.aoa_opt = p("aoa_opt_deg", 18.0).value
        self.heel_limit = p("heel_limit_deg", 22.0).value
        self.helm_sign = p("helm_sign", -1.0).value

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.history = HistoryPolicy.KEEP_LAST
        self.pub = self.create_publisher(
            VesselCmdArray, f"/{self.world}/vessel_cmd_array", qos)

        self.x = self.y = self.yaw = self.roll = 0.0
        self.vx = self.vy = 0.0
        self.px = self.py = self.pt = None
        self.rounding = False
        self.swept = 0.0
        self.last_bm = None

        if _HAVE_GZ:
            self.gz = GzNode()
            self.gz.subscribe(
                Pose_V, f"/world/{self.world}/dynamic_pose/info", self._on_pose)
        else:
            self.get_logger().error("gz-transport python not available; no pose feedback")
        self.create_timer(0.1, self._control)

    def _on_pose(self, msg):
        from time import time
        for e in msg.pose:
            if e.name == self.vessel:
                self.x, self.y = e.position.x, e.position.y
                q = e.orientation
                self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z))
                self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                                       1 - 2 * (q.x * q.x + q.y * q.y))
                now = time()
                if self.pt is not None and now > self.pt:
                    dt = now - self.pt
                    self.vx = (self.x - self.px) / dt
                    self.vy = (self.y - self.py) / dt
                self.px, self.py, self.pt = self.x, self.y, now

    def _control(self):
        mx, my = self.mark
        rng = math.hypot(mx - self.x, my - self.y)
        bearing_mark = math.atan2(my - self.y, mx - self.x)
        speed = math.hypot(self.vx, self.vy)
        course = math.atan2(self.vy, self.vx) if speed > 0.15 else self.yaw

        if speed < 0.15:
            helm = 0.0  # build way before steering on a meaningful course
        else:
            if not self.rounding and rng < self.round_radius + 1.5:
                self.rounding = True
                self.get_logger().info("rounding the mark")
            if self.rounding and self.last_bm is not None:
                self.swept += abs(wrap(bearing_mark - self.last_bm))
            if not self.rounding:
                desired = bearing_mark
            elif math.degrees(self.swept) < self.round_arc:
                desired = bearing_mark - self.circle_side * math.radians(95)
            else:
                desired = course
            err = wrap(desired - course)
            helm = clamp(self.helm_sign * math.degrees(err) * self.kp,
                         -self.max_helm, self.max_helm)
        self.last_bm = bearing_mark

        awa = abs(math.degrees(wrap(self.wind_from - course)))
        sheet = clamp(awa - self.aoa_opt, 5.0, 85.0)
        if abs(math.degrees(self.roll)) > self.heel_limit:
            sheet = min(85.0, sheet + 15.0)

        self._publish(sheet, helm)

    def _publish(self, sheet_deg, helm_deg):
        arr = VesselCmdArray()
        cmd = VesselCmd()
        cmd.vessel_name = self.vessel
        cmd.cmd_string = json.dumps({
            "mainsail(sheet)": math.radians(sheet_deg),
            "rudder(helm)": math.radians(helm_deg),
        })
        arr.cmds = [cmd]
        self.pub.publish(arr)


def main():
    rclpy.init()
    try:
        rclpy.spin(Helmsman())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
