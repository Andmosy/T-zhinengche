#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Task 1 - autonomous two-T trajectory controller for TurtleBot3 (ROS1).

The node closes the loop on the wheel odometry published by the Gazebo
differential-drive plugin:

    /odom (nav_msgs/Odometry)  ->  controller  ->  /cmd_vel (geometry_msgs/Twist)

Waypoints form two clearly recognizable letter "T" shapes.  Every turn is a
pure in-place rotation, so the ground track only contains straight lines.
The program never reads a keyboard / joystick: it starts as soon as odometry
is available and stops the robot by itself when the last waypoint is reached.

Side outputs for visualization in RViz:
  * /trajectory/path    (nav_msgs/Path)        - the track actually driven
  * /trajectory/markers (visualization_msgs/MarkerArray) - ideal T shapes

The run is also written to ``<repo>/evidence`` as CSV + JSON so that the
achieved accuracy can be assessed objectively.
"""

import csv
import json
import math
import os
import sys
import time
import traceback

import rospy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from trajectory_core import (  # noqa: E402
    BAR_HALF_WIDTH,
    PLAN,
    STEM_HEIGHT,
    T1_SEGMENTS,
    T2_SEGMENTS,
    T2_OFFSET_X,
    TRANSFER_SEGMENTS,
    clamp,
    normalize_angle,
    plan_length,
    quaternion_to_yaw,
    speed_for_distance,
)

REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", ".."))
DEFAULT_OUTPUT_DIR = os.path.join(REPO_ROOT, "evidence")


class TrajectoryTimeout(RuntimeError):
    pass


class TrajectoryController(object):
    def __init__(self):
        self.max_linear = float(rospy.get_param("~max_linear", 0.22))
        self.max_angular = float(rospy.get_param("~max_angular", 1.5))
        self.min_angular = float(rospy.get_param("~min_angular", 0.10))
        self.max_angular_steer = float(rospy.get_param("~max_angular_steer", 0.9))
        self.kp_linear = float(rospy.get_param("~kp_linear", 2.0))
        self.kp_angular = float(rospy.get_param("~kp_angular", 2.5))
        self.kp_heading = float(rospy.get_param("~kp_heading", 1.8))
        self.min_linear = float(rospy.get_param("~min_linear", 0.02))
        self.align_threshold = float(rospy.get_param("~align_threshold", 0.22))
        self.position_tolerance = float(rospy.get_param("~position_tolerance", 0.008))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.015))
        self.settle_time = float(rospy.get_param("~settle_time", 0.25))
        self.hold_after_finish = float(rospy.get_param("~hold_after_finish", 2.0))
        self.control_rate_hz = float(rospy.get_param("~control_rate", 20.0))
        self.odom_timeout = float(rospy.get_param("~odom_timeout", 5.0))
        self.output_dir = str(rospy.get_param("~output_dir", DEFAULT_OUTPUT_DIR))
        self.run_name = str(rospy.get_param("~run_name", "task1"))
        self.record = bool(rospy.get_param("~record", True))

        self.cmd_pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.path_pub = rospy.Publisher("trajectory/path", Path, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(
            "trajectory/markers", MarkerArray, queue_size=1, latch=True
        )
        self.odom_sub = rospy.Subscriber("odom", Odometry, self._odom_cb, queue_size=30)

        self.odom = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received_wall = 0.0
        self.odom_frame = "odom"

        self.origin = None
        self.records = []
        self.path_poses = []
        self.record_enabled = False
        self.t0_sim = 0.0
        self._last_path_pub_wall = 0.0
        self.final_cmd = (0.0, 0.0)
        self.path_length_m = 0.0

    # ------------------------------------------------------------------ odom
    def _odom_cb(self, msg):
        self.odom = msg
        self.odom_received_wall = time.time()
        pose = msg.pose.pose
        self.x = pose.position.x
        self.y = pose.position.y
        q = pose.orientation
        self.yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if msg.header.frame_id:
            self.odom_frame = msg.header.frame_id

    def _odom_fresh(self):
        return self.odom is not None and (time.time() - self.odom_received_wall) < self.odom_timeout

    # --------------------------------------------------------------- command
    def _send(self, v, w):
        """Publish a velocity command and remember the odometry sample."""
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)
        self.final_cmd = (float(v), float(w))
        self._record(v, w)

    def _record(self, v, w):
        if not self.record_enabled:
            return
        t = rospy.Time.now().to_sec() - self.t0_sim
        self.records.append(
            (t, self.x, self.y, self.yaw, float(v), float(w))
        )
        ps = PoseStamped()
        ps.header.frame_id = self.odom_frame
        ps.header.stamp = rospy.Time.now()
        ps.pose = self.odom.pose.pose
        self.path_poses.append(ps)
        now_wall = time.time()
        if now_wall - self._last_path_pub_wall >= 0.1:
            self._publish_path()
            self._last_path_pub_wall = now_wall

    def _publish_path(self):
        msg = Path()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = rospy.Time.now()
        msg.poses = list(self.path_poses)
        self.path_pub.publish(msg)

    def _settle(self, seconds=None):
        """Hold zero velocity for a while so the chassis comes to rest."""
        seconds = self.settle_time if seconds is None else seconds
        rate = rospy.Rate(self.control_rate_hz)
        end = time.time() + seconds
        while not rospy.is_shutdown() and time.time() < end:
            self._send(0.0, 0.0)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    def _emergency_stop(self):
        """Best-effort zero command loop used on errors / shutdown."""
        self.record_enabled = False
        for _ in range(10):
            try:
                msg = Twist()
                self.cmd_pub.publish(msg)
            except Exception:
                break
            time.sleep(0.03)

    # -------------------------------------------------------------- markers
    @staticmethod
    def _color(r, g, b, a=1.0):
        c = ColorRGBA()
        c.r, c.g, c.b, c.a = r, g, b, a
        return c

    def _publish_plan_markers(self, origin):
        ox, oy = origin[0], origin[1]
        markers = []

        def add_segment(seg, idx, color, width=0.035, ns="ideal_T"):
            (x1, y1), (x2, y2) = seg
            m = Marker()
            m.header.frame_id = self.odom_frame
            m.header.stamp = rospy.Time.now()
            m.ns = ns
            m.id = idx
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = width
            m.pose.orientation.w = 1.0
            m.color = color
            pts = []
            for fx, fy in ((x1, y1), (x2, y2)):
                p = Point()
                p.x = ox + fx
                p.y = oy + fy
                p.z = 0.03
                pts.append(p)
            m.points = pts
            markers.append(m)

        idx = 0
        for seg in T1_SEGMENTS:
            add_segment(seg, idx, self._color(0.1, 1.0, 0.2, 0.95))
            idx += 1
        for seg in T2_SEGMENTS:
            add_segment(seg, idx, self._color(0.1, 1.0, 0.2, 0.95))
            idx += 1
        for seg in TRANSFER_SEGMENTS:
            add_segment(seg, idx, self._color(0.55, 0.55, 0.55, 0.45), width=0.018,
                        ns="transfer")
            idx += 1

        for i, (cx, label) in enumerate(((0.0, "T1"), (T2_OFFSET_X, "T2"))):
            m = Marker()
            m.header.frame_id = self.odom_frame
            m.header.stamp = rospy.Time.now()
            m.ns = "labels"
            m.id = i
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            m.pose.position.x = ox + cx
            m.pose.position.y = oy + STEM_HEIGHT + 0.24
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.z = 0.22
            m.color = self._color(0.1, 1.0, 0.2, 1.0)
            m.text = label
            markers.append(m)

        m = Marker()
        m.header.frame_id = self.odom_frame
        m.header.stamp = rospy.Time.now()
        m.ns = "start"
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = ox
        m.pose.position.y = oy
        m.pose.position.z = 0.04
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.06
        m.color = self._color(1.0, 0.6, 0.0, 1.0)
        markers.append(m)

        arr = MarkerArray()
        arr.markers = markers
        self.marker_pub.publish(arr)

    # ------------------------------------------------------------- movement
    def _wait_for_odom(self, timeout=120.0):
        wall_deadline = time.time() + timeout
        while not rospy.is_shutdown() and not self._odom_fresh():
            if time.time() > wall_deadline:
                raise TrajectoryTimeout("no /odom received within %.0fs" % timeout)
            time.sleep(0.05)

    def _turn_to(self, target_yaw, label, timeout=25.0):
        """Rotate in place until the odom yaw matches target_yaw."""
        wall_deadline = time.time() + timeout
        rate = rospy.Rate(self.control_rate_hz)
        for attempt in range(3):
            err = normalize_angle(target_yaw - self.yaw)
            if abs(err) <= self.heading_tolerance:
                return
            while not rospy.is_shutdown():
                if not self._odom_fresh():
                    raise TrajectoryTimeout("odometry became stale while turning (%s)" % label)
                err = normalize_angle(target_yaw - self.yaw)
                if abs(err) <= self.heading_tolerance:
                    break
                if time.time() > wall_deadline:
                    raise TrajectoryTimeout("turn timeout: %s err=%.3f" % (label, err))
                w = clamp(self.kp_angular * err, -self.max_angular, self.max_angular)
                if abs(w) < self.min_angular:
                    w = math.copysign(min(self.min_angular, self.max_angular), err)
                self._send(0.0, w)
                try:
                    rate.sleep()
                except rospy.ROSInterruptException:
                    raise
            self._send(0.0, 0.0)
            self._settle()
            err = normalize_angle(target_yaw - self.yaw)
            rospy.loginfo(
                "  turn%s %-42s target=%+.3f now=%+.3f err=%+.4f",
                "" if attempt == 0 else "-refine%d" % attempt, label,
                target_yaw, self.yaw, err,
            )
            if abs(err) <= self.heading_tolerance:
                return
        if abs(normalize_angle(target_yaw - self.yaw)) > 0.08:
            raise TrajectoryTimeout(
                "could not align heading for %s (err=%.3f)" % (label, err)
            )

    def _drive_to(self, tx, ty, label, timeout=None):
        """Drive a straight closed-loop leg to (tx, ty)."""
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if timeout is None:
            timeout = max(20.0, dist / max(self.max_linear, 0.01) * 6.0 + 10.0)
        wall_deadline = time.time() + timeout
        rate = rospy.Rate(self.control_rate_hz)
        started = time.time()
        while not rospy.is_shutdown():
            if not self._odom_fresh():
                raise TrajectoryTimeout("odometry became stale while driving (%s)" % label)
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= self.position_tolerance:
                break
            if time.time() > wall_deadline:
                raise TrajectoryTimeout(
                    "drive timeout: %s remaining=%.3f" % (label, dist)
                )
            desired_yaw = math.atan2(dy, dx)
            err = normalize_angle(desired_yaw - self.yaw)
            if abs(err) > self.align_threshold:
                # Misaligned: do not translate, turn on the spot first.
                w = clamp(self.kp_angular * err, -self.max_angular, self.max_angular)
                if abs(w) < self.min_angular:
                    w = math.copysign(min(self.min_angular, self.max_angular), err)
                self._send(0.0, w)
            else:
                v = min(self.max_linear, max(self.min_linear, self.kp_linear * dist))
                # Slow down a little when the heading correction is large.
                v *= max(0.35, math.cos(err))
                w = clamp(
                    self.kp_heading * err, -self.max_angular_steer, self.max_angular_steer
                )
                self._send(v, w)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                raise
        self._send(0.0, 0.0)
        self._settle()
        rospy.loginfo(
            "  leg %-46s -> target (%.3f, %.3f) remaining=%.4f m  (%.1fs)",
            label, tx, ty, math.hypot(tx - self.x, ty - self.y), time.time() - started,
        )

    # ------------------------------------------------------------------ run
    def run(self):
        self._wait_for_odom()
        rospy.loginfo("Task 1: odometry ready at (%.3f, %.3f, yaw %.3f). Settling...",
                      self.x, self.y, self.yaw)
        self._settle(seconds=1.0)

        origin = (self.x, self.y)
        yaw0 = self.yaw
        self.origin = origin
        self._publish_plan_markers(origin)
        rospy.loginfo("Origin captured: (%.4f, %.4f, yaw %.4f).", origin[0], origin[1], yaw0)
        rospy.loginfo("Plan: %d waypoints, %.2f m of commanded straight-line travel.",
                      len(PLAN), plan_length())

        self.t0_sim = rospy.Time.now().to_sec()
        self.record_enabled = True
        self._record(0.0, 0.0)
        self._publish_path()

        started_wall = time.time()
        for index, (label, dx, dy) in enumerate(PLAN, start=1):
            if rospy.is_shutdown():
                raise TrajectoryTimeout("shutdown requested")
            tx, ty = origin[0] + dx, origin[1] + dy
            remaining = math.hypot(tx - self.x, ty - self.y)
            rospy.loginfo("[%02d/%02d] %s | target (%.3f, %.3f) remaining %.3f m",
                          index, len(PLAN), label, tx, ty, remaining)
            if remaining > self.position_tolerance:
                desired_yaw = math.atan2(ty - self.y, tx - self.x)
                if abs(normalize_angle(desired_yaw - self.yaw)) > self.heading_tolerance:
                    self._turn_to(desired_yaw, label)
                self._drive_to(tx, ty, label)
            self._publish_path()

        # ---------------- all waypoints reached -------------------------------
        self._send(0.0, 0.0)
        self.record_enabled = False
        finish_pose = {"x": self.x, "y": self.y, "yaw": self.yaw}
        sim_duration = rospy.Time.now().to_sec() - self.t0_sim
        wall_duration = time.time() - started_wall
        self._publish_path()
        self._publish_plan_markers(origin)

        # Hold zero velocity and verify the chassis really stays still.
        self._hold_and_verify_stop(self.hold_after_finish)
        post_disp = self._last_post_displacement

        self.path_length_m = 0.0
        for a, b in zip(self.records[:-1], self.records[1:]):
            self.path_length_m += math.hypot(b[1] - a[1], b[2] - a[2])

        summary = {
            "task": "task1_two_T_trajectory",
            "success": True,
            "run_name": self.run_name,
            "start_odom": {"x": origin[0], "y": origin[1], "yaw": yaw0},
            "final_pose": finish_pose,
            "sim_duration_sec": sim_duration,
            "wall_duration_sec": wall_duration,
            "plan_length_m": plan_length(),
            "driven_length_m": self.path_length_m,
            "samples": len(self.records),
            "final_cmd_linear_x": 0.0,
            "final_cmd_angular_z": 0.0,
            "post_finish_displacement_m": post_disp,
            "stopped_after_finish": bool(post_disp < 0.01),
            "plan": [{"label": l, "dx": dx, "dy": dy} for l, dx, dy in PLAN],
            "geometry": {
                "stem_height_m": STEM_HEIGHT,
                "bar_half_width_m": BAR_HALF_WIDTH,
                "second_T_offset_x_m": T2_OFFSET_X,
            },
        }
        self._save(summary)
        rospy.loginfo(
            "TRAJECTORY COMPLETE: two T shapes drawn in %.1fs (%.1fs wall); "
            "driven %.2f m; post-finish displacement %.4f m; robot stopped.",
            sim_duration, wall_duration, self.path_length_m, post_disp,
        )
        rospy.signal_shutdown("task1 trajectory finished")

    def _hold_and_verify_stop(self, seconds):
        """Publish zero twist for `seconds`, then measure any residual drift."""
        px, py = self.x, self.y
        rate = rospy.Rate(self.control_rate_hz)
        end = time.time() + seconds
        while not rospy.is_shutdown() and time.time() < end:
            msg = Twist()
            self.cmd_pub.publish(msg)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break
        self._last_post_displacement = math.hypot(self.x - px, self.y - py)

    # ------------------------------------------------------------- evidence
    def _save(self, summary):
        if not self.record:
            return
        try:
            os.makedirs(self.output_dir, exist_ok=True)
            csv_path = os.path.join(self.output_dir, self.run_name + "_trajectory.csv")
            with open(csv_path, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["t", "x", "y", "yaw", "v_cmd", "w_cmd"])
                for row in self.records:
                    writer.writerow(["%.4f" % row[0], "%.6f" % row[1], "%.6f" % row[2],
                                     "%.6f" % row[3], "%.4f" % row[4], "%.4f" % row[5]])
            json_path = os.path.join(self.output_dir, self.run_name + "_summary.json")
            with open(json_path, "w") as f:
                json.dump(summary, f, indent=2, ensure_ascii=False)
            rospy.loginfo("Evidence written: %s, %s", csv_path, json_path)
        except Exception:
            rospy.logerr("Could not write evidence:\n%s", traceback.format_exc())

    def shutdown(self):
        self._emergency_stop()


def main():
    rospy.init_node("trajectory_control")
    controller = TrajectoryController()
    rospy.on_shutdown(controller.shutdown)
    try:
        controller.run()
        return 0
    except rospy.ROSInterruptException:
        controller.shutdown()
        return 0
    except Exception as exc:  # noqa: BLE001 - report any controller failure
        rospy.logerr("Trajectory control failed: %s\n%s", exc, traceback.format_exc())
        controller._emergency_stop()
        try:
            controller._save({
                "task": "task1_two_T_trajectory",
                "run_name": controller.run_name,
                "success": False,
                "error": str(exc),
                "final_pose": {"x": controller.x, "y": controller.y, "yaw": controller.yaw},
            })
        except Exception:
            pass
        return 1


if __name__ == "__main__":
    sys.exit(main())
