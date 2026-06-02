#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Industrial-Grade Ackermann Patrol Navigation Node
==================================================
For WHEELTEC top_akm_bs Ackermann-steering robot.

Architecture:
  - Intermediate waypoints are "pass-through" guidance points, NOT destinations.
  - Only the final goal is a real destination where the robot must stop.
  - When approaching an intermediate waypoint within glide_radius,
    the current goal is EXPLICITLY CANCELED and the next goal is sent immediately.
    This prevents move_base from entering its "slow down and align orientation" phase,
    which causes the disastrous reversing/parallel-parking behavior on Ackermann cars.
  - All intermediate waypoint orientations are calculated as tangent vectors
    pointing toward the next point, producing smooth arc trajectories.

Key Parameters (configurable via rosparam):
  ~glide_radius         (float, default 0.8)   Meters. Cancel & advance when this close to a waypoint.
  ~final_goal_timeout   (float, default 120.0)  Seconds. Max wait time for final goal arrival.
  ~check_rate           (float, default 20.0)   Hz. Proximity check frequency. Higher = more responsive.
"""

import rospy
import actionlib
import json
import math
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry
from std_msgs.msg import String as StringMsg
from actionlib_msgs.msg import GoalID
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse


class AckermannRouteNode(object):
    """Industrial waypoint navigator for Ackermann-steering robots."""

    def __init__(self):
        rospy.init_node('route_skill_node')

        # --- Tunable Parameters ---
        self.glide_radius = rospy.get_param('~glide_radius', 0.8)
        self.final_goal_timeout = rospy.get_param('~final_goal_timeout', 120.0)
        self.check_rate = rospy.get_param('~check_rate', 20.0)

        # --- State ---
        self.active_route_data = None
        self.current_x = 0.0
        self.current_y = 0.0
        self.pose_received = False

        # --- ROS Interfaces ---
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self._odom_cb)
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self._route_cb)
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self._handle_execute)

        rospy.loginfo("=== Ackermann Route Node Ready ===")
        rospy.loginfo("  glide_radius=%.2fm  check_rate=%.0fHz  final_timeout=%.0fs",
                      self.glide_radius, self.check_rate, self.final_goal_timeout)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _odom_cb(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.pose_received = True

    def _route_cb(self, msg):
        try:
            self.active_route_data = json.loads(msg.data)
            rospy.loginfo("Route data synced: %d goals",
                          len(self.active_route_data.get('goals', [])))
        except Exception as e:
            rospy.logerr("Failed to parse route JSON: %s", str(e))

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _yaw_to_quat(yaw):
        """Convert yaw (rad) to quaternion (qx, qy, qz, qw)."""
        return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)

    @staticmethod
    def _calc_yaw(p1, p2):
        """Calculate heading from point p1 toward point p2."""
        return math.atan2(p2['y'] - p1['y'], p2['x'] - p1['x'])

    def _dist_to(self, target):
        """Euclidean distance from current robot position to target dict."""
        dx = self.current_x - target['x']
        dy = self.current_y - target['y']
        return math.sqrt(dx * dx + dy * dy)

    def _cancel_current_goal(self):
        """Actively cancel the current move_base goal to stop alignment behavior."""
        self.move_base.cancel_goal()
        # Also publish an empty GoalID to /move_base/cancel as a safety net
        self.cancel_pub.publish(GoalID())

    def _send_nav_goal(self, x, y, qx, qy, qz, qw):
        """Build and send a MoveBaseGoal."""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = 0.0
        goal.target_pose.pose.orientation.x = qx
        goal.target_pose.pose.orientation.y = qy
        goal.target_pose.pose.orientation.z = qz
        goal.target_pose.pose.orientation.w = qw
        self.move_base.send_goal(goal)

    # ------------------------------------------------------------------
    # Main Navigation Logic
    # ------------------------------------------------------------------
    def _handle_execute(self, req):
        goal_id = req.goal_name.lower().strip()

        # --- Validate ---
        if self.active_route_data is None:
            return ExecuteGoalResponse(success=False, message="No route loaded.")

        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break

        if target_goal is None:
            return ExecuteGoalResponse(success=False,
                                       message="Goal '%s' not found in route." % goal_id)

        if not self.pose_received:
            return ExecuteGoalResponse(success=False,
                                       message="No odometry received yet. Is the robot running?")

        # --- Build point sequence: [waypoint_0, waypoint_1, ..., final_goal] ---
        waypoints = target_goal.get('waypoints', [])
        final_pose = target_goal.get('pose')
        all_points = list(waypoints) + [final_pose]
        total = len(all_points)

        rospy.loginfo("========================================")
        rospy.loginfo("Executing goal '%s': %d waypoints + 1 final = %d total points",
                      goal_id.upper(), len(waypoints), total)
        rospy.loginfo("========================================")

        # --- Wait for move_base server ---
        if not self.move_base.wait_for_server(rospy.Duration(5.0)):
            return ExecuteGoalResponse(success=False,
                                       message="move_base action server not available.")

        # --- Navigate through each point ---
        for i, point in enumerate(all_points):
            is_final = (i == total - 1)

            # ===== ORIENTATION STRATEGY =====
            if is_final:
                # Final goal: use user-defined orientation
                qx = point.get('qx', 0.0)
                qy = point.get('qy', 0.0)
                qz = point.get('qz', 0.0)
                qw = point.get('qw', 1.0)
                label = "FINAL"
            else:
                # Intermediate waypoint: compute tangent toward next point
                next_pt = all_points[i + 1]
                yaw = self._calc_yaw(point, next_pt)
                qx, qy, qz, qw = self._yaw_to_quat(yaw)
                label = "WP-%d" % (i + 1)
                rospy.loginfo("[%s] Tangent yaw = %.1f deg (toward next point)",
                              label, math.degrees(yaw))

            # ===== SEND GOAL =====
            rospy.loginfo("[%s] >> Sending goal (%.2f, %.2f)", label, point['x'], point['y'])
            self._send_nav_goal(point['x'], point['y'], qx, qy, qz, qw)

            if is_final:
                # ===== FINAL GOAL: wait properly with timeout =====
                finished = self.move_base.wait_for_result(
                    rospy.Duration(self.final_goal_timeout))

                if not finished:
                    self._cancel_current_goal()
                    return ExecuteGoalResponse(
                        success=False,
                        message="Final goal timed out after %.0fs." % self.final_goal_timeout)

                state = self.move_base.get_state()
                if state == actionlib.GoalStatus.SUCCEEDED:
                    rospy.loginfo("=== FINAL GOAL REACHED: %s ===", goal_id.upper())
                else:
                    return ExecuteGoalResponse(
                        success=False,
                        message="Final goal failed (move_base state=%d)." % state)
            else:
                # ===== INTERMEDIATE WAYPOINT: glide through, never stop =====
                rate = rospy.Rate(self.check_rate)

                while not rospy.is_shutdown():
                    state = self.move_base.get_state()

                    # If move_base already finished (succeeded/aborted/rejected), just move on
                    if state in (actionlib.GoalStatus.SUCCEEDED,
                                 actionlib.GoalStatus.ABORTED,
                                 actionlib.GoalStatus.REJECTED,
                                 actionlib.GoalStatus.PREEMPTED):
                        rospy.loginfo("[%s] move_base state=%d, advancing.", label, state)
                        break

                    # === THE KEY TO SMOOTH PATROL ===
                    # Check proximity and CANCEL before move_base starts alignment
                    dist = self._dist_to(point)
                    if dist < self.glide_radius:
                        self._cancel_current_goal()
                        rospy.loginfo("[%s] GLIDE! dist=%.2fm < %.2fm. "
                                      "Canceled goal, advancing to next point.",
                                      label, dist, self.glide_radius)
                        rospy.sleep(0.05)  # Brief pause for cancel to propagate
                        break

                    rate.sleep()

        return ExecuteGoalResponse(
            success=True,
            message="Route completed: %s" % goal_id.upper())


if __name__ == '__main__':
    node = AckermannRouteNode()
    rospy.spin()
