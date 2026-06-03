#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Industrial Ackermann Patrol Navigation Node (v3)
=================================================
Hybrid architecture:
  - Intermediate waypoints: DIRECT cmd_vel control (pure pursuit heading controller)
    * No move_base involvement = no orientation alignment = no reversing
    * Simple P-controller: steer toward target, maintain forward speed
    * Smooth curves, zero stopping, zero reversing
  - Final goal: move_base for precise arrival with obstacle avoidance

For WHEELTEC top_akm_bs Ackermann-steering robot.
"""

import rospy
import actionlib
import json
import math
import tf
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String as StringMsg
from actionlib_msgs.msg import GoalID
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse


def normalize_angle(a):
    """Normalize angle to [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class AckermannRouteNode(object):

    def __init__(self):
        rospy.init_node('route_skill_node')

        # --- Patrol Parameters ---
        self.cruise_speed = rospy.get_param('~cruise_speed', 0.18)
        self.kp_angular = rospy.get_param('~kp_angular', 1.2)
        self.max_angular = rospy.get_param('~max_angular', 0.35)
        self.glide_radius = rospy.get_param('~glide_radius', 0.6)
        self.obstacle_stop_dist = rospy.get_param('~obstacle_stop_dist', 0.45)
        self.final_goal_timeout = rospy.get_param('~final_goal_timeout', 120.0)

        # --- State ---
        self.active_route_data = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.pose_valid = False
        self.obstacle_ahead = False

        # --- TF Listener ---
        self.tf_listener = tf.TransformListener()

        # --- Publishers ---
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)

        # --- Subscribers ---
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self._route_cb)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self._scan_cb)

        # --- move_base (only for final goal) ---
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)

        # --- Service ---
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self._handle_execute)

        rospy.loginfo("=== Ackermann Route Node v3 (Hybrid) ===")
        rospy.loginfo("  cruise=%.2fm/s  kp=%.1f  glide=%.2fm  obstacle_stop=%.2fm",
                      self.cruise_speed, self.kp_angular, self.glide_radius, self.obstacle_stop_dist)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _route_cb(self, msg):
        try:
            self.active_route_data = json.loads(msg.data)
        except Exception as e:
            rospy.logerr("Route parse error: %s", str(e))

    def _scan_cb(self, msg):
        """Check for obstacles in a 60-degree forward cone."""
        n = len(msg.ranges)
        if n == 0:
            return
        center = n // 2
        # Check ~30 degrees each side of center
        cone_half = max(1, int(n * 30.0 / 360.0))
        start = max(0, center - cone_half)
        end = min(n, center + cone_half)

        blocked = False
        for i in range(start, end):
            r = msg.ranges[i]
            if msg.range_min < r < self.obstacle_stop_dist:
                blocked = True
                break
        self.obstacle_ahead = blocked

    # ------------------------------------------------------------------
    # Robot Pose from TF (map frame)
    # ------------------------------------------------------------------
    def _update_pose(self):
        """Get robot pose in map frame via TF."""
        try:
            (trans, rot) = self.tf_listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
            self.robot_x = trans[0]
            self.robot_y = trans[1]
            # Extract yaw from quaternion
            siny = 2.0 * (rot[3] * rot[2] + rot[0] * rot[1])
            cosy = 1.0 - 2.0 * (rot[1] * rot[1] + rot[2] * rot[2])
            self.robot_yaw = math.atan2(siny, cosy)
            self.pose_valid = True
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            pass  # Keep last known pose

    def _dist_to(self, x, y):
        return math.sqrt((self.robot_x - x) ** 2 + (self.robot_y - y) ** 2)

    # ------------------------------------------------------------------
    # Direct cmd_vel navigation (for intermediate waypoints)
    # ------------------------------------------------------------------
    def _drive_to_waypoint(self, wx, wy, label):
        """
        Drive toward (wx, wy) using a simple heading P-controller.
        Returns True when within glide_radius. Never stops, never reverses.
        """
        rate = rospy.Rate(20)
        cmd = Twist()

        rospy.loginfo("[%s] Direct drive to (%.2f, %.2f), glide_radius=%.2fm",
                      label, wx, wy, self.glide_radius)

        while not rospy.is_shutdown():
            self._update_pose()
            if not self.pose_valid:
                rate.sleep()
                continue

            dist = self._dist_to(wx, wy)

            # --- Glide: close enough, advance to next ---
            if dist < self.glide_radius:
                rospy.loginfo("[%s] GLIDE at %.2fm. Advancing!", label, dist)
                return True

            # --- Heading controller ---
            target_yaw = math.atan2(wy - self.robot_y, wx - self.robot_x)
            heading_error = normalize_angle(target_yaw - self.robot_yaw)

            # Steering: proportional to heading error, clamped
            steer = self.kp_angular * heading_error
            steer = max(-self.max_angular, min(self.max_angular, steer))

            # Speed: reduce when turning hard, ALWAYS forward
            turn_ratio = abs(heading_error) / math.pi
            speed = self.cruise_speed * max(0.3, 1.0 - turn_ratio)

            # --- Obstacle safety ---
            if self.obstacle_ahead:
                speed = 0.0
                steer = 0.0

            cmd.linear.x = speed
            cmd.angular.z = steer
            self.cmd_pub.publish(cmd)
            rate.sleep()

        return False

    def _stop_robot(self):
        """Publish zero velocity."""
        self.cmd_pub.publish(Twist())

    # ------------------------------------------------------------------
    # Main Execution
    # ------------------------------------------------------------------
    def _handle_execute(self, req):
        goal_id = req.goal_name.lower().strip()

        if self.active_route_data is None:
            return ExecuteGoalResponse(success=False, message="No route loaded.")

        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break

        if target_goal is None:
            return ExecuteGoalResponse(success=False, message="Goal '%s' not found." % goal_id)

        waypoints = target_goal.get('waypoints', [])
        final_pose = target_goal.get('pose')
        total_wp = len(waypoints)

        rospy.loginfo("========================================")
        rospy.loginfo("Executing '%s': %d waypoints + 1 final goal", goal_id.upper(), total_wp)
        rospy.loginfo("========================================")

        # --- Cancel any existing move_base goal ---
        self.cancel_pub.publish(GoalID())
        rospy.sleep(0.1)

        # === PHASE 1: Intermediate waypoints via direct cmd_vel ===
        for i, wp in enumerate(waypoints):
            label = "WP-%d/%d" % (i + 1, total_wp)
            ok = self._drive_to_waypoint(wp['x'], wp['y'], label)
            if not ok:
                self._stop_robot()
                return ExecuteGoalResponse(success=False, message="Interrupted at %s" % label)

        # === PHASE 2: Final goal via move_base ===
        rospy.loginfo("[FINAL] Switching to move_base for precise arrival at (%.2f, %.2f)",
                      final_pose['x'], final_pose['y'])

        # Stop direct control before handing off to move_base
        self._stop_robot()
        rospy.sleep(0.1)

        if not self.move_base.wait_for_server(rospy.Duration(5.0)):
            return ExecuteGoalResponse(success=False, message="move_base not available.")

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = final_pose['x']
        goal.target_pose.pose.position.y = final_pose['y']
        goal.target_pose.pose.orientation.x = final_pose.get('qx', 0.0)
        goal.target_pose.pose.orientation.y = final_pose.get('qy', 0.0)
        goal.target_pose.pose.orientation.z = final_pose.get('qz', 0.0)
        goal.target_pose.pose.orientation.w = final_pose.get('qw', 1.0)

        self.move_base.send_goal(goal)
        finished = self.move_base.wait_for_result(rospy.Duration(self.final_goal_timeout))

        if not finished:
            self.move_base.cancel_goal()
            return ExecuteGoalResponse(success=False, message="Final goal timed out.")

        state = self.move_base.get_state()
        if state == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("=== ROUTE COMPLETE: %s ===", goal_id.upper())
            return ExecuteGoalResponse(success=True, message="Route completed: %s" % goal_id.upper())
        else:
            return ExecuteGoalResponse(success=False, message="Final goal failed (state=%d)." % state)


if __name__ == '__main__':
    node = AckermannRouteNode()
    rospy.spin()
