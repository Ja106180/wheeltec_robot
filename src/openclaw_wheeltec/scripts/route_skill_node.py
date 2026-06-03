#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Ackermann Patrol Node v4 - Pure cmd_vel, NO move_base for any waypoint.
All points use direct heading P-controller. Final point stops within tolerance.
"""
import rospy
import json
import math
import tf
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String as StringMsg
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse


def normalize_angle(a):
    while a > math.pi:  a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a


class AckermannRouteNode(object):
    def __init__(self):
        rospy.init_node('route_skill_node')

        self.cruise_speed    = rospy.get_param('~cruise_speed', 0.18)
        self.min_turn_radius = rospy.get_param('~min_turn_radius', 1.2)
        self.glide_radius    = rospy.get_param('~glide_radius', 0.5)
        self.stop_radius     = rospy.get_param('~stop_radius', 0.25)
        self.obstacle_dist   = rospy.get_param('~obstacle_stop_dist', 0.45)
        self.kp              = rospy.get_param('~kp_angular', 2.0)

        self.active_route_data = None
        self.robot_x = self.robot_y = self.robot_yaw = 0.0
        self.pose_ok = False
        self.obstacle_ahead = False

        self.tf_listener = tf.TransformListener()
        self.cmd_pub  = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self._route_cb)
        self.scan_sub  = rospy.Subscriber('/scan', LaserScan, self._scan_cb)
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self._handle)

        rospy.loginfo("Ackermann Route Node v4 ready. cruise=%.2f glide=%.2f stop=%.2f",
                      self.cruise_speed, self.glide_radius, self.stop_radius)

    def _route_cb(self, msg):
        try: self.active_route_data = json.loads(msg.data)
        except: pass

    def _scan_cb(self, msg):
        n = len(msg.ranges)
        if n == 0: return
        c = n // 2
        half = max(1, int(n * 30.0 / 360.0))
        self.obstacle_ahead = any(
            msg.range_min < msg.ranges[i] < self.obstacle_dist
            for i in range(max(0, c - half), min(n, c + half))
        )

    def _update_pose(self):
        try:
            t, r = self.tf_listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
            self.robot_x, self.robot_y = t[0], t[1]
            self.robot_yaw = math.atan2(
                2.0 * (r[3] * r[2] + r[0] * r[1]),
                1.0 - 2.0 * (r[1]**2 + r[2]**2))
            self.pose_ok = True
        except:
            pass

    def _drive_to(self, tx, ty, is_final, label):
        """Drive toward (tx,ty). Glide through if not final, stop precisely if final."""
        rate = rospy.Rate(20)
        threshold = self.stop_radius if is_final else self.glide_radius
        cmd = Twist()

        while not rospy.is_shutdown():
            self._update_pose()
            if not self.pose_ok:
                rate.sleep()
                continue

            dx = tx - self.robot_x
            dy = ty - self.robot_y
            dist = math.sqrt(dx*dx + dy*dy)
            
            # Heading error
            target_yaw = math.atan2(dy, dx)
            err = normalize_angle(target_yaw - self.robot_yaw)
            
            # Overshoot protection: if close but target is behind (>90 deg), consider reached
            overshot = (dist < 1.0 and abs(err) > math.pi / 2.0)

            if dist < threshold or overshot:
                if is_final:
                    # Send multiple stop commands to ensure STM32 catches it and centers wheels
                    for _ in range(5):
                        self.cmd_pub.publish(Twist())  # x=0, z=0 (centers steering)
                        rospy.sleep(0.1)
                    rospy.loginfo("===== V5 PYTHON PURE PURSUIT: FINAL POINT REACHED & STOPPED =====")
                rospy.loginfo("[%s] Reached (%.2fm, Overshoot: %s). %s",
                              label, dist, overshot, "STOPPED" if is_final else "GLIDE")
                return True

            # Ackermann: max angular velocity = speed / min_turning_radius
            max_omega = self.cruise_speed / self.min_turn_radius
            steer = max(-max_omega, min(max_omega, self.kp * err))

            # Ackermann: NEVER slow down when turning! Only maintain cruise speed.
            speed = self.cruise_speed

            if self.obstacle_ahead:
                speed = 0.0
                steer = 0.0

            cmd.linear.x = speed
            cmd.angular.z = steer
            self.cmd_pub.publish(cmd)
            rate.sleep()

        return False

    def _handle(self, req):
        gid = req.goal_name.lower().strip()
        if not self.active_route_data:
            return ExecuteGoalResponse(success=False, message="No route loaded.")

        goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == gid:
                goal = g
                break
        if not goal:
            return ExecuteGoalResponse(success=False, message="Goal not found.")

        pts = list(goal.get('waypoints', [])) + [goal.get('pose')]
        total = len(pts)
        rospy.loginfo("=== Route '%s': %d points ===", gid.upper(), total)

        for i, pt in enumerate(pts):
            is_final = (i == total - 1)
            label = "FINAL" if is_final else "WP-%d" % (i+1)
            ok = self._drive_to(pt['x'], pt['y'], is_final, label)
            if not ok:
                self.cmd_pub.publish(Twist())
                return ExecuteGoalResponse(success=False, message="Interrupted at %s" % label)

        return ExecuteGoalResponse(success=True, message="Done: %s" % gid.upper())


if __name__ == '__main__':
    AckermannRouteNode()
    rospy.spin()
