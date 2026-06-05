#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Ackermann Patrol Node v6 - TEB with Glide Preemption
Combines TEB obstacle avoidance/reversing with continuous gliding at intermediate points.
"""
import rospy
import json
import math
import tf
import actionlib
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalID, GoalStatus
from std_msgs.msg import String as StringMsg
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse


class AckermannRouteNode(object):
    def __init__(self):
        rospy.init_node('route_skill_node')

        self.glide_radius = rospy.get_param('~glide_radius', 0.8)
        self.stop_radius = rospy.get_param('~stop_radius', 0.6)
        self.active_route_data = None
        self.robot_x = self.robot_y = self.robot_yaw = 0.0
        self.pose_ok = False

        self.tf_listener = tf.TransformListener()
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self._route_cb)
        self.cancel_pub = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self._handle)

        rospy.loginfo("Ackermann Route Node v6 (TEB Glide Preemption) ready. glide=%.2f", self.glide_radius)

    def _route_cb(self, msg):
        try: self.active_route_data = json.loads(msg.data)
        except: pass

    def _update_pose(self):
        try:
            t, r = self.tf_listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
            self.robot_x, self.robot_y = t[0], t[1]
            self.pose_ok = True
        except:
            pass

    def _handle(self, req):
        gid = req.goal_name.lower().strip()
        if not self.active_route_data:
            return ExecuteGoalResponse(success=False, message="No route loaded.")

        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == gid:
                target_goal = g
                break
        if not target_goal:
            return ExecuteGoalResponse(success=False, message="Goal not found.")

        pts = list(target_goal.get('waypoints', [])) + [target_goal.get('pose')]
        total = len(pts)
        rospy.loginfo("=== Route '%s': %d points ===", gid.upper(), total)

        self.cancel_pub.publish(GoalID())
        rospy.sleep(0.1)

        if not self.move_base.wait_for_server(rospy.Duration(5.0)):
            return ExecuteGoalResponse(success=False, message="move_base not available.")

        for i, pt in enumerate(pts):
            is_final = (i == total - 1)
            label = "FINAL" if is_final else "WP-%d" % (i+1)
            
            # Calculate Tangent Orientation for intermediate points
            if not is_final:
                next_pt = pts[i+1]
                yaw = math.atan2(next_pt['y'] - pt['y'], next_pt['x'] - pt['x'])
                q = tf.transformations.quaternion_from_euler(0, 0, yaw)
            else:
                q = [pt.get('qx', 0), pt.get('qy', 0), pt.get('qz', 0), pt.get('qw', 1)]

            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = 'map'
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = pt['x']
            goal.target_pose.pose.position.y = pt['y']
            goal.target_pose.pose.orientation.x = q[0]
            goal.target_pose.pose.orientation.y = q[1]
            goal.target_pose.pose.orientation.z = q[2]
            goal.target_pose.pose.orientation.w = q[3]

            rospy.loginfo("[%s] Sending goal: (%.2f, %.2f)", label, pt['x'], pt['y'])
            self.move_base.send_goal(goal)

            rate = rospy.Rate(10)
            interrupted = False
            
            while not rospy.is_shutdown():
                state = self.move_base.get_state()
                
                # If move_base aborted/succeeded early
                if state in [GoalStatus.SUCCEEDED, GoalStatus.ABORTED, GoalStatus.REJECTED]:
                    if state != GoalStatus.SUCCEEDED:
                        rospy.logwarn("[%s] move_base failed with state %d", label, state)
                        return ExecuteGoalResponse(success=False, message="move_base failed")
                    break

                self._update_pose()
                if self.pose_ok:
                    dist = math.hypot(pt['x'] - self.robot_x, pt['y'] - self.robot_y)
                    
                    # GLIDE PREEMPTION: If intermediate, preempt when close
                    if not is_final and dist < self.glide_radius:
                        rospy.loginfo("[%s] Glide threshold reached (%.2fm). Preempting to next point!", label, dist)
                        interrupted = True
                        break
                    
                    # FINAL STOP PREEMPTION: Ignore TEB's posture alignment and force stop
                    if is_final and dist < self.stop_radius:
                        rospy.loginfo("[%s] Final threshold reached (%.2fm). Force stopping!", label, dist)
                        self.cancel_pub.publish(GoalID())
                        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
                        for _ in range(5):
                            self.cmd_pub.publish(Twist())
                            rospy.sleep(0.1)
                        interrupted = True
                        break

                rate.sleep()

            # If it was an intermediate point and we reached it naturally (or preempted)
            # The loop continues to the next point, sending the new goal, which preempts the old one!

        rospy.loginfo("===== V6 TEB PATROL: ROUTE COMPLETE =====")
        return ExecuteGoalResponse(success=True, message="Done: %s" % gid.upper())


if __name__ == '__main__':
    AckermannRouteNode()
    rospy.spin()
