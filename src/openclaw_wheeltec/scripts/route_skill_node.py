#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import json
import math
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String as StringMsg
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse

class RouteSkillNode:
    def __init__(self):
        rospy.init_node('route_skill_node')
        
        self.active_route_data = None
        self.current_pose = None
        
        # MoveBase Action Client
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        
        # Subscriber for Odometry to calculate distance to waypoints
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        
        # Service
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self.handle_execute_goal)
        
        # Subscriber for real-time route syncing
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self.route_callback)
        
        rospy.loginfo("Route Skill Node Ready with Smooth Waypoint Gliding.")

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose

    def route_callback(self, msg):
        try:
            self.active_route_data = json.loads(msg.data)
        except Exception as e:
            rospy.logerr("Failed to sync route data: %s", str(e))

    def handle_execute_goal(self, req):
        goal_id = req.goal_name.lower().strip()
        if self.active_route_data is None:
            return ExecuteGoalResponse(success=False, message="No route loaded in memory.")

        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break
        
        if not target_goal:
            return ExecuteGoalResponse(success=False, message="Goal not found.")

        # Execute Waypoints then Final Goal
        pose_sequence = []
        for wp in target_goal.get('waypoints', []):
            pose_sequence.append({'data': wp, 'is_final': False})
        pose_sequence.append({'data': target_goal.get('pose'), 'is_final': True})

        total = len(pose_sequence)
        for i, step in enumerate(pose_sequence):
            p_data = step['data']
            is_final = step['is_final']
            label = "Final Goal" if is_final else "Waypoint {}".format(i+1)
            
            # Determine Target Orientation
            qx = p_data.get('qx', 0.0)
            qy = p_data.get('qy', 0.0)
            qz = p_data.get('qz', 0.0)
            qw = p_data.get('qw', 1.0)
            
            # For Ackermann cars, intermediate waypoints must not force a specific orientation,
            # otherwise the planner will execute reversing/parallel parking maneuvers to align.
            try:
                from dynamic_reconfigure.srv import Reconfigure, ReconfigureRequest
                from dynamic_reconfigure.msg import DoubleParameter
                client = rospy.ServiceProxy('/move_base/TebLocalPlannerROS/set_parameters', Reconfigure)
                req = ReconfigureRequest()
                param = DoubleParameter()
                param.name = "yaw_goal_tolerance"
                param.value = 0.4 if is_final else 6.28
                req.config.doubles.append(param)
                client(req)
                rospy.loginfo("Set yaw_goal_tolerance to %.2f for %s", param.value, label)
            except Exception as e:
                rospy.logwarn("Failed to set TEB yaw tolerance: %s", str(e))

            rospy.loginfo("[%d/%d] Targeting %s...", i+1, total, label)
            
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = "map"
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = p_data['x']
            goal.target_pose.pose.position.y = p_data['y']
            goal.target_pose.pose.orientation.x = qx
            goal.target_pose.pose.orientation.y = qy
            goal.target_pose.pose.orientation.z = qz
            goal.target_pose.pose.orientation.w = qw

            self.move_base.send_goal(goal)

            if is_final:
                # For the final goal, wait until perfectly arrived
                self.move_base.wait_for_result()
                if self.move_base.get_state() != actionlib.GoalStatus.SUCCEEDED:
                    return ExecuteGoalResponse(success=False, message="Final arrival failed.")
            else:
                # For intermediate waypoints, use 'Gliding' logic: 
                # If we get within 0.65m, skip to the next to keep momentum without stopping.
                rate = rospy.Rate(10)
                while not rospy.is_shutdown():
                    if self.move_base.get_state() in [actionlib.GoalStatus.SUCCEEDED, actionlib.GoalStatus.ABORTED]:
                        break
                    
                    if self.current_pose:
                        dist = math.sqrt((self.current_pose.position.x - p_data['x'])**2 + 
                                         (self.current_pose.position.y - p_data['y'])**2)
                        if dist < 0.40: # Glide Threshold optimized for 0.20m/s fluid handover
                            rospy.loginfo("Waypoint %d within range (%.2fm). Gliding to next point...", i+1, dist)
                            break
                    rate.sleep()

        return ExecuteGoalResponse(success=True, message="Success: Arrived at " + goal_id.upper())

if __name__ == '__main__':
    node = RouteSkillNode()
    rospy.spin()
