#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import json
import os
import rospkg
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String as StringMsg
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse

class RouteSkillNode:
    def __init__(self):
        rospy.init_node('route_skill_node')
        
        self.active_route_data = None
        
        # MoveBase Action Client
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        # self.move_base.wait_for_server()

        # Service
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self.handle_execute_goal)
        
        # Subscriber for real-time route syncing from Web UI/Map Manager
        self.route_sub = rospy.Subscriber('/openclaw/active_route', StringMsg, self.route_callback)
        
        rospy.loginfo("Route Skill Node Ready. Listening for hierarchical goals (A/B/C) via Topic Sync.")

    def route_callback(self, msg):
        try:
            self.active_route_data = json.loads(msg.data)
            goals = [g.get('name', '').upper() for g in self.active_route_data.get('goals', [])]
            rospy.loginfo("--- Route Synced Successfully! Available Goals: %s ---", str(goals))
        except Exception as e:
            rospy.logerr("Failed to sync route data: %s", str(e))

    def handle_execute_goal(self, req):
        goal_id = req.goal_name.lower().strip()
        rospy.loginfo("Request to execute hierarchical goal: %s", goal_id)
        
        if self.active_route_data is None:
            return ExecuteGoalResponse(success=False, message="No route loaded in memory. Please select/load a route in the Web UI first.")

        # 2. Find the goal in the list
        target_goal = None
        for g in self.active_route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break
        
        if not target_goal:
            available = [g.get('name', '').upper() for g in self.active_route_data.get('goals', [])]
            return ExecuteGoalResponse(success=False, message="Goal '{}' not found. Available in memory: {}".format(goal_id.upper(), str(available)))

        # 3. Execute Waypoints then Final Goal
        rospy.loginfo("Executing route for goal %s...", goal_id.upper())
        
        pose_sequence = []
        for wp in target_goal.get('waypoints', []):
            pose_sequence.append(wp)
        pose_sequence.append(target_goal.get('pose'))

        total = len(pose_sequence)
        for i, p_data in enumerate(pose_sequence):
            is_final = (i == total - 1)
            label = "Goal" if is_final else "Waypoint {}".format(i+1)
            
            rospy.loginfo("[%d/%d] Sending %s...", i+1, total, label)
            
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = "map"
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = p_data['x']
            goal.target_pose.pose.position.y = p_data['y']
            goal.target_pose.pose.position.z = p_data.get('z', 0)
            goal.target_pose.pose.orientation.x = p_data.get('qx', 0)
            goal.target_pose.pose.orientation.y = p_data.get('qy', 0)
            goal.target_pose.pose.orientation.z = p_data.get('qz', 0)
            goal.target_pose.pose.orientation.w = p_data.get('qw', 1)

            self.move_base.send_goal(goal)
            self.move_base.wait_for_result()
            
            if self.move_base.get_state() != actionlib.GoalStatus.SUCCEEDED:
                return ExecuteGoalResponse(success=False, message="Navigation failed at segment: {}".format(label))

        return ExecuteGoalResponse(success=True, message="Arrived at Goal " + goal_id.upper())

if __name__ == '__main__':
    node = RouteSkillNode()
    rospy.spin()
