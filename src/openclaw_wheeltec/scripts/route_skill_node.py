#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import actionlib
import json
import os
import rospkg
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseStamped
from openclaw_wheeltec.srv import ExecuteGoal, ExecuteGoalResponse

class RouteSkillNode:
    def __init__(self):
        rospy.init_node('route_skill_node')
        
        # Load storage path
        self.rp = rospkg.RosPack()
        pkg_path = self.rp.get_path('openclaw_wheeltec')
        self.routes_dir = os.path.join(pkg_path, 'routes')
        
        # Diagnostic check
        if not os.path.exists(self.routes_dir):
            rospy.logwarn("Routes directory missing, creating: %s", self.routes_dir)
            os.makedirs(self.routes_dir)
        else:
            files = os.listdir(self.routes_dir)
            rospy.loginfo("Route Skill Node Initialized. Path: %s. Found files: %s", self.routes_dir, str(files))
        
        # Service
        self.srv = rospy.Service('~execute_goal', ExecuteGoal, self.handle_execute_goal)
        
        rospy.loginfo("Route Skill Node Ready. Listening for hierarchical goals (A/B/C).")

    def handle_execute_goal(self, req):
        goal_id = req.goal_name.lower().strip()
        rospy.loginfo("Request to execute hierarchical goal: %s", goal_id)
        
        # 1. Load the "current_route.json" (last saved/loaded route)
        route_file = os.path.join(self.routes_dir, "current_route.json")
        if not os.path.exists(route_file):
            return ExecuteGoalResponse(success=False, message="No route loaded. Please load a route in the Web UI first.")
            
        try:
            with open(route_file, 'r') as f:
                route_data = json.load(f)
        except Exception as e:
            return ExecuteGoalResponse(success=False, message="Failed to read route file: " + str(e))

        # 2. Find the goal in the list (Case-insensitive)
        available_goals = [g.get('name', '').lower() for g in route_data.get('goals', [])]
        rospy.loginfo("Available goals in current route: %s", str(available_goals))

        target_goal = None
        for g in route_data.get('goals', []):
            if g.get('name', '').lower() == goal_id:
                target_goal = g
                break
        
        if not target_goal:
            return ExecuteGoalResponse(success=False, message="Goal '{}' not found. Available: {}".format(goal_id, ", ".join(available_goals)))

        # 3. Execute Waypoints then Final Goal
        rospy.loginfo("Executing route for goal %s...", goal_id.upper())
        
        # Sequence: list of poses
        pose_sequence = []
        for wp in target_goal.get('waypoints', []):
            pose_sequence.append(wp)
        pose_sequence.append(target_goal.get('pose'))

        total = len(pose_sequence)
        for i, p_data in enumerate(pose_sequence):
            is_final = (i == total - 1)
            label = "Goal" if is_final else "Waypoint {}".format(i+1)
            
            rospy.loginfo("[%d/%d] Moving to %s...", i+1, total, label)
            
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

            # Send and wait
            self.move_base.send_goal(goal)
            self.move_base.wait_for_result()
            
            if self.move_base.get_state() != actionlib.GoalStatus.SUCCEEDED:
                return ExecuteGoalResponse(success=False, message="Failed at {} segment.".format(label))

        return ExecuteGoalResponse(success=True, message="Successfully arrived at Goal " + goal_id.upper())

if __name__ == '__main__':
    try:
        node = RouteSkillNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
