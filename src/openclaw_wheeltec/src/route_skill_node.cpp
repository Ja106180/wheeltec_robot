#include <ros/ros.h>
#include <std_msgs/String.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <jsoncpp/json/json.h>
#include <mutex>
#include <vector>
#include <string>

#include "openclaw_wheeltec/ExecuteGoal.h"

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

struct Point {
    std::string name;
    double x, y, z;
    double qx, qy, qz, qw;
    bool is_goal;
};

struct GoalInfo {
    std::string name;
    std::vector<Point> full_sequence; // Waypoints + The Final Goal
};

class RouteSkillNode {
public:
    RouteSkillNode() : ac_("move_base", true) {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");

        // Topic for active route JSON
        route_sub_ = nh.subscribe("/openclaw/active_route", 1, &RouteSkillNode::routeCallback, this);

        // Service to trigger a goal
        execute_srv_ = nh.advertiseService("execute_goal", &RouteSkillNode::handleExecuteGoal, this);

        ROS_INFO("Route Skill Node initialized. Waiting for /active_route JSON...");
    }

    void routeCallback(const std_msgs::String::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        ROS_INFO("Received new route data. Parsing...");
        
        Json::Value root;
        Json::Reader reader;
        if (!reader.parse(msg->data, root)) {
            ROS_ERROR("Failed to parse route JSON!");
            return;
        }

        active_goals_.clear();
        const Json::Value goals = root["goals"];
        for (unsigned int i = 0; i < goals.size(); ++i) {
            GoalInfo gi;
            const Json::Value g = goals[i];
            gi.name = g["name"].asString();

            // 1. Add waypoints
            const Json::Value waypoints = g["waypoints"];
            for (unsigned int j = 0; j < waypoints.size(); ++j) {
                const Json::Value w = waypoints[j];
                Point p;
                p.name = "Assistant_" + std::to_string(j + 1);
                p.x = w["x"].asDouble();
                p.y = w["y"].asDouble();
                p.z = w["z"].asDouble();
                p.qx = w["qx"].asDouble();
                p.qy = w["qy"].asDouble();
                p.qz = w["qz"].asDouble();
                p.qw = w["qw"].asDouble();
                p.is_goal = false;
                gi.full_sequence.push_back(p);
            }

            // 2. Add the final goal point
            const Json::Value gp = g["pose"];
            Point p;
            p.name = "Final_" + gi.name;
            p.x = gp["x"].asDouble();
            p.y = gp["y"].asDouble();
            p.z = gp["z"].asDouble();
            p.qx = gp["qx"].asDouble();
            p.qy = gp["qy"].asDouble();
            p.qz = gp["qz"].asDouble();
            p.qw = gp["qw"].asDouble();
            p.is_goal = true;
            gi.full_sequence.push_back(p);

            active_goals_.push_back(gi);
        }

        ROS_INFO("Route updated successfully. Loaded %lu goals.", active_goals_.size());
    }

    bool handleExecuteGoal(openclaw_wheeltec::ExecuteGoal::Request& req,
                            openclaw_wheeltec::ExecuteGoal::Response& res) {
        std::string target_name = req.goal_name;
        GoalInfo target_goal;
        bool found = false;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& g : active_goals_) {
                if (g.name == target_name) {
                    target_goal = g;
                    found = true;
                    break;
                }
            }
        }

        if (!found) {
            res.success = false;
            res.message = "Goal '" + target_name + "' not found in active route.";
            return true;
        }

        ROS_INFO("Executing goal sequence for: %s (%lu points)", target_name.c_str(), target_goal.full_sequence.size());

        if (!ac_.waitForServer(ros::Duration(5.0))) {
            res.success = false;
            res.message = "move_base action server not available.";
            return true;
        }

        for (const auto& pt : target_goal.full_sequence) {
            ROS_INFO("Navigating to %s: (%f, %f)", pt.name.c_str(), pt.x, pt.y);
            
            move_base_msgs::MoveBaseGoal goal;
            goal.target_pose.header.frame_id = "map";
            goal.target_pose.header.stamp = ros::Time::now();

            goal.target_pose.pose.position.x = pt.x;
            goal.target_pose.pose.position.y = pt.y;
            goal.target_pose.pose.position.z = pt.z;
            goal.target_pose.pose.orientation.x = pt.qx;
            goal.target_pose.pose.orientation.y = pt.qy;
            goal.target_pose.pose.orientation.z = pt.qz;
            goal.target_pose.pose.orientation.w = pt.qw;

            ac_.sendGoal(goal);
            ac_.waitForResult();

            if (ac_.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
                ROS_INFO("Reached %s.", pt.name.c_str());
            } else {
                ROS_ERROR("Failed to reach %s. Aborting sequence.", pt.name.c_str());
                res.success = false;
                res.message = "Failed at point: " + pt.name;
                return true;
            }
        }

        res.success = true;
        res.message = "Goal '" + target_name + "' reached successfully.";
        return true;
    }

private:
    ros::Subscriber route_sub_;
    ros::ServiceServer execute_srv_;
    MoveBaseClient ac_;
    std::vector<GoalInfo> active_goals_;
    std::mutex mutex_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "route_skill_node");
    RouteSkillNode node;
    ros::spin();
    return 0;
}
