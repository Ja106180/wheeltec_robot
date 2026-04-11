#include <ros/ros.h>
#include <jsoncpp/json/json.h>
#include <math.h>
#include <mutex>
#include <thread>

#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Trigger.h>

#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class SafeMoveNode {
public:
    SafeMoveNode() : tf_listener_(tf_buffer_) {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");
        
        // Parameters
        pnh.param<std::string>("costmap_topic", costmap_topic_, "/move_base/local_costmap/costmap");
        pnh.param<std::string>("scan_topic", scan_topic_, "/scan");
        pnh.param<std::string>("base_frame", base_frame_, "base_footprint");
        pnh.param<double>("obstacle_threshold", obstacle_threshold_, 1.0);
        pnh.param<double>("linear_speed", linear_speed_, 0.25);
        pnh.param<double>("check_rate", check_rate_, 10.0);
        pnh.param<int>("min_noise_points", min_noise_points_, 2);
        pnh.param<double>("self_filter_radius", self_filter_radius_, 0.15);

        // Publishers & Subscribers
        cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        costmap_sub_ = nh.subscribe(costmap_topic_, 1, &SafeMoveNode::costmapCallback, this);

        // Services
        srv_forward_  = pnh.advertiseService("safe_move_forward",  &SafeMoveNode::handleForward, this);
        srv_backward_ = pnh.advertiseService("safe_move_backward", &SafeMoveNode::handleBackward, this);

        ROS_INFO("SafeMoveNode initialized (C++ Mode). Speed: %.2f, Threshold: %.2f", linear_speed_, obstacle_threshold_);
    }

private:
    struct Point { float bx, by, dist_l; };

    void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        ros::Time now = ros::Time::now();
        // Throttle: Process at maximum 10Hz to save CPU
        if ((now - last_update_time_).toSec() < 0.1) return;
        last_update_time_ = now;
        
        geometry_msgs::TransformStamped transform;
        try {
            transform = tf_buffer_.lookupTransform(base_frame_, msg->header.frame_id, ros::Time(0));
        } catch (tf2::TransformException &ex) {
            ROS_WARN_THROTTLE(5, "SafeMove Costmap TF error: %s", ex.what());
            return;
        }

        tf2::Transform tf;
        tf2::fromMsg(transform.transform, tf);
        tf2::Transform tf_inv = tf.inverse();

        float res = msg->info.resolution;
        float origin_x = msg->info.origin.position.x;
        float origin_y = msg->info.origin.position.y;

        // OPTIMIZATION: Only check cells within the robot's relevant distance
        // We only care about obstacles within [obstacle_threshold_ + safety_margin]
        float search_radius = obstacle_threshold_ + 0.5;
        
        // Robot pos in Map Frame (the costmap's frame)
        tf2::Vector3 robot_in_map = tf_inv * tf2::Vector3(0, 0, 0);
        
        int center_x = (robot_in_map.x() - origin_x) / res;
        int center_y = (robot_in_map.y() - origin_y) / res;
        int cell_radius = search_radius / res;

        int x_min = std::max(0, center_x - cell_radius);
        int y_min = std::max(0, center_y - cell_radius);
        int x_max = std::min((int)msg->info.width - 1, center_x + cell_radius);
        int y_max = std::min((int)msg->info.height - 1, center_y + cell_radius);

        std::vector<Point> points;
        for (int y = y_min; y <= y_max; ++y) {
            for (int x = x_min; x <= x_max; ++x) {
                int8_t cost = msg->data[y * msg->info.width + x];
                if (cost >= 90) { // Lethal
                    tf2::Vector3 map_p(origin_x + x * res, origin_y + y * res, 0);
                    tf2::Vector3 base_p = tf * map_p;

                    float dist = sqrt(base_p.x()*base_p.x() + base_p.y()*base_p.y());
                    if (dist < self_filter_radius_) continue;

                    points.push_back({(float)base_p.x(), (float)base_p.y(), dist});
                }
            }
        }

        std::lock_guard<std::mutex> lock(mutex_);
        latest_points_ = points;
    }

    bool hasObstacle(std::string direction, float& min_obs_dist) {
        std::lock_guard<std::mutex> lock(mutex_);
        if ((ros::Time::now() - last_update_time_).toSec() > 2.0) return false;

        std::vector<float> close_pts;
        float scene_min = 1e6;

        for (const auto& p : latest_points_) {
            bool in_sector = false;
            if (direction == "forward") in_sector = (p.bx > 0 && abs(p.by) < p.bx);
            else if (direction == "backward") in_sector = (p.bx < 0 && abs(p.by) < abs(p.bx));

            if (in_sector) {
                if (p.dist_l <= obstacle_threshold_) close_pts.push_back(p.dist_l);
                else if (p.dist_l < scene_min) scene_min = p.dist_l;
            }
        }

        if (close_pts.size() >= (size_t)min_noise_points_) {
            min_obs_dist = close_pts[0];
            for (float d : close_pts) if (d < min_obs_dist) min_obs_dist = d;
            return true;
        }
        
        min_obs_dist = (scene_min < 1e5) ? scene_min : -1.0;
        return false;
    }

    bool handleMove(std::string direction, std_srvs::Trigger::Response& res) {
        float vel_x = (direction == "forward") ? linear_speed_ : -linear_speed_;
        
        geometry_msgs::Twist move_cmd, stop_cmd;
        move_cmd.linear.x = vel_x;

        ros::Rate rate(check_rate_);
        ros::Time start_time = ros::Time::now();
        std::string stop_reason = "finished"; // Default if interrupted
        float final_obs_dist = -1.0;

        while (ros::ok()) {
            float obs_dist;
            if (hasObstacle(direction, obs_dist)) {
                stop_reason = "obstacle_detected";
                final_obs_dist = obs_dist;
                break;
            }

            cmd_vel_pub_.publish(move_cmd);
            rate.sleep();
        }

        cmd_vel_pub_.publish(stop_cmd);
        double total_elapsed = (ros::Time::now() - start_time).toSec();

        Json::Value root;
        root["action"] = "safe_move_" + direction;
        root["success"] = true;
        root["stopped_reason"] = stop_reason;
        root["obstacle_distance_m"] = (final_obs_dist > 0) ? final_obs_dist : Json::nullValue;
        root["elapsed_time_s"] = round(total_elapsed * 100.0) / 100.0;
        
        std::string dir_cn = (direction == "forward") ? "前方" : "后方";
        if (stop_reason == "obstacle_detected") {
            char buf[256];
            snprintf(buf, sizeof(buf), "小车已安全停车！%s发现障碍物，距离 %.2f 米，已行驶约 %.1f 秒。", 
                     dir_cn.c_str(), final_obs_dist, total_elapsed);
            root["summary"] = buf;
        } else {
            char buf[256];
            snprintf(buf, sizeof(buf), "小车已停止。未发现障碍物。总时间：%.1f 秒。", total_elapsed);
            root["summary"] = buf;
        }

        Json::FastWriter writer;
        res.success = true;
        res.message = writer.write(root);
        return true;
    }

    bool handleForward(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        return handleMove("forward", res);
    }
    bool handleBackward(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        return handleMove("backward", res);
    }

    // ROS
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber costmap_sub_;
    ros::ServiceServer srv_forward_, srv_backward_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // Data
    std::string costmap_topic_, scan_topic_, base_frame_;
    double obstacle_threshold_, linear_speed_, check_rate_, self_filter_radius_;
    int min_noise_points_;
    std::vector<Point> latest_points_;
    ros::Time last_update_time_ = ros::Time(0);
    std::mutex mutex_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "safe_move_node");
    SafeMoveNode node;
    // Increase threads to 4 to ensure responsiveness during heavy costmap updates
    ros::AsyncSpinner spinner(4);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}
