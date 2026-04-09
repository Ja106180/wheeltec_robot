#include <ros/ros.h>
#include <jsoncpp/json/json.h>
#include <math.h>
#include <mutex>
#include <thread>

#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/MoveTimed.h>

#include <tf/transform_listener.h>
#include <laser_geometry/laser_geometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

class SafeMoveNode {
public:
    SafeMoveNode() {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");

        // Parameters
        pnh.param<std::string>("scan_topic", scan_topic_, "/scan");
        pnh.param<std::string>("base_frame", base_frame_, "base_footprint");
        pnh.param<double>("obstacle_threshold", obstacle_threshold_, 0.45);
        pnh.param<double>("linear_speed", linear_speed_, 0.25);
        pnh.param<double>("max_duration", max_duration_, 10.0);
        pnh.param<double>("check_rate", check_rate_, 10.0);
        pnh.param<int>("min_noise_points", min_noise_points_, 2);
        pnh.param<double>("self_filter_radius", self_filter_radius_, 0.15);

        // Publishers & Subscribers
        cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        scan_sub_ = nh.subscribe(scan_topic_, 1, &SafeMoveNode::scanCallback, this);

        // Services
        srv_forward_  = pnh.advertiseService("safe_move_forward",  &SafeMoveNode::handleForward, this);
        srv_backward_ = pnh.advertiseService("safe_move_backward", &SafeMoveNode::handleBackward, this);

        ROS_INFO("SafeMoveNode initialized (C++ Mode). Speed: %.2f, Threshold: %.2f", linear_speed_, obstacle_threshold_);
    }

private:
    struct Point { float bx, by, dist_l; };

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        sensor_msgs::PointCloud2 cloud;
        try {
            projector_.transformLaserScanToPointCloud(base_frame_, *msg, cloud, tf_listener_);
            
            // Get laser pos in base frame for relative distance
            tf::StampedTransform transform;
            // Use ros::Time(0) for the latest available transform
            tf_listener_.lookupTransform(base_frame_, msg->header.frame_id, ros::Time(0), transform);
            float lx_base = transform.getOrigin().x();
            float ly_base = transform.getOrigin().y();

            std::vector<Point> points;
            sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
            sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");

            for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
                float bx = *iter_x;
                float by = *iter_y;
                
                float dx = bx - lx_base;
                float dy = by - ly_base;
                float dist_l = sqrt(dx*dx + dy*dy);
                
                if (dist_l < self_filter_radius_) continue;
                
                points.push_back({bx, by, dist_l});
            }

            std::lock_guard<std::mutex> lock(mutex_);
            latest_points_ = points;
            last_scan_time_ = ros::Time::now();
        } catch (tf::TransformException &ex) {
            ROS_WARN_THROTTLE(5, "SafeMoveNode TF error: %s", ex.what());
        }
    }

    bool hasObstacle(std::string direction, float& min_obs_dist) {
        std::lock_guard<std::mutex> lock(mutex_);
        if ((ros::Time::now() - last_scan_time_).toSec() > 2.0) return false;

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

    bool handleMove(std::string direction, float duration, openclaw_wheeltec::MoveTimed::Response& res) {
        float target_duration = (duration > 0) ? duration : max_duration_;
        float vel_x = (direction == "forward") ? linear_speed_ : -linear_speed_;
        
        geometry_msgs::Twist move_cmd, stop_cmd;
        move_cmd.linear.x = vel_x;

        ros::Rate rate(check_rate_);
        ros::Time start_time = ros::Time::now();
        std::string stop_reason = "max_duration_reached";
        float final_obs_dist = -1.0;

        while (ros::ok()) {
            double elapsed = (ros::Time::now() - start_time).toSec();
            if (elapsed >= target_duration) break;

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
            snprintf(buf, sizeof(buf), "小车已到达移动时间 (%.1f 秒)，自动停止。未发现障碍物。", total_elapsed);
            root["summary"] = buf;
        }

        Json::FastWriter writer;
        res.success = true;
        res.message = writer.write(root);
        return true;
    }

    bool handleForward(openclaw_wheeltec::MoveTimed::Request& req, openclaw_wheeltec::MoveTimed::Response& res) {
        return handleMove("forward", req.duration, res);
    }
    bool handleBackward(openclaw_wheeltec::MoveTimed::Request& req, openclaw_wheeltec::MoveTimed::Response& res) {
        return handleMove("backward", req.duration, res);
    }

    // ROS
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber scan_sub_;
    ros::ServiceServer srv_forward_, srv_backward_;
    tf::TransformListener tf_listener_;
    laser_geometry::LaserProjection projector_;

    // Data
    std::string scan_topic_, base_frame_;
    double obstacle_threshold_, linear_speed_, max_duration_, check_rate_, self_filter_radius_;
    int min_noise_points_;
    std::vector<Point> latest_points_;
    ros::Time last_scan_time_ = ros::Time(0);
    std::mutex mutex_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "safe_move_node");
    SafeMoveNode node;
    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}
