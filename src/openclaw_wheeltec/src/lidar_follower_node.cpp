#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/ToggleFollower.h>
#include <cmath>
#include <mutex>

class LidarFollower {
public:
    LidarFollower() : nh_("~"), active_(false) {
        // Load Parameters
        nh_.param("target_dist", target_dist_, 0.9);
        nh_.param("max_dist", max_dist_, 3.5);
        nh_.param("angle_range", angle_range_, 0.785); // 45 degrees in radians
        nh_.param("kp_lin", kp_lin_, 1.5);
        nh_.param("kp_ang", kp_ang_, 3.0); 
        nh_.param("max_speed", max_speed_, 0.8);
        nh_.param("max_angular_speed", max_angular_speed_, 1.5);
        nh_.param("min_linear_speed", min_linear_speed_, 0.22); 
        nh_.param("min_angular_speed", min_angular_speed_, 0.35);

        // Publishers & Subscribers
        scan_sub_ = nh_.subscribe("/scan", 1, &LidarFollower::scanCallback, this);
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        
        // Service
        toggle_srv_ = nh_.advertiseService("toggle", &LidarFollower::toggleCallback, this);

        last_valid_time_ = ros::Time::now();
        ROS_INFO("Lidar Follower Ready. Min Lin Speed: %.2f", min_linear_speed_);
    }

private:
    bool toggleCallback(openclaw_wheeltec::ToggleFollower::Request &req,
                        openclaw_wheeltec::ToggleFollower::Response &res) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = req.enable;
        res.success = true;
        res.message = active_ ? "LiDAR Follower Enabled" : "LiDAR Follower Disabled";
        
        if (!active_) {
            stopRobot();
        }
        
        ROS_INFO("%s", res.message.c_str());
        return true;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
        if (!active_) return;

        double min_range = std::numeric_limits<double>::infinity();
        double target_angle = 0.0;
        bool found = false;

        // Search for the closest point in the front range
        for (size_t i = 0; i < scan->ranges.size(); ++i) {
            double range = scan->ranges[i];
            if (range < scan->range_min || range > scan->range_max || std::isnan(range)) continue;

            double angle = scan->angle_min + i * scan->angle_increment;
            
            // Only look in the front window (-45 to +45 deg)
            if (std::abs(angle) < angle_range_) {
                if (range < min_range && range < max_dist_) {
                    min_range = range;
                    target_angle = angle;
                    found = true;
                }
            }
        }

        geometry_msgs::Twist twist;
        if (found) {
            // Distance Error Logic
            double dist_error = min_range - target_dist_;
            
            // Linear Velocity (P-Control)
            if (dist_error > 0.05) {
                double cmd_x = std::min(max_speed_, kp_lin_ * dist_error);
                // Overcome friction
                if (cmd_x < min_linear_speed_) cmd_x = min_linear_speed_;
                twist.linear.x = cmd_x;
            } else if (dist_error < -0.15) {
                // Too close, stop
                twist.linear.x = 0.0; 
            } else {
                twist.linear.x = 0.0;
            }

            // Angular Velocity (Heading Control)
            if (std::abs(target_angle) > 0.05) {
                double cmd_z = kp_ang_ * target_angle;
                // Overcome friction for steering
                if (std::abs(cmd_z) < min_angular_speed_) {
                    cmd_z = (cmd_z > 0) ? min_angular_speed_ : -min_angular_speed_;
                }
                twist.angular.z = std::max(-max_angular_speed_, std::min(max_angular_speed_, cmd_z));
            }
            
            last_valid_time_ = ros::Time::now();
        } else {
            // Target lost
            if ((ros::Time::now() - last_valid_time_).toSec() > 0.8) {
                stopRobot();
                return;
            }
        }

        cmd_pub_.publish(twist);
    }

    void stopRobot() {
        geometry_msgs::Twist stop;
        cmd_pub_.publish(stop);
    }

    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    ros::Publisher cmd_pub_;
    ros::ServiceServer toggle_srv_;

    bool active_;
    std::mutex mutex_;
    ros::Time last_valid_time_;

    // Config
    double target_dist_;
    double max_dist_;
    double angle_range_;
    double kp_lin_;
    double kp_ang_;
    double max_speed_;
    double max_angular_speed_;
    double min_linear_speed_;
    double min_angular_speed_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_follower");
    LidarFollower follower;
    ros::spin();
    return 0;
}
