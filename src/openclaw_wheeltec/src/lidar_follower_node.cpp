#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/ToggleFollower.h>
#include <cmath>
#include <mutex>
#include <vector>
#include <algorithm>

class LidarFollower {
public:
    LidarFollower() : nh_("~"), active_(false), found_count_(0) {
        // Core Follower Params (Tuned for Ackermann Wheeltec)
        nh_.param("target_dist", target_dist_, 0.9);
        nh_.param("max_dist", max_dist_, 3.5);
        nh_.param("angle_range", angle_range_, 0.785); // 45 deg frontal
        nh_.param("kp_lin", kp_lin_, 1.8);
        nh_.param("kp_ang", kp_ang_, 3.5);
        nh_.param("max_speed", max_speed_, 0.8);
        nh_.param("max_angular_speed", max_angular_speed_, 1.5);
        nh_.param("min_linear_speed", min_linear_speed_, 0.25);
        nh_.param("min_angular_speed", min_angular_speed_, 0.40);

        // Tracker Params (Noise Filtering logic from laserTracker.py)
        nh_.param("win_size", win_size_, 2);           // Number of adjacent beams to check
        nh_.param("delta_dist", delta_dist_, 0.15);     // Max distance jump between frames for a point to be valid
        
        // Communications
        scan_sub_ = nh_.subscribe("/scan", 1, &LidarFollower::scanCallback, this);
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        toggle_srv_ = nh_.advertiseService("toggle", &LidarFollower::toggleCallback, this);

        last_valid_time_ = ros::Time::now();
        ROS_INFO("Robust Lidar Follower Initialized. Filter Windows: %d, Delta: %.2fm", win_size_, delta_dist_);
    }

private:
    bool toggleCallback(openclaw_wheeltec::ToggleFollower::Request &req,
                        openclaw_wheeltec::ToggleFollower::Response &res) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = req.enable;
        res.success = true;
        res.message = active_ ? "Follower ACTIVE" : "Follower IDLE";
        if (!active_) stopRobot();
        last_scan_.clear(); // Reset filter on toggle
        ROS_INFO("Follower toggled: %s", res.message.c_str());
        return true;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
        if (!active_) return;

        std::vector<float> current_ranges = scan->ranges;
        int n = current_ranges.size();
        
        // Initializing last_scan_ if empty
        if (last_scan_.empty()) {
            last_scan_ = current_ranges;
            return;
        }

        double min_dist = std::numeric_limits<double>::infinity();
        double target_angle = 0.0;
        bool found = false;

        // Core Noise Filtering Logic (Mirrors laserTracker.py)
        for (int i = 0; i < n; ++i) {
            double range = current_ranges[i];
            
            // Basic validity check
            if (range < scan->range_min || range > scan->range_max || std::isnan(range) || std::isinf(range)) continue;

            // FOV Filter (-45 to +45 deg)
            double angle = scan->angle_min + i * scan->angle_increment;
            if (std::abs(angle) > angle_range_ || range > max_dist_) continue;

            // NOISE FILTER: Check the neighbors in the PREVIOUS frame
            bool plausible = false;
            int start_idx = std::max(0, i - win_size_);
            int end_idx = std::min(n - 1, i + win_size_);

            for (int k = start_idx; k <= end_idx; ++k) {
                if (std::abs(current_ranges[i] - last_scan_[k]) <= delta_dist_) {
                    plausible = true;
                    break;
                }
            }

            if (plausible) {
                if (range < min_dist) {
                    min_dist = range;
                    target_angle = angle;
                    found = true;
                }
            }
        }

        last_scan_ = current_ranges; // Save for next frame

        geometry_msgs::Twist twist;
        if (found) {
            double dist_error = min_dist - target_dist_;
            
            // Linear Command (Overcome friction logic)
            if (dist_error > 0.03) {
                double cmd_x = std::min(max_speed_, kp_lin_ * dist_error);
                if (cmd_x < min_linear_speed_) cmd_x = min_linear_speed_;
                twist.linear.x = cmd_x;
            } else if (dist_error < -0.1) {
                // Safety: too close, don't move forward
                twist.linear.x = 0.0;
            }

            // Angular Command (Centering logic)
            if (std::abs(target_angle) > 0.05) {
                double cmd_z = kp_ang_ * target_angle;
                if (std::abs(cmd_z) < min_angular_speed_) {
                    cmd_z = (cmd_z > 0) ? min_angular_speed_ : -min_angular_speed_;
                }
                twist.angular.z = std::max(-max_angular_speed_, std::min(max_angular_speed_, cmd_z));
            }
            
            if (found_count_++ % 30 == 0) {
                ROS_INFO("Following Target: Dist=%.2fm, Angle=%.1fdeg, Vel=%.2f", min_dist, target_angle * 57.3, twist.linear.x);
            }
            last_valid_time_ = ros::Time::now();
        } else {
            // Target lost timeout (0.8s)
            if ((ros::Time::now() - last_valid_time_).toSec() > 0.8) {
                stopRobot();
                return;
            }
        }

        cmd_pub_.publish(twist);
    }

    void stopRobot() {
        geometry_msgs::Twist s;
        cmd_pub_.publish(s);
    }

    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    ros::Publisher cmd_pub_;
    ros::ServiceServer toggle_srv_;

    bool active_;
    std::mutex mutex_;
    ros::Time last_valid_time_;
    std::vector<float> last_scan_;
    int found_count_;

    // Config
    double target_dist_, max_dist_, angle_range_;
    double kp_lin_, kp_ang_, max_speed_, max_angular_speed_;
    double min_linear_speed_, min_angular_speed_;
    int win_size_;
    double delta_dist_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_follower");
    LidarFollower f;
    ros::spin();
    return 0;
}
