#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/ToggleFollower.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <cmath>
#include <mutex>
#include <vector>

class LidarFollower {
public:
    LidarFollower() : nh_("~"), active_(false), found_count_(0) {
        // Load Parameters
        nh_.param("target_dist", target_dist_, 0.9);
        nh_.param("max_dist", max_dist_, 3.0);
        nh_.param("min_scan_dist", min_scan_dist_, 0.4); // Ignore the car's own body
        nh_.param("angle_range", angle_range_, 1.0);     // Approx 60 degrees window
        
        nh_.param("kp_lin", kp_lin_, 2.0);
        nh_.param("kp_ang", kp_ang_, 4.0);
        nh_.param("max_speed", max_speed_, 0.8);
        nh_.param("min_linear_speed", min_linear_speed_, 0.25);
        nh_.param("min_angular_speed", min_angular_speed_, 0.40);

        // Noise filtering
        nh_.param("win_size", win_size_, 3);
        nh_.param("delta_dist", delta_dist_, 0.3);

        // Comms
        scan_sub_ = nh_.subscribe("/scan", 1, &LidarFollower::scanCallback, this);
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        debug_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/openclaw/follower_debug_cloud", 1);
        toggle_srv_ = nh_.advertiseService("toggle", &LidarFollower::toggleCallback, this);

        last_valid_time_ = ros::Time::now();
        ROS_INFO("Robust Lidar Follower V3. Ignoring points closer than %.2fm", min_scan_dist_);
    }

private:
    bool toggleCallback(openclaw_wheeltec::ToggleFollower::Request &req,
                        openclaw_wheeltec::ToggleFollower::Response &res) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = req.enable;
        res.success = true;
        res.message = active_ ? "ACTIVE" : "IDLE";
        if (!active_) stopRobot();
        last_scan_.clear();
        ROS_INFO("Follower toggled: %s", res.message.c_str());
        return true;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
        if (!active_) return;

        std::vector<float> current_ranges = scan->ranges;
        int n = current_ranges.size();
        if (last_scan_.empty() || last_scan_.size() != n) {
            last_scan_ = current_ranges;
            return;
        }

        double min_dist = std::numeric_limits<double>::infinity();
        double target_angle = 0.0;
        bool found = false;

        // Prepare debug cloud
        sensor_msgs::PointCloud2 cloud;
        cloud.header = scan->header;
        cloud.height = 1;
        cloud.width = n;
        cloud.is_dense = false;
        cloud.is_bigendian = false;
        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

        for (int i = 0; i < n; ++i) {
            double r = current_ranges[i];
            double angle = scan->angle_min + i * scan->angle_increment;
            
            // 1. Basic Range & Angle Check
            if (r < min_scan_dist_ || r > max_dist_ || std::abs(angle) > angle_range_ || std::isnan(r)) {
                *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
            } else {
                // 2. Noise Filter Check
                bool plausible = false;
                int start = std::max(0, i - win_size_);
                int end = std::min(n - 1, i + win_size_);
                for (int k = start; k <= end; ++k) {
                    if (std::abs(r - last_scan_[k]) <= delta_dist_) {
                        plausible = true;
                        break;
                    }
                }

                if (plausible) {
                    float px = r * cos(angle);
                    float py = r * sin(angle);
                    *iter_x = px; *iter_y = py; *iter_z = 0.1;
                    
                    if (r < min_dist) {
                        min_dist = r;
                        target_angle = angle;
                        found = true;
                    }
                } else {
                    *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
                }
            }
            ++iter_x; ++iter_y; ++iter_z;
        }

        last_scan_ = current_ranges;
        debug_pub_.publish(cloud);

        geometry_msgs::Twist twist;
        if (found) {
            double err = min_dist - target_dist_;
            if (err > 0.05) {
                double vx = std::min(max_speed_, kp_lin_ * err);
                if (vx < min_linear_speed_) vx = min_linear_speed_;
                twist.linear.x = vx;
            } else if (err < -0.2) {
                // Safety: too close
                twist.linear.x = 0;
            }

            if (std::abs(target_angle) > 0.05) {
                double rz = kp_ang_ * target_angle;
                if (std::abs(rz) < min_angular_speed_) rz = (rz > 0 ? 1 : -1) * min_angular_speed_;
                twist.angular.z = rz;
            }
            last_valid_time_ = ros::Time::now();
            if (found_count_++ % 20 == 0) ROS_INFO("Tracking: Dist=%.2f, Angle=%.1f deg", min_dist, target_angle*57.3);
        } else {
            if ((ros::Time::now() - last_valid_time_).toSec() > 1.0) stopRobot();
        }
        cmd_pub_.publish(twist);
    }

    void stopRobot() {
        geometry_msgs::Twist s;
        cmd_pub_.publish(s);
    }

    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    ros::Publisher cmd_pub_, debug_pub_;
    ros::ServiceServer toggle_srv_;
    bool active_;
    std::mutex mutex_;
    ros::Time last_valid_time_;
    std::vector<float> last_scan_;
    int found_count_;
    double target_dist_, max_dist_, min_scan_dist_, angle_range_;
    double kp_lin_, kp_ang_, max_speed_, min_linear_speed_, min_angular_speed_;
    int win_size_;
    double delta_dist_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_follower");
    LidarFollower f;
    ros::spin();
    return 0;
}
