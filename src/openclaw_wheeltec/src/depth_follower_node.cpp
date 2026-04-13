#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/ToggleFollower.h>
#include <mutex>
#include <opencv2/opencv.hpp>

class DepthFollower {
public:
    DepthFollower() : nh_("~"), active_(false) {
        // Load Parameters
        nh_.param("target_dist", target_dist_, 1.0); // Maintain 1.0m
        nh_.param("max_dist", max_dist_, 3.0);       // Follow within 3.0m
        nh_.param("min_dist", min_dist_, 0.4);       // Safety limit
        
        nh_.param("kp_lin", kp_lin_, 1.5);
        nh_.param("kp_ang", kp_ang_, 2.0);
        nh_.param("max_speed", max_speed_, 0.5);
        nh_.param("max_angular_speed", max_angular_speed_, 1.0);

        // ROI for center person tracking (percentage of image)
        nh_.param("roi_width", roi_width_pct_, 0.3); // 30% of image width
        nh_.param("roi_height", roi_height_pct_, 0.5); // 50% of image height

        // ROS Comms
        image_sub_ = nh_.subscribe("/camera/depth/image_raw", 1, &DepthFollower::depthCallback, this);
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        toggle_srv_ = nh_.advertiseService("toggle", &DepthFollower::toggleCallback, this);

        ROS_INFO("Depth Follower Node Initialized. Target: %.2fm, Max Range: %.2fm", target_dist_, max_dist_);
    }

private:
    bool toggleCallback(openclaw_wheeltec::ToggleFollower::Request &req,
                        openclaw_wheeltec::ToggleFollower::Response &res) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = req.enable;
        res.success = true;
        res.message = active_ ? "DEPTH FOLLOWER ACTIVE" : "DEPTH FOLLOWER IDLE";
        if (!active_) stopRobot();
        ROS_INFO("Depth Follower toggled: %s", res.message.c_str());
        return true;
    }

    void depthCallback(const sensor_msgs::ImageConstPtr& msg) {
        if (!active_) return;

        cv_bridge::CvImagePtr cv_ptr;
        try {
            // Orbbec Astra S depth is usually 32FC1 (meters) or 16UC1 (mm)
            // We use toCvShare to avoid copies if possible
            if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
                cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
            } else {
                cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1);
            }
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat depth_img = cv_ptr->image;
        int img_w = depth_img.cols;
        int img_h = depth_img.rows;

        // Define ROI in the center
        int roi_w = img_w * roi_width_pct_;
        int roi_h = img_h * roi_height_pct_;
        int roi_x = (img_w - roi_w) / 2;
        int roi_y = (img_h - roi_h) / 2;

        cv::Rect roi(roi_x, roi_y, roi_w, roi_h);
        cv::Mat roi_depth = depth_img(roi);

        double min_depth = std::numeric_limits<double>::infinity();
        double sum_depth = 0;
        int valid_points = 0;
        double center_offset_x = 0;

        // Simple approach: Find the closest area/average in the ROI
        for (int y = 0; y < roi_h; y += 2) { // Step 2 to save CPU
            for (int x = 0; x < roi_w; x += 2) {
                float d = 0;
                if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
                    d = roi_depth.at<uint16_t>(y, x) * 0.001f; // mm to m
                } else {
                    d = roi_depth.at<float>(y, x);
                }

                if (d > min_dist_ && d < max_dist_ && !std::isnan(d)) {
                    sum_depth += d;
                    valid_points++;
                    if (d < min_depth) {
                        min_depth = d;
                        center_offset_x = (roi_x + x) - (img_w / 2.0);
                    }
                }
            }
        }

        geometry_msgs::Twist twist;
        if (valid_points > 50) { // Threshold to avoid noise
            double avg_dist = sum_depth / valid_points;
            
            // Linear Speed (Forward/Backward)
            double error_dist = avg_dist - target_dist_;
            if (std::abs(error_dist) > 0.1) { // Deadzone
                twist.linear.x = std::max(-max_speed_, std::min(max_speed_, error_dist * kp_lin_));
            }

            // Angular Speed (Turning)
            // Normalizing horizontal offset to [-1, 1]
            double norm_offset = center_offset_x / (img_w / 2.0);
            if (std::abs(norm_offset) > 0.1) {
                twist.angular.z = std::max(-max_angular_speed_, std::min(max_angular_speed_, -norm_offset * kp_ang_));
            }
        } else {
            // Lost target
            stopRobot();
        }

        cmd_pub_.publish(twist);
    }

    void stopRobot() {
        geometry_msgs::Twist s;
        cmd_pub_.publish(s);
    }

    ros::NodeHandle nh_;
    ros::Subscriber image_sub_;
    ros::Publisher cmd_pub_;
    ros::ServiceServer toggle_srv_;
    
    bool active_;
    std::mutex mutex_;
    double target_dist_, max_dist_, min_dist_;
    double kp_lin_, kp_ang_, max_speed_, max_angular_speed_;
    double roi_width_pct_, roi_height_pct_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "depth_follower");
    DepthFollower df;
    ros::spin();
    return 0;
}
