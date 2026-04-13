#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/Twist.h>
#include <openclaw_wheeltec/ToggleFollower.h>
#include <mutex>
#include <opencv2/opencv.hpp>

class ObstacleStop {
public:
    ObstacleStop() : nh_("~"), active_(false) {
        // Load Parameters
        nh_.param("stop_dist", stop_dist_, 0.6);     // Stop at 0.6m
        nh_.param("advance_speed", advance_speed_, 0.2); // Forward speed 0.2m/s
        
        // ROI for obstacle detection (center area)
        nh_.param("roi_width", roi_width_pct_, 0.4); 
        nh_.param("roi_height", roi_height_pct_, 0.4); 

        // ROS Comms
        image_sub_ = nh_.subscribe("/camera/depth/image_raw", 1, &ObstacleStop::depthCallback, this);
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        toggle_srv_ = nh_.advertiseService("toggle", &ObstacleStop::toggleCallback, this);

        ROS_INFO("Obstacle Stop Node Initialized. Stop Distance: %.2fm, Speed: %.2fm/s", stop_dist_, advance_speed_);
    }

private:
    bool toggleCallback(openclaw_wheeltec::ToggleFollower::Request &req,
                        openclaw_wheeltec::ToggleFollower::Response &res) {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = req.enable;
        res.success = true;
        res.message = active_ ? "ADVANCING" : "IDLE";
        if (!active_) stopRobot();
        ROS_INFO("Auto-Advance toggled: %s", res.message.c_str());
        return true;
    }

    void depthCallback(const sensor_msgs::ImageConstPtr& msg) {
        if (!active_) return;

        cv_bridge::CvImagePtr cv_ptr;
        try {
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

        bool obstacle_detected = false;
        int obstacle_points = 0;

        for (int y = 0; y < roi_h; y += 4) { // Coarse sampling for performance
            for (int x = 0; x < roi_w; x += 4) {
                float d = 0;
                if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
                    d = roi_depth.at<uint16_t>(y, x) * 0.001f;
                } else {
                    d = roi_depth.at<float>(y, x);
                }

                if (d > 0.1 && d < stop_dist_ && !std::isnan(d)) {
                    obstacle_points++;
                    if (obstacle_points > 10) { // Threshold to confirm obstacle
                        obstacle_detected = true;
                        break;
                    }
                }
            }
            if (obstacle_detected) break;
        }

        geometry_msgs::Twist twist;
        if (obstacle_detected) {
            ROS_WARN("Obstacle detected! Stopping and disabling Auto-Advance.");
            stopRobot();
            active_ = false; // SELF-DISABLE as requested
        } else {
            twist.linear.x = advance_speed_;
            cmd_pub_.publish(twist);
        }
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
    double stop_dist_, advance_speed_;
    double roi_width_pct_, roi_height_pct_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "obstacle_stop_node");
    ObstacleStop os;
    ros::spin();
    return 0;
}
