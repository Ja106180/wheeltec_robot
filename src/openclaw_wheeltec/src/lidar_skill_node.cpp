#include <ros/ros.h>
#include <jsoncpp/json/json.h>
#include <math.h>
#include <mutex>

#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_srvs/Trigger.h>

#include <tf/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <laser_geometry/laser_geometry.h>

class LidarSkillNode {
public:
    LidarSkillNode() : tf_listener_(tf_buffer_) {
        ros::NodeHandle nh;
        ros::NodeHandle pnh("~");

        // Parameters
        pnh.param<std::string>("costmap_topic", costmap_topic_, "/move_base/local_costmap/costmap");
        pnh.param<std::string>("scan_topic", scan_topic_, "/scan");
        pnh.param<std::string>("base_frame", base_frame_, "base_footprint");
        pnh.param<double>("obstacle_threshold", obstacle_threshold_, 0.45);
        pnh.param<int>("min_noise_points", min_noise_points_, 2);

        // Publishers
        debug_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/openclaw/debug_cloud", 1);

        // Subscribers (Hybrid)
        costmap_sub_ = nh.subscribe(costmap_topic_, 1, &LidarSkillNode::costmapCallback, this);
        scan_sub_    = nh.subscribe(scan_topic_, 1, &LidarSkillNode::scanCallback, this);

        // Services
        services_.push_back(pnh.advertiseService("check_front", &LidarSkillNode::checkFront, this));
        services_.push_back(pnh.advertiseService("check_left", &LidarSkillNode::checkLeft, this));
        services_.push_back(pnh.advertiseService("check_back", &LidarSkillNode::checkBack, this));
        services_.push_back(pnh.advertiseService("check_right", &LidarSkillNode::checkRight, this));
        services_.push_back(pnh.advertiseService("scan_environment", &LidarSkillNode::scanEnvironment, this));

        ROS_INFO("LidarSkillNode initialized (C++ Hybrid Mode). Base Frame: %s", base_frame_.c_str());
    }

private:
    struct Point { float x, y, dist; };

    void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        last_costmap_time_ = ros::Time::now();
        
        geometry_msgs::TransformStamped transform;
        try {
            // Use ros::Time(0) to get the latest available transform and avoid extrapolation errors
            transform = tf_buffer_.lookupTransform(base_frame_, msg->header.frame_id, ros::Time(0));
        } catch (tf2::TransformException &ex) {
            ROS_WARN_THROTTLE(5, "Costmap TF error: %s", ex.what());
            return;
        }

        std::vector<Point> points;
        std::vector<std::vector<float>> debug_points;

        float res = msg->info.resolution;
        float origin_x = msg->info.origin.position.x;
        float origin_y = msg->info.origin.position.y;
        
        // Convert transform to simple vars for performance
        tf2::Transform tf;
        tf2::fromMsg(transform.transform, tf);

        for (unsigned int y = 0; y < msg->info.height; ++y) {
            for (unsigned int x = 0; x < msg->info.width; ++x) {
                int8_t cost = msg->data[y * msg->info.width + x];
                if (cost >= 90) { // Lethal
                    tf2::Vector3 map_p(origin_x + x * res, origin_y + y * res, 0);
                    tf2::Vector3 base_p = tf * map_p;

                    float dist = sqrt(base_p.x()*base_p.x() + base_p.y()*base_p.y());
                    if (dist < 0.1) continue;

                    points.push_back({(float)base_p.x(), (float)base_p.y(), dist});
                    
                    // No manual inversion here anymore. Points should align with navigation footprint.
                    debug_points.push_back({(float)base_p.x(), (float)base_p.y(), 0.0f});
                }
            }
        }

        updatePoints(points, debug_points, ros::Time::now(), msg->header.frame_id);
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        // Fallback if costmap is stale (> 1s)
        if ((ros::Time::now() - last_costmap_time_).toSec() < 1.0) return;

        // 1. Project to PointCloud2 in LASER frame (for perfect visualization overlap)
        sensor_msgs::PointCloud2 cloud_laser;
        try {
            projector_.projectLaser(*msg, cloud_laser);
        } catch (std::exception &ex) {
            ROS_WARN_THROTTLE(5, "Scan project error: %s", ex.what());
            return;
        }

        // 2. Transform to base_footprint internally for SERVICE logic
        sensor_msgs::PointCloud2 cloud_base;
        try {
            geometry_msgs::TransformStamped trans = tf_buffer_.lookupTransform(
                base_frame_, msg->header.frame_id, ros::Time(0), ros::Duration(0.1));
            tf2_sm::do_transform_cloud(cloud_laser, cloud_base, trans);
        } catch (tf2::TransformException &ex) {
            ROS_WARN_THROTTLE(5, "Scan TF error: %s", ex.what());
            return;
        }

        std::vector<Point> points;
        std::vector<std::vector<float>> debug_points;

        // Extract transformed points for detection
        sensor_msgs::PointCloud2ConstIterator<float> iter_x_base(cloud_base, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y_base(cloud_base, "y");
        for (; iter_x_base != iter_x_base.end(); ++iter_x_base, ++iter_y_base) {
            float bx = *iter_x_base;
            float by = *iter_y_base;
            float dist = sqrt(bx*bx + by*by);
            if (dist > 0.05) points.push_back({bx, by, dist});
        }

        // Extract raw points for VISUALIZATION (in laser frame to match red dots)
        sensor_msgs::PointCloud2ConstIterator<float> iter_lx(cloud_laser, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_ly(cloud_laser, "y");
        for (; iter_lx != iter_lx.end(); ++iter_lx, ++iter_ly) {
            debug_points.push_back({*iter_lx, *iter_ly, 0.0f});
        }

        updatePoints(points, debug_points, msg->header.stamp, msg->header.frame_id);
    }

    void updatePoints(const std::vector<Point>& points, const std::vector<std::vector<float>>& debug_vec, ros::Time stamp, std::string debug_frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_points_ = points;
        last_update_stamp_ = stamp;

        if (!debug_vec.empty()) {
            sensor_msgs::PointCloud2 debug_cloud;
            debug_cloud.header.stamp = stamp;
            debug_cloud.header.frame_id = debug_frame; // USE LASER FRAME FOR OVERLAP
            debug_cloud.height = 1;
            debug_cloud.width = debug_vec.size();
            debug_cloud.is_dense = false;
            debug_cloud.is_bigendian = false;

            sensor_msgs::PointCloud2Modifier modifier(debug_cloud);
            modifier.setPointCloud2FieldsByString(1, "xyz");
            sensor_msgs::PointCloud2Iterator<float> iter_x(debug_cloud, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(debug_cloud, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(debug_cloud, "z");

            for (const auto& p : debug_vec) {
                *iter_x = p[0];
                *iter_y = p[1];
                *iter_z = p[2];
                ++iter_x; ++iter_y; ++iter_z;
            }
            debug_pub_.publish(debug_cloud);
        }
    }

    bool isAvailable() {
        if (latest_points_.empty() || last_update_stamp_.isZero()) return false;
        return (ros::Time::now() - last_update_stamp_).toSec() < 2.0;
    }

    std::string getSectorResult(std::string direction) {
        std::lock_guard<std::mutex> lock(mutex_);
        float min_dist = 1e6;
        int count = 0;

        for (const auto& p : latest_points_) {
            float angle = atan2(p.y, p.x);
            bool in_sector = false;
            // Standard Sector Logic relative to base_footprint
            if (direction == "front") in_sector = abs(angle) < (M_PI/4.0);
            else if (direction == "back") in_sector = abs(angle) > (3.0*M_PI/4.0);
            else if (direction == "left") in_sector = (angle >= M_PI/4.0 && angle <= 3.0*M_PI/4.0);
            else if (direction == "right") in_sector = (angle >= -3.0*M_PI/4.0 && angle <= -M_PI/4.0);

            if (in_sector) {
                count++;
                if (p.dist < min_dist) min_dist = p.dist;
            }
        }

        Json::Value root;
        root["direction"] = direction;
        // Logic check: if we have enough points and the closest is within threshold
        if (count >= min_noise_points_ && min_dist <= obstacle_threshold_) {
            root["has_obstacle"] = true;
            root["min_distance_m"] = round(min_dist * 1000.0) / 1000.0;
        } else {
            root["has_obstacle"] = false;
            root["min_distance_m"] = (min_dist < 1e5) ? (round(min_dist * 1000.0) / 1000.0) : Json::nullValue;
        }

        Json::FastWriter writer;
        return writer.write(root);
    }

    bool checkFront(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!isAvailable()) { res.success = false; res.message = "unavailable"; return true; }
        res.success = true; res.message = getSectorResult("front");
        return true;
    }
    bool checkLeft(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!isAvailable()) { res.success = false; res.message = "unavailable"; return true; }
        res.success = true; res.message = getSectorResult("left");
        return true;
    }
    bool checkBack(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!isAvailable()) { res.success = false; res.message = "unavailable"; return true; }
        res.success = true; res.message = getSectorResult("back");
        return true;
    }
    bool checkRight(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!isAvailable()) { res.success = false; res.message = "unavailable"; return true; }
        res.success = true; res.message = getSectorResult("right");
        return true;
    }

    bool scanEnvironment(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!isAvailable()) { res.success = false; res.message = "unavailable"; return true; }
        
        Json::Value root;
        Json::Value sectors;
        std::vector<std::string> dirs = {"front", "left", "back", "right"};
        for (const auto& d : dirs) {
            Json::Reader reader;
            Json::Value s_res;
            reader.parse(getSectorResult(d), s_res);
            sectors[d] = s_res;
        }
        root["sectors"] = sectors;
        root["summary"] = "Scan complete.";
        
        Json::FastWriter writer;
        res.success = true;
        res.message = writer.write(root);
        return true;
    }

    // ROS
    ros::Subscriber costmap_sub_, scan_sub_;
    ros::Publisher debug_pub_;
    std::vector<ros::ServiceServer> services_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf::TransformListener tf_listener_legacy_; // Needed for laser_geometry legacy API
    laser_geometry::LaserProjection projector_;

    // Data
    std::string costmap_topic_, scan_topic_, base_frame_;
    double obstacle_threshold_;
    int min_noise_points_;
    ros::Time last_costmap_time_ = ros::Time(0);
    ros::Time last_update_stamp_ = ros::Time(0);
    std::vector<Point> latest_points_;
    std::mutex mutex_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "lidar_skill_node");
    LidarSkillNode node;
    // Use AsyncSpinner to keep node responsive during service calls
    ros::AsyncSpinner spinner(2); 
    spinner.start();
    ros::waitForShutdown();
    return 0;
}
