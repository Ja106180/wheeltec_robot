#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw + WHEELTEC Integration.

Uses tf2_ros and tf2_sensor_msgs for robust PointCloud2 transformation.
"""

from __future__ import print_function

import json
import math
import rospy
import tf2_ros
import tf2_sensor_msgs
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan, PointCloud2
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using official tf2 PointCloud2 transformation."""

    def __init__(self):
        # Parameters — defaults adapted for WHEELTEC
        scan_topic            = rospy.get_param("~scan_topic",         "/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold",   0.45)
        self._base_frame      = rospy.get_param("~base_frame",         "base_footprint")
        self._min_pts         = rospy.get_param("~min_noise_points",   2)
        self._self_filter_m   = rospy.get_param("~self_filter_radius", 0.15)

        # TF2 Setup
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)
        
        self._projector = lg.LaserProjection()

        # Latest transformed points: list of (bx, by, dist)
        self._latest_points = []
        self._scan_stamp    = None

        # GLOBAL TOPIC for Cyan/Green points in Web UI
        self._debug_pub  = rospy.Publisher("/openclaw/debug_cloud", PointCloud2, queue_size=1)

        # Subscribe to laser scan
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Services
        rospy.Service("~check_front",      Trigger, self._check_front)
        rospy.Service("~check_left",       Trigger, self._check_left)
        rospy.Service("~check_back",       Trigger, self._check_back)
        rospy.Service("~check_right",      Trigger, self._check_right)
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo("LidarSkillServer ready (TF2 Mode). Listening on %s", scan_topic)

    def _scan_cb(self, scan_msg):
        """High-reliability PointCloud2 transformation using tf2_sensor_msgs."""
        try:
            # 1. Project LaserScan to PointCloud2 (in source frame)
            cloud_in = self._projector.projectLaser(scan_msg)

            # 2. Lookup Transform and Transform Cloud
            trans = self._tf_buffer.lookup_transform(
                self._base_frame, 
                cloud_in.header.frame_id, 
                rospy.Time(0), 
                rospy.Duration(1.0)
            )
            
            # Lidar position in base_frame
            lx_base = trans.transform.translation.x
            ly_base = trans.transform.translation.y

            # transform the whole cloud efficiently
            cloud_out = tf2_sensor_msgs.do_transform_cloud(cloud_in, trans)

            # 3. Filter points for internal logic
            points = []
            debug_points = []
            
            for p in pc2.read_points(cloud_out, field_names=("x", "y", "z"), skip_nans=True):
                bx, by = p[0], p[1]
                
                # DISTANCE RELATIVE TO LIDAR (for thresholding)
                # This ensures obstacle detection works regardless of robot size/lidar offset.
                dx = bx - lx_base
                dy = by - ly_base
                dist_l = math.sqrt(dx*dx + dy*dy)
                
                # Check 0.0 glitch or noise
                if dist_l < 0.05: continue
                
                # SELF-FILTER: Ignore robot body near lidar
                if dist_l < self._self_filter_m: continue

                # We store (bx, by) for sector logic, and dist_l for thresholding
                points.append((bx, by, dist_l))
                debug_points.append([bx, by, 0.0])

            self._latest_points = points
            self._scan_stamp    = rospy.Time.now()

            # 4. Publish Filtered PointCloud to Web UI
            if debug_points:
                header = cloud_out.header
                header.stamp    = rospy.Time.now()
                header.frame_id = self._base_frame
                d_cloud = pc2.create_cloud_xyz32(header, debug_points)
                self._debug_pub.publish(d_cloud)

        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer TF2 Lookup Error: %s", str(e))
        except Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer Unexpected Error: %s", str(e))


    @staticmethod
    def _in_sector(bx, by, direction):
        if direction == "front":
            return bx > 0 and abs(by) < bx
        elif direction == "back":
            return bx < 0 and abs(by) < abs(bx)
        elif direction == "left":
            return by > 0 and abs(bx) < by
        elif direction == "right":
            return by < 0 and abs(bx) < abs(by)
        return False

    def _get_sector_info(self, direction, threshold_m, min_pts):
        min_dist        = float("inf")
        valid_count     = 0
        threshold_pts   = []

        for bx, by, dist in self._latest_points:
            if self._in_sector(bx, by, direction):
                valid_count += 1
                if dist <= threshold_m:
                    threshold_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        if len(threshold_pts) > min_pts:
            min_dist = min(threshold_pts)
        else:
            if min_dist == float("inf"):
                min_dist = -1.0

        return min_dist, valid_count

    def _check_scan_available(self):
        if not self._latest_points or self._scan_stamp is None:
            return False
        return (rospy.Time.now() - self._scan_stamp).to_sec() <= 2.0

    def _make_obstacle_response(self, direction):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = "no_lidar_data"
            return resp

        min_dist, count = self._get_sector_info(direction, self._default_threshold, self._min_pts)
        has_obs = (0 < min_dist <= self._default_threshold)
        resp.success = True
        resp.message = json.dumps({
            "direction": direction,
            "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
            "has_obstacle": has_obs
        })
        return resp

    def _check_front(self, req): return self._make_obstacle_response("front")
    def _check_left(self,  req): return self._make_obstacle_response("left")
    def _check_back(self,  req): return self._make_obstacle_response("back")
    def _check_right(self, req): return self._make_obstacle_response("right")

    def _scan_environment(self, req):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = "unavailable"
            return resp

        sectors = {}
        for d in ["front", "left", "back", "right"]:
            min_dist, count = self._get_sector_info(d, self._default_threshold, self._min_pts)
            sectors[d] = {
                "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
                "has_obstacle": (0 < min_dist <= self._default_threshold)
            }
        resp.success = True
        resp.message = json.dumps({"sectors": sectors, "summary": "Scan complete."})
        return resp


def main():
    rospy.init_node("lidar_skill_server")
    LidarSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
