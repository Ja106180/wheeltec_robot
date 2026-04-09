#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server (Costmap Mode) for OpenClaw + WHEELTEC Integration.

Subscribes to ROS Navigation's local costmap to detect obstacles.
This provides 100% coordinate alignment with the navigation stack.
Matches ROS Navigation logic (pre-filtered obstacles + inflation).
"""

from __future__ import print_function

import json
import math
import rospy
import tf
import sensor_msgs.point_cloud2 as pc2
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, LaserScan
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using ROS Navigation's Local Costmap."""

    def __init__(self):
        # Parameters — defaults adapted for WHEELTEC
        costmap_topic         = rospy.get_param("~costmap_topic",      "/move_base/local_costmap/costmap")
        scan_topic            = rospy.get_param("~scan_topic",         "/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold",   0.45)
        self._base_frame      = rospy.get_param("~base_frame",         "base_footprint")
        self._min_pts         = rospy.get_param("~min_noise_points",   2)
        
        # Persistence (Memory): how long to keep points (in seconds)
        # Mimics Navigation's observation_persistence
        self._persistence     = rospy.get_param("~observation_persistence", 0.5)
        
        # FOOTPRINT Logic: Try to get from param server, otherwise use a safe default
        # Matches costmap_2d's footprint-based self-filtering
        self._footprint = rospy.get_param("move_base/local_costmap/footprint", None)
        if not self._footprint:
            # Fallback for top_akm_bs if param not set
            self._footprint = [[-0.13, -0.28], [-0.13, 0.28], [0.7, 0.28], [0.7, -0.28]]
            rospy.loginfo("LidarSkillServer: move_base footprint not found, using default for top_akm_bs.")
        else:
            rospy.loginfo("LidarSkillServer: Footprint loaded from param server.")

        # PC Memory: List of (bx, by, dist, timestamp)
        self._point_memory = []

        # TF Setup
        self._tf_listener = tf.TransformListener()
        
        # Status tracking
        self._last_costmap_time = 0
        self._latest_points     = []
        self._scan_stamp        = None

        # GLOBAL TOPIC for Green points in Web UI
        self._debug_pub  = rospy.Publisher("/openclaw/debug_cloud", PointCloud2, queue_size=1)

        # Listen to BOTH (Hybird Mode)
        rospy.Subscriber(costmap_topic, OccupancyGrid, self._costmap_cb, queue_size=1)
        rospy.Subscriber(scan_topic,    LaserScan,     self._scan_cb,    queue_size=1)

        # Services
        rospy.Service("~check_front",      Trigger, self._check_front)
        rospy.Service("~check_left",       Trigger, self._check_left)
        rospy.Service("~check_back",       Trigger, self._check_back)
        rospy.Service("~check_right",      Trigger, self._check_right)
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo("LidarSkillServer ready (Costmap-Driven Mode). Listening on %s", costmap_topic)



    def _scan_cb(self, scan_msg):
        """
        Fallback logic: Project raw LaserScan if Costmap is not available.
        Only runs if Costmap hasn't updated in over 1 second.
        """
        # If we are getting fresh costmap data, skip raw scan processing to save CPU
        if (rospy.get_time() - self._last_costmap_time) < 1.0:
            return

        try:
            # 1. Get Transform (laser -> base_footprint)
            self._tf_listener.waitForTransform(self._base_frame, scan_msg.header.frame_id, rospy.Time(0), rospy.Duration(0.5))
            (trans, rot) = self._tf_listener.lookupTransform(self._base_frame, scan_msg.header.frame_id, rospy.Time(0))
            
            import tf.transformations as tft
            mat = tft.quaternion_matrix(rot)
            mat[0][3] = trans[0]
            mat[1][3] = trans[1]
            mat[2][3] = trans[2]

            # 2. Manual Projection (Robust: no dependency on laser_geometry attributes)
            points_base = []
            debug_points = []
            
            angle = scan_msg.angle_min
            for r in scan_msg.ranges:
                if scan_msg.range_min < r < scan_msg.range_max:
                    # Laser frame coord
                    lx = r * math.cos(angle)
                    ly = r * math.sin(angle)
                    
                    # Transform to robot base frame
                    bx = mat[0][0]*lx + mat[0][1]*ly + mat[0][3]
                    by = mat[1][0]*lx + mat[1][1]*ly + mat[1][3]
                    
                    dist = math.sqrt(bx*bx + by*by)
                    if dist > 0.05: # Simple noise filter
                        points_base.append((bx, by, dist))
                        debug_points.append([bx, by, 0.0])
                
                angle += scan_msg.angle_increment

            # 3. Update Status
            now = rospy.Time.now()
            self._scan_stamp    = now
            self._latest_points = points_base

            # 4. Publish Debug (same as costmap)
            if debug_points:
                from std_msgs.msg import Header
                header = Header()
                header.stamp    = now
                header.frame_id = self._base_frame
                d_cloud = pc2.create_cloud_xyz32(header, debug_points)
                self._debug_pub.publish(d_cloud)

        except Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer Fallback Error: %s", str(e))

    def _costmap_cb(self, grid_msg):
        """
        Processes the local occupancy grid from navigate's costmap.
        Zero inversion risk: relying on navigation stack's already-correct coordinates.
        """
        self._last_costmap_time = rospy.get_time()
        try:
            # 1. Wait for TF (map/odom -> base_footprint)
            self._tf_listener.waitForTransform(
                self._base_frame,
                grid_msg.header.frame_id,
                rospy.Time(0),
                rospy.Duration(1.0)
            )

            # 2. Get TF matrix
            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame,
                grid_msg.header.frame_id,
                rospy.Time(0)
            )
            import tf.transformations as tft
            mat = tft.quaternion_matrix(rot)
            mat[0][3] = trans[0]
            mat[1][3] = trans[1]
            mat[2][3] = trans[2]

            # 3. Process Grid
            res    = grid_msg.info.resolution
            width  = grid_msg.info.width
            origin = grid_msg.info.origin.position
            
            points_base = []
            debug_points_robot = []

            for y_idx in range(grid_msg.info.height):
                for x_idx in range(width):
                    idx = y_idx * width + x_idx
                    cost = grid_msg.data[idx]
                    
                    if cost >= 90: # Lethal obstacle or very high cost
                        # Coordinate in costmap frame (usually 'map' or 'odom')
                        mx = origin.x + x_idx * res
                        my = origin.y + y_idx * res
                        
                        # Transform to robot base frame
                        bx = mat[0][0]*mx + mat[0][1]*my + mat[0][3]
                        by = mat[1][0]*mx + mat[1][1]*my + mat[1][3]
                        
                        dist = math.sqrt(bx*bx + by*by)
                        
                        # Note: Costmap usually has the footprint cleared, 
                        # but we do a safe-check for very close noise.
                        if dist < 0.1: continue

                        points_base.append((bx, by, dist))
                        debug_points_robot.append([bx, by, 0.0])

            # 4. Obstacle Memory (Minimal persistence for costmap, it's already stable)
            now = rospy.Time.now()
            self._scan_stamp    = now
            self._latest_points = points_base
            # Persistence is handled by the costmap rolling window/update rate.

            # 5. Publish Filtered PointCloud to Web UI (in base_footprint frame)
            if debug_points_robot:
                from std_msgs.msg import Header
                header = Header()
                header.stamp    = now
                header.frame_id = self._base_frame
                d_cloud = pc2.create_cloud_xyz32(header, debug_points_robot)
                self._debug_pub.publish(d_cloud)

        except tf.Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer Costmap TF Error: %s", str(e))
        except Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer Costmap Error: %s", str(e))



    @staticmethod
    def _in_sector(bx, by, direction):
        """
        Determines if a point is in a specific sector relative to robot.
        Uses atan2 for standard robot geometry (matching navigation planners).
        """
        angle = math.atan2(by, bx)
        if direction == "front":
            return abs(angle) < (math.pi / 4.0) # -45 to +45 deg
        elif direction == "back":
            return abs(angle) > (3.0 * math.pi / 4.0) # > 135 or < -135 deg
        elif direction == "left":
            return (math.pi / 4.0) <= angle <= (3.0 * math.pi / 4.0) # 45 to 135 deg
        elif direction == "right":
            return (-3.0 * math.pi / 4.0) <= angle <= (-math.pi / 4.0) # -135 to -45 deg
        return False

    def _get_sector_info(self, direction, threshold_m, min_pts):
        """Aggregate information for a specific sector using buffered memory."""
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

        if len(threshold_pts) >= min_pts:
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
