#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw + WHEELTEC Integration.

Uses projectLaser() + manual TF matrix application to correctly
transform scan points into the robot base frame.
Matches Navigation logic (Footprint filtering + persistence).
"""

from __future__ import print_function

import json
import math
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan, PointCloud2
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using projectLaser + TF matrix (Navigation-grade)."""

    def __init__(self):
        # Parameters — defaults adapted for WHEELTEC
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

        # TF1 Setup — matches Navigation's projector_.transformLaserScanToPointCloud(*tf_)
        self._tf_listener = tf.TransformListener()
        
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

        rospy.loginfo("LidarSkillServer ready (Navigation-Grade Mode). Listening on %s", scan_topic)

    def _scan_cb(self, scan_msg):
        """Navigation-grade PointCloud2 transformation and footprint filtering.
        
        Python's LaserProjection only has projectLaser() (C++ also has
        transformLaserScanToPointCloud). So we:
          1. projectLaser() → cloud in laser frame
          2. Manually apply laser→base_footprint TF rotation matrix
        This correctly handles the yaw=π rotation for reversed LiDAR mounting.
        """
        try:
            # 1. Wait for TF to be available
            #    Use rospy.Time(0) = "latest available" to avoid startup
            #    extrapolation errors (scan arrives before TF buffer is ready)
            self._tf_listener.waitForTransform(
                self._base_frame,
                scan_msg.header.frame_id,
                rospy.Time(0),
                rospy.Duration(1.0)
            )

            # 2. Project LaserScan to PointCloud2 in laser frame
            cloud_in = self._projector.projectLaser(scan_msg)

            # 3. Get TF rotation matrix from laser → base_footprint
            #    For WHEELTEC: this includes yaw=π to correct the reversed LiDAR mounting
            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame,
                scan_msg.header.frame_id,
                rospy.Time(0)
            )
            # Build 4x4 homogeneous transform matrix from quaternion + translation
            import tf.transformations as tft
            mat = tft.quaternion_matrix(rot)
            mat[0][3] = trans[0]
            mat[1][3] = trans[1]
            mat[2][3] = trans[2]

            # 4. Apply TF to each point and filter using Footprint Polygon
            points = []
            debug_points = []
            
            for p in pc2.read_points(cloud_in, field_names=("x", "y", "z"), skip_nans=True):
                # Apply rotation + translation (laser frame → base_footprint frame)
                lx, ly, lz = p[0], p[1], p[2]
                bx = mat[0][0]*lx + mat[0][1]*ly + mat[0][2]*lz + mat[0][3]
                by = mat[1][0]*lx + mat[1][1]*ly + mat[1][2]*lz + mat[1][3]

                dist = math.sqrt(bx*bx + by*by)
                
                # Hardware noise filter
                if dist < 0.05: continue
                
                # FOOTPRINT FILTER: Ignore robot body using polygon check
                if self._is_inside_footprint(bx, by):
                    continue

                points.append((bx, by, dist))
                debug_points.append([bx, by, 0.0])

            # 5. Obstacle Memory (Persistence Logic)
            now = rospy.Time.now()
            new_memory = []
            
            # Keep existing points that haven't aged out
            for p in self._point_memory:
                if (now - p[3]).to_sec() < self._persistence:
                    new_memory.append(p)
            
            # Add new points
            for pt in points:
                new_memory.append((pt[0], pt[1], pt[2], now))
            
            self._point_memory = new_memory
            self._scan_stamp    = now

            # Sync processed list for sector logic
            self._latest_points = [(p[0], p[1], p[2]) for p in self._point_memory]

            # 6. Publish Filtered PointCloud to Web UI
            if debug_points:
                from std_msgs.msg import Header
                header = Header()
                header.stamp    = now
                header.frame_id = self._base_frame
                d_cloud = pc2.create_cloud_xyz32(header, debug_points)
                self._debug_pub.publish(d_cloud)

        except tf.Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer TF Lookup Error: %s", str(e))
        except Exception as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer Unexpected Error: %s", str(e))


    def _is_inside_footprint(self, x, y):
        """Robust Point-in-Polygon logic for robot self-filtering (Navigation Standard)."""
        n = len(self._footprint)
        inside = False
        p1x, p1y = self._footprint[0]
        for i in range(n + 1):
            p2x, p2y = self._footprint[i % n]
            if y > min(p1y, p2y):
                if y <= max(p1y, p2y):
                    if x <= max(p1x, p2x):
                        if p1y != p2y:
                            xints = (y - p1y) * (p2x - p1x) / (p2y - p1y) + p1x
                        if p1x == p2x or x <= xints:
                            inside = not inside
            p1x, p1y = p2x, p2y
        return inside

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
