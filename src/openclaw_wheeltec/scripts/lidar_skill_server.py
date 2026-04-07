#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw + WHEELTEC Integration (TF-based).

Adapted for WHEELTEC robot:
  - Default scan topic: /scan (WHEELTEC standard)
  - Default base frame:  base_footprint (WHEELTEC standard)
  - Default laser frame: laser (WHEELTEC standard)
"""

from __future__ import print_function

import json
import math
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using TF-transformed points in base_footprint frame."""

    def __init__(self):
        # Parameters — defaults adapted for WHEELTEC
        scan_topic            = rospy.get_param("~scan_topic",         "/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold",   0.45)
        self._base_frame      = rospy.get_param("~base_frame",         "base_footprint")
        self._laser_frame     = rospy.get_param("~laser_frame",        "laser")
        self._min_pts         = rospy.get_param("~min_noise_points",   2)
        self._self_filter_m   = rospy.get_param("~self_filter_radius", 0.15)

        # TF tools
        self._projector   = lg.LaserProjection()
        self._tf_listener = tf.TransformListener()

        # Latest transformed points: list of (bx, by, dist)
        self._latest_points = []
        self._scan_stamp    = None

        # Debug Cloud Publisher (for Web UI comparison)
        self._debug_pub  = rospy.Publisher("~debug_cloud", PointCloud2, queue_size=1)

        # Subscribe to laser scan
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Services
        rospy.Service("~check_front",      Trigger, self._check_front)
        rospy.Service("~check_left",       Trigger, self._check_left)
        rospy.Service("~check_back",       Trigger, self._check_back)
        rospy.Service("~check_right",      Trigger, self._check_right)
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo(
            "LidarSkillServer ready (WHEELTEC TF mode). Listening on %s | base_frame=%s",
            scan_topic, self._base_frame
        )

    # ------------------------------------------------------------------
    # LaserScan callback: project + transform into base_footprint frame
    # ------------------------------------------------------------------
    def _scan_cb(self, scan_msg):
        try:
            tf_time = rospy.Time(0)
            src_frame = scan_msg.header.frame_id

            cloud_msg = self._projector.projectLaser(scan_msg)

            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame, src_frame, tf_time
            )

            # Use standard TF matrix conversion
            mat = self._tf_listener.fromTranslationRotation(trans, rot)

            points = []
            debug_points = []
            for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                lx, ly, lz = p[0], p[1], p[2]
                
                # Raw dist filter (ignore 0.0)
                r_dist = math.sqrt(lx*lx + ly*ly + lz*lz)
                if r_dist < 0.05: continue
                
                bx = mat[0][0]*lx + mat[0][1]*ly + mat[0][2]*lz + mat[0][3]
                by = mat[1][0]*lx + mat[1][1]*ly + mat[1][2]*lz + mat[1][3]
                dist = math.sqrt(bx * bx + by * by)
                
                # SELF-FILTER (Robot body)
                if dist < self._self_filter_m: continue

                points.append((bx, by, dist))
                debug_points.append([bx, by, 0.0])

            self._latest_points = points
            self._scan_stamp    = rospy.Time.now()

            # Publish Debug Cloud (Cyan points in Web UI)
            if debug_points:
                header = scan_msg.header
                header.frame_id = self._base_frame
                d_cloud = pc2.create_cloud_xyz32(header, debug_points)
                self._debug_pub.publish(d_cloud)

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer TF error: %s", str(e))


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
            resp.message = json.dumps({"error": "No lidar data."})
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
            resp.message = json.dumps({"error": "Unavailable"})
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
