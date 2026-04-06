#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
LiDAR Skill Server for OpenClaw + WHEELTEC Integration (TF-based).

Adapted for WHEELTEC robot:
  - Default scan topic: /scan (WHEELTEC standard)
  - Default base frame:  base_footprint (WHEELTEC standard)
  - Default laser frame: laser (WHEELTEC standard)

Services (all std_srvs/Trigger, response message is JSON):
  ~check_front       - Is there an obstacle ahead?
  ~check_left        - Is there an obstacle to the left?
  ~check_back        - Is there an obstacle behind?
  ~check_right       - Is there an obstacle to the right?
  ~scan_environment  - Full 4-direction scan summary
"""

from __future__ import print_function

import json
import math
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger, TriggerResponse


class LidarSkillServer(object):
    """Provides obstacle detection using TF-transformed points in base_footprint frame."""

    def __init__(self):
        # Parameters — defaults adapted for WHEELTEC
        scan_topic            = rospy.get_param("~scan_topic",         "/scan")
        self._default_threshold = rospy.get_param("~obstacle_threshold",   0.45)
        # 优先读取 WHEELTEC 全局参数服务器
        self._front_offset    = rospy.get_param("/turn_on_wheeltec_robot/front_of_wheel", 0.70)
        self._rear_offset     = rospy.get_param("/turn_on_wheeltec_robot/back_of_wheel",  0.13)
        self._side_offset     = rospy.get_param("/turn_on_wheeltec_robot/wheel_track",    0.28)
        
        self._base_frame      = rospy.get_param("~base_frame",         "base_footprint")
        self._laser_frame     = rospy.get_param("~laser_frame",        "laser")
        # 噪点阈值提高到 5
        self._min_pts         = rospy.get_param("~min_noise_points",   5)

        # TF tools
        self._projector   = lg.LaserProjection()
        self._tf_listener = tf.TransformListener()

        # Latest transformed points: list of (bx, by, dist)
        self._latest_points = []
        self._scan_stamp    = None

        # Subscribe to laser scan
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Services
        rospy.Service("~check_front",      Trigger, self._check_front)
        rospy.Service("~check_left",       Trigger, self._check_left)
        rospy.Service("~check_back",       Trigger, self._check_back)
        rospy.Service("~check_right",      Trigger, self._check_right)
        rospy.Service("~scan_environment", Trigger, self._scan_environment)

        rospy.loginfo(
            "LidarSkillServer ready (WHEELTEC TF mode). Listening on %s | base_frame=%s | laser_frame=%s",
            scan_topic, self._base_frame, self._laser_frame
        )

    # ------------------------------------------------------------------
    # LaserScan callback: project + transform into base_footprint frame
    # ------------------------------------------------------------------
    def _scan_cb(self, scan_msg):
        try:
            tf_time = rospy.Time(0)
            self._tf_listener.waitForTransform(
                self._base_frame, self._laser_frame,
                tf_time, rospy.Duration(1.0)
            )

            cloud_msg = self._projector.projectLaser(scan_msg)

            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame, self._laser_frame, tf_time
            )

            cos_yaw, sin_yaw = self._quat_to_yaw_cossin(rot)
            tx, ty = trans[0], trans[1]

            points = []
            for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                lx, ly = p[0], p[1]
                
                # 终极暴力过滤：强制忽略雷达镜头 25 厘米以内的所有点（通常为雷达底座、线缆、支架噪音）。
                # 这个设置比导航更为激进，能彻底杀灭 5-10cm 的虚假幽灵。
                if (lx * lx + ly * ly) < 0.0625: # 0.25m * 0.25m
                    continue

                bx = cos_yaw * lx - sin_yaw * ly + tx
                by = sin_yaw * lx + cos_yaw * ly + ty

                # 过滤器 2：物理足迹排除。冗余增大到 10cm。
                if -(self._rear_offset + 0.10) <= bx <= (self._front_offset + 0.10) and \
                   -(self._side_offset + 0.10) <= by <= (self._side_offset + 0.10):
                    continue

                dist = math.sqrt(bx * bx + by * by)
                points.append((bx, by, dist))

            self._latest_points = points
            self._scan_stamp    = rospy.Time.now()

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "LidarSkillServer TF error: %s", str(e))

    @staticmethod
    def _quat_to_yaw_cossin(q):
        x, y, z, w = q
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return math.cos(yaw), math.sin(yaw)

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

        if direction == "front":
            offset = self._front_offset
        elif direction == "back":
            offset = self._rear_offset
        else:
            offset = self._side_offset

        dynamic_threshold = offset + threshold_m

        for bx, by, dist in self._latest_points:
            if self._in_sector(bx, by, direction):
                valid_count += 1
                if dist <= dynamic_threshold:
                    threshold_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        if len(threshold_pts) >= min_pts:
            res_dist = min(threshold_pts) - offset
            # 10cm 软件容错：过滤掉极其贴近车身的虚假波动
            return (res_dist if res_dist > 0.10 else -1.0), valid_count
        else:
            if min_dist == float("inf"):
                min_dist = -1.0
            else:
                res_dist = min_dist - offset
                min_dist = (res_dist if res_dist > 0.10 else -1.0)

        return min_dist, valid_count

    def _check_scan_available(self):
        if not self._latest_points or self._scan_stamp is None:
            return False
        return (rospy.Time.now() - self._scan_stamp).to_sec() <= 2.0

    def _make_obstacle_response(self, direction):
        resp = TriggerResponse()
        if not self._check_scan_available():
            resp.success = False
            resp.message = json.dumps(
                {"error": "No lidar data or TF not ready. Is the LiDAR running?"}
            )
            return resp

        min_dist, count = self._get_sector_info(
            direction, self._default_threshold, self._min_pts
        )
        has_obstacle = (0 < min_dist <= self._default_threshold)
        resp.success = True
        resp.message = json.dumps({
            "direction":      direction,
            "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
            "has_obstacle":   has_obstacle,
            "threshold_m":    self._default_threshold,
            "valid_points":   count,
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
            resp.message = json.dumps(
                {"error": "No lidar data or TF not ready."}
            )
            return resp

        direction_cn = {"front": "前方", "left": "左侧", "back": "后方", "right": "右侧"}
        sectors = {}
        parts   = []

        for d in ["front", "left", "back", "right"]:
            min_dist, count = self._get_sector_info(
                d, self._default_threshold, self._min_pts
            )
            has_obs = (0 < min_dist <= self._default_threshold)
            sectors[d] = {
                "min_distance_m": round(min_dist, 3) if min_dist > 0 else None,
                "has_obstacle":   has_obs,
                "valid_points":   count,
            }
            dist = sectors[d]["min_distance_m"]
            if dist is None or dist < 0:
                parts.append("{}: 无数据".format(direction_cn[d]))
            else:
                tag = " [有障碍物!]" if has_obs else ""
                parts.append("{}: {:.2f}m{}".format(direction_cn[d], dist, tag))

        resp.success = True
        resp.message = json.dumps({
            "sectors":     sectors,
            "threshold_m": self._default_threshold,
            "summary":     ", ".join(parts),
        })
        return resp


def main():
    rospy.init_node("lidar_skill_server")
    LidarSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
