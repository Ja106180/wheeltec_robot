#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Safe Move Server for OpenClaw + WHEELTEC Integration.

Adapted for WHEELTEC Ackermann-steering robot:
  - Only forward/backward supported (no lateral strafe)
  - Uses /cmd_vel directly
  - Default scan topic: /scan, base_frame: base_footprint, laser_frame: laser

Services (all std_srvs/Trigger, response message is JSON):
  ~safe_move_forward   - Move forward  until obstacle in front  or timeout
  ~safe_move_backward  - Move backward until obstacle behind    or timeout
"""

from __future__ import print_function

import json
import math
import threading
import rospy
import tf
import laser_geometry.laser_geometry as lg
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from openclaw_wheeltec.srv import MoveTimed, MoveTimedResponse


class SafeMoveServer(object):
    """Move the robot while monitoring LiDAR for obstacles in real time."""

    _DIR_VEL = {
        "forward":  ( 1.0,  0.0),
        "backward": (-1.0,  0.0),
    }

    def __init__(self):
        scan_topic              = rospy.get_param("~scan_topic",         "/scan")
        self._base_frame        = rospy.get_param("~base_frame",         "base_footprint")
        self._laser_frame       = rospy.get_param("~laser_frame",        "laser")
        self._safe_distance      = rospy.get_param("~safe_distance",     0.45)
        # 优先读取 WHEELTEC 系统的全局参数，确保与导航系统对齐
        self._front_offset       = rospy.get_param("/turn_on_wheeltec_robot/front_of_wheel", 0.70)
        self._rear_offset        = rospy.get_param("/turn_on_wheeltec_robot/back_of_wheel",  0.13)
        self._side_offset        = rospy.get_param("/turn_on_wheeltec_robot/wheel_track",    0.28)
        
        self._linear_speed       = rospy.get_param("~linear_speed",      0.25)
        self._max_duration      = rospy.get_param("~max_duration",       10.0)
        self._check_rate        = rospy.get_param("~check_rate",         10.0)
        # 提高噪点阈值：必须连续发现 5 个点才判定为障碍物，过滤支架反光
        self._min_noise_pts     = rospy.get_param("~min_noise_points",   5)

        self._projector   = lg.LaserProjection()
        self._tf_listener = tf.TransformListener()

        self._lock          = threading.Lock()
        self._latest_points = []
        self._scan_stamp    = None

        self._cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        rospy.Subscriber(scan_topic, LaserScan, self._scan_cb, queue_size=1)

        # Only forward/backward for Ackermann steering
        rospy.Service("~safe_move_forward",  MoveTimed, self._srv_forward)
        rospy.Service("~safe_move_backward", MoveTimed, self._srv_backward)

        rospy.loginfo(
            "SafeMoveServer ready (WHEELTEC Ackermann). speed=%.2f m/s | front/rear_offset=%.2f/%.2f m | safe_dist=%.2f m | max_duration=%.1f s",
            self._linear_speed, self._front_offset, self._rear_offset, self._safe_distance, self._max_duration
        )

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
                # 只要在这个盒子里，不管是任何传感器抖动，一律不计入障碍物。
                if -(self._rear_offset + 0.10) <= bx <= (self._front_offset + 0.10) and \
                   -(self._side_offset + 0.10) <= by <= (self._side_offset + 0.10):
                    continue

                dist = math.sqrt(bx * bx + by * by)
                points.append((bx, by, dist))

            with self._lock:
                self._latest_points = points
                self._scan_stamp    = rospy.Time.now()

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "SafeMoveServer TF error: %s", str(e))

    @staticmethod
    def _quat_to_yaw_cossin(q):
        x, y, z, w = q
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return math.cos(yaw), math.sin(yaw)

    @staticmethod
    def _in_sector(bx, by, direction):
        if direction == "forward":
            return bx > 0 and abs(by) < bx
        elif direction == "backward":
            return bx < 0 and abs(by) < abs(bx)
        return False

    def _has_obstacle(self, direction):
        with self._lock:
            points = list(self._latest_points)
            stamp  = self._scan_stamp

        if stamp is None or (rospy.Time.now() - stamp).to_sec() > 2.0:
            return False, -1.0

        close_pts = []
        min_dist  = float("inf")

        if direction == "forward":
            dynamic_threshold = self._front_offset + self._safe_distance
            robot_offset = self._front_offset
        else:
            dynamic_threshold = self._rear_offset + self._safe_distance
            robot_offset = self._rear_offset

        for bx, by, dist in points:
            if self._in_sector(bx, by, direction):
                if dist <= dynamic_threshold:
                    close_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        if len(close_pts) >= self._min_noise_pts:
            final_dist = min(close_pts) - robot_offset
            # 引入 10cm 的公差带：如果距离极其接近车身，视为计算误差或自身噪声，不触发报警
            return (final_dist > 0.10), final_dist

        if min_dist == float("inf"):
            return False, -1.0
        
        final_dist = min_dist - robot_offset
        return (final_dist > 0.10 and final_dist <= self._safe_distance), final_dist

    def _safe_move(self, direction, duration=None):
        resp = MoveTimedResponse()

        target_duration = duration if (duration is not None and duration > 0) else self._max_duration
        vel_sign_x, vel_sign_y = self._DIR_VEL[direction]
        move_cmd = Twist()
        move_cmd.linear.x = vel_sign_x * self._linear_speed

        stop_cmd = Twist()

        rate = rospy.Rate(self._check_rate)
        t_start = rospy.Time.now()
        stopped_reason = "max_duration_reached"
        obstacle_dist  = None

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - t_start).to_sec()

            if elapsed >= target_duration:
                break

            has_obs, dist = self._has_obstacle(direction)
            if has_obs:
                stopped_reason = "obstacle_detected"
                obstacle_dist  = round(dist, 3)
                break

            self._cmd_vel_pub.publish(move_cmd)

            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                stopped_reason = "interrupted"
                break

        self._cmd_vel_pub.publish(stop_cmd)
        elapsed = round((rospy.Time.now() - t_start).to_sec(), 2)

        direction_cn = {"forward": "前方", "backward": "后方"}

        if stopped_reason == "obstacle_detected":
            summary = "小车已安全停车！{}发现障碍物，距离 {:.2f} 米，已行驶约 {:.1f} 秒。".format(
                direction_cn[direction], obstacle_dist, elapsed
            )
        elif stopped_reason == "max_duration_reached":
            summary = "小车已到达移动时间 ({:.1f} 秒)，自动停止。未发现障碍物。".format(elapsed)
        else:
            summary = "小车移动被中断，已停车。"

        resp.success = True
        resp.message = json.dumps({
            "action":              "safe_move_" + direction,
            "success":             True,
            "stopped_reason":      stopped_reason,
            "obstacle_distance_m": obstacle_dist,
            "elapsed_time_s":      elapsed,
            "threshold_m":         self._safe_distance,
            "summary":             summary,
        })
        return resp

    def _srv_forward(self,  req): return self._safe_move("forward", req.duration)
    def _srv_backward(self, req): return self._safe_move("backward", req.duration)


def main():
    rospy.init_node("safe_move_server")
    SafeMoveServer()
    rospy.spin()


if __name__ == "__main__":
    main()
