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
        self._obstacle_threshold = rospy.get_param("~obstacle_threshold", 0.45)
        self._linear_speed      = rospy.get_param("~linear_speed",       0.25)
        self._max_duration      = rospy.get_param("~max_duration",       10.0)
        self._check_rate        = rospy.get_param("~check_rate",         10.0)
        self._min_noise_pts     = rospy.get_param("~min_noise_points",   2)
        self._self_filter_m     = rospy.get_param("~self_filter_radius", 0.15)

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
            "SafeMoveServer ready (WHEELTEC Ackermann). speed=%.2f m/s | threshold=%.2f m | max_duration=%.1f s",
            self._linear_speed, self._obstacle_threshold, self._max_duration
        )

    def _scan_cb(self, scan_msg):
        try:
            tf_time = rospy.Time(0)
            src_frame = scan_msg.header.frame_id

            cloud_msg = self._projector.projectLaser(scan_msg)

            (trans, rot) = self._tf_listener.lookupTransform(
                self._base_frame, src_frame, tf_time
            )

            # Use standard TF matrix conversion to handle any orientation (flipped, tilted, etc.)
            mat = self._tf_listener.fromTranslationRotation(trans, rot)
            
            # Lidar position in base_frame
            lx_base = trans[0]
            ly_base = trans[1]

            points = []
            for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                # [lx, ly, lz] in laser frame -> [bx, by, bz] in base frame
                lx, ly, lz = p[0], p[1], p[2]
                
                # Filter out pure 0.0 distance points (driver artifacts / no return)
                r_dist = math.sqrt(lx*lx + ly*ly + lz*lz)
                if r_dist < 0.05: continue
                
                bx = mat[0][0]*lx + mat[0][1]*ly + mat[0][2]*lz + mat[0][3]
                by = mat[1][0]*lx + mat[1][1]*ly + mat[1][2]*lz + mat[1][3]
                
                # DISTANCE RELATIVE TO LIDAR (for thresholding)
                dx = bx - lx_base
                dy = by - ly_base
                dist_l = math.sqrt(dx*dx + dy*dy)
                
                # SELF-FILTER: Ignore points that are physically inside the robot's footprint
                if dist_l < self._self_filter_m: continue

                points.append((bx, by, dist_l))

            with self._lock:
                self._latest_points = points
                self._scan_stamp    = rospy.Time.now()

        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as e:
            rospy.logwarn_throttle(5.0, "SafeMoveServer TF error: %s", str(e))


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

        for bx, by, dist in points:
            if self._in_sector(bx, by, direction):
                if dist <= self._obstacle_threshold:
                    close_pts.append(dist)
                elif dist < min_dist:
                    min_dist = dist

        if len(close_pts) > self._min_noise_pts:
            return True, min(close_pts)

        if min_dist == float("inf"):
            return False, -1.0
        return False, min_dist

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
            "threshold_m":         self._obstacle_threshold,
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
