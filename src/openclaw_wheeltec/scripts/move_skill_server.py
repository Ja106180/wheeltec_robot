#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Move Skill Server for OpenClaw + WHEELTEC Integration.

Adapted for WHEELTEC Ackermann-steering robot (top_akm_bs).
Unlike the UCAR version which uses /time_move service, this version
directly publishes /cmd_vel + sleep + zero-velocity stop.

Ackermann steering does NOT support:
  - Lateral strafing (no linear.y)
  - Diagonal movement

Services exposed (all use std_srvs/Trigger, response message is JSON):
  ~move_forward   - Move forward at set speed for set duration
  ~move_backward  - Move backward
  ~turn_left      - Turn left (in place or arc)
  ~turn_right     - Turn right (in place or arc)
  ~stop           - Emergency stop

Parameters (ROS private, set via launch or rosparam):
  ~linear_speed   (float, default 0.25) m/s
  ~angular_speed  (float, default 0.5)  rad/s
  ~move_duration  (float, default 1.0)  seconds
"""

from __future__ import print_function

import json
import rospy
from std_srvs.srv import Trigger, TriggerResponse
from geometry_msgs.msg import Twist
from openclaw_wheeltec.srv import MoveTimed, MoveTimedResponse


class MoveSkillServer(object):
    """Provides simple timed movement services using /cmd_vel + sleep."""

    def __init__(self):
        self._linear_speed  = rospy.get_param("~linear_speed",  0.25)   # m/s
        self._angular_speed = rospy.get_param("~angular_speed", 0.5)    # rad/s
        self._duration      = rospy.get_param("~move_duration", 1.0)    # seconds

        # Publisher for velocity commands
        self._cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        # Register skill services (Ackermann: no strafe, no diagonal)
        rospy.Service("~move_forward",  MoveTimed, self._move_forward)
        rospy.Service("~move_backward", MoveTimed, self._move_backward)
        rospy.Service("~turn_left",     MoveTimed, self._turn_left)
        rospy.Service("~turn_right",    MoveTimed, self._turn_right)
        rospy.Service("~stop",          Trigger, self._stop)

        rospy.loginfo(
            "MoveSkillServer ready (WHEELTEC Ackermann). speed=%.2fm/s angular=%.2frad/s duration=%.1fs",
            self._linear_speed, self._angular_speed, self._duration
        )

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    def _timed_move(self, linear_x=0.0, angular_z=0.0, duration=None):
        """Publish velocity for a set duration, then stop."""
        if duration is None:
            duration = self._duration

        move_cmd = Twist()
        move_cmd.linear.x = linear_x
        move_cmd.angular.z = angular_z

        stop_cmd = Twist()  # all zeros

        # Publish at 10 Hz for smooth control
        rate = rospy.Rate(10)
        t_start = rospy.Time.now()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - t_start).to_sec()
            if elapsed >= duration:
                break
            self._cmd_vel_pub.publish(move_cmd)
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

        # Always send stop
        self._cmd_vel_pub.publish(stop_cmd)
        return True, "Moved for {:.1f}s".format(min(elapsed, duration))

    def _make_response_trigger(self, action, success, detail):
        resp = TriggerResponse()
        resp.success = success
        resp.message = json.dumps({
            "action": action,
            "success": success,
            "detail": detail,
            "speed": self._linear_speed,
            "duration": self._duration,
        })
        return resp

    def _make_response_timed(self, action, success, detail, duration):
        resp = MoveTimedResponse()
        resp.success = success
        resp.message = json.dumps({
            "action": action,
            "success": success,
            "detail": detail,
            "speed": self._linear_speed,
            "duration": duration,
        })
        return resp

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------
    def _move_forward(self, req):
        d = req.duration if req.duration > 0 else self._duration
        ok, msg = self._timed_move(linear_x=self._linear_speed, duration=d)
        return self._make_response_timed("move_forward", ok, msg, d)

    def _move_backward(self, req):
        d = req.duration if req.duration > 0 else self._duration
        ok, msg = self._timed_move(linear_x=-self._linear_speed, duration=d)
        return self._make_response_timed("move_backward", ok, msg, d)

    def _turn_left(self, req):
        d = req.duration if req.duration > 0 else self._duration
        ok, msg = self._timed_move(angular_z=self._angular_speed, duration=d)
        return self._make_response_timed("turn_left", ok, msg, d)

    def _turn_right(self, req):
        d = req.duration if req.duration > 0 else self._duration
        ok, msg = self._timed_move(angular_z=-self._angular_speed, duration=d)
        return self._make_response_timed("turn_right", ok, msg, d)

    def _stop(self, req):
        """Immediately publish zero velocity."""
        stop_msg = Twist()
        self._cmd_vel_pub.publish(stop_msg)
        return self._make_response_trigger("stop", True, "Emergency stop sent.")


def main():
    rospy.init_node("move_skill_server")
    MoveSkillServer()
    rospy.spin()


if __name__ == "__main__":
    main()
