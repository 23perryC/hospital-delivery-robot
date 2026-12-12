#!/usr/bin/env python3
"""
navigation_node — Hospital Medication Delivery Robot (navigation subsystem)
Owner: Fatoumah Traore

Drives the TurtleBot3 between named hospital waypoints using Nav2.

Interfaces (all std_msgs, so teammates don't need custom messages):

  Subscribes
    /delivery_request  (String)  waypoint name from delivery_scheduler_node,
                                 e.g. "patient_3". Optional priority prefix
                                 "urgent:patient_3" jumps the queue.
    /path_blocked      (Bool)    from obstacle_detection_node. True = a nurse /
                                 person is blocking the passage -> robot stops
                                 and waits. False = clear -> robot resumes.
    /cancel_delivery   (String)  waypoint name to drop from the queue, or "all".
    /amcl_pose         (PoseWithCovarianceStamped) used to measure accuracy.

  Publishes
    /navigation_status (String)  JSON, e.g.
        {"state": "NAVIGATING", "goal": "patient_3", "queue": ["patient_5"]}
        {"event": "arrived", "goal": "patient_3", "time_s": 41.2, "error_m": 0.08}
        {"event": "failed",  "goal": "patient_3", "reason": "..."}

Static obstacles (hallway clutter, equipment) are handled by Nav2's costmaps.
Moving nurses are handled by stop-and-wait on /path_blocked; if the passage
stays blocked longer than `max_wait_s`, the robot re-sends the goal so Nav2
can try to plan around it.
"""

import csv
import json
import math
import os
import time
from collections import deque

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import Bool, String


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class State:
    IDLE = 'IDLE'
    NAVIGATING = 'NAVIGATING'
    WAITING_BLOCKED = 'WAITING_BLOCKED'


class HospitalNavigator(BasicNavigator):
    """BasicNavigator already spins itself while waiting on Nav2, so our
    subscription callbacks get serviced inside its calls too."""

    def __init__(self):
        super().__init__(node_name='navigation_node')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('waypoints_in_world_frame', True)
        self.declare_parameter('start_name', 'robot_start')
        self.declare_parameter('initial_pose', 'robot_start')
        self.declare_parameter('home', 'pharmacy')
        self.declare_parameter('return_home_when_idle', True)
        self.declare_parameter('max_wait_s', 20.0)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('arrive_tolerance', 0.5)  # m; counts as arrived even if Nav2 says failed
        self.declare_parameter('log_file', os.path.expanduser('~/nav_results.csv'))

        self.waypoints = self._load_waypoints(
            self.get_parameter('waypoints_file').value)
        self.home = self.get_parameter('home').value
        self.return_home = self.get_parameter('return_home_when_idle').value
        self.max_wait_s = self.get_parameter('max_wait_s').value
        self.max_retries = self.get_parameter('max_retries').value
        self.arrive_tolerance = self.get_parameter('arrive_tolerance').value
        self.log_file = self.get_parameter('log_file').value

        self.queue = deque()
        self.state = State.IDLE
        self.current_goal = None
        self.goal_start = None
        self.blocked = False
        self.blocked_since = None
        self.retries = 0
        self.waits = 0
        self.last_pose = None

        self.create_subscription(String, 'delivery_request', self._on_request, 10)
        self.create_subscription(Bool, 'path_blocked', self._on_blocked, 10)
        self.create_subscription(String, 'cancel_delivery', self._on_cancel, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 self._on_pose, 10)
        self.status_pub = self.create_publisher(String, 'navigation_status', 10)

    # ---------------------------------------------------------------- setup
    def _load_waypoints(self, path):
        """Accepts the team's JSON (emergency_spacious_locations.json) or YAML,
        either as a flat {name: {x, y, yaw}} dict or under a 'waypoints' key."""
        if not path or not os.path.exists(path):
            raise RuntimeError(f'waypoints_file not found: "{path}"')
        with open(path) as f:
            data = yaml.safe_load(f)  # YAML parser also reads JSON
        data = data.get('waypoints', data)

        if self.get_parameter('waypoints_in_world_frame').value:
            data = self._world_to_map(data, self.get_parameter('start_name').value)
        self.get_logger().info(f'Loaded waypoints: {", ".join(data)}')
        return data

    def _world_to_map(self, data, start_name):
        """A SLAM map's origin is wherever the robot started, not the Gazebo
        world origin. Convert world coords into that map frame using the
        robot's spawn pose (robot_start in the locations file)."""
        if start_name not in data:
            raise RuntimeError(f'"{start_name}" missing from waypoints file')
        s = data[start_name]
        sx, sy, syaw = float(s['x']), float(s['y']), float(s.get('yaw', 0.0))
        c, si = math.cos(-syaw), math.sin(-syaw)
        out = {}
        for name, wp in data.items():
            dx, dy = float(wp['x']) - sx, float(wp['y']) - sy
            yaw = float(wp.get('yaw', 0.0)) - syaw
            out[name] = {'x': c * dx - si * dy, 'y': si * dx + c * dy,
                         'yaw': math.atan2(math.sin(yaw), math.cos(yaw))}
        self.get_logger().info(
            f'Converted world coords to map frame (map origin = "{start_name}" '
            f'at world x={sx}, y={sy}, yaw={syaw:.2f})')
        return out

    def make_pose(self, name):
        wp = self.waypoints[name]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp['x'])
        pose.pose.position.y = float(wp['y'])
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = \
            yaw_to_quaternion(float(wp.get('yaw', 0.0)))
        return pose

    def start(self):
        start = self.get_parameter('initial_pose').value
        if start in self.waypoints:
            self.setInitialPose(self.make_pose(start))
            self.get_logger().info(f'Initial pose set to "{start}"')
        self.waitUntilNav2Active()
        self.get_logger().info('Nav2 active — navigation_node ready.')
        self.publish_status()

    # ------------------------------------------------------------ callbacks
    def _on_request(self, msg):
        text = msg.data.strip()
        urgent = text.startswith('urgent:')
        name = text.split(':', 1)[1] if urgent else text
        if name not in self.waypoints:
            self.get_logger().warn(f'Unknown waypoint "{name}" — ignored')
            self._event('rejected', name, reason='unknown waypoint')
            return
        if urgent:
            self.queue.appendleft(name)
        else:
            self.queue.append(name)
        self.get_logger().info(
            f'Request: {name}{" (URGENT)" if urgent else ""}; queue={list(self.queue)}')
        # an urgent request pre-empts a trip back home
        if urgent and self.state == State.NAVIGATING and self.current_goal == self.home:
            self.cancelTask()
            self.state = State.IDLE
        self.publish_status()

    def _on_blocked(self, msg):
        was = self.blocked
        self.blocked = bool(msg.data)
        if self.blocked and not was:
            self.blocked_since = time.monotonic()

    def _on_cancel(self, msg):
        name = msg.data.strip()
        if name == 'all':
            self.queue.clear()
        elif name in self.queue:
            self.queue.remove(name)
        if self.current_goal and name in ('all', self.current_goal) \
                and self.state != State.IDLE:
            self.cancelTask()
            self._event('cancelled', self.current_goal)
            self.state = State.IDLE
            self.current_goal = None
        self.publish_status()

    def _on_pose(self, msg):
        self.last_pose = msg.pose.pose.position

    # --------------------------------------------------------------- output
    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'state': self.state, 'goal': self.current_goal,
            'queue': list(self.queue), 'blocked': self.blocked})))

    def _event(self, event, goal, **extra):
        payload = {'event': event, 'goal': goal, **extra}
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(f'{event.upper()}: {payload}')

    def _log_result(self, goal, outcome, time_s, error_m, waits):
        new = not os.path.exists(self.log_file)
        with open(self.log_file, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['goal', 'outcome', 'travel_time_s', 'final_error_m',
                            'blocked_waits', 'retries'])
            w.writerow([goal, outcome, f'{time_s:.1f}',
                        '' if error_m is None else f'{error_m:.3f}',
                        waits, self.retries])

    # ------------------------------------------------------- state machine
    def _send_goal(self, name):
        self.current_goal = name
        self.goToPose(self.make_pose(name))
        self.state = State.NAVIGATING
        self.get_logger().info(f'Navigating to "{name}"')
        self.publish_status()

    def _final_error(self):
        if self.last_pose is None:
            return None
        wp = self.waypoints[self.current_goal]
        return math.hypot(self.last_pose.x - wp['x'], self.last_pose.y - wp['y'])

    def step(self):
        if self.state == State.IDLE:
            if self.queue:
                self.retries = 0
                self.waits = 0
                self.goal_start = time.monotonic()
                self._send_goal(self.queue.popleft())
            elif self.return_home and self.current_goal not in (None, self.home) \
                    and self.home in self.waypoints:
                self.retries = 0
                self.waits = 0
                self.goal_start = time.monotonic()
                self._send_goal(self.home)

        elif self.state == State.NAVIGATING:
            if self.blocked:
                # Nurse in the way: stop and wait instead of squeezing past.
                self.cancelTask()
                self.state = State.WAITING_BLOCKED
                self.waits += 1
                self._event('waiting', self.current_goal, reason='path blocked')
                self.publish_status()
                return
            if not self.isTaskComplete():
                return
            result = self.getResult()
            elapsed = time.monotonic() - self.goal_start
            if result == TaskResult.SUCCEEDED:
                err = self._final_error()
                self._event('arrived', self.current_goal, time_s=round(elapsed, 1),
                            error_m=None if err is None else round(err, 3))
                self._log_result(self.current_goal, 'succeeded', elapsed, err, self.waits)
                self.state = State.IDLE
            elif result == TaskResult.CANCELED:
                self.state = State.IDLE
            else:  # FAILED
                err = self._final_error()
                if err is not None and err <= self.arrive_tolerance:
                    # Nav2 gave up during the final turn, but the robot is at the spot
                    self._event('arrived', self.current_goal, time_s=round(elapsed, 1),
                                error_m=round(err, 3), note='within tolerance')
                    self._log_result(self.current_goal, 'succeeded', elapsed, err, self.waits)
                    self.state = State.IDLE
                elif self.retries < self.max_retries:
                    self.retries += 1
                    self.get_logger().warn(
                        f'Nav2 failed to reach "{self.current_goal}", retry '
                        f'{self.retries}/{self.max_retries}')
                    self.clearAllCostmaps()
                    self._send_goal(self.current_goal)
                else:
                    self._event('failed', self.current_goal, reason='nav2 failed')
                    self._log_result(self.current_goal, 'failed', elapsed, None, self.waits)
                    self.state = State.IDLE
            self.publish_status()

        elif self.state == State.WAITING_BLOCKED:
            waited = time.monotonic() - (self.blocked_since or time.monotonic())
            if not self.blocked:
                self._event('resuming', self.current_goal)
                self._send_goal(self.current_goal)
            elif waited > self.max_wait_s:
                # Blocked too long: let Nav2 try to plan around it.
                self._event('resuming', self.current_goal,
                            reason=f'blocked > {self.max_wait_s:.0f}s, replanning')
                self.blocked = False
                self.clearLocalCostmap()
                self._send_goal(self.current_goal)


def main():
    rclpy.init()
    nav = HospitalNavigator()
    try:
        nav.start()
        while rclpy.ok():
            rclpy.spin_once(nav, timeout_sec=0.1)
            nav.step()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            nav.cancelTask()
        except Exception:
            pass
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
