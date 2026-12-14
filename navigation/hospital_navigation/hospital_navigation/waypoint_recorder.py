#!/usr/bin/env python3
"""
waypoint_recorder — helper to get map coordinates (only needed for new spots).

Run it, then in RViz use the "Publish Point" tool and click on each location
(pharmacy, room doors, nurses' station...). It prints YAML lines you can paste
into a locations file. Set the yaw afterwards (0 = facing +x, 1.57 = +y).
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder')
        self.count = 0
        self.create_subscription(PointStamped, 'clicked_point', self.on_point, 10)
        self.get_logger().info('Click points in RViz with "Publish Point"...')

    def on_point(self, msg):
        self.count += 1
        p = msg.point
        print(f'  point_{self.count}: {{x: {p.x:.2f}, y: {p.y:.2f}, yaw: 0.0}}',
              flush=True)


def main():
    rclpy.init()
    node = WaypointRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
