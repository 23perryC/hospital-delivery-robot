import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class ObstacleDetectionNode(Node):
    def __init__(self):
        super().__init__('obstacle_detection_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('blocked_distance', 1.0)
        self.declare_parameter('front_angle', 45.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        
        self.blocked_distance = float(
            self.get_parameter('blocked_distance').value
        )
        self.front_angle = math.radians(
            float(self.get_parameter('front_angle').value)
        )
        self.add_on_set_parameters_callback(self.parameter_callback)

        # Tell ros2 to call scan_callback() whenever a new LiDAR message arrives
        self.scan_subscription = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Publish whether the path ahead is blocked
        self.blocked_publisher = self.create_publisher(
            Bool,
            '/path_blocked',
            10
        )

        self.get_logger().info(
            f'Obstacle detector started. Listening to {self.scan_topic}'
        )

    # Called by ROS2 whenever a parameter on this node is changed
    # at runtime. Validates the new values and updates the
    # instance variables if they are valid.
    def parameter_callback(self, params):
        for param in params:
            if param.name == 'blocked_distance':
                if param.value <= 0:
                    return SetParametersResult(
                        successful=False,
                        reason='blocked_distance must be positive'
                    )
                
                self.blocked_distance = float(param.value)

            elif param.name == 'front_angle':
                if not 0 < param.value <= 180:
                    return SetParametersResult(
                        successful=False,
                        reason='front_angle must be between 0 and 180'
                    )

                self.front_angle = math.radians(float(param.value))

        return SetParametersResult(successful=True)


    # Check whether something is blocking the robot's path ahead
    def scan_callback(self, msg):
        blocked = False
        valid_measurements = 0

        # Look at every LiDAR measurement
        for i, distance in enumerate(msg.ranges):
            # Calculate the angle corresponding to this measurement.
            # e.g. measurement index 0 corresponds to 0 degrees, index 1
            # approx corresponds to 1 degrees, index 2 to approx 2 degrees.
            angle = msg.angle_min + i * msg.angle_increment

            # Normalize the angle to the range [-pi, pi]
            angle = math.atan2(math.sin(angle), math.cos(angle))

            # Ignore measurements outside the front-angle region
            # on either side of the robot's forward direction
            if abs(angle) > self.front_angle:
                continue

            # Ignore invalid measurements
            if math.isnan(distance):
                continue

            # An obstacle may be too close to measure
            if distance == -math.inf:
                blocked = True
                break

            # Positive infinity means no obstacle was detected
            # within the LiDAR's range at this angle
            if distance == math.inf:
                valid_measurements += 1
                continue

            # Ignore measurements outside the sensor's valid range
            if distance < msg.range_min or distance > msg.range_max:
                continue

            valid_measurements += 1

            # An obstacle is close enough to block the path
            if distance < self.blocked_distance:
                blocked = True
                break

        # If no usable measurements are available in the forward
        # region, then treat the path as blocked for safety
        if valid_measurements == 0:
            blocked = True

        # Publish the result for the navigation node
        message = Bool()
        message.data = blocked
        self.blocked_publisher.publish(message)

        self.get_logger().info(
            f'Path blocked: {blocked}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()