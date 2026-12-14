"""Connect the delivery queue to the hospital navigation topics."""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .scheduler import Scheduler


class DeliveryScheduler(Node):
    def __init__(self):
        super().__init__('delivery_scheduler_node')
        default_waypoints = (
            Path(get_package_share_directory('hospital_navigation'))
            / 'config' / 'emergency_spacious_locations.json'
        )
        path = self.declare_parameter('waypoints_file', str(default_waypoints)).value
        pharmacy = self.declare_parameter('pickup_waypoint', 'pharmacy').value
        with Path(path).open(encoding='utf-8') as file:
            waypoints = json.load(file)
        waypoints = waypoints.get('waypoints', waypoints)
        self.scheduler = Scheduler(waypoints, pharmacy)

        self.request_publisher = self.create_publisher(String, 'delivery_request', 10)
        self.status_publisher = self.create_publisher(String, 'delivery_job_status', 10)
        self.create_subscription(String, 'delivery_job', self.receive_job, 10)
        self.create_subscription(String, 'navigation_status', self.navigation_status, 10)
        self.create_timer(0.2, self.dispatch)
        self.get_logger().info(f'Accepting jobs on /delivery_job. Pickup waypoint is {pharmacy}.')

    def report(self, event, job=None, **details):
        payload = {'event': event, **details}
        if job is not None:
            payload.update(id=job.job_id, destination=job.destination, priority=job.priority)
        message = json.dumps(payload)
        self.status_publisher.publish(String(data=message))
        self.get_logger().info(message)

    def receive_job(self, message):
        try:
            job = self.scheduler.submit(message.data)
        except ValueError as error:
            self.report('job_rejected', reason=str(error))
            return
        self.report('queued', job)

    def dispatch(self):
        if (self.request_publisher.get_subscription_count() == 0
                or self.count_publishers('navigation_status') == 0):
            return
        leg = self.scheduler.next_leg()
        if leg is not None:
            self.request_publisher.publish(String(data=leg.waypoint))
            self.report('dispatched', leg.job, phase=leg.phase, waypoint=leg.waypoint)

    def navigation_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(status, dict):
            return

        leg = self.scheduler.in_flight
        if leg is None or status.get('goal') != leg.waypoint:
            return
        event = status.get('event')
        details = {'phase': leg.phase, 'waypoint': leg.waypoint}
        if event in ('waiting', 'resuming'):
            self.report(event, leg.job, **details)
            return
        if self.scheduler.finish_leg(event, leg.waypoint) is None:
            return
        if event == 'arrived':
            self.report('picked_up' if leg.phase == 'pickup' else 'delivered', leg.job, **details)
        else:
            self.report(
                'cancelled' if event == 'cancelled' else 'failed', leg.job,
                nav_event=event, reason=status.get('reason', event), **details,
            )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DeliveryScheduler()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
