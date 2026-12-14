"""Exercise the running scheduler using ROS topics and simulated navigation replies."""

import json
import time

import rclpy
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('scheduler_smoke_test')
    requests = []
    events = []
    node.create_subscription(String, 'delivery_request', lambda msg: requests.append(msg.data), 10)
    node.create_subscription(String, 'delivery_job_status',
                             lambda msg: events.append(json.loads(msg.data)), 10)
    jobs = node.create_publisher(String, 'delivery_job', 10)
    navigation = node.create_publisher(String, 'navigation_status', 10)

    def wait_for(condition, description):
        deadline = time.monotonic() + 10
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out waiting for {description}. '
                                   f'Requests: {requests}. Events: {events}')
            rclpy.spin_once(node, timeout_sec=0.1)

    def publish(publisher, **payload):
        publisher.publish(String(data=json.dumps(payload)))

    def wait_event(event, job_id):
        wait_for(lambda: any(e['event'] == event and e.get('id') == job_id for e in events),
                 f'{event} for {job_id}')

    def expect_request(waypoint):
        wait_for(lambda: bool(requests), f'request for {waypoint}')
        actual = requests.pop(0)
        if actual != waypoint:
            raise RuntimeError(f'Expected {waypoint}, got {actual}')

    def expect_no_request():
        deadline = time.monotonic() + 0.6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if requests:
                raise RuntimeError(f'Unexpected navigation request: {requests[0]}')

    try:
        wait_for(lambda: jobs.get_subscription_count() and navigation.get_subscription_count()
                 and node.count_publishers('delivery_job_status')
                 and node.count_publishers('delivery_request'), 'scheduler topics')
        publish(jobs, id='routine-1', destination='patient_3', priority='routine')
        expect_request('pharmacy')
        publish(jobs, id='routine-2', destination='patient_3', priority='routine')
        publish(jobs, id='urgent-1', destination='patient_5', priority='urgent')
        wait_event('queued', 'urgent-1')
        publish(navigation, event='waiting', goal='pharmacy')
        wait_event('waiting', 'routine-1')
        expect_no_request()
        publish(navigation, event='resuming', goal='pharmacy')
        publish(navigation, event='arrived', goal='pharmacy')
        expect_request('patient_3')
        publish(navigation, event='arrived', goal='patient_3')
        wait_event('delivered', 'routine-1')
        expect_request('pharmacy')
        publish(navigation, event='arrived', goal='pharmacy')
        expect_request('patient_5')
        publish(navigation, event='failed', goal='patient_5', reason='mock navigation failure')
        wait_event('failed', 'urgent-1')
        expect_request('pharmacy')
        publish(navigation, event='arrived', goal='pharmacy')
        expect_request('patient_3')
        publish(navigation, event='arrived', goal='patient_3')
        wait_event('delivered', 'routine-2')
        expect_no_request()
        print('PASS: pickup, urgent ordering, one leg at a time, waiting, and failure recovery')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
