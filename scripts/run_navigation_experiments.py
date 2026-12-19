import argparse
import csv
import json
import math
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from std_msgs.msg import String


FRONT_ANGLES = [45.0, 90.0, 135.0, 180.0]
BLOCKED_DISTANCES = [0.12, 0.50, 1.00, 1.50, 2.00, 2.50, 3.00, 3.50]

JOB_TIMEOUT = 1000.0


class NavigationExperimentRunner(Node):
    def __init__(self, perception_node):
        super().__init__('navigation_experiment_runner')

        self.job_pub = self.create_publisher(String, '/delivery_job', 10)
        self.create_subscription(String, '/navigation_status', self.navigation_callback, 10)

        self.param_client = AsyncParameterClient(self, perception_node)

        self.active_destination = None
        self.job_events = []

        # True signals the job is over, so the wait_for_navigation()
        # loop can exit
        self.job_complete = False

        # String descring how the job finished
        self.job_outcome = None

    def navigation_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        if self.active_destination is None:
            return

        event = data.get('event')

        if not event:
            return

        self.job_events.append(data)

        # Destination reached
        if (event == 'arrived' and data.get('goal') == self.active_destination):
            self.job_complete = True
            self.job_outcome = 'succeeded'

        elif event in ('failed', 'cancelled'):
            self.job_complete = True
            self.job_outcome = 'failed'

    def spin_until(self, future, timeout=20.0):
        start = time.monotonic()

        while rclpy.ok() and not future.done():
            if time.monotonic() - start > timeout:
                raise TimeoutError('ROS operation timed out')
            
            rclpy.spin_once(self, timeout_sec=0.1)

        return future.result()

    def set_parameters(self, angle, distance):
        if not self.param_client.wait_for_services(timeout_sec=20.0):
            raise RuntimeError('Perception node parameter service not available')

        params = [
            Parameter(
                'front_angle',
                Parameter.Type.DOUBLE,
                float(angle)
            ),
            Parameter(
                'blocked_distance',
                Parameter.Type.DOUBLE,
                float(distance)
            )
        ]

        future = self.param_client.set_parameters(params)
        response = self.spin_until(future)

        for result in response.results:
            if not result.successful:
                raise RuntimeError(f'Parameter update failed: {result.reason}')

        time.sleep(1.0)  # Give the perception node a moment to update its parameters

        self.get_logger().info(
            f'Parameters updated: front_angle={angle}, blocked_distance={distance}'
        )

    def wait_for_navigation(self):
        start = time.monotonic()

        while rclpy.ok() and not self.job_complete:
            if time.monotonic() - start > JOB_TIMEOUT:
                self.job_complete = True
                self.job_outcome = 'timeout'
                break

            rclpy.spin_once(self, timeout_sec=0.1)

        # Find the most recent arrived event for the current
        # destination, if any
        arrived = {}

        for event in reversed(self.job_events):
            is_arrived = event.get('event') == 'arrived'
            is_active_goal = event.get('goal') == self.active_destination

            if is_arrived and is_active_goal:
                arrived = event
                break

        return {
            'outcome': self.job_outcome,
            'travel_time_s': arrived.get('time_s'),
            'final_error_m': arrived.get('error_m'),
            'blocked_waits': sum(
                event.get('event') == 'waiting'
                for event in self.job_events
            ),
            'events': self.job_events.copy()
        }

    def run_job(self, destination):
        self.active_destination = destination
        self.job_events = []
        self.job_complete = False
        self.job_outcome = None

        job_id = (f'experiment_{int(time.time() * 1000)}')

        job = {
            'id': job_id,
            'destination': destination,
            'priority': 'routine'
        }

        self.get_logger().info(f'Submitting navigation test: {destination}')

        self.job_pub.publish(String(data=json.dumps(job)))

        result = self.wait_for_navigation()

        self.get_logger().info(f'{destination}: {result["outcome"]}')

        self.active_destination = None

        # Give the schedule time to finish processing
        # the prev job before submitting another
        time.sleep(1.0)

        return result


# Rank angles by success rate, travel time, and error
def choose_best_angle(results):
    scores = []

    for angle in FRONT_ANGLES:
        trials = [
            result for result in results
            if result['front_angle'] == angle
        ]

        if not trials:
            continue

        successes = [
            trial for trial in trials
            if trial['outcome'] == 'succeeded'
        ]

        success_rate = len(successes) / len(trials)

        travel_times = [
            r['travel_time_s']
            for r in successes
            if r['travel_time_s'] is not None
        ]

        if travel_times:
            avg_time = sum(travel_times) / len(travel_times)
        else:
            avg_time = math.inf

        errors = [
            r['final_error_m']
            for r in successes
            if r['final_error_m'] is not None
        ]

        if errors:
            avg_error = sum(errors) / len(errors)
        else:
            avg_error = math.inf

        scores.append((-success_rate, avg_time, avg_error, angle))

    if not scores:
        raise RuntimeError('No angle trials were completed')

    # Use min() bc we want the highest success rate,
    # lowest average travel time, and lowest average final error
    return min(scores)[3]


def main():
    # Read command-line arguments
    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--destinations',
        default='patient_3',
        help='Comma-separated delivery destinations'
    )

    parser.add_argument(
        '--perception-node',
        default='/obstacle_detection_node',
        help='ROS 2 perception node name'
    )

    parser.add_argument(
        '--output',
        default=None,
        help='Output CSV filename'
    )

    args = parser.parse_args()

    destinations = [
        name.strip()
        for name in args.destinations.split(',')
        if name.strip()
    ]

    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

    output_file = args.output or (f'navigation_experiments_{timestamp}.csv')

    # Initialize ROS 2 and create the experiment runner
    rclpy.init()

    runner = NavigationExperimentRunner(
        args.perception_node
    )

    results = []

    fieldnames = [
        'phase',
        'front_angle',
        'blocked_distance',
        'destination',
        'outcome',
        'travel_time_s',
        'final_error_m',
        'blocked_waits',
        'events'
    ]

    try:
        # Wait until the scheduler subscribes to delivery jobs
        start = time.monotonic()

        while runner.job_pub.get_subscription_count() == 0:
            if time.monotonic() - start > 60:
                raise RuntimeError('No subscriber found for /delivery_job')

            rclpy.spin_once(runner, timeout_sec=0.1)

        with open(output_file, 'w', newline='') as file:
            writer = csv.DictWriter(file, fieldnames=fieldnames)
            writer.writeheader()

            def run_experiment(phase, angle, distance):
                runner.set_parameters(angle, distance)

                for destination in destinations:
                    result = runner.run_job(destination)

                    row = {
                        'phase': phase,
                        'front_angle': angle,
                        'blocked_distance': distance,
                        'destination': destination,
                        'outcome': result['outcome'],
                        'travel_time_s': result['travel_time_s'],
                        'final_error_m': result['final_error_m'],
                        'blocked_waits': result['blocked_wait'],
                        'events': json.dumps(result['events'])
                    }

                    writer.writerow(row)
                    file.flush()

                    results.append({
                        **row,
                        'events': result['events']
                    })

            print('\n----Experiment 1: Front Angle----')

            for angle in FRONT_ANGLES:
                print(f'\nTesting front_angle={angle}')

                run_experiment('front_angle', angle, 1.00)

            best_angle = choose_best_angle(results)

            print(f'\nBest front_angle: {best_angle}')

            print(f'----Experiment 2: Blocked Distance----')

            for distance in BLOCKED_DISTANCES:
                print(f'\nTesting blocked_distance={distance:.2f}')

                run_experiment('blocked_distance', best_angle, distance)

        print('\n----Experiments completed----')
        print(f'Best front_angle: {best_angle}')
        print(f'Results saved to: {output_file}')

    finally:
        runner.destroy_node()
        rclpy.shutdown()

    
if __name__ == '__main__':
    main()