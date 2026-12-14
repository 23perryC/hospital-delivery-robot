"""One bounded readiness check per invocation. Never publish a job or goal."""
import subprocess
import sys
import time


def wait_world(deadline):
    required = {'/world/emergency_department/create', '/world/emergency_department/set_pose_vector'}
    missing = required
    while time.monotonic() < deadline:
        try:
            result = subprocess.run(['gz', 'service', '-l'], capture_output=True,
                                    text=True, timeout=min(5, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            continue
        if result.returncode:
            raise RuntimeError(f'gz service failed: {result.stderr}')
        missing = required.difference(result.stdout.split())
        if not missing:
            return
        time.sleep(0.5)
    raise TimeoutError(f'Missing Gazebo services {sorted(missing)}. Check world loading and assets.')


def wait_ros(stage, deadline):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node('hospital_wait_' + stage)
    pending = set()
    clients = {}
    calls = {}

    def message(topic, kind, qos=qos_profile_sensor_data):
        pending.add(topic)
        node.create_subscription(kind, topic, lambda _: pending.discard(topic), qos)

    try:
        if stage == 'robot':
            from nav_msgs.msg import Odometry
            from rosgraph_msgs.msg import Clock
            from sensor_msgs.msg import LaserScan
            message('/scan', LaserScan)
            message('/odom', Odometry)
            pending.add('advancing /clock')
            first = None

            def clock(msg):
                nonlocal first
                stamp = (msg.clock.sec, msg.clock.nanosec)
                if first is None:
                    first = stamp
                elif stamp > first:
                    pending.discard('advancing /clock')

            node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
        elif stage == 'nav2':
            from lifecycle_msgs.srv import GetState
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            from std_msgs.msg import Bool
            message('/path_blocked', Bool)
            action = ActionClient(node, NavigateToPose, '/navigate_to_pose')
            pending.add('/navigate_to_pose')
            for name in ('/amcl', '/bt_navigator'):
                clients[name] = node.create_client(GetState, name + '/get_state')
                pending.add(name)
        elif stage == 'localization':
            from geometry_msgs.msg import PoseWithCovarianceStamped
            # AMCL retains its latest pose even when the robot is stationary.
            message('/amcl_pose', PoseWithCovarianceStamped,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            pending.add('/delivery_request')
        elif stage == 'scheduler':
            pending.update(['/delivery_job', '/navigation_status'])
        else:
            raise ValueError(stage)

        while pending and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if stage == 'nav2':
                if action.server_is_ready():
                    pending.discard('/navigate_to_pose')
                for name, client in clients.items():
                    if name not in pending or not client.service_is_ready():
                        continue
                    if name not in calls:
                        calls[name] = client.call_async(GetState.Request())
                    elif calls[name].done():
                        if calls.pop(name).result().current_state.label == 'active':
                            pending.discard(name)
            for topic in pending.intersection({'/delivery_request', '/delivery_job', '/navigation_status'}):
                if node.count_subscribers(topic):
                    pending.discard(topic)
        if pending:
            raise TimeoutError(f'Still waiting for {sorted(pending)}. Check {stage} process logs above.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    stage = sys.argv[1]
    seconds = 180 if stage in ('world', 'nav2') else 90
    print(f'Waiting for {stage} (up to {seconds}s)...', flush=True)
    end = time.monotonic() + seconds
    try:
        if stage == 'world':
            wait_world(end)
        else:
            wait_ros(stage, end)
    except (TimeoutError, RuntimeError) as error:
        sys.exit(f'{stage} startup failed: {error}')
    except KeyboardInterrupt:
        sys.exit(130)
