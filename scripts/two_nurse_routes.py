#!/usr/bin/env python3
# Pause using Gazebo. Stop with Ctrl+C.
# Restart this script to reset both nurse routes.

import json
import math
import multiprocessing as mp
from pathlib import Path
import time

from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean


def listen_to_clock(world, simulation_time):
    # This function runs in a separate Python process.
    node = Node()

    def receive_clock(message):
        simulation_time.value = (
            message.sim.sec + message.sim.nsec * 0.000000001
        )

    clock_topic = f"/world/{world}/clock"

    if not node.subscribe(Clock, clock_topic, receive_clock):
        print("Could not listen to the Gazebo clock.", flush=True)
        return

    # Keep this process running so it can receive clock messages.
    try:
        while True:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


def get_position(route, elapsed):
    points = route["waypoints"]
    steps = []
    angle = 0

    # Create the pauses and movements for one complete route.
    for i in range(len(points)):
        start = points[i]
        end = points[(i + 1) % len(points)]

        dx = end["x"] - start["x"]
        dy = end["y"] - start["y"]
        distance = math.hypot(dx, dy)

        if distance > 0:
            angle = math.atan2(dy, dx)

        pause = start.get("pause", 0)

        if pause > 0:
            steps.append((pause, start, start, angle))

        if distance > 0:
            travel_time = distance / route["speed"]
            steps.append((travel_time, start, end, angle))

    # Repeat the route after each complete trip.
    total_time = sum(step[0] for step in steps)
    remaining = elapsed % total_time

    for seconds, start, end, angle in steps:
        if remaining < seconds:
            fraction = remaining / seconds
            x = start["x"] + fraction * (end["x"] - start["x"])
            y = start["y"] + fraction * (end["y"] - start["y"])
            return x, y, angle + route.get("yaw_offset", 0)

        remaining -= seconds

    return points[0]["x"], points[0]["y"], 0


def main():
    folder = Path(__file__).resolve().parent.parent
    routes = []

    for filename in ("nurse_route.json", "nurse_rounds.json"):
        with open(folder / "config" / filename) as file:
            routes.append(json.load(file))

    world = routes[0]["world"]

    if routes[1]["world"] != world:
        raise ValueError("Both routes must use the same world.")

    # Start a fresh Python process for the clock listener.
    context = mp.get_context("spawn")

    # Shared decimal number. -1 means no clock message yet.
    simulation_time = context.Value("d", -1.0)

    clock_process = context.Process(
        target=listen_to_clock,
        args=(world, simulation_time),
        daemon=True,
    )
    clock_process.start()

    try:
        # Only movement requests use this node.
        node = Node()

        print("Press Play in Gazebo to move the nurses.")
        print("Pause Gazebo to pause them.")
        print("Ctrl+C stops the script. Restart it to reset the routes.")

        start_time = None
        last_time = None

        while True:
            if not clock_process.is_alive():
                print("The clock listener stopped.")
                return 1

            current_time = simulation_time.value

            # Wait for a new simulation-time update.
            if current_time < 0 or current_time == last_time:
                time.sleep(0.02)
                continue

            # Reset the route timing if simulation time goes backward.
            if last_time is None or current_time < last_time:
                start_time = current_time

            last_time = current_time
            elapsed = current_time - start_time
            request = Pose_V()

            for route in routes:
                x, y, angle = get_position(route, elapsed)

                pose = request.pose.add()
                pose.name = route["model"]
                pose.position.x = x
                pose.position.y = y
                pose.orientation.z = math.sin(angle / 2)
                pose.orientation.w = math.cos(angle / 2)

            success, reply = node.request(
                f"/world/{world}/set_pose_vector",
                request,
                Pose_V,
                Boolean,
                3000,
            )

            if not success:
                print("Movement request did not complete successfully.")
                return 1

            if not reply.data:
                print("Movement service replied with False.")
                return 1

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nNurses stopped.")

    finally:
        # Stop the clock process when the main script exits.
        if clock_process.is_alive():
            clock_process.terminate()

        clock_process.join()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())