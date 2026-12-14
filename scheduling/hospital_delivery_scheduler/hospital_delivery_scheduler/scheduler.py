"""Queue and leg tracking for the hospital delivery scheduler."""

import json
from collections import deque
from typing import NamedTuple


class Job(NamedTuple):
    job_id: str
    destination: str
    priority: str


class Leg(NamedTuple):
    job: Job
    phase: str
    waypoint: str


class Scheduler:
    terminals = ('arrived', 'failed', 'rejected', 'cancelled')

    def __init__(self, waypoints, pharmacy='pharmacy'):
        if pharmacy not in waypoints:
            raise ValueError(f'Pickup waypoint {pharmacy!r} is missing from the waypoint file')
        self.pharmacy = pharmacy
        self.destinations = {
            name for name in waypoints if name != pharmacy and not name.startswith('robot_')
        }
        self.queues = {'urgent': deque(), 'routine': deque()}
        self.job_ids = set()
        self.in_flight = None
        self.pending_dropoff = None

    def submit(self, payload):
        data = json.loads(payload)
        if not isinstance(data, dict):
            raise ValueError('A job must be a JSON object')
        job_id = data.get('id')
        destination = data.get('destination')
        priority = data.get('priority', 'routine')
        if not isinstance(job_id, str) or not job_id.strip():
            raise ValueError('Set id to a nonempty string')
        job_id = job_id.strip()
        if not isinstance(destination, str) or destination not in self.destinations:
            raise ValueError(f'Unknown or unavailable destination: {destination!r}')
        if priority not in ('urgent', 'routine'):
            raise ValueError('Set priority to urgent or routine')
        if job_id in self.job_ids:
            raise ValueError(f'Job {job_id!r} already exists')

        job = Job(job_id, destination, priority)
        self.job_ids.add(job_id)
        self.queues[priority].append(job)
        return job

    def next_leg(self):
        if self.in_flight is not None:
            return None
        if self.pending_dropoff is not None:
            job = self.pending_dropoff
            self.pending_dropoff = None
            self.in_flight = Leg(job, 'dropoff', job.destination)
        else:
            queue = self.queues['urgent'] or self.queues['routine']
            if queue:
                self.in_flight = Leg(queue.popleft(), 'pickup', self.pharmacy)
        return self.in_flight

    def finish_leg(self, event, waypoint):
        leg = self.in_flight
        if leg is None or waypoint != leg.waypoint or event not in self.terminals:
            return None
        self.in_flight = None
        if event == 'arrived' and leg.phase == 'pickup':
            self.pending_dropoff = leg.job
        return leg
