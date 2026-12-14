import json
import unittest

from hospital_delivery_scheduler.scheduler import Scheduler


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.scheduler = Scheduler({'pharmacy', 'patient_3', 'patient_5', 'robot_home'})

    def submit(self, job_id, priority='routine', destination='patient_3'):
        return self.scheduler.submit(json.dumps({
            'id': job_id, 'destination': destination, 'priority': priority,
        }))

    def complete_job(self, job):
        pickup = self.scheduler.next_leg()
        self.assertEqual((pickup.job, pickup.phase, pickup.waypoint), (job, 'pickup', 'pharmacy'))
        self.scheduler.finish_leg('arrived', 'pharmacy')
        dropoff = self.scheduler.next_leg()
        self.assertEqual((dropoff.job, dropoff.phase, dropoff.waypoint),
                         (job, 'dropoff', job.destination))
        self.scheduler.finish_leg('arrived', job.destination)

    def test_priority_fifo_and_same_destination(self):
        jobs = [self.submit('r1'), self.submit('u1', 'urgent'),
                self.submit('r2'), self.submit('u2', 'urgent')]
        for job in (jobs[1], jobs[3], jobs[0], jobs[2]):
            self.complete_job(job)
        self.assertIsNone(self.scheduler.next_leg())

    def test_urgent_does_not_interrupt_pickup_or_dropoff(self):
        routine = self.submit('r1')
        self.assertEqual(self.scheduler.next_leg().job, routine)
        urgent = self.submit('u1', 'urgent', 'patient_5')
        self.assertIsNone(self.scheduler.next_leg())
        for event, goal in [('waiting', 'pharmacy'), ('arrived', 'patient_5'),
                            ('resuming', 'pharmacy')]:
            self.assertIsNone(self.scheduler.finish_leg(event, goal))
            self.assertIsNone(self.scheduler.next_leg())
        self.scheduler.finish_leg('arrived', 'pharmacy')
        self.assertEqual(self.scheduler.next_leg().job, routine)
        self.assertIsNone(self.scheduler.next_leg())
        self.scheduler.finish_leg('arrived', 'patient_3')
        self.complete_job(urgent)

    def test_pickup_failure_and_dropoff_cancellation_release_queue(self):
        self.submit('r1')
        self.scheduler.next_leg()
        self.scheduler.finish_leg('failed', 'pharmacy')
        self.assertIsNone(self.scheduler.next_leg())
        self.submit('r2')
        self.scheduler.next_leg()
        self.scheduler.finish_leg('arrived', 'pharmacy')
        self.scheduler.next_leg()
        self.scheduler.finish_leg('cancelled', 'patient_3')
        self.assertIsNone(self.scheduler.next_leg())

    def test_job_validation(self):
        self.submit('valid')
        for payload in ('not json', '[]', '{}',
                        '{"id":"valid","destination":"patient_3"}',
                        '{"id":"bad","destination":"patient_20"}',
                        '{"id":"bad","destination":"robot_home"}',
                        '{"id":"bad","destination":"pharmacy"}',
                        '{"id":"bad","destination":"patient_3","priority":"low"}'):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                self.scheduler.submit(payload)
        job = self.scheduler.submit('{"id":"default","destination":"patient_5"}')
        self.assertEqual(job.priority, 'routine')


if __name__ == '__main__':
    unittest.main()
