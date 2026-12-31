"""Hardware-free replay of the five reported waypoints, including direction changes."""
from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend


POINTS = [
    [-0.03, 0.17, 0.18, -0.02, -0.05, -0.02, 0.74],
    [-0.02, 1.07, 0.75, -0.95, -0.05, -0.02, 0.74],
    [0.69, 1.11, 0.80, -0.81, 0.40, -0.70, 0.98],
    [-0.05, 0.67, 0.23, 0.31, -0.08, 0.08, 0.98],
    [0.02, 0.13, 0.05, -0.02, -0.08, 0.08, 0.98],
]


class WaypointReversalTest(unittest.TestCase):
    def setUp(self):
        self.clock = 0.
        self.sent = []
        self.position = POINTS[0][:6]
        self.opening = POINTS[0][6]
        self.count = 0
        self.speed = 0.
        self.stop = Event()
        self.robot = SimpleNamespace(
            has_gripper=True, acceleration=[10.] * 6, velocity_limits=[5.] * 6,
            Joint_Pos_Vel=self.send, get_current_pos=lambda: self.position.copy(),
            get_current_state_gripper=lambda: SimpleNamespace(position=self.opening),
            get_current_state=self.feedback, send_get_motor_state_cmd=self.refresh,
        )
        points = [dict(positions=q[:6], gripper_position=q[6], duration=1.) for q in POINTS]
        for obj in [
            patch.multiple(backend, robot=self.robot, robot_config=None, demo_mode=False,
                           control_mode='trajectory', trajectory_running=True,
                           trajectory_progress=0., trajectory_stop=self.stop,
                           waypoints=points, target_positions=[0.] * 6, _gripper_target=0.,
                           JOINT_CONFIG=[dict(kind='gripper', name='gripper', min=0., max=1.8)],
                           precise_sleep=self.sleep, _send_gripper_position_velocity_acceleration=self.grip),
            patch.object(backend.time, 'perf_counter', lambda: self.clock),
            patch.object(backend.time, 'monotonic', lambda: self.clock),
            patch.object(self.stop, 'wait', self.sleep),
            patch.object(backend.socketio, 'emit', Mock()),
        ]:
            obj.start()
            self.addCleanup(obj.stop)

    def sleep(self, delay):
        self.clock += max(0., delay)
        return self.stop.is_set()

    def grip(self, opening, *_):
        self.opening = opening

    def send(self, pos, speed, acceleration):
        self.position = list(pos)
        self.sent.append((self.clock, self.position, list(speed), list(acceleration)))
        if len(self.sent) == 46:
            self.sleep(0.045)  # A delayed SDK call must not cause catch-up bursts.

    def feedback(self):
        return [SimpleNamespace(position=q, velocity=self.speed, num=self.count, torque=0., fault=0)
                for q in self.position]

    def refresh(self):
        self.count += 1

    def test_five_points_sync_and_pacing(self):
        poses, durations = backend._prepare_trajectory_from_current_pose()
        displayed = backend._waypoints_for_display()
        self.assertEqual([wp['duration'] for wp in displayed[:-1]], durations)
        self.assertEqual(poses, POINTS)
        self.assertTrue(backend.execute_trajectory_thread(poses, durations))
        times, commands, speeds, acc = map(np.asarray, zip(*self.sent))
        np.testing.assert_allclose(speeds, 0.7)
        np.testing.assert_allclose(acc, 10.)
        self.assertGreater(np.min(np.diff(times)), .0098)
        self.assertAlmostEqual(self.opening, .98)
        boundaries = np.cumsum([0] + [int(np.ceil(d * 100)) for d in durations])
        np.testing.assert_allclose(commands[boundaries], np.array(POINTS)[:, :6])
        start, end = boundaries[2:4]
        segment = commands[start:end+1]
        delta = segment[-1] - segment[0]
        progress = (segment - segment[0]) / delta
        self.assertTrue(np.all(np.diff(progress, axis=0) >= 0))
        self.assertLess(np.ptp(progress, axis=1).max(), 1e-10)
        velocities = np.diff(segment, axis=0) * (end - start) / durations[2]
        self.assertLessEqual(abs(velocities).max(), 0.7 + 1e-10)
        np.testing.assert_allclose(velocities[60:150, 3], 0.7)
        self.assertLess(abs(segment[1] - segment[0]).max(), 1e-6)

    def test_wait_for_two_fresh_settled_samples(self):
        poses = np.asarray(POINTS[1:4])
        self.position = POINTS[2][:6]
        def transient():
            self.count += 1
            self.speed = 0.25 if self.count == 2 else 0.
            self.position[0] = 0.64 if self.count == 3 else 0.69
        self.robot.send_get_motor_state_cmd = transient
        self.assertTrue(backend._wait_before_reversal(*poses))
        self.assertEqual(self.count, 5)

    def test_stale_feedback_or_stop_never_enters_next_segment(self):
        poses = POINTS[1:4]
        self.robot.send_get_motor_state_cmd = lambda: None
        self.assertFalse(backend.execute_trajectory_thread(poses, [1.5, 2.2]))
        self.assertEqual(self.position, POINTS[2][:6])
        self.assertEqual(backend.target_positions, POINTS[2][:6])
        self.assertEqual(backend.socketio.emit.call_args.args[0], 'trajectory_error')
        backend.control_mode = 'trajectory'
        backend.trajectory_running = True
        self.robot.send_get_motor_state_cmd = self.stop.set
        self.assertFalse(backend.execute_trajectory_thread(poses, [1.5, 2.2]))
        self.assertEqual(self.position, POINTS[2][:6])
        self.assertTrue(backend.socketio.emit.call_args.args[1]['cancelled'])
