"""Offline checks for startup and repeated Position to MIT handoffs."""
from pathlib import Path
import sys
import json
import tempfile
from collections import deque
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend


class HandoffTest(unittest.TestCase):
    def test_feedback_gate_and_per_joint_correction(self):
        states = [SimpleNamespace(num=2, fault=0, position=0., torque=3., velocity=0.) for _ in range(6)]
        self.assertIsNone(backend._handoff_feedback_error(states, [1] * 6))
        for key, value in [('num', 1), ('fault', 1), ('position', 999.), ('torque', float('nan'))]:
            with self.subTest(key=key), patch.object(states[2], key, value):
                self.assertIn('J3', backend._handoff_feedback_error(states, [1] * 6))
        states[2].velocity = 0.1
        states[3].torque = 11.
        anchor = backend._initial_torque_anchor(states)
        for target in (np.zeros(6), np.ones(6)):
            expected = np.full(6, 3.)
            expected[2:4] = target[2:4]
            np.testing.assert_allclose(backend._blend_handoff_torque(target, anchor, 0., 0.1), expected)
        np.testing.assert_allclose(backend._blend_handoff_torque(
            2 * backend.tau_limit, anchor, 0.1, 0.1), backend.tau_limit)

    def test_replay_reported_gravity_step(self):
        hold = np.array([-0.03, -0.26, -0.04, -0.32, 0., -0.17])
        # Reconstruct the gravity target by undoing the old saturated correction.
        gravity = np.array([0., 2.028, 4.257, 0.937, 0., 0.])
        states = [SimpleNamespace(torque=t, velocity=0.) for t in hold]
        anchor = backend._initial_torque_anchor(states)
        frames = np.array([backend._blend_handoff_torque(gravity, anchor, tick / 200., 0.1)
                           for tick in range(21)])
        np.testing.assert_allclose(frames[0], hold)
        np.testing.assert_allclose(frames[-1], gravity)
        self.assertLess(np.abs(np.diff(frames, axis=0)).max(), 0.33)
        self.assertTrue((np.diff(frames[:, 2]) >= 0).all())

    def setUp(self):
        queue = patch.object(backend, '_handoff_logs', deque(maxlen=4))
        queue.start()
        self.addCleanup(queue.stop)

    def test_arm_still_sends_when_gripper_is_absent_or_fails(self):
        robot = Mock(has_gripper=False)
        with patch.object(backend, 'robot', robot):
            backend._send_torque_frame('gravity_comp', np.ones(6), [0.] * 6)
            robot.gripper_control_MIT.assert_not_called()
            robot.has_gripper = True
            robot.gripper_control_MIT.side_effect = RuntimeError('missing gripper')
            backend._send_torque_frame('impedance', np.ones(6), [0.] * 6)
            self.assertEqual(robot.pos_vel_tqe_kp_kd.call_count, 2)

    def test_no_feedback_cancels_without_restarting_position(self):
        robot = Mock(has_gripper=False)
        robot.get_current_state.return_value = [SimpleNamespace(num=1)] * 6
        ticks = iter(range(4))
        def tick(_):
            index = next(ticks)
            if index == 0:
                backend._set_control_mode('gravity_comp')
            elif index == 3:
                backend.loop_running = False

        with patch.multiple(backend, robot=robot, demo_mode=False, script_mode=False,
                            control_mode='position', loop_running=True,
                            timing_stats=backend.timing_stats.copy()), \
             patch.object(backend, '_process_keyboard'), \
             patch.object(backend.socketio, 'emit') as emit, \
             patch.object(backend.time, 'time', return_value=1.), \
             patch.object(backend.time, 'sleep', side_effect=tick), \
             patch.object(backend.time, 'monotonic', side_effect=[0., 0., 0.11]):
            backend.control_loop()
            self.assertEqual(backend.control_mode, 'position')
            emit.assert_called_once_with('mode_changed', {'mode': 'position'})
        robot.Joint_Pos_Vel.assert_called_once()
        robot.pos_vel_tqe_kp_kd.assert_not_called()

    def test_reset_rearms_handoff_after_a_normal_switch(self):
        for mode in ('gravity_comp', 'gravity_friction', 'impedance'):
            with self.subTest(mode=mode):
                self.check_reset(mode)

    def test_unsettled_home_keeps_position_without_resending_reset(self):
        with patch.object(backend.socketio, 'emit') as emit:
            self.check_reset('gravity_comp', settle=False)
            emit.assert_called_once_with('mode_changed', {'mode': 'position'})

    def check_reset(self, mode, settle=True):
        # Measured Position torque and gravity model from the zero-pose trace.
        hold = [-0.09, -0.27, -0.18, 0., -0.04, -0.06]
        gravity = np.array([0., 2.022, 4.263, 0.934, 0., 0.])
        states = [SimpleNamespace(num=1, position=0.3, torque=1., velocity=0., fault=0)
                  for _ in range(6)]
        robot = Mock(has_gripper=False)
        robot.get_current_state.return_value = states
        robot.get_Gravity.side_effect = lambda q: gravity.copy()
        robot.get_friction_compensation.return_value = np.zeros(6)
        def refresh():
            for state in states:
                state.num += 1
        robot.send_get_motor_state_cmd.side_effect = refresh
        clock = 0
        def tick(_):
            nonlocal clock
            clock += 1
            if clock == 1:
                backend._set_control_mode('gravity_comp')
            elif clock == 36:
                backend._set_control_mode('position')
            elif clock == 37:
                backend.handle_reset_all()
            elif clock == 38:
                for st, torque in zip(states, hold):
                    st.position, st.torque = 0., torque
                states[2].velocity = 0.05
                robot.pos_vel_tqe_kp_kd.reset_mock()
                backend._set_control_mode(mode)
            elif clock == 40:
                # The first fresh sample was still moving.
                robot.pos_vel_tqe_kp_kd.assert_not_called()
                if settle:
                    states[2].velocity = 0.
            elif clock >= 105:
                backend.loop_running = False

        with patch.multiple(backend, robot=robot, demo_mode=False, script_mode=False,
                            control_mode='position', current_positions=[0.3] * 6,
                            target_positions=[0.3] * 6, impedance_target=np.zeros(6),
                            target_velocity=0.6, _gripper_target=0., loop_running=True,
                            timing_stats=backend.timing_stats.copy()), \
             patch.object(backend, '_process_keyboard'), \
             patch.object(backend.time, 'time', return_value=1.), \
             patch.object(backend.time, 'sleep', side_effect=tick), \
             patch.object(backend.time, 'monotonic', side_effect=lambda: clock / 200.):
            backend.control_loop()
            if not settle:
                self.assertEqual(backend.control_mode, 'position')
        self.assertEqual(robot.Joint_Pos_Vel.call_count, 3)
        self.assertEqual(robot.Joint_Pos_Vel.call_args.args[0], [0.] * 6)
        if not settle:
            robot.pos_vel_tqe_kp_kd.assert_not_called()
            return
        frames = np.array([call.args[2] for call in robot.pos_vel_tqe_kp_kd.call_args_list])
        np.testing.assert_allclose(frames[0], hold)
        np.testing.assert_allclose(frames[25], (gravity + hold) / 2.)
        np.testing.assert_allclose(frames[50], gravity)
        self.assertLess(np.abs(np.diff(frames, axis=0)).max(), 0.14)
        record = backend._handoff_logs[-1]
        self.assertFalse(record['first'])
        self.assertEqual(record['mode'], mode)
        self.assertEqual(record['blend_ms'], 250)
        self.assertGreaterEqual(record['frames'][-1]['ms'], 300)

    def test_first_change_and_repeat_for_each_mode(self):
        for mode in ('gravity_comp', 'gravity_friction', 'impedance'):
            with self.subTest(mode=mode):
                self.check_change(mode)

    def check_change(self, mode):
        robot = Mock(has_gripper=True)
        robot.get_current_state_gripper.return_value = SimpleNamespace(position=0.74, fault=0)
        robot.get_Gravity.side_effect = lambda q: np.ones(6)
        robot.get_friction_compensation.return_value = np.full(6, 0.1)
        states = [SimpleNamespace(num=1, position=0.3, torque=1.15, velocity=0., fault=0) for _ in range(6)]
        robot.get_current_state.return_value = states
        def refresh():
            if robot.send_get_motor_state_cmd.call_count < 3:
                return
            for state in states:
                state.num += 1
        robot.send_get_motor_state_cmd.side_effect = refresh

        # Position, prepare, first MIT, halfway, settled, Position, second MIT.
        times = iter([0., 0., 0.005, 0.01, 0.06, 0.17, 0.18])
        modes = iter([mode, mode, mode, mode, mode, 'position', mode, None])
        def tick(_):
            if robot.send_get_motor_state_cmd.call_count < 3:
                robot.pos_vel_tqe_kp_kd.assert_not_called()
            next_mode = next(modes)
            if next_mode == 'position':
                backend.current_positions = [0.3] * 6
            if next_mode is None:
                backend.loop_running = False
            elif next_mode != backend.control_mode:
                backend._set_control_mode(next_mode)

        with patch.multiple(backend, robot=robot, demo_mode=False, script_mode=False,
                            control_mode='position', current_positions=[0.1] * 6,
                            _gripper_target=0.,
                            target_positions=[0.] * 6, impedance_target=np.zeros(6),
                            loop_running=True, timing_stats=backend.timing_stats.copy()), \
             patch.object(backend, '_process_keyboard'), \
             patch.object(backend, '_send_gripper_position_velocity_acceleration') as send_gripper, \
             patch.object(backend.time, 'time', return_value=1.), \
             patch.object(backend.time, 'sleep', side_effect=tick), \
             patch.object(backend.time, 'monotonic', side_effect=times):
            backend.control_loop()
        self.assertEqual([c.args[0] for c in send_gripper.call_args_list], [0., 0.74])
        with tempfile.TemporaryDirectory() as folder:
            filename = Path(folder) / 'handoff.jsonl'
            with patch.object(backend, '_handoff_log_path', str(filename)):
                backend._write_handoff_log()
            record = json.loads(filename.read_text())
            self.assertTrue(record['first'])
            self.assertEqual(record['mode'], mode)
            self.assertEqual([row['ms'] for row in record['frames']], [0., 50., 160.])
            self.assertEqual(record['frames'][0]['cmd_Nm'], [1.15] * 6)
        steady = 1.1 if mode == 'gravity_friction' else 1.
        frames = robot.pos_vel_tqe_kp_kd.call_args_list
        self.assertEqual(len(frames), 4)
        self.assertEqual(robot.Joint_Pos_Vel.call_count, 2)
        for frame, expected in zip(frames, [1.15, (steady + 1.15)/2, steady, steady]):
            np.testing.assert_allclose(frame.args[2], [expected] * 6)
        sends = [call for call in robot.method_calls if call[0] in
                 ('gripper_control_MIT', 'pos_vel_tqe_kp_kd')]
        self.assertEqual([call[0] for call in sends], ['gripper_control_MIT', 'pos_vel_tqe_kp_kd'] * 4)
        for call in sends[::2]:
            self.assertEqual(call.kwargs, {'send': False})
            self.assertEqual(call.args[3], 0.65 if mode == 'impedance' else 0.)
