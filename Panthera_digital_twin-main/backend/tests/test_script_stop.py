"""Stop the SDK examples against fake motors, with no hardware connection."""
from collections import deque
import io
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend


class FakeRobot:
    motor_count = 6
    has_gripper = True
    gripper_id = 7
    joint_limits = None

    def __init__(self):
        self.arm = [SimpleNamespace(num=1, position=0., torque=0., velocity=0., fault=0)
                    for _ in range(6)]
        self.grip = SimpleNamespace(num=1, position=0., fault=0)
        self.gripper_motor = Mock()
        self.Motors = [None] * 6 + [self.gripper_motor]
        self.sent = threading.Event()
        self.polling = threading.Event()
        self.commands = []
        self.set_brake = Mock()
        self.send = Mock()
        self.measured = [0.2, 0.5, 0.4, -0.1, 0.3, 0.1]

    def get_current_state(self):
        return self.arm

    def get_current_state_gripper(self):
        return self.grip

    def send_get_motor_state_cmd(self):
        for state, pos in zip(self.arm, self.measured):
            state.num += 1
            state.position = pos
        self.grip.num += 1
        self.grip.position = 0.73

    def get_current_pos(self):
        return np.array([s.position for s in self.arm])

    def get_current_vel(self):
        return np.zeros(6)

    get_current_torque = get_current_vel

    def Joint_Pos_Vel(self, pos, vel, acc=None, iswait=False):
        self.commands.append(('position', list(pos), iswait))
        self.sent.set()
        return True

    def Joint_Vel(self, vel):
        self.commands.append(('velocity', list(vel)))
        self.sent.set()
        return True

    def pos_vel_tqe_kp_kd(self, *args, **kwargs):
        self.commands.append(('MIT',))
        self.sent.set()
        return True

    def gripper_control_MIT(self, *args):
        return True

    def check_position_reached(self, *args):
        self.polling.set()
        return False, []

    def wait_for_position(self, *args):
        # Same polling boundary as the SDK's blocking position and moveJ calls.
        while not self.check_position_reached(*args)[0]:
            backend.time.sleep(0.005)

    def moveL(self):
        return self._execute_trajectory()

    def _execute_trajectory(self):
        for _ in range(50):
            self.pos_vel_tqe_kp_kd()
            backend.time.sleep(0.005)


class ScriptStopTest(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.client = backend.app.test_client()
        state = patch.multiple(
            backend, robot=self.robot, demo_mode=False, script_mode=False, trajectory_running=False,
            _script_process=None, _script_name=None, _script_hold_commands=None,
            _script_stop_event=threading.Event(), _script_hold_error=None, _script_output=deque(),
            control_mode='gravity_comp', current_positions=[0.] * 6, target_positions=[1.] * 6,
            current_velocities=[0.] * 6, current_torques=[0.] * 6, _gripper_target=0.,
            target_velocity=0.4, script_state={}, timing_stats=backend.timing_stats.copy(),
            JOINT_CONFIG=[dict(kind='arm', name=f'j{i}', min=-2., max=2.) for i in range(6)]
                         + [dict(kind='gripper', name='gripper', min=0., max=1.8, index=6)])
        state.start()
        self.addCleanup(state.stop)
        self.addCleanup(self.cleanup_worker)

    def cleanup_worker(self):
        backend._script_stop_event.set()
        worker = backend._script_process
        if isinstance(worker, threading.Thread):
            worker.join(timeout=1)

    def stop(self):
        return self.client.post('/api/scripts/stop')

    def test_natural_completion_holds_after_original_sdk_cleanup(self):
        path, _ = backend.resolve_script_path('1_Joint_PosVel_control.py')
        for mode in ('position', 'gravity_comp', 'gravity_friction', 'impedance'):
            with self.subTest(mode=mode):
                backend.control_mode = mode
                backend.script_mode = True
                backend._script_process = threading.current_thread()
                backend.target_positions[:] = [1.] * 6
                self.robot.commands.clear()
                self.robot.set_brake.side_effect = lambda: self.robot.commands.append(('brake',))
                with patch.object(self.robot, 'check_position_reached', return_value=(True, [])), \
                     patch.object(self.robot, 'gripper_open', create=True), \
                     patch.object(self.robot, 'gripper_close', create=True), \
                     patch.object(backend._script_stop_event, 'wait', return_value=False), \
                     patch.object(backend.socketio, 'emit') as emit:
                    backend._run_script_in_thread(path)
                self.assertEqual(self.robot.commands[-2:], [
                    ('brake',), ('position', self.robot.measured, False)])
                self.assertEqual(backend.target_positions, self.robot.measured)
                self.assertEqual(backend._gripper_target, 0.73)
                self.assertEqual(backend.control_mode, 'position')
                self.assertFalse(backend.script_mode)
                self.assertFalse(backend._script_is_running())
                emit.assert_called_once_with('mode_changed', {'mode': 'position'})

    def test_demo_completion_preserves_final_pose(self):
        backend.demo_mode = backend.script_mode = True
        worker = backend._script_process = Mock(stdout=io.StringIO())
        worker.wait.return_value = 0
        self.client.post('/api/script_state', json={'positions': self.robot.measured, 'gripper_position': 0.6})
        backend._watch_script_process(worker)
        self.assertEqual(backend.target_positions, self.robot.measured)
        self.assertEqual(backend._gripper_target, 0.6)
        self.assertEqual(backend.control_mode, 'position')
        self.assertFalse(backend.script_mode)

    def test_completion_does_not_override_stop_shutdown_or_another_worker(self):
        worker = backend._script_process = object()
        backend.script_mode = True
        backend._finish_script_worker(object(), True)
        with patch.object(backend, '_shutdown_complete', True):
            backend._finish_script_worker(worker, True)
        self.assertIs(backend._script_process, worker)
        self.assertFalse(self.robot.commands)
        self.assertEqual(self.stop().status_code, 200)
        backend._finish_script_worker(worker, True)
        self.assertEqual(len(self.robot.commands), 1)

    def test_failed_completion_hold_keeps_retry_available(self):
        backend.script_mode = True
        worker = backend._script_process = object()
        with patch.object(backend, 'HANDOFF_FEEDBACK_TIMEOUT', 0), patch.object(self.robot, 'send_get_motor_state_cmd'):
            backend._finish_script_worker(worker, True)
        self.assertTrue(backend.script_mode)
        self.assertTrue(self.client.get('/api/scripts').json['hold_error'])
        self.assertEqual(self.stop().status_code, 200)
        self.assertEqual(backend.control_mode, 'position')

    def test_stop_interrupts_wait_sleep_and_repeated_commands(self):
        for filename in ('1_Joint_PosVel_control.py', '1_Joint_Vel_control.py', '1_Joint_PD_control.py'):
            with self.subTest(script=filename):
                self.robot.sent.clear()
                self.robot.commands.clear()
                self.robot.gripper_motor.reset_mock()
                self.assertTrue(self.client.post('/api/scripts/run', json={'script': filename}).json['success'])
                worker = backend._script_process
                self.assertTrue(self.robot.sent.wait(1), backend._get_script_output())
                if filename == '1_Joint_PosVel_control.py':
                    self.assertTrue(self.robot.polling.wait(1))
                self.assertEqual(self.client.post('/api/scripts/run', json={'script': filename}).status_code, 409)
                with patch.object(backend.socketio, 'emit') as emit:
                    response = self.stop()
                    self.assertEqual(response.status_code, 200, response.json)
                    emit.assert_called_once_with('mode_changed', {'mode': 'position'})
                worker.join(timeout=1)
                self.assertFalse(worker.is_alive())
                self.assertEqual(backend.control_mode, 'position')
                self.assertFalse(backend.script_mode)
                self.assertEqual(backend.target_positions, self.robot.measured)
                self.assertEqual(self.robot.commands[-1], ('position', self.robot.measured, False))
                self.assertEqual(backend._gripper_target, 0.73)
                self.robot.gripper_motor.pos_vel_acc.assert_called_once_with(
                    0.73, backend.POSITION_MOVE_VELOCITY, backend.GRIPPER_MOVE_ACCELERATION)
                self.robot.set_brake.assert_not_called()
                self.assertEqual(self.stop().json['status'], 'not_running')

    def test_stop_during_nested_cartesian_trajectory(self):
        source = 'from Panthera_lib import Panthera\nrobot = Panthera()\ntry: robot.moveL()\nfinally: robot.set_brake()'
        with patch.object(backend.tokenize, 'open', return_value=io.StringIO(source)):
            self.client.post('/api/scripts/run', json={'script': '6_moveL_pos_control.py'})
            worker = backend._script_process
            self.assertTrue(self.robot.sent.wait(1))
            self.assertEqual(self.stop().status_code, 200)
            worker.join(timeout=1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(self.robot.commands[-1], ('position', self.robot.measured, False))
        self.robot.set_brake.assert_not_called()

    def test_position_cache_does_not_suppress_or_repeat_takeover(self):
        self.robot.has_gripper = False
        backend.control_mode = 'position'
        backend.target_positions[:] = self.robot.measured
        backend.target_velocity = backend.POSITION_MOVE_VELOCITY
        ticks = iter(range(5))

        def tick(_):
            i = next(ticks)
            if i == 0:
                backend.script_mode = True
                self.robot.Joint_Vel([0.1] * 6)
            elif i == 1:
                self.assertEqual(self.stop().status_code, 200)
            elif i == 4:
                backend.loop_running = False

        with patch.object(backend, 'loop_running', True), patch.object(backend, '_process_keyboard'), \
             patch.object(backend.time, 'time', return_value=1.), patch.object(backend.time, 'sleep', side_effect=tick):
            backend.control_loop()
        self.assertEqual([c[0] for c in self.robot.commands], ['position', 'velocity', 'position'])
        self.robot.gripper_motor.pos_vel_acc.assert_not_called()

    def test_no_fresh_feedback_brakes_blocks_old_targets_and_allows_retry(self):
        backend.script_mode = True
        with patch.object(self.robot, 'send_get_motor_state_cmd'), patch.object(backend, 'HANDOFF_FEEDBACK_TIMEOUT', 0):
            self.assertEqual(self.stop().status_code, 503)
        self.robot.set_brake.assert_called_once()
        self.assertFalse(self.robot.commands)
        self.assertTrue(backend.script_mode)
        self.assertTrue(self.client.get('/api/scripts').json['hold_error'])
        self.assertEqual(self.stop().status_code, 200)
        self.assertEqual(backend.target_positions, self.robot.measured)
        self.assertFalse(backend.script_mode)

    def test_failed_gripper_does_not_release_arm(self):
        backend.script_mode = True
        self.robot.grip.fault = 1
        self.assertEqual(self.stop().status_code, 503)
        self.robot.gripper_motor.brake.assert_called_once()
        self.robot.set_brake.assert_not_called()
        self.robot.gripper_motor.pos_vel_acc.assert_not_called()
        self.assertEqual(self.robot.commands, [('position', self.robot.measured, False)])

    def test_demo_holds_last_packet_and_ignores_late_updates(self):
        backend.demo_mode = backend.script_mode = True
        worker = backend._script_process = Mock(spec=backend._subprocess.Popen)
        self.client.post('/api/script_state', json={'positions': self.robot.measured,
                         'velocities': [0.2] * 6, 'gripper_position': 0.65})
        self.assertEqual(self.stop().status_code, 200)
        worker.terminate.assert_called_once()
        self.assertEqual(backend.control_mode, 'position')
        self.assertEqual(backend.target_positions, self.robot.measured)
        self.assertEqual(backend.current_velocities, [0.] * 6)
        self.assertEqual(backend._gripper_target, 0.65)
        late = self.client.post('/api/script_state', json={'positions': [0.] * 6})
        self.assertEqual(late.status_code, 409)
        self.assertEqual(backend.current_positions, self.robot.measured)
        self.assertFalse(backend.script_mode)
