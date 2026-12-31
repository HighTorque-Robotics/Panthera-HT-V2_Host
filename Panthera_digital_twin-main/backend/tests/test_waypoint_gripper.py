"""Exercise Waypoints with real interpolation and no hardware or network."""
from pathlib import Path
import sys
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend
from panthera_sim import PantheraSim


class WaypointGripperTest(unittest.TestCase):
    def setUp(self):
        self.arm = [0.0] * 6
        self.grip = SimpleNamespace(position=0.2)
        self.motor = Mock()
        self.robot = SimpleNamespace(
            has_gripper=True, gripper_id=7, Motors=[None] * 6 + [self.motor],
            get_current_state_gripper=lambda: self.grip,
            get_current_pos=lambda: self.arm.copy(), send_get_motor_state_cmd=Mock(),
            Joint_Pos_Vel=Mock(return_value=True), send=Mock(), motor_count=6,
            septic_interpolation=PantheraSim.septic_interpolation,
        )
        state = patch.multiple(
            backend, robot=self.robot, demo_mode=False, script_mode=False,
            control_mode='position', trajectory_running=False, trajectory_stop=Event(),
            trajectory_progress=0., waypoints=[], target_positions=[0.] * 6,
            target_velocity=0.6, current_positions=self.arm, _gripper_target=1.3,
            JOINT_CONFIG=[{'name': 'gripper', 'kind': 'gripper', 'index': 6, 'min': 0., 'max': 1.8}],
            precise_sleep=Mock(), connected_clients=set(),
        )
        state.start()
        self.addCleanup(state.stop)
        self.client = backend.app.test_client()
        self.sock = backend.socketio.test_client(backend.app)
        self.addCleanup(self.sock.disconnect)
        self.sock.get_received()

    def run_inline(self):
        # Run the real WebSocket handler and worker synchronously for deterministic Stop tests.
        def inline(target, args, daemon):
            return SimpleNamespace(start=lambda: target(*args))
        with patch.object(backend.threading, 'Thread', side_effect=inline):
            backend.handle_run_trajectory({'control_rate': 20})

    def test_position_holds_measured_opening_after_reset(self):
        for mode, opening in [('gravity_comp', 0.74), ('gravity_friction', 1.8), ('impedance', 0.32)]:
            with self.subTest(mode=mode):
                backend.handle_reset_all()
                self.assertEqual(backend._gripper_target, 0.)
                backend.control_mode = mode
                self.grip.position = opening
                self.sock.emit('set_mode', {'mode': 'position'})
                self.assertEqual(backend.control_mode, 'position')
                # Two ticks must send a single hold command without restarting the profile.
                ticks = iter([True, False])
                def tick(_):
                    backend.loop_running = next(ticks)
                self.motor.reset_mock()
                with patch.multiple(backend, loop_running=True,
                                    timing_stats=backend.timing_stats.copy()), \
                     patch.object(backend, '_process_keyboard'), \
                     patch.object(backend.time, 'time', return_value=1.), \
                     patch.object(backend.time, 'sleep', side_effect=tick):
                    backend.control_loop()
                self.motor.pos_vel_acc.assert_called_once_with(
                    opening, backend.target_velocity, backend.GRIPPER_MOVE_ACCELERATION)

    def test_position_rejects_invalid_feedback_without_replaying_target(self):
        backend.control_mode = 'gravity_comp'
        self.arm[:] = [0.4] * 6
        for state in (None, SimpleNamespace(position=float('nan')), SimpleNamespace(position=999.),
                      SimpleNamespace(position=0., available=False), SimpleNamespace(position=0., fault=1),
                      SimpleNamespace(position=1.9)):
            with self.subTest(state=state):
                self.grip = state
                response = self.client.post('/api/set_mode', json={'mode': 'position'})
                self.assertEqual(response.status_code, 409)
                self.sock.emit('set_mode', {'mode': 'position'})
                event = self.sock.get_received()[-1]
                self.assertEqual(event['name'], 'mode_changed')
                self.assertEqual(event['args'][0]['mode'], 'gravity_comp')
                self.assertTrue(event['args'][0]['error'])
                self.assertEqual(backend.control_mode, 'gravity_comp')
                self.assertEqual(backend.target_positions, [0.] * 6)
                self.assertEqual(backend._gripper_target, 1.3)
                self.motor.pos_vel_acc.assert_not_called()

    def test_waypoint_rejects_failed_switch_without_starting_move(self):
        backend.control_mode = 'gravity_friction'
        self.grip = None
        backend.waypoints.append({'positions': [0.2] * 6, 'gripper_position': 0.})
        response = self.client.post('/api/waypoints/go_to', json={'index': 0})
        self.assertEqual(response.status_code, 409)
        self.sock.emit('go_to_waypoint', {'index': 0})
        self.assertEqual(self.sock.get_received()[-1]['name'], 'waypoint_error')
        self.assertEqual(backend.control_mode, 'gravity_friction')
        self.assertEqual(backend.target_positions, [0.] * 6)
        self.assertEqual(backend._gripper_target, 1.3)

    def test_position_accepts_real_zero_and_preserves_subsequent_edits(self):
        backend.control_mode = 'gravity_comp'
        self.grip.position = 0.
        self.assertEqual(self.client.post('/api/set_mode', json={'mode': 'position'}).status_code, 200)
        self.assertEqual(backend._gripper_target, 0.)
        backend._set_gripper_target(0.45)
        self.sock.emit('set_mode', {'mode': 'position'})
        self.assertEqual(backend._gripper_target, 0.45)

    def test_both_interfaces_capture_edit_and_go_to(self):
        self.sock.emit('add_waypoint', {'positions': self.arm, 'gripper_position': 0.0})
        point = self.sock.get_received()[0]['args'][0]['waypoints'][0]
        self.assertEqual(point['gripper_position'], 0.)
        backend.control_mode = 'gravity_comp'
        self.sock.emit('go_to_waypoint', {'index': 0})
        self.assertEqual(backend.control_mode, 'position')
        self.assertEqual(backend._gripper_target, 0.)
        result = self.client.post('/api/waypoints/add', json={})
        self.assertEqual(result.json['waypoint']['gripper_position'], 0.2)
        for edit in ({'gripper_position': 2.2}, {'duration': 2.}):
            result = self.client.post('/api/waypoints/update', json={'index': 1, **edit})
            self.assertEqual(result.json['waypoint']['gripper_position'], 1.8)
        self.client.post('/api/waypoints/go_to', json={'index': 1})
        self.assertEqual(backend._gripper_target, 1.8)
        result = self.client.post('/api/waypoints/add', json={'gripper_position': None})
        self.assertEqual(result.status_code, 400)
        self.assertEqual(len(backend.waypoints), 2)

    def test_open_close_and_first_point_blend_with_stationary_arm(self):
        for opening in (0., 1.8, 0.):
            self.sock.emit('add_waypoint', {'positions': self.arm, 'gripper_position': opening})
        poses, durations = backend._prepare_trajectory_from_current_pose()
        self.assertEqual([p[-1] for p in poses], [0.2, 0., 1.8, 0.])
        self.assertAlmostEqual(durations[1], self.client.get('/api/waypoints').json['waypoints'][0]['duration'])
        self.assertGreater(durations[1], 1.)
        self.run_inline()
        commands = [c.args for c in self.motor.pos_vel_acc.call_args_list]
        values = [c[0] for c in commands]
        self.assertEqual(values[0], 0.2)
        self.assertIn(1.8, values)
        self.assertEqual(values[-1], 0.)
        self.assertTrue(any(0.3 < x < 1.7 for x in values))
        self.assertTrue(all(0 <= p <= 1.8 and v == 0.7 and a == 0.8 for p, v, a in commands))
        self.assertEqual(self.robot.send.call_count, len(commands))
        self.assertTrue(all([len(x) for x in c.args] == [6, 6, 6]
                            for c in self.robot.Joint_Pos_Vel.call_args_list))
        self.assertEqual(backend._gripper_target, 0.)
        self.assertEqual(backend.trajectory_progress, 1.)
        self.assertEqual(backend.control_mode, 'position')

    def test_stop_or_rejection_holds_measured_pose_instead_of_final_waypoint(self):
        for value in (0.2, 1.):
            self.sock.emit('add_waypoint', {'positions': [value] * 6, 'gripper_position': value})
        def stop(_):
            self.arm[:] = [0.05] * 6
            self.grip.position = 0.35
            backend.handle_stop_trajectory()
        backend.precise_sleep.side_effect = stop
        self.run_inline()
        self.assertEqual(self.robot.Joint_Pos_Vel.call_count, 1)
        self.assertEqual(backend.target_positions, self.arm)
        self.assertEqual(backend._gripper_target, 0.35)
        self.assertFalse(backend.trajectory_running)
        self.assertTrue(self.sock.get_received()[-1]['args'][0]['cancelled'])
        self.robot.Joint_Pos_Vel.return_value = False
        self.run_inline()
        self.assertEqual(self.sock.get_received()[-1]['name'], 'trajectory_error')
        self.assertEqual(backend._gripper_target, 0.35)

    def test_missing_feedback_prevents_start_and_stop_keeps_last_sent_opening(self):
        for value in (0.2, 1.):
            self.sock.emit('add_waypoint', {'positions': self.arm, 'gripper_position': value})
        self.grip.position = float('nan')
        self.assertEqual(self.client.post('/api/trajectory/run', json={}).status_code, 400)
        self.motor.pos_vel_acc.assert_not_called()
        self.grip.position = 0.2

        def drop_feedback(_):
            self.grip.position = float('nan')
            backend.handle_stop_trajectory()

        backend.precise_sleep.side_effect = drop_feedback
        self.run_inline()
        self.assertEqual(backend._gripper_target, 0.2)
        self.assertEqual(backend.control_mode, 'position')

    def test_demo_and_absent_gripper(self):
        self.robot.has_gripper = False
        for x in (0., 0.3):
            self.sock.emit('add_waypoint', {'positions': [x] * 6, 'gripper_position': 1.})
        self.assertNotIn('gripper_position', backend.waypoints[0])
        self.run_inline()
        self.assertEqual(backend._gripper_target, 1.3)
        self.assertEqual(backend.target_positions, [0.3] * 6)
        backend.demo_mode = True
        backend.waypoints.clear()
        for x in (1.3, 0.):
            self.sock.emit('add_waypoint', {'positions': self.arm, 'gripper_position': x})
        self.run_inline()
        self.assertEqual(backend._gripper_target, 0.)
        self.motor.pos_vel_acc.assert_not_called()
