"""Exercise Position commands without motors or background threads."""
from pathlib import Path
import sys
from threading import Lock
from types import SimpleNamespace
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend


class PositionControlTest(unittest.TestCase):
    def setUp(self):
        state = patch.multiple(
            backend, robot=None, demo_mode=False, script_mode=False,
            control_mode='position', loop_running=False,
            target_lock=Lock(), target_positions=[0.8] * 6,
            current_positions=[0.7] * 6, target_velocity=0.4,
            impedance_target=np.zeros(6),
            JOINT_CONFIG=[{'name': f'joint{i+1}', 'index': i,
                           'min': -2.0, 'max': 2.0, 'kind': 'arm'}
                          for i in range(6)],
            waypoints=[{'positions': [0.5] * 6, 'duration': 1.0}],
            timing_stats={'loop_count': 0, 'avg_cmd_time': 0.0, 'overruns': 0},
        )
        state.start()
        self.addCleanup(state.stop)
        self.client = backend.app.test_client()

    def test_position_sends_same_velocity_and_acceleration_at_any_distance(self):
        calls = []

        def send(pos, vel, acc, iswait=False):
            calls.append((list(pos), list(vel), list(acc), iswait))
            backend.loop_running = False

        backend.robot = SimpleNamespace(acceleration=np.array([2.0] * 6),
                                        Joint_Pos_Vel=send)
        with patch.object(backend, '_process_keyboard'), patch.object(backend.time, 'sleep'):
            for measured in (0.0, 0.7999):
                backend.current_positions[:] = [measured] * 6
                backend.loop_running = True
                backend.control_loop()
        self.assertEqual(calls, [([0.8] * 6, [0.4] * 6, [2.0] * 6, False)] * 2)

    def test_home_and_reset_set_zero_target_and_fixed_velocity(self):
        with patch.object(backend, '_set_gripper_target') as gripper:
            for reset in (lambda: self.client.post('/api/home'),
                          backend.handle_home, backend.handle_reset_all):
                backend.target_positions[:] = [0.8] * 6
                reset()
                self.assertEqual(backend.target_positions, [0.0] * 6)
                self.assertEqual(backend.target_velocity, 0.7)
            self.assertEqual(gripper.call_count, 3)
            gripper.assert_called_with(0.0, velocity=0.7)

    def test_mode_switch_holds_current_position(self):
        for mode in ('gravity_comp', 'gravity_friction', 'impedance'):
            backend.control_mode = mode
            backend._set_control_mode('position')
            self.assertEqual(backend.target_positions, backend.current_positions)
            self.assertEqual(backend.target_velocity, 0.4)

    def test_waypoint_sets_final_target_immediately_after_mode_switch(self):
        with patch.object(backend.socketio, 'emit', Mock()):
            for command in (lambda: self.client.post('/api/waypoints/go_to', json={'index': 0}),
                            lambda: backend.handle_go_to_waypoint({'index': 0})):
                backend.control_mode = 'gravity_comp'
                command()
                self.assertEqual(backend.control_mode, 'position')
                self.assertEqual(backend.target_positions, [0.5] * 6)
                self.assertEqual(backend.target_velocity, 0.7)

    def make_startup_robot(self, positions):
        return SimpleNamespace(
            motor_count=6, has_gripper=True,
            send_get_motor_state_cmd=Mock(),
            get_current_state=Mock(return_value=[
                SimpleNamespace(position=p, fw_version=SimpleNamespace(data32=1))
                for p in positions]),
            get_current_state_gripper=Mock(return_value=SimpleNamespace(position=1.1)),
            gripper_control_MIT=Mock(return_value=True),
            Joint_Pos_Vel=Mock(),
        )

    def initialize_fake_robot(self, robot):
        module = types.ModuleType('scripts.Panthera_lib.Panthera')
        module.Panthera = Mock(return_value=robot)
        with patch.dict(sys.modules, {'scripts.Panthera_lib.Panthera': module}), \
                patch.object(backend.time, 'sleep'), \
                patch.object(backend, '_start_position_reset') as reset:
            result = backend.init_robot('unused.yaml')
            reset.assert_not_called()
        return result

    def test_startup_keeps_measured_arm_and_gripper_positions(self):
        positions = [0.2, 0.6, 1.0, -0.3, 0.1, -0.4]
        robot = self.make_startup_robot(positions)
        with patch.object(backend, '_gripper_target', 0.0):
            self.assertTrue(self.initialize_fake_robot(robot))
            self.assertEqual(backend.target_positions, positions)
            self.assertEqual(backend.current_positions, positions)
            self.assertIsNot(backend.target_positions, backend.current_positions)
            robot.gripper_control_MIT.assert_called_once_with(1.1, 0.0, 0.0, 0.9, 0.06)
            self.assertEqual(backend._gripper_target, 1.1)
            robot.Joint_Pos_Vel.assert_not_called()
            robot.acceleration = np.array([2.0] * 6)
            robot.Joint_Pos_Vel.side_effect = lambda *a, **kw: setattr(backend, 'loop_running', False)
            backend.loop_running = True
            with patch.object(backend, '_process_keyboard'), patch.object(backend.time, 'sleep'):
                backend.control_loop()
            robot.Joint_Pos_Vel.assert_called_once_with(
                positions, [0.4] * 6, [2.0] * 6, iswait=False)

    def test_invalid_startup_feedback_never_falls_back_to_zero(self):
        for positions in ([999.0] * 6, [float('nan')] * 6, [3.0] * 6):
            robot = self.make_startup_robot(positions)
            backend.target_positions[:] = [0.8] * 6
            self.assertFalse(self.initialize_fake_robot(robot))
            self.assertEqual(backend.target_positions, [0.8] * 6)
            robot.Joint_Pos_Vel.assert_not_called()
            robot.gripper_control_MIT.assert_not_called()


if __name__ == '__main__':
    unittest.main()
