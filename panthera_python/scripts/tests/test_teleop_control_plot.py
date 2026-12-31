"""无硬件测试：python -m unittest discover -s scripts/tests -p test_teleop_control_plot.py"""
import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import patch

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / "5_teleop_control_plot.py"
spec = importlib.util.spec_from_file_location("teleop_plot", SCRIPT)
teleop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(teleop)


class FakeRobot:
    motor_count = 6
    has_gripper = False

    def __init__(self, path):
        self.positions = np.full(6, .2 if Path(path).name == "Leader.yaml" else .1)
        self.commands = []
        self.brakes = 0

    def get_current_pos(self): return self.positions
    def get_current_vel(self): return np.zeros(6)
    def get_current_torque(self): return np.zeros(6)
    def get_Gravity(self): return np.zeros(6)
    def get_friction_compensation(self, *args): return np.zeros(6)
    def pos_vel_tqe_kp_kd(self, *args): self.commands.append(args)
    def set_brake(self): self.brakes += 1


class TeleopPlotTests(unittest.TestCase):
    def setUp(self):
        self.sdk = patch.dict(sys.modules, {"Panthera_lib": types.SimpleNamespace(Panthera=FakeRobot)})
        self.sdk.start()
        self.addCleanup(self.sdk.stop)

    def test_measured_positions_are_separate_from_mapped_target(self):
        teleop.initialize_robots()
        leader, follower, target = teleop.main()
        np.testing.assert_allclose(leader, [.2]*6)
        np.testing.assert_allclose(follower, [.1]*6)
        np.testing.assert_allclose(target, [.28]*6)
        np.testing.assert_allclose(teleop.Follower.commands[-1][0], target)
        np.testing.assert_allclose(teleop.Leader.positions, leader)

    def test_buffer_copies_samples_and_discards_old_history(self):
        buffer = teleop.PlotBuffer()
        positions = np.ones(6)
        buffer.append(0, positions, positions, positions)
        positions[:] = 2
        np.testing.assert_allclose(buffer.snapshot()[0][1], np.ones(6))
        for i in range(1, 2001):
            buffer.append(i*.01, positions, positions, positions)
        samples = buffer.snapshot()
        self.assertLessEqual(len(samples), 1001)
        self.assertGreaterEqual(samples[0][0], 10)
        self.assertEqual(samples[-1][0], 20)

    def test_plot_updates_all_joints_and_scrolls(self):
        buffer = teleop.PlotBuffer()
        stop, finished = threading.Event(), threading.Event()
        plot = teleop.RealtimePlot(plt, buffer, stop, finished)
        self.addCleanup(plt.close, plot.figure)
        for t in (11, 12):
            buffer.append(t, np.arange(6)+t, np.arange(6)+t+1, np.arange(6)+t+2)
        plot.update()
        for joint, (ax, lines) in enumerate(zip(plot.axes, plot.lines)):
            self.assertEqual(ax.get_xlim(), (2, 12))
            for offset, line in enumerate(lines):
                np.testing.assert_allclose(line.get_xdata(), [11, 12])
                np.testing.assert_allclose(line.get_ydata(), [joint+11+offset, joint+12+offset])
        plot.on_close(None)
        self.assertTrue(stop.is_set())

    def test_control_thread_stops_and_brakes_both_arms(self):
        stop, finished = threading.Event(), threading.Event()
        buffer = teleop.PlotBuffer()
        sample_ready = threading.Event()
        original_append = buffer.append

        def append(*args):
            original_append(*args)
            sample_ready.set()

        buffer.append = append
        worker = threading.Thread(target=teleop.control_loop, args=(buffer, stop, finished))
        with contextlib.redirect_stdout(io.StringIO()):
            worker.start()
            try:
                self.assertTrue(sample_ready.wait(2))
            finally:
                stop.set()
                worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertTrue(finished.is_set())
        self.assertEqual(teleop.Leader.brakes, 1)
        self.assertEqual(teleop.Follower.brakes, 1)

    def test_second_arm_initialization_failure_brakes_first_arm(self):
        leader = FakeRobot("Leader.yaml")
        factory = patch.object(sys.modules["Panthera_lib"], "Panthera",
                               side_effect=[leader, RuntimeError("connection failed")])
        stop, finished = threading.Event(), threading.Event()
        with factory, contextlib.redirect_stdout(io.StringIO()):
            teleop.control_loop(teleop.PlotBuffer(), stop, finished)
        self.assertEqual(leader.brakes, 1)
        self.assertTrue(finished.is_set())


if __name__ == "__main__":
    unittest.main()
