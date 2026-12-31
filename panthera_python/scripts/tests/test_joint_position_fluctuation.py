"""无需 SDK 或硬件的信号分析验证。"""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import csv
import io

import numpy as np

spec = importlib.util.spec_from_file_location(
    'fluctuation', Path(__file__).resolve().parents[1] / '8_joint_position_fluctuation.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class FluctuationTest(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(0, 10, 1 / 500)

    def test_known_sine(self):
        q = np.deg2rad(20 + 0.01 * np.sin(2 * np.pi * 40 * self.t))
        result, _, _ = module.analyze(self.t, q, [20, 100])
        self.assertAlmostEqual(result['std_deg'], 0.01 / np.sqrt(2), places=8)
        self.assertAlmostEqual(result['band_rms_deg'], 0.01 / np.sqrt(2), places=8)
        self.assertAlmostEqual(result['peak_frequency_hz'], 40, places=6)
        self.assertAlmostEqual(max(result['fft_amplitude_deg']), 0.01, places=7)

    def test_fft_dc_and_nyquist_scaling(self):
        self.assertTrue(np.all(module.fft_amplitude(np.ones(100)) == 0))
        self.assertAlmostEqual(module.fft_amplitude(0.02 * (-1.) ** np.arange(100))[-1], 0.02)

    def test_constant_has_no_peak(self):
        result, _, _ = module.analyze(self.t, np.ones(len(self.t)), [20, 100])
        self.assertEqual(result['std_deg'], 0)
        self.assertEqual(result['band_rms_deg'], 0)
        self.assertIsNone(result['peak_frequency_hz'])

    def test_gap_splits_spectrum_without_losing_sine(self):
        t = self.t.copy()
        t[len(t) // 2:] += 0.2
        q = np.deg2rad(0.01 * np.sin(2 * np.pi * 40 * t))
        result, f, _ = module.analyze(t, q, [20, 100])
        self.assertGreater(len(f), 0)
        self.assertEqual(result['timing_breaks'], 1)
        self.assertAlmostEqual(result['peak_frequency_hz'], 40, places=6)
        self.assertAlmostEqual(result['band_rms_deg'], 0.01 / np.sqrt(2), places=7)

    def test_fragmented_data_has_no_spectrum(self):
        t = self.t + np.floor(np.arange(len(self.t)) / 100) * 0.1
        result, f, _ = module.analyze(t, np.sin(t), [20, 100])
        self.assertEqual(len(f), 0)
        self.assertIsNone(result['band_rms_deg'])

    def test_band_out_of_range(self):
        result, _, _ = module.analyze(self.t, np.sin(self.t), [20, 300])
        self.assertIsNone(result['band_rms_deg'])

    def test_invalid_data(self):
        with self.assertRaises(ValueError):
            module.analyze([0] * 20, np.ones(20), [20, 100])

    def test_auxiliary_nan_does_not_reject_position(self):
        module.validate_position(0.1, float('nan'), float('inf'), 4)

    def test_invalid_position_diagnostic(self):
        with self.assertRaisesRegex(RuntimeError, 'position=999.0'):
            module.validate_position(999.0, 0.0, 0.0, 4)

    def test_warmup_waits_for_initial_position(self):
        clock = [0.0]
        def sleep(seconds):
            clock[0] += seconds
        def state():
            return SimpleNamespace(position=999.0 if clock[0] < 0.05 else 0.1,
                                   velocity=0.0, torque=0.0, fault=0, mode=0,
                                   fw_version=SimpleNamespace(data32=1))
        robot = SimpleNamespace(motor_count=1, send_get_motor_state_cmd=lambda: None,
                                Motors=[SimpleNamespace(get_motor_state=state)])
        with patch.object(module.time, 'perf_counter', side_effect=lambda: clock[0]), \
                patch.object(module.time, 'sleep', side_effect=sleep):
            rows, error = module.capture(robot, 0.1, 100, 0.1, csv.writer(io.StringIO()))
        self.assertIsNone(error)
        self.assertGreater(len(rows), 0)
        self.assertTrue(all(row[2] == 0.1 for row in rows))


if __name__ == '__main__':
    unittest.main()
