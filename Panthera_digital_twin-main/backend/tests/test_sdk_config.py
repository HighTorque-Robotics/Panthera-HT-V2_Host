"""Verify SDK 6.x configuration loading without connecting to any motors."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend
from panthera_sim import PantheraSim


class SDKConfigTest(unittest.TestCase):
    def test_new_configs_load_without_legacy_kinematics_section(self):
        root = Path(__file__).resolve().parents[3] / 'panthera_python'
        for name in ('Follower', 'Leader'):
            with self.subTest(name=name):
                path = root / 'robot_param' / f'{name}.yaml'
                config = backend.load_config(str(path))
                self.assertNotIn('kinematics', config)
                sim = PantheraSim(str(path))
                self.assertEqual(len(sim.joint_ids), 6)
                self.assertEqual(sim.joint_names,
                                 [jc['name'] for jc in backend._arm_joint_config()])
                fk = sim.forward_kinematics(np.zeros(6))
                self.assertIsNotNone(fk)
                self.assertTrue(np.all(np.isfinite(fk['position'])))
                response = backend.app.test_client().get('/api/config')
                self.assertEqual(response.status_code, 200)
                self.assertEqual(len(response.json['joints']), 7)


if __name__ == '__main__':
    unittest.main()
