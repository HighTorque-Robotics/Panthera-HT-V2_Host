"""Check both script launch paths without executing motion commands."""
from collections import deque
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import app as backend
import run_script


SDK_SCRIPTS = Path(__file__).resolve().parents[3] / 'panthera_python' / 'scripts'
EXPECTED = [
    '1_Joint_PD_control.py', '1_Joint_PosVel_control.py', '1_Joint_Vel_control.py',
    '1_moveJ_control.py', '3_interpolation_control_nozeroVel.py',
    '3_interpolation_control_zeroVel.py', '3_sin_trajectory_control.py',
    '6_moveL_pos_control.py', '6_moveL_rotate_control.py',
]


class ScriptCatalogTest(unittest.TestCase):
    def setUp(self):
        self.client = backend.app.test_client()

    def test_panel_lists_only_requested_sdk_files_in_order(self):
        data = self.client.get('/api/scripts').get_json()
        self.assertEqual(Path(data['scripts_dir']), SDK_SCRIPTS)
        self.assertEqual(data['scripts_count'], len(EXPECTED))
        self.assertEqual([item['file'] for item in data['scripts']], EXPECTED)

    def test_live_dispatch_uses_original_sdk_paths(self):
        for filename in EXPECTED:
            with self.subTest(filename=filename), patch.multiple(
                backend, demo_mode=False, robot=object(), _script_process=None,
                _script_name=None, script_mode=False, _script_output=deque(),
            ), patch.object(backend.threading, 'Thread') as thread:
                result = self.client.post('/api/scripts/run', json={'script': filename})
                self.assertEqual(result.status_code, 200)
                thread.assert_called_once_with(target=backend._run_script_in_thread,
                                               args=(str(SDK_SCRIPTS / filename),), daemon=True)

    def test_demo_compiles_original_sdk_files_without_running_them(self):
        for filename in EXPECTED:
            with self.subTest(filename=filename), patch.object(run_script, 'exec', create=True) as execute, \
                 patch.object(run_script, 'print', create=True):
                run_script._execute_script(filename)
                code, namespace = execute.call_args.args
                self.assertEqual(code.co_filename, str(SDK_SCRIPTS / filename))
                self.assertEqual(namespace['__file__'], code.co_filename)

    def test_unlisted_examples_cannot_be_launched(self):
        for filename in ('1_Joint_PosVel_control_NEW.py', '0_robot_set_zero.py'):
            with self.subTest(filename=filename):
                result = self.client.post('/api/scripts/run', json={'script': filename})
                self.assertEqual(result.status_code, 403)
                with self.assertRaises(SystemExit), patch.object(run_script, 'exec', create=True):
                    run_script._execute_script(filename)
