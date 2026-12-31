"""SDK examples available in the digital twin, in display order."""
import os


SDK_PATH = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'panthera_python'))
SCRIPTS_DIR = os.path.join(SDK_PATH, 'scripts')
SCRIPT_FILES = (
    '1_Joint_PD_control.py',
    '1_Joint_PosVel_control.py',
    '1_Joint_Vel_control.py',
    '1_moveJ_control.py',
    '3_interpolation_control_nozeroVel.py',
    '3_interpolation_control_zeroVel.py',
    '3_sin_trajectory_control.py',
    '6_moveL_pos_control.py',
    '6_moveL_rotate_control.py',
)


def resolve_script_path(name):
    """Resolve a listed filename or stem directly to its SDK source."""
    if not isinstance(name, str):
        return None, ''
    filename = name if name.endswith('.py') else name + '.py'
    if filename not in SCRIPT_FILES:
        return None, filename
    path = os.path.join(SCRIPTS_DIR, filename)
    if os.path.islink(path):
        return None, filename
    return path, filename


def available_scripts():
    for filename in SCRIPT_FILES:
        path, _ = resolve_script_path(filename)
        if path and os.path.isfile(path):
            yield filename
