#!/usr/bin/env python3
"""
Digital Twin Backend - Flask + WebSocket Server
Connects to Panthera robot and streams real-time data to web interface.

Usage:
    python app.py                                   # Uses default config
    python app.py --config path/to/robot.yaml       # Custom config
    python app.py --demo                            # Demo mode without robot
"""
import sys
import json
from collections import deque
import os
import time
import threading
import logging
import argparse
import atexit
import signal
import tokenize
import xml.etree.ElementTree as ET
import yaml
import numpy as np
import pinocchio as pin
from flask import Flask, jsonify, request, send_from_directory, Response
from flask_socketio import SocketIO, emit
from flask_cors import CORS
from motor_temperatures import MotorTemperatures, sdk_startup_log, enable_temperature_feedback
from script_catalog import SDK_PATH, SCRIPTS_DIR, available_scripts, resolve_script_path

# Disable Flask's request logging
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

# Add Panthera SDK to path
sys.path.insert(0, SDK_PATH)
sys.path.insert(0, SCRIPTS_DIR)

# Default config path shared with the Panthera SDK.  Keeping the backend on
# this canonical config also keeps its URDF/mesh paths out of the duplicate
# digital-twin description directory.
LOCAL_CONFIG_PATH = os.path.join(SDK_PATH, 'robot_param', 'Follower.yaml')

app = Flask(__name__, static_folder='../frontend/dist', static_url_path='')
CORS(app, origins="*")
socketio = SocketIO(app, cors_allowed_origins="*", async_mode='threading')

# ============== GLOBAL SETTINGS ==============
CONTROL_FREQ = 200  # Hz - control loop frequency
BROADCAST_FREQ = 30  # Hz - WebSocket broadcast frequency
END_EFFECTOR_OFFSET = 0.0
ARM_JOINT_COUNT = 6
GRIPPER_JOINT_NAME = "gripper"
GRIPPER_DEFAULT_TARGET = 0.0
# =============================================

# Robot instance
robot = None
robot_config = None
temperature_feedback = None
demo_mode = False
script_mode = False  # True when external script is pushing state
script_state = {
    'positions': [0.0] * 6,
    'velocities': [0.0] * 6,
    'torques': [0.0] * 6,
    'fk': None
}

# Control state
target_positions = [0.0] * 6
target_velocity = 0.6
max_torque = [14.0, 34.0, 34.0, 14.0, 5.0, 5.0]
POSITION_MOVE_VELOCITY = 0.8
POSITION_MOVE_ACCELERATION = 0.8
GRIPPER_MOVE_ACCELERATION = 0.8

# Current state
current_positions = [0.0] * 6
current_velocities = [0.0] * 6
current_torques = [0.0] * 6

# ============== CONTROL MODE SETTINGS ==============
# Modes: 'position', 'gravity_comp', 'gravity_friction', 'impedance'
control_mode = 'position'

# Gravity compensation parameters
gravity_gain = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
joint_offset = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
tau_limit = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 3.7])

# Impedance control parameters (PD + gravity)
# impedance_K = np.array([10.0, 21.0, 21.0, 16.0, 13.0, 1.0])  # Stiffness
# impedance_B = np.array([1.0, 2.0, 2.0, 0.9, 0.8, 0.1])    # Damping
impedance_K = np.array([8.0, 14.0, 14.0, 7.0, 4.0, 2.0])
impedance_B = np.array([0.8, 1.2, 1.2, 0.7, 0.4, 0.2])
impedance_target = np.array([0.0, 0.7, 0.7, -0.1, 0.0, 0.0])  # Target position

# Joint configuration
JOINT_CONFIG = []
URDF_PATH = None

# Thread control
target_lock = threading.Lock()
# SDK state requests and partially assembled motor commands share a transmit buffer.
motor_tx_lock = threading.Lock()
FIRST_HANDOFF_SECONDS = 0.10
HOME_HANDOFF_SECONDS = 0.25
HOME_HANDOFF_TOLERANCE = 0.01  # rad, all six arm joints
HANDOFF_FEEDBACK_TIMEOUT = 0.10
loop_running = False
control_thread = None
broadcast_thread = None
connected_clients = set()
_shutdown_lock = threading.Lock()
_shutdown_complete = False

# Forward kinematics data
current_fk = {
    'position': [0.0, 0.0, 0.0],
    'euler': [0.0, 0.0, 0.0],  # Roll, Pitch, Yaw in degrees
    'rotation': [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
}

# Waypoints for trajectory execution (max 6)
MAX_WAYPOINTS = 6
waypoints = []
trajectory_running = False
trajectory_stop = threading.Event()
trajectory_progress = 0.0
TRAJECTORY_START_BLEND_DURATION = 1.0
WAYPOINT_SETTLE_TIMEOUT = 0.75  # seconds
WAYPOINT_SETTLE_SPEED = 0.08  # rad/s


def rotation_matrix_to_euler(R):
    """Convert rotation matrix to euler angles (ZYX intrinsic order, degrees)

    Uses scipy.spatial.transform.Rotation for robust conversion.
    ZYX intrinsic = Yaw-Pitch-Roll convention.
    Returns: [roll, pitch, yaw] in degrees

    Note: For this robot's coordinate frame:
    - Roll = Y rotation (lateral tilt)
    - Pitch = X rotation (forward/back tilt)
    - Yaw = Z rotation (heading)
    """
    from scipy.spatial.transform import Rotation

    R = np.array(R)
    rot = Rotation.from_matrix(R)
    # ZYX intrinsic returns [Z, Y, X] = [yaw, pitch, roll] order
    zyx_angles = rot.as_euler('ZYX', degrees=True)
    # Swap to match robot's coordinate frame convention
    roll = zyx_angles[1]   # Y rotation
    pitch = zyx_angles[2]  # X rotation
    yaw = zyx_angles[0]    # Z rotation
    return [roll, pitch, yaw]

# Timing stats
timing_stats = {
    "loop_count": 0,
    "avg_cmd_time": 0.0,
    "overruns": 0
}

# External wrench (force/torque estimation)
current_wrench = [0.0] * 6
FT_LAMBDA = 0.05       # DLS damping for force estimation
FT_Fc = np.array([0.10, 0.14, 0.14, 0.12, 0.06, 0.06])
FT_Fv = np.array([0.02, 0.03, 0.03, 0.03, 0.02, 0.02])
FT_VEL_THRESH = 0.02
TOOL_OFFSET = np.array([0.165, 0.0, 0.0])


def compute_external_wrench(robot, joint_angles, joint_velocities, joint_torques, display_data=None):
    """Estimate external Cartesian force/torque from joint torque measurements.
    Returns: [Fx, Fy, Fz, Mx, My, Mz]
    """
    try:
        q = np.asarray(joint_angles)
        dq = np.asarray(joint_velocities)
        tau_measured = np.asarray(joint_torques)

        # Build the full configuration for the six controlled joints.
        q_pin = np.zeros(robot.model.nq)
        for i, name in enumerate(robot.joint_names):
            jid = robot.model.getJointId(name)
            q_pin[robot.model.joints[jid].idx_q] = q[i]

        cols = [robot.model.joints[robot.model.getJointId(n)].idx_v
                for n in robot.joint_names]
        if display_data is None:
            data = robot.data
            G = robot.get_Gravity(q)
        else:
            # Script IK and gravity calculations use the SDK's own scratch data.
            data = display_data
            G = pin.computeGeneralizedGravity(robot.model, data, q_pin)[cols]
        F_friction = robot.get_friction_compensation(dq, FT_Fc, FT_Fv, FT_VEL_THRESH)
        tau_ext = tau_measured - G - F_friction

        pin.computeJointJacobians(robot.model, data, q_pin)
        last_jid = robot.model.getJointId(robot.joint_names[-1])
        J_full = pin.getJointJacobian(
            robot.model, data, last_jid,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED
        )

        # Tool offset adjustment
        T_last = data.oMi[last_jid]
        r_world = T_last.rotation @ TOOL_OFFSET
        skew_r = np.array([[0, -r_world[2], r_world[1]],
                           [r_world[2], 0, -r_world[0]],
                           [-r_world[1], r_world[0], 0]])
        J_tcp = J_full.copy()
        J_tcp[:3, :] -= skew_r @ J_full[3:, :]

        J6 = J_tcp[:, cols]

        # DLS: F = J^T (J J^T + λ²I)^(-1) τ_ext
        JJT = J6 @ J6.T
        F_ext = J6.T @ np.linalg.solve(JJT + FT_LAMBDA**2 * np.eye(6), tau_ext)

        return F_ext.tolist()
    except Exception as e:
        # Silently return zero on any estimation error
        return [0.0] * 6


def precise_sleep(duration):
    """High precision sleep function"""
    if duration <= 0:
        return

    end_time = time.perf_counter() + duration

    # Use sleep for most of the time (leave 1ms margin)
    if duration > 0.001:
        time.sleep(duration - 0.001)

    # Busy wait for final precision
    while time.perf_counter() < end_time:
        pass


def _current_arm_positions():
    if robot is not None and not demo_mode:
        try:
            with motor_tx_lock:
                robot.send_get_motor_state_cmd()
            pos = robot.get_current_pos()
            return (pos.tolist() if hasattr(pos, 'tolist') else list(pos))[:ARM_JOINT_COUNT]
        except Exception:
            pass
    return current_positions.copy()


def _joint_acceleration():
    """Return the acceleration vector expected by the 6.x SDK position API."""
    if robot is not None:
        acceleration = getattr(robot, 'acceleration', None)
        if acceleration is not None:
            values = np.asarray(acceleration, dtype=float)
            if values.shape == (ARM_JOINT_COUNT,):
                return values.tolist()
    config_values = (robot_config or {}).get('robot', {}).get('acceleration')
    if config_values is None:
        config_values = (robot_config or {}).get('robot', {}).get('acceleration_limits')
    if config_values is not None:
        values = np.asarray(config_values, dtype=float)
        if values.shape == (ARM_JOINT_COUNT,):
            return values.tolist()
    # Safe fallback for the simulator and partially populated legacy configs.
    return [2.0] * ARM_JOINT_COUNT


def _waypoint_gripper_available():
    return _gripper_config() is not None and (
        demo_mode or (robot is not None and robot.has_gripper)
    )


def _make_waypoint(data, previous=None):
    """Keep SDK arm vectors six-dimensional, with a separate measured opening."""
    point = dict(previous) if previous is not None else {'index': len(waypoints)}
    positions = data.get('positions', point.get('positions', current_positions))
    if (not isinstance(positions, (list, tuple)) or len(positions) != ARM_JOINT_COUNT or
            not all(isinstance(p, (int, float)) and np.isfinite(p) for p in positions)):
        raise ValueError('Expected six finite arm positions')
    point['positions'] = _clamp_arm_positions(positions)
    duration = data.get('duration', point.get('duration', 1.0))
    if not isinstance(duration, (float, int)) or not np.isfinite(duration) or duration <= 0:
        raise ValueError('Invalid waypoint duration')
    point['duration'] = duration
    if _waypoint_gripper_available() and (previous is None or 'gripper_position' in data):
        opening = (data['gripper_position'] if 'gripper_position' in data
                   else _read_gripper_position(require_feedback=True))
        if not isinstance(opening, (int, float)) or not np.isfinite(opening):
            raise ValueError('Invalid gripper position')
        point['gripper_position'] = _clamp_gripper_position(opening)
    return point


def _trajectory_fraction(t):
    """Integrate a smooth velocity ramp over each outer quarter, cruise in between."""
    if t >= 1.0:
        return 1.0
    if t <= 0.0:
        return 0.0
    u = min(t, 1.0 - t)
    if u < 0.25:
        x = 4.0 * u
        # Integral of 10x^3 - 15x^4 + 6x^5, normalized to unit travel.
        distance = x**4 * (2.5 - 3.0*x + x*x) / 3.0
    else:
        distance = (u - 0.125) * (4.0 / 3.0)
    return distance if t <= 0.5 else 1.0 - distance


def _trajectory_speeds():
    limits = getattr(robot, 'velocity_limits', None)
    if limits is None:
        limits = (robot_config or {}).get('robot', {}).get('velocity_limits')
    if limits is None:
        return [POSITION_MOVE_VELOCITY] * ARM_JOINT_COUNT
    return [min(POSITION_MOVE_VELOCITY, float(limit)) for limit in limits]


def _segment_duration(duration, start, end):
    # The normalized profile peaks at 4/3 in speed and 10 in acceleration.
    speeds = _trajectory_speeds() + [POSITION_MOVE_VELOCITY]
    accelerations = _joint_acceleration() + [GRIPPER_MOVE_ACCELERATION]
    for a, b, v, acc in zip(start, end, speeds, accelerations):
        distance = abs(b - a)
        if not distance:
            continue
        if v <= 0 or acc <= 0 or not np.isfinite(v) or not np.isfinite(acc):
            raise ValueError('Waypoint motion requires positive speed and acceleration')
        duration = max(duration, (4.0 / 3.0) * distance / v, (10.0 * distance / acc) ** 0.5)
    return duration


def _waypoints_for_display():
    points = [wp.copy() for wp in waypoints]
    for start, end in zip(points, points[1:]):
        a, b = start['positions'], end['positions']
        if 'gripper_position' in start and 'gripper_position' in end:
            a = [*a, start['gripper_position']]
            b = [*b, end['gripper_position']]
        start['duration'] = _segment_duration(start['duration'], a, b)
    return points


def _prepare_trajectory_from_current_pose():
    points = waypoints.copy()
    current_start = _clamp_arm_positions(_current_arm_positions())
    with_gripper = _waypoint_gripper_available() and any('gripper_position' in wp for wp in points)
    if with_gripper:
        opening = _read_gripper_position(require_feedback=True)
        current_start.append(opening)

    # Interpolate all axes on one clock. A legacy point holds the last opening.
    waypoint_list = []
    for wp in points:
        pose = wp['positions'].copy()
        if with_gripper:
            opening = wp.get('gripper_position', opening)
            pose.append(opening)
        waypoint_list.append(pose)
    durations = [wp['duration'] for wp in points[:-1]]
    if waypoint_list and max(abs(a - b) for a, b in zip(current_start, waypoint_list[0])) > 0.01:
        waypoint_list.insert(0, current_start)
        durations.insert(0, TRAJECTORY_START_BLEND_DURATION)
    durations = [_segment_duration(d, a, b)
                 for d, a, b in zip(durations, waypoint_list, waypoint_list[1:])]
    return waypoint_list, durations


def _send_trajectory_frame(pos, speeds, acceleration, last_opening):
    arm = _clamp_arm_positions(pos)
    opening = _clamp_gripper_position(pos[ARM_JOINT_COUNT]) if len(pos) > ARM_JOINT_COUNT else None
    if demo_mode:
        sent_at = time.perf_counter()
        target_positions[:] = arm
        if opening is not None:
            _set_gripper_target(opening)
    else:
        with motor_tx_lock:
            sent_at = time.perf_counter()
            if robot.Joint_Pos_Vel(arm, speeds, acceleration) is False:
                raise RuntimeError('Arm trajectory command rejected')
            if opening is not None and (last_opening is None or abs(opening - last_opening) > 1e-10):
                _send_gripper_position_velocity_acceleration(
                    opening, POSITION_MOVE_VELOCITY, GRIPPER_MOVE_ACCELERATION)
                # If feedback drops at Stop, never restore a pre-trajectory opening.
                _set_gripper_target(opening)
    return opening, sent_at


def _wait_before_reversal(previous, point, following):
    """Keep the waypoint commanded until the arm settles before reversing."""
    if demo_mode:
        return True
    tolerance = (robot_config or {}).get('control', {}).get('position_tolerance', 0.01)
    incoming = point[:ARM_JOINT_COUNT] - previous[:ARM_JOINT_COUNT]
    outgoing = following[:ARM_JOINT_COUNT] - point[:ARM_JOINT_COUNT]
    reversing = (incoming * outgoing < 0) & (np.minimum(abs(incoming), abs(outgoing)) > tolerance)
    if not np.any(reversing):
        return True

    counts = [s.num for s in robot.get_current_state()]
    deadline = time.monotonic() + WAYPOINT_SETTLE_TIMEOUT
    settled = 0
    reason = 'no fresh feedback'
    while time.monotonic() < deadline:
        if trajectory_stop.is_set() or not trajectory_running or control_mode != 'trajectory':
            return False
        with motor_tx_lock:
            robot.send_get_motor_state_cmd()
        if trajectory_stop.wait(1.0 / CONTROL_FREQ):
            return False
        states = robot.get_current_state()
        error = _handoff_feedback_error(states, counts)
        if error:
            reason = error
            continue
        counts = [s.num for s in states]
        errors = abs(np.array([s.position for s in states]) - point[:ARM_JOINT_COUNT])
        speed = max(abs(s.velocity) for s in states)
        if max(errors) <= tolerance and speed <= WAYPOINT_SETTLE_SPEED:
            settled += 1
            if settled == 2:
                return True
        else:
            settled = 0
            reason = f'J{errors.argmax()+1} error {max(errors):.4f} rad, peak speed {speed:.3f} rad/s'
    raise RuntimeError(f'Arm did not settle before reversal ({reason})')


def execute_trajectory_thread(waypoint_list, durations, control_rate=100):
    """Replay an immutable snapshot and hand the last pose back to Position."""
    global trajectory_running, trajectory_progress, control_mode

    completed = False
    error = None
    last_opening = None
    with_gripper = len(waypoint_list[0]) > ARM_JOINT_COUNT
    rate = 30 if demo_mode else control_rate
    total_duration = sum(durations)
    elapsed = 0.0
    try:
        # Use the same positive PVA parameters through a change in direction.
        # The sampled position controls direction and the motion's time law.
        speeds, acceleration = _trajectory_speeds(), _joint_acceleration()
        poses = np.asarray(waypoint_list, dtype=float)
        for segment, duration in enumerate(durations):
            start, end = poses[segment:segment + 2]
            delta = end - start
            steps = max(1, int(np.ceil(duration * rate)))
            interval = duration / steps
            for step in range(steps):
                t = step * interval
                pos = start + delta * _trajectory_fraction(step / steps)
                with target_lock:
                    if not trajectory_running or trajectory_stop.is_set() or control_mode != 'trajectory':
                        return False
                    last_opening, sent_at = _send_trajectory_frame(pos, speeds, acceleration, last_opening)
                if step == 0 and segment and not _wait_before_reversal(poses[segment - 1], start, end):
                    return False
                trajectory_progress = (elapsed + t) / total_duration
                socketio.emit('trajectory_progress', {'progress': trajectory_progress})
                # A late cycle extends the segment. Never burst old setpoints to catch up.
                precise_sleep(sent_at + interval - time.perf_counter())
            elapsed += duration

        with target_lock:
            if not trajectory_running or trajectory_stop.is_set() or control_mode != 'trajectory':
                return False
            final = waypoint_list[-1]
            last_opening, _ = _send_trajectory_frame(final, speeds, acceleration, last_opening)
            completed = True
        trajectory_progress = 1.0
        socketio.emit('trajectory_progress', {'progress': 1.0})
    except Exception as exc:
        error = str(exc)
        print(f"Trajectory execution error: {exc}")
    finally:
        # A Stop must never install the unvisited final waypoint as a Position target.
        with target_lock:
            if control_mode == 'trajectory' and trajectory_running:
                hold = waypoint_list[-1] if completed else _current_arm_positions()
                target_positions[:] = _clamp_arm_positions(hold)
                if with_gripper:
                    _set_gripper_target(last_opening if completed else _read_gripper_position())
                control_mode = 'position'
            trajectory_running = False
        socketio.emit('mode_changed', {'mode': control_mode})
        if error is not None:
            socketio.emit('trajectory_error', {'error': error})
        else:
            socketio.emit('trajectory_complete', {'success': completed, 'cancelled': not completed})
    return completed


def _start_trajectory(control_rate):
    global trajectory_running, trajectory_progress, control_mode
    with target_lock:
        if trajectory_running:
            raise ValueError('Trajectory already running')
        if len(waypoints) < 2:
            raise ValueError('Need at least 2 waypoints')
        if robot is None or script_mode or control_mode == 'impedance':
            raise ValueError('Trajectory unavailable in current mode')
        if not isinstance(control_rate, (int, float)) or not np.isfinite(control_rate) or control_rate <= 0:
            raise ValueError('Invalid control rate')
        poses, durations = _prepare_trajectory_from_current_pose()
        trajectory_stop.clear()
        trajectory_running = True
        trajectory_progress = 0.0
        control_mode = 'trajectory'
    socketio.emit('mode_changed', {'mode': 'trajectory'})
    threading.Thread(target=execute_trajectory_thread, args=(poses, durations, control_rate),
                     daemon=True).start()


def load_config(config_path):
    """Load robot configuration from YAML file"""
    global robot_config, JOINT_CONFIG, URDF_PATH

    with open(config_path, 'r', encoding='utf-8') as f:
        robot_config = yaml.safe_load(f)

    config_dir = os.path.dirname(os.path.abspath(config_path))

    # Load URDF path
    urdf_relative = robot_config['urdf']['file_path']
    URDF_PATH = os.path.normpath(os.path.join(config_dir, urdf_relative))

    # Load joint configuration
    joint_names = robot_config.get('kinematics', {}).get('joint_names')
    if joint_names is None:
        # SDK 6.x derives the controlled joints from the URDF instead of YAML.
        model = pin.buildModelFromUrdf(URDF_PATH)
        joint_names = [model.names[i] for i in range(1, model.njoints)
                       if model.joints[i].nq > 0]
    lower_limits = robot_config['robot']['joint_limits']['lower']
    upper_limits = robot_config['robot']['joint_limits']['upper']
    if not (len(joint_names) == len(lower_limits) == len(upper_limits) == ARM_JOINT_COUNT):
        raise ValueError('Expected six URDF joints with matching lower/upper limits')

    JOINT_CONFIG = []
    for i, name in enumerate(joint_names):
        JOINT_CONFIG.append({
            "name": name,
            "index": i,
            "min": lower_limits[i],
            "max": upper_limits[i],
            "kind": "arm"
        })

    gripper_limits = robot_config.get('robot', {}).get('gripper_limits')
    if gripper_limits:
        JOINT_CONFIG.append({
            "name": GRIPPER_JOINT_NAME,
            "index": len(joint_names),
            "min": float(gripper_limits.get('lower', 0.0)),
            "max": float(gripper_limits.get('upper', 1.8)),
            "kind": "gripper"
        })

    print(f"Config loaded: {robot_config['robot']['name']}")
    print(f"URDF: {URDF_PATH}")
    print(f"Joints: {len(JOINT_CONFIG)}")

    return robot_config


def _arm_joint_config():
    return [jc for jc in JOINT_CONFIG if jc.get("kind") != "gripper"]


def _gripper_config():
    for jc in JOINT_CONFIG:
        if jc.get("kind") == "gripper" or jc.get("name") == GRIPPER_JOINT_NAME:
            return jc
    return None


def _gripper_limits_list():
    cfg = _gripper_config()
    if not cfg:
        return None
    return [cfg["min"], cfg["max"]]


def _clamp_gripper_position(position):
    cfg = _gripper_config()
    position = float(position)
    if cfg:
        position = max(cfg["min"], min(cfg["max"], position))
    return position


def _set_gripper_target(position, velocity=0.3):
    global _gripper_target
    position = _clamp_gripper_position(position)
    _gripper_target = position
    return position


def _send_gripper_position_velocity_acceleration(position, velocity, acceleration=GRIPPER_MOVE_ACCELERATION):
    """Send the gripper a native position-velocity-acceleration motor command."""
    if robot is None or demo_mode or not robot.has_gripper:
        return
    motor = robot.Motors[robot.gripper_id - 1]
    motor.pos_vel_acc(float(position), float(velocity), float(acceleration))
    return robot.send()


def _set_startup_gripper_hold(position):
    global _gripper_target
    # Startup limits are validated separately. Preserve the measured pose here,
    # even when it lies outside the narrower interactive position limits.
    _gripper_target = float(position)
    if robot is not None and not demo_mode:
        _send_gripper_position_velocity_acceleration(_gripper_target, 0.6)


def _send_torque_frame(mode, tor, zeros):
    """Stage the gripper first so the SDK sends all MIT targets in one frame."""
    with motor_tx_lock:
        if robot.has_gripper:
            try:
                if mode == 'impedance':
                    robot.gripper_control_MIT(1.0, 0.0, 0.0, 0.65, 0.06, send=False)
                else:
                    robot.gripper_control_MIT(0.0, 0.0, 0.0, 0.0, 0.0, send=False)
            except Exception:
                # A gripper error must not interrupt arm gravity compensation.
                pass
        return robot.pos_vel_tqe_kp_kd(zeros, zeros, tor.tolist(), zeros, zeros)


# Only the broadcast thread touches the filesystem. Bound diagnostic memory
# even when the broadcast loop is stopped or slower than the control loop.
_handoff_logs = deque(maxlen=4)
_handoff_log_path = os.path.join(os.path.dirname(__file__), 'logs', 'handoff.jsonl')


def _write_handoff_log():
    if not _handoff_logs:
        return
    trace = _handoff_logs.popleft()
    try:
        os.makedirs(os.path.dirname(_handoff_log_path), exist_ok=True)
        if os.path.exists(_handoff_log_path) and os.path.getsize(_handoff_log_path) >= 2_000_000:
            os.replace(_handoff_log_path, _handoff_log_path + '.1')
        with open(_handoff_log_path, 'a', encoding='utf-8') as stream:
            stream.write(json.dumps(trace, allow_nan=False) + '\n')
    except (OSError, TypeError, ValueError) as exc:
        print(f'[Handoff] cannot save diagnostic log: {exc}')


class _HandoffTrace:
    """Capture the ramp and another 50 ms without logging on each control tick."""
    def __init__(self, mode, first, now, q, dq, command, states, target, blend_seconds):
        self.mode = mode
        self.first = first
        self.start = self.last = now
        self.gap = 0.
        self.q = q
        self.peak = np.abs(dq)
        self.command = command
        self.measured = np.array([st.torque for st in states])
        self.drive_modes = [getattr(st, 'mode', None) for st in states]
        self.window = max(0.15, blend_seconds + 0.05)
        self.record = {'timestamp': time.time(), 'mode': mode, 'first': first,
                       'blend_ms': round(blend_seconds * 1000),
                       'target_Nm': target.tolist(), 'frames': []}
        self.capture(now, q, dq, command, states)

    def capture(self, now, q, dq, command, states):
        # Each snapshot precedes the command on its row. It is not its response.
        self.record['frames'].append({
            'ms': round((now - self.start) * 1000, 3),
            'num': [int(st.num) for st in states],
            'mode': [getattr(st, 'mode', None) for st in states],
            'fault': [int(st.fault) for st in states],
            'q_rad': q.tolist(), 'dq_rad_s': dq.tolist(),
            'measured_Nm': [float(st.torque) for st in states],
            'cmd_Nm': command.tolist(),
        })

    def finished(self, now, q, dq, command, states):
        self.capture(now, q, dq, command, states)
        self.peak = np.maximum(self.peak, np.abs(dq))
        self.gap = max(self.gap, now - self.last)
        self.last = now
        if now - self.start < self.window:
            return False
        _handoff_logs.append(self.record)
        print(f'[Handoff] Position -> {self.mode} first={self.first} '
              f'blend_ms={self.record["blend_ms"]} '
              f'from_modes={self.drive_modes} hold_Nm={self.measured.round(3).tolist()} '
              f'cmd_Nm={self.command.round(3).tolist()} '
              f'peak_rad_s={self.peak.round(3).tolist()} '
              f'delta_deg={np.degrees(q-self.q).round(3).tolist()} '
              f'max_gap_ms={self.gap*1000:.1f}')
        return True


def _handoff_feedback_error(states, previous_counts):
    """A query is asynchronous. Never assume the next control tick has new data."""
    if len(states) != ARM_JOINT_COUNT or len(previous_counts) != ARM_JOINT_COUNT:
        return 'incomplete arm feedback'
    for i, state in enumerate(states):
        if (state is None or previous_counts[i] is None
                or state.num == previous_counts[i]):
            return f'J{i+1} no new feedback'
        if state.fault:
            return f'J{i+1} fault {state.fault}'
        if not all(np.isfinite(v) and abs(v) < 999
                   for v in (state.position, state.velocity, state.torque)):
            return f'J{i+1} invalid feedback'
    return None


def _initial_torque_anchor(states):
    """A noisy or moving joint must not disable smoothing on the other axes."""
    measured = np.array([st.torque for st in states])
    speed = np.array([st.velocity for st in states])
    stationary = (np.abs(speed) <= FT_VEL_THRESH) & (np.abs(measured) <= tau_limit)
    # Clipping the difference left most of the gravity step in frame one.
    # Anchor only valid, stationary axes. The actual output is always limited.
    return measured, stationary


def _blend_handoff_torque(command, anchor, elapsed, duration):
    t = min(1.0, max(0.0, elapsed / duration))
    weight = t * t * (3 - 2 * t)
    measured, stationary = anchor
    ramp = (1 - weight) * measured + weight * command
    return np.clip(np.where(stationary, ramp, command), -tau_limit, tau_limit)


def _measured_gripper_position():
    """Return raw live feedback, never a saved target or a clamped endpoint."""
    try:
        state = robot.get_current_state_gripper()
        position = float(state.position)
    except Exception as exc:
        raise ValueError('Gripper feedback unavailable') from exc
    if (not getattr(state, 'available', True) or getattr(state, 'fault', 0)
            or not np.isfinite(position) or abs(position) > 100):
        raise ValueError('Invalid gripper feedback')
    return position


def _read_gripper_position(require_feedback=False):
    """Read measured gripper position without overwriting its commanded target."""
    if robot is not None and not demo_mode:
        try:
            return _clamp_gripper_position(_measured_gripper_position())
        except ValueError:
            if require_feedback:
                raise
    return _gripper_target


def _is_gripper_index(joint_index):
    cfg = _gripper_config()
    return cfg is not None and joint_index == cfg["index"]


def _read_gripper_telemetry():
    if demo_mode:
        return {'position': _gripper_target, 'velocity': 0.0, 'torque': 0.0}
    if robot is not None:
        try:
            state = robot.get_current_state_gripper()
            if getattr(state, 'available', True) and not getattr(state, 'fault', 0):
                values = {}
                for name in ('position', 'velocity', 'torque'):
                    value = float(getattr(state, name, float('nan')))
                    values[name] = value if np.isfinite(value) else None
                if values['position'] is not None and abs(values['position']) <= 100:
                    return values
        except Exception:
            pass
    return {'position': None, 'velocity': None, 'torque': None}


def _clamp_arm_positions(positions):
    arm_config = _arm_joint_config()
    next_positions = list(positions[:len(target_positions)])
    for i, pos in enumerate(next_positions):
        if i < len(arm_config):
            jc = arm_config[i]
            next_positions[i] = max(jc["min"], min(jc["max"], pos))
    return next_positions


def _merge_arm_joint_positions(updates):
    """Merge selected edits into existing targets while target_lock is held."""
    next_positions = target_positions.copy()
    for index, position in updates.items():
        joint_index = int(index)
        if not 0 <= joint_index < len(next_positions):
            raise ValueError(f"Invalid arm joint index: {index}")
        position = float(position)
        if not np.isfinite(position):
            raise ValueError(f"Invalid joint position: {position}")
        next_positions[joint_index] = position
    return _clamp_arm_positions(next_positions)


def _start_position_move(positions, gripper_target=None):
    """Set targets; the SDK handles joint acceleration and deceleration."""
    global target_velocity

    target_positions[:] = _clamp_arm_positions(positions)
    target_velocity = POSITION_MOVE_VELOCITY
    if gripper_target is not None:
        _set_gripper_target(gripper_target, velocity=POSITION_MOVE_VELOCITY)


def _start_position_reset():
    _start_position_move([0.0] * len(target_positions), gripper_target=0.0)


def _hold_current_position_target():
    global target_positions

    hold_positions = _clamp_arm_positions(_current_arm_positions())
    target_positions[:] = hold_positions


def _set_control_mode(mode):
    global control_mode, impedance_target

    previous_mode = control_mode
    if previous_mode == 'trajectory':
        trajectory_stop.set()
        # A direct mode switch may preempt the worker's normal handoff.
        target_positions[:] = _clamp_arm_positions(_current_arm_positions())
        if _waypoint_gripper_available():
            _set_gripper_target(_read_gripper_position())

    if mode == 'position':
        if previous_mode in ['gravity_comp', 'gravity_friction', 'impedance']:
            # MIT can move the gripper independently of its last Position target.
            # Validate before changing either target so a failed switch is atomic.
            if robot is not None and not demo_mode and robot.has_gripper:
                opening = _measured_gripper_position()
                if opening != _clamp_gripper_position(opening):
                    raise ValueError(f'Gripper at {opening:.4f} rad is outside Position limits')
                _set_gripper_target(opening)
            # This function is normally called while target_lock is held;
            # use the cached state directly to avoid re-entering the lock.
            target_positions[:] = list(current_positions)
        control_mode = mode
        return

    control_mode = mode

    if mode == 'impedance':
        impedance_target = np.array(current_positions)


def _read_startup_pose():
    """Wait for valid feedback before setting any startup position target."""
    last_error = None
    for _ in range(20):
        robot.send_get_motor_state_cmd()
        time.sleep(0.05)
        try:
            states = robot.get_current_state()
            if len(states) != ARM_JOINT_COUNT or any(
                state is None or state.fw_version.data32 == 0 for state in states
            ):
                raise ValueError('Arm joint feedback is unavailable')
            positions = np.asarray([state.position for state in states], dtype=float)
            if positions.shape != (ARM_JOINT_COUNT,) or not np.all(np.isfinite(positions)):
                raise ValueError('Invalid arm joint positions')
            if np.any(np.abs(positions) > 100):
                raise ValueError('Uninitialized arm joint positions')
            arm_config = _arm_joint_config()
            startup_limits = (robot_config or {}).get('robot', {}).get(
                'startup_joint_limits', {}
            )
            startup_lower = startup_limits.get(
                'lower', [joint['min'] for joint in arm_config]
            )
            startup_upper = startup_limits.get(
                'upper', [joint['max'] for joint in arm_config]
            )
            if len(startup_lower) != ARM_JOINT_COUNT or len(startup_upper) != ARM_JOINT_COUNT:
                raise ValueError('Startup joint limits must contain six lower and upper values')
            for index, (position, config, lower, upper) in enumerate(
                zip(positions, arm_config, startup_lower, startup_upper), start=1
            ):
                if not float(lower) <= position <= float(upper):
                    raise ValueError(
                        f"Joint {index} ({config['name']}) startup position "
                        f"{position:.4f} rad is outside startup limits "
                        f"[{float(lower):.4f}, {float(upper):.4f}] rad"
                    )
            gripper_position = None
            if robot.has_gripper:
                gripper_position = float(robot.get_current_state_gripper().position)
                config = _gripper_config()
                if not np.isfinite(gripper_position) or abs(gripper_position) > 100:
                    raise ValueError('Invalid gripper position')
                startup_gripper_limits = (robot_config or {}).get('robot', {}).get(
                    'startup_gripper_limits', {}
                )
                lower = float(startup_gripper_limits.get(
                    'lower', config['min'] if config else 0.0
                ))
                upper = float(startup_gripper_limits.get(
                    'upper', config['max'] if config else 1.8
                ))
                if not lower <= gripper_position <= upper:
                    raise ValueError(
                        f'Startup gripper position {gripper_position:.4f} is outside '
                        f'startup limits [{lower:.4f}, {upper:.4f}]'
                    )
            return positions.tolist(), gripper_position
        except (AttributeError, TypeError, ValueError) as exc:
            last_error = exc
    raise RuntimeError(f'Cannot hold startup pose: {last_error}')


def init_robot(config_path):
    """Initialize robot connection"""
    global robot, demo_mode, temperature_feedback
    temperature_feedback = None

    try:
        if demo_mode:
            # In demo mode, use PantheraSim for FK kinematics (no hardware needed)
            print("Running in DEMO mode (no motor control)")
            try:
                from panthera_sim import PantheraSim
                robot = PantheraSim(config_path)
                print(f"Kinematics initialized for {robot.motor_count} joints (FK available)")
            except Exception as e:
                print(f"Could not initialize kinematics: {e}")
                print("FK will not be available in demo mode")
                robot = None
            return True

        from scripts.Panthera_lib.Panthera import Panthera
        with sdk_startup_log() as startup_log:
            robot = Panthera(config_path)
        print(f"Robot initialized with {robot.motor_count} motors")
        if enable_temperature_feedback(robot, startup_log):
            temperature_feedback = MotorTemperatures(ARM_JOINT_COUNT)
            temperature_feedback.update(robot)
        else:
            print("MOS temperatures unavailable. SDK and all communication boards require v6.1.0 or later.")

        pos_list, gripper_position = _read_startup_pose()
        global target_positions, current_positions, control_mode
        target_positions = pos_list.copy()
        current_positions = pos_list.copy()
        control_mode = 'position'
        if gripper_position is not None:
            _set_startup_gripper_hold(gripper_position)
        print(f'Holding startup joint positions: {pos_list}')

        return True
    except Exception as e:
        print(f"Failed to initialize robot: {e}")
        return False


def _send_arm_position(targets, velocity):
    with motor_tx_lock:
        accepted = robot.Joint_Pos_Vel(targets, [velocity] * len(targets),
                                       [POSITION_MOVE_ACCELERATION] * len(targets), iswait=False)
        if accepted is False:
            raise RuntimeError('Arm Position command rejected')


def _send_position_targets(last_arm, last_gripper):
    """Send changed targets once. Caller holds target_lock."""
    targets = _clamp_arm_positions(target_positions)
    arm_key = (tuple(targets), float(target_velocity))
    if arm_key != last_arm:
        _send_arm_position(targets, target_velocity)
        last_arm = arm_key
    gripper_key = (float(_gripper_target), float(target_velocity))
    if (robot.has_gripper and gripper_key != last_gripper and
            _clamp_gripper_position(_gripper_target) == _gripper_target):
        with motor_tx_lock:
            if _send_gripper_position_velocity_acceleration(
                    _gripper_target, target_velocity, GRIPPER_MOVE_ACCELERATION) is False:
                raise RuntimeError('Gripper Position command rejected')
        last_gripper = gripper_key
    return last_arm, last_gripper


def control_loop():
    """Main control loop - sends commands to robot based on control mode"""
    global current_positions, current_velocities, current_torques, timing_stats
    global control_mode, impedance_target, _script_hold_commands

    dt = 1.0 / CONTROL_FREQ
    last_position_command = None
    last_gripper_command = None

    zeros = [0.0] * ARM_JOINT_COUNT
    first_handoff = True
    pending_counts = None
    pending_mode = None
    blend_mode = None
    trace = None

    while loop_running:
        loop_start = time.time()

        try:
            if script_mode:
                # Never reuse a pre-script holding torque.
                pending_counts = blend_mode = trace = None
                first_handoff = False
            elif not demo_mode and robot is not None:
                with target_lock:
                    mode = control_mode
                    if _script_hold_commands is not None:
                        last_position_command, last_gripper_command = _script_hold_commands
                        _script_hold_commands = None
                        pending_counts = blend_mode = trace = None
                        first_handoff = True
                    imp_target = impedance_target.copy()

                # Process keyboard input (nudges targets)
                if mode != 'trajectory':
                    _process_keyboard()

                t1 = time.time()

                if trace is not None and mode != trace.mode:
                    trace = None
                if mode != blend_mode:
                    blend_mode = None
                if mode == 'position':
                    pending_counts = None
                    with target_lock:
                        # A script can acquire or release the drives during this tick.
                        if control_mode == 'position' and not script_mode and _script_hold_commands is None:
                            last_position_command, last_gripper_command = _send_position_targets(
                                last_position_command, last_gripper_command)

                elif mode in ('gravity_comp', 'gravity_friction', 'impedance'):
                    # The drive keeps its Position target while waiting. Do not
                    # restart its motion profile if the switch is cancelled.
                    entering = last_position_command is not None
                    # At home, Position can hold with almost no torque even when
                    # gravity compensation requests >4 Nm. Check the last command
                    # actually sent, so Reset, Home and manual zero behave alike.
                    home_target = entering and all(abs(x) <= HOME_HANDOFF_TOLERANCE
                                                   for x in last_position_command[0])
                    needs_feedback = first_handoff or home_target
                    preparing = needs_feedback and (pending_counts is None or pending_mode != mode)
                    if preparing:
                        pending_mode = mode
                        pending_target = imp_target
                        pending_counts = [getattr(st, 'num', None) for st in robot.get_current_state()]
                        deadline = time.monotonic() + HANDOFF_FEEDBACK_TIMEOUT
                    with motor_tx_lock:
                        robot.send_get_motor_state_cmd()

                    states = robot.get_current_state()
                    now = time.monotonic()
                    waiting = preparing
                    at_home = False
                    if needs_feedback:
                        error = _handoff_feedback_error(states, pending_counts)
                        if not error and home_target:
                            at_home = all(abs(st.position) <= HOME_HANDOFF_TOLERANCE for st in states)
                            if at_home and any(abs(st.velocity) > FT_VEL_THRESH or
                                               abs(st.torque) > limit
                                               for st, limit in zip(states, tau_limit)):
                                # Avoid bypassing the ramp on an unsettled axis.
                                error = 'home feedback not settled'
                                pending_counts = [st.num for st in states]
                        waiting = waiting or bool(error)
                        if now >= deadline:
                            waiting = True
                            pending_counts = None
                            with target_lock:
                                cancelled = control_mode == mode
                                if cancelled:
                                    control_mode = 'position'
                            if cancelled:
                                print(f'[Handoff] kept Position: {error or "feedback timeout"}')
                                socketio.emit('mode_changed', {'mode': 'position'})

                    if not waiting:
                        # Use one SDK snapshot for gravity, damping and holding torque.
                        q = np.array([st.position for st in states])
                        dq = np.array([st.velocity for st in states])
                        if needs_feedback and mode == 'impedance':
                            with target_lock:
                                if control_mode == mode and np.array_equal(impedance_target, pending_target):
                                    impedance_target = imp_target = q.copy()
                        tor = robot.get_Gravity(q + joint_offset) * gravity_gain
                        if mode == 'gravity_friction':
                            tor += robot.get_friction_compensation(dq, FT_Fc, FT_Fv, FT_VEL_THRESH)
                        elif mode == 'impedance':
                            tor += impedance_K * (imp_target - q) - impedance_B * dq
                        tor = np.clip(tor, -tau_limit, tau_limit)
                        if not np.all(np.isfinite(tor)):
                            raise ValueError('Invalid torque command')
                        target_torque = tor
                        if needs_feedback:
                            anchor = _initial_torque_anchor(states)
                            blend_seconds = HOME_HANDOFF_SECONDS if at_home else FIRST_HANDOFF_SECONDS
                            blend_start = now
                            blend_mode = mode
                        if blend_mode is not None:
                            elapsed = now - blend_start
                            tor = _blend_handoff_torque(tor, anchor, elapsed, blend_seconds)
                            if elapsed >= blend_seconds:
                                blend_mode = None
                        with target_lock:
                            sent = (control_mode == mode and not script_mode and loop_running
                                    and _send_torque_frame(mode, tor, zeros) is not False)
                        if sent:
                            last_position_command = last_gripper_command = None
                            pending_counts = None
                            if entering or first_handoff:
                                trace = _HandoffTrace(mode, first_handoff, now, q, dq, tor, states,
                                                      target_torque, blend_seconds if needs_feedback else 0.)
                                first_handoff = False
                            elif trace is not None and trace.finished(now, q, dq, tor, states):
                                trace = None

                elif mode == 'trajectory':
                    first_handoff = False
                    pending_counts = None
                    last_position_command = None
                    last_gripper_command = None
                    # Trajectory mode - control handled by execute_trajectory_thread
                    # Just skip, don't send any commands
                    pass

                cmd_time = (time.time() - t1) * 1000

                timing_stats["loop_count"] += 1
                timing_stats["avg_cmd_time"] = (
                    timing_stats["avg_cmd_time"] * 0.95 + cmd_time * 0.05
                )
        except Exception as e:
            print(f"Control loop error: {e}")

        elapsed = time.time() - loop_start
        if elapsed > dt:
            timing_stats["overruns"] += 1

        sleep_time = dt - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


def _read_display_frame():
    """Sample the cached SDK replies before requesting the next asynchronous update."""
    states = robot.get_current_state()
    if len(states) != ARM_JOINT_COUNT:
        raise ValueError('Incomplete joint feedback')
    positions = [float(st.position) for st in states]
    velocities = [float(st.velocity) for st in states]
    torques = [float(st.torque) for st in states]
    gripper = _read_gripper_telemetry()
    return positions, velocities, torques, gripper


def _script_display_fk(data, positions):
    """Use separate Pinocchio scratch data while the SDK runs moveL/IK."""
    model = robot.model
    q = np.zeros(model.nq)
    for name, angle in zip(robot.joint_names, positions):
        q[model.joints[model.getJointId(name)].idx_q] = angle
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    frame = data.oMf[robot.end_effector_frame_id]
    return {'position': frame.translation.copy(), 'rotation': frame.rotation.copy()}


def state_broadcast_loop():
    """Broadcast robot state to connected clients"""
    global current_positions, current_velocities, current_torques, current_fk

    dt = 1.0 / BROADCAST_FREQ
    script_fk_data = None

    while loop_running:
        loop_start = time.time()

        try:
            live = not demo_mode and robot is not None
            if live:
                # Even during a script sleep the drives may still be moving. The
                # torque loop polls independently only when it owns the drives.
                try:
                    frame = _read_display_frame()
                    sample_time = time.time()
                finally:
                    if script_mode or control_mode in ('position', 'trajectory'):
                        with motor_tx_lock:
                            if loop_running:
                                robot.send_get_motor_state_cmd()

                current_positions, current_velocities, current_torques, gripper_telemetry = frame
                try:
                    if script_mode:
                        if script_fk_data is None:
                            script_fk_data = robot.model.createData()
                        fk = _script_display_fk(script_fk_data, current_positions)
                    else:
                        fk = robot.forward_kinematics(np.asarray(current_positions))
                    if fk:
                        current_fk['position'] = fk['position'].tolist() if hasattr(fk['position'], 'tolist') else list(fk['position'])
                        rotation = fk['rotation']
                        current_fk['rotation'] = rotation.tolist() if hasattr(rotation, 'tolist') else [list(row) for row in rotation]
                        current_fk['euler'] = rotation_matrix_to_euler(rotation)
                except Exception as fk_error:
                    pass  # FK calculation failed, keep previous values

            else:
                # Demo mode: smoothly interpolate to target
                with target_lock:
                    if not script_mode:
                        for i, target in enumerate(target_positions):
                            current_positions[i] += (target - current_positions[i]) * 0.1

                # Demo mode FK: use robot if available, otherwise skip
                if robot is not None:
                    try:
                        fk = robot.forward_kinematics(np.array(current_positions))
                        if fk:
                            current_fk['position'] = fk['position'].tolist() if hasattr(fk['position'], 'tolist') else list(fk['position'])
                            rotation = fk['rotation']
                            current_fk['rotation'] = rotation.tolist() if hasattr(rotation, 'tolist') else [list(row) for row in rotation]
                            current_fk['euler'] = rotation_matrix_to_euler(rotation)
                    except Exception:
                        pass

            if live:
                try:
                    wrench = compute_external_wrench(
                        robot, current_positions, current_velocities, current_torques,
                        script_fk_data if script_mode else None
                    )
                    current_wrench[:] = wrench
                except Exception:
                    pass

            if temperature_feedback is not None:
                temperature_feedback.update(robot)

            # Broadcast to all connected clients
            if connected_clients:
                with target_lock:
                    mode = control_mode
                    running_script = script_mode
                    imp_target = impedance_target.tolist()
                    if not live:
                        gripper_telemetry = _read_gripper_telemetry()
                        sample_time = time.time()
                    opening = gripper_telemetry['position']
                    gripper_position = _clamp_gripper_position(opening) if opening is not None else None

                socketio.emit('robot_state', {
                    'positions': current_positions,
                    'velocities': current_velocities,
                    'torques': current_torques,
                    'temperatures': _motor_temperatures(),
                    'target_positions': target_positions,
                    'gripper_position': gripper_position,
                    'gripper_telemetry': gripper_telemetry,
                    'control_mode': mode,
                    'script_running': running_script,
                    'impedance_target': imp_target,
                    'forward_kinematics': current_fk,
                    'ee_position': current_fk['position'],
                    'ee_euler': current_fk['euler'],
                    'external_wrench': current_wrench,
                    'timestamp': sample_time
                })

        except Exception as e:
            print(f"Broadcast loop error: {e}")

        _write_handoff_log()
        elapsed = time.time() - loop_start
        sleep_time = dt - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


def start_loops():
    """Start control and broadcast loops"""
    global loop_running, control_thread, broadcast_thread
    loop_running = True

    # Control loop (high frequency)
    control_thread = threading.Thread(target=control_loop, daemon=True,
                                      name='panthera-control-loop')
    control_thread.start()

    # Broadcast loop (medium frequency)
    broadcast_thread = threading.Thread(target=state_broadcast_loop, daemon=True,
                                        name='panthera-broadcast-loop')
    broadcast_thread.start()

    print(f"Control loop started at {CONTROL_FREQ} Hz")
    print(f"Broadcast loop started at {BROADCAST_FREQ} Hz")


# ============== Static Files ==============
ARM_DESCRIPTION_PATH = os.path.join(os.path.dirname(__file__), '..', 'arm_description')
PANTHERA_HT_PATH = os.path.join(SDK_PATH, 'Panthera-HT_description_V1.1.0')


@app.route('/arm_description/<path:filename>')
def serve_arm_description(filename):
    """Serve files from arm_description folder"""
    return send_from_directory(ARM_DESCRIPTION_PATH, filename)


@app.route('/Panthera-HT_description_V1.1.0/<path:filename>')
def serve_panthera_ht(filename):
    """Serve the selected V1.1.0 robot description and meshes."""
    return send_from_directory(PANTHERA_HT_PATH, filename)


# ============== REST API Routes ==============

@app.route('/')
def index():
    """Serve frontend"""
    return send_from_directory(app.static_folder, 'index.html')


@app.route('/api/config')
def get_config():
    """Get robot configuration for frontend"""
    return jsonify({
        "robot_name": robot_config['robot']['name'] if robot_config else "Unknown",
        "joints": JOINT_CONFIG,
        "urdf_path": URDF_PATH,
        "demo_mode": demo_mode,
        "control_freq": CONTROL_FREQ,
        "connected": robot is not None or demo_mode,
        "control_mode": control_mode,
        "end_effector_link": robot_config.get('urdf', {}).get('end_effector_link') if robot_config else None,
        "end_effector_offset": END_EFFECTOR_OFFSET,
        "gripper_limits": _gripper_limits_list(),
        "impedance_kp": impedance_K.tolist(),
    })


@app.route('/api/arm_description_files')
def get_arm_description_files():
    """Publish only the configured follower URDF and its referenced meshes."""
    try:
        urdf_path = os.path.abspath(URDF_PATH or os.path.join(
            PANTHERA_HT_PATH, 'urdf', 'Panthera-HT_description_V1.1.0_follower.urdf'))
        package_root = os.path.dirname(os.path.dirname(urdf_path))
        package_name = os.path.basename(package_root)
        if package_name != 'Panthera-HT_description_V1.1.0':
            raise ValueError('This frontend requires the V1.1.0 robot package')
        relative_paths = [os.path.relpath(urdf_path, package_root).replace('\\', '/')]
        for mesh in ET.parse(urdf_path).getroot().findall('.//mesh'):
            prefix = f'package://{package_name}/'
            filename = mesh.get('filename', '')
            if not filename.startswith(prefix):
                raise ValueError(f'Unexpected mesh package: {filename}')
            relative = filename[len(prefix):]
            if not os.path.isfile(os.path.join(package_root, relative)):
                raise FileNotFoundError(relative)
            relative_paths.append(relative)
        files = {f'{package_name}/{path}': f'/{package_name}/{path}'
                 for path in relative_paths}
        return jsonify(success=True, files=files, base_url=f'/{package_name}')
    except Exception as e:
        return jsonify(success=False, error=str(e)), 500



def _motor_temperatures():
    if temperature_feedback is None:
        return [None] * (ARM_JOINT_COUNT + 1)
    return temperature_feedback.values


@app.route('/api/status')
def get_status():
    """Get current robot status (REST fallback)"""
    return jsonify({
        "connected": robot is not None or demo_mode,
        "demo_mode": demo_mode,
        "script_mode": script_mode,
        "script_running": _script_is_running(),
        "current_script": _script_name,
        "positions": current_positions,
        "velocities": current_velocities,
        "torques": current_torques,
        "temperatures": _motor_temperatures(),
        "target_positions": target_positions,
        "target_velocity": target_velocity,
        "gripper_position": _read_gripper_position()
    })


@app.route('/api/move_joint', methods=['POST'])
def move_joint():
    """Move a single joint"""
    global target_positions

    data = request.json
    joint_index = data.get('joint')
    position = data.get('position')

    if joint_index is not None and position is not None:
        joint_index = int(joint_index)
        if _is_gripper_index(joint_index):
            _set_gripper_target(position)
            return jsonify({"success": True})

        # Clamp to joint limits
        arm_config = _arm_joint_config()
        if arm_config and joint_index < len(arm_config):
            jc = arm_config[joint_index]
            position = max(jc['min'], min(jc['max'], position))

        if joint_index < len(target_positions):
            with target_lock:
                target_positions[joint_index] = position

    return jsonify({"success": True})


@app.route('/api/move', methods=['POST'])
def move_all():
    """Move all joints"""
    global target_positions, target_velocity

    data = request.json
    gripper_velocity = data.get('velocity', 0.3)

    with target_lock:
        if 'positions' in data:
            positions = list(data['positions'])
            target_positions[:] = _clamp_arm_positions(positions)
            gripper_cfg = _gripper_config()
            if gripper_cfg and len(positions) > gripper_cfg["index"]:
                _set_gripper_target(positions[gripper_cfg["index"]], velocity=gripper_velocity)

        if 'joint_positions' in data:
            target_positions[:] = _merge_arm_joint_positions(data['joint_positions'])

        if 'gripper' in data:
            _set_gripper_target(data['gripper'], velocity=gripper_velocity)

        if 'velocity' in data:
            target_velocity = data['velocity']

    return jsonify({"success": True})


@app.route('/api/home', methods=['POST'])
def go_home():
    """Move to home position"""
    with target_lock:
        _start_position_reset()

    return jsonify({"success": True})


@app.route('/api/stop', methods=['POST'])
def stop():
    """Stop at current position"""
    global target_positions

    with target_lock:
        target_positions[:] = current_positions.copy()

    return jsonify({"success": True})


# ── Script execution state ─────────────────────────────────────────
import subprocess as _subprocess
import contextlib
import io
_script_process = None
_script_name = None
_script_stop_event = threading.Event()
_script_hold_commands = None  # Position commands already sent by Stop
_script_hold_error = None
_backend_config_path = None  # set at startup
_script_output_lock = threading.Lock()
_SCRIPT_OUTPUT_LIMIT = 1000
_script_output = deque(maxlen=_SCRIPT_OUTPUT_LIMIT)


def shutdown_backend(reason='shutdown'):
    """Stop background work and leave every motor in brake/damping mode.

    Brake commands must follow the command loops and script runner so a final
    position command cannot overwrite them. Do not use set_stop(), which can
    disable motor output instead of retaining damping.
    """
    global loop_running, trajectory_running, script_mode
    global _script_process, _script_name
    global control_thread, broadcast_thread, _shutdown_complete

    with _shutdown_lock:
        if _shutdown_complete:
            return
        _shutdown_complete = True

        print(f"\nShutting down backend ({reason})...")
        loop_running = False
        trajectory_running = False
        script_mode = False
        _script_stop_event.set()

        running_script = _script_process
        _script_process = None
        _script_name = None

    # Stop a demo subprocess or request an in-process script thread to exit.
    if isinstance(running_script, _subprocess.Popen):
        if running_script.poll() is None:
            try:
                running_script.terminate()
                running_script.wait(timeout=2.0)
            except Exception:
                try:
                    running_script.kill()
                    running_script.wait(timeout=1.0)
                except Exception:
                    pass
    elif isinstance(running_script, threading.Thread):
        if running_script.is_alive() and running_script is not threading.current_thread():
            running_script.join(timeout=2.0)

    # Let the command loops finish their current iteration before braking.
    for worker in (control_thread, broadcast_thread):
        if worker is not None and worker.is_alive() and worker is not threading.current_thread():
            worker.join(timeout=1.0)

    current_robot = robot
    if current_robot is not None and not demo_mode:
        try:
            motors = current_robot.get_motors()
            if not motors:
                raise RuntimeError('Robot SDK returned no motors')
            for motor in motors:
                motor.brake()
            current_robot.motor_send_cmd()
            # Allow the final command to reach the controller before process exit.
            time.sleep(0.05)
            print("Robot motors switched to brake/damping mode.")
        except Exception as exc:
            print(f"WARNING: failed to brake robot motors: {exc}", file=sys.stderr)


def _handle_shutdown_signal(signum, _frame):
    signal_name = signal.Signals(signum).name
    shutdown_backend(signal_name)
    if signum == signal.SIGINT:
        raise KeyboardInterrupt
    raise SystemExit(128 + signum)


def _install_shutdown_handlers():
    signal.signal(signal.SIGINT, _handle_shutdown_signal)
    signal.signal(signal.SIGTERM, _handle_shutdown_signal)


atexit.register(shutdown_backend)


def _append_script_output(text):
    if text is None:
        return
    text = str(text)
    if not text:
        return
    with _script_output_lock:
        _script_output.extend(text.splitlines())


def _clear_script_output():
    with _script_output_lock:
        _script_output.clear()


def _get_script_output():
    with _script_output_lock:
        return list(_script_output)


def _script_is_running():
    # Keep Stop available to retry a failed hold without resuming old commands.
    return _script_process is not None or _script_hold_error is not None


def _discover_scripts():
    scripts = []
    for filename in available_scripts():
        name = filename[:-3]
        label = name.replace('_', ' ')
        scripts.append({
            'name': name,
            'file': filename,
            'label': label,
        })

    return scripts


@app.route('/api/scripts', methods=['GET'])
def list_scripts():
    """List available Python scripts from the SDK scripts directory."""
    is_running = _script_is_running()
    scripts = _discover_scripts()
    return jsonify({
        'scripts': scripts,
        'scripts_count': len(scripts),
        'hold_error': _script_hold_error,
        'scripts_dir': os.path.abspath(SCRIPTS_DIR),
        'running': is_running,
        'current_script': _script_name
    })


@app.route('/api/scripts/output', methods=['GET'])
def get_script_output():
    """Get captured output from the current or last script run."""
    return jsonify({
        'success': True,
        'running': _script_is_running(),
        'current_script': _script_name,
        'output': _get_script_output()
    })


@app.route('/api/scripts/log', methods=['GET'])
def get_script_log():
    """Read temporary script output from memory; nothing is saved to disk."""
    lines = _get_script_output()
    return Response('\n'.join(lines), mimetype='text/plain; charset=utf-8')


@app.route('/api/scripts/run', methods=['POST'])
def run_script():
    """Launch a script.  Demo→subprocess(PantheraSim).  Real→in-process thread."""
    data = request.json or {}
    script_name = data.get('script', '')

    if not script_name:
        return jsonify({'success': False, 'error': 'No script specified'}), 400

    script_path, script_name = resolve_script_path(script_name)
    if not script_path:
        return jsonify({'success': False, 'error': f'Invalid script path: {script_name}'}), 403
    if not os.path.isfile(script_path):
        return jsonify({'success': False, 'error': f'Script not found: {script_name}'}), 404
    if robot is None and not demo_mode:
        return jsonify({'success': False, 'error': 'Robot is not connected'}), 409

    with _shutdown_lock, target_lock:
        if _script_is_running() or trajectory_running or _shutdown_complete:
            return jsonify({'success': False, 'error': 'Robot is busy'}), 409
        _script_stop_event.clear()
        _clear_script_output()
        _append_script_output(f"[ScriptRunner] Starting {script_name}")
        return _launch_script(script_path, script_name)


def _launch_script(script_path, script_name):
    """Publish the worker before starting it, while target_lock is held."""
    global _script_process, _script_name, script_mode, _script_hold_commands
    _script_hold_commands = None
    # ── Demo / simulation mode: subprocess with PantheraSim ──────────
    if demo_mode or robot is None:
        runner = os.path.join(os.path.dirname(__file__), 'run_script.py')
        cmd = [sys.executable, runner, '--demo', '--config',
               _backend_config_path or LOCAL_CONFIG_PATH, script_name]
        try:
            _script_process = _subprocess.Popen(
                cmd,
                cwd=os.path.dirname(__file__),
                stdout=_subprocess.PIPE,
                stderr=_subprocess.STDOUT,
                text=True,
                encoding='utf-8',
                errors='replace',
                env={**os.environ, 'PYTHONIOENCODING': 'utf-8', 'PYTHONUNBUFFERED': '1'},
                bufsize=1,
            )
            _script_name = script_name
            script_mode = True
            threading.Thread(target=_watch_script_process, args=(_script_process,), daemon=True).start()
            return jsonify({'success': True, 'script': script_name, 'pid': _script_process.pid})
        except Exception as e:
            return jsonify({'success': False, 'error': str(e)}), 500

    # ── Real robot mode: run in-process thread to avoid serial-port
    #     conflicts with the backend's existing Panthera instance ─────
    try:
        _script_name = script_name
        script_mode = True
        thr = threading.Thread(
            target=_run_script_in_thread,
            args=(script_path,),
            daemon=True,
        )
        _script_process = thr
        thr.start()
        return jsonify({'success': True, 'script': script_name, 'thread': True})
    except Exception as e:
        script_mode = False
        _script_process = _script_name = None
        return jsonify({'success': False, 'error': str(e)}), 500


def _watch_script_process(process):
    """Capture temporary output and clear running state when a subprocess exits."""
    return_code = None
    try:
        for line in process.stdout:
            _append_script_output(line)
        return_code = process.wait()
        _append_script_output(f"[ScriptRunner] Script exited with code {return_code}")
    except Exception as e:
        _append_script_output(f"[ScriptRunner] Process watcher error: {e}")
    finally:
        if process.stdout:
            process.stdout.close()
        _finish_script_worker(process, return_code == 0)


class _ScriptOutputCapture(io.TextIOBase):
    def __init__(self, stream):
        super().__init__()
        self.stream = stream
        self._buffer = ''

    def writable(self):
        return True

    def write(self, text):
        if not text:
            return 0
        self.stream.write(text)
        self.stream.flush()
        self._buffer += text
        while '\n' in self._buffer:
            line, self._buffer = self._buffer.split('\n', 1)
            _append_script_output(line)
        return len(text)

    def flush(self):
        self.stream.flush()
        if self._buffer:
            _append_script_output(self._buffer)
            self._buffer = ''


class _ScriptStop(Exception):
    """Raised inside a script thread to abort execution."""
    pass


def _finish_script_worker(worker, completed):
    """Hand off only once, after the script's own cleanup commands."""
    global script_mode, _script_name, _script_process
    with _shutdown_lock, target_lock:
        if _script_process is not worker or _shutdown_complete:
            return
        try:
            if completed and not _script_stop_event.is_set():
                _take_over_script_pose('Finished')
            else:
                # Preserve any retry state installed by a concurrent Stop.
                script_mode = _script_hold_error is not None
        finally:
            _script_process = _script_name = None


def _run_script_in_thread(script_path):
    completed = False
    try:
        completed = _execute_live_script(script_path)
    finally:
        _finish_script_worker(threading.current_thread(), completed)
        _append_script_output("[ScriptRunner] Script finished")


def _execute_live_script(script_path):
    import builtins
    import types

    real_robot = robot  # NEVER patch this — control/broadcast loops use it

    # ── joint limits for position clamping ──────────────────────────
    arm_config = _arm_joint_config()
    if arm_config:
        jl_lower = np.array([jc['min'] for jc in arm_config])
        jl_upper = np.array([jc['max'] for jc in arm_config])
    else:
        jl_lower = np.array([-3.14]*6)
        jl_upper = np.array([3.14]*6)

    def _check_stop():
        if _script_stop_event.is_set():
            raise _ScriptStop("Script stopped by user")

    def _safe_pos():
        raw = real_robot.get_current_pos()
        if hasattr(raw, 'tolist'):
            raw = raw.tolist()
        raw = np.asarray(raw[:len(jl_lower)])
        return np.clip(raw, jl_lower + 1e-6, jl_upper - 1e-6)

    # ── Build a wrapper around the real robot ───────────────────────
    # The broadcast loop owns telemetry, including during blocking SDK calls.
    # The real robot object is never modified.

    class _ScriptRobotWrapper:
        def __getattr__(self, name):
            attr = getattr(real_robot, name)
            if not callable(attr):
                return attr

            def checked_method(*args, **kwargs):
                _check_stop()
                if name in ('moveJ', 'moveL', '_execute_trajectory', 'wait_for_position'):
                    # Bind SDK loops to this proxy so each nested command and
                    # position poll checks Stop, including Cartesian MIT frames.
                    result = attr.__func__(self, *args, **kwargs)
                elif name in ('check_position_reached', 'send_get_motor_state_cmd',
                              'gripper_control', 'gripper_control_MIT', 'gripper_open',
                              'gripper_close', 'set_brake', 'Joint_Vel', 'pos_vel_tqe_kp_kd'):
                    with motor_tx_lock:
                        _check_stop()
                        result = attr(*args, **kwargs)
                else:
                    result = attr(*args, **kwargs)
                _check_stop()
                return result

            return checked_method

        def get_current_pos(self):
            _check_stop()
            return _safe_pos()

        def Joint_Pos_Vel(self, pos, vel, acc=None, iswait=False, tolerance=0.01, timeout=15.0):
            # Keep the SDK wait outside the transmit lock. Stop can then replace
            # an in-flight motor profile without waiting for its destination.
            with motor_tx_lock:
                _check_stop()
                result = real_robot.Joint_Pos_Vel(pos, vel, acc, iswait=False)
            _check_stop()
            if result and iswait:
                result = self.wait_for_position(pos, tolerance, timeout)
            _check_stop()
            return result

    wrapper = _ScriptRobotWrapper()

    # Limit the proxy and interruptible sleep to this script. In particular,
    # never change the control loop's time.sleep or the SDK's module globals.
    RealPantheraClass = type(real_robot)

    class _ScriptPantheraProxy:
        def __new__(cls, *args, **kwargs):
            return wrapper

    panthera_lib = types.ModuleType('Panthera_lib')
    panthera_lib.Panthera = _ScriptPantheraProxy
    panthera_lib.TrajectoryRecorder = None

    def interruptible_sleep(seconds):
        if _script_stop_event.wait(seconds):
            raise _ScriptStop("Script stopped by user")

    script_time = types.ModuleType('time')
    script_time.__dict__.update(vars(time))
    script_time.sleep = interruptible_sleep

    def script_import(name, globals=None, locals=None, fromlist=(), level=0):
        if name == 'time':
            return script_time
        if name in ('Panthera_lib', 'Panthera_lib.Panthera'):
            return panthera_lib
        return builtins.__import__(name, globals, locals, fromlist, level)

    for attr_name, attr in vars(RealPantheraClass).items():
        if isinstance(attr, staticmethod):
            setattr(_ScriptPantheraProxy, attr_name, attr)

    try:
        with tokenize.open(script_path) as f:
            code = compile(f.read(), script_path, 'exec')
        _check_stop()
        exec_globals = {'__name__': '__main__', '__file__': script_path,
                        '__builtins__': dict(vars(builtins), __import__=script_import)}
        capture = _ScriptOutputCapture(sys.stdout)
        with contextlib.redirect_stdout(capture), contextlib.redirect_stderr(capture):
            exec(code, exec_globals)
        capture.flush()
        return True
    except _ScriptStop:
        print("[ScriptRunner] Script stopped by user")
        _append_script_output("[ScriptRunner] Script stopped by user")
    except Exception as e:
        import traceback
        print(f"[ScriptRunner] Error: {e}")
        _append_script_output(f"[ScriptRunner] Error: {e}")
        traceback.print_exc()
        _append_script_output(traceback.format_exc())
    return False


def _read_script_stop_arm():
    """Wait for fresh feedback after any in-flight script write has finished."""
    with motor_tx_lock:
        counts = [state.num for state in robot.get_current_state()]
        deadline = time.monotonic() + HANDOFF_FEEDBACK_TIMEOUT
        while True:
            robot.send_get_motor_state_cmd()
            states = robot.get_current_state()
            error = _handoff_feedback_error(states, counts)
            if not error:
                positions = [float(state.position) for state in states]
                if _clamp_arm_positions(positions) != positions:
                    raise ValueError('Arm outside Position limits')
                return positions
            if time.monotonic() >= deadline:
                raise RuntimeError(error)
            time.sleep(1.0 / CONTROL_FREQ)


def _read_script_stop_gripper():
    with motor_tx_lock:
        count = robot.get_current_state_gripper().num
        deadline = time.monotonic() + HANDOFF_FEEDBACK_TIMEOUT
        while True:
            robot.send_get_motor_state_cmd()
            if robot.get_current_state_gripper().num != count:
                opening = _measured_gripper_position()
                if _clamp_gripper_position(opening) != opening:
                    raise ValueError('Gripper outside Position limits')
                return opening
            if time.monotonic() >= deadline:
                raise RuntimeError('No fresh gripper feedback')
            time.sleep(1.0 / CONTROL_FREQ)


def _hold_script_pose():
    """Take over the arm first. A gripper fault must not release the arm."""
    global control_mode, _script_hold_commands
    if demo_mode:
        target_positions[:] = current_positions
        current_velocities[:] = [0.] * ARM_JOINT_COUNT
        control_mode = 'position'
        return

    arm_held = False
    try:
        positions = _read_script_stop_arm()
        _send_arm_position(positions, POSITION_MOVE_VELOCITY)
        arm_held = True
        current_positions[:] = positions
        _start_position_move(positions)
        control_mode = 'position'
        arm_key = (tuple(positions), POSITION_MOVE_VELOCITY)
        if robot.has_gripper:
            _set_gripper_target(_read_script_stop_gripper())
        # Seed the loop's command cache so it won't restart the hold profile.
        _script_hold_commands = _send_position_targets(arm_key, None)
    except Exception as exc:
        try:
            with motor_tx_lock:
                if arm_held:
                    robot.gripper_motor.brake()
                    robot.send()
                else:
                    robot.set_brake()
        except Exception as brake_error:
            raise RuntimeError(f'{exc}. Brake failed: {brake_error}') from exc
        action = 'Arm holding, gripper brake requested' if arm_held else 'Brake requested'
        raise RuntimeError(f'{exc}. {action}. Retry Stop.') from exc


def _take_over_script_pose(reason):
    """Shared by Stop and normal completion with shutdown and target locks held."""
    global script_mode, _script_hold_error
    previous_mode = control_mode
    try:
        _hold_script_pose()
    except Exception as exc:
        # Keep old targets disabled and leave Retry hold available.
        _script_hold_error = f'Position hold failed: {exc}'
        _append_script_output(f'[ScriptRunner] {_script_hold_error}')
        if control_mode != previous_mode:
            socketio.emit('mode_changed', {'mode': control_mode})
        return _script_hold_error

    _script_hold_error = None
    script_mode = False
    _append_script_output(f'[ScriptRunner] {reason}. Holding current pose in Position.')
    socketio.emit('mode_changed', {'mode': 'position'})
    return None


@app.route('/api/scripts/stop', methods=['POST'])
def stop_script():
    """Revoke script writes, then take over at the measured pose."""
    global _script_process, _script_name

    with _shutdown_lock, target_lock:
        if not script_mode or _shutdown_complete:
            return jsonify({'success': True, 'status': 'not_running'})
        _script_stop_event.set()
        worker = _script_process
        if isinstance(worker, _subprocess.Popen):
            try:
                worker.terminate()
                try:
                    worker.wait(timeout=3)
                except _subprocess.TimeoutExpired:
                    worker.kill()
                    worker.wait(timeout=2)
            except Exception as exc:
                return jsonify({'success': False, 'error': str(exc)}), 500
            _script_process = _script_name = None

        error = _take_over_script_pose('Stopped')
        if error:
            return jsonify({'success': False, 'error': error}), 503
    return jsonify({'success': True, 'status': 'stopped', 'mode': 'position'})


@app.route('/api/script_state', methods=['POST'])
def script_state_update():
    """Ignore late simulator packets after Stop has frozen the displayed pose."""
    global current_fk
    data = request.json
    with target_lock:
        if not demo_mode or not script_mode or _script_stop_event.is_set():
            return jsonify({'success': False, 'error': 'No active demo script'}), 409
        for key, vector in (('positions', current_positions), ('velocities', current_velocities),
                            ('torques', current_torques)):
            if key in data:
                script_state[key] = data[key]
                vector[:] = data[key]
        if 'gripper_position' in data:
            _set_gripper_target(data['gripper_position'])
        if data.get('fk') is not None:
            current_fk = script_state['fk'] = data['fk']
    return jsonify({"success": True})


@app.route('/api/set_zero', methods=['POST'])
def set_zero():
    """Reset encoder positions to zero (set current position as zero reference)"""
    global robot, current_positions, target_positions

    if robot is None:
        return jsonify({"success": False, "error": "Robot not connected"}), 400

    try:
        # Call the robot's set_reset_zero method
        robot.set_reset_zero()
        robot.motor_send_cmd()

        # Reset our tracked positions to zero
        with target_lock:
            current_positions[:] = [0.0] * len(current_positions)
            target_positions[:] = [0.0] * len(target_positions)

        print("[Set Zero] Encoder positions reset to zero")

        # Broadcast the update to all clients
        socketio.emit('joint_positions', {
            'positions': [0.0] * len(current_positions),
            'velocities': [0.0] * len(current_positions),
            'torques': [0.0] * len(current_positions)
        })

        return jsonify({"success": True, "message": "Encoder positions reset to zero"})

    except Exception as e:
        print(f"[Set Zero] Error: {e}")
        return jsonify({"success": False, "error": str(e)}), 500


@app.route('/api/set_velocity', methods=['POST'])
def set_velocity():
    """Set movement velocity"""
    global target_velocity

    with target_lock:
        target_velocity = request.json.get('velocity', 0.5)

    return jsonify({"success": True, "velocity": target_velocity})


@app.route('/api/set_mode', methods=['POST'])
def set_mode():
    """Set control mode: 'position', 'gravity_comp', 'gravity_friction', 'impedance'"""
    data = request.json
    mode = data.get('mode', 'position')

    if mode not in ['position', 'gravity_comp', 'gravity_friction', 'impedance']:
        return jsonify({"success": False, "error": "Invalid mode"}), 400

    with target_lock:
        try:
            _set_control_mode(mode)
        except ValueError as exc:
            return jsonify({"success": False, "mode": control_mode, "error": str(exc)}), 409

    print(f"Control mode changed to: {mode}")
    return jsonify({"success": True, "mode": mode})


@app.route('/api/get_mode', methods=['GET'])
def get_mode():
    """Get current control mode and parameters"""
    return jsonify({
        "mode": control_mode,
        "impedance": {
            "K": impedance_K.tolist(),
            "B": impedance_B.tolist(),
            "target": impedance_target.tolist()
        },
        "gravity_comp": {
            "gain": gravity_gain.tolist(),
            "offset": joint_offset.tolist()
        }
    })


@app.route('/api/set_impedance_params', methods=['POST'])
def set_impedance_params():
    """Set impedance control parameters"""
    global impedance_K, impedance_B, impedance_target

    data = request.json

    with target_lock:
        if 'K' in data:
            impedance_K = np.array(data['K'])
        if 'B' in data:
            impedance_B = np.array(data['B'])
        if 'target' in data:
            impedance_target = np.array(data['target'])

    return jsonify({
        "success": True,
        "K": impedance_K.tolist(),
        "B": impedance_B.tolist(),
        "target": impedance_target.tolist()
    })


@app.route('/api/set_impedance_target', methods=['POST'])
def set_impedance_target():
    """Set impedance control target position"""
    global impedance_target

    data = request.json

    with target_lock:
        if 'target' in data:
            impedance_target = np.array(data['target'])
        elif 'joint' in data and 'position' in data:
            # Set single joint target
            joint_index = data['joint']
            impedance_target[joint_index] = data['position']

    return jsonify({"success": True, "target": impedance_target.tolist()})


# ============== Waypoint API Routes ==============

@app.route('/api/waypoints', methods=['GET'])
def get_waypoints():
    """Get all waypoints"""
    return jsonify({
        "success": True,
        "waypoints": _waypoints_for_display(),
        "max_waypoints": MAX_WAYPOINTS,
        "trajectory_running": trajectory_running
    })


@app.route('/api/waypoints/add', methods=['POST'])
def add_waypoint():
    """Add current position as a new waypoint"""
    global waypoints

    if len(waypoints) >= MAX_WAYPOINTS:
        return jsonify({"success": False, "error": f"Maximum {MAX_WAYPOINTS} waypoints allowed"}), 400

    data = request.json

    try:
        waypoint = _make_waypoint(data)
    except ValueError as exc:
        return jsonify({"success": False, "error": str(exc)}), 400
    waypoints.append(waypoint)

    return jsonify({"success": True, "waypoint": waypoint, "total": len(waypoints)})


@app.route('/api/waypoints/update', methods=['POST'])
def update_waypoint():
    """Update a waypoint"""
    global waypoints

    data = request.json
    index = data.get('index')

    if index is None or index < 0 or index >= len(waypoints):
        return jsonify({"success": False, "error": "Invalid waypoint index"}), 400

    try:
        waypoints[index] = _make_waypoint(data, waypoints[index])
    except ValueError as exc:
        return jsonify({"success": False, "error": str(exc)}), 400

    return jsonify({"success": True, "waypoint": waypoints[index]})


@app.route('/api/waypoints/delete', methods=['POST'])
def delete_waypoint():
    """Delete a waypoint"""
    global waypoints

    data = request.json
    index = data.get('index')

    if index is None or index < 0 or index >= len(waypoints):
        return jsonify({"success": False, "error": "Invalid waypoint index"}), 400

    deleted = waypoints.pop(index)

    # Update indices
    for i, wp in enumerate(waypoints):
        wp['index'] = i

    return jsonify({"success": True, "deleted": deleted, "total": len(waypoints)})


@app.route('/api/waypoints/clear', methods=['POST'])
def clear_waypoints():
    """Clear all waypoints"""
    global waypoints
    waypoints = []
    return jsonify({"success": True})


@app.route('/api/waypoints/go_to', methods=['POST'])
def go_to_waypoint():
    """Move robot to a specific waypoint"""
    data = request.json
    index = data.get('index')

    if index is None or index < 0 or index >= len(waypoints):
        return jsonify({"success": False, "error": "Invalid waypoint index"}), 400

    point = waypoints[index]
    try:
        _move_to_waypoint(point)
    except ValueError as exc:
        return jsonify({"success": False, "error": str(exc)}), 409
    return jsonify({"success": True, "target": point['positions'],
                    "gripper_position": point.get('gripper_position')})


def _move_to_waypoint(point):
    with target_lock:
        switched_to_position = control_mode in ('gravity_comp', 'gravity_friction')
        if switched_to_position:
            _set_control_mode('position')
        _start_position_move(point['positions'], gripper_target=point.get('gripper_position'))
    if switched_to_position:
        socketio.emit('mode_changed', {'mode': 'position'})


@app.route('/api/trajectory/run', methods=['POST'])
def run_trajectory():
    """Execute trajectory through all waypoints"""
    try:
        _start_trajectory(request.json.get('control_rate', 100))
    except ValueError as exc:
        return jsonify({"success": False, "error": str(exc)}), 400
    return jsonify({"success": True, "message": "Trajectory started"})


@app.route('/api/trajectory/stop', methods=['POST'])
def stop_trajectory():
    """Stop running trajectory"""
    trajectory_stop.set()
    return jsonify({"success": True})


@app.route('/api/trajectory/status', methods=['GET'])
def trajectory_status():
    """Get trajectory execution status"""
    return jsonify({
        "running": trajectory_running,
        "progress": trajectory_progress
    })


# ============== WebSocket Events ==============

@socketio.on('connect')
def handle_connect():
    """Handle new WebSocket connection"""
    connected_clients.add(request.sid)
    print(f"Client connected: {request.sid} (total: {len(connected_clients)})")

    # Send initial config
    emit('config', {
        "robot_name": robot_config['robot']['name'] if robot_config else "Unknown",
        "joints": JOINT_CONFIG,
        "demo_mode": demo_mode,
        "connected": robot is not None or demo_mode,
        "control_mode": control_mode,
        "end_effector_link": robot_config.get('urdf', {}).get('end_effector_link') if robot_config else None,
        "gripper_limits": _gripper_limits_list(),
        "impedance": {
            "K": impedance_K.tolist(),
            "B": impedance_B.tolist(),
            "target": impedance_target.tolist()
        },
        "end_effector_offset": END_EFFECTOR_OFFSET,
        "waypoints": _waypoints_for_display()
    })


@socketio.on('disconnect')
def handle_disconnect():
    """Handle WebSocket disconnection"""
    connected_clients.discard(request.sid)
    print(f"Client disconnected: {request.sid} (total: {len(connected_clients)})")


@socketio.on('move_joint')
def handle_move_joint(data):
    """Handle joint movement command via WebSocket"""
    global target_positions

    joint_index = data.get('joint')
    position = data.get('position')

    if joint_index is not None and position is not None:
        joint_index = int(joint_index)
        if _is_gripper_index(joint_index):
            _set_gripper_target(position)
            return

        arm_config = _arm_joint_config()
        if arm_config and joint_index < len(arm_config):
            jc = arm_config[joint_index]
            position = max(jc['min'], min(jc['max'], position))

        if joint_index < len(target_positions):
            with target_lock:
                target_positions[joint_index] = position


@socketio.on('move_all')
def handle_move_all(data):
    """Handle all joints movement via WebSocket"""
    global target_positions, target_velocity

    with target_lock:
        gripper_velocity = data.get('velocity', 0.3)
        if 'positions' in data:
            positions = list(data['positions'])
            target_positions[:] = _clamp_arm_positions(positions)
            gripper_cfg = _gripper_config()
            if gripper_cfg and len(positions) > gripper_cfg["index"]:
                _set_gripper_target(positions[gripper_cfg["index"]], velocity=gripper_velocity)

        if 'joint_positions' in data:
            target_positions[:] = _merge_arm_joint_positions(data['joint_positions'])

        if 'gripper' in data:
            _set_gripper_target(data['gripper'], velocity=gripper_velocity)

        if 'velocity' in data:
            target_velocity = data['velocity']


@socketio.on('home')
def handle_home():
    """Handle home command via WebSocket"""
    with target_lock:
        _start_position_reset()


@socketio.on('reset_all')
def handle_reset_all():
    """Handle reset command via WebSocket"""
    with target_lock:
        _start_position_reset()


@socketio.on('stop')
def handle_stop():
    """Handle stop command via WebSocket"""
    global target_positions

    with target_lock:
        target_positions[:] = current_positions.copy()


@socketio.on('set_zero')
def handle_set_zero():
    """Handle set zero command via WebSocket - reset encoder positions to zero"""
    global robot, current_positions, target_positions

    if robot is None:
        emit('set_zero_result', {'success': False, 'error': 'Robot not connected'})
        return

    try:
        # Call the robot's set_reset_zero method
        robot.set_reset_zero()
        robot.motor_send_cmd()

        # Reset our tracked positions to zero
        with target_lock:
            current_positions[:] = [0.0] * len(current_positions)
            target_positions[:] = [0.0] * len(target_positions)

        print("[Set Zero] Encoder positions reset to zero")

        # Broadcast the update to all clients
        socketio.emit('joint_positions', {
            'positions': [0.0] * len(current_positions),
            'velocities': [0.0] * len(current_positions),
            'torques': [0.0] * len(current_positions)
        })

        emit('set_zero_result', {'success': True, 'message': 'Encoder positions reset to zero'})

    except Exception as e:
        print(f"[Set Zero] Error: {e}")
        emit('set_zero_result', {'success': False, 'error': str(e)})


@socketio.on('set_mode')
def handle_set_mode(data):
    """Handle control mode change via WebSocket"""
    mode = data.get('mode', 'position')

    if mode in ['position', 'gravity_comp', 'gravity_friction', 'impedance']:
        try:
            with target_lock:
                _set_control_mode(mode)
        except ValueError as exc:
            print(f'[Handoff] kept {control_mode}: {exc}')
            emit('mode_changed', {'mode': control_mode, 'error': str(exc)})
            return

        print(f"Control mode changed to: {mode}")

        # Broadcast mode change to all clients
        socketio.emit('mode_changed', {'mode': mode})


@socketio.on('set_impedance_target')
def handle_set_impedance_target(data):
    """Handle impedance target change via WebSocket"""
    global impedance_target

    with target_lock:
        if 'target' in data:
            impedance_target = np.array(data['target'])
        elif 'joint' in data and 'position' in data:
            joint_index = data['joint']
            impedance_target[joint_index] = data['position']


@socketio.on('set_impedance_params')
def handle_set_impedance_params(data):
    """Handle impedance parameter change via WebSocket"""
    global impedance_K, impedance_B

    with target_lock:
        if 'K' in data:
            impedance_K = np.array(data['K'])
        if 'B' in data:
            impedance_B = np.array(data['B'])


@socketio.on('add_waypoint')
def handle_add_waypoint(data):
    """Add waypoint via WebSocket"""
    global waypoints

    if len(waypoints) >= MAX_WAYPOINTS:
        emit('waypoint_error', {'error': f'Maximum {MAX_WAYPOINTS} waypoints allowed'})
        return

    try:
        waypoint = _make_waypoint(data)
    except ValueError as exc:
        emit('waypoint_error', {'error': str(exc)})
        return
    waypoints.append(waypoint)

    # Broadcast to all clients
    socketio.emit('waypoints_updated', {'waypoints': _waypoints_for_display()})


@socketio.on('delete_waypoint')
def handle_delete_waypoint(data):
    """Delete waypoint via WebSocket"""
    global waypoints

    index = data.get('index')
    if index is None or index < 0 or index >= len(waypoints):
        emit('waypoint_error', {'error': 'Invalid waypoint index'})
        return

    waypoints.pop(index)

    # Update indices
    for i, wp in enumerate(waypoints):
        wp['index'] = i

    socketio.emit('waypoints_updated', {'waypoints': _waypoints_for_display()})


@socketio.on('clear_waypoints')
def handle_clear_waypoints():
    """Clear all waypoints via WebSocket"""
    global waypoints
    waypoints = []
    socketio.emit('waypoints_updated', {'waypoints': _waypoints_for_display()})


@socketio.on('update_waypoint_duration')
def handle_update_waypoint_duration(data):
    """Update waypoint duration via WebSocket"""
    global waypoints

    index = data.get('index')
    duration = data.get('duration')

    if index is None or index < 0 or index >= len(waypoints):
        return

    if duration is not None:
        try:
            waypoints[index] = _make_waypoint({'duration': duration}, waypoints[index])
        except ValueError as exc:
            emit('waypoint_error', {'error': str(exc)})
            return
        socketio.emit('waypoints_updated', {'waypoints': _waypoints_for_display()})


@socketio.on('run_trajectory')
def handle_run_trajectory(data):
    """Run trajectory via WebSocket"""
    try:
        _start_trajectory(data.get('control_rate', 100))
    except ValueError as exc:
        emit('trajectory_error', {'error': str(exc)})


@socketio.on('stop_trajectory')
def handle_stop_trajectory():
    """Stop trajectory via WebSocket"""
    trajectory_stop.set()


@socketio.on('go_to_waypoint')
def handle_go_to_waypoint(data):
    """Move to waypoint via WebSocket"""
    index = data.get('index')
    if index is None or index < 0 or index >= len(waypoints):
        return

    try:
        _move_to_waypoint(waypoints[index])
    except ValueError as exc:
        emit('waypoint_error', {'error': str(exc)})


# ============== Keyboard Control ==============

_key_state = {}
_key_lock = threading.Lock()
_valid_keys = {'w','s','a','d','q','e','i','k','j','l','u','o','z','x'}
_cmd_queue = []
_cmd_queue_lock = threading.Lock()
KEY_STEP = 0.015      # rad per control cycle at 200Hz  (~3 rad/s max)
GRIPPER_STEP = 0.02   # rad per control cycle
_gripper_target = 0.0


@socketio.on('key_down')
def handle_key_down(data):
    key = data.get('key', '').lower()
    if key in _valid_keys:
        with _key_lock:
            _key_state[key] = True


@socketio.on('key_up')
def handle_key_up(data):
    key = data.get('key', '').lower()
    if key in _valid_keys:
        with _key_lock:
            _key_state[key] = False


@socketio.on('command')
def handle_command(data):
    action = data.get('action', '')
    if action in ('home', 'zero_ft', 'print_pose'):
        with _cmd_queue_lock:
            _cmd_queue.append(action)


def _process_keyboard():
    """Apply active keyboard keys to control targets.
    Call from control loop (200 Hz) when in position or impedance mode."""
    global target_positions, impedance_target, _gripper_target, current_positions

    with _key_lock:
        keys = dict(_key_state)

    with _cmd_queue_lock:
        cmds = list(_cmd_queue)
        _cmd_queue.clear()

    for cmd in cmds:
        if cmd == 'home':
            _start_position_reset()
            impedance_target[:] = [0.0] * 6
            _gripper_target = 0.0
        elif cmd == 'print_pose':
            print(f"[KB] pos={current_positions}  imp_target={impedance_target}")

    if not keys:
        return

    if control_mode == 'position':
        with target_lock:
            t = target_positions
            if keys.get('w'): t[0] += KEY_STEP
            if keys.get('s'): t[0] -= KEY_STEP
            if keys.get('a'): t[1] += KEY_STEP
            if keys.get('d'): t[1] -= KEY_STEP
            if keys.get('q'): t[2] += KEY_STEP
            if keys.get('e'): t[2] -= KEY_STEP
            if keys.get('i'): t[3] += KEY_STEP
            if keys.get('k'): t[3] -= KEY_STEP
            if keys.get('j'): t[4] += KEY_STEP
            if keys.get('l'): t[4] -= KEY_STEP
            if keys.get('u'): t[5] += KEY_STEP
            if keys.get('o'): t[5] -= KEY_STEP
            arm_config = _arm_joint_config()
            if arm_config:
                for i in range(min(len(t), len(arm_config))):
                    t[i] = max(arm_config[i]['min'], min(arm_config[i]['max'], t[i]))

    elif control_mode == 'impedance':
        t = impedance_target
        if keys.get('w'): t[0] += KEY_STEP
        if keys.get('s'): t[0] -= KEY_STEP
        if keys.get('a'): t[1] += KEY_STEP
        if keys.get('d'): t[1] -= KEY_STEP
        if keys.get('q'): t[2] += KEY_STEP
        if keys.get('e'): t[2] -= KEY_STEP
        if keys.get('i'): t[3] += KEY_STEP
        if keys.get('k'): t[3] -= KEY_STEP
        if keys.get('j'): t[4] += KEY_STEP
        if keys.get('l'): t[4] -= KEY_STEP
        if keys.get('u'): t[5] += KEY_STEP
        if keys.get('o'): t[5] -= KEY_STEP
        arm_config = _arm_joint_config()
        if arm_config:
            for i in range(min(len(t), len(arm_config))):
                t[i] = max(arm_config[i]['min'], min(arm_config[i]['max'], t[i]))

    # Gripper keys (work in any mode)
    if keys.get('z') or keys.get('x'):
        if keys.get('z'): _gripper_target += GRIPPER_STEP
        if keys.get('x'): _gripper_target -= GRIPPER_STEP
        # Clamp
        gl = _gripper_config()
        if gl:
            _gripper_target = max(gl['min'], min(gl['max'], _gripper_target))
        if robot is not None and not demo_mode:
            try:
                robot.gripper_control(_gripper_target, 0.3, 0.5)
            except Exception:
                pass


# ============== Main ==============

if __name__ == '__main__':
    _install_shutdown_handlers()

    parser = argparse.ArgumentParser(description='Digital Twin Backend Server')
    parser.add_argument('--config', '-c', type=str,
                        default=LOCAL_CONFIG_PATH,
                        help='Path to robot config YAML')
    parser.add_argument('--demo', action='store_true',
                        help='Run in demo mode without robot connection')
    parser.add_argument('--port', '-p', type=int, default=5000,
                        help='Server port (default: 5000)')
    args = parser.parse_args()

    FRONTEND_DIR = os.path.abspath(os.path.join(
        os.path.dirname(__file__), '..', 'frontend', 'dist'))
    if not os.path.isfile(os.path.join(FRONTEND_DIR, 'index.html')):
        raise RuntimeError('Build the frontend with npm run build before starting app.py')
    app.static_folder = FRONTEND_DIR

    demo_mode = args.demo

    print("=" * 50)
    print("Digital Twin Backend Server")
    print("=" * 50)

    config_path = args.config
    if not os.path.isabs(config_path):
        config_path = os.path.join(os.getcwd(), config_path)
    _backend_config_path = config_path

    print(f"\n1. Loading configuration from: {config_path}")
    load_config(config_path)
    # Validate the configured model before opening the serial connection.
    v1_model = pin.buildModelFromUrdf(URDF_PATH)
    frame_name = robot_config['urdf']['end_effector_link']
    if (v1_model.nq != ARM_JOINT_COUNT or v1_model.nv != ARM_JOINT_COUNT
            or not v1_model.existFrame(frame_name)):
        raise RuntimeError('Invalid control model: expected six arm joints and the configured TCP')

    # Initialize robot
    print("\n2. Initializing robot...")
    if demo_mode:
        os.environ['PANTHERA_BACKEND_URL'] = f'http://127.0.0.1:{args.port}'
    initialized = init_robot(config_path)
    if not initialized or robot is None or demo_mode != args.demo:
        raise RuntimeError('Robot initialization failed; backend was not started')

    # Start control loops
    print("\n3. Starting control loops...")
    start_loops()

    # Start server
    print(f"\n4. Starting server on port {args.port}...")
    print(f"\n   Backend API: http://localhost:{args.port}")
    print(f"   WebSocket:   ws://localhost:{args.port}")
    print("=" * 50)

    try:
        socketio.run(app, host='0.0.0.0', port=args.port, debug=False,
                     allow_unsafe_werkzeug=True)
    except KeyboardInterrupt:
        print("\nBackend interrupted by user.")
    finally:
        shutdown_backend('server stopped')
