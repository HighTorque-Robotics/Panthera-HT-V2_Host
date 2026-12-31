"""Optional MOS temperatures from the existing motor feedback stream."""
import ctypes
import os
import re
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager, ExitStack


@contextmanager
def sdk_startup_log():
    """Mirror native startup messages only during construction, before threads start.

    SDK 6.1.1 prints the communication board versions but its Python bindings
    don't expose CanPort.get_comm_version(). Keep diagnostics visible even if
    the native constructor exits. Never retry hardware initialization.
    """
    output = bytearray()
    with ExitStack() as stack:
        try:
            flush = ctypes.CDLL(None).fflush
            sys.stdout.flush()
            flush(None)
            log = stack.enter_context(tempfile.NamedTemporaryFile())
            tee = stack.enter_context(subprocess.Popen(['tee', log.name], stdin=subprocess.PIPE))
            original = os.dup(1)
            stack.callback(os.close, original)
            os.dup2(tee.stdin.fileno(), 1)
        except (OSError, AttributeError):
            yield output
            return
        try:
            yield output
        finally:
            try:
                sys.stdout.flush()
                flush(None)
            finally:
                os.dup2(original, 1)
            tee.stdin.close()
            if tee.wait() == 0:
                log.seek(0)
                output.extend(log.read())


def enable_temperature_feedback(robot, log):
    # The native setter exits the entire process on pre-6.1 boards. Require
    # positive evidence for every port, regardless of motor firmware versions.
    try:
        from hightorque_robot import QueryMode
        versions = re.findall(
            rb'\[CanPort(\d+)\] comm board version: v(\d+)\.(\d+)\.(\d+)', log
        )
        if (not versions or len({v[0] for v in versions}) != len(robot.can_ports)
                or any(tuple(map(int, v[1:])) < (6, 1, 0) for v in versions)):
            return False
        robot.set_state_query(QueryMode.FAULT_TEMP_POS_VEL_TQE)
        return True
    except (ImportError, AttributeError, RuntimeError, TypeError, ValueError):
        return False


class MotorTemperatures:
    """Track fresh SDK snapshots in J1..J6, gripper order without sending commands."""

    def __init__(self, joint_count):
        self.joint_count = joint_count
        self.last_seen = [None] * (joint_count + 1)
        self.values = [None] * (joint_count + 1)
        self.next_read = 0.0

    def update(self, robot):
        now = time.monotonic()
        if now < self.next_read:
            return
        self.next_read = now + 0.2
        try:
            states = list(robot.get_current_state())[:self.joint_count]
        except Exception:
            states = []
        states.extend([None] * (self.joint_count - len(states)))
        try:
            states.append(robot.get_current_state_gripper() if robot.has_gripper else None)
        except Exception:
            states.append(None)

        # A failed SDK read does not invalidate a recent sample or refresh its age.
        values = [value if seen and seen[1] is not None and now - seen[1] < 1 else None
                  for value, seen in zip(self.values, self.last_seen)]
        for i, state in enumerate(states):
            try:
                counter = int(state.num)
                temperature = float(state.temp_mos)
            except (TypeError, AttributeError, ValueError, OverflowError):
                continue
            previous = self.last_seen[i]
            if previous is None:
                self.last_seen[i] = (counter, None)
                continue
            if previous[0] != counter and abs(temperature) < 999:
                self.last_seen[i] = (counter, now)
                values[i] = temperature
        self.values = values
