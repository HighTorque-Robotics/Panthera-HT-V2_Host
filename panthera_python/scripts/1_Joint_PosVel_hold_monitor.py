#!/usr/bin/env python3
"""以 Joint_Pos_Vel 移到指定位置，保持姿态并持续打印关节温度、力矩、模式和故障码。

默认读取同目录 SDK 使用的 Follower.yaml；可用 --config 指定配置。
不发送夹爪开合指令。温度反馈需要 SDK 和通信板固件 >= v6.1.0。
"""
import argparse
import math
from pathlib import Path
import time

import yaml

TARGET_POS = [0.0, -3.5, 2.3, 0.55, 0.0, 0.0]  # rad
JOINT_SPEED = 0.4  # rad/s
JOINT_ACCELERATION = 0.5  # rad/s²，与原示例相同
MOVE_TIMEOUT = 60.0  # s
POSITION_TOLERANCE = 0.01  # rad
PRINT_INTERVAL = 0.2  # s，5 Hz
FEEDBACK_TIMEOUT = 5.0  # s，允许查询模式切换后的反馈准备时间
QUERY_RETRY_INTERVAL = 0.1  # s，首次查询未完整返回时重试


def validate_target(config_path):
    """在连接机械臂前检查目标，不修改或绕过 YAML 限位。"""
    with config_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)["robot"]
    lower = config["joint_limits"]["lower"]
    upper = config["joint_limits"]["upper"]
    speed_limits = config["velocity_limits"]
    if not (len(lower) == len(upper) == len(speed_limits) == len(TARGET_POS)):
        raise ValueError("配置中的关节限位、速度限位必须各包含六个值")
    for i, (target, low, high, speed_limit) in enumerate(
        zip(TARGET_POS, lower, upper, speed_limits), start=1
    ):
        if not all(math.isfinite(v) for v in (target, low, high, speed_limit)):
            raise ValueError(f"关节{i}的目标或限位不是有限数值")
        if not low <= target <= high:
            raise ValueError(
                f"关节{i}目标 {target} rad 超出配置限位 [{low}, {high}] rad；"
                "请核对目标及实际机械臂配置，未发送运动指令"
            )
        if speed_limit < JOINT_SPEED:
            raise ValueError(f"关节{i}速度上限 {speed_limit} 小于要求的 {JOINT_SPEED} rad/s")


def read_fresh_state(robot):
    """定期重试查询；每个关节均有新反馈后才返回，不使用旧缓存。"""
    def snapshot():
        states = robot.get_current_state()
        if len(states) != robot.motor_count:
            raise RuntimeError("关节反馈数量不正确")
        # 将字段复制成数值，避免底层异步更新同一个状态对象。
        return [
            (int(state.num), state.position, state.torque, state.temp_mos,
             int(state.fault), int(state.mode))
            for state in states
        ]

    initial = snapshot()
    previous = [state[0] for state in initial]
    latest = initial
    updated = [None] * robot.motor_count
    deadline = time.monotonic() + FEEDBACK_TIMEOUT
    next_query = 0.0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_query:
            robot.send_get_motor_state_cmd()
            next_query = now + QUERY_RETRY_INTERVAL
        latest = snapshot()
        for i, state in enumerate(latest):
            if state[0] == previous[i]:
                continue
            _, position, torque, temperature, fault, mode = state
            if not all(math.isfinite(v) and abs(v) < 999
                       for v in (position, torque, temperature)):
                raise RuntimeError(f"关节{i + 1}反馈无效，无法确认当前物理状态")
            if fault:
                raise RuntimeError(f"关节{i + 1}: 模式={mode}, 故障码=0x{fault:02X}")
            updated[i] = (position, torque, temperature, fault, mode)
        if all(value is not None for value in updated):
            return updated
        time.sleep(0.01)
    missing = [
        f"关节{i + 1}(计数 {previous[i]}→{latest[i][0]})"
        for i, value in enumerate(updated) if value is None
    ]
    raise TimeoutError(
        f"{FEEDBACK_TIMEOUT:g} 秒内多次查询后仍无新反馈：" + "、".join(missing)
        + "；无法确认当前物理状态。请核对通信及 SDK/通信板固件的温度反馈支持"
    )


def print_joint_state(values, status="目标位置保持中"):
    lines = [f"\n[{time.strftime('%H:%M:%S')}] {status}"]
    for i, (position, torque, temperature, fault, mode) in enumerate(values, start=1):
        lines.append(
            f"关节{i}: 温度={temperature:6.1f} °C, "
            f"实测力矩={torque:8.3f} N·m, 位置={position:7.3f} rad, "
            f"模式={mode}, 故障码=0x{fault:02X}"
        )
    print("\n".join(lines), flush=True)


def move_and_monitor(robot, monitor_only=False):
    # 与 0_robot_get_state.py 一致，启用包含温度和力矩的反馈模式。
    from hightorque_robot import QueryMode

    robot.set_state_query(QueryMode.FAULT_TEMP_POS_VEL_TQE)
    if robot.motor_count != len(TARGET_POS):
        raise ValueError(f"需要六个关节，实际为 {robot.motor_count}")
    print("正在查询六个关节的温度和力矩反馈...", flush=True)
    if monitor_only:
        print("只读监测：不发送运动指令，按 Ctrl+C 退出。", flush=True)
        while True:
            start = time.monotonic()
            print_joint_state(read_fresh_state(robot), status="只读监测")
            time.sleep(max(0.0, PRINT_INTERVAL - (time.monotonic() - start)))
    read_fresh_state(robot)
    vel = [JOINT_SPEED] * robot.motor_count
    acc = [JOINT_ACCELERATION] * robot.motor_count
    print(f"以 {JOINT_SPEED} rad/s 移动到 {TARGET_POS} ...", flush=True)
    if not robot.Joint_Pos_Vel(
        TARGET_POS, vel, acc, iswait=True,
        tolerance=POSITION_TOLERANCE, timeout=MOVE_TIMEOUT,
    ):
        raise RuntimeError("运动被拒绝或等待到位超时，未进入位置保持")
    values = read_fresh_state(robot)
    if any(abs(position - target) > POSITION_TOLERANCE
           for (position, _, _, _, _), target in zip(values, TARGET_POS)):
        raise RuntimeError("最新反馈尚未到达目标位置，未进入位置保持")
    print("已到位，持续保持目标位置；每 0.2 秒输出状态，按 Ctrl+C 制动退出。", flush=True)
    while True:
        start = time.monotonic()
        # 持续下发同一个目标，保留位置控制模式；保持期间不制动、不回零。
        if not robot.Joint_Pos_Vel(TARGET_POS, vel, acc, iswait=False):
            raise RuntimeError("位置保持命令被拒绝")
        print_joint_state(read_fresh_state(robot))
        time.sleep(max(0.0, PRINT_INTERVAL - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", type=Path,
        default=Path(__file__).resolve().parents[1] / "robot_param" / "Follower.yaml",
        help="机械臂 YAML 配置路径（默认 Follower.yaml）",
    )
    parser.add_argument(
        "--monitor-only", action="store_true",
        help="只查询温度、力矩、位置、模式和故障码，不发送运动或制动指令",
    )
    args = parser.parse_args()
    robot = None
    result = 0
    try:
        config_path = args.config.resolve()
        if not args.monitor_only:
            validate_target(config_path)
        from Panthera_lib import Panthera

        robot = Panthera(config_path=str(config_path))
        move_and_monitor(robot, monitor_only=args.monitor_only)
    except KeyboardInterrupt:
        print("\n程序被中断", flush=True)
    except Exception as exc:
        print(f"\n错误: {exc}", flush=True)
        result = 1
    finally:
        if robot is not None and not args.monitor_only:
            try:
                robot.set_brake()
                print("已发送制动指令，位置保持已结束。", flush=True)
            except Exception as exc:
                print(f"制动失败，无法确认停止状态: {exc}", flush=True)
                result = 1
    return result


if __name__ == "__main__":
    raise SystemExit(main())
