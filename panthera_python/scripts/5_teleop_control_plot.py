#!/usr/bin/env python3
"""
主从臂遥操作与六关节实时位置曲线。

运行：python scripts/5_teleop_control_plot.py
绘图依赖：python -m pip install matplotlib PyQt5
蓝线为主臂实测位置，橙线为从臂实测位置，绿色虚线为映射后的从臂目标。
关闭窗口或按 Ctrl+C 结束遥操作，两臂进入阻尼模式。
"""
import time
import os
import numpy as np
import threading
from collections import deque

# 绘图采样与刷新独立于控制循环；仅保留最近 10 秒。
PLOT_WINDOW_SECONDS = 10.0
PLOT_SAMPLE_DT = 0.01
PLOT_REFRESH_MS = 50
CONTROL_DT = 0.001

def main():
    # ******臂控制******* 
    # 获取主臂位置速度作为从臂同步信息
    Leader_positions = np.array(Leader.get_current_pos(), copy=True)
    leader_actual = Leader_positions.copy()
    follower_actual = np.array(Follower.get_current_pos(), copy=True)
    Leader_velocity = Leader.get_current_vel()
    Follower_velocity = Follower.get_current_vel()
    # 获取从臂力矩计算反馈力矩
    Follower_torque = Follower.get_current_torque()
    # 计算重力力矩
    Leader_gra = Leader.get_Gravity()
    Follower_gra = Follower.get_Gravity()  
    # 计算从臂受到的外力
    tor_diff = np.array(Follower_torque) - np.array(Follower_gra)
    # 对每个元素单独判断，小于阈值的设为 0
    tor_diff[np.abs(tor_diff) < tor_threshold] = 0
    # 主臂力矩
     # 力反馈模式：
    # Leader_tor = np.array(Leader_gra) - tor_diff*0.8 + Leader.get_friction_compensation(Leader_velocity, Fc, Fv, vel_threshold) 
     # 无力反馈模式（更丝滑）：
    Leader_tor = np.array(Leader_gra) + Leader.get_friction_compensation(Leader_velocity, Fc, Fv, vel_threshold) 
    # 从臂力矩
    Follower_tor = np.array(Follower_gra) + Follower.get_friction_compensation(Follower_velocity, Fc, Fv, vel_threshold) 
    # 力矩限幅（基于电机规格）
    tau_limit = np.array([15.0, 30.0, 30.0, 15.0, 5.0, 5.0])
    Leader_tor = np.clip(Leader_tor, -tau_limit, tau_limit)
    Follower_tor = np.clip(Follower_tor, -tau_limit, tau_limit)
    # 运行控制
    Leader.pos_vel_tqe_kp_kd(zero_pos, zero_vel, Leader_tor, zero_kp, zero_kd)
    Follower.pos_vel_tqe_kp_kd(Leader_positions, Leader_velocity, Follower_tor, kp, kd)

    # *******夹爪控制*******
    gripper_torque = 0.0
    if Leader.has_gripper and Follower.has_gripper:
        Leader_gripper_positions = Leader.get_current_pos_gripper()
        Leader_gripper_velocity = Leader.get_current_vel_gripper()
        Follower_gripper = Follower.get_current_state_gripper()
        gripper_torque = Follower.get_friction_compensation(Leader_gripper_velocity, 0.06, 0.0, 0.15) - Follower_gripper.torque*0.5
        tor_diff[np.abs(gripper_torque) < 0.2] = 0
        Leader.gripper_control_MIT(1.5, 0, gripper_torque, 0.2, 0.02)
        # 主臂映射到夹爪乘4.0系数
        Follower.gripper_control_MIT((Leader_gripper_positions+0.39)*4.0, Leader_gripper_velocity, 0, gripper_kp, gripper_kd)

    return leader_actual, follower_actual, Leader_positions.copy()


class PlotBuffer:
    """控制线程仅复制小数组，绘图线程持锁快照后立即释放。"""

    def __init__(self):
        self.samples = deque(maxlen=int(PLOT_WINDOW_SECONDS / PLOT_SAMPLE_DT) + 1)
        self.lock = threading.Lock()

    def append(self, timestamp, leader, follower, target):
        sample = (timestamp, np.array(leader, copy=True),
                  np.array(follower, copy=True), np.array(target, copy=True))
        with self.lock:
            self.samples.append(sample)
            while self.samples and self.samples[0][0] < timestamp - PLOT_WINDOW_SECONDS:
                self.samples.popleft()

    def snapshot(self):
        with self.lock:
            return list(self.samples)


class RealtimePlot:
    def __init__(self, plt, buffer, stop_event, finished_event):
        self.plt = plt
        self.buffer = buffer
        self.stop_event = stop_event
        self.finished_event = finished_event
        self.figure, axes = plt.subplots(3, 2, figsize=(12, 8), sharex=True)
        self.axes = axes.flatten()
        self.lines = []
        for index, ax in enumerate(self.axes):
            self.lines.append((
                ax.plot([], [], color="tab:blue", label="Leader actual")[0],
                ax.plot([], [], color="tab:orange", label="Follower actual")[0],
                ax.plot([], [], "--", color="tab:green", alpha=0.7,
                        label="Follower target")[0],
            ))
            ax.set_title(f"Joint {index + 1}")
            ax.set_ylabel("Position (rad)")
            ax.set_xlim(0, PLOT_WINDOW_SECONDS)
            ax.grid(True, alpha=0.3)
        for ax in self.axes[-2:]:
            ax.set_xlabel("Time (s)")
        self.axes[0].legend(loc="upper left", fontsize=8)
        self.figure.suptitle("Leader / Follower - waiting for robot feedback")
        self.figure.tight_layout(rect=(0, 0, 1, 0.96))
        self.figure.canvas.mpl_connect("close_event", self.on_close)
        self.timer = self.figure.canvas.new_timer(interval=PLOT_REFRESH_MS)
        self.timer.add_callback(self.update)

    def on_close(self, event):
        self.stop_event.set()
        self.timer.stop()

    def update(self):
        samples = self.buffer.snapshot()
        if samples:
            times = np.array([sample[0] for sample in samples])
            values = [np.stack([sample[k] for sample in samples]) for k in (1, 2, 3)]
            right = max(PLOT_WINDOW_SECONDS, times[-1])
            for index, (ax, lines) in enumerate(zip(self.axes, self.lines)):
                for line, positions in zip(lines, values):
                    line.set_data(times, positions[:, index])
                ax.relim()
                ax.autoscale_view(scalex=False, scaley=True)
                ax.set_xlim(right - PLOT_WINDOW_SECONDS, right)
            self.figure.suptitle("Leader / Follower - live joint positions")
            self.figure.canvas.draw_idle()
        if self.finished_event.is_set():
            self.timer.stop()
            self.plt.close(self.figure)


def initialize_robots():
    global Leader, Follower, zero_pos, zero_vel, zero_kp, zero_kd
    global kp, kd, gripper_kp, gripper_kd, Fc, Fv, vel_threshold, tor_threshold
    from Panthera_lib import Panthera
    # 创建机器人实例
    script_dir = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(script_dir, "../robot_param/Leader.yaml")
    Leader = Panthera(config_path)
    config_path = os.path.join(script_dir, "../robot_param/Follower.yaml")
    Follower = Panthera(config_path)
    # 创建零位置和零速度数组
    zero_pos = [0.0] * Leader.motor_count
    zero_vel = [0.0] * Leader.motor_count
    zero_kp = [0.0] * Leader.motor_count
    zero_kd = [0.0] * Leader.motor_count
    kp = [10.0, 21.0, 21.0, 16.0, 13.0, 1.0]
    kd = [1.0, 2.0, 2.0, 0.9, 0.8, 0.1]
    gripper_kp = 4.0
    gripper_kd = 0.4
    # 库伦摩擦系数 Fc (Nm) - 恒定摩擦力，与速度大小无关
    Fc = np.array([0.15, 0.12, 0.12, 0.12, 0.04, 0.04])
    # 粘性摩擦系数 Fv (Nm·s/rad) - 线性速度相关摩擦系数
    Fv = np.array([
        0.05,  # 关节1
        0.05,   # 关节2
        0.05,   # 关节3
        0.03,  # 关节4
        0.02,  # 关节5
        0.02   # 关节6
    ])
    # 速度阈值 (rad/s) - 低于此速度时不使用库伦摩擦项
    # 建议值：0.01-0.05 rad/s
    vel_threshold = 0.02
    tor_threshold = np.array([0.5, 1.0, 1.0, 0.5, 0.3, 0.3])



def control_loop(buffer, stop_event, finished_event):
    global Leader, Follower
    Leader = Follower = None
    try:
        initialize_robots()
        if Leader.motor_count != 6 or Follower.motor_count != 6:
            raise ValueError("实时遥操作曲线需要主从臂均为六关节机械臂")
        start = time.perf_counter()
        next_sample = start
        while not stop_event.is_set():
            positions = main()
            now = time.perf_counter()
            if now >= next_sample:
                buffer.append(now - start, *positions)
                next_sample = now + PLOT_SAMPLE_DT
            stop_event.wait(CONTROL_DT)
    except (Exception, SystemExit) as exc:
        print(f"\n遥操作错误: {exc}")
    finally:
        stop_event.set()
        for name, robot in (("主臂", Leader), ("从臂", Follower)):
            if robot is not None:
                try:
                    if robot.set_brake() is False:
                        raise RuntimeError("制动命令被拒绝")
                    print(f"{name}已进入阻尼模式")
                except Exception as exc:
                    print(f"{name}进入阻尼模式失败: {exc}")
        finished_event.set()


def run():
    # GUI 必须在主线程；控制线程不调用任何绘图 API。
    import matplotlib
    matplotlib.use("QtAgg")
    import matplotlib.pyplot as plt

    stop_event = threading.Event()
    finished_event = threading.Event()
    buffer = PlotBuffer()
    plot = RealtimePlot(plt, buffer, stop_event, finished_event)
    worker = threading.Thread(target=control_loop, args=(buffer, stop_event, finished_event),
                              name="teleop-control")
    try:
        plt.show(block=False)
        worker.start()
        plot.timer.start()
        print("实时曲线已开启：主臂实测 / 从臂实测 / 从臂目标。关闭窗口可停止。")
        plt.show(block=True)
    except KeyboardInterrupt:
        print("\n程序被中断")
    finally:
        stop_event.set()
        plot.timer.stop()
        if worker.ident is not None:
            worker.join()
        plt.close(plot.figure)


if __name__ == "__main__":
    run()
