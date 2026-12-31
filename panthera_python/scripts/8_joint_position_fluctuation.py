#!/usr/bin/env python3
"""静止关节位置波动测量（只查询反馈，不切换控制模式）。

运行：python scripts/8_joint_position_fluctuation.py --duration 60 --rate 500 --band 20 100
离线演示：python scripts/8_joint_position_fluctuation.py --demo --duration 10

先将机械臂置于所需静止工况并可靠支撑。本程序不提供位置保持或重力补偿，
不要与另一个占用同一通信接口的控制程序同时运行。
SDK Python 接口未保证暴露采样时间/帧序号：主机读取频率不是实际反馈频率；
频谱仅为缓存读取序列的估计，不能据此排除高频机械振动或确认谐振。
原始数据不滤波，统计包含漂移。PSD 使用去均值、Hann 窗和 Welch 平均。
"""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time

import numpy as np
from scipy.signal import welch


def fft_amplitude(values):
    """去均值、周期 Hann 窗、单边峰值幅度；校正窗的相干增益。

    落在 FFT 频点上的稳定正弦峰值等于其角度振幅；非整周期、瞬态和
    宽带噪声不能将单频点幅度直接解释为真实运动振幅。
    """
    n = len(values)
    window = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)
    amplitude = np.abs(np.fft.rfft((values - np.mean(values)) * window)) / window.sum()
    amplitude[1:] *= 2
    if n % 2 == 0:
        amplitude[-1] /= 2
    return amplitude


def analyze(t, q, band, segment_seconds=4.0):
    """q 单位 rad；时域统计用原始值，频谱用主机时间轻微重采样后的值。"""
    t, q = np.asarray(t), np.asarray(q)
    if len(t) < 16 or len(t) != len(q) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(t)):
        raise ValueError('有效样本不足 16 个或位置包含非有限值')
    dt = np.diff(t)
    if np.any(dt <= 0):
        raise ValueError('时间必须严格递增')
    fs = (len(t) - 1) / (t[-1] - t[0])
    jitter = float(np.std(dt) / np.mean(dt))
    mean = np.mean(q)
    result = dict(samples=len(q), mean_deg=float(np.rad2deg(mean)),
                  std_deg=float(np.rad2deg(np.std(q))),
                  peak_to_peak_deg=float(np.rad2deg(np.ptp(q))),
                  p99_p1_deg=float(np.rad2deg(np.percentile(q, 99) - np.percentile(q, 1))),
                  host_read_rate_hz=float(fs), interval_jitter_ratio=jitter,
                  max_interval_ms=float(np.max(dt) * 1000),
                  unchanged_position_fraction=float(np.mean(np.diff(q) == 0)),
                  band_rms_deg=None, peak_frequency_hz=None, psd_resolution_hz=None,
                  spectrum_status='主机采样间隔不均匀，跳过频谱')
    # 在异常时间间隔处分段；只在连续片段内插值，不跨缺口或拼接位置。
    period = float(np.median(dt))
    fs = 1 / period
    boundaries = np.flatnonzero((dt > 2 * period) | (dt < 0.5 * period)) + 1
    blocks = np.split(np.arange(len(t)), boundaries)
    nperseg = min(len(t), max(16, int(round(segment_seconds * fs))))
    window_psds = []
    window_amplitudes = []
    used = np.zeros(len(t), dtype=bool)
    for block in blocks:
        for offset in range(0, len(block) - nperseg + 1, nperseg // 2):
            idx = block[offset:offset + nperseg]
            wt = t[idx]
            intervals = np.diff(wt)
            if np.std(intervals) / np.mean(intervals) > 0.10:
                continue
            # 共同频率网格；不外推窗口终点。
            grid = wt[0] + np.arange(nperseg) * period
            if grid[-1] > wt[-1] + period * 0.1:
                continue
            residual = np.interp(grid, wt, np.rad2deg(q[idx] - mean))
            f, power = welch(residual, fs=fs, window='hann', nperseg=nperseg,
                             noverlap=0, detrend='constant', scaling='density')
            window_psds.append(power)
            window_amplitudes.append(fft_amplitude(residual))
            used[idx] = True
    result.update(spectrum_windows=len(window_psds), timing_breaks=len(boundaries),
                  spectrum_sample_coverage=float(np.mean(used)), spectrum_grid_hz=fs)
    if not window_psds:
        result['spectrum_status'] = '没有足够长且采样均匀的连续窗口，跳过频谱'
        return result, np.array([]), np.array([])
    psd = np.mean(window_psds, axis=0)
    # 各连续窗口幅值平方平均再开方；不拼接缺口，不平均复数相位。
    result['fft_amplitude_deg'] = np.sqrt(np.mean(np.square(window_amplitudes), axis=0)).tolist()
    df = float(f[1] - f[0])
    result['psd_resolution_hz'] = df
    result['spectrum_status'] = (f'连续窗口 {len(window_psds)} 个，样本覆盖 {np.mean(used):.1%}；'
                                 '仅为主机缓存读取序列估计，真实反馈带宽未知')
    # 常量信号没有有意义的主峰；主峰搜索排除直流。
    if np.ptp(q) > 0 and np.max(psd[1:]) > 0:
        result['peak_frequency_hz'] = float(f[1 + np.argmax(psd[1:])])
    lo, hi = band
    if hi > 0.4 * fs:
        result['spectrum_status'] += '；频带上限超过读取率的 40%，不计算频带 RMS'
    elif hi - lo < 2 * df:
        result['spectrum_status'] += '；频带过窄，需要更长分段'
    else:
        # 边界插值后积分，避免把频带外的频点计算在内。
        interior = f[(f > lo) & (f < hi)]
        bf = np.r_[lo, interior, hi]
        bp = np.interp(bf, f, psd)
        result['band_rms_deg'] = float(np.sqrt(np.sum(np.diff(bf) * (bp[1:] + bp[:-1]) / 2)))
    return result, f, psd


def validate_position(q, v, torque, joint):
    """位置是测量必需项；辅助字段不可用不应阻止位置统计。"""
    if not np.isfinite(q) or abs(q) >= 999:
        raise RuntimeError(
            f'J{joint} 位置反馈无效：position={q!r} rad, '
            f'velocity={v!r}, torque={torque!r}；'
            'SDK 初始位置为 999，可能尚未收到有效位置反馈')


def capture(robot, duration, rate, settle, writer):
    """立即复制每个关节的状态字段，避免长期持有 SDK 的可变状态对象。"""
    rows = []
    start = time.perf_counter()
    deadline = start
    end = start + settle + duration
    error = None
    auxiliary_warned = set()
    warming_warned = set()
    announced = False
    print(f'预热查询 {settle:g} 秒，随后采集 {duration:g} 秒…')
    try:
        while time.perf_counter() < end:
            robot.send_get_motor_state_cmd()
            # 给异步反馈一个查询周期；不把它当成新帧已到达的保证。
            deadline += 1 / rate
            time.sleep(max(0, deadline - time.perf_counter()))
            if time.perf_counter() > deadline + 1 / rate:
                deadline = time.perf_counter()  # 不突发补发过期查询
            for j in range(robot.motor_count):
                before = time.perf_counter()
                state = robot.Motors[j].get_motor_state()
                if state is None:
                    raise RuntimeError(f'J{j + 1} 无状态反馈')
                if state.fw_version.data32 == 0:
                    raise RuntimeError(f'J{j + 1} 未连接，不能将默认零值作为测量结果')
                q, v, torque = float(state.position), float(state.velocity), float(state.torque)
                fault, mode = int(state.fault), int(state.mode)
                stamp = str(getattr(state, 'time', ''))
                after = time.perf_counter()
                elapsed = (before + after) / 2 - start - settle
                if fault:
                    raise RuntimeError(f'J{j + 1} 故障码 0x{fault:X}，终止采集')
                try:
                    validate_position(q, v, torque, j + 1)
                except RuntimeError as exc:
                    if elapsed >= 0:
                        raise
                    if j not in warming_warned:
                        print(f'预热等待：{exc}')
                        warming_warned.add(j)
                    continue
                if elapsed >= 0:
                    if not announced:
                        print('开始正式采集，请保持静止；结束后输出统计。')
                        announced = True
                    if (not np.isfinite(v) or not np.isfinite(torque)) and j not in auxiliary_warned:
                        print(f'J{j + 1} 辅助反馈不可用：velocity={v!r}, torque={torque!r}；继续测量有效位置')
                        auxiliary_warned.add(j)
                    row = (elapsed, j + 1, q, v, torque, fault, mode, stamp)
                    writer.writerow(row)
                    rows.append(row)
    except KeyboardInterrupt:
        error = '用户中断，已保留采集数据'
    except Exception as exc:
        error = str(exc)
    return rows, error


def demo(duration, rate):
    rng = np.random.default_rng(8)
    t = np.arange(0, duration, 1 / rate)
    rows = []
    for instant in t:
        for j in range(6):
            q = np.deg2rad(10 * j + 0.01 * np.sin(2 * np.pi * 40 * instant)
                          + rng.normal(0, 0.001))
            rows.append((float(instant), j + 1, q, 0, 0, 0, 0, ''))
    return rows


def save_results(rows, output, args, error):
    summaries, spectra, traces = [], [], []
    for joint in sorted({r[1] for r in rows}):
        selected = [r for r in rows if r[1] == joint]
        t = np.array([r[0] for r in selected])
        q = np.array([r[2] for r in selected])
        try:
            result, f, psd = analyze(t, q, args.band, args.segment_seconds)
        except ValueError as exc:
            summaries.append(dict(joint=joint, error=str(exc)))
            continue
        amplitude = np.asarray(result.pop('fft_amplitude_deg', []))
        result['joint'] = joint
        summaries.append(result)
        spectra.extend(zip([joint] * len(f), f, psd))
        traces.append((joint, t, np.rad2deg(q - np.mean(q)), f, psd, amplitude))
    report = dict(settings=vars(args), acquisition_error=error, joints=summaries,
                  note='真实反馈更新率和抗混叠特性未知；相同位置比例不等于重复帧比例。'
                       '频谱是主机读取序列估计，不是硬件采样频谱。')
    (output / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    fields = ['joint', 'std_deg', 'peak_to_peak_deg', 'p99_p1_deg', 'band_rms_deg',
              'peak_frequency_hz', 'host_read_rate_hz', 'spectrum_status', 'error']
    with (output / 'summary.csv').open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(summaries)
    with (output / 'psd.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['joint', 'frequency_hz', 'psd_deg2_per_hz'])
        writer.writerows(spectra)
    with (output / 'fft.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['joint', 'frequency_hz', 'window_rms_peak_amplitude_deg'])
        for joint, _, _, f, _, amplitude in traces:
            writer.writerows(zip([joint] * len(f), f, amplitude))
    print('\n关节    标准差(°)    峰峰值(°)    P99-P1(°)   频带RMS(°)   主峰(Hz)')
    for result in summaries:
        values = [result.get(key) for key in fields[1:6]]
        print(f"J{result['joint']:<3} " + ' '.join(f'{v:12.6g}' if v is not None else f'{"N/A":>12}' for v in values))
        print('     ' + result.get('spectrum_status', result.get('error', '')))
    if args.no_plot or not traces:
        return
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('未安装 matplotlib，已保存 CSV/JSON，跳过图片。')
        return
    fig, axes = plt.subplots(len(traces), 3, figsize=(18, 2.8 * len(traces)), squeeze=False)
    for axes_row, (joint, t, residual, f, psd, amplitude) in zip(axes, traces):
        axes_row[0].plot(t, residual, linewidth=0.6)
        axes_row[0].set(xlabel='Host time (s)', ylabel=f'J{joint} residual (deg)')
        if len(f):
            axes_row[1].plot(f[1:], amplitude[1:], linewidth=0.7)
            axes_row[1].set_ylim(bottom=0)
            if np.any(psd[1:] > 0):
                axes_row[2].semilogy(f[1:], np.maximum(psd[1:], np.finfo(float).tiny))
            else:
                axes_row[2].text(0.5, 0.5, 'Constant position: PSD = 0',
                                 transform=axes_row[2].transAxes, ha='center')
            for ax in axes_row[1:]:
                ax.axvspan(*args.band, alpha=0.15)
        axes_row[1].set(xlabel='Frequency (Hz)', ylabel='FFT amplitude (deg)',
                       title=f'J{joint}: window RMS of peak amplitudes')
        axes_row[2].set(xlabel='Frequency (Hz)', ylabel='PSD (deg^2/Hz)')
        for ax in axes_row:
            ax.grid(alpha=0.3)
    fig.suptitle('Host-read position fluctuation (feedback bandwidth unverified)')
    fig.tight_layout()
    fig.savefig(output / 'fluctuation.png', dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--duration', type=float, default=60, help='采集秒数，默认 60')
    parser.add_argument('--rate', type=float, default=500, help='主机查询目标 Hz，非实际反馈频率')
    parser.add_argument('--settle', type=float, default=3, help='采集前查询预热秒数')
    parser.add_argument('--band', type=float, nargs=2, default=[20, 100], metavar=('LOW', 'HIGH'))
    parser.add_argument('--segment-seconds', type=float, default=4, help='Welch 分段秒数')
    parser.add_argument('--config', help='Panthera YAML 路径；默认使用 Leader.yaml')
    parser.add_argument('--output', help='输出目录；目录必须不存在，避免覆盖')
    parser.add_argument('--demo', action='store_true', help='合成 40 Hz 信号，不连接硬件')
    parser.add_argument('--input', help='重新分析已保存的 raw.csv，不连接硬件')
    parser.add_argument('--no-plot', action='store_true', help='不生成 PNG')
    args = parser.parse_args()
    if args.input and args.demo:
        parser.error('--input 与 --demo 不能同时使用')
    numbers = [args.duration, args.rate, args.settle, args.segment_seconds, *args.band]
    if (not all(np.isfinite(numbers)) or min(args.duration, args.rate, args.segment_seconds) <= 0
            or args.settle < 0 or not 0 <= args.band[0] < args.band[1]):
        parser.error('时间/频率须为有限正数，settle >= 0，频带须满足 0 <= LOW < HIGH')
    output = Path(args.output) if args.output else Path(__file__).resolve().parent / 'position_fluctuation' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True, exist_ok=False)
    print(f'输出目录：{output}\n只查询反馈，不发送位置保持、运动或刹车命令。')
    print('注意：主机读取率不等于真实反馈率；频谱仅供初步排查。')
    error = None
    with (output / 'raw.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['host_time_s', 'joint', 'position_rad', 'velocity_rad_s',
                         'feedback_torque', 'fault', 'mode', 'sdk_time_raw'])
        if args.input:
            with Path(args.input).open(newline='') as source:
                rows = [(float(r['host_time_s']), int(r['joint']), float(r['position_rad']),
                         float(r['velocity_rad_s']), float(r['feedback_torque']),
                         int(r['fault']), int(r['mode']), r.get('sdk_time_raw', ''))
                        for r in csv.DictReader(source)]
            writer.writerows(rows)
        elif args.demo:
            rows = demo(args.duration, args.rate)
            writer.writerows(rows)
        else:
            from Panthera_lib import Panthera
            robot = Panthera(config_path=args.config)
            rows, error = capture(robot, args.duration, args.rate, args.settle, writer)
    if error:
        print(f'采集结束：{error}')
    save_results(rows, output, args, error)
    print(f'结果已保存：{output}')
    return 1 if error else 0


if __name__ == '__main__':
    raise SystemExit(main())
