# -*- coding: utf-8 -*-
"""按会话对比 1.5 代和 2 代的关节曲线。不写 --session 时处理 runs 下全部会话。

示例:
  python plot_compare.py
  python plot_compare.py --session nrt_single_speed50
"""
from __future__ import print_function

import argparse
import json
import math
import os
import sys

import motion_common

V_ON = 0.05
V_OFF = 0.03
HOLD_S = 0.8
RESAMPLE_N = 201
RAD_TO_DEG = 180.0 / math.pi

PART_LABEL = {"left": "左臂", "right": "右臂", "body": "躯干"}
GENERATIONS = ("1.5", "2")
JOINT_COLORS = (
    "#c45c26",
    "#1f4e4a",
    "#2a4a7a",
    "#8a6a12",
    "#6b3fa0",
    "#1d6a8a",
    "#8a3048",
)


def read_csv(path):
    with open(path, "r", encoding="utf-8") as handle:
        header = handle.readline().strip().split(",")
        columns = {name: [] for name in header}
        for line in handle:
            line = line.strip()
            if not line:
                continue
            cells = line.split(",")
            for name, cell in zip(header, cells):
                columns[name].append(float(cell))
    times = columns["t_sec"]
    run = {"t": times}
    for part in motion_common.PARTS:
        names = ["{}_j{}".format(part, i) for i in range(1, motion_common.DOF[part] + 1)]
        if not all(name in columns for name in names):
            continue
        series = []
        for index in range(len(times)):
            series.append(tuple(columns[name][index] for name in names))
        run[part] = series
    return run


def joint_speed(times, samples):
    speed = [0.0] * len(times)
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 1e-4 or dt > 0.2:
            speed[i] = speed[i - 1]
            continue
        peak = 0.0
        for prev, curr in zip(samples[i - 1], samples[i]):
            peak = max(peak, abs(curr - prev) / dt)
        speed[i] = peak
    return speed


def part_window(run, part):
    times = run["t"]
    samples = run[part]
    if len(times) < 3:
        return None
    bounds = motion_common.motion_bounds(
        times, joint_speed(times, samples), V_ON, V_OFF, HOLD_S)
    if bounds is None:
        return None
    start, end = bounds
    return {
        "t0": times[start],
        "t1": times[end],
        "duration": times[end] - times[start],
        "times": times[start:end + 1],
        "samples": samples[start:end + 1],
    }


def part_window_motion(run, part):
    """曲线对比用窗口：优先停稳段；否则退回首超阈～末次显著运动（与同代模式对比一致）。"""
    window = part_window(run, part)
    if window is not None:
        return window
    times = run.get("t") or []
    samples = run.get(part)
    if samples is None or len(times) < 2:
        return None
    speed = joint_speed(times, samples)
    start = None
    for index, value in enumerate(speed):
        if value > V_ON:
            start = index
            break
    if start is None:
        return None
    end = len(speed) - 1
    for index in range(len(speed) - 1, start, -1):
        if speed[index] > V_OFF:
            end = index
            break
    if end <= start:
        end = min(start + 1, len(times) - 1)
    return {
        "t0": times[start],
        "t1": times[end],
        "duration": times[end] - times[start],
        "times": times[start:end + 1],
        "samples": samples[start:end + 1],
    }


def interpolate_at_time(xs, ys, t):
    if not xs:
        return None
    if t <= xs[0]:
        return ys[0]
    if t >= xs[-1]:
        return ys[-1]
    for index in range(1, len(xs)):
        if xs[index] >= t:
            span = xs[index] - xs[index - 1]
            if span <= 1e-9:
                return ys[index]
            ratio = (t - xs[index - 1]) / span
            return ys[index - 1] * (1.0 - ratio) + ys[index] * ratio
    return ys[-1]


def cumulative_path_time(window):
    times = window["times"]
    samples = window["samples"]
    t0 = times[0]
    xs = [times[i] - t0 for i in range(len(times))]
    ys = [0.0]
    for index in range(1, len(samples)):
        dist_sq = 0.0
        for prev, curr in zip(samples[index - 1], samples[index]):
            delta = curr - prev
            dist_sq += delta * delta
        ys.append(ys[-1] + math.sqrt(dist_sq))
    ys = [value * RAD_TO_DEG for value in ys]
    return xs, ys


def peak_speed_time(window):
    times = window["times"]
    samples = window["samples"]
    t0 = times[0]
    xs = [times[i] - t0 for i in range(len(times))]
    matrix = joint_speed_matrix(times, samples)
    ys = [max(row) * RAD_TO_DEG if row else 0.0 for row in matrix]
    return xs, ys


def lines_two_gens_same_time(runs, part, kind, grid_n=280):
    """同一横轴时间 (s)，两代各一条线。"""
    raw = {}
    max_t = 0.0
    for generation in GENERATIONS:
        run = runs.get(generation)
        if run is None or part not in run:
            continue
        window = part_window_motion(run, part)
        if window is None:
            continue
        if kind == "position_path":
            xs, ys = cumulative_path_time(window)
        else:
            xs, ys = peak_speed_time(window)
        if len(xs) < 2:
            continue
        raw[generation] = (xs, ys)
        max_t = max(max_t, xs[-1])
    if not raw:
        return []
    if max_t <= 1e-6:
        grid = [0.0]
    else:
        grid = [max_t * index / float(grid_n - 1) for index in range(grid_n)]
    lines = []
    for generation in GENERATIONS:
        if generation not in raw:
            continue
        xs, ys = raw[generation]
        interp = []
        for tick in grid:
            value = interpolate_at_time(xs, ys, tick)
            interp.append(0.0 if value is None else value)
        lines.append({
            "name": "1.5 代" if generation == "1.5" else "2 代",
            "color": GEN_COLOR[generation],
            "dash": generation == "2",
            "xs": grid,
            "ys": interp,
        })
    return lines


def is_gen_main_chart(name):
    return (
        name.startswith("gens_compare_position_")
        or name.startswith("gens_compare_velocity_")
        or name.startswith("overview_scorecard")
        or name.startswith("overview_duration")
    )


def gen_chart_sort_key(path):
    name = os.path.basename(path)
    if name.startswith("gens_compare_position_"):
        return (0, name)
    if name.startswith("gens_compare_velocity_"):
        return (1, name)
    if name.startswith("overview_scorecard"):
        return (2, name)
    if name.startswith("overview_duration"):
        return (3, name)
    return (9, name)


def record_parts_from_runs(runs_dir, runs):
    """只画 meta.json 里声明的部件，避免右臂任务却展示全身。"""
    parts = []
    seen = set()
    for generation in GENERATIONS:
        meta_path = os.path.join(runs_dir, generation, "meta.json")
        if not os.path.isfile(meta_path):
            continue
        try:
            with open(meta_path, "r", encoding="utf-8") as handle:
                meta = json.load(handle)
        except (OSError, ValueError):
            continue
        for part in meta.get("parts") or []:
            if part in motion_common.PARTS and part not in seen:
                seen.add(part)
                parts.append(part)
    if parts:
        return parts
    return active_parts(runs)


def write_gen_main_charts(out_dir, runs, parts, title):
    """主对比：位置/速度各一张图，统一时间轴，实线 1.5、虚线 2 代。"""
    written = []
    cap_base = "同一开始时刻起算的时间 (s)。绿实线 1.5 代，蓝虚线 2 代。"
    for part in parts:
        plabel = PART_LABEL[part]
        pos_lines = lines_two_gens_same_time(runs, part, "position_path")
        if len(pos_lines) >= 1:
            path = os.path.join(out_dir, "gens_compare_position_{}.svg".format(part))
            if write_svg(
                    path,
                    title + " · " + plabel + " · 位置对比（单图双线）",
                    "关节空间累计位移 (°)",
                    pos_lines,
                    xlabel="时间 (s)",
                    caption=cap_base + " 纵轴为沿该臂关节轨迹已走过的角度弧长。"):
                written.append(path)
        vel_lines = lines_two_gens_same_time(runs, part, "velocity_peak")
        if len(vel_lines) >= 1:
            path = os.path.join(out_dir, "gens_compare_velocity_{}.svg".format(part))
            if write_svg(
                    path,
                    title + " · " + plabel + " · 速度对比（单图双线）",
                    "七轴峰值转速 (°/s)",
                    vel_lines,
                    xlabel="时间 (s)",
                    caption=cap_base + " 纵轴为各时刻七关节中转速最大的那一轴。"):
                written.append(path)
    return written


def smooth3(values):
    if len(values) < 3:
        return list(values)
    out = [values[0]]
    for i in range(1, len(values) - 1):
        out.append((values[i - 1] + values[i] + values[i + 1]) / 3.0)
    out.append(values[-1])
    return out


def deriv(step, values):
    out = [0.0] * len(values)
    if len(values) < 2 or step <= 0:
        return out
    for i in range(1, len(values) - 1):
        out[i] = (values[i + 1] - values[i - 1]) / (2.0 * step)
    out[0] = out[1]
    out[-1] = out[-2]
    return out


def resample_path(samples, count):
    if len(samples) < 2:
        return None
    progress = [0.0]
    for i in range(1, len(samples)):
        dist_sq = 0.0
        for prev, curr in zip(samples[i - 1], samples[i]):
            delta = curr - prev
            dist_sq += delta * delta
        progress.append(progress[-1] + math.sqrt(dist_sq))
    total = progress[-1]
    if total < 1e-6:
        return None
    grid = []
    cursor = 0
    last = len(samples) - 1
    for k in range(count):
        target = total * k / float(count - 1)
        while cursor < last and progress[cursor + 1] < target:
            cursor += 1
        if cursor >= last or progress[cursor + 1] <= progress[cursor]:
            grid.append(samples[last])
            continue
        ratio = (target - progress[cursor]) / (progress[cursor + 1] - progress[cursor])
        grid.append(tuple(
            samples[cursor][d] + ratio * (samples[cursor + 1][d] - samples[cursor][d])
            for d in range(len(samples[cursor]))
        ))
    return grid


def jerk_rms(samples, duration):
    """在统一时长上对路径对齐后的关节做加加速度 RMS，单位 rad/s³。"""
    if not samples or duration <= 1e-3 or len(samples) < 8:
        return None
    step = duration / float(len(samples) - 1)
    total = 0.0
    count = 0
    dof = len(samples[0])
    for joint in range(dof):
        position = smooth3([samples[i][joint] for i in range(len(samples))])
        velocity = deriv(step, position)
        accel = deriv(step, velocity)
        jerk = deriv(step, accel)
        for value in jerk[3:-3]:
            total += value * value
            count += 1
    if count == 0:
        return None
    return math.sqrt(total / float(count))


def stability(window_a, window_b):
    """用 1.5 代的用时做同一把时间尺，只比路径形状上的抖动。"""
    if window_a is None or window_b is None:
        return None, None
    duration = window_a["duration"]
    grid_a = resample_path(window_a["samples"], RESAMPLE_N)
    grid_b = resample_path(window_b["samples"], RESAMPLE_N)
    if grid_a is None or grid_b is None or duration <= 1e-3:
        return None, None
    return jerk_rms(grid_a, duration), jerk_rms(grid_b, duration)


def active_parts(runs):
    found = []
    for part in motion_common.PARTS:
        for generation in GENERATIONS:
            run = runs.get(generation)
            if run is not None and part in run:
                found.append(part)
                break
    return found


def joint_speed_matrix(times, samples):
    """每个采样点各关节绝对转速 (rad/s)。"""
    rows = []
    for i in range(len(times)):
        if i == 0:
            rows.append([0.0] * len(samples[0]))
            continue
        dt = times[i] - times[i - 1]
        if dt <= 1e-4 or dt > 0.2:
            rows.append(list(rows[-1]))
            continue
        row = []
        for prev, curr in zip(samples[i - 1], samples[i]):
            row.append(abs(curr - prev) / dt)
        rows.append(row)
    return rows


def peak_speed_deg_from_window(window):
    matrix = joint_speed_matrix(window["times"], window["samples"])
    return [max(row) * RAD_TO_DEG if row else 0.0 for row in matrix]


def progress_samples(window, count=101):
    """关节空间弧长进度 0–100 上的峰值转速 (°/s)。"""
    samples = window["samples"]
    if len(samples) < 2:
        return None, None
    lengths = [0.0]
    for i in range(1, len(samples)):
        dist = 0.0
        for prev, curr in zip(samples[i - 1], samples[i]):
            delta = curr - prev
            dist += delta * delta
        lengths.append(lengths[-1] + math.sqrt(dist))
    total = lengths[-1]
    if total < 1e-6:
        return None, None
    speeds = peak_speed_deg_from_window(window)
    xs, ys = [], []
    cursor = 0
    for k in range(count):
        target = total * k / float(count - 1)
        while cursor < len(lengths) - 2 and lengths[cursor + 1] < target:
            cursor += 1
        seg = lengths[cursor + 1] - lengths[cursor]
        if seg <= 1e-9:
            ratio = 0.0
        else:
            ratio = (target - lengths[cursor]) / seg
        ys.append(speeds[cursor] * (1.0 - ratio) + speeds[cursor + 1] * ratio)
        xs.append(100.0 * k / float(count - 1))
    return xs, ys


def interpolate_progress(xs, ys, target):
    if not xs:
        return None
    if target <= xs[0]:
        return ys[0]
    if target >= xs[-1]:
        return ys[-1]
    for i in range(1, len(xs)):
        if xs[i] >= target:
            span = xs[i] - xs[i - 1]
            if span <= 1e-9:
                return ys[i]
            ratio = (target - xs[i - 1]) / span
            return ys[i - 1] * (1.0 - ratio) + ys[i] * ratio
    return ys[-1]


def time_at_progress(window, target_pct=50.0):
    samples = window["samples"]
    if len(samples) < 2:
        return None
    lengths = [0.0]
    for i in range(1, len(samples)):
        dist = 0.0
        for prev, curr in zip(samples[i - 1], samples[i]):
            delta = curr - prev
            dist += delta * delta
        lengths.append(lengths[-1] + math.sqrt(dist))
    total = lengths[-1]
    if total < 1e-6:
        return None
    want = total * target_pct / 100.0
    times = window["times"]
    t0 = times[0]
    for i in range(1, len(lengths)):
        if lengths[i] >= want:
            seg = lengths[i] - lengths[i - 1]
            if seg <= 1e-9:
                return times[i] - t0
            ratio = (want - lengths[i - 1]) / seg
            return times[i - 1] + ratio * (times[i] - times[i - 1]) - t0
    return times[-1] - t0


def settle_speed_rms(window, tail_s=0.5):
    speeds = peak_speed_deg_from_window(window)
    times = window["times"]
    if len(times) < 3:
        return None
    end = times[-1]
    start = end - tail_s
    picked = []
    for index, tick in enumerate(times):
        if tick >= start:
            picked.append(speeds[index])
    if len(picked) < 2:
        return None
    mean = sum(picked) / float(len(picked))
    return math.sqrt(sum((value - mean) ** 2 for value in picked) / float(len(picked)))


def write_overview_duration(path, runs, parts, title):
    durations = {}
    for part in parts:
        durations[part] = {}
        for generation in GENERATIONS:
            run = runs.get(generation)
            window = None if run is None or part not in run else part_window(run, part)
            durations[part][generation] = None if window is None else window["duration"]
    width, height = 720, 280
    left, bar_w, gap = 80, 48, 24
    max_v = 0.1
    for part in parts:
        for generation in GENERATIONS:
            value = durations[part].get(generation)
            if value is not None:
                max_v = max(max_v, value)
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}">'.format(width, height),
        '<rect width="100%" height="100%" fill="#f7f4ee"/>',
        '<text x="24" y="28" font-size="16" font-family="Microsoft YaHei, sans-serif">{}</text>'.format(
            xml_text(title)),
    ]
    base_y = 220
    scale = 150.0 / max_v
    x0 = left
    for part in parts:
        for generation in GENERATIONS:
            value = durations[part].get(generation)
            h = 0.0 if value is None else value * scale
            color = GEN_COLOR[generation]
            lines.append(
                '<rect x="{:.0f}" y="{:.0f}" width="{}" height="{:.0f}" fill="{}" opacity="0.9"/>'.format(
                    x0, base_y - h, bar_w, h, color))
            label = PART_LABEL[part] + (" 1.5" if generation == "1.5" else " 2")
            lines.append(
                '<text x="{:.0f}" y="248" text-anchor="middle" font-size="11" '
                'font-family="Microsoft YaHei, sans-serif">{}</text>'.format(
                    x0 + bar_w / 2, xml_text(label)))
            if value is not None:
                lines.append(
                    '<text x="{:.0f}" y="{:.0f}" text-anchor="middle" font-size="11" '
                    'font-family="sans-serif">{:.2f}s</text>'.format(
                        x0 + bar_w / 2, base_y - h - 6, value))
            x0 += bar_w + gap
    for part in parts:
        d15 = durations[part].get("1.5")
        d2 = durations[part].get("2")
        if d15 is None or d2 is None or d15 < 1e-6:
            continue
        improvement = pct(d15, d2)
        note = compare_words(d15, d2, "2代用时更短", "2代用时更长")
        lines.append(
            '<text x="24" y="268" font-size="12" font-family="Microsoft YaHei, sans-serif" '
            'fill="#5c564c">柱越高用时越长。绿 1.5 代，蓝 2 代。{}（{}）相对 1.5 节约。</text>'.format(
                PART_LABEL[part], note))
        break
    else:
        lines.append(
            '<text x="24" y="268" font-size="12" font-family="Microsoft YaHei, sans-serif" '
            'fill="#5c564c">柱越高用时越长。绿 1.5 代，蓝 2 代。</text>')
    lines.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines))
    return True


def write_progress_chart(path, runs, part, title, delta=False):
    lines = []
    if delta:
        wa = None
        wb = None
        run_a = runs.get("1.5")
        run_b = runs.get("2")
        if run_a is not None and part in run_a:
            wa = part_window(run_a, part)
        if run_b is not None and part in run_b:
            wb = part_window(run_b, part)
        if wa is None or wb is None:
            return False
        xa, ya = progress_samples(wa)
        xb, yb = progress_samples(wb)
        if xa is None:
            return False
        xs = xa
        ys = []
        for x in xs:
            y1 = interpolate_progress(xa, ya, x)
            y2 = interpolate_progress(xb, yb, x)
            if y1 is None or y2 is None:
                ys.append(0.0)
            else:
                ys.append(y2 - y1)
        lines.append({
            "name": "2代减1.5代 (°/s)",
            "color": "#8a3048",
            "dash": False,
            "xs": xs,
            "ys": ys,
        })
        ylabel = "2代 − 1.5代 (°/s)"
        caption = (
            "横轴：关节空间路径完成了百分之几。纵轴：同一路径位置处 2 代比 1.5 代的瞬时转速差。"
            "曲线在 0 上方表示 2 代此处转得更快；在 0 下方表示 1.5 代更快。"
            "（不是用时差，是「走到同一路径点」时的转速对比。）")
    else:
        for generation in GENERATIONS:
            run = runs.get(generation)
            if run is None or part not in run:
                continue
            window = part_window(run, part)
            if window is None:
                continue
            xs, ys = progress_samples(window)
            if xs is None:
                continue
            lines.append({
                "name": "1.5 代" if generation == "1.5" else "2 代",
                "color": GEN_COLOR[generation],
                "dash": generation == "2",
                "xs": xs,
                "ys": ys,
            })
        if len(lines) < 1:
            return False
        ylabel = "各轴合成峰值转速 (°/s)"
        caption = (
            "横轴：路径进度 0–100%。纵轴：该时刻 7 个关节里转速最大的那一轴（度/秒）。"
            "两条线叠在一起看，可看出整段谁在飙转速、谁在保守巡航。")
    return write_svg(
        path, title, ylabel, lines, xlabel="路径进度 (%)", caption=caption)


def load_runs(runs_dir):
    found = {}
    missing = []
    for generation in GENERATIONS:
        path = os.path.join(runs_dir, generation, "joints.csv")
        if os.path.isfile(path):
            found[generation] = read_csv(path)
        else:
            missing.append(path)
    return found, missing


def series_xy(window, joint, velocity):
    times = window["times"]
    samples = window["samples"]
    t0 = times[0]
    xs = []
    ys = []
    if not velocity:
        for i, sample in enumerate(samples):
            xs.append(times[i] - t0)
            ys.append(sample[joint])
        return xs, ys
    xs.append(0.0)
    ys.append(0.0)
    for i in range(1, len(samples)):
        dt = times[i] - times[i - 1]
        speed = 0.0
        if dt > 1e-4:
            speed = (samples[i][joint] - samples[i - 1][joint]) / dt
        xs.append(times[i] - t0)
        ys.append(speed)
    return xs, ys


def xml_text(text):
    return (str(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def nice_ticks(low, high, count):
    if high <= low:
        high = low + 1.0
    span = high - low
    step = span / float(count)
    ticks = []
    for i in range(count + 1):
        ticks.append(low + step * i)
    return ticks


def axis_unit_suffix(axis_label):
    """从轴标题解析刻度后缀单位。"""
    label = str(axis_label or "")
    if "°/s" in label or "度/秒" in label or "deg/s" in label.lower():
        return "°/s", 2
    if "°" in label or "度" in label:
        return "°", 2
    if "%" in label:
        return "%", 1
    if "(s)" in label or "秒" in label or label.strip().endswith(" s"):
        return "s", 2
    return "", 3


def format_tick_with_unit(value, unit, decimals):
    text = ("{:." + str(int(decimals)) + "f}").format(value)
    if unit:
        return text + " " + unit
    return text


def write_svg(path, title, ylabel, lines, xlabel="时间 (s)", caption=None):
    width = 1000
    height = 520
    left, right, top, bottom = 88, 860, 42, 470
    xs = [x for line in lines for x in line["xs"]]
    ys = [y for line in lines for y in line["ys"]]
    if not xs:
        return False
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    if xmax <= xmin:
        xmax = xmin + 1.0
    pad = (ymax - ymin) * 0.08
    if pad < 1e-6:
        pad = 0.1
    ymin -= pad
    ymax += pad
    x_unit, x_dec = axis_unit_suffix(xlabel)
    y_unit, y_dec = axis_unit_suffix(ylabel)

    def px(x):
        return left + (x - xmin) / (xmax - xmin) * (right - left)

    def py(y):
        return bottom - (y - ymin) / (ymax - ymin) * (bottom - top)

    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">'.format(
            width, height, width, height),
        '<rect width="100%" height="100%" fill="#f7f4ee"/>',
        '<text x="72" y="26" font-size="16" font-family="sans-serif" fill="#1c1a17">{}</text>'.format(
            xml_text(title)),
        '<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#1c1a17" stroke-width="1"/>'.format(
            left, top, left, bottom),
        '<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#1c1a17" stroke-width="1"/>'.format(
            left, bottom, right, bottom),
    ]
    for tick in nice_ticks(xmin, xmax, 5):
        x = px(tick)
        parts.append('<line x1="{:.1f}" y1="{}" x2="{:.1f}" y2="{}" stroke="#d9d3c7"/>'.format(
            x, top, x, bottom))
        parts.append(
            '<text x="{:.1f}" y="{}" text-anchor="middle" font-size="11" '
            'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                x, bottom + 18, xml_text(format_tick_with_unit(tick, x_unit, x_dec))))
    for tick in nice_ticks(ymin, ymax, 4):
        y = py(tick)
        parts.append('<line x1="{}" y1="{:.1f}" x2="{}" y2="{:.1f}" stroke="#d9d3c7"/>'.format(
            left, y, right, y))
        parts.append(
            '<text x="{}" y="{:.1f}" text-anchor="end" font-size="11" '
            'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                left - 10, y + 4, xml_text(format_tick_with_unit(tick, y_unit, y_dec))))
    parts.append(
        '<text x="{}" y="{}" text-anchor="middle" font-size="13" font-family="Microsoft YaHei, sans-serif" '
        'fill="#1c1a17">{}</text>'.format((left + right) / 2, height - 18, xml_text(xlabel)))
    parts.append(
        '<text x="26" y="{}" transform="rotate(-90 26 {})" text-anchor="middle" font-size="13" '
        'font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            (top + bottom) / 2, (top + bottom) / 2, xml_text(ylabel)))
    for line in lines:
        if len(line["xs"]) < 2:
            continue
        points = " ".join("{:.1f},{:.1f}".format(px(x), py(y)) for x, y in zip(line["xs"], line["ys"]))
        dash = ' stroke-dasharray="6 4"' if line.get("dash") else ""
        parts.append(
            '<polyline fill="none" stroke="{}" stroke-width="1.4"{} points="{}"/>'.format(
                line["color"], dash, points))
    legend_x = 878
    legend_y = 48
    for line in lines:
        parts.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="{}" stroke-width="2"{}/>'.format(
            legend_x, legend_y, legend_x + 22, legend_y, line["color"],
            ' stroke-dasharray="6 4"' if line.get("dash") else ""))
        parts.append(
            '<text x="{}" y="{}" font-size="11" font-family="sans-serif" fill="#1c1a17">{}</text>'.format(
                legend_x + 28, legend_y + 4, xml_text(line["name"])))
        legend_y += 16
    if caption:
        parts.append(
            '<text x="72" y="{}" font-size="12" font-family="Microsoft YaHei, sans-serif" '
            'fill="#5c564c">{}</text>'.format(height - 10, xml_text(caption)))
    parts.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(parts))
    return True


JOINT_NAMES = {
    "left": ["肩偏航", "肩俯仰", "肘1", "肘2", "腕1", "腕2", "腕3"],
    "right": ["肩偏航", "肩俯仰", "肘1", "肘2", "腕1", "腕2", "腕3"],
    "body": ["腰1", "腰2", "腰3", "腰4", "颈", "头"],
}
GEN_COLOR = {"1.5": "#1f6b5a", "2": "#2458a8"}


def joint_label(part, index):
    names = JOINT_NAMES.get(part) or []
    if index < len(names):
        return "J{} {}".format(index + 1, names[index])
    return "J{}".format(index + 1)


def panel_lines(runs, part, joint, velocity):
    """一个关节两条线。纵轴用角度，相对起点，避免七个关节叠在一张图里。"""
    lines = []
    for generation in GENERATIONS:
        run = runs.get(generation)
        if run is None or part not in run:
            continue
        window = part_window_motion(run, part)
        if window is None:
            continue
        xs, ys = series_xy(window, joint, velocity)
        if ys and not velocity:
            origin = ys[0]
            ys = [value - origin for value in ys]
        ys = [value * RAD_TO_DEG for value in ys]
        lines.append({
            "name": "1.5 代" if generation == "1.5" else "2 代",
            "color": GEN_COLOR[generation],
            "dash": generation == "2",
            "xs": xs,
            "ys": ys,
        })
    return lines


def _speed_label(runs_dir):
    for generation in GENERATIONS:
        path = os.path.join(runs_dir, generation, "meta.json")
        if not os.path.isfile(path):
            continue
        try:
            with open(path, "r", encoding="utf-8") as handle:
                meta = json.load(handle)
            if meta.get("speed") is not None:
                return int(meta["speed"])
        except (OSError, ValueError):
            continue
    return 50


def write_joint_svg(path, title, ylabel, panels, caption):
    """每个关节一块小图，一块里只有 1.5 代实线和 2 代虚线。"""
    panels = [panel for panel in panels if panel["lines"]]
    if not panels:
        return False
    width = 1080
    left, right = 96, 1040
    panel_h = 168
    top0 = 52
    height = top0 + panel_h * len(panels) + 40
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">'.format(
            width, height, width, height),
        '<rect width="100%" height="100%" fill="#f7f4ee"/>',
        '<text x="24" y="28" font-size="18" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            xml_text(title)),
        '<line x1="150" y1="22" x2="182" y2="22" stroke="{}" stroke-width="3"/>'.format(GEN_COLOR["1.5"]),
        '<text x="188" y="27" font-size="13" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">1.5 代</text>',
        '<line x1="250" y1="22" x2="282" y2="22" stroke="{}" stroke-width="3" stroke-dasharray="7 4"/>'.format(
            GEN_COLOR["2"]),
        '<text x="288" y="27" font-size="13" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">2 代</text>',
    ]

    def ticks(low, high, count):
        if high <= low:
            high = low + 1.0
        step = (high - low) / float(count)
        return [low + step * i for i in range(count + 1)]

    xlabel = "时间 (s)"
    x_unit, x_dec = axis_unit_suffix(xlabel)
    y_unit, y_dec = axis_unit_suffix(ylabel)
    for index, panel in enumerate(panels):
        top = top0 + index * panel_h + 36
        bottom = top + 108
        xs = [x for line in panel["lines"] for x in line["xs"]]
        ys = [y for line in panel["lines"] for y in line["ys"]]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        if xmax <= xmin:
            xmax = xmin + 1.0
        pad = max((ymax - ymin) * 0.12, 0.5)
        ymin -= pad
        ymax += pad

        def px(x, xmin=xmin, xmax=xmax):
            return left + (x - xmin) / (xmax - xmin) * (right - left)

        def py(y, ymin=ymin, ymax=ymax, top=top, bottom=bottom):
            return bottom - (y - ymin) / (ymax - ymin) * (bottom - top)

        parts.append(
            '<text x="24" y="{}" font-size="14" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
                top - 12, xml_text(panel["name"])))
        parts.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#1c1a17" stroke-width="1"/>'.format(
            left, top, left, bottom))
        parts.append('<line x1="{}" y1="{}" x2="{}" y2="{}" stroke="#1c1a17" stroke-width="1"/>'.format(
            left, bottom, right, bottom))
        for tick in ticks(xmin, xmax, 4):
            x = px(tick)
            parts.append('<line x1="{:.1f}" y1="{}" x2="{:.1f}" y2="{}" stroke="#e4ddd2"/>'.format(
                x, top, x, bottom))
            if index == len(panels) - 1:
                parts.append(
                    '<text x="{:.1f}" y="{}" text-anchor="middle" font-size="11" '
                    'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                        x, bottom + 14, xml_text(format_tick_with_unit(tick, x_unit, x_dec))))
        for tick in ticks(ymin, ymax, 2):
            y = py(tick)
            parts.append('<line x1="{}" y1="{:.1f}" x2="{}" y2="{:.1f}" stroke="#e4ddd2"/>'.format(
                left, y, right, y))
            if index == 0:
                parts.append(
                    '<text x="{}" y="{:.1f}" text-anchor="end" font-size="11" '
                    'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                        left - 8, y + 4, xml_text(format_tick_with_unit(tick, y_unit, y_dec))))
        for line in panel["lines"]:
            if len(line["xs"]) < 2:
                continue
            points = " ".join(
                "{:.1f},{:.1f}".format(px(x), py(y)) for x, y in zip(line["xs"], line["ys"]))
            dash = ' stroke-dasharray="7 4"' if line.get("dash") else ""
            parts.append(
                '<polyline fill="none" stroke="{}" stroke-width="2.4"{} points="{}"/>'.format(
                    line["color"], dash, points))
    mid_y = top0 + panel_h * len(panels) * 0.55
    parts.append(
        '<text x="28" y="{:.0f}" transform="rotate(-90 28 {:.0f})" text-anchor="middle" '
        'font-size="13" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            mid_y, mid_y, xml_text(ylabel)))
    parts.append(
        '<text x="{:.0f}" y="{}" text-anchor="middle" font-size="13" '
        'font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            (left + right) / 2.0, height - 28, xml_text(xlabel)))
    parts.append(
        '<text x="24" y="{}" font-size="12" font-family="Microsoft YaHei, sans-serif" fill="#5c564c">{}</text>'.format(
            height - 10, xml_text(caption)))
    parts.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(parts))
    return True


def primary_compare_part(runs):
    """优先用右臂做一句话结论；没有则左臂、躯干。"""
    for part in ("right", "left", "body"):
        both = True
        for generation in GENERATIONS:
            run = runs.get(generation)
            if run is None or part not in run:
                both = False
                break
        if both:
            return part
    return None


def write_overview_scorecard(path, runs, title):
    """一页三指标：用时 / 顺滑(jerk) / 停稳，带百分比。"""
    part = primary_compare_part(runs)
    if part is None:
        return False
    run_a = runs.get("1.5")
    run_b = runs.get("2")
    w15 = part_window(run_a, part) if run_a is not None and part in run_a else None
    w2 = part_window(run_b, part) if run_b is not None and part in run_b else None
    if w15 is None or w2 is None:
        return False
    d15, d2 = w15["duration"], w2["duration"]
    j15, j2 = stability(w15, w2)
    s15 = settle_speed_rms(w15)
    s2 = settle_speed_rms(w2)
    cards = [
        ("完成用时", "{:.2f}s".format(d15), "{:.2f}s".format(d2),
         compare_words(d15, d2, "2代更快", "2代更慢"), "#1f6b5a", "#2458a8"),
        ("顺滑 jerk", fmt_num(j15, 1), fmt_num(j2, 1),
         compare_words(j15, j2, "2代更顺", "2代更颠"), "#1f6b5a", "#2458a8"),
        ("停稳波动", fmt_num(s15, 2), fmt_num(s2, 2),
         compare_words(s15, s2, "2代更稳", "2代更抖") if s15 and s2 else "还不能比",
         "#1f6b5a", "#2458a8"),
    ]
    width, height = 720, 220
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}">'.format(width, height),
        '<rect width="100%" height="100%" fill="#f0ebe3"/>',
        '<text x="24" y="28" font-size="16" font-family="Microsoft YaHei, sans-serif">{} · 结论（{}）</text>'.format(
            xml_text(title), xml_text(PART_LABEL[part])),
    ]
    x0 = 24
    card_w = 210
    for label, v15, v2, verdict, c15, c2 in cards:
        lines.append(
            '<rect x="{}" y="44" width="{}" height="148" rx="8" fill="#fff" stroke="#c8bfb0"/>'.format(
                x0, card_w))
        lines.append(
            '<text x="{}" y="68" font-size="13" font-family="Microsoft YaHei, sans-serif" '
            'fill="#5c564c">{}</text>'.format(x0 + 12, xml_text(label)))
        lines.append(
            '<text x="{}" y="96" font-size="12" fill="{}" font-family="Microsoft YaHei, sans-serif">'
            '1.5  {}</text>'.format(x0 + 12, c15, xml_text(v15)))
        lines.append(
            '<text x="{}" y="118" font-size="12" fill="{}" font-family="Microsoft YaHei, sans-serif">'
            '2代  {}</text>'.format(x0 + 12, c2, xml_text(v2)))
        lines.append(
            '<text x="{}" y="148" font-size="13" font-weight="bold" font-family="Microsoft YaHei, sans-serif" '
            'fill="#1c1a17">{}</text>'.format(x0 + 12, xml_text(verdict)))
        x0 += card_w + 16
    lines.append(
        '<text x="24" y="208" font-size="11" font-family="Microsoft YaHei, sans-serif" fill="#5c564c">'
        '百分比是相对 1.5 代：用时/jerk/停稳波动变小即为提升。下面柱图与曲线是同一套数据的展开。</text>')
    lines.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines))
    return True


def write_overview_charts(runs, out_dir, title_prefix):
    written = []
    parts = active_parts(runs)
    if not parts:
        return written
    prefix = title_prefix or "运动对比"
    score = os.path.join(out_dir, "overview_scorecard.svg")
    if write_overview_scorecard(score, runs, prefix):
        written.append(score)
    overview = os.path.join(out_dir, "overview_duration.svg")
    if write_overview_duration(overview, runs, parts, prefix + " · 完成用时（越少越快）"):
        written.append(overview)
    for part in parts:
        if part not in ("left", "right"):
            continue
        path = os.path.join(out_dir, "detail_overview_progress_{}.svg".format(part))
        if write_progress_chart(
                path, runs, part, prefix + " · " + PART_LABEL[part] + " 沿路径转速", False):
            written.append(path)
        path = os.path.join(out_dir, "detail_overview_delta_{}.svg".format(part))
        if write_progress_chart(
                path, runs, part, prefix + " · " + PART_LABEL[part] + " 同路径谁更快", True):
            written.append(path)
    return written


def plot_session(runs_dir, spec, out_dir):
    runs, missing = load_runs(runs_dir)
    title = spec.get("title") or spec.get("session") or "运动对比"
    speed = int(spec.get("speed") or _speed_label(runs_dir))
    parts = record_parts_from_runs(runs_dir, runs)
    written = write_gen_main_charts(out_dir, runs, parts, title)
    written.extend(write_overview_charts(runs, out_dir, title))
    written.extend(write_charts(runs, runs_dir, out_dir, speed, title))
    written.sort(key=gen_chart_sort_key)
    return written, runs, missing


def write_charts(runs, runs_dir, out_dir, speed=None, title_prefix=None):
    written = []
    if speed is None:
        speed = _speed_label(runs_dir)
    parts = active_parts(runs)
    prefix = title_prefix or "{} {}%".format("右臂", speed)
    for part in parts:
        dof = motion_common.DOF[part]
        for velocity, kind, ylabel, what in (
            (False, "position", "相对开始时转过的角度 (°)", "各关节转过的角度"),
            (True, "velocity", "转速 (°/s)", "各关节的转速"),
        ):
            panels = []
            for joint in range(dof):
                lines = panel_lines(runs, part, joint, velocity)
                if lines:
                    panels.append({"name": joint_label(part, joint), "lines": lines})
            name = "detail_{}_{}.svg".format(part, kind)
            path = os.path.join(out_dir, name)
            title = "{} · {}（附录）".format(prefix, what)
            caption = "附录：按时间分关节展开。实线 1.5 代，虚线 2 代。"
            if write_joint_svg(path, title, ylabel, panels, caption):
                written.append(path)
    return written


def pct(before, after):
    if before is None or after is None or abs(before) < 1e-9:
        return None
    return (before - after) / before * 100.0


def fmt_num(value, digits):
    if value is None:
        return "无"
    return "{:.{}f}".format(value, digits)


def fmt_pct(value):
    if value is None:
        return "无法比较"
    return "{:.1f}%".format(value)


def compare_words(before, after, better, worse):
    """before 是 1.5 代，after 是 2 代。正数表示 2 代更好。"""
    ratio = pct(before, after)
    if ratio is None:
        return "还不能比"
    if ratio >= 0:
        return "{} {:.1f}%".format(better, ratio)
    return "{} {:.1f}%".format(worse, -ratio)


def summary_verdict(runs):
    """页顶三行：速度 / 平滑 / 可靠。"""
    both = all(runs.get(gen) is not None for gen in GENERATIONS)
    parts = active_parts(runs)
    speed_lines = []
    smooth_lines = []
    for part in parts:
        if part not in ("left", "right", "body"):
            continue
        d15, d2, j15, j2 = None, None, None, None
        w15 = w2 = None
        run_a = runs.get("1.5")
        run_b = runs.get("2")
        if run_a is not None and part in run_a:
            w15 = part_window(run_a, part)
            if w15 is not None:
                d15 = w15["duration"]
        if run_b is not None and part in run_b:
            w2 = part_window(run_b, part)
            if w2 is not None:
                d2 = w2["duration"]
        if w15 is not None and w2 is not None:
            j15, j2 = stability(w15, w2)
        if d15 is not None and d2 is not None:
            speed_lines.append(compare_words(d15, d2, "2代更快", "2代更慢"))
        if j15 is not None and j2 is not None:
            smooth_lines.append(compare_words(j15, j2, "2代更顺", "2代更颠"))
    speed_text = speed_lines[0] if speed_lines else "还不能比"
    smooth_text = smooth_lines[0] if smooth_lines else "还不能比"
    reliable = "两代都录满" if both else "只录到一代，可靠项不完整"
    return [
        "速度：" + speed_text,
        "平滑：" + smooth_text,
        "可靠：" + reliable,
    ]


def metric_lines(runs, headline):
    lines = []
    lines.append(headline)
    for row in summary_verdict(runs):
        lines.append(row)
    lines.append("")
    lines.append("【怎么看图】")
    lines.append("1. 主图（位置/速度双线）：与同代模式对比相同，横轴为时间 (s)；看轨迹弧长与峰值转速是否贴合。")
    lines.append("2. 结论卡片 / 用时柱：比「整段动作几秒做完」——最直观的快慢。")
    lines.append("3. 附录·沿路径转速 / 同路径谁更快：横轴为路径完成百分比，进阶解读瞬时转速差。")
    lines.append("4. 附录·分关节：查单轴抖动。")
    lines.append("")
    lines.append("指标说明：jerk（加加速度感）越小越顺；停稳 RMS 是停下来前 0.5s 转速波动，越小越稳。")
    lines.append("")
    lines.append("【速度】用时与半程")
    for part in motion_common.PARTS:
        durations = {}
        present = False
        for generation in GENERATIONS:
            run = runs.get(generation)
            if run is None or part not in run:
                durations[generation] = None
                continue
            present = True
            window = part_window(run, part)
            durations[generation] = None if window is None else window["duration"]
        if not present:
            continue
        mid15 = mid2 = None
        run_a = runs.get("1.5")
        run_b = runs.get("2")
        if run_a is not None and part in run_a:
            w = part_window(run_a, part)
            if w is not None:
                mid15 = time_at_progress(w, 50.0)
        if run_b is not None and part in run_b:
            w = part_window(run_b, part)
            if w is not None:
                mid2 = time_at_progress(w, 50.0)
        lines.append("{}  总用时 1.5={}s 2={}s  {}  半程 1.5={}s 2={}s".format(
            PART_LABEL[part],
            fmt_num(durations["1.5"], 3),
            fmt_num(durations["2"], 3),
            compare_words(durations["1.5"], durations["2"], "2代更快", "2代更慢"),
            fmt_num(mid15, 3),
            fmt_num(mid2, 3),
        ))
    lines.append("")
    lines.append("【平滑】jerk 与停稳")
    for part in motion_common.PARTS:
        window_a = None
        window_b = None
        run_a = runs.get("1.5")
        run_b = runs.get("2")
        if run_a is None or part not in run_a:
            if run_b is None or part not in run_b:
                continue
        if run_a is not None and part in run_a:
            window_a = part_window(run_a, part)
        if run_b is not None and part in run_b:
            window_b = part_window(run_b, part)
        jerk_a, jerk_b = stability(window_a, window_b)
        settle_a = settle_speed_rms(window_a) if window_a else None
        settle_b = settle_speed_rms(window_b) if window_b else None
        lines.append("{}  jerk 1.5={} 2={}  {}  停稳RMS 1.5={} 2={}  {}".format(
            PART_LABEL[part],
            fmt_num(jerk_a, 1),
            fmt_num(jerk_b, 1),
            compare_words(jerk_a, jerk_b, "2代更顺", "2代更颠"),
            fmt_num(settle_a, 1),
            fmt_num(settle_b, 1),
            compare_words(settle_a, settle_b, "2代更稳", "2代更抖") if settle_a and settle_b else "停稳还不能比",
        ))
    return lines


def plot_case(session_name):
    runs_dir = motion_common.runs_dir(session_name)
    out_dir = os.path.join(motion_common.ROOT, "out", session_name)
    os.makedirs(out_dir, exist_ok=True)
    spec = motion_common.spec_from_session(session_name)
    charts, runs, missing = plot_session(runs_dir, spec, out_dir)
    headline = "{}。".format(spec.get("title") or session_name)
    text = metric_lines(runs, headline)
    if missing:
        text.append("")
        text.append("还缺这些录制，对应数字会是「无」:")
        text.extend(missing)
    report = os.path.join(out_dir, "metrics.txt")
    with open(report, "w", encoding="utf-8") as handle:
        handle.write("\n".join(text) + "\n")
    print("=== {} ===".format(session_name))
    print("\n".join(text))
    print("")
    print("指标 {}".format(report))
    for chart in charts:
        print("曲线 {}".format(chart))
    print("")
    if not runs:
        return 1
    return 0


def list_sessions():
    names = []
    if not os.path.isdir(motion_common.RUNS_DIR):
        return names
    seen = set()
    for name in sorted(os.listdir(motion_common.RUNS_DIR)):
        path = os.path.join(motion_common.RUNS_DIR, name)
        if not os.path.isdir(path):
            continue
        if motion_common.SESSION_RE.match(name):
            names.append(name)
            seen.add(name)
            continue
        # 旧目录名 nrt_right_arm_speed50 → 规范会话 id
        old = __import__("re").match(
            r"^(nrt|rt|fc)_(right|dual)_arm_speed(\d+)$", name)
        if old:
            scope = "single" if old.group(2) == "right" else "dual"
            canonical = "{}_{}_speed{}".format(old.group(1), scope, old.group(3))
            if canonical not in seen:
                names.append(canonical)
                seen.add(canonical)
    return names


def main(argv):
    parser = argparse.ArgumentParser(description="按会话生成两代对比曲线")
    parser.add_argument("--session", default=None, help="如 nrt_single_speed50；不写则处理 runs 下全部会话")
    args = parser.parse_args(argv)

    sessions = [args.session] if args.session else list_sessions()
    if not sessions:
        raise RuntimeError("runs 目录里没有会话录制")
    code = 0
    for session_name in sessions:
        if plot_case(session_name) != 0:
            code = 1
    return code


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("出图失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)
