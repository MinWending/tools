# -*- coding: utf-8 -*-
"""同一代、同轨迹下 NRT / 高频 / 力控 曲线对比。

示例:
  python plot_mode_compare.py --trajectory-key single_speed50 --generation 1.5
  python plot_mode_compare.py --reference-session nrt_single_speed50 --generation 2
  python plot_mode_compare.py
"""
from __future__ import print_function

import argparse
import json
import math
import os
import sys

import motion_common
import plot_compare

MODES = motion_common.MOTION_MODES
MODE_LABEL = motion_common.MODE_LABELS
MODE_COLOR = motion_common.MODE_COLORS
MODE_DASH = motion_common.MODE_DASH
RAD_TO_DEG = plot_compare.RAD_TO_DEG


def _is_modecmp_main_chart(name):
    return (
        name.startswith("modes_compare_position_")
        or name.startswith("modes_compare_velocity_")
        or name.startswith("overview_duration")
        or name.startswith("overview_deviation_")
    )


def _modecmp_chart_sort_key(path):
    name = os.path.basename(path)
    if name.startswith("modes_compare_position_"):
        return (0, name)
    if name.startswith("modes_compare_velocity_"):
        return (1, name)
    if name.startswith("overview_deviation_"):
        return (2, name)
    if name.startswith("overview_duration"):
        return (3, name)
    return (9, name)


def load_mode_runs(bundle_dir, modes):
    found = {}
    missing = []
    for mode in modes:
        path = os.path.join(bundle_dir, mode, "joints.csv")
        if os.path.isfile(path):
            found[mode] = plot_compare.read_csv(path)
        else:
            missing.append(path)
    return found, missing


def bundle_record_parts(bundle_dir, modes, runs):
    """只展示本次录制实际包含的部件（读 meta.json，避免右臂却画全身）。"""
    parts = []
    seen = set()
    for mode in modes:
        meta_path = os.path.join(bundle_dir, mode, "meta.json")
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
    return active_parts_mode(runs)


def part_window_modecmp(run, part):
    """同代三模式对比窗口（与两代主图共用 part_window_motion）。"""
    return plot_compare.part_window_motion(run, part)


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
    matrix = plot_compare.joint_speed_matrix(times, samples)
    ys = [max(row) * RAD_TO_DEG if row else 0.0 for row in matrix]
    return xs, ys


def lines_three_modes_same_time(runs, part, kind, grid_n=280):
    """同一横轴时间 (s)，三模式各一条线。"""
    raw = {}
    max_t = 0.0
    for mode in MODES:
        run = runs.get(mode)
        if run is None or part not in run:
            continue
        window = part_window_modecmp(run, part)
        if window is None:
            continue
        if kind == "position_path":
            xs, ys = cumulative_path_time(window)
        else:
            xs, ys = peak_speed_time(window)
        if len(xs) < 2:
            continue
        raw[mode] = (xs, ys)
        max_t = max(max_t, xs[-1])
    if not raw:
        return []
    if max_t <= 1e-6:
        grid = [0.0]
    else:
        grid = [max_t * index / float(grid_n - 1) for index in range(grid_n)]
    lines = []
    for mode in MODES:
        if mode not in raw:
            continue
        xs, ys = raw[mode]
        interp = []
        for tick in grid:
            value = interpolate_at_time(xs, ys, tick)
            interp.append(0.0 if value is None else value)
        lines.append({
            "name": MODE_LABEL.get(mode, mode),
            "color": MODE_COLOR.get(mode, "#333"),
            "dash": MODE_DASH.get(mode, False),
            "xs": grid,
            "ys": interp,
        })
    return lines


def write_triple_compare_main_charts(out_dir, runs, parts, title):
    """主对比：每张图仅三条线 + 统一时间轴。"""
    written = []
    cap_base = "同一开始时刻起算的时间 (s)。绿 NRT、蓝虚线高频、紫力控。"
    for part in parts:
        plabel = plot_compare.PART_LABEL[part]
        pos_lines = lines_three_modes_same_time(runs, part, "position_path")
        if len(pos_lines) >= 1:
            path = os.path.join(out_dir, "modes_compare_position_{}.svg".format(part))
            if plot_compare.write_svg(
                    path,
                    title + " · " + plabel + " · 位置对比（单图三线）",
                    "关节空间累计位移 (°)",
                    pos_lines,
                    xlabel="时间 (s)",
                    caption=cap_base + " 纵轴为沿该臂关节轨迹已走过的角度弧长，应基本重合。"):
                written.append(path)
        vel_lines = lines_three_modes_same_time(runs, part, "velocity_peak")
        if len(vel_lines) >= 1:
            path = os.path.join(out_dir, "modes_compare_velocity_{}.svg".format(part))
            if plot_compare.write_svg(
                    path,
                    title + " · " + plabel + " · 速度对比（单图三线）",
                    "七轴峰值转速 (°/s)",
                    vel_lines,
                    xlabel="时间 (s)",
                    caption=cap_base + " 纵轴为各时刻七关节中转速最大的那一轴。"):
                written.append(path)
    return written


def write_mode_compare_detail_charts(out_dir, runs, parts, title):
    """附录：分关节多面板，默认折叠不当主图。"""
    written = []
    for part in parts:
        dof = motion_common.DOF[part]
        plabel = plot_compare.PART_LABEL[part]
        for velocity, kind, ylabel, what in (
            (False, "position_rel", "相对起点 (°)", "分关节位置"),
            (True, "velocity", "转速 (°/s)", "分关节转速"),
        ):
            panels = build_joint_panels(
                runs, part, velocity, x_axis="time",
                relative_position=(not velocity))
            chart_path = os.path.join(out_dir, "detail_{}_{}.svg".format(part, kind))
            cap = "附录，按时间分关节展开。"
            if write_joint_svg_modes(
                    chart_path, title + " · " + plabel + " · " + what,
                    ylabel, panels, cap):
                written.append(chart_path)
    return written


def active_parts_mode(runs):
    found = []
    for part in motion_common.PARTS:
        for mode in MODES:
            run = runs.get(mode)
            if run is not None and part in run:
                found.append(part)
                break
    return found


def stability_baseline(windows, baseline_mode="nrt"):
    """以 baseline 的动作用时做时间尺，算各模式 jerk RMS。"""
    base = windows.get(baseline_mode)
    if base is None:
        return {}
    duration = base["duration"]
    out = {}
    for mode, window in windows.items():
        if window is None:
            out[mode] = None
            continue
        grid = plot_compare.resample_path(window["samples"], plot_compare.RESAMPLE_N)
        if grid is None or duration <= 1e-3:
            out[mode] = None
        else:
            out[mode] = plot_compare.jerk_rms(grid, duration)
    return out


def compare_modes(before, after, better, worse):
    ratio = plot_compare.pct(before, after)
    if ratio is None:
        return "还不能比"
    if ratio >= 0:
        return "{} {:.1f}%".format(better, ratio)
    return "{} {:.1f}%".format(worse, -ratio)


def _path_lengths(samples):
    """关节空间弧长累积（7 轴合成），用于同轨迹对齐。"""
    lengths = [0.0]
    for index in range(1, len(samples)):
        dist_sq = 0.0
        for prev, curr in zip(samples[index - 1], samples[index]):
            delta = curr - prev
            dist_sq += delta * delta
        lengths.append(lengths[-1] + math.sqrt(dist_sq))
    return lengths


def _joint_speed_at(times, samples, joint):
    speeds = [0.0] * len(times)
    for index in range(1, len(times)):
        dt = times[index] - times[index - 1]
        if dt <= 1e-4 or dt > 0.2:
            speeds[index] = speeds[index - 1]
            continue
        speeds[index] = abs(samples[index][joint] - samples[index - 1][joint]) / dt
    return speeds


def series_along_path(window, joint, velocity, count=121):
    """按路径进度 0–100% 采样某关节角度或转速。"""
    samples = window["samples"]
    times = window["times"]
    if len(samples) < 2:
        return None, None
    lengths = _path_lengths(samples)
    total = lengths[-1]
    if total < 1e-6:
        return None, None
    speeds = _joint_speed_at(times, samples, joint) if velocity else None
    xs, ys = [], []
    cursor = 0
    last = len(samples) - 1
    for k in range(count):
        target = total * k / float(count - 1)
        while cursor < last and lengths[cursor + 1] < target:
            cursor += 1
        if cursor >= last:
            xs.append(100.0 * k / float(count - 1))
            if velocity:
                ys.append(speeds[last] * RAD_TO_DEG)
            else:
                ys.append(samples[last][joint] * RAD_TO_DEG)
            continue
        seg = lengths[cursor + 1] - lengths[cursor]
        if seg <= 1e-9:
            ratio = 0.0
        else:
            ratio = (target - lengths[cursor]) / seg
        xs.append(100.0 * k / float(count - 1))
        if velocity:
            value = speeds[cursor] * (1.0 - ratio) + speeds[cursor + 1] * ratio
            ys.append(value * RAD_TO_DEG)
        else:
            angle = samples[cursor][joint] + ratio * (samples[cursor + 1][joint] - samples[cursor][joint])
            ys.append(angle * RAD_TO_DEG)
    return xs, ys


def panel_lines_modes(runs, part, joint, velocity, x_axis="time", relative_position=False):
    """三模式叠线：x_axis=time 用各自秒数；path 用路径进度对齐看轨迹是否偏离。"""
    lines = []
    for mode in MODES:
        run = runs.get(mode)
        if run is None or part not in run:
            continue
        window = part_window_modecmp(run, part)
        if window is None:
            continue
        if x_axis == "path":
            xs, ys = series_along_path(window, joint, velocity)
            if xs is None:
                continue
        else:
            xs, ys = plot_compare.series_xy(window, joint, velocity)
            if velocity:
                ys = [value * RAD_TO_DEG for value in ys]
            else:
                ys = [value * RAD_TO_DEG for value in ys]
                if relative_position and ys:
                    origin = ys[0]
                    ys = [value - origin for value in ys]
        if len(xs) < 2:
            continue
        lines.append({
            "name": MODE_LABEL.get(mode, mode),
            "color": MODE_COLOR.get(mode, "#333"),
            "dash": MODE_DASH.get(mode, False),
            "xs": xs,
            "ys": ys,
        })
    return lines


def build_joint_panels(runs, part, velocity, x_axis="time", relative_position=False):
    dof = motion_common.DOF[part]
    panels = []
    for joint in range(dof):
        panel_lines = panel_lines_modes(
            runs, part, joint, velocity,
            x_axis=x_axis, relative_position=relative_position)
        if len(panel_lines) >= 1:
            panels.append({
                "name": plot_compare.joint_label(part, joint),
                "lines": panel_lines,
            })
    return panels


def write_modes_overlay(path, title, ylabel, panels, xlabel, caption):
    if not panels:
        return False
    return write_joint_svg_modes(path, title, ylabel, panels, caption + "  横轴：" + xlabel)


def write_deviation_from_nrt(path, runs, part, title):
    """相对 NRT 的最大关节角偏差 (°)，看路径是否走偏。"""
    base_run = runs.get("nrt")
    if base_run is None or part not in base_run:
        return False
    base_w = part_window_modecmp(base_run, part)
    if base_w is None:
        return False
    base_grid = plot_compare.resample_path(base_w["samples"], plot_compare.RESAMPLE_N)
    if base_grid is None:
        return False
    count = len(base_grid)
    xs = [100.0 * k / float(count - 1) for k in range(count)]

    def grid_for_mode(mode):
        run = runs.get(mode)
        if run is None or part not in run:
            return None
        window = part_window_modecmp(run, part)
        if window is None:
            return None
        return plot_compare.resample_path(window["samples"], count)

    lines = []
    for mode in ("rt", "fc"):
        grid = grid_for_mode(mode)
        if grid is None or len(grid) != count:
            continue
        ys = []
        for index in range(count):
            peak = 0.0
            for joint in range(len(base_grid[index])):
                peak = max(peak, abs(grid[index][joint] - base_grid[index][joint]))
            ys.append(peak * RAD_TO_DEG)
        lines.append({
            "name": MODE_LABEL.get(mode, mode) + " − NRT",
            "color": MODE_COLOR.get(mode, "#333"),
            "dash": MODE_DASH.get(mode, False),
            "xs": xs,
            "ys": ys,
        })
    if not lines:
        return False
    caption = (
        "同一路径重采样点上，相对 NRT 各关节的最大角度差。越接近 0 表示轨迹越一致。"
    )
    return plot_compare.write_svg(
        path, title, "最大关节偏差 (°)", lines, xlabel="路径进度 (%)", caption=caption)


def write_mode_compare_overlays(out_dir, runs, parts, title):
    """主区：单图三线；附录图写入 detail_ 前缀文件。"""
    written = write_triple_compare_main_charts(out_dir, runs, parts, title)
    for part in parts:
        plabel = plot_compare.PART_LABEL[part]
        dev = os.path.join(out_dir, "overview_deviation_{}.svg".format(part))
        if write_deviation_from_nrt(
                dev, runs, part, title + " · " + plabel + " · 相对 NRT 轨迹偏离"):
            written.append(dev)
    written.extend(write_mode_compare_detail_charts(out_dir, runs, parts, title))
    return written


def write_joint_svg_modes(path, title, ylabel, panels, caption, xlabel="时间 (s)"):
    panels = [panel for panel in panels if panel["lines"]]
    if not panels:
        return False
    width = 1100
    left, right = 112, 1040
    x_unit, x_dec = plot_compare.axis_unit_suffix(xlabel)
    y_unit, y_dec = plot_compare.axis_unit_suffix(ylabel)
    panel_h = 168
    top0 = 52
    height = top0 + panel_h * len(panels) + 40
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}" viewBox="0 0 {} {}">'.format(
            width, height, width, height),
        '<rect width="100%" height="100%" fill="#f7f4ee"/>',
        '<text x="24" y="28" font-size="18" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            plot_compare.xml_text(title)),
    ]
    legend_x = 380
    for mode in MODES:
        dash = ' stroke-dasharray="7 4"' if MODE_DASH.get(mode) else ""
        parts.append(
            '<line x1="{}" y1="22" x2="{}" y2="22" stroke="{}" stroke-width="3"{} />'.format(
                legend_x, legend_x + 28, MODE_COLOR.get(mode, "#333"), dash))
        parts.append(
            '<text x="{}" y="27" font-size="13" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
                legend_x + 34, plot_compare.xml_text(MODE_LABEL.get(mode, mode))))
        legend_x += 90

    def ticks(low, high, count):
        if high <= low:
            high = low + 1.0
        step = (high - low) / float(count)
        return [low + step * i for i in range(count + 1)]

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
                top - 12, plot_compare.xml_text(panel["name"])))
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
                    '<text x="{:.1f}" y="{}" text-anchor="middle" font-size="10" '
                    'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                        x, bottom + 14,
                        plot_compare.xml_text(
                            plot_compare.format_tick_with_unit(tick, x_unit, x_dec))))
        for tick in ticks(ymin, ymax, 2):
            y = py(tick)
            parts.append('<line x1="{}" y1="{:.1f}" x2="{}" y2="{:.1f}" stroke="#e4ddd2"/>'.format(
                left, y, right, y))
            if index == 0:
                parts.append(
                    '<text x="{}" y="{:.1f}" text-anchor="end" font-size="10" '
                    'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                        left - 8, y + 4,
                        plot_compare.xml_text(
                            plot_compare.format_tick_with_unit(tick, y_unit, y_dec))))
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
            mid_y, mid_y, plot_compare.xml_text(ylabel)))
    parts.append(
        '<text x="{:.0f}" y="{}" text-anchor="middle" font-size="13" '
        'font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">{}</text>'.format(
            (left + right) / 2.0, height - 28, plot_compare.xml_text(xlabel)))
    parts.append(
        '<text x="24" y="{}" font-size="12" font-family="Microsoft YaHei, sans-serif" fill="#5c564c">{}</text>'.format(
            height - 10, plot_compare.xml_text(caption)))
    parts.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(parts))
    return True


def write_duration_modes(path, runs, parts, title):
    durations = {}
    for part in parts:
        durations[part] = {}
        for mode in MODES:
            run = runs.get(mode)
            window = None if run is None or part not in run else part_window_modecmp(run, part)
            durations[part][mode] = None if window is None else window["duration"]
    width, height = 780, 280
    left, bar_w, gap = 80, 40, 18
    max_v = 0.1
    for part in parts:
        for mode in MODES:
            value = durations[part].get(mode)
            if value is not None:
                max_v = max(max_v, value)
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="{}" height="{}">'.format(width, height),
        '<rect width="100%" height="100%" fill="#f7f4ee"/>',
        '<text x="24" y="28" font-size="16" font-family="Microsoft YaHei, sans-serif">{}</text>'.format(
            plot_compare.xml_text(title)),
    ]
    base_y = 220
    scale = 150.0 / max_v
    x0 = left
    for part in parts:
        for mode in MODES:
            value = durations[part].get(mode)
            h = 0.0 if value is None else value * scale
            color = MODE_COLOR.get(mode, "#333")
            lines.append(
                '<rect x="{:.0f}" y="{:.0f}" width="{}" height="{:.0f}" fill="{}" opacity="0.9"/>'.format(
                    x0, base_y - h, bar_w, h, color))
            label = plot_compare.PART_LABEL[part] + " " + MODE_LABEL.get(mode, mode)
            lines.append(
                '<text x="{:.0f}" y="248" text-anchor="middle" font-size="10" '
                'font-family="Microsoft YaHei, sans-serif">{}</text>'.format(
                    x0 + bar_w / 2, plot_compare.xml_text(label)))
            if value is not None:
                lines.append(
                    '<text x="{:.0f}" y="{:.0f}" text-anchor="middle" font-size="11" '
                    'font-family="sans-serif">{:.2f}s</text>'.format(
                        x0 + bar_w / 2, base_y - h - 6, value))
            x0 += bar_w + gap
    lines.append(
        '<text x="18" y="120" transform="rotate(-90 18 120)" text-anchor="middle" '
        'font-size="13" font-family="Microsoft YaHei, sans-serif" fill="#1c1a17">用时 (s)</text>')
    for tick_i in range(0, 5):
        tick_v = max_v * tick_i / 4.0
        h = tick_v * scale
        lines.append(
            '<line x1="{}" y1="{:.0f}" x2="{}" y2="{:.0f}" stroke="#e4ddd2"/>'.format(
                left - 4, base_y - h, left, base_y - h))
        lines.append(
            '<text x="{}" y="{:.0f}" text-anchor="end" font-size="10" '
            'font-family="sans-serif" fill="#5c564c">{}</text>'.format(
                left - 8, base_y - h + 4,
                plot_compare.xml_text(plot_compare.format_tick_with_unit(tick_v, "s", 2))))
    lines.append(
        '<text x="24" y="268" font-size="12" font-family="Microsoft YaHei, sans-serif" '
        'fill="#5c564c">纵轴单位：秒 (s)。绿 NRT、蓝 高频、紫 力控。</text>')
    lines.append("</svg>")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines))
    return True


def write_progress_modes(path, runs, part, title):
    lines = []
    for mode in MODES:
        run = runs.get(mode)
        if run is None or part not in run:
            continue
        window = part_window_modecmp(run, part)
        if window is None:
            continue
        xs, ys = plot_compare.progress_samples(window)
        if xs is None:
            continue
        lines.append({
            "name": MODE_LABEL.get(mode, mode),
            "color": MODE_COLOR.get(mode, "#333"),
            "dash": MODE_DASH.get(mode, False),
            "xs": xs,
            "ys": ys,
        })
    if len(lines) < 2:
        return False
    caption = "横轴：路径进度。纵轴：该时刻各轴峰值转速 (°/s)。"
    return plot_compare.write_svg(
        path, title, "峰值转速 (°/s)", lines, xlabel="路径进度 (%)", caption=caption)


def metric_lines_modes(runs, headline, generation):
    lines = [headline, ""]
    parts = active_parts_mode(runs)
    part = None
    for candidate in ("right", "left", "body"):
        if candidate in parts:
            part = candidate
            break
    if part is None:
        lines.append("没有可对比的录制。")
        return lines
    windows = {}
    durations = {}
    for mode in MODES:
        run = runs.get(mode)
        if run is None or part not in run:
            windows[mode] = None
            durations[mode] = None
            continue
        w = part_window_modecmp(run, part)
        windows[mode] = w
        durations[mode] = None if w is None else w["duration"]
    jerks = stability_baseline(windows, "nrt")
    dn = durations.get("nrt")
    lines.append("参考部件：{}（{}）".format(
        plot_compare.PART_LABEL[part], motion_common.normalize_generation(generation)))
    lines.append("")
    lines.append("【用时】相对 NRT")
    for mode in MODES:
        if mode == "nrt":
            lines.append("NRT  {}s".format(plot_compare.fmt_num(dn, 3)))
            continue
        dm = durations.get(mode)
        if dm is None or dn is None:
            lines.append("{}  无".format(MODE_LABEL.get(mode, mode)))
        else:
            lines.append(
                "{}  {:.3f}s  （{}）".format(
                    MODE_LABEL.get(mode, mode),
                    dm,
                    compare_modes(dn, dm, "比 NRT 快", "比 NRT 慢")))
    lines.append("")
    lines.append("【顺滑】jerk RMS（统一按 NRT 用时重采样）")
    jn = jerks.get("nrt")
    for mode in MODES:
        jm = jerks.get(mode)
        if jm is None:
            lines.append("{}  jerk 无".format(MODE_LABEL.get(mode, mode)))
        elif mode == "nrt":
            lines.append("NRT  jerk {}".format(plot_compare.fmt_num(jn, 1)))
        else:
            lines.append(
                "{}  jerk {}  （{}）".format(
                    MODE_LABEL.get(mode, mode),
                    plot_compare.fmt_num(jm, 1),
                    compare_modes(jn, jm, "比 NRT 更顺", "比 NRT 更颠")))
    return lines


def plot_bundle(trajectory_key, generation, modes=None):
    generation = motion_common.normalize_generation(generation)
    bundle_dir = motion_common.modecmp_bundle_dir(trajectory_key, generation)
    if modes is None:
        modes = list(MODES)
    motion_common.sync_modecmp_from_runs(trajectory_key, generation, modes)
    bundle_path = os.path.join(bundle_dir, "bundle.json")
    if os.path.isfile(bundle_path):
        try:
            with open(bundle_path, "r", encoding="utf-8") as handle:
                meta = json.load(handle)
            modes = meta.get("modes") or modes
        except (OSError, ValueError):
            pass
    title = motion_common.trajectory_compare_title(trajectory_key, generation)
    out_dir = os.path.join(
        motion_common.ROOT, "out", "modecmp",
        "{}_{}".format(trajectory_key, generation.replace(".", "_")))
    os.makedirs(out_dir, exist_ok=True)

    runs, missing = load_mode_runs(bundle_dir, modes)
    parts = bundle_record_parts(bundle_dir, modes, runs)
    charts_main = []
    charts_all = []
    if parts:
        charts_all = write_mode_compare_overlays(out_dir, runs, parts, title)
        charts_main = [p for p in charts_all if _is_modecmp_main_chart(os.path.basename(p))]
        dur_path = os.path.join(out_dir, "overview_duration.svg")
        if write_duration_modes(dur_path, runs, parts, title + " · 完成用时"):
            charts_main.append(dur_path)
            charts_all.append(dur_path)
    charts_main.sort(key=_modecmp_chart_sort_key)
    charts = charts_main

    report = os.path.join(out_dir, "metrics.txt")
    text = metric_lines_modes(runs, title + "。", generation)
    if missing:
        text.append("")
        text.append("还缺录制:")
        text.extend(missing)
    with open(report, "w", encoding="utf-8") as handle:
        handle.write("\n".join(text) + "\n")

    print("=== {} / {} ===".format(trajectory_key, generation))
    print("\n".join(text))
    print("")
    print("指标 {}".format(report))
    for chart in charts:
        print("曲线 {}".format(chart))
    if not runs:
        return 1
    return 0


def list_bundles():
    root = motion_common.MODECMP_DIR
    items = []
    if not os.path.isdir(root):
        return items
    for key in sorted(os.listdir(root)):
        key_path = os.path.join(root, key)
        if not os.path.isdir(key_path):
            continue
        for gen in sorted(os.listdir(key_path)):
            gen_path = os.path.join(key_path, gen)
            if os.path.isdir(gen_path):
                items.append((key, gen))
    return items


def main(argv):
    parser = argparse.ArgumentParser(description="同一代 NRT/高频/力控 对比出图")
    parser.add_argument("--trajectory-key", default=None)
    parser.add_argument("--reference-session", default=None)
    parser.add_argument("--generation", default=None, help="1.5 或 2")
    args = parser.parse_args(argv)

    if args.trajectory_key and args.generation:
        return plot_bundle(args.trajectory_key, args.generation)
    if args.reference_session and args.generation:
        key = motion_common.trajectory_key_from_session(args.reference_session)
        return plot_bundle(key, args.generation)

    bundles = list_bundles()
    if not bundles:
        raise RuntimeError("modecmp 目录下没有录制；请先 run_mode_compare.py")
    code = 0
    for key, gen in bundles:
        if plot_bundle(key, gen) != 0:
            code = 1
    return code


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("出图失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)