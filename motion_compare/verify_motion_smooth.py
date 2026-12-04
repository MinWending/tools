# -*- coding: utf-8 -*-
"""录一段双臂运动并估算关节 jerk RMS，用于对比 motion_params 调参前后。

示例:
  python verify_motion_smooth.py --host 192.168.0.161 --session nrt_dual_lg_speed50
  python verify_motion_smooth.py --csv runs/nrt_dual_lg_speed50/2/joints.csv
"""
from __future__ import print_function

import argparse
import csv
import math
import os
import subprocess
import sys

import motion_common

ROOT = motion_common.ROOT
PYTHON = sys.executable


def jerk_rms_from_csv(csv_path, parts):
    """由等间隔关节角差分估算各 part 的 jerk RMS（rad/s^3）。"""
    dt = motion_common.SAMPLE_DT
    with open(csv_path, "r", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
    if len(rows) < 4:
        raise RuntimeError("采样太少: {}".format(csv_path))
    header = motion_common.csv_header(parts)
    vel_hist = {part: [[] for _ in range(7)] for part in parts}
    for row in rows:
        for part in parts:
            joints = []
            for j in range(1, 8):
                key = "{}_j{}".format(part, j)
                joints.append(float(row[key]))
            for j in range(7):
                vel_hist[part][j].append(joints[j])
    jerk_sq = {part: [0.0] * 7 for part in parts}
    jerk_n = {part: [0] * 7 for part in parts}
    for part in parts:
        for j in range(7):
            series = vel_hist[part][j]
            acc = []
            for i in range(1, len(series)):
                acc.append((series[i] - series[i - 1]) / dt)
            for i in range(1, len(acc)):
                jerk = (acc[i] - acc[i - 1]) / dt
                jerk_sq[part][j] += jerk * jerk
                jerk_n[part][j] += 1
    out = {}
    for part in parts:
        out[part] = []
        for j in range(7):
            n = jerk_n[part][j]
            out[part].append(math.sqrt(jerk_sq[part][j] / n) if n else 0.0)
    return out


def print_report(label, metrics):
    print("== {} ==".format(label))
    for part, jerks in metrics.items():
        vals = ["{:.1f}".format(v) for v in jerks]
        peak = max(jerks) if jerks else 0.0
        mean = sum(jerks) / len(jerks) if jerks else 0.0
        print("  {} jerk_rms(rad/s³) per axis: [{}]  mean={:.1f} max={:.1f}".format(
            part, ", ".join(vals), mean, peak))


def run_capture(host, session, http_port, ros_port):
    script = os.path.join(ROOT, "run_motion.py")
    args = [
        PYTHON, script,
        "--session", session,
        "--host", host,
        "--generation", "2",
        "--http-port", str(int(http_port)),
        "--ros-port", str(int(ros_port)),
    ]
    print("运行: {}".format(" ".join(args)))
    proc = subprocess.run(args, cwd=ROOT)
    if proc.returncode != 0:
        raise RuntimeError("run_motion 失败 code={}".format(proc.returncode))
    csv_path = os.path.join(motion_common.runs_dir(session), "2", "joints.csv")
    if not os.path.isfile(csv_path):
        raise RuntimeError("未找到 {}".format(csv_path))
    return csv_path


def main(argv):
    parser = argparse.ArgumentParser(description="双臂运动平滑度（jerk RMS）快检")
    parser.add_argument("--csv", default=None, help="已有 joints.csv，只算指标")
    parser.add_argument("--host", default="192.168.0.161")
    parser.add_argument("--http-port", type=int, default=motion_common.HTTP_PORT)
    parser.add_argument("--ros-port", type=int, default=motion_common.ROS_PORT)
    parser.add_argument("--session", default="nrt_dual_lg_speed50")
    parser.add_argument("--baseline", default=None, help="调参前 joints.csv，对比 jerk")
    args = parser.parse_args(argv)

    spec = motion_common.spec_from_session(args.session)
    parts = list(motion_common.points_by_part(spec).keys())

    out_csv = os.path.join(motion_common.runs_dir(args.session), "2", "joints.csv")
    if args.csv:
        csv_path = args.csv
    else:
        if args.baseline and os.path.abspath(args.baseline) == os.path.abspath(out_csv):
            raise RuntimeError(
                "baseline 与即将写入的 joints.csv 相同；请先复制一份再对比，"
                "例如 copy joints.csv joints_before_tuned.csv")
        csv_path = run_capture(
            args.host, args.session, args.http_port, args.ros_port)

    metrics = jerk_rms_from_csv(csv_path, parts)
    print_report(os.path.basename(csv_path), metrics)

    if args.baseline:
        base = jerk_rms_from_csv(args.baseline, parts)
        print_report("baseline " + os.path.basename(args.baseline), base)
        for part in parts:
            deltas = []
            for j in range(7):
                b = base[part][j]
                n = metrics[part][j]
                if b > 1e-6:
                    deltas.append((n - b) / b * 100.0)
                else:
                    deltas.append(0.0)
            avg = sum(deltas) / 7.0
            print("  {} jerk 相对 baseline 平均变化: {:+.1f}%".format(part, avg))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)