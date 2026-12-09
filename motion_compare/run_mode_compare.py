# -*- coding: utf-8 -*-
"""同一机器人、同一条轨迹，依次跑 NRT / 高频 / 力控并录制。

示例（1.5 代，与 nrt_single_speed50 同轨迹）:
  python run_mode_compare.py --reference-session nrt_single_speed50 --host 192.168.71.51 --generation 1.5

示例（2 代，指定轨迹键）:
  python run_mode_compare.py --trajectory-key single_joint_speed50 --host 192.168.0.161 --generation 2

只出图（不重复跑机）:
  python run_mode_compare.py --trajectory-key single_speed50 --generation 1.5 --plot-only
"""
from __future__ import print_function

import argparse
import json
import os
import sys
import time

import motion_common
import run_motion


def _parse_modes(text):
    modes = []
    for token in str(text or "").split(","):
        mode = token.strip().lower()
        if not mode:
            continue
        if mode not in motion_common.MOTION_MODES:
            raise ValueError("模式只能是 nrt、rt、fc：{}".format(mode))
        if mode not in modes:
            modes.append(mode)
    if not modes:
        raise ValueError("至少指定一种模式")
    return modes


def resolve_trajectory_key(args):
    if args.trajectory_key:
        motion_common.parse_trajectory_key(args.trajectory_key)
        return args.trajectory_key.strip()
    if args.reference_session:
        return motion_common.trajectory_key_from_session(args.reference_session)
    if args.speed is None:
        raise RuntimeError("请指定 --trajectory-key、--reference-session，或 --speed 与 --scope")
    return motion_common.trajectory_key(
        args.scope,
        args.trajectory,
        args.trajectory_style,
        args.speed,
        args.speed_2,
    )


def _run_argv(base_argv, mode, output_dir):
    argv = list(base_argv)
    argv.extend(["--mode", mode, "--output-dir", output_dir])
    return argv


def write_bundle_meta(bundle_dir, trajectory_key, generation, modes, host, extra=None):
    os.makedirs(bundle_dir, exist_ok=True)
    scope, preset, speed_15, speed_2, style = motion_common.parse_trajectory_key(trajectory_key)
    payload = {
        "trajectory_key": trajectory_key,
        "generation": motion_common.normalize_generation(generation),
        "modes": list(modes),
        "host": host,
        "dispatch_scope": scope,
        "trajectory_preset": preset,
        "trajectory_style": style,
        "speed_15": speed_15,
        "speed_2": speed_2,
        "title": motion_common.trajectory_compare_title(trajectory_key, generation),
        "updated_at": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime()),
    }
    if extra:
        payload.update(extra)
    path = os.path.join(bundle_dir, "bundle.json")
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    return path


def main(argv):
    parser = argparse.ArgumentParser(description="同一代 NRT/高频/力控 同轨迹录制")
    parser.add_argument(
        "--trajectory-key",
        default=None,
        help="如 single_speed50、dual_joint_speed50（不含 nrt/rt/fc 前缀）",
    )
    parser.add_argument(
        "--reference-session",
        default=None,
        help="从已有会话名去掉模式前缀，如 nrt_single_speed50",
    )
    parser.add_argument("--mode", default=None, help="只跑一种模式（默认跑 nrt,rt,fc 全部）")
    parser.add_argument(
        "--modes",
        default=None,
        help="逗号分隔，默认 nrt,rt,fc",
    )
    parser.add_argument("--speed", type=int, default=None)
    parser.add_argument("--speed-2", type=int, default=None, dest="speed_2")
    parser.add_argument(
        "--scope",
        "--arm",
        dest="scope",
        default="right",
        choices=["left", "right", "single", "dual", "full"],
    )
    parser.add_argument(
        "--trajectory", default="std", choices=sorted(motion_common.TRAJECTORY_PRESETS.keys()))
    parser.add_argument(
        "--trajectory-style",
        dest="trajectory_style",
        default="blend",
        choices=sorted(motion_common.TRAJECTORY_STYLES.keys()),
    )
    parser.add_argument("--host", default="192.168.2.210")
    parser.add_argument("--generation", required=True, help="1.5 或 2")
    parser.add_argument("--pause-between", type=float, default=4.0, help="两种模式之间的间隔秒数")
    parser.add_argument(
        "--plot",
        action="store_true",
        help="跑完后调用 plot_mode_compare.py",
    )
    parser.add_argument(
        "--plot-only",
        action="store_true",
        help="不跑机，只根据 modecmp 已有 CSV 出图",
    )
    parser.add_argument(
        "run_motion_args",
        nargs=argparse.REMAINDER,
        help="传给 run_motion.py 的额外参数（前加 --），如 -- --without-body-joints",
    )
    args = parser.parse_args(argv)

    generation = motion_common.normalize_generation(args.generation)
    trajectory_key = resolve_trajectory_key(args)
    if args.mode:
        modes = _parse_modes(args.mode)
    else:
        modes = _parse_modes(args.modes or "nrt,rt,fc")

    bundle_dir = motion_common.modecmp_bundle_dir(trajectory_key, generation)
    title = motion_common.trajectory_compare_title(trajectory_key, generation)
    print("轨迹键 {}，{}，模式 {}".format(trajectory_key, title, ", ".join(modes)))
    print("输出目录 {}".format(bundle_dir))

    if args.plot_only:
        import plot_mode_compare
        return plot_mode_compare.plot_bundle(trajectory_key, generation)

    extra_rm = list(args.run_motion_args or [])
    if extra_rm and extra_rm[0] == "--":
        extra_rm = extra_rm[1:]
    base_argv = [
        "--host", args.host,
        "--generation", generation,
    ] + extra_rm

    errors = []
    for index, mode in enumerate(modes):
        if index > 0 and args.pause_between > 0:
            print("等待 {:.1f}s 再跑 {}…".format(args.pause_between, mode))
            time.sleep(float(args.pause_between))
        spec = motion_common.build_spec_for_trajectory(trajectory_key, mode)
        session = spec["session"]
        out_dir = motion_common.modecmp_run_dir(trajectory_key, generation, mode)
        print("")
        print("=== {} ({}) session={} ===".format(
            motion_common.MODE_LABELS.get(mode, mode), mode, session))
        argv_run = _run_argv(base_argv, mode, out_dir)
        argv_run.extend(["--session", session])
        try:
            code = run_motion.main(argv_run)
            csv_path = os.path.join(out_dir, "joints.csv")
            if code != 0:
                errors.append("{} 退出码 {}".format(mode, code))
            elif not os.path.isfile(csv_path):
                errors.append("{} 未生成 {}".format(mode, csv_path))
        except Exception as exc:
            errors.append("{}: {}".format(mode, exc))

    write_bundle_meta(bundle_dir, trajectory_key, generation, modes, args.host)
    if errors:
        print("")
        print("部分模式失败:")
        for line in errors:
            print("  - " + line)
        return 1

    if args.plot:
        import plot_mode_compare
        plot_mode_compare.plot_bundle(trajectory_key, generation)
    else:
        print("")
        print("录制完成。出图: python plot_mode_compare.py --trajectory-key {} --generation {}".format(
            trajectory_key, generation))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("运行失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)