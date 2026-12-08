# -*- coding: utf-8 -*-
"""在 1.5 代上按 profile 采集绝对路点，写入 waypoints/captured_*.json。

示例:
  python capture_home.py --scope single --host 192.168.71.51
  python capture_home.py --scope dual --presets std lg xl --host 192.168.71.51
"""
from __future__ import print_function

import argparse
import copy
import os
import sys

import motion_common


def main(argv):
    parser = argparse.ArgumentParser(description="采集单臂或双臂路点")
    parser.add_argument(
        "--scope",
        choices=["left", "right", "single", "dual", "full"],
        required=True,
        help="full=双臂+躯干起点；single 等同 right",
    )
    parser.add_argument(
        "--presets",
        nargs="+",
        choices=sorted(motion_common.TRAJECTORY_PRESETS.keys()),
        default=["std"],
        help="一次采集可生成多种幅度轨迹，默认仅标准",
    )
    parser.add_argument("--host", default="192.168.2.210", help="1.5 代机器人 IP")
    parser.add_argument("--http-port", type=int, default=motion_common.HTTP_PORT)
    args = parser.parse_args(argv)
    scope = motion_common.normalize_scope(args.scope)
    save_scope = motion_common.waypoint_storage_scope(scope)

    presets = []
    for item in args.presets:
        key = motion_common.normalize_preset(item)
        if key not in presets:
            presets.append(key)
    if not presets:
        raise ValueError("至少选择一种轨迹幅度")

    profile = motion_common.load_profile(scope)
    parts = motion_common.case_parts(profile)
    base_deltas = profile["deltas"]
    homes = {}
    generation = None
    for part in parts:
        print("读取{} http://{}:{}/api/v1/arm/{}".format(
            part, args.host, args.http_port, motion_common.arm_http_name(part)))
        joints, pose, generation = motion_common.fetch_arm(
            args.host, args.http_port, part)
        homes[part] = {"joints": joints, "pose": pose}
    record_parts = list(parts)
    if scope == "full":
        print("读取躯干 http://{}:{}/api/v1/arm/body".format(
            args.host, args.http_port))
        body_joints, body_pose, gen_body = motion_common.fetch_arm(
            args.host, args.http_port, "body")
        if generation is None:
            generation = gen_body
        homes["body"] = {"joints": body_joints, "pose": body_pose}
        record_parts.append("body")
    if generation != "1.5":
        print("警告: 读到的是 2 代关节名。路点数字仍会写下来，两代对比应在 1.5 代上采集。")

    for preset in presets:
        scale = motion_common.TRAJECTORY_PRESETS[preset]["scale"]
        label = motion_common.TRAJECTORY_PRESETS[preset]["label"]
        scaled = motion_common.scale_profile_deltas(copy.deepcopy(base_deltas), scale)
        captured = {}
        for part in parts:
            part_deltas = scaled[part] if isinstance(scaled, dict) else scaled
            captured[part] = motion_common.absolute_points(
                homes[part]["joints"], homes[part]["pose"], part_deltas)

        data = {
            "arm": "full" if scope == "full" else (
                profile.get("arm") or ("dual" if scope == "dual" else scope)),
            "parts": record_parts,
            "trajectory_preset": preset,
            "trajectory_scale": scale,
        }
        if scope == "full":
            data["body_home_captured"] = True
        if len(parts) == 1:
            data["points"] = captured[parts[0]]
            data["home"] = homes[parts[0]]
        else:
            data["points"] = captured
            data["home"] = homes
        motion_common.save_captured(save_scope, data, preset, "blend")
        joint_path = motion_common.save_joint_variant_from_blend(save_scope, data, preset)
        print("== {} (x{}) ==".format(label, scale))
        print("  已写入 {}（混合 J/L）".format(os.path.basename(
            motion_common.captured_path(save_scope, preset, "blend"))))
        print("  已写入 {}（全关节）".format(os.path.basename(joint_path)))
        if scope == "full" and homes.get("body"):
            bj = homes["body"]["joints"]
            print("-- body（起点关节，rad）: {}".format(
                ", ".join("{:.3f}".format(float(v)) for v in bj)))
        for part in parts:
            print("-- {}".format(part))
            for index, point in enumerate(captured[part]):
                kind = "直线" if point["kind"] == "line" else "关节"
                print("点 {:2d}  {}  转弯 {} mm".format(
                    index, kind, point["threshold_mm"]))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("采集失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)