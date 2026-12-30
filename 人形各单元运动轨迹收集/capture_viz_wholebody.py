# -*- coding: utf-8 -*-
"""下发 2026-12-25 Viz 全身轨迹，录躯干/双臂关节，并判断是否同步到位。

复跑（高频 + 力控）：
  1. 启动 HumanoidRobotClient，确认已进高频
  2. 需要力控时在配置页打开力控
  3. 运行本脚本。脚本会先对齐到轨迹起点，再按原路点下发，同时录关节

  D:\\billy\\project\\Mech-Center_python\\python.exe tools\\人形各单元运动轨迹收集\\capture_viz_wholebody.py
  D:\\billy\\project\\Mech-Center_python\\python.exe tools\\人形各单元运动轨迹收集\\capture_viz_wholebody.py --place-scale 2
  D:\\billy\\project\\Mech-Center_python\\python.exe tools\\人形各单元运动轨迹收集\\capture_viz_wholebody.py --arm-speed 10 --body-speed 50
  D:\\billy\\project\\Mech-Center_python\\python.exe tools\\人形各单元运动轨迹收集\\capture_viz_wholebody.py --place-scale 1 --dry-run
  D:\\billy\\project\\Mech-Center_python\\python.exe tools\\人形各单元运动轨迹收集\\capture_viz_wholebody.py --analyze tools\\人形各单元运动轨迹收集\\capture_viz_wholebody\\latest\\joints.csv
"""
from __future__ import print_function

import argparse
import csv
import json
import os
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime

import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.abspath(os.path.join(ROOT, "..", "motion_compare"))
URDF = os.path.abspath(os.path.join(
    ROOT, "..", "..", "HumanoidRobotClient", ".cache", "pybullet_models",
    "5cc6d1f0246b2dbe6832", "robot.urdf"))
WAYPOINTS = os.path.join(ROOT, "viz_wholebody_20261225_waypoints.json")
OUT_ROOT = os.path.join(ROOT, "capture_viz_wholebody")
CLIENT_CONFIG = os.path.abspath(os.path.join(
    ROOT, "..", "..", "HumanoidRobotClient", "config.py"))

HOST = "192.168.0.161"
HTTP_PORT = 6540
ROS_PORT = 9090
MOVE_RAD_S = 0.03
STOP_HOLD_S = 0.25
ALIGN_SPEED = 20
ALIGN_TOL_RAD = 0.05
SETTLE_TOL_RAD = 0.04
SETTLE_HOLD_S = 0.35
MOVE_TIMEOUT_S = 240.0
ALIGN_TIMEOUT_S = 120.0
POST_TIMEOUT_S = 120.0
PLACE_SCALE = 2.0
BODY_NAMES = [
    "Calf_joint", "Thigh_joint", "Waist_joint", "Chest_joint",
    "Neck_joint", "Head_joint",
]
LEFT_NAMES = ["AR5-5_08L-W4C1C5-ZY2_joint_%d" % i for i in range(1, 8)]
RIGHT_NAMES = ["AR5-5_08R-W4C1C5-ZY2_joint_%d" % i for i in range(1, 8)]
LEFT_TCP = "AR5-5_08L-W4C1C5-ZY2_flan_link"
RIGHT_TCP = "AR5-5_08R-W4C1C5-ZY2_flan_link"
PART_NAMES = {
    "left": LEFT_NAMES,
    "right": RIGHT_NAMES,
    "body": BODY_NAMES,
}
HTTP_ARM = {
    "left": "left_arm",
    "right": "right_arm",
    "body": "body",
}


def http_json(path):
    url = "http://{}:{}{}".format(HOST, HTTP_PORT, path)
    with urllib.request.urlopen(url, timeout=3.0) as resp:
        return json.loads(resp.read().decode("utf-8"))


def post_json(path, payload, timeout=POST_TIMEOUT_S):
    url = "http://{}:{}{}".format(HOST, HTTP_PORT, path)
    body = json.dumps(payload).encode("utf-8")
    request = urllib.request.Request(
        url, data=body, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as resp:
            text = resp.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode("utf-8", "replace")
        raise RuntimeError("HTTP {} {}".format(exc.code, detail))
    except urllib.error.URLError as exc:
        raise RuntimeError("连不上 {}: {}".format(url, exc.reason))
    parsed = json.loads(text)
    if parsed.get("status") == "error":
        raise RuntimeError(parsed.get("message") or text)
    return parsed


def load_plan():
    with open(WAYPOINTS, "r", encoding="utf-8") as handle:
        return json.load(handle)


def apply_place_scale(plan, scale):
    """把 l_place 躯干下放行程按比例拉长，l_place_home_1 仍回到接近点，抬起行程一起变长。"""
    scale = float(scale)
    if scale <= 0.0:
        raise RuntimeError("place-scale 必须大于 0")
    moves = {move.get("name"): move for move in (plan.get("moves") or [])}
    approach = moves.get("l_approach_place_1") or {}
    place = moves.get("l_place") or {}
    start = ((approach.get("body") or [[]])[-1]) or []
    down = ((place.get("body") or [[]])[-1]) or []
    if len(start) < 6 or len(down) < 6:
        raise RuntimeError("放置段躯干路点不完整，不能放大行程")
    scaled = [float(start[i]) + scale * (float(down[i]) - float(start[i])) for i in range(6)]
    place["body"] = [scaled]
    dq = [scaled[i] - float(start[i]) for i in range(6)]
    print("放置段躯干行程 scale={:.2f}  dq_deg={}".format(
        scale, ["{:.2f}".format(v * 180.0 / 3.141592653589793) for v in dq]))
    return plan


def load_recorder():
    if TOOLS not in sys.path:
        sys.path.insert(0, TOOLS)
    import motion_common
    rec = motion_common.JointRecorder(
        HOST, ROS_PORT, "2", parts=("left", "right", "body"), http_port=HTTP_PORT)
    rec.start()
    rec.wait_first(8.0)
    return rec


def write_csv(path, series):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fields = ["t"]
    for part, n in (("left", 7), ("right", 7), ("body", 6)):
        for i in range(n):
            fields.append("{}_j{}".format(part, i + 1))
    t0 = None
    rows = []
    left = series.get("left") or []
    right = series.get("right") or []
    body = series.get("body") or []
    if not left or not right or not body:
        raise RuntimeError("关节序列不完整，无法写 csv")
    # 以 left 时间为基准，最近邻对齐另外两路
    for t, q in left:
        if t0 is None:
            t0 = t
        row = {"t": t - t0}
        for i, v in enumerate(q):
            row["left_j{}".format(i + 1)] = v
        rq = nearest(right, t)
        bq = nearest(body, t)
        for i, v in enumerate(rq):
            row["right_j{}".format(i + 1)] = v
        for i, v in enumerate(bq):
            row["body_j{}".format(i + 1)] = v
        rows.append(row)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    return rows


def nearest(series, t):
    best = series[0]
    best_dt = abs(series[0][0] - t)
    for item in series:
        dt = abs(item[0] - t)
        if dt < best_dt:
            best = item
            best_dt = dt
    return best[1]


def read_csv(path):
    rows = []
    with open(path, "r", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for raw in reader:
            row = {"t": float(raw["t"])}
            for part, n in (("left", 7), ("right", 7), ("body", 6)):
                row[part] = [float(raw["{}_j{}".format(part, i + 1)]) for i in range(n)]
            rows.append(row)
    return rows


def speeds(rows, part):
    out = [0.0]
    for i in range(1, len(rows)):
        dt = rows[i]["t"] - rows[i - 1]["t"]
        if dt <= 1e-4:
            out.append(0.0)
            continue
        dq = np.array(rows[i][part]) - np.array(rows[i - 1][part])
        out.append(float(np.max(np.abs(dq))) / dt)
    return out


def moving_mask(speed):
    moving = [v >= MOVE_RAD_S for v in speed]
    # 填上短暂掉速，避免把一段运动切碎
    hold = max(1, int(round(STOP_HOLD_S / 0.05)))
    filled = list(moving)
    last = -10 ** 9
    for i, flag in enumerate(moving):
        if flag:
            last = i
        elif i - last <= hold:
            filled[i] = True
    return filled


def segments(mask, times):
    segs = []
    start = None
    for i, flag in enumerate(mask):
        if flag and start is None:
            start = i
        elif (not flag) and start is not None:
            segs.append((start, i - 1))
            start = None
    if start is not None:
        segs.append((start, len(mask) - 1))
    out = []
    for a, b in segs:
        if times[b] - times[a] >= 0.15:
            out.append((a, b))
    return out


def load_fk():
    try:
        import pybullet as p
    except ImportError:
        return None
    if not os.path.isfile(URDF):
        return None
    cid = p.connect(p.DIRECT)
    robot = p.loadURDF(URDF, useFixedBase=True)
    name_to_idx = {}
    link_to_idx = {}
    for i in range(p.getNumJoints(robot)):
        info = p.getJointInfo(robot, i)
        name_to_idx[info[1].decode("utf-8")] = i
        link_to_idx[info[12].decode("utf-8")] = i
    return p, cid, robot, name_to_idx, link_to_idx


def fk_world_mm(fk, body, left, right):
    p, _cid, robot, name_to_idx, link_to_idx = fk
    for name, value in zip(BODY_NAMES, body):
        p.resetJointState(robot, name_to_idx[name], float(value))
    for name, value in zip(LEFT_NAMES, left):
        p.resetJointState(robot, name_to_idx[name], float(value))
    for name, value in zip(RIGHT_NAMES, right):
        p.resetJointState(robot, name_to_idx[name], float(value))
    left_xyz = np.array(p.getLinkState(robot, link_to_idx[LEFT_TCP], computeForwardKinematics=True)[4]) * 1000.0
    right_xyz = np.array(p.getLinkState(robot, link_to_idx[RIGHT_TCP], computeForwardKinematics=True)[4]) * 1000.0
    return left_xyz, right_xyz


def path_stats(points):
    if len(points) < 2:
        return 0.0, 0.0, 0.0
    chord = float(np.linalg.norm(points[-1] - points[0]))
    length = 0.0
    worst = 0.0
    a = points[0]
    b = points[-1]
    ab = b - a
    denom = float(np.dot(ab, ab))
    for i in range(1, len(points)):
        length += float(np.linalg.norm(points[i] - points[i - 1]))
        pt = points[i]
        if denom < 1e-9:
            dev = float(np.linalg.norm(pt - a))
        else:
            t = float(np.dot(pt - a, ab) / denom)
            t = max(0.0, min(1.0, t))
            dev = float(np.linalg.norm(pt - (a + t * ab)))
        worst = max(worst, dev)
    return chord, length, worst


def match_plan(rows, a, b, plans):
    end_left = np.array(rows[b]["left"])
    end_right = np.array(rows[b]["right"])
    end_body = np.array(rows[b]["body"])
    best = None
    best_err = 1e9
    for plan in plans:
        err = 0.0
        if plan.get("left"):
            err += float(np.max(np.abs(end_left - np.array(plan["left"][-1]))))
        if plan.get("right"):
            err += float(np.max(np.abs(end_right - np.array(plan["right"][-1]))))
        if plan.get("body"):
            err += float(np.max(np.abs(end_body - np.array(plan["body"][-1]))))
        if err < best_err:
            best_err = err
            best = plan
    if best is None or best_err > 0.25:
        return None, best_err
    return best, best_err


def analyze(rows, out_dir):
    times = [r["t"] for r in rows]
    left_m = moving_mask(speeds(rows, "left"))
    right_m = moving_mask(speeds(rows, "right"))
    body_m = moving_mask(speeds(rows, "body"))
    any_m = [a or b or c for a, b, c in zip(left_m, right_m, body_m)]
    segs = segments(any_m, times)
    plans = []
    if os.path.isfile(WAYPOINTS):
        with open(WAYPOINTS, "r", encoding="utf-8") as handle:
            plans = json.load(handle).get("moves") or []
    fk = load_fk()
    lines = []
    lines.append("samples={} duration={:.2f}s segments={}".format(
        len(rows), times[-1] - times[0] if times else 0.0, len(segs)))
    try:
        mode = http_json("/api/v1/motion_mode")
        mode_name = (mode.get("data") or mode).get("motion_mode")
        lines.append("motion_mode={}".format(mode_name))
        if mode_name != "rt":
            lines.append("!! 当前不是高频。这次复跑要求高频+力控，不要用 NRT。")
    except Exception as exc:
        lines.append("motion_mode=unknown ({})".format(exc))
    try:
        diag = http_json("/api/v1/diagnostics")
        arms = ((diag.get("data") or diag).get("arms") or {})
        left = arms.get("left_arm") or {}
        lines.append("force_control_on={} wanted={}".format(
            left.get("force_control_on"), left.get("force_control_wanted")))
        if not left.get("force_control_on") and not left.get("force_control_wanted"):
            lines.append("!! 力控未开。请在配置页打开力控后再跑。")
    except Exception as exc:
        lines.append("force_control=unknown ({})".format(exc))

    if not segs:
        lines.append("没有检测到明显运动。请确认脚本已成功下发轨迹。")
    for idx, (a, b) in enumerate(segs, 1):
        t0 = times[a]
        t1 = times[b]
        def span(mask):
            ids = [i for i in range(a, b + 1) if mask[i]]
            if not ids:
                return None
            return times[ids[0]] - t0, times[ids[-1]] - t0
        left_span = span(left_m)
        right_span = span(right_m)
        body_span = span(body_m)
        plan, err = match_plan(rows, a, b, plans)
        title = plan["name"] if plan else "unmatched"
        lines.append("")
        lines.append("[{}] {}  t={:.2f}..{:.2f}s  match_err={:.3f} rad".format(
            idx, title, t0, t1, err if plan else -1.0))
        for name, item in (("left", left_span), ("right", right_span), ("body", body_span)):
            if item is None:
                lines.append("  {} idle".format(name))
            else:
                lines.append("  {} move {:.2f}..{:.2f}s  dur={:.2f}s".format(
                    name, item[0], item[1], item[1] - item[0]))
        if body_span and left_span:
            lag = left_span[1] - body_span[1]
            lines.append("  body_finish_before_left={:.2f}s".format(lag))
            if lag > 0.4:
                lines.append("  !! 躯干先停、左臂还在走。高频下腰应和较长那条臂同一帧数结束")
        if body_span and right_span:
            lag = right_span[1] - body_span[1]
            lines.append("  body_finish_before_right={:.2f}s".format(lag))
            if lag > 0.4:
                lines.append("  !! 躯干先停、右臂还在走。高频下腰应和较长那条臂同一帧数结束")
        if fk is not None:
            left_pts = []
            right_pts = []
            step = max(1, (b - a) // 80)
            for i in range(a, b + 1, step):
                lw, rw = fk_world_mm(fk, rows[i]["body"], rows[i]["left"], rows[i]["right"])
                left_pts.append(lw)
                right_pts.append(rw)
            lc, ll, ld = path_stats(left_pts)
            rc, rl, rd = path_stats(right_pts)
            lines.append("  left  TCP world chord={:.1f} path={:.1f} max_dev={:.1f} mm".format(lc, ll, ld))
            lines.append("  right TCP world chord={:.1f} path={:.1f} max_dev={:.1f} mm".format(rc, rl, rd))
        if plan:
            lines.append("  plan arm_vel={} body_vel={}".format(
                plan.get("arm_velocity"), plan.get("body_velocity")))

    report = "\n".join(lines) + "\n"
    report_path = os.path.join(out_dir, "report.txt")
    with open(report_path, "w", encoding="utf-8") as handle:
        handle.write(report)
    print(report)
    print("report:", report_path)
    if fk is not None:
        fk[0].disconnect()


def viz_speed(velocity):
    return max(1, int(round(float(velocity) * 100.0)))


def speed_percent(value, name):
    speed = int(round(float(value)))
    if speed < 1 or speed > 100:
        raise RuntimeError("{} 必须在 1 到 100 之间".format(name))
    return speed


def move_speeds(move, arm_speed=None, body_speed=None):
    if arm_speed is None:
        arm = viz_speed(move.get("arm_velocity") or 0.03)
    else:
        arm = speed_percent(arm_speed, "双臂速度")
    if body_speed is None:
        body = viz_speed(move.get("body_velocity") or 0.5)
    else:
        body = speed_percent(body_speed, "躯干速度")
    return arm, body


def blend_mm(blend):
    if blend is None:
        return None
    return int(round(float(blend) * 1000.0))


def joint_waypoint(part, joints, speed, blend):
    names = PART_NAMES[part]
    item = {
        "type": "joint",
        "target_positions": dict(
            (names[i], float(joints[i])) for i in range(len(names))),
        "speed": int(speed),
    }
    threshold = blend_mm(blend)
    if threshold is not None:
        item["threshold"] = threshold
    return item


def build_part_waypoints(part, points, blends, speed):
    waypoints = []
    for i, joints in enumerate(points):
        blend = None
        if blends and i < len(blends):
            blend = blends[i]
        waypoints.append(joint_waypoint(part, joints, speed, blend))
    return waypoints


def current_mode():
    mode = http_json("/api/v1/motion_mode")
    data = mode.get("data") or mode
    return data.get("motion_mode") or "nrt", data.get("arms") or {}


def print_runtime_status():
    mode_name = "unknown"
    arms_mode = {}
    try:
        mode_name, arms_mode = current_mode()
        print("当前 motion_mode =", mode_name, "arms =", arms_mode)
        if mode_name != "rt":
            print("当前不是高频，将按 NRT 接口下发。要高频请先在 Client 进入高频。")
        mixed = [name for name, value in arms_mode.items() if value and value != mode_name]
        if mixed:
            print("!! 左右臂/躯干运行模式不一致：{}。请先在 Client 重新进入高频，再跑脚本。".format(
                arms_mode))
    except Exception as exc:
        print("读 motion_mode 失败:", exc)
    try:
        diag = http_json("/api/v1/diagnostics")
        arms = ((diag.get("data") or diag).get("arms") or {})
        left = arms.get("left_arm") or {}
        print("力控 on/wanted =", left.get("force_control_on"), left.get("force_control_wanted"))
        if not left.get("force_control_on") and not left.get("force_control_wanted"):
            print("力控未开。需要力控时请先在配置页打开，再跑本脚本。")
        stopped = [name for name, info in arms.items()
                   if isinstance(info, dict) and info.get("stopped")]
        if stopped:
            print("!! 这些部件处于停止：{}。请先 reset。".format(", ".join(stopped)))
    except Exception as exc:
        print("读力控状态失败:", exc)
    return mode_name


def max_joint_error(current, target):
    peak = 0.0
    for have, want in zip(current, target):
        peak = max(peak, abs(float(have) - float(want)))
    return peak


def parts_busy():
    try:
        diag = http_json("/api/v1/diagnostics")
        arms = ((diag.get("data") or diag).get("arms") or {})
        busy = []
        for name in ("left_arm", "right_arm", "body"):
            info = arms.get(name) or {}
            if info.get("busy"):
                busy.append(name)
        return busy
    except Exception:
        return []


def wait_idle(timeout, label):
    deadline = time.time() + timeout
    while time.time() < deadline:
        busy = parts_busy()
        if not busy:
            return
        print("\r{} 等待空闲: {}".format(label, ",".join(busy)), end="")
        sys.stdout.flush()
        time.sleep(0.2)
    print("")
    raise RuntimeError("{} 等待空闲超时: {}".format(label, ",".join(parts_busy())))


def recent_peak_speed(series, part, window_s):
    samples = series.get(part) or []
    if len(samples) < 2:
        return 0.0
    t_end = samples[-1][0]
    peak = 0.0
    prev = None
    for t, q in samples:
        if t < t_end - window_s:
            prev = (t, q)
            continue
        if prev is not None:
            dt = t - prev[0]
            if dt > 1e-4:
                dq = max(abs(a - b) for a, b in zip(q, prev[1]))
                peak = max(peak, dq / dt)
        prev = (t, q)
    return peak


def wait_settled(rec, targets, timeout, label):
    deadline = time.time() + timeout
    stable_since = None
    last_print = 0.0
    while time.time() < deadline:
        if rec.error:
            raise RuntimeError(rec.error)
        latest, series = rec.snapshot()
        missing = [part for part in targets if part not in latest]
        if missing:
            time.sleep(0.1)
            continue
        errs = []
        moving = False
        for part, target in targets.items():
            err = max_joint_error(latest[part], target)
            errs.append("{}={:.3f}".format(part, err))
            if err > SETTLE_TOL_RAD:
                moving = True
            if recent_peak_speed(series, part, SETTLE_HOLD_S) >= MOVE_RAD_S:
                moving = True
        now = time.time()
        if now - last_print >= 0.5:
            print("\r{} {}".format(label, " ".join(errs)), end="")
            sys.stdout.flush()
            last_print = now
        if not moving:
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= SETTLE_HOLD_S:
                print("")
                return
        else:
            stable_since = None
        time.sleep(0.1)
    print("")
    latest, _series = rec.snapshot()
    details = []
    for part, target in targets.items():
        if part in latest:
            details.append("{} {:.3f} rad".format(
                part, max_joint_error(latest[part], target)))
    raise RuntimeError("{} 到位超时: {}".format(label, "，".join(details)))


def stop_all():
    for part in ("left", "right", "body"):
        try:
            post_json("/api/v1/arm/{}/stop".format(HTTP_ARM[part]), {}, timeout=5.0)
        except Exception as exc:
            print("停止 {} 失败: {}".format(part, exc))


def read_wholebody_sync():
    """读配置页保存的运动规划。读不到时按默认对齐时间轴。"""
    values = {}
    try:
        with open(CLIENT_CONFIG, "r", encoding="utf-8") as handle:
            exec(compile(handle.read(), CLIENT_CONFIG, "exec"), values)
    except Exception:
        return True
    return bool(values.get("wholebody_sync", True))


def send_dual(mode, left_wps, right_wps, body_wps, wholebody_sync=True):
    payload = {
        "left_arm": {"waypoints": left_wps},
        "right_arm": {"waypoints": right_wps},
        "wholebody_sync": bool(wholebody_sync),
    }
    if body_wps:
        payload["body"] = {"waypoints": body_wps}
    if mode == "rt":
        payload["period_s"] = 0.02
        path = "/api/v1/arm/servo_waypoints_dual"
    else:
        path = "/api/v1/arm/move_trajectory_dual"
    last_exc = None
    for attempt in range(8):
        if attempt:
            time.sleep(0.4)
        try:
            wait_idle(30.0, "下发前")
            parsed = post_json(path, payload)
            data = parsed.get("data") or {}
            return data.get("task_id")
        except Exception as exc:
            last_exc = exc
            text = str(exc)
            if ("busy" in text.lower() or "正在运动" in text
                    or "Already running" in text):
                continue
            raise
    raise last_exc


def send_points(mode, left, right, body, left_blend, right_blend, body_blend,
                arm_speed, body_speed, label, wholebody_sync=True):
    left_wps = build_part_waypoints("left", left, left_blend, arm_speed)
    right_wps = build_part_waypoints("right", right, right_blend, arm_speed)
    body_wps = build_part_waypoints("body", body, body_blend, body_speed)
    print("{} 下发 left={} right={} body={} arm_speed={} body_speed={} sync={}".format(
        label, len(left_wps), len(right_wps), len(body_wps), arm_speed, body_speed,
        "对齐时间轴" if wholebody_sync else "分开规划"))
    task_id = send_dual(mode, left_wps, right_wps, body_wps, wholebody_sync)
    print("{} 已受理 task_id={}".format(label, task_id))
    return {
        "left": left[-1],
        "right": right[-1],
        "body": body[-1],
    }


def align_to_start(rec, plan, mode, arm_speed=None, body_speed=None, wholebody_sync=True):
    start = plan.get("start") or {}
    latest, _series = rec.snapshot()
    gaps = []
    for part in ("left", "right", "body"):
        target = start.get(part)
        if not target or part not in latest:
            continue
        err = max_joint_error(latest[part], target)
        if err > ALIGN_TOL_RAD:
            gaps.append((part, err))
    if not gaps:
        print("已在轨迹起点附近（< {:.3f} rad）".format(ALIGN_TOL_RAD))
        return
    for part, err in gaps:
        print("{} 距起点最大 {:.3f} rad，先对齐".format(part, err))
    targets = send_points(
        mode,
        [start["left"]],
        [start["right"]],
        [start["body"]],
        [0],
        [0],
        [0],
        ALIGN_SPEED if arm_speed is None else speed_percent(arm_speed, "双臂速度"),
        ALIGN_SPEED if body_speed is None else speed_percent(body_speed, "躯干速度"),
        "对齐起点",
        wholebody_sync,
    )
    wait_settled(rec, targets, ALIGN_TIMEOUT_S, "对齐中")
    wait_idle(30.0, "对齐后")


def replay_moves(rec, plan, mode, arm_speed=None, body_speed=None, wholebody_sync=True):
    last_right = None
    latest, _series = rec.snapshot()
    if "right" in latest:
        last_right = list(latest["right"])
    for move in plan.get("moves") or []:
        name = move.get("name") or "move"
        left = move.get("left") or []
        right = list(move.get("right") or [])
        body = move.get("body") or []
        if not left:
            raise RuntimeError("{} 左臂路点为空".format(name))
        if not right:
            if last_right is None:
                latest, _series = rec.snapshot()
                last_right = list(latest.get("right") or [])
            if not last_right:
                raise RuntimeError("{} 右臂需要保持当前关节，但读不到右臂关节".format(name))
            right = [list(last_right)]
            print("{} 右臂无路点，保持当前关节".format(name))
        seg_arm, seg_body = move_speeds(move, arm_speed, body_speed)
        targets = send_points(
            mode,
            left,
            right,
            body,
            move.get("left_blend"),
            move.get("right_blend") if move.get("right") else [0],
            move.get("body_blend"),
            seg_arm,
            seg_body,
            name,
            wholebody_sync,
        )
        wait_settled(rec, targets, MOVE_TIMEOUT_S, name)
        wait_idle(30.0, name + " 结束后")
        last_right = list(right[-1])


def save_capture(out_dir, latest, stamp, series, extra_meta):
    csv_path = os.path.join(out_dir, "joints.csv")
    write_csv(csv_path, series)
    meta = {"host": HOST, "stamp": stamp}
    meta.update(extra_meta or {})
    with open(os.path.join(out_dir, "meta.json"), "w", encoding="utf-8") as handle:
        json.dump(meta, handle, indent=2)
    if os.path.isdir(latest):
        for name in os.listdir(latest):
            try:
                os.remove(os.path.join(latest, name))
            except OSError:
                pass
    else:
        os.makedirs(latest)
    for name in os.listdir(out_dir):
        src = os.path.join(out_dir, name)
        dst = os.path.join(latest, name)
        with open(src, "rb") as hin, open(dst, "wb") as hout:
            hout.write(hin.read())
    print("csv:", csv_path)
    return csv_path


def capture(record_only=False, place_scale=PLACE_SCALE, arm_speed=None, body_speed=None,
            wholebody_sync=None):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = os.path.join(OUT_ROOT, stamp)
    latest = os.path.join(OUT_ROOT, "latest")
    os.makedirs(out_dir, exist_ok=True)
    print("连接机器人 {}:{} / rosbridge {}".format(HOST, HTTP_PORT, ROS_PORT))
    mode_name = print_runtime_status()
    if wholebody_sync is None:
        wholebody_sync = read_wholebody_sync()
    print("运动规划 {}".format("躯干和双臂对齐时间轴" if wholebody_sync else "躯干和双臂分开规划"))
    plan = apply_place_scale(load_plan(), place_scale)
    if arm_speed is None and body_speed is None:
        print("速度沿用 Viz 分段：双臂/躯干按各段原百分比")
    else:
        print("速度覆盖 双臂={} 躯干={}".format(
            "Viz分段" if arm_speed is None else speed_percent(arm_speed, "双臂速度"),
            "Viz分段" if body_speed is None else speed_percent(body_speed, "躯干速度")))
    rec = load_recorder()
    error = None
    try:
        if record_only:
            print("只录关节。结束后 Ctrl+C。")
            while True:
                latest_q, series = rec.snapshot()
                n = min(len(series.get("left") or []), len(series.get("right") or []),
                        len(series.get("body") or []))
                print("\r samples left/right/body ~= {}".format(n), end="")
                sys.stdout.flush()
                time.sleep(0.5)
        else:
            print("开始下发轨迹并录关节。中途 Ctrl+C 会停止运动。")
            align_to_start(rec, plan, mode_name, arm_speed, body_speed, wholebody_sync)
            replay_moves(rec, plan, mode_name, arm_speed, body_speed, wholebody_sync)
            print("轨迹下发完成")
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，停止运动和记录")
        if not record_only:
            stop_all()
        error = "interrupted"
    except Exception as exc:
        error = str(exc)
        print("\n下发失败:", exc)
        stop_all()
    rec.stop()
    _latest, series = rec.snapshot()
    csv_path = save_capture(
        out_dir, latest, stamp, series,
        {"mode": mode_name, "record_only": record_only, "error": error,
         "place_scale": place_scale, "arm_speed": arm_speed, "body_speed": body_speed,
         "wholebody_sync": wholebody_sync})
    analyze(read_csv(csv_path), out_dir)
    if error and error != "interrupted":
        raise SystemExit(1)


def dry_run(place_scale=PLACE_SCALE, arm_speed=None, body_speed=None):
    plan = apply_place_scale(load_plan(), place_scale)
    start = plan.get("start") or {}
    print("起点 left/right/body:")
    print(" ", start.get("left"))
    print(" ", start.get("right"))
    print(" ", start.get("body"))
    dummy_right = start.get("right") or [0.0] * 7
    for move in plan.get("moves") or []:
        right = move.get("right") or [dummy_right]
        seg_arm, seg_body = move_speeds(move, arm_speed, body_speed)
        print("{} left={} right={} body={} arm_speed={} body_speed={} hold_right={}".format(
            move.get("name"),
            len(move.get("left") or []),
            len(move.get("right") or []),
            len(move.get("body") or []),
            seg_arm,
            seg_body,
            bool(move.get("hold_right")),
        ))
        left_wps = build_part_waypoints(
            "left", move.get("left") or [], move.get("left_blend"),
            seg_arm)
        print("  first left wp speed/threshold",
              left_wps[0].get("speed"), left_wps[0].get("threshold"))


def main():
    global HOST
    parser = argparse.ArgumentParser()
    parser.add_argument("--analyze", default="", help="只分析已有 joints.csv")
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--record-only", action="store_true", help="只录关节，不下发")
    parser.add_argument("--dry-run", action="store_true", help="只打印将要下发的路点，不连机器人")
    parser.add_argument("--place-scale", type=float, default=PLACE_SCALE,
                        help="放置段躯干上下行程倍数，1 为原始 Viz 行程")
    parser.add_argument("--arm-speed", type=int, default=None,
                        help="双臂速度百分比 1-100。不填则沿用各段 Viz 速度")
    parser.add_argument("--body-speed", type=int, default=None,
                        help="躯干速度百分比 1-100。不填则沿用各段 Viz 速度")
    parser.add_argument("--sync", action="store_true",
                        help="躯干和双臂对齐时间轴。不填则读配置页")
    parser.add_argument("--split", action="store_true",
                        help="躯干和双臂分开规划。不填则读配置页")
    args = parser.parse_args()
    if args.sync and args.split:
        parser.error("--sync 和 --split 只能选一个")
    wholebody_sync = True if args.sync else (False if args.split else None)
    HOST = args.host
    if args.arm_speed is not None:
        speed_percent(args.arm_speed, "双臂速度")
    if args.body_speed is not None:
        speed_percent(args.body_speed, "躯干速度")
    if args.analyze:
        csv_path = os.path.abspath(args.analyze)
        analyze(read_csv(csv_path), os.path.dirname(csv_path))
        return
    if args.dry_run:
        dry_run(place_scale=args.place_scale, arm_speed=args.arm_speed,
                body_speed=args.body_speed)
        return
    capture(record_only=args.record_only, place_scale=args.place_scale,
            arm_speed=args.arm_speed, body_speed=args.body_speed,
            wholebody_sync=wholebody_sync)


if __name__ == "__main__":
    main()
