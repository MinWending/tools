# -*- coding: utf-8 -*-
"""按会话下发并录关节曲线。

示例:
  python run_motion.py --session nrt_single_speed50 --host 192.168.71.51 --generation 1.5
  python run_motion.py --mode nrt --speed 50 --arm single --host 192.168.0.161 --generation 2
"""
from __future__ import print_function

import argparse
import json
import os
import sys
import threading
import time

import motion_common

_TOOLS = os.path.dirname(motion_common.ROOT)
if _TOOLS not in sys.path:
    sys.path.insert(0, _TOOLS)
import convert_arm_points_15_to_2 as arm_convert

ARM = "right"
V_ON = 0.05
V_OFF = 0.03
MOTION_HOLD_S = 0.8
# 对齐路点 0：两代各自关节角不同，只保证都到达本机轨迹第 0 点。
ALIGN_JOINT_TOL_RAD = 0.05
BODY_ALIGN_TOL_RAD = 0.12
ALIGN_SPEED = 30
BODY_SEND_RETRY_SLEEP_S = 0.25
BODY_SEND_RETRY_MAX = 12
BODY_SEND_RETRY_MAX_SYNC = 48
BODY_INSERT_MAX_WAIT_S = 120.0
BODY_INSERT_INITIAL_DELAY_15_S = 2.5
LAUNCH_RETRY_MAX = 6
LAUNCH_RETRY_SLEEP_S = 0.4
_pending_body_threads = []


def wait_until(predicate, timeout, label, progress_fn=None):
    deadline = time.monotonic() + timeout
    next_note = time.monotonic()
    while time.monotonic() < deadline:
        if predicate():
            return True
        now = time.monotonic()
        if now >= next_note:
            if progress_fn is not None:
                try:
                    print(progress_fn())
                except Exception:
                    print(label)
            else:
                print(label)
            next_note = now + 2.0
        time.sleep(0.05)
    return False


# 1.5 单臂 NRT MoveL 密化步数；2 代 blend 默认不改动 J/L（仅 --gen2-line-steps>=2 才收成关节）
RETARGET_LINE_STEPS = {"std": 4, "lg": 6, "xl": 8}


def resolve_gen2_line_steps(cli_value, spec=None, preset="std"):
    """blend 混合轨迹：默认 0=保留关节/直线交替；>=2 才把直线段胸口插值成关节密点。"""
    if cli_value is not None:
        return int(cli_value)
    return 0

_ARM_PAIR = None


def _arm_pair():
    global _ARM_PAIR
    if _ARM_PAIR is None:
        _ARM_PAIR = arm_convert.ArmPair()
    return _ARM_PAIR


def tcp_arm_base(generation, side, joints):
    """臂基座下法兰位置 (m)，供 1.5 关节路点转弯半径折算。"""
    gen_key = "15" if motion_common.normalize_generation(generation) == "1.5" else "2"
    pair = _arm_pair()
    spec = arm_convert.ARM[gen_key][side]
    urdf = pair.urdf15 if gen_key == "15" else pair.urdf2
    chain = arm_convert.chain_of(urdf, spec)
    tf = arm_convert.fk(chain, [float(v) for v in joints])
    return [float(tf[0, 3]), float(tf[1, 3]), float(tf[2, 3])]


def _lerp_joints(a, b, t):
    ta = float(t)
    return [(1.0 - ta) * float(a[i]) + ta * float(b[i]) for i in range(7)]


def _pose_from_fk(generation, side, joints):
    gen_key = "15" if motion_common.normalize_generation(generation) == "1.5" else "2"
    pair = _arm_pair()
    spec = arm_convert.ARM[gen_key][side]
    urdf = pair.urdf15 if gen_key == "15" else pair.urdf2
    chain = arm_convert.chain_of(urdf, spec)
    tf = arm_convert.fk(chain, [float(v) for v in joints])
    p = arm_convert.xyz_quat(tf)
    return {
        "position": [p[0], p[1], p[2]],
        "orientation": [p[3], p[4], p[5], p[6]],
    }


def _append_pose_waypoint(out, generation, side, joints, blend):
    joints = [float(v) for v in joints]
    if out and motion_common.max_joint_error(out[-1]["joints"], joints) < 1e-3:
        return
    pose = _pose_from_fk(generation, side, joints)
    out.append({
        "kind": "line",
        "joints": joints,
        "threshold_mm": blend,
        "pose": pose,
        "tcp_position": [float(v) for v in pose["position"]],
    })


def prepare_points_for_15(
    raw_points, side, preset, mode, dispatch_scope=None, trajectory_style=None):
    """joint 会话：各 scope 均全关节；blend 单臂密化 MoveL，双臂/全身保留 J/L。"""
    mode = str(mode or "nrt").strip().lower()
    style = motion_common.normalize_trajectory_style(trajectory_style or "blend")
    scope = ""
    if dispatch_scope:
        try:
            scope = motion_common.normalize_scope(dispatch_scope)
        except ValueError:
            scope = ""
    if style == "joint":
        blend = motion_common.CONTINUOUS_BLEND_MM
        out = []
        for point in raw_points:
            out.append({
                "kind": "joint",
                "joints": [float(v) for v in point["joints"]],
                "threshold_mm": int(point.get("threshold_mm") or blend),
            })
        return out
    if mode == "nrt" and scope not in ("full", "dual"):
        return expand_continuous_movel_15(raw_points, side, preset)
    return [dict(p) for p in raw_points]


# 与 1.5 SDK「路点过近」同量级（臂端 skip 约 0.01 rad）
LEADING_DROP_TOL_RAD = 0.025


def _arms_joint_line_mixed(points_by_part):
    for part in ("left", "right"):
        if part not in points_by_part:
            continue
        kinds = [str(p.get("kind") or "joint").lower() for p in points_by_part[part]]
        if "joint" in kinds and "line" in kinds:
            return True
    return False


def demote_lines_to_joints_for_15(points_by_part, dispatch_scope, label=""):
    """1.5 双臂/全身：采集的 MoveL 位姿与当前机型预检常 rc=8，对比跑数改为示教关节 AbsJ。"""
    try:
        scope = motion_common.normalize_scope(dispatch_scope)
    except ValueError:
        return
    if scope not in ("dual", "full"):
        return
    tag = label or ""
    for part in ("left", "right"):
        if part not in points_by_part:
            continue
        pts = points_by_part[part]
        n_line = 0
        out = []
        for pt in pts:
            if pt.get("kind") == "line":
                n_line += 1
                out.append({
                    "kind": "joint",
                    "joints": [float(v) for v in pt["joints"]],
                    "threshold_mm": int(pt.get("threshold_mm", 30)),
                })
            else:
                out.append(dict(pt))
        if n_line:
            print(
                "{}1.5 {}：{} 段直线改为关节路点（绕开 MoveL 预检 rc=8）".format(
                    tag, part, n_line))
            points_by_part[part] = out


def drop_leading_coincident_arm_points(
    points_by_part, host, http_port, tol=LEADING_DROP_TOL_RAD, label="",
    dispatch_scope=None):
    """对齐路点 0 后去掉臂前导与当前关节重合的点，并同步裁躯干路点数量。"""
    tag = label or ""
    arm_parts = [p for p in points_by_part if p in ("left", "right")]
    if not arm_parts:
        return
    scope_tag = ""
    if dispatch_scope:
        try:
            scope_tag = motion_common.normalize_scope(dispatch_scope)
        except ValueError:
            scope_tag = ""
    if scope_tag in ("dual", "full"):
        print(
            "{}双臂/全身：保留路点 0（由 SDK 跳过重合关节，不客户端裁剪）".format(tag))
        return
    if _arms_joint_line_mixed(points_by_part):
        # 裁掉首点关节会让第一点变成 MoveL，示教肘角/种子断档，后续 MoveL 预检 rc=8。
        print(
            "{}J/L 交替：保留路点 0 关节（SDK 会跳过与当前重合的 AbsJ）".format(tag))
        return
    drop_n = None
    notes = []
    for part in arm_parts:
        pts = list(points_by_part[part])
        joints, _, _ = motion_common.fetch_arm(host, http_port, part)
        n_drop = 0
        while pts and motion_common.max_joint_error(pts[0]["joints"], joints) < tol:
            pts.pop(0)
            n_drop += 1
        if not pts:
            raise RuntimeError(
                "{} 前导路点与当前关节全部重合，没有可下发的运动".format(part))
        if drop_n is None:
            drop_n = n_drop
        elif n_drop != drop_n:
            drop_n = min(drop_n, n_drop)
        notes.append((part, n_drop))
    if drop_n is None or drop_n <= 0:
        return
    for part in arm_parts:
        points_by_part[part] = points_by_part[part][drop_n:]
    if "body" in points_by_part:
        body = points_by_part["body"]
        if len(body) <= drop_n:
            raise RuntimeError("躯干路点不足以裁掉与臂同步的前 {} 点".format(drop_n))
        points_by_part["body"] = body[drop_n:]
    print(
        "{}跳过与当前重合的前导路点 {} 个（{}）".format(
            tag, drop_n, "、".join("{}:{}".format(p, n) for p, n in notes)))


def assert_arm_trajectory_movable(points_by_part, label=""):
    """相邻路点要有足够跨度，否则 NRT 可能受理后几乎不动。"""
    for part in ("left", "right"):
        if part not in points_by_part:
            continue
        pts = points_by_part[part]
        if len(pts) < 2:
            raise RuntimeError("{} {} 路点不足 2 个".format(label, part))
        best = 0.0
        for index in range(len(pts) - 1):
            step = motion_common.max_joint_error(
                pts[index]["joints"], pts[index + 1]["joints"])
            best = max(best, step)
        if best < 0.015:
            raise RuntimeError(
                "{} {} 相邻路点最大步长仅 {:.4f} rad，请检查对齐/前导裁剪".format(
                    label, part, best))


def expand_continuous_movel_15(points, side, preset="std"):
    """1.5 NRT：密化后全走 MoveL（单 movel 队列 + zone），避免 AbsJ/L 交替段间停。"""
    blend = motion_common.CONTINUOUS_BLEND_MM
    steps = RETARGET_LINE_STEPS.get(motion_common.normalize_preset(preset), 6)
    out = []
    for index, point in enumerate(points):
        joints_end = [float(v) for v in point["joints"]]
        if point["kind"] == "line" and index > 0 and steps > 1:
            joints_start = out[-1]["joints"] if out else points[index - 1]["joints"]
            for step in range(1, steps + 1):
                t = float(step) / float(steps)
                joints = _lerp_joints(joints_start, joints_end, t)
                _append_pose_waypoint(out, "1.5", side, joints, blend)
            continue
        if point["kind"] == "line" and point.get("pose"):
            _append_pose_waypoint(out, "1.5", side, joints_end, blend)
        else:
            _append_pose_waypoint(out, "1.5", side, joints_end, blend)
    return out


def expand_continuous_trajectory(points, side, generation, preset="std"):
    """2 代等：混排 J/L 展成单段关节轨迹 + tcp + 转弯半径。"""
    blend = motion_common.CONTINUOUS_BLEND_MM
    steps = RETARGET_LINE_STEPS.get(motion_common.normalize_preset(preset), 6)
    out = []
    for index, point in enumerate(points):
        joints_end = [float(v) for v in point["joints"]]
        if point["kind"] == "line" and index > 0 and steps > 1:
            joints_start = out[-1]["joints"] if out else points[index - 1]["joints"]
            for step in range(1, steps + 1):
                t = float(step) / float(steps)
                joints = _lerp_joints(joints_start, joints_end, t)
                out.append({
                    "kind": "joint",
                    "joints": joints,
                    "threshold_mm": blend,
                    "tcp_position": tcp_arm_base(generation, side, joints),
                })
            continue
        if out and motion_common.max_joint_error(out[-1]["joints"], joints_end) < 1e-3:
            continue
        out.append({
            "kind": "joint",
            "joints": joints_end,
            "threshold_mm": blend,
            "tcp_position": tcp_arm_base(generation, side, joints_end),
        })
    return out


def finalize_continuous_points(points, side, generation):
    """重定向后的 2 代路点：统一关节下发、转弯半径与 tcp。"""
    blend = motion_common.CONTINUOUS_BLEND_MM
    out = []
    for point in points:
        joints = [float(v) for v in point["joints"]]
        out.append({
            "kind": "joint",
            "joints": joints,
            "threshold_mm": blend,
            "tcp_position": point.get("tcp_position") or tcp_arm_base(
                generation, side, joints),
        })
    return out


def retarget_to_gen2(points, side, preset="std", line_steps=None):
    """1.5 路点变 2 代（胸口对齐）。默认保持关节/直线交替；line_steps>=2 才密化成纯关节。"""
    if line_steps is None:
        line_steps = 0
    else:
        line_steps = int(line_steps)
    retargeted = arm_convert.retarget_trajectory(points, side, line_steps=line_steps)
    if line_steps >= 2:
        print("{}: {} 路点 -> {} 点（胸口插值 steps={}）".format(
            side, len(points), len(retargeted), line_steps))
    else:
        joint_n = sum(1 for p in retargeted if p.get("kind") == "joint")
        line_n = sum(1 for p in retargeted if p.get("kind") == "line")
        if line_n == 0:
            print("{}: {} 路点 -> {} 点（全关节）".format(
                side, len(points), len(retargeted)))
        else:
            print("{}: {} 路点 -> {} 点（关节 {} 直线 {}，J/L 交替）".format(
                side, len(points), len(retargeted), joint_n, line_n))
    return retargeted


def summarize_waypoints(label, points):
    """打印下发摘要，便于核对对比用路点。"""
    if isinstance(points, dict):
        parts = sorted(points.keys())
        for part in parts:
            summarize_waypoints("{} {}".format(label, part), points[part])
        return
    joint_n = sum(1 for p in points if p.get("kind") == "joint")
    line_n = sum(1 for p in points if p.get("kind") == "line")
    zero_blend = sum(1 for p in points if int(p.get("threshold_mm") or 0) == 0)
    speeds = set()
    print(
        "{}: {} 点（关节 {} 直线 {}），转弯半径=0 的有 {} 个".format(
            label, len(points), joint_n, line_n, zero_blend))
    if points:
        j0 = [round(v * 57.2958, 1) for v in points[0]["joints"]]
        j1 = [round(v * 57.2958, 1) for v in points[-1]["joints"]]
        print("  首点(deg): {}".format(j0))
        print("  末点(deg): {}".format(j1))


def send_trajectory(host, http_port, points, generation, speed, mode="nrt", arm=ARM):
    payload = motion_common.build_arm_waypoints(points, generation, arm, speed)
    arm_path = motion_common.arm_http_name(arm)
    if mode == "rt":
        url = "http://{}:{}/api/v1/arm/{}/servo_waypoints".format(
            host, int(http_port), arm_path)
        payload["period_s"] = 0.02
    else:
        url = "http://{}:{}/api/v1/arm/{}/move_trajectory".format(
            host, int(http_port), arm_path)
    parsed = motion_common.post_json(url, payload)
    data = parsed.get("data") or {}
    return data.get("task_id")


def align_points_from(points_by_part, generation):
    """每个部件只保留路点 0，用关节 PTP 对齐。"""
    out = {}
    for part, points in points_by_part.items():
        pt0 = dict(points[0])
        pt0["kind"] = "joint"
        pt0["threshold_mm"] = motion_common.CONTINUOUS_BLEND_MM
        if part != "body" and not pt0.get("tcp_position"):
            pt0["tcp_position"] = tcp_arm_base(generation, part, pt0["joints"])
        out[part] = [pt0]
    return out


def _motion_busy_reject(exc):
    msg = str(exc)
    return (
        "整机正在运动" in msg
        or "拒绝新指令" in msg
        or "正在运动中" in msg
        or "正在运动" in msg
    )


def _body_insert_should_retry(exc):
    """1.5 双臂刚启动时躯干常被联动 stop / 底盘锁挡住，需轮询重试。"""
    if _motion_busy_reject(exc):
        return True
    msg = str(exc)
    return (
        "启动期间被停止" in msg
        or "启动期间收到停止" in msg
        or "已被停止" in msg
        or "放弃本段运动" in msg
        or "底盘急停未解除" in msg
    )


def _body_insert_error_text(exc):
    msg = str(exc)
    idx = msg.find("被拒绝")
    if idx >= 0:
        return msg[idx:][:240]
    return msg[:240]


def _body_insert_before_retry(host, http_port, exc):
    """双臂联动可能再次打上底盘软件锁，插入躯干前试着清掉。"""
    if "底盘急停未解除" not in str(exc):
        return
    try:
        motion_common.clear_gateway_motion_latch(host, http_port)
    except Exception as fix_exc:
        print("躯干插入：清底盘锁失败: {}".format(fix_exc))


def send_body_nrt_after_arms(
    host, http_port, body_points, generation, speed, retry_max=None):
    """发躯干 NRT；繁忙/被 stop 时短重试。"""
    tries = BODY_SEND_RETRY_MAX if retry_max is None else int(retry_max)
    last_exc = None
    for attempt in range(tries):
        if attempt:
            time.sleep(BODY_SEND_RETRY_SLEEP_S)
        try:
            return send_trajectory(
                host, http_port, body_points, generation, int(speed), "nrt", "body")
        except Exception as exc:
            last_exc = exc
            _body_insert_before_retry(host, http_port, exc)
            if not _body_insert_should_retry(exc):
                raise
    raise last_exc


def start_body_nrt_background(
    host, http_port, body_points, generation, speed, initial_delay=None):
    """臂先动，躯干在后台轮询插入（错开双臂 prepare 窗口）。"""

    def work():
        gen = motion_common.normalize_generation(generation)
        if gen == "1.5":
            delay = BODY_INSERT_INITIAL_DELAY_15_S
            if initial_delay is not None:
                delay = float(initial_delay)
            if delay > 0:
                time.sleep(delay)
        deadline = time.time() + BODY_INSERT_MAX_WAIT_S
        attempt = 0
        last_note = ""
        while time.time() < deadline:
            if attempt:
                time.sleep(BODY_SEND_RETRY_SLEEP_S)
            attempt += 1
            if gen == "1.5":
                try:
                    motion_common.clear_gateway_motion_latch(host, http_port)
                except Exception:
                    pass
            try:
                tid = send_trajectory(
                    host, http_port, body_points, generation, int(speed), "nrt", "body")
                print("躯干 move_trajectory 已受理 task_id={}（尝试 {} 次）".format(
                    tid, attempt))
                return
            except Exception as exc:
                _body_insert_before_retry(host, http_port, exc)
                if not _body_insert_should_retry(exc):
                    print("躯干下发失败（不可重试）: {}".format(exc))
                    return
                note = _body_insert_error_text(exc)
                if note != last_note and (attempt <= 3 or attempt % 8 == 0):
                    print("躯干插入重试 {}: {}".format(attempt, note))
                    last_note = note
        print("警告: {:.0f}s 内躯干未能插入，录制可能只有双臂".format(
            BODY_INSERT_MAX_WAIT_S))

    thread = threading.Thread(target=work, name="body-insert", daemon=True)
    _pending_body_threads.append(thread)
    thread.start()


def join_body_insert_threads(timeout=None):
    if not _pending_body_threads:
        return
    wait_s = BODY_INSERT_MAX_WAIT_S if timeout is None else float(timeout)
    deadline = time.time() + wait_s
    for thread in list(_pending_body_threads):
        remaining = max(0.0, deadline - time.time())
        thread.join(timeout=remaining)
    _pending_body_threads[:] = []


def _http_arm_task_idle(host, http_port, arm_path_name):
    try:
        url = "http://{}:{}/api/v1/arm/{}".format(
            host, int(http_port), arm_path_name)
        data = motion_common.get_json(url).get("data") or {}
    except Exception:
        return False
    task = data.get("task")
    if not task:
        return True
    if task.get("finished"):
        return True
    state = str(task.get("state") or "").lower()
    return state in ("success", "failed", "idle", "cancelled")


def wait_dual_arms_idle(host, http_port, timeout):
    deadline = time.time() + float(timeout)
    while time.time() < deadline:
        if (
            _http_arm_task_idle(host, http_port, "left_arm")
            and _http_arm_task_idle(host, http_port, "right_arm")
        ):
            return True
        time.sleep(0.15)
    return False


def arms_blocking_rt_switch(host, http_port):
    """与 gateway 切到高频相同：busy，或该臂仍在高频。查不到返回 None。"""
    url = "http://{}:{}/api/v1/diagnostics?arm_timeout=0.5".format(
        host, int(http_port))
    body = motion_common.get_json(url, timeout=8)
    data = body.get("data") if isinstance(body.get("data"), dict) else body
    arms = (data or {}).get("arms") or {}
    blocked = {}
    for name in ("left_arm", "right_arm"):
        info = arms.get(name) if isinstance(arms, dict) else None
        if not isinstance(info, dict) or not info.get("ok", True):
            return None
        in_rt = (info.get("motion_mode") or "nrt") == "rt"
        blocked[name] = bool(info.get("busy")) or in_rt
    return blocked


def wait_arms_clear_for_rt(host, http_port, timeout, label="等待臂空闲后再切高频"):
    """关节已经到位时，2 代 NRT 任务可能还没清 busy。这时切高频会被 409。"""
    deadline = time.monotonic() + float(timeout)
    next_note = 0.0
    last = None
    while time.monotonic() < deadline:
        try:
            last = arms_blocking_rt_switch(host, http_port)
        except Exception:
            last = None
        if isinstance(last, dict) and not any(last.values()):
            return
        now = time.monotonic()
        if now >= next_note:
            if isinstance(last, dict):
                who = [name for name, flag in last.items() if flag]
                if who:
                    print("{}：{}".format(label, "、".join(who)))
                else:
                    print(label)
            else:
                print(label)
            next_note = now + 2.0
        time.sleep(0.2)
    raise RuntimeError("{}超时: {}".format(label, last))


def wait_body_idle(host, http_port, timeout):
    deadline = time.time() + float(timeout)
    while time.time() < deadline:
        if _http_arm_task_idle(host, http_port, "body"):
            return True
        time.sleep(0.15)
    return False


def _send_dual_15_sequential(host, http_port, arms_map, generation, speed, mode):
    """1.5 避免 HTTP dual 并发 launch：一臂 prepare 失败会 soft-estop 打断另一臂 append。"""
    print("1.5 双臂 NRT：顺序受理（右 → 左，间隔 0.2s）")
    order = ("right", "left")
    last_tid = None
    for index, part in enumerate(order):
        if index:
            time.sleep(0.2)
        last_tid = send_trajectory(
            host, http_port, arms_map[part], generation, speed, mode, part)
        print("1.5 {} 已受理 task_id={}".format(part, last_tid))
    return last_tid


def _post_move_trajectory_dual(
    host, http_port, arms_map, generation, speed, mode, body_pts=None):
    payload = {
        "left_arm": motion_common.build_arm_waypoints(
            arms_map["left"], generation, "left", speed),
        "right_arm": motion_common.build_arm_waypoints(
            arms_map["right"], generation, "right", speed),
    }
    if body_pts:
        payload["body"] = motion_common.build_arm_waypoints(
            body_pts, generation, "body", speed)
    if mode == "rt":
        url = "http://{}:{}/api/v1/arm/servo_waypoints_dual".format(
            host, int(http_port))
        payload["period_s"] = 0.02
    else:
        url = "http://{}:{}/api/v1/arm/move_trajectory_dual".format(
            host, int(http_port))
    parsed = motion_common.post_json(url, payload)
    data = parsed.get("data") or {}
    return data.get("task_id")


def send_motion_with_busy_retry(fn, label=""):
    last_exc = None
    for attempt in range(BODY_SEND_RETRY_MAX):
        if attempt:
            time.sleep(BODY_SEND_RETRY_SLEEP_S)
        try:
            return fn()
        except Exception as exc:
            last_exc = exc
            if not _motion_busy_reject(exc):
                raise
    raise last_exc


def _launch_abort_should_retry(exc):
    msg = str(exc)
    return (
        "启动期间收到停止" in msg
        or "启动期间被停止" in msg
        or "放弃本段运动" in msg
        or "已被停止" in msg
    )


def send_motion_resilient(
    host, http_port, points_by_part, generation, speed, mode, label=""):
    """正式轨迹：遇 busy 或 reset/联动后的「启动期停止」则清门禁并重试。"""
    last_exc = None
    tag = label or ""
    for attempt in range(1, LAUNCH_RETRY_MAX + 1):
        if attempt > 1:
            print("{}正式轨迹下发重试 {}/{}…".format(tag, attempt, LAUNCH_RETRY_MAX))
            try:
                motion_common.ensure_gateway_motion_gate(host, http_port, label=tag)
            except Exception as gate_exc:
                print("{}清门禁失败: {}".format(tag, gate_exc))
            time.sleep(LAUNCH_RETRY_SLEEP_S)
        try:
            return send_motion(
                host, http_port, points_by_part, generation, speed, mode)
        except Exception as exc:
            last_exc = exc
            if _motion_busy_reject(exc) or _launch_abort_should_retry(exc):
                continue
            raise
    raise last_exc


def _wait_parts_settled(
    recorder, points_by_part, parts, target_tol, timeout, progress_label):
    def aligned():
        if recorder.error:
            raise RuntimeError(recorder.error)
        cur, series = recorder.snapshot()
        for part in parts:
            if motion_common.max_joint_error(
                    cur[part], points_by_part[part][0]["joints"]) > target_tol:
                return False
        rows = motion_common.grid_series(series, parts)
        if len(rows) < 3:
            return False
        peaks = peak_speeds(rows, parts)
        return peaks[-1] < V_OFF

    ok = wait_until(aligned, timeout, progress_label)
    if not ok:
        cur, _series = recorder.snapshot()
        details = []
        for part in parts:
            err = motion_common.max_joint_error(
                cur[part], points_by_part[part][0]["joints"])
            details.append("{} {:.3f} rad".format(part, err))
        raise RuntimeError("{}对齐超时: {}".format(progress_label, "，".join(details)))


def align_to_start(
    host,
    http_port,
    generation,
    recorder,
    points_by_part,
    timeout,
    speed=ALIGN_SPEED,
    tol=ALIGN_JOINT_TOL_RAD,
    label="",
):
    """当前关节与路点 0 偏差过大时，先低速走到路点 0 再录正式轨迹。"""
    parts = tuple(points_by_part.keys())
    arm_parts = [p for p in parts if p != "body"]
    latest, _series = recorder.snapshot()
    gaps = []
    for part in parts:
        target = points_by_part[part][0]["joints"]
        part_tol = BODY_ALIGN_TOL_RAD if part == "body" else tol
        err = motion_common.max_joint_error(latest[part], target)
        if err > part_tol:
            gaps.append((part, err))
    if not gaps:
        print("{}已在路点 0（臂 < {:.3f} rad）".format(label, tol))
        recorder.clear()
        return
    for part, err in gaps:
        print("{} {} 距路点 0 最大 {:.3f} rad，先对齐".format(label, part, err))

    arm_gaps = [g for g in gaps if g[0] != "body"]
    body_gaps = [g for g in gaps if g[0] == "body"]

    if arm_gaps:
        need_arms = [p for p, _ in arm_gaps]
        align_pts = align_points_from(
            {p: points_by_part[p] for p in need_arms}, generation)
        if len(need_arms) == 1:
            part = need_arms[0]
            task_id = send_trajectory(
                host, http_port, align_pts[part], generation, int(speed), "nrt", part)
        else:
            task_id = send_motion(
                host, http_port, align_pts, generation, int(speed), "nrt")
        print(
            "{}臂对齐 {} task_id={} 速度 {}%".format(
                label, "+".join(need_arms), task_id, int(speed)))
        _wait_parts_settled(
            recorder, points_by_part, tuple(arm_parts), tol, timeout,
            "{}臂对齐中".format(label))
        wait_arms_clear_for_rt(
            host, http_port, timeout, "{}对齐已到位，等待控制器空闲".format(label))

    if body_gaps:
        if motion_common.normalize_generation(generation) == "2":
            err = body_gaps[0][1]
            print("{}2 代对齐只动双臂；躯干留到正式轨迹（home 误差 {:.3f} rad）".format(
                label, err))
        else:
            body_align = align_points_from(
                {"body": points_by_part["body"]}, generation)
            print("{}躯干对齐（双臂停稳后再发 body）".format(label))
            send_body_nrt_after_arms(
                host, http_port, body_align["body"], generation, int(speed))
            _wait_parts_settled(
                recorder, points_by_part, ("body",), BODY_ALIGN_TOL_RAD, timeout,
                "{}躯干对齐中".format(label))

    recorder.clear()
    print("{}已对齐路点 0".format(label))


def send_motion(host, http_port, points_by_part, generation, speed, mode="nrt"):
    """一条臂走单臂接口。左右都有时走双臂协同接口，一次下发、一起启动。"""
    parts = tuple(points_by_part.keys())
    arm_parts = [p for p in parts if p != "body"]
    if "body" in points_by_part and arm_parts:
        _pending_body_threads[:] = []
        arms_map = {p: points_by_part[p] for p in arm_parts}
        gen = motion_common.normalize_generation(generation)
        body_pts = points_by_part["body"]

        if gen == "2" and len(arm_parts) == 2:
            if mode == "nrt":
                print("2 代全身：双臂+躯干一次 dual 下发（腰与臂路点按索引同步）")
            else:
                print("2 代全身：双臂+躯干一次 servo_dual（腰头与臂同一条 RT）")
            return send_motion_with_busy_retry(
                lambda: _post_move_trajectory_dual(
                    host, http_port, arms_map, generation, speed, mode, body_pts))

        def _fire_arms():
            if len(arm_parts) == 2:
                return send_motion(
                    host, http_port, arms_map, generation, speed, mode)
            return send_trajectory(
                host, http_port, points_by_part[arm_parts[0]],
                generation, speed, mode, arm_parts[0])

        if gen == "1.5" and mode == "nrt" and len(arm_parts) == 2:
            print("1.5 全身 NRT：躯干插入与双臂并行（先起后台线程，再顺序受理臂）")
            start_body_nrt_background(
                host, http_port, body_pts, generation, speed, initial_delay=0.0)
            task_id = send_motion_with_busy_retry(_fire_arms)
            return task_id

        task_id = send_motion_with_busy_retry(_fire_arms)
        if gen == "1.5":
            print("1.5：双臂已受理，躯干后台轮询插入（不挡臂）")
            start_body_nrt_background(
                host, http_port, body_pts, generation, speed)
        return task_id
    if parts == ("left", "right") or arm_parts == ["left", "right"]:
        gen = motion_common.normalize_generation(generation)
        arms_map = {p: points_by_part[p] for p in ("left", "right")}
        if gen == "1.5" and mode == "nrt":
            return _send_dual_15_sequential(
                host, http_port, arms_map, generation, speed, mode)
        return _post_move_trajectory_dual(
            host, http_port, arms_map, generation, speed, mode)
    arm = arm_parts[0]
    return send_trajectory(
        host, http_port, points_by_part[arm], generation, speed, mode, arm)


def servo_finish_parts(generation, parts):
    """2 代全身 RT 时躯干也在同一会话，须一并 servo_finish；1.5 代躯干走 NRT 插入。"""
    ordered = tuple(parts)
    gen = motion_common.normalize_generation(generation)
    if gen == "2":
        return ordered
    return tuple(part for part in ordered if part != "body")


def finish_servo(host, http_port, parts=(ARM,), generation="1.5"):
    for part in servo_finish_parts(generation, parts):
        url = "http://{}:{}/api/v1/arm/{}/servo_finish".format(
            host, int(http_port), motion_common.arm_http_name(part))
        motion_common.post_json(url, {})


def set_motion_mode(host, http_port, mode):
    if mode == "rt":
        wait_arms_clear_for_rt(host, http_port, 30.0)
    url = "http://{}:{}/api/v1/motion_mode".format(host, int(http_port))
    motion_common.post_json(url, {"motion_mode": mode})


def set_force_control(host, http_port, enabled, params=None):
    url = "http://{}:{}/api/v1/force_control".format(host, int(http_port))
    payload = {"enabled": bool(enabled)}
    if enabled:
        payload.update(params or motion_common.FORCE_CONTROL_PARAMS)
    motion_common.post_json(url, payload)


def leave_force(host, http_port):
    """回到非高频。这一步会结束伺服并关掉力控。"""
    set_motion_mode(host, http_port, "nrt")


def task_ids_for_motion(parts, task_id):
    if not task_id:
        return {}
    out = {}
    for part in parts:
        if part in ("left", "right"):
            out[part] = task_id
    return out


def watch_motion_tasks(host, http_port, parts, task_id=None, generation="1.5"):
    """下发后轮询：任务 failed 时立刻抛错（FcStart 等不会反映到关节速度）。"""
    motion_common.check_motion_tasks_failed(
        host, http_port, parts,
        task_id_by_part=task_ids_for_motion(parts, task_id),
        generation=generation)


def parts_for_motion_detect(parts):
    """全身：停稳/是否跑完只看双臂，避免腰先摆完就误判结束、臂还没动。"""
    arms = [p for p in parts if p in ("left", "right")]
    return tuple(arms) if arms else tuple(parts)


def combined_peak_speed(rows, parts):
    speeds = motion_common.speeds_on_grid(rows, parts)
    if not rows:
        return []
    out = []
    for index in range(len(rows)):
        out.append(max(speeds[part][index] for part in parts))
    return out


def peak_speeds(rows, parts):
    return combined_peak_speed(rows, parts)


def motion_segment_finished(rows, parts):
    """是否已完成一次可录制的运动段（全身时以臂为准）。"""
    if len(rows) < 5:
        return False
    detect = parts_for_motion_detect(parts)
    times = [row[0] for row in rows]
    return motion_common.motion_bounds(
        times, combined_peak_speed(rows, detect), V_ON, V_OFF, MOTION_HOLD_S) is not None


def trim_to_motion(rows, parts):
    """砍掉出发前的静止段；停稳判定与 wait 一致（全身时以臂为准）。"""
    if not rows:
        return [], None
    detect = parts_for_motion_detect(parts)
    times = [row[0] for row in rows]
    bounds = motion_common.motion_bounds(
        times, combined_peak_speed(rows, detect), V_ON, V_OFF, MOTION_HOLD_S)
    if bounds is None:
        return rows, None
    start, _end = bounds
    return rows[start:], rows[start][0]


def parts_that_stayed(rows, parts, min_span=0.05, generation=None):
    """哪条臂相对起点几乎没动。躯干只统计腰 1/2 轴。"""
    stayed = []
    waist_axes = (
        motion_common.body_waist_axis_indices(generation) if generation else (0, 1)
    )
    for index, part in enumerate(parts):
        span = 0.0
        origin = rows[0][index + 1] if rows else ()
        for row in rows:
            samples = row[index + 1]
            if part == "body":
                for axis in waist_axes:
                    if axis < len(samples) and axis < len(origin):
                        span = max(span, abs(samples[axis] - origin[axis]))
            else:
                for value, start in zip(samples, origin):
                    span = max(span, abs(value - start))
        need = 0.025 if part == "body" else min_span
        if span < need:
            stayed.append(part)
    return stayed


def _body_waist_spans_report(rows, parts, generation):
    if "body" not in parts or not rows:
        return ""
    idx = parts.index("body")
    origin = rows[0][idx + 1]
    waist_axes = motion_common.body_waist_axis_indices(generation)
    spans = []
    for axis in waist_axes:
        if axis >= len(origin):
            continue
        peak = 0.0
        for row in rows:
            samples = row[idx + 1]
            if axis < len(samples):
                peak = max(peak, abs(samples[axis] - origin[axis]))
        spans.append("j{} {:.4f} rad".format(axis + 1, peak))
    return "躯干腰轴录制跨度: " + ", ".join(spans)


def write_run(directory, generation, speed, host, task_id, rows, spec, parts):
    os.makedirs(directory, exist_ok=True)
    csv_path = os.path.join(directory, "joints.csv")
    header = motion_common.csv_header(parts)
    t0 = rows[0][0] if rows else 0.0
    with open(csv_path, "w", encoding="utf-8", newline="") as handle:
        handle.write(",".join(header) + "\n")
        for row in rows:
            values = ["{:.4f}".format(row[0] - t0)]
            for sample in row[1:]:
                values.extend("{:.6f}".format(value) for value in sample)
            handle.write(",".join(values) + "\n")
    with open(os.path.join(directory, "waypoints.json"), "w", encoding="utf-8") as handle:
        json.dump(spec, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    sample_points = spec["points"]
    if isinstance(sample_points, dict):
        sample_points = sample_points[parts[0]]
    kinds = [point["kind"] for point in sample_points]
    meta = {
        "generation": generation,
        "arm": spec.get("dispatch_scope") or ("dual" if len(parts) > 1 else parts[0]),
        "parts": list(parts),
        "speed": speed,
        "host": host,
        "task_id": task_id,
        "points": len(sample_points),
        "joint_points": kinds.count("joint"),
        "line_points": kinds.count("line"),
        "sample_s": motion_common.SAMPLE_DT,
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime()),
        "samples": len(rows),
        "session": spec.get("session"),
        "mode": spec.get("mode"),
        "title": spec.get("title"),
    }
    with open(os.path.join(directory, "meta.json"), "w", encoding="utf-8") as handle:
        json.dump(meta, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    return csv_path


def main(argv):
    parser = argparse.ArgumentParser(description="跑指定测试并录制关节曲线")
    parser.add_argument("--session", default=None, help="如 nrt_single_speed50")
    parser.add_argument("--mode", default="nrt", choices=["nrt", "rt", "fc"])
    parser.add_argument("--speed", type=int, default=None)
    parser.add_argument(
        "--scope",
        "--arm",
        dest="scope",
        default="right",
        choices=["left", "right", "single", "dual", "full"],
        help="部位：left/right/dual/full（single 等同 right）",
    )
    parser.add_argument(
        "--trajectory", default="std", choices=sorted(motion_common.TRAJECTORY_PRESETS.keys()))
    parser.add_argument(
        "--trajectory-style",
        dest="trajectory_style",
        default="blend",
        choices=sorted(motion_common.TRAJECTORY_STYLES.keys()),
        help="blend=混合 J/L，joint=全关节（路点文件 *_joint.json）")
    parser.add_argument("--host", default="192.168.2.210")
    parser.add_argument("--http-port", type=int, default=motion_common.HTTP_PORT)
    parser.add_argument("--ros-port", type=int, default=motion_common.ROS_PORT)
    parser.add_argument(
        "--ros-wait",
        type=float,
        default=8.0,
        help="订阅 /joint_states 后等待首帧的最长时间（秒）",
    )
    parser.add_argument("--generation", required=True, help="1.5 或 2")
    parser.add_argument("--timeout", type=float, default=180.0, help="动作最长等待秒数")
    parser.add_argument(
        "--no-align-start",
        action="store_true",
        help="不先走到路点 0，直接从当前关节开跑（对比时两代容易不一致）")
    parser.add_argument("--align-speed", type=int, default=ALIGN_SPEED, help="对齐路点 0 的速度 %%")
    parser.add_argument(
        "--align-tol",
        type=float,
        default=ALIGN_JOINT_TOL_RAD,
        help="路点 0 关节最大允许误差（rad）")
    parser.add_argument(
        "--gen2-line-steps",
        type=int,
        default=None,
        help="2 代 blend 直线插值步数；默认 0=保持 J/L 交替；>=2 才把直线收成关节（如 std 用 4）")
    parser.add_argument(
        "--with-body-waist",
        action="store_true",
        help="在 left/right/dual 上额外叠加腰 1/2 轴；选 full 时默认已含躯干")
    parser.add_argument(
        "--body-amp-deg",
        type=float,
        nargs=2,
        default=list(motion_common.DEFAULT_BODY_WAIST_AMP_DEG),
        metavar=("WAIST1", "WAIST2"),
        help="腰 1 轴、腰 2 轴正弦幅度（度），默认 4 3")
    parser.add_argument(
        "--body-waist-cycles",
        type=float,
        default=motion_common.DEFAULT_BODY_WAIST_CYCLES,
        help="整段轨迹内腰 1/2 轴完整来回次数（t=0/1 回 home），默认 2")
    parser.add_argument(
        "--without-body-joints",
        action="store_true",
        help="躯干 /joint_states 不可用时：仍下发腰摆，只录左/右臂（CSV 无 body 列）",
    )
    parser.add_argument(
        "--output-dir",
        default=None,
        help="录制输出目录（默认 runs/<session>/<generation>；同代模式对比用 modecmp/…）",
    )
    args = parser.parse_args(argv)
    align_start = not args.no_align_start

    generation = motion_common.normalize_generation(args.generation)
    if args.session:
        spec = motion_common.spec_from_session(args.session)
    else:
        if args.speed is None:
            raise RuntimeError("请指定 --speed 或 --session")
        spec = motion_common.build_runtime_spec(
            args.mode, args.speed, args.scope, args.trajectory,
            trajectory_style=args.trajectory_style)
    points_by_part = motion_common.points_by_part(spec)
    parts = tuple(points_by_part.keys())

    speed = motion_common.speed_for_generation(spec, generation)
    mode = motion_common.motion_mode(spec)
    force = bool(spec.get("force_control"))
    session_name = spec["session"]
    if force:
        print("先回到非高频并关闭力控")
        leave_force(args.host, args.http_port)
    elif mode == "rt":
        print("结束残留的高频会话")
        finish_servo(args.host, args.http_port, parts, generation=generation)
    sent_spec = spec
    preset = spec.get("trajectory_preset") or "std"
    raw_by_part = {
        part: [dict(p) for p in points_by_part[part]] for part in parts
    }
    traj_style = motion_common.normalize_trajectory_style(
        spec.get("trajectory_style") or "blend")
    gen2_line_steps = resolve_gen2_line_steps(args.gen2_line_steps, spec, preset)
    if generation == "2":
        if traj_style == "joint":
            print("2 代：URDF 胸口对齐；轨迹为全关节下发")
        elif gen2_line_steps >= 2:
            print(
                "2 代：URDF 胸口对齐，直线插值收成关节（line_steps={}，显式指定）".format(
                    gen2_line_steps))
        else:
            print("2 代：URDF 胸口对齐，保持关节/直线交替（line_steps=0）")
        points_by_part = {
            part: retarget_to_gen2(
                raw_by_part[part], part, preset, line_steps=gen2_line_steps)
            for part in parts
        }
        if traj_style == "joint":
            points_by_part = {
                part: (
                    finalize_continuous_points(points_by_part[part], part, "2")
                    if part != "body"
                    else points_by_part[part]
                )
                for part in parts
            }
        sent_spec = dict(spec)
        sent_spec["points"] = points_by_part if len(parts) > 1 else points_by_part[parts[0]]
        sent_spec["frame"] = "gen2_arm_base_from_urdf"
    else:
        dispatch_scope = spec.get("dispatch_scope") or spec.get("arm") or "right"
        if mode == "nrt":
            scope15 = motion_common.normalize_scope(dispatch_scope)
            if traj_style == "joint":
                print(
                    "1.5 {} NRT：全关节路点（含双臂/全身）".format(
                        "全身" if scope15 == "full" else ("双臂" if scope15 == "dual" else "单臂")))
            elif scope15 in ("full", "dual"):
                print(
                    "1.5 {} NRT：保留关节/直线交替（不密化 MoveL，避免只动一点就停）".format(
                        "全身" if scope15 == "full" else "双臂"))
            else:
                print("1.5 NRT：密化 MoveL + {} mm 转弯".format(
                    motion_common.CONTINUOUS_BLEND_MM))
        else:
            print("1.5 {}：保留采集的关节/直线交替路点（不做 MoveL 密化）".format(
                "力控" if force else "RT"))
        points_by_part = {
            part: prepare_points_for_15(
                raw_by_part[part], part, preset, mode, dispatch_scope=dispatch_scope,
                trajectory_style=spec.get("trajectory_style"))
            for part in parts
        }
        sent_spec = dict(spec)
        sent_spec["points"] = points_by_part if len(parts) > 1 else points_by_part[parts[0]]
    if motion_common.should_attach_body_waist(spec, args.with_body_waist):
        amp = tuple(args.body_amp_deg)
        waist_n = None
        if motion_common.normalize_scope(
                spec.get("dispatch_scope") or spec.get("arm") or "right") == "full":
            waist_n = motion_common.trajectory_point_count(points_by_part)
        cycles = float(args.body_waist_cycles)
        motion_common.add_body_waist_motion(
            points_by_part, args.host, args.http_port, amp,
            spec=spec, generation=generation, n_points=waist_n,
            waist_cycles=cycles)
        sent_spec = dict(sent_spec)
        sent_spec["points"] = dict(points_by_part)
        sent_spec["body_waist_amp_deg"] = list(amp)
        sent_spec["body_waist_cycles"] = cycles
        print("躯干：腰 1/2 轴 ±{:.1f}° / ±{:.1f}°，{} 个路点与臂同步，{} 次来回摆".format(
            amp[0], amp[1], len(points_by_part["body"]), cycles))
    record_parts = motion_common.motion_record_parts(points_by_part)
    if args.without_body_joints:
        filtered = tuple(p for p in record_parts if p != "body")
        if not filtered:
            raise RuntimeError("--without-body-joints 时没有可录制的臂部件")
        if "body" in record_parts:
            print(
                "警告: --without-body-joints，仍下发躯干腰摆，但 CSV 不录 body（需修 arm_node_body 后再做全身对比）")
        record_parts = filtered
    label = motion_common.dispatch_label(sent_spec)

    recorder = motion_common.JointRecorder(
        args.host, args.ros_port, generation, parts=record_parts,
        http_port=args.http_port)
    print("订阅{} ws://{}:{} generation={}".format(label, args.host, args.ros_port, generation))
    recorder.start()
    try:
        motion_common.ensure_gateway_motion_gate(args.host, args.http_port)
        if "body" in record_parts:
            motion_common.early_check_body_joint_stream(recorder)
        recorder.wait_first(float(args.ros_wait))
        if align_start:
            align_to_start(
                args.host, args.http_port, generation, recorder,
                points_by_part, args.timeout, speed=args.align_speed,
                tol=args.align_tol, label="")
        else:
            print("臂停在当前位置，正式轨迹开始前不再单独走到路点 0")
            recorder.clear()
        dispatch_scope = spec.get("dispatch_scope") or spec.get("arm") or "right"
        if generation == "1.5" and mode == "nrt":
            demote_lines_to_joints_for_15(points_by_part, dispatch_scope)
        drop_leading_coincident_arm_points(
            points_by_part, args.host, args.http_port,
            dispatch_scope=dispatch_scope)
        if traj_style == "joint":
            motion_common.assert_joint_trajectory_pure(
                points_by_part, motion_common.normalize_generation(generation))
        assert_arm_trajectory_movable(points_by_part)
        time.sleep(0.05)
        if force:
            if generation == "1.5":
                print(
                    "提示：力控会同时作用左右臂；工具/负载不对齐时 FcStart 常被拒。")
            print("切到高频，开启关节阻抗")
            set_motion_mode(args.host, args.http_port, "rt")
            set_force_control(
                args.host, args.http_port, True, spec.get("force_control_params"))
        sample = points_by_part[motion_common.arm_part_for_sync(points_by_part)]
        kinds = [point["kind"] for point in sample]
        if force:
            how = "力控"
        elif mode == "rt":
            how = "高频"
        else:
            how = "非高频"
        print("下发{} {} 个路点（关节 {}，直线 {}），速度 {}%，{}".format(
            label, len(sample), kinds.count("joint"), kinds.count("line"), speed, how))
        task_id = send_motion_resilient(
            args.host, args.http_port, points_by_part, generation, speed, mode)
        print("任务已受理 task_id={}".format(task_id))
        time.sleep(0.35)
        try:
            watch_motion_tasks(
                args.host, args.http_port, record_parts, task_id,
                generation=generation)
        except RuntimeError as task_exc:
            if force:
                raise RuntimeError(
                    "力控/高频会话启动失败: {}。若含 FcStart，请先对齐左右臂工具/负载。".format(
                        task_exc))
            raise
        if _pending_body_threads and "body" in record_parts:
            print("等待躯干插入（最多 {:.0f}s）…".format(BODY_INSERT_MAX_WAIT_S))
            join_body_insert_threads()

        def finished():
            watch_motion_tasks(
                args.host, args.http_port, record_parts, task_id,
                generation=generation)
            if recorder.error:
                raise RuntimeError(recorder.error)
            _latest, series = recorder.snapshot()
            rows = motion_common.grid_series(series, record_parts)
            return motion_segment_finished(rows, record_parts)

        def progress():
            try:
                watch_motion_tasks(
                    args.host, args.http_port, record_parts, task_id,
                    generation=generation)
            except RuntimeError:
                raise
            return "{}动作进行中".format(label)

        ok = wait_until(finished, args.timeout, "{}动作进行中".format(label), progress_fn=progress)
        if not ok:
            raise RuntimeError("{}在 {} 秒内没有停稳".format(label, args.timeout))
        _latest, series = recorder.snapshot()
    finally:
        if force:
            try:
                print("关闭力控，回到非高频")
                leave_force(args.host, args.http_port)
            except Exception as exc:
                print("关闭力控失败: {}".format(exc))
        elif mode == "rt":
            try:
                print("退出高频")
                finish_servo(
                    args.host, args.http_port, record_parts, generation=generation)
            except Exception as exc:
                print("退出高频失败: {}".format(exc))
        recorder.stop()

    rows = motion_common.grid_series(series, record_parts)
    trimmed, depart = trim_to_motion(rows, record_parts)
    if depart is None:
        raise RuntimeError("没有检测到{}离开第 0 点，未写曲线".format(label))
    stayed = parts_that_stayed(trimmed, record_parts, generation=generation)
    if stayed:
        extra = _body_waist_spans_report(trimmed, record_parts, generation)
        hint = (
            "{}没有离开起点，未写曲线。1.5 代右臂若已被受理但没启动，再跑一次同一条命令。"
            .format("、".join(stayed)))
        if extra and "body" in stayed:
            hint += " " + extra
        raise RuntimeError(hint)
    if args.output_dir:
        directory = os.path.abspath(args.output_dir)
    else:
        directory = os.path.join(motion_common.runs_dir(session_name), generation)
    csv_path = write_run(
        directory, generation, speed, args.host, task_id, trimmed, sent_spec, record_parts)
    duration = trimmed[-1][0] - trimmed[0][0] if len(trimmed) >= 2 else 0.0
    print("已写入 {} ，时长 {:.3f} s，{} 个采样".format(csv_path, duration, len(trimmed)))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("运行失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)
