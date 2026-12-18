# -*- coding: utf-8 -*-
"""1.5 代 / 2 代对比脚本的共用常量、HTTP 和关节订阅。

不参与线上运动。只给 capture_home.py 和 run_motion.py 用。
"""
from __future__ import print_function

import copy
import json
import math
import os
import shutil
import threading
import time
import urllib.error
import urllib.request

ROOT = os.path.dirname(os.path.abspath(__file__))
RUNS_DIR = os.path.join(ROOT, "runs")
MODECMP_DIR = os.path.join(ROOT, "modecmp")
WAYPOINTS_DIR = os.path.join(ROOT, "waypoints")
PROFILE_PATHS = {
    "right": os.path.join(WAYPOINTS_DIR, "profile_single.json"),
    "left": os.path.join(WAYPOINTS_DIR, "profile_left.json"),
    "dual": os.path.join(WAYPOINTS_DIR, "profile_dual.json"),
}
CAPTURED_LEGACY = {
    "right": os.path.join(WAYPOINTS_DIR, "captured_single.json"),
    "left": os.path.join(WAYPOINTS_DIR, "captured_left.json"),
    "dual": os.path.join(WAYPOINTS_DIR, "captured_dual.json"),
}
DISPATCH_SCOPE_LABELS = {
    "left": "左臂",
    "right": "右臂",
    "dual": "双臂",
    "full": "全身",
}
# 标准幅度 scale=1；更大幅度便于肉眼看两代差异
# 对比跑数：全程连续运动，每个路点都带转弯半径（mm）。末点也为 0 会在 1.5 SDK 硬停。
CONTINUOUS_BLEND_MM = 30
# 躯干腰 1/2 轴（下标 0、1）相对当前姿态的正弦幅度，度；整圈一次，起终点回 home
DEFAULT_BODY_WAIST_AMP_DEG = (4.0, 3.0)
# 整段轨迹内完整来回摆动的次数（t=0、t=1 均回 home）
DEFAULT_BODY_WAIST_CYCLES = 2

TRAJECTORY_PRESETS = {
    "std": {"label": "标准", "scale": 1.0},
    "lg": {"label": "大行程", "scale": 1.4},
    "xl": {"label": "最大运动轨迹", "scale": 1.85},
}
TRAJECTORY_STYLES = {
    "blend": "混合 J/L",
    "joint": "全关节",
}
SESSION_RE = __import__("re").compile(
    r"^(nrt|rt|fc)_(single|right|left|dual|full)"
    r"(?:_(std|lg|xl))?(?:_(joint))?_speed(\d+)(?:-(\d+))?$")
TRAJECTORY_KEY_RE = __import__("re").compile(
    r"^(single|right|left|dual|full)"
    r"(?:_(std|lg|xl))?(?:_(joint))?_speed(\d+)(?:-(\d+))?$")
MOTION_MODES = ("nrt", "rt", "fc")
MODE_LABELS = {"nrt": "NRT", "rt": "高频", "fc": "力控"}
MODE_COLORS = {"nrt": "#1f6b5a", "rt": "#2458a8", "fc": "#8a3048"}
MODE_DASH = {"nrt": False, "rt": True, "fc": False}


def normalize_scope(arm_scope):
    """下发/会话部位：left、right、dual、full；兼容 single→right。"""
    value = str(arm_scope or "right").strip().lower()
    aliases = {
        "single": "right",
        "one": "right",
        "right": "right",
        "left": "left",
        "dual": "dual",
        "both": "dual",
        "two": "dual",
        "full": "full",
        "fullbody": "full",
        "full_body": "full",
    }
    if value not in aliases:
        raise ValueError("部位只能是 left、right、dual、full（兼容 single）")
    return aliases[value]


def waypoint_storage_scope(arm_scope):
    """路点文件 scope：全身沿用双臂采集。"""
    scope = normalize_scope(arm_scope)
    if scope == "full":
        return "dual"
    return scope


def parts_for_dispatch_scope(arm_scope):
    """本次下发实际动的部位（与会话 scope 一致，不沿用采集 JSON 里的 parts）。"""
    scope = normalize_scope(arm_scope)
    if scope == "full":
        return ["left", "right", "body"]
    if scope == "dual":
        return ["left", "right"]
    if scope == "left":
        return ["left"]
    return ["right"]


def session_scope_token(arm_scope):
    """写入 runs 目录的 scope 段；右臂沿用历史 single。"""
    scope = normalize_scope(arm_scope)
    if scope == "right":
        return "single"
    return scope


def dispatch_label(scope_or_spec, with_body_extra=False):
    if isinstance(scope_or_spec, dict):
        scope = normalize_scope(
            scope_or_spec.get("dispatch_scope") or scope_or_spec.get("arm") or "right")
        if scope == "full":
            return DISPATCH_SCOPE_LABELS["full"]
        label = DISPATCH_SCOPE_LABELS.get(scope, scope)
        if with_body_extra and scope != "full":
            return label + "+躯干"
        return label
    scope = normalize_scope(scope_or_spec)
    label = DISPATCH_SCOPE_LABELS.get(scope, scope)
    if with_body_extra and scope != "full":
        return label + "+躯干"
    return label


def should_attach_body_waist(spec, cli_flag=False):
    if cli_flag:
        return True
    scope = normalize_scope(
        (spec or {}).get("dispatch_scope") or (spec or {}).get("arm") or "right")
    return scope == "full"


def normalize_preset(preset):
    key = str(preset or "std").strip().lower()
    if key in ("", "standard", "default"):
        key = "std"
    if key not in TRAJECTORY_PRESETS:
        raise ValueError("轨迹幅度只能是 std、lg、xl")
    return key


def normalize_trajectory_style(style):
    key = str(style or "blend").strip().lower()
    aliases = {
        "blend": "blend",
        "mixed": "blend",
        "jl": "blend",
        "joint": "joint",
        "joints": "joint",
        "all_joint": "joint",
        "j": "joint",
    }
    if key not in aliases:
        raise ValueError("轨迹类型只能是 blend（混合 J/L）或 joint（全关节）")
    return aliases[key]


def joint_only_waypoint(point):
    """直线路点改为关节路点（保留示教关节与转弯半径）。"""
    out = dict(point)
    out["kind"] = "joint"
    for key in ("pose", "xyz", "orientation"):
        out.pop(key, None)
    return out


def joint_only_points(points):
    """单臂路点列表或双臂 dict → 全关节。"""
    if isinstance(points, dict):
        return {part: joint_only_points(val) for part, val in points.items()}
    return [joint_only_waypoint(p) for p in points]


def captured_path_for_style(blend_path, style):
    style = normalize_trajectory_style(style)
    if style == "blend":
        return blend_path
    root, ext = os.path.splitext(blend_path)
    return root + "_joint" + ext


def _check_speed(speed):
    value = int(speed)
    if value < 1 or value > 100:
        raise ValueError("速度要在 1 到 100")
    return value


def session_id(
    mode, speed, arm_scope, preset="std", speed_2=None, trajectory_style="blend"):
    token = session_scope_token(arm_scope)
    mode = str(mode or "nrt").strip().lower()
    if mode not in ("nrt", "rt", "fc"):
        raise ValueError("运动模式不正确")
    speed = _check_speed(speed)
    speed_2 = _check_speed(speed_2) if speed_2 is not None else speed
    preset = normalize_preset(preset)
    style = normalize_trajectory_style(trajectory_style)
    tokens = [token]
    if preset != "std":
        tokens.append(preset)
    if style == "joint":
        tokens.append("joint")
    sid = "{}_{}_speed{}".format(mode, "_".join(tokens), speed)
    if speed_2 != speed:
        sid += "-{}".format(speed_2)
    return sid


def parse_session(session_name):
    match = SESSION_RE.match(str(session_name or "").strip())
    if not match:
        raise ValueError(
            "会话名格式应为 nrt_right_speed50、nrt_dual_joint_speed50、"
            "nrt_dual_lg_joint_speed50-30、nrt_full_speed50 等：{}".format(session_name))
    mode, scope = match.group(1), match.group(2)
    preset = match.group(3) or "std"
    style_token = match.group(4)
    speed_15 = int(match.group(5))
    speed_2 = int(match.group(6)) if match.group(6) else speed_15
    style = "joint" if style_token == "joint" else "blend"
    return mode, scope, speed_15, preset, speed_2, style


def trajectory_key(arm_scope, preset="std", trajectory_style="blend", speed_15=50, speed_2=None):
    """同一条轨迹的键（不含 nrt/rt/fc），用于 modecmp 目录。"""
    scope = normalize_scope(arm_scope)
    token = session_scope_token(scope)
    preset = normalize_preset(preset)
    style = normalize_trajectory_style(trajectory_style)
    speed_15 = _check_speed(speed_15)
    speed_2 = _check_speed(speed_2) if speed_2 is not None else speed_15
    tokens = [token]
    if preset != "std":
        tokens.append(preset)
    if style == "joint":
        tokens.append("joint")
    key = "{}_speed{}".format("_".join(tokens), speed_15)
    if speed_2 != speed_15:
        key += "-{}".format(speed_2)
    return key


def parse_trajectory_key(key):
    match = TRAJECTORY_KEY_RE.match(str(key or "").strip())
    if not match:
        raise ValueError(
            "轨迹键格式应为 single_speed50、dual_joint_speed50、dual_lg_speed50-30 等：{}".format(key))
    scope_token = match.group(1)
    preset = match.group(2) or "std"
    style_token = match.group(3)
    speed_15 = int(match.group(4))
    speed_2 = int(match.group(5)) if match.group(5) else speed_15
    style = "joint" if style_token == "joint" else "blend"
    scope = normalize_scope(scope_token)
    return scope, preset, speed_15, speed_2, style


def trajectory_key_from_session(session_name):
    _mode, scope, speed_15, preset, speed_2, style = parse_session(session_name)
    return trajectory_key(scope, preset, style, speed_15, speed_2)


def trajectory_compare_title(trajectory_key, generation):
    scope, preset, speed_15, speed_2, style = parse_trajectory_key(trajectory_key)
    gen = normalize_generation(generation)
    where = DISPATCH_SCOPE_LABELS.get(scope, scope)
    amp = ""
    if preset != "std":
        amp += " {}".format(TRAJECTORY_PRESETS[preset]["label"])
    if style == "joint":
        amp += " 关节轨迹"
    if gen == "2" and speed_2 != speed_15:
        speed_note = "1.5={}% 2={}%".format(speed_15, speed_2)
    elif gen == "2":
        speed_note = "2代 {}%".format(speed_2)
    else:
        speed_note = "1.5代 {}%".format(speed_15)
    return "{} · {}{} · NRT/高频/力控".format(where, speed_note, amp)


def modecmp_bundle_dir(trajectory_key, generation):
    return os.path.join(MODECMP_DIR, trajectory_key, normalize_generation(generation))


def modecmp_run_dir(trajectory_key, generation, mode):
    mode = str(mode or "nrt").strip().lower()
    if mode not in MOTION_MODES:
        raise ValueError("模式只能是 nrt、rt、fc")
    return os.path.join(modecmp_bundle_dir(trajectory_key, generation), mode)


def speed_for_generation(spec, generation):
    gen = normalize_generation(generation)
    if gen == "2":
        return int(spec.get("speed_2") or spec.get("speed") or 50)
    return int(spec.get("speed_15") or spec.get("speed") or 50)


def suggest_speed_2_joint_match(speed_15):
    """全关节 NRT 时，与 1.5 同数字的 2 代 % 往往更快；经验 P2≈0.25–0.3×P15。"""
    return max(1, min(100, int(round(float(speed_15) * 0.27))))


def assert_joint_trajectory_pure(points_by_part, label):
    """全关节会话：两侧下发必须全是 kind=joint。"""
    for part, points in points_by_part.items():
        if part not in PARTS or part == "body":
            continue
        lines = [
            index for index, pt in enumerate(points)
            if str(pt.get("kind") or "joint").lower() == "line"
        ]
        if lines:
            raise RuntimeError(
                "{} {} 在全关节会话里仍含 {} 个直线路点（索引 {}），请检查 prepare/密化逻辑".format(
                    label, part, len(lines), lines[:5]))


def session_title(
    mode, speed, arm_scope, force_control=False, preset="std", speed_2=None,
    trajectory_style="blend"):
    scope = normalize_scope(arm_scope)
    where = DISPATCH_SCOPE_LABELS.get(scope, scope)
    speed = _check_speed(speed)
    speed_2 = _check_speed(speed_2) if speed_2 is not None else speed
    preset = normalize_preset(preset)
    style = normalize_trajectory_style(trajectory_style)
    amp = ""
    if preset != "std":
        amp = " {}".format(TRAJECTORY_PRESETS[preset]["label"])
    if style == "joint":
        amp += " 全关节"
    if speed_2 != speed:
        speed_text = "1.5={}% 2={}%".format(speed, speed_2)
    else:
        speed_text = "{}%".format(speed)
    if force_control or mode == "fc":
        return "力控 {} {}{}".format(where, speed_text, amp)
    if mode == "rt":
        return "{} {} 高频{}".format(where, speed_text, amp)
    return "NRT {} {}{}".format(where, speed_text, amp)


def _captured_path_candidates(arm_scope, preset):
    scope = waypoint_storage_scope(arm_scope)
    preset = normalize_preset(preset)
    candidates = []
    if preset == "std" and scope in CAPTURED_LEGACY:
        candidates.append(CAPTURED_LEGACY[scope])
    candidates.append(os.path.join(WAYPOINTS_DIR, "captured_{}_{}.json".format(scope, preset)))
    if scope == "right":
        if preset == "std":
            candidates.append(CAPTURED_LEGACY["right"])
        candidates.append(os.path.join(WAYPOINTS_DIR, "captured_single_{}.json".format(preset)))
    elif scope == "left" and preset == "std":
        candidates.append(CAPTURED_LEGACY["left"])
    if scope in ("right", "left"):
        if preset == "std":
            candidates.append(CAPTURED_LEGACY["dual"])
        candidates.append(os.path.join(WAYPOINTS_DIR, "captured_dual_{}.json".format(preset)))
    out = []
    seen = set()
    for path in candidates:
        norm = os.path.normpath(path)
        if norm not in seen:
            seen.add(norm)
            out.append(norm)
    return out


def captured_path(arm_scope, preset="std", trajectory_style="blend"):
    blend = None
    for path in _captured_path_candidates(arm_scope, preset):
        if os.path.isfile(path):
            blend = path
            break
    if blend is None:
        blend = _captured_path_candidates(arm_scope, preset)[0]
    return captured_path_for_style(blend, trajectory_style)


def captured_preset_available(arm_scope, preset, trajectory_style="blend"):
    return os.path.isfile(captured_path(arm_scope, preset, trajectory_style))


def blend_captured_path(arm_scope, preset="std"):
    """混合 J/L 路点文件路径（生成全关节版时的源）。"""
    for path in _captured_path_candidates(arm_scope, preset):
        if os.path.isfile(path):
            return path
    return _captured_path_candidates(arm_scope, preset)[0]


def narrow_captured_to_arm(data, arm):
    """从双臂采集里拆出单臂 spec（仍可用 home.body 等全身字段）。"""
    if arm not in ("left", "right"):
        raise ValueError("narrow_captured_to_arm 只支持 left/right")
    out = dict(data)
    points = data.get("points")
    if not isinstance(points, dict) or arm not in points:
        raise RuntimeError("双臂路点里没有 {}".format(arm))
    out["points"] = points[arm]
    out["parts"] = [arm]
    out["arm"] = arm
    home = data.get("home")
    if isinstance(home, dict) and arm in home:
        out["home"] = home[arm]
    return out


def list_captured_presets(arm_scope, trajectory_style="blend"):
    scope = waypoint_storage_scope(arm_scope)
    style = normalize_trajectory_style(trajectory_style)
    found = []
    for key in TRAJECTORY_PRESETS:
        if captured_preset_available(scope, key, style):
            found.append({
                "id": key,
                "label": TRAJECTORY_PRESETS[key]["label"],
                "scale": TRAJECTORY_PRESETS[key]["scale"],
            })
    if not found and scope in ("right", "left"):
        return list_captured_presets("dual", style)
    return found


def trajectory_style_catalog():
    return [
        {"id": key, "label": label}
        for key, label in TRAJECTORY_STYLES.items()
    ]


def trajectory_catalog():
    return [
        {"id": key, "label": info["label"], "scale": info["scale"]}
        for key, info in TRAJECTORY_PRESETS.items()
    ]


def _scale_delta(delta, scale):
    scaled = {
        "kind": delta["kind"],
        "joints": [float(value) * scale for value in delta["joints"]],
        "threshold_mm": int(delta["threshold_mm"]),
    }
    if delta.get("xyz") is not None:
        scaled["xyz"] = [float(value) * scale for value in delta["xyz"]]
    return scaled


def scale_profile_deltas(deltas, scale):
    if scale == 1.0:
        return deltas
    if isinstance(deltas, list):
        return [_scale_delta(item, scale) for item in deltas]
    return {part: [_scale_delta(item, scale) for item in deltas[part]] for part in deltas}


def legacy_session_name(session_name):
    """旧目录命名：nrt_right_arm_speed50 → 对应 nrt_single_speed50。"""
    match = SESSION_RE.match(str(session_name or "").strip())
    if not match:
        return None
    mode, scope = match.group(1), match.group(2)
    preset = match.group(3) or "std"
    speed = match.group(4)
    if match.group(5):
        return None
    if preset != "std":
        return None
    scope_norm = normalize_scope(scope)
    tokens = {
        "right": "right_arm",
        "left": "left_arm",
        "dual": "dual_arm",
        "full": "full_body",
    }
    arm_token = tokens.get(scope_norm, "right_arm")
    return "{}_{}_speed{}".format(mode, arm_token, speed)


def runs_dir(session_name):
    path = os.path.join(RUNS_DIR, session_name)
    if os.path.isdir(path):
        return path
    legacy = legacy_session_name(session_name)
    if legacy:
        legacy_path = os.path.join(RUNS_DIR, legacy)
        if os.path.isdir(legacy_path):
            return legacy_path
    return path


def load_profile(arm_scope):
    path = PROFILE_PATHS[waypoint_storage_scope(arm_scope)]
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    parts = case_parts(data)
    deltas = data.get("deltas")
    if not deltas:
        raise ValueError("{} 缺少 deltas".format(os.path.basename(path)))
    if isinstance(deltas, list):
        if len(parts) != 1:
            raise ValueError("双臂 profile 的 deltas 要按 left、right 分开")
        _check_delta_list(deltas, parts[0], "deltas")
    else:
        for part in parts:
            _check_delta_list(deltas.get(part), part, "deltas." + part)
    return data


def load_captured(arm_scope, preset="std", trajectory_style="blend"):
    scope = normalize_scope(arm_scope)
    preset = normalize_preset(preset)
    style = normalize_trajectory_style(trajectory_style)
    path = captured_path(scope, preset, style)
    if not os.path.isfile(path):
        style_label = TRAJECTORY_STYLES[style]
        if preset != "std":
            raise RuntimeError(
                "还没有「{}」「{}」幅度路点".format(
                    style_label, TRAJECTORY_PRESETS[preset]["label"]))
        if style == "joint":
            raise RuntimeError(
                "还没有全关节路点。请先采集混合轨迹，或重新点「采集数据」生成。")
        raise RuntimeError("还没有采集路点，请先点「采集数据」。")
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    _validate_points(data)
    if scope in ("right", "left") and isinstance(data.get("points"), dict):
        if scope in data["points"]:
            data = narrow_captured_to_arm(data, scope)
    data["trajectory_preset"] = preset
    data["trajectory_style"] = style
    return data


def save_captured(arm_scope, data, preset="std", trajectory_style="blend"):
    path = captured_path(arm_scope, preset, trajectory_style)
    os.makedirs(WAYPOINTS_DIR, exist_ok=True)
    payload = dict(data)
    style = normalize_trajectory_style(trajectory_style)
    payload["trajectory_preset"] = normalize_preset(preset)
    payload["trajectory_scale"] = TRAJECTORY_PRESETS[normalize_preset(preset)]["scale"]
    payload["trajectory_style"] = style
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def save_joint_variant_from_blend(arm_scope, blend_data, preset="std"):
    """由混合 J/L 采集生成同名幅度的全关节文件。"""
    joint_data = copy.deepcopy(blend_data)
    joint_data["points"] = joint_only_points(joint_data["points"])
    joint_data["trajectory_style"] = "joint"
    save_captured(arm_scope, joint_data, preset, "joint")
    return captured_path(arm_scope, preset, "joint")


def build_runtime_spec(
    mode, speed, arm_scope, preset="std", speed_2=None, trajectory_style="blend"):
    scope = normalize_scope(arm_scope)
    mode = str(mode or "nrt").strip().lower()
    preset = normalize_preset(preset)
    style = normalize_trajectory_style(trajectory_style)
    speed_15 = _check_speed(speed)
    speed_2 = _check_speed(speed_2) if speed_2 is not None else speed_15
    captured = load_captured(scope, preset, style)
    if not captured.get("points"):
        capture_hint = {
            "dual": "双臂",
            "full": "双臂+躯干（请点网页「采集数据」）",
            "left": "左臂",
            "right": "右臂",
        }
        raise RuntimeError(
            "还没有采集路点。请先在 1.5 代上采集{}。".format(
                capture_hint.get(scope, "对应部位")))
    spec = dict(captured)
    spec["dispatch_scope"] = scope
    spec["parts"] = parts_for_dispatch_scope(scope)
    spec["speed"] = speed_15
    spec["speed_15"] = speed_15
    spec["speed_2"] = speed_2
    spec["trajectory_style"] = style
    spec["session"] = session_id(
        mode, speed_15, scope, preset, speed_2, style)
    if mode == "fc":
        spec["mode"] = "rt"
        spec["force_control"] = True
    elif mode == "rt":
        spec["mode"] = "rt"
        spec.pop("force_control", None)
    else:
        spec["mode"] = "nrt"
        spec.pop("force_control", None)
    spec["title"] = session_title(
        mode, speed_15, scope, bool(spec.get("force_control")), preset, speed_2, style)
    return spec


def build_spec_for_trajectory(trajectory_key, mode):
    scope, preset, speed_15, speed_2, style = parse_trajectory_key(trajectory_key)
    return build_runtime_spec(mode, speed_15, scope, preset, speed_2, style)


def sync_modecmp_from_runs(trajectory_key, generation, modes=None):
    """若 modecmp 缺 CSV 但 runs/<session> 已有，复制到 modecmp（修 output-dir 遗漏时的回填）。"""
    generation = normalize_generation(generation)
    mode_list = list(modes or MOTION_MODES)
    imported = []
    for mode in mode_list:
        dest_dir = modecmp_run_dir(trajectory_key, generation, mode)
        dest_csv = os.path.join(dest_dir, "joints.csv")
        if os.path.isfile(dest_csv):
            continue
        try:
            spec = build_spec_for_trajectory(trajectory_key, mode)
        except Exception:
            continue
        src_dir = os.path.join(runs_dir(spec["session"]), generation)
        src_csv = os.path.join(src_dir, "joints.csv")
        if not os.path.isfile(src_csv):
            continue
        os.makedirs(dest_dir, exist_ok=True)
        for name in ("joints.csv", "meta.json", "waypoints.json"):
            src_path = os.path.join(src_dir, name)
            if os.path.isfile(src_path):
                shutil.copy2(src_path, os.path.join(dest_dir, name))
        imported.append(mode)
    return imported


def spec_from_session(session_name):
    mode, scope, speed_15, preset, speed_2, style = parse_session(session_name)
    return build_runtime_spec(
        mode, speed_15, scope, preset, speed_2, style)


def stop_arm_http(host, arm_name, http_port=6540):
    url = "http://{}:{}/api/v1/arm/{}/stop".format(
        host, int(http_port), arm_name)
    post_json(url, {})


def emergency_stop(host, http_port=6540):
    """软件急停。2 代走 /arm/emergency_stop；1.5 代无此接口时改为各臂软停。"""
    base = "http://{}:{}".format(host, int(http_port))
    try:
        post_json(base + "/api/v1/arm/emergency_stop", {})
        return "emergency_stop"
    except RuntimeError:
        pass
    stopped = []
    errors = []
    for arm_name in ("left_arm", "right_arm", "body"):
        try:
            stop_arm_http(host, arm_name, http_port)
            stopped.append(arm_name)
        except RuntimeError as exc:
            errors.append("{}: {}".format(arm_name, exc))
    if stopped:
        if errors:
            print("警告: 部分 stop 失败 " + "; ".join(errors))
        return "soft_stop:" + ",".join(stopped)
    raise RuntimeError(
        "软件急停失败，各臂软停也失败: " + "; ".join(errors))


def chassis_stop_latch_active(host, http_port=6540):
    """gateway 内存里的底盘停止锁（臂硬急停联动也会置位）。"""
    url = "http://{}:{}/api/v1/chassis/stopped".format(host, int(http_port))
    body = get_json(url, timeout=5)
    data = body.get("data") if isinstance(body.get("data"), dict) else body
    return bool(data.get("stopped"))


def arms_in_stopped_state(host, http_port=6540):
    """经 diagnostics 查询各 arm_node 的 stopped 标志。"""
    url = "http://{}:{}/api/v1/diagnostics?arm_timeout=2".format(
        host, int(http_port))
    try:
        body = get_json(url, timeout=25)
    except Exception:
        return []
    data = body.get("data") if isinstance(body.get("data"), dict) else body
    arms = (data or {}).get("arms") or {}
    stopped = []
    for name in ("left_arm", "right_arm", "body"):
        info = arms.get(name) if isinstance(arms, dict) else None
        if isinstance(info, dict) and info.get("stopped"):
            stopped.append(name)
    return stopped


def reset_arms_if_stopped(host, http_port=6540, label=""):
    stopped = arms_in_stopped_state(host, http_port)
    if not stopped:
        return False
    tag = "{} ".format(label) if label else ""
    base = "http://{}:{}".format(host, int(http_port))
    print(
        "{}臂/躯干处于硬停锁（stopped），执行 arm/reset: {}".format(
            tag, ", ".join(stopped)))
    post_json(base + "/api/v1/arm/reset", {}, timeout=120)
    time.sleep(0.3)
    still = arms_in_stopped_state(host, http_port)
    if still:
        raise RuntimeError(
            "{}reset 后仍 stopped: {}。请网页解除急停或检查 arm_node 日志".format(
                tag, ", ".join(still)))
    print("{}arm/reset 完成，可再下发运动".format(tag))
    return True


def ensure_gateway_motion_gate(host, http_port=6540, label=""):
    """对比/采集前：清底盘软件锁 + 臂硬停锁。"""
    cleared = clear_gateway_motion_latch(host, http_port, label=label)
    reset = reset_arms_if_stopped(host, http_port, label=label)
    return cleared or reset


def clear_gateway_motion_latch(host, http_port=6540, label=""):
    """解除底盘停止锁，否则 1.5/2 代臂 move 都会被拒。"""
    if not chassis_stop_latch_active(host, http_port):
        return False
    tag = "{} ".format(label) if label else ""
    print(
        "{}检测到底盘停止锁（多为此前臂联动急停残留，未必按过底盘急停），尝试解除…".format(
            tag))
    base = "http://{}:{}".format(host, int(http_port))
    try:
        post_json(base + "/api/v1/chassis/release_emergency_stop", {}, timeout=30)
    except Exception as exc:
        print("{}chassis/release 失败: {}，改试 arm/reset…".format(tag, exc))
        post_json(base + "/api/v1/arm/reset", {}, timeout=120)
    if chassis_stop_latch_active(host, http_port):
        raise RuntimeError(
            "{}底盘停止锁仍在，请确认 sr_amr_control 在跑并手动 POST "
            "{}/api/v1/chassis/release_emergency_stop".format(tag, base))
    print("{}底盘停止锁已清除，可下发臂运动".format(tag))
    return True


def emergency_stop_both(host_15, host_2, http_port=6540):
    errors = []
    lock = threading.Lock()

    def work(host, label):
        try:
            mode = emergency_stop(host, http_port)
            print("[{}] {}".format(
                label, "已软件急停" if mode == "emergency_stop" else "已对各臂软停"))
        except Exception as exc:
            with lock:
                errors.append("{}: {}".format(label, exc))

    threads = [
        threading.Thread(target=work, args=(host_15, "1.5")),
        threading.Thread(target=work, args=(host_2, "2")),
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=15.0)
    if errors:
        raise RuntimeError("；".join(errors))


def case_parts(spec):
    """场景要动哪些部位。单臂沿用 arm，双臂协同是 left 和 right。"""
    if spec.get("dispatch_scope"):
        parts = tuple(parts_for_dispatch_scope(spec["dispatch_scope"]))
    elif spec.get("parts"):
        parts = tuple(spec["parts"])
    elif spec.get("arm") == "dual":
        parts = ("left", "right")
    else:
        parts = (spec.get("arm") or "right",)
    for part in parts:
        if part not in DOF:
            raise ValueError("不认识的部位 {}".format(part))
    return parts


def arm_part_for_sync(points_by_part):
    for name in ("right", "left"):
        if name in points_by_part:
            return name
    return None


def motion_record_parts(points_by_part):
    """录制顺序：臂在前，躯干在后。"""
    arms = [p for p in ("left", "right") if p in points_by_part]
    if "body" in points_by_part:
        return tuple(arms) + ("body",)
    return tuple(arms)


# 腰 1/2 在 /joint_states/body 数组里的下标（先腰 4 后头 2）。
# 2 代与 1.5 一致取数组前两轴（Calf/Thigh），与 ROS 顺序一致。
BODY_WAIST_AXIS_INDEX = {
    "1.5": (0, 1),  # waist_1_joint, waist_2_joint
    "2": (0, 1),  # Calf_joint, Thigh_joint
}


def body_waist_axis_indices(generation):
    gen = normalize_generation(generation) if generation else "1.5"
    return BODY_WAIST_AXIS_INDEX.get(gen, (0, 1))


def build_body_waist_track(
    home_joints, n_points, amp_deg=None, blend_mm=None, generation=None,
    waist_cycles=None):
    """与臂路点同数量；仅动腰 1、2 轴，其余轴保持 home。"""
    if blend_mm is None:
        blend_mm = CONTINUOUS_BLEND_MM
    amp = amp_deg if amp_deg is not None else DEFAULT_BODY_WAIST_AMP_DEG
    if len(amp) < 2:
        raise ValueError("躯干幅度需要 2 个数（腰 1 轴、腰 2 轴，单位度）")
    a0 = math.radians(float(amp[0]))
    a1 = math.radians(float(amp[1]))
    home = [float(v) for v in home_joints]
    if len(home) != DOF["body"]:
        raise ValueError("躯干需要 {} 个关节，收到 {}".format(DOF["body"], len(home)))
    n = int(n_points)
    if n < 1:
        raise ValueError("路点数量至少为 1")
    ax0, ax1 = body_waist_axis_indices(generation)
    cycles = float(waist_cycles if waist_cycles is not None else DEFAULT_BODY_WAIST_CYCLES)
    if cycles < 1.0:
        cycles = 1.0
    out = []
    for i in range(n):
        t = 0.0 if n <= 1 else float(i) / float(n - 1)
        joints = list(home)
        # 两轴在 t=0、t=1 都回到 home，避免多次对比后躯干前倾累积
        phase = cycles * math.pi * t
        joints[ax0] = home[ax0] + a0 * math.sin(phase)
        joints[ax1] = home[ax1] + a1 * math.sin(phase)
        blend = 0 if i == n - 1 else int(blend_mm)
        out.append({
            "kind": "joint",
            "joints": joints,
            "threshold_mm": blend,
        })
    return out


def body_waist_peak_span_deg(points, generation=None):
    """路点里腰 1/2 相对起点的最大偏离（度），便于现场确认是否真有摆动。"""
    if not points:
        return 0.0, 0.0
    ax0, ax1 = body_waist_axis_indices(generation)
    j0 = points[0]["joints"]
    peak0 = 0.0
    peak1 = 0.0
    for pt in points:
        joints = pt["joints"]
        peak0 = max(peak0, abs(joints[ax0] - j0[ax0]))
        peak1 = max(peak1, abs(joints[ax1] - j0[ax1]))
    return math.degrees(peak0), math.degrees(peak1)


def trajectory_point_count(points_by_part):
    """臂路点数量（双臂需左右一致）。"""
    arms = [p for p in ("right", "left") if p in points_by_part]
    if not arms:
        raise RuntimeError("没有臂路点，无法附加躯干运动")
    counts = [len(points_by_part[p]) for p in arms]
    if len(set(counts)) > 1:
        raise RuntimeError("双臂路点数量不一致: {}".format(
            ", ".join("{}={}".format(p, len(points_by_part[p])) for p in arms)))
    return counts[0]


def body_home_joints(spec, host, http_port, prefer_live_on_host=False):
    """躯干 home：优先采集文件里的 body；2 代下发默认读本机当前关节。"""
    gen = None
    home = (spec or {}).get("home")
    if isinstance(home, dict):
        body = home.get("body")
        if isinstance(body, dict) and body.get("joints"):
            if not prefer_live_on_host:
                return [float(v) for v in body["joints"]]
    joints, _pose, gen = fetch_arm(host, http_port, "body")
    return joints


def add_body_waist_motion(
    points_by_part, host, http_port, amp_deg=None, spec=None, generation=None,
    n_points=None, waist_cycles=None):
    """按躯干 home 生成与臂同步的腰 1/2 轴路点，写入 points_by_part['body']。"""
    n = int(n_points) if n_points is not None else trajectory_point_count(points_by_part)
    prefer_live = normalize_generation(generation) == "2" if generation else False
    joints = body_home_joints(spec, host, http_port, prefer_live_on_host=prefer_live)
    cycles = waist_cycles
    if cycles is None and isinstance(spec, dict):
        cycles = spec.get("body_waist_cycles")
    points_by_part["body"] = build_body_waist_track(
        joints, n, amp_deg, generation=generation, waist_cycles=cycles)
    p0, p1 = body_waist_peak_span_deg(points_by_part["body"], generation)
    print(
        "躯干路点：腰轴 {}、{} 峰值偏离 {:.2f}° / {:.2f}°（相对路点 0）".format(
            body_waist_axis_indices(generation)[0],
            body_waist_axis_indices(generation)[1],
            p0,
            p1,
        ))
    return points_by_part


def points_by_part(spec):
    parts = case_parts(spec)
    arm_parts = [part for part in parts if part != "body"]
    raw = spec.get("points")
    if not raw:
        raise RuntimeError("还没有绝对路点。先在 1.5 代上采集单臂或双臂。")
    if isinstance(raw, list):
        if len(arm_parts) != 1:
            raise RuntimeError("双臂场景的 points 需要按 left、right 分开")
        return {arm_parts[0]: raw}
    missing = [part for part in arm_parts if not raw.get(part)]
    if missing:
        raise RuntimeError("还没有这些部位的绝对路点: {}".format("、".join(missing)))
    return {part: raw[part] for part in arm_parts}


def motion_mode(spec):
    """nrt 走混合轨迹，rt 走高频伺服。力控只能在高频下开。"""
    if spec.get("force_control"):
        return "rt"
    mode = str(spec.get("mode") or "nrt").strip().lower()
    if mode in ("rt", "servo"):
        return "rt"
    return "nrt"

HTTP_PORT = 6540
ROS_PORT = 9090
SAMPLE_DT = 0.02

# 与配置页默认一致：关节阻抗，规划速度不另打折。
FORCE_CONTROL_PARAMS = {
    "control_type": 0,
    "joint_stiffness": [1000.0, 1000.0, 1000.0, 1000.0, 100.0, 100.0, 100.0],
    "external_torque_stop_nm": [10.0, 10.0, 10.0, 10.0, 10.0, 10.0],
    "speed_limit_ratio": 1.0,
    "joint_damping": [],
    "fc_jnt_pos_safety_threshold": None,
}

PARTS = ("left", "right", "body")
DOF = {"left": 7, "right": 7, "body": 6}
TOPICS = {
    "left": "/joint_states/left_arm",
    "right": "/joint_states/right_arm",
    "body": "/joint_states/body",
}

# 与 HumanoidRobotClient RosBridge.STATUS_QOS 一致（2 代 inex_arm 高频关节走 BEST_EFFORT）。
ROS_STATUS_QOS = {
    "history": "keep_last",
    "depth": 5,
    "reliability": "best_effort",
    "durability": "volatile",
}

_ARM_NODE_NAME = {
    "left": "left_arm",
    "right": "right_arm",
    "body": "body",
}

JOINT_NAMES = {
    "1.5": {
        "left": [
            "left_shoulder_pan_joint",
            "left_shoulder_lift_joint",
            "left_elbow_1_joint",
            "left_elbow_2_joint",
            "left_wrist_1_joint",
            "left_wrist_2_joint",
            "left_wrist_3_joint",
        ],
        "right": [
            "right_shoulder_pan_joint",
            "right_shoulder_lift_joint",
            "right_elbow_1_joint",
            "right_elbow_2_joint",
            "right_wrist_1_joint",
            "right_wrist_2_joint",
            "right_wrist_3_joint",
        ],
        "body": [
            "waist_1_joint",
            "waist_2_joint",
            "waist_3_joint",
            "waist_4_joint",
            "neck_joint",
            "head_joint",
        ],
    },
    "2": {
        "left": [
            "AR5-5_08L-W4C1C5-ZY2_joint_1",
            "AR5-5_08L-W4C1C5-ZY2_joint_2",
            "AR5-5_08L-W4C1C5-ZY2_joint_3",
            "AR5-5_08L-W4C1C5-ZY2_joint_4",
            "AR5-5_08L-W4C1C5-ZY2_joint_5",
            "AR5-5_08L-W4C1C5-ZY2_joint_6",
            "AR5-5_08L-W4C1C5-ZY2_joint_7",
        ],
        "right": [
            "AR5-5_08R-W4C1C5-ZY2_joint_1",
            "AR5-5_08R-W4C1C5-ZY2_joint_2",
            "AR5-5_08R-W4C1C5-ZY2_joint_3",
            "AR5-5_08R-W4C1C5-ZY2_joint_4",
            "AR5-5_08R-W4C1C5-ZY2_joint_5",
            "AR5-5_08R-W4C1C5-ZY2_joint_6",
            "AR5-5_08R-W4C1C5-ZY2_joint_7",
        ],
        "body": [
            "Calf_joint",
            "Thigh_joint",
            "Waist_joint",
            "Chest_joint",
            "Neck_joint",
            "Head_joint",
        ],
    },
}

def csv_header(parts):
    header = ["t_sec"]
    for part in parts:
        for index in range(1, DOF[part] + 1):
            header.append("{}_j{}".format(part, index))
    return header


def normalize_generation(text):
    value = str(text).strip().lower()
    if value in ("1.5", "1.5代", "gen1.5", "rokae1.5"):
        return "1.5"
    if value in ("2", "2代", "gen2", "rokae2"):
        return "2"
    raise ValueError("generation 只能是 1.5 或 2，收到 {}".format(text))


def _validate_points(data):
    parts = case_parts(data)
    points = data.get("points")
    if not points:
        return
    style = data.get("trajectory_style") or "blend"
    require_mixed = normalize_trajectory_style(style) == "blend"
    if isinstance(points, list):
        if len(parts) != 1:
            raise ValueError("双臂场景的 points 需要按 left、right 分开")
        _check_point_list(points, parts[0], "points", require_mixed=require_mixed)
    elif isinstance(points, dict):
        for part in parts:
            if part == "body":
                continue
            _check_point_list(
                points.get(part), part, "points." + part, require_mixed=require_mixed)
    else:
        raise ValueError("points 必须是列表，或按部位分开的对象")


def load_waypoints(path):
    """读一份 JSON 路点或运行时描述（兼容旧脚本）。"""
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    _validate_points(data)
    return data


def _check_joints(values, label, dof):
    if values is None or len(values) != dof:
        raise ValueError("{} 的关节需要 {} 个数".format(label, dof))


def _check_delta_list(deltas, part, label):
    if not deltas or len(deltas) != 10:
        raise ValueError("{} 需要 10 个路点".format(label))
    for index, delta in enumerate(deltas):
        _check_arm_delta(delta, "{}[{}]".format(label, index), DOF[part])


def _check_point_list(points, part, label, require_mixed=True):
    _check_delta_list(points, part, label)
    for index, point in enumerate(points):
        if require_mixed or point.get("kind") == "line":
            _check_arm_point(point, "{}[{}]".format(label, index), DOF[part])
        else:
            _check_arm_delta(point, "{}[{}]".format(label, index), DOF[part])
    kinds = [point["kind"] for point in points]
    if require_mixed and ("joint" not in kinds or "line" not in kinds):
        raise ValueError("{} 里要同时有关节运动和直线运动".format(label))
    if not require_mixed:
        for index, point in enumerate(points):
            if point.get("kind") != "joint":
                raise ValueError("{}[{}] 全关节轨迹只能是 joint".format(label, index))


def _check_arm_delta(delta, label, dof):
    kind = delta.get("kind")
    if kind not in ("joint", "line"):
        raise ValueError("{} kind 只能是 joint 或 line".format(label))
    _check_joints(delta.get("joints"), label, dof)
    if kind == "line":
        xyz = delta.get("xyz")
        if xyz is None or len(xyz) != 3:
            raise ValueError("{} 直线运动需要 xyz 偏移（米）".format(label))
    if "threshold_mm" not in delta:
        raise ValueError("{} 缺少 threshold_mm".format(label))


def _check_arm_point(point, label, dof):
    _check_arm_delta(point, label, dof)
    if point["kind"] == "line":
        pose = point.get("pose") or {}
        position = pose.get("position")
        orientation = pose.get("orientation")
        if position is None or len(position) != 3:
            raise ValueError("{} 直线运动缺少法兰位置".format(label))
        if orientation is None or len(orientation) != 4:
            raise ValueError("{} 直线运动缺少法兰姿态 wxyz".format(label))


def joints_from_dict(joint_dict, arm):
    """按 1.5 或 2 代的关节名把字典排成轴序。"""
    for generation in ("1.5", "2"):
        names = JOINT_NAMES[generation][arm]
        if all(name in joint_dict for name in names):
            return [float(joint_dict[name]) for name in names], generation
    raise ValueError("关节名对不上 {} 的 1.5 代或 2 代".format(arm))


def quat_wxyz(orientation):
    if isinstance(orientation, dict):
        return [
            float(orientation["w"]),
            float(orientation["x"]),
            float(orientation["y"]),
            float(orientation["z"]),
        ]
    if orientation is None or len(orientation) != 4:
        raise ValueError("姿态需要 4 个数 wxyz，收到 {}".format(orientation))
    return [float(value) for value in orientation]


def arm_http_name(part):
    """Gateway 路径段：left/right → left_arm/right_arm，body → body。"""
    if part == "body":
        return "body"
    return "{}_arm".format(part)


def fetch_arm(host, http_port, arm):
    """读臂或躯干关节；left/right 带法兰位姿，body 仅关节也可。"""
    url = "http://{}:{}/api/v1/arm/{}".format(
        host, int(http_port), arm_http_name(arm))
    data = (get_json(url).get("data") or {})
    joints, generation = joints_from_dict(data.get("joint") or {}, arm)
    position = data.get("position")
    if position is not None and len(position) == 3:
        pose = {
            "position": [float(value) for value in position],
            "orientation": quat_wxyz(data.get("orientation")),
        }
    elif arm == "body":
        pose = {
            "position": [0.0, 0.0, 0.0],
            "orientation": [1.0, 0.0, 0.0, 0.0],
        }
    else:
        raise RuntimeError("没有读到{}法兰位置".format(arm))
    return joints, pose, generation


def fetch_right_arm(host, http_port):
    return fetch_arm(host, http_port, "right")


def fetch_arm_task(host, http_port, arm):
    """GET /arm/{name} 上的 task 字段（可能为空，失败态有时只在 diagnostics）。"""
    url = "http://{}:{}/api/v1/arm/{}".format(
        host, int(http_port), arm_http_name(arm))
    data = (get_json(url, timeout=8).get("data") or {})
    task = data.get("task")
    return task if isinstance(task, dict) else None


def fetch_diagnostics_arm_task(host, http_port, arm):
    """diagnostics.arms 里的 current_task。"""
    url = "http://{}:{}/api/v1/diagnostics?arm_timeout=2".format(
        host, int(http_port))
    try:
        body = get_json(url, timeout=20)
    except Exception:
        return None
    data = body.get("data") if isinstance(body.get("data"), dict) else body
    arms = (data or {}).get("arms") or {}
    name = arm_http_name(arm)
    info = arms.get(name) if isinstance(arms, dict) else None
    if not isinstance(info, dict):
        return None
    task = info.get("current_task")
    return task if isinstance(task, dict) else None


def merged_arm_task(host, http_port, arm):
    """合并 HTTP 与 diagnostics 的任务视图，优先带失败信息的。"""
    tasks = []
    for getter in (fetch_arm_task, fetch_diagnostics_arm_task):
        try:
            task = getter(host, http_port, arm)
        except Exception:
            task = None
        if task:
            tasks.append(task)
    if not tasks:
        return None
    failed = [
        t for t in tasks
        if str(t.get("state") or "").lower() == "failed"
    ]
    return failed[0] if failed else tasks[0]


def format_servo_task_failure(message, generation=""):
    """把 arm_node 失败文案补一句 1.5 力控现场提示。"""
    text = str(message or "").strip()
    if not text:
        return ""
    gen = normalize_generation(generation) if generation else ""
    if gen != "1.5":
        return text
    if any(
        token in text
        for token in ("FcStart", "jointImpedance", "力控开启", "力矩偏差", "工具")
    ):
        return (
            text
            + "。常见原因：工具/负载与实机不符（请示教器或 HTTP set_tool/set_load 对齐后，"
            "先用 Client 配置页开关力控验证）"
        )
    return text


def check_motion_tasks_failed(
    host, http_port, parts, task_id_by_part=None, generation="1.5"):
    """任务已 failed 时立即抛错，避免干等关节速度。"""
    task_id_by_part = task_id_by_part or {}
    for part in parts:
        if part == "body":
            continue
        task = merged_arm_task(host, http_port, part)
        if not task:
            continue
        state = str(task.get("state") or "").lower()
        if state != "failed":
            continue
        tid = task.get("task_id")
        expect = task_id_by_part.get(part)
        if expect and tid and tid != expect:
            continue
        msg = format_servo_task_failure(task.get("message"), generation=generation)
        raise RuntimeError("{} 运动任务失败: {}".format(part, msg or "见 arm_node 日志"))


def _rot_from_quat(quat):
    w, x, y, z = quat
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-12:
        raise ValueError("姿态四元数为 0")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def _quat_from_rot(rot):
    trace = rot[0][0] + rot[1][1] + rot[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rot[2][1] - rot[1][2]) / scale
        y = (rot[0][2] - rot[2][0]) / scale
        z = (rot[1][0] - rot[0][1]) / scale
    elif rot[0][0] > rot[1][1] and rot[0][0] > rot[2][2]:
        scale = math.sqrt(1.0 + rot[0][0] - rot[1][1] - rot[2][2]) * 2.0
        w = (rot[2][1] - rot[1][2]) / scale
        x = 0.25 * scale
        y = (rot[0][1] + rot[1][0]) / scale
        z = (rot[0][2] + rot[2][0]) / scale
    elif rot[1][1] > rot[2][2]:
        scale = math.sqrt(1.0 + rot[1][1] - rot[0][0] - rot[2][2]) * 2.0
        w = (rot[0][2] - rot[2][0]) / scale
        x = (rot[0][1] + rot[1][0]) / scale
        y = 0.25 * scale
        z = (rot[1][2] + rot[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + rot[2][2] - rot[0][0] - rot[1][1]) * 2.0
        w = (rot[1][0] - rot[0][1]) / scale
        x = (rot[0][2] + rot[2][0]) / scale
        y = (rot[1][2] + rot[2][1]) / scale
        z = 0.25 * scale
    return [w, x, y, z]


def _mul_rot(left, right):
    return [
        [sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3)]
        for row in range(3)
    ]


def _mul_vec(rot, vec):
    return [sum(rot[row][k] * vec[k] for k in range(3)) for row in range(3)]


def _pose_rt(pose):
    return _rot_from_quat(quat_wxyz(pose["orientation"])), [float(value) for value in pose["position"]]


def base_change(pose_15, pose_2):
    """同一法兰在两个臂基座下的位姿，得到把 1.5 代基座点变到 2 代基座的变换。"""
    rot_15, pos_15 = _pose_rt(pose_15)
    rot_2, pos_2 = _pose_rt(pose_2)
    rot_15_t = [[rot_15[col][row] for col in range(3)] for row in range(3)]
    inv_pos = [-sum(rot_15_t[row][k] * pos_15[k] for k in range(3)) for row in range(3)]
    rot = _mul_rot(rot_2, rot_15_t)
    pos = [value + pos_2[row] for row, value in enumerate(_mul_vec(rot_2, inv_pos))]
    return rot, pos


def apply_base_change(transform, pose):
    rot_delta, pos_delta = transform
    rot, pos = _pose_rt(pose)
    return {
        "position": [value + pos_delta[row] for row, value in enumerate(_mul_vec(rot_delta, pos))],
        "orientation": _quat_from_rot(_mul_rot(rot_delta, rot)),
    }


def home_pose_of(spec):
    home = (spec.get("home") or {}).get("pose")
    if home and home.get("position") and home.get("orientation"):
        return {
            "position": [float(value) for value in home["position"]],
            "orientation": quat_wxyz(home["orientation"]),
        }
    for point in spec.get("points") or []:
        if point.get("kind") == "line" and point.get("xyz") and point.get("pose"):
            position = point["pose"]["position"]
            return {
                "position": [
                    float(position[i]) - float(point["xyz"][i]) for i in range(3)
                ],
                "orientation": quat_wxyz(point["pose"]["orientation"]),
            }
    raise RuntimeError("没有 1.5 代起点法兰，无法把基坐标变到 2 代")


def retarget_line_poses(points, pose_15, pose_2):
    """关节路点不动。直线的法兰位姿从 1.5 代臂基座变到 2 代臂基座。"""
    transform = base_change(pose_15, pose_2)
    retargeted = []
    for point in points:
        copied = {
            "kind": point["kind"],
            "joints": [float(value) for value in point["joints"]],
            "threshold_mm": int(point["threshold_mm"]),
        }
        if point["kind"] == "line":
            copied["pose"] = apply_base_change(transform, point["pose"])
            if point.get("xyz") is not None:
                copied["xyz"] = [float(value) for value in point["xyz"]]
        retargeted.append(copied)
    return retargeted, transform


def absolute_points(home_joints, home_pose, deltas):
    """home_pose = {position: [x,y,z], orientation: [w,x,y,z]}。直线保持姿态，只平移。"""
    count = len(home_joints)
    points = []
    for delta in deltas:
        joints = [
            float(home_joints[i]) + float(delta["joints"][i]) for i in range(count)
        ]
        point = {
            "kind": delta["kind"],
            "joints": joints,
            "threshold_mm": int(delta["threshold_mm"]),
        }
        if delta["kind"] == "line":
            position = [
                float(home_pose["position"][i]) + float(delta["xyz"][i]) for i in range(3)
            ]
            point["pose"] = {
                "position": position,
                "orientation": [float(value) for value in home_pose["orientation"]],
            }
            point["xyz"] = [float(value) for value in delta["xyz"]]
        points.append(point)
    return points


def build_arm_waypoints(points, generation, arm, speed):
    """单臂混合轨迹。直线带法兰位姿和关节种子，中间点带转弯半径。"""
    names = JOINT_NAMES[generation][arm]
    waypoints = []
    for point in points:
        joints = {
            names[i]: float(point["joints"][i]) for i in range(len(names))
        }
        item = {
            "speed": int(speed),
            "threshold": int(point["threshold_mm"]),
        }
        if point["kind"] == "line":
            position = point["pose"]["position"]
            quat = point["pose"]["orientation"]
            item["type"] = "pose"
            item["target"] = {
                "position": {
                    "x": float(position[0]),
                    "y": float(position[1]),
                    "z": float(position[2]),
                },
                "orientation": {
                    "w": float(quat[0]),
                    "x": float(quat[1]),
                    "y": float(quat[2]),
                    "z": float(quat[3]),
                },
            }
            item["joints"] = joints
            item["tcp_position"] = [float(value) for value in position]
        else:
            item["type"] = "joint"
            item["target_positions"] = joints
            if point.get("tcp_position"):
                item["tcp_position"] = [
                    float(value) for value in point["tcp_position"][:3]
                ]
        waypoints.append(item)
    return {"waypoints": waypoints}


def get_json(url, timeout=10):
    request = urllib.request.Request(url)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            text = response.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode("utf-8", "replace")
        raise RuntimeError("HTTP {} {}".format(exc.code, detail))
    except urllib.error.URLError as exc:
        raise RuntimeError("连不上 {}: {}".format(url, exc.reason))
    parsed = json.loads(text)
    if parsed.get("status") == "error":
        raise RuntimeError(parsed.get("message") or text)
    return parsed


def post_json(url, payload, timeout=60):
    body = json.dumps(payload).encode("utf-8")
    request = urllib.request.Request(
        url,
        data=body,
        headers={"Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            text = response.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode("utf-8", "replace")
        raise RuntimeError("HTTP {} {}".format(exc.code, detail))
    except urllib.error.URLError as exc:
        raise RuntimeError("连不上 {}: {}".format(url, exc.reason))
    parsed = json.loads(text)
    if parsed.get("status") == "error":
        raise RuntimeError(parsed.get("message") or text)
    return parsed


def early_check_body_joint_stream(recorder, wait_s=2.5):
    """全身会话：臂 topic 已有而 body 无 → 快速失败并说明与轨迹无关。"""
    if "body" not in recorder.parts:
        return
    time.sleep(float(wait_s))
    latest, _series = recorder.snapshot()
    if "body" in latest:
        return
    arms_ok = [p for p in ("left", "right") if p in recorder.parts and p in latest]
    if len(arms_ok) < 1:
        return
    n = fetch_body_joint_count(recorder.http_host, recorder.http_port)
    raise RuntimeError(
        "左/右臂 /joint_states 正常，但躯干 topic 无数据（HTTP body.joint 共 {} 个键）。"
        "全身运动需要躯干关节反馈，这与路点/轨迹格式改动无关；"
        "请在 1.5 机上查 arm_node_body（PCB4 连接、jointPos、状态推流），"
        "必要时重启 ros2 launch gateway_bringup。".format(n if n >= 0 else "?"))


def fetch_body_joint_count(host, http_port):
    """HTTP 读 body 关节字典是否非空（1.5 无 ROS 时用）。"""
    try:
        url = "http://{}:{}/api/v1/arm/body".format(host, int(http_port))
        data = (get_json(url, timeout=6).get("data") or {})
        joint_dict = data.get("joint") or {}
        if not isinstance(joint_dict, dict) or not joint_dict:
            return 0
        return len(joint_dict)
    except Exception:
        return -1


def explain_joint_stream_failure(host, http_port, parts, generation, missing_parts=None):
    """rosbridge 已连通但收不到 /joint_states 时的现场提示（2 代多为总线未 OP）。"""
    hints = []
    missing = tuple(missing_parts or parts)
    try:
        url = "http://{}:{}/api/v1/diagnostics?arm_timeout=2".format(host, int(http_port))
        body = get_json(url, timeout=20)
        data = body.get("data") if isinstance(body.get("data"), dict) else body
        gen = (data or {}).get("generation") or ""
        arms = (data or {}).get("arms") or {}
        for part in missing:
            arm_name = _ARM_NODE_NAME.get(part, part)
            info = arms.get(arm_name) if isinstance(arms, dict) else None
            if not isinstance(info, dict):
                continue
            age = info.get("last_joint_publish_age_ms")
            if age is None:
                if arm_name == "body" and normalize_generation(generation) == "1.5":
                    n = fetch_body_joint_count(host, http_port)
                    if n == 0:
                        hints.append(
                            "body: /joint_states/body 无数据，且 HTTP joint 为空。"
                            "全身对比与轨迹文件无关，请查 arm_node_body 进程、PCB4 连接、"
                            "以及是否 startReceiveRobotState（可重启 gateway bringup）")
                    else:
                        hints.append(
                            "body: 未发 ROS 话题但 HTTP 有 {} 个关节名（可暂查 rosbridge QoS）".format(n))
                elif arm_name == "body":
                    hints.append(
                        "{}: 从未发过 /joint_states/{}（2 代 inex_arm 在总线未进 OP 或尚无 joint/state 时不会发）".format(
                            arm_name, arm_name))
                else:
                    hints.append(
                        "{}: 从未发过 /joint_states/{}（总线未全部进 OP，或控制器尚未推送 joint/state）".format(
                            arm_name, arm_name))
            elif isinstance(age, (int, float)) and float(age) > 3000:
                hints.append(
                    "{}: 上次关节话题距今 {:.0f} ms，请查 inex_arm 日志".format(
                        arm_name, float(age)))
            if info.get("stopped"):
                hints.append("{}: stopped=true，请先 POST /api/v1/arm/reset 或解除急停".format(arm_name))
        if generation == "2" and gen and "gen2" not in str(gen).lower():
            hints.append("gateway 报告代系 {}，与本次 --generation 2 不一致".format(gen))
    except Exception as exc:
        hints.append("读取 diagnostics 失败: {}".format(exc))
    for part in missing:
        arm_name = _ARM_NODE_NAME.get(part, part)
        try:
            get_json(
                "http://{}:{}/api/v1/arm/{}".format(host, int(http_port), arm_name),
                timeout=6)
        except RuntimeError as exc:
            text = str(exc)
            if "总线" in text or "OP" in text or "Joint" in text or "404" in text:
                hints.append("HTTP /api/v1/arm/{} → {}".format(arm_name, text[:240]))
    if not hints:
        hints.append(
            "请确认 inex_arm、rosbridge 在跑，EtherCAT 已全部进 OP，且 {} 能订上 /joint_states/*".format(
                "ws://{}:{}".format(host, ROS_PORT)))
    return "排查建议:\n  - " + "\n  - ".join(hints)


def order_positions(names, msg_names, msg_pos):
    """按关节名对齐。对不上名字但轴数相同则按话题顺序，并标明 source。"""
    if msg_pos is None:
        return None, ""
    index = {}
    for i, name in enumerate(msg_names or []):
        index[name] = i
    if names and all(name in index for name in names):
        return tuple(float(msg_pos[index[name]]) for name in names), "name"
    if len(msg_pos) == len(names):
        return tuple(float(value) for value in msg_pos), "index"
    return None, ""


class JointRecorder(object):
    """订阅三路 /joint_states，按轴序记下位置。"""

    def __init__(self, host, port, generation, parts=("right",), http_port=6540):
        self.url = "ws://{}:{}".format(host, int(port))
        self.http_host = host
        self.http_port = int(http_port)
        self.generation = generation
        self.names = JOINT_NAMES[generation]
        self.parts = tuple(parts)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.series = {part: [] for part in self.parts}
        self.name_source = {part: "" for part in self.parts}
        self.error = None
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._loop, name="joint-recorder")
        self._thread.daemon = True
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def clear(self):
        with self._lock:
            for part in self.parts:
                self.series[part] = []

    def snapshot(self):
        with self._lock:
            latest = {}
            for part in self.parts:
                if self.series[part]:
                    latest[part] = self.series[part][-1][1]
            series = {part: list(self.series[part]) for part in self.parts}
            return latest, series

    def wait_first(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.error:
                raise RuntimeError(self.error)
            latest, _series = self.snapshot()
            if all(part in latest for part in self.parts):
                return {part: latest[part] for part in self.parts}
            time.sleep(0.05)
        latest, _series = self.snapshot()
        missing = [part for part in self.parts if part not in latest]
        got = [part for part in self.parts if part in latest]
        hint = explain_joint_stream_failure(
            self.http_host, self.http_port, self.parts, self.generation,
            missing_parts=missing)
        raise RuntimeError(
            "在 {:.1f} 秒内未收齐关节（{}）。仍缺：{}；已有：{}。\n{}".format(
                float(timeout),
                self.url,
                "、".join(missing) if missing else "无",
                "、".join(got) if got else "无",
                hint))

    def _subscribe_messages(self, qos):
        msgs = []
        for part in self.parts:
            sub = {
                "op": "subscribe",
                "topic": TOPICS[part],
                "type": "sensor_msgs/msg/JointState",
                "queue_length": 1,
            }
            if qos is not None:
                sub["qos"] = dict(qos)
            msgs.append(sub)
        return msgs

    def _handle_publish(self, msg):
        part = None
        for name, topic in TOPICS.items():
            if msg.get("topic") == topic:
                part = name
                break
        if part is None or part not in self.parts:
            return False
        body = msg.get("msg") or {}
        ordered, source = order_positions(
            self.names[part], body.get("name"), body.get("position"))
        if ordered is None:
            return False
        with self._lock:
            self.series[part].append((time.monotonic(), ordered))
            self.name_source[part] = source
        return True

    def _loop(self):
        try:
            import websocket
        except ImportError:
            self.error = "缺少 websocket 模块，请用 Mech-Center 的 python.exe 运行"
            return
        qos_plan = [ROS_STATUS_QOS, None]
        plan_idx = 0
        while not self._stop.is_set():
            ws = None
            try:
                ws = websocket.create_connection(self.url, timeout=5)
                ws.settimeout(0.5)
                qos = qos_plan[min(plan_idx, len(qos_plan) - 1)]
                for sub in self._subscribe_messages(qos):
                    ws.send(json.dumps(sub))
                connected_at = time.monotonic()
                need_parts = set(self.parts)
                while not self._stop.is_set():
                    try:
                        raw = ws.recv()
                    except websocket.WebSocketTimeoutException:
                        raw = None
                    if not raw:
                        latest, _ = self.snapshot()
                        if need_parts and all(p in latest for p in need_parts):
                            continue
                        if (
                            plan_idx == 0
                            and not any(self.series[p] for p in self.parts)
                            and time.monotonic() - connected_at >= 3.0
                        ):
                            plan_idx = 1
                            break
                        continue
                    try:
                        msg = json.loads(raw)
                    except ValueError:
                        continue
                    if msg.get("op") == "status" and str(msg.get("level", "")).lower() == "error":
                        if qos is not None:
                            plan_idx = 1
                            break
                        continue
                    if msg.get("op") != "publish":
                        continue
                    self._handle_publish(msg)
                if self._stop.is_set():
                    break
                if plan_idx >= len(qos_plan) - 1:
                    time.sleep(0.3)
                    continue
                if any(self.series[p] for p in self.parts):
                    plan_idx = 0
                    continue
            except Exception as exc:
                self.error = "关节订阅中断: {}".format(exc)
                time.sleep(0.5)
            finally:
                if ws is not None:
                    try:
                        ws.close()
                    except Exception:
                        pass


def max_joint_error(current, target):
    peak = 0.0
    for have, want in zip(current, target):
        peak = max(peak, abs(have - want))
    return peak


def grid_series(series, parts, dt=SAMPLE_DT):
    """把指定部件对齐到固定节拍。返回 [(t, part0, part1, ...), ...]。"""
    starts = []
    ends = []
    for part in parts:
        if not series.get(part):
            return []
        starts.append(series[part][0][0])
        ends.append(series[part][-1][0])
    t = max(starts)
    end = min(ends)
    rows = []
    while t <= end:
        values = []
        ready = True
        for part in parts:
            sample = _latest_at(series[part], t)
            if sample is None:
                ready = False
                break
            values.append(sample)
        if ready:
            rows.append((t,) + tuple(values))
        t += dt
    return rows


def _latest_at(samples, t):
    lo = 0
    hi = len(samples) - 1
    best = None
    while lo <= hi:
        mid = (lo + hi) // 2
        if samples[mid][0] <= t:
            best = samples[mid][1]
            lo = mid + 1
        else:
            hi = mid - 1
    return best


def speeds_on_grid(rows, parts):
    """每个节拍上，各部件关节速度绝对值的最大值。"""
    result = {part: [0.0] * len(rows) for part in parts}
    if len(rows) < 2:
        return result
    for i in range(1, len(rows)):
        dt = rows[i][0] - rows[i - 1][0]
        if dt <= 1e-4 or dt > 0.2:
            for part in parts:
                result[part][i] = result[part][i - 1]
            continue
        for part_index, part in enumerate(parts):
            peak = 0.0
            for prev, curr in zip(rows[i - 1][part_index + 1], rows[i][part_index + 1]):
                peak = max(peak, abs(curr - prev) / dt)
            result[part][i] = peak
    return result


def motion_bounds(times, speed, v_on, v_off, hold_s):
    """返回 (出发下标, 停稳下标)。没停稳够 hold_s 就返回 None。

    停稳下标是速度掉下去的那一拍，不含后面的等待。
    """
    start = None
    for i, value in enumerate(speed):
        if value > v_on:
            start = i
            break
    if start is None:
        return None
    quiet_since = None
    for i in range(start + 1, len(speed)):
        if speed[i] < v_off:
            if quiet_since is None:
                quiet_since = i
            if times[i] - times[quiet_since] >= hold_s:
                return start, quiet_since
        else:
            quiet_since = None
    return None
