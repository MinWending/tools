# -*- coding: utf-8 -*-
"""运动对比测试页。只调本目录的采集、下发和出图脚本，不改机器人运动逻辑。

示例:
  D:\\billy\\project\\Mech-Center_python\\python.exe page_server.py
  浏览器打开 http://127.0.0.1:8765/
"""
from __future__ import print_function

import json
import os
import re
import subprocess
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import motion_common
import plot_compare
import plot_mode_compare

PAGE_PORT = 8765
API_VERSION = 4
PYTHON = sys.executable
ROOT = motion_common.ROOT
PAGE_FILE = os.path.join(ROOT, "page", "index.html")
HISTORY_DIR = os.path.join(ROOT, "history")
HISTORY_INDEX = os.path.join(HISTORY_DIR, "index.json")
MODECMP_HISTORY_DIR = os.path.join(ROOT, "history_modecmp")
MODECMP_HISTORY_INDEX = os.path.join(MODECMP_HISTORY_DIR, "index.json")
ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")
HOST_15 = "192.168.71.51"
HOST_2 = "192.168.0.161"
HOST_RE = re.compile(r"^\d{1,3}(\.\d{1,3}){3}$")

_lock = threading.Lock()
_job = {
    "running": False,
    "name": "",
    "lines": [],
    "code": None,
}


def _read_history():
    if not os.path.isfile(HISTORY_INDEX):
        return []
    with open(HISTORY_INDEX, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    return data if isinstance(data, list) else []


def _write_history(items):
    os.makedirs(HISTORY_DIR, exist_ok=True)
    with open(HISTORY_INDEX, "w", encoding="utf-8") as handle:
        json.dump(items, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def save_history(session_name, spec):
    """把这一次运动的对比写成一份记录。网页只展示最新一份，旧的留在 history。"""
    folder_name = time.strftime("%Y%m%d-%H%M%S") + "_" + session_name
    folder = os.path.join(HISTORY_DIR, folder_name)
    os.makedirs(folder)
    runs_dir = motion_common.runs_dir(session_name)
    charts, runs, missing = plot_compare.plot_session(runs_dir, spec, folder)
    headline = "{}。".format(spec.get("title") or session_name)
    text = plot_compare.metric_lines(runs, headline)
    if missing:
        text.append("")
        text.append("这一次还缺另一代的录制，曲线里只有已经跑过的那一代。")
    with open(os.path.join(folder, "metrics.txt"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(text) + "\n")
    charts.sort(key=plot_compare.gen_chart_sort_key)
    chart_names = [os.path.basename(path) for path in charts]
    images_main = [name for name in chart_names if plot_compare.is_gen_main_chart(name)]
    images_detail = [name for name in chart_names if name not in images_main]
    if not images_main:
        images_main = chart_names
        images_detail = []
    record = {
        "id": folder_name,
        "session": session_name,
        "title": spec.get("title") or session_name,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "images": images_main,
        "images_detail": images_detail,
    }
    items = _read_history()
    items.insert(0, record)
    _write_history(items)
    _append("对比已保存到 history/{}".format(folder_name))
    return record


def _read_modecmp_history():
    if not os.path.isfile(MODECMP_HISTORY_INDEX):
        return []
    with open(MODECMP_HISTORY_INDEX, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    return data if isinstance(data, list) else []


def _write_modecmp_history(items):
    os.makedirs(MODECMP_HISTORY_DIR, exist_ok=True)
    with open(MODECMP_HISTORY_INDEX, "w", encoding="utf-8") as handle:
        json.dump(items, handle, ensure_ascii=False, indent=2)
        handle.write("\n")


def save_modecmp_history(trajectory_key, generation, modes=None):
    """同一代 NRT/高频/力控对比图写入 history_modecmp；无 CSV 时不写入历史。"""
    generation = motion_common.normalize_generation(generation)
    bundle_dir = motion_common.modecmp_bundle_dir(trajectory_key, generation)
    mode_list = list(modes or motion_common.MOTION_MODES)
    imported = motion_common.sync_modecmp_from_runs(trajectory_key, generation, mode_list)
    if imported:
        _append("已从 runs/ 回填 modecmp: " + ", ".join(imported))
    modes = mode_list
    bundle_path = os.path.join(bundle_dir, "bundle.json")
    if os.path.isfile(bundle_path):
        try:
            with open(bundle_path, "r", encoding="utf-8") as handle:
                meta = json.load(handle)
            modes = meta.get("modes") or modes
        except (OSError, ValueError):
            pass
    runs, missing = plot_mode_compare.load_mode_runs(bundle_dir, modes)
    if not runs:
        _append("同代模式对比：modecmp/ 与 runs/ 都没有关节 CSV，未写入历史记录。")
        for path in missing:
            _append("  缺 " + path)
        return None
    folder_name = time.strftime("%Y%m%d-%H%M%S") + "_{}_{}".format(
        trajectory_key, generation.replace(".", "_"))
    folder = os.path.join(MODECMP_HISTORY_DIR, folder_name)
    os.makedirs(folder, exist_ok=True)
    title = motion_common.trajectory_compare_title(trajectory_key, generation)
    text = plot_mode_compare.metric_lines_modes(runs, title + "。", generation)
    if missing:
        text.append("")
        text.append("还缺录制:")
        text.extend(missing)
    charts = []
    all_charts = []
    parts = plot_mode_compare.bundle_record_parts(bundle_dir, modes, runs)
    if parts:
        all_charts = plot_mode_compare.write_mode_compare_overlays(folder, runs, parts, title)
        dur_path = os.path.join(folder, "overview_duration.svg")
        if plot_mode_compare.write_duration_modes(dur_path, runs, parts, title + " · 完成用时"):
            all_charts.append(dur_path)
        charts = [
            path for path in all_charts
            if plot_mode_compare._is_modecmp_main_chart(os.path.basename(path))
        ]
    with open(os.path.join(folder, "metrics.txt"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(text) + "\n")
    with open(os.path.join(folder, "bundle.json"), "w", encoding="utf-8") as handle:
        json.dump({
            "trajectory_key": trajectory_key,
            "generation": generation,
            "modes": modes,
            "parts": parts,
            "title": title,
        }, handle, ensure_ascii=False, indent=2)
        handle.write("\n")

    charts.sort(key=plot_mode_compare._modecmp_chart_sort_key)
    record = {
        "id": folder_name,
        "kind": "modecmp",
        "trajectory_key": trajectory_key,
        "generation": generation,
        "parts": parts,
        "title": title,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "images": [os.path.basename(path) for path in charts],
        "images_detail": [os.path.basename(path) for path in all_charts if path not in charts],
    }
    items = _read_modecmp_history()
    items.insert(0, record)
    _write_modecmp_history(items)
    _append("同代模式对比已保存到 history_modecmp/{}".format(folder_name))
    return record


def record_modecmp_detail(record_id):
    items = _read_modecmp_history()
    if not items:
        return None
    if not record_id:
        record_id = items[0]["id"]
    if not ID_RE.match(record_id):
        raise ValueError("记录编号不正确")
    match = None
    for item in items:
        if item.get("id") == record_id:
            match = item
            break
    if match is None:
        raise ValueError("没有这条记录")
    folder = os.path.join(MODECMP_HISTORY_DIR, match["id"])
    metrics_path = os.path.join(folder, "metrics.txt")
    metrics = ""
    if os.path.isfile(metrics_path):
        with open(metrics_path, "r", encoding="utf-8") as handle:
            metrics = handle.read()
    images = []
    for name in match.get("images") or []:
        images.append({
            "name": name,
            "url": "/modecmp_history/{}/{}".format(match["id"], name),
        })
    detail_names = list(match.get("images_detail") or [])
    if not detail_names and os.path.isdir(folder):
        for name in os.listdir(folder):
            if name.startswith("detail_") and name.endswith(".svg"):
                if name not in detail_names:
                    detail_names.append(name)
    detail = dict(match)
    detail["metrics"] = metrics
    detail["images"] = images
    detail["images_detail"] = detail_names
    return detail


def record_detail(record_id):
    items = _read_history()
    if not items:
        return None
    if not record_id:
        record_id = items[0]["id"]
    if not ID_RE.match(record_id):
        raise ValueError("记录编号不正确")
    match = None
    for item in items:
        if item.get("id") == record_id:
            match = item
            break
    if match is None:
        raise ValueError("没有这条记录")
    folder = os.path.join(HISTORY_DIR, match["id"])
    metrics_path = os.path.join(folder, "metrics.txt")
    metrics = ""
    if os.path.isfile(metrics_path):
        with open(metrics_path, "r", encoding="utf-8") as handle:
            metrics = handle.read()
    images = []
    for name in match.get("images") or []:
        images.append({
            "name": name,
            "url": "/history/{}/{}".format(match["id"], name),
        })
    detail_names = list(match.get("images_detail") or [])
    if os.path.isdir(folder):
        for name in sorted(os.listdir(folder)):
            if not name.endswith(".svg"):
                continue
            if plot_compare.is_gen_main_chart(name):
                continue
            if name not in detail_names and name not in [img["name"] for img in images]:
                detail_names.append(name)
    detail = dict(match)
    detail["metrics"] = metrics
    detail["images"] = images
    detail["images_detail"] = detail_names
    return detail


def _check_host(host):
    if not HOST_RE.match(host or ""):
        raise ValueError("IP 不正确: {}".format(host))
    return host


def _append(line):
    text = line.rstrip("\n")
    with _lock:
        _job["lines"].append(text)
        if len(_job["lines"]) > 2000:
            del _job["lines"][:-2000]
    print(text, flush=True)


def _run_job(name, args_list, afterwards=None):
    with _lock:
        if _job["running"]:
            raise RuntimeError("已有任务在跑: {}".format(_job["name"]))
        _job["running"] = True
        _job["name"] = name
        _job["lines"] = []
        _job["code"] = None
    command = [PYTHON, "-u"] + args_list

    def work():
        code = 1
        proc = None
        try:
            _append("$ " + " ".join(command))
            env = os.environ.copy()
            env["PYTHONIOENCODING"] = "utf-8"
            proc = subprocess.Popen(
                command,
                cwd=ROOT,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                env=env,
            )
            for raw in proc.stdout:
                _append(raw.decode("utf-8", "replace"))
            code = proc.wait()
            if code != 0 and name.startswith("生成"):
                _append("部分场景还没有两代录制，已写出现有的对比。")
            if afterwards is not None and code == 0:
                afterwards()
        except Exception:
            _append(traceback.format_exc())
            code = 1
            if proc is not None and proc.poll() is None:
                proc.kill()
                proc.wait()
        finally:
            _append("结束，退出码 {}".format(code))
            with _lock:
                _job["running"] = False
                _job["code"] = code

    threading.Thread(target=work, daemon=True).start()


def _captured_presets_catalog(trajectory_style="blend"):
    style = motion_common.normalize_trajectory_style(trajectory_style)
    dual = motion_common.list_captured_presets("dual", style)
    return {
        "right": motion_common.list_captured_presets("right", style),
        "left": motion_common.list_captured_presets("left", style),
        "dual": dual,
        "full": dual,
        "single": motion_common.list_captured_presets("right", style),
    }


def _start_capture(scope, host, presets):
    host = _check_host(host)
    arm_scope = motion_common.normalize_scope(scope)
    labels = {
        "full": "采集双臂+躯干",
        "right": "采集右臂",
        "left": "采集左臂",
        "dual": "采集双臂",
    }
    label = labels.get(arm_scope, "采集数据")
    if not presets:
        presets = ["std", "lg", "xl"]
    args = [
        os.path.join(ROOT, "capture_home.py"),
        "--scope", arm_scope,
        "--host", host,
        "--presets",
    ] + [motion_common.normalize_preset(p) for p in presets]
    label += " " + "/".join(motion_common.normalize_preset(p) for p in presets)
    _run_job(label, args)


def _start_run(
    mode, speed, speed15, speed2, arm, target, host15, host2, preset,
    trajectory_style="blend",
):
    host15 = _check_host(host15)
    host2 = _check_host(host2)
    s15 = int(speed15 if speed15 is not None else (speed if speed is not None else 50))
    s2 = int(speed2 if speed2 is not None else (speed if speed is not None else s15))
    spec = motion_common.build_runtime_spec(
        mode, s15, arm, motion_common.normalize_preset(preset or "std"),
        speed_2=s2, trajectory_style=trajectory_style or "blend")
    session_name = spec["session"]

    def afterwards():
        save_history(session_name, spec)

    if target == "1.5":
        label = session_name + " / 1.5"
        args = [
            os.path.join(ROOT, "run_motion.py"),
            "--session", session_name,
            "--host", host15,
            "--generation", "1.5",
        ]
    elif target == "2":
        label = session_name + " / 2"
        args = [
            os.path.join(ROOT, "run_motion.py"),
            "--session", session_name,
            "--host", host2,
            "--generation", "2",
        ]
    elif target == "both":
        label = session_name + " / 两台"
        args = [
            os.path.join(ROOT, "run_pair.py"),
            "--session", session_name,
            "--host-15", host15,
            "--host-2", host2,
            "--speed-15", str(s15),
            "--speed-2", str(s2),
        ]
    else:
        raise ValueError("启动目标不正确")
    _run_job(label, args, afterwards)


def _start_mode_compare(
    generation, speed15, speed2, arm, preset, trajectory_style, host15, host2,
    modes=None, plot_only=False,
):
    generation = motion_common.normalize_generation(generation)
    host15 = _check_host(host15)
    host2 = _check_host(host2)
    s15 = int(speed15 if speed15 is not None else 50)
    s2 = int(speed2 if speed2 is not None else s15)
    traj_key = motion_common.trajectory_key(
        arm, motion_common.normalize_preset(preset or "std"),
        trajectory_style or "blend", s15, s2)
    host = host15 if generation == "1.5" else host2
    mode_list = modes or list(motion_common.MOTION_MODES)
    if isinstance(mode_list, str):
        mode_list = [m.strip() for m in mode_list.split(",") if m.strip()]
    for mode in mode_list:
        if mode not in motion_common.MOTION_MODES:
            raise ValueError("模式只能是 nrt、rt、fc")

    def afterwards():
        saved = save_modecmp_history(traj_key, generation, mode_list)
        if saved is None:
            raise RuntimeError("没有可对比的录制，请查看上方日志")

    if plot_only:
        with _lock:
            if _job["running"]:
                raise RuntimeError("已有任务在跑: {}".format(_job["name"]))
        label = "同代模式出图 " + traj_key + " / " + generation

        def plot_work():
            with _lock:
                _job["running"] = True
                _job["name"] = label
                _job["lines"] = []
                _job["code"] = None
            code = 1
            try:
                _append("只根据 modecmp/ 已有 CSV 出图")
                code = plot_mode_compare.plot_bundle(traj_key, generation, mode_list)
                if code == 0:
                    afterwards()
            except Exception:
                _append(traceback.format_exc())
                code = 1
            finally:
                _append("结束，退出码 {}".format(code))
                with _lock:
                    _job["running"] = False
                    _job["code"] = code

        threading.Thread(target=plot_work, daemon=True).start()
        return

    label = "同代三模式 " + traj_key + " / " + generation
    args = [
        os.path.join(ROOT, "run_mode_compare.py"),
        "--trajectory-key", traj_key,
        "--host", host,
        "--generation", generation,
        "--modes", ",".join(mode_list),
    ]
    _run_job(label, args, afterwards)


def _spec_from_form(body):
    return motion_common.build_runtime_spec(
        body.get("mode") or "nrt",
        body.get("speed15") if body.get("speed15") is not None else 50,
        body.get("arm") or "right",
        motion_common.normalize_preset(body.get("trajectory") or "std"),
        speed_2=body.get("speed2") if body.get("speed2") is not None else 50,
        trajectory_style=body.get("trajectory_style") or body.get("trajectoryStyle") or "blend",
    )


def _trajectory_key_from_form(body):
    s15 = int(body.get("speed15") if body.get("speed15") is not None else 50)
    s2 = int(body.get("speed2") if body.get("speed2") is not None else s15)
    return motion_common.trajectory_key(
        body.get("arm") or "right",
        motion_common.normalize_preset(body.get("trajectory") or "std"),
        body.get("trajectory_style") or body.get("trajectoryStyle") or "blend",
        s15,
        s2,
    )


def archive_gen_history(body):
    """按当前表单会话从 runs/ 出图并写入 history/（不跑机）。"""
    with _lock:
        if _job["running"]:
            raise RuntimeError("有任务正在跑，请结束后再存档")
    spec = _spec_from_form(body)
    session_name = spec["session"]
    runs, _missing = plot_compare.load_runs(motion_common.runs_dir(session_name))
    if not runs:
        raise RuntimeError(
            "runs/{} 下还没有关节 CSV。请先跑 1.5 / 2 代或两台一起。".format(session_name))
    return save_history(session_name, spec)


def archive_modecmp_history(body):
    """按当前轨迹键从 modecmp/ 出图并写入 history_modecmp/（不跑机）。"""
    with _lock:
        if _job["running"]:
            raise RuntimeError("有任务正在跑，请结束后再存档")
    generation = motion_common.normalize_generation(body.get("generation") or "2")
    mode_list = body.get("modes") or list(motion_common.MOTION_MODES)
    if isinstance(mode_list, str):
        mode_list = [m.strip() for m in mode_list.split(",") if m.strip()]
    traj_key = _trajectory_key_from_form(body)
    record = save_modecmp_history(traj_key, generation, mode_list)
    if record is None:
        raise RuntimeError("没有可存档的同代对比数据，请先三连跑或确认 modecmp/ 下有 CSV")
    return record


def _estop_both(host15, host2):
    host15 = _check_host(host15)
    host2 = _check_host(host2)

    def work():
        try:
            _append("=== 双机软件急停 ===")
            motion_common.emergency_stop_both(host15, host2)
            _append("双机急停完成（2 代走 emergency_stop；1.5 可能为各臂 stop）")
        except Exception as exc:
            _append("急停失败: {}".format(exc))

    threading.Thread(target=work, daemon=True).start()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, code, body, content_type):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _json(self, payload, code=200):
        self._send(code, json.dumps(payload, ensure_ascii=False), "application/json; charset=utf-8")

    def _read_json(self):
        length = int(self.headers.get("Content-Length") or "0")
        raw = self.rfile.read(length) if length else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(PAGE_FILE, "rb") as handle:
                data = handle.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/state":
            with _lock:
                job = {
                    "running": _job["running"],
                    "name": _job["name"],
                    "lines": list(_job["lines"]),
                    "code": _job["code"],
                }
            history = [
                {"id": item.get("id"), "title": item.get("title"), "created": item.get("created")}
                for item in _read_history()
            ]
            modecmp_history = [
                {
                    "id": item.get("id"),
                    "title": item.get("title"),
                    "created": item.get("created"),
                    "generation": item.get("generation"),
                }
                for item in _read_modecmp_history()
            ]
            self._json({
                "api_version": API_VERSION,
                "job": job,
                "host15": HOST_15,
                "host2": HOST_2,
                "trajectory_catalog": motion_common.trajectory_catalog(),
                "trajectory_style_catalog": motion_common.trajectory_style_catalog(),
                "captured_presets_blend": _captured_presets_catalog("blend"),
                "captured_presets_joint": _captured_presets_catalog("joint"),
                "latest": record_detail(None) if history else None,
                "history": history,
                "modecmp_latest": record_modecmp_detail(None) if modecmp_history else None,
                "modecmp_history": modecmp_history,
            })
            return
        if path == "/api/waypoints":
            self._json({
                "api_version": API_VERSION,
                "trajectory_catalog": motion_common.trajectory_catalog(),
                "trajectory_style_catalog": motion_common.trajectory_style_catalog(),
                "captured_presets_blend": _captured_presets_catalog("blend"),
                "captured_presets_joint": _captured_presets_catalog("joint"),
            })
            return
        if path == "/api/record":
            record_id = ""
            if "?" in self.path:
                for part in self.path.split("?", 1)[1].split("&"):
                    if part.startswith("id="):
                        record_id = part[3:]
            try:
                self._json({"ok": True, "record": record_detail(record_id)})
            except Exception as exc:
                self._json({"ok": False, "error": str(exc)}, 400)
            return
        if path == "/api/modecmp_record":
            record_id = ""
            if "?" in self.path:
                for part in self.path.split("?", 1)[1].split("&"):
                    if part.startswith("id="):
                        record_id = part[3:]
            try:
                self._json({"ok": True, "record": record_modecmp_detail(record_id)})
            except Exception as exc:
                self._json({"ok": False, "error": str(exc)}, 400)
            return
        for prefix, root in (
            ("/history/", HISTORY_DIR),
            ("/modecmp_history/", MODECMP_HISTORY_DIR),
        ):
            if path.startswith(prefix):
                rel = path[len(prefix):]
                if not rel or ".." in rel.replace("\\", "/").split("/"):
                    self._send(404, "not found", "text/plain; charset=utf-8")
                    return
                file_path = os.path.join(root, rel.replace("/", os.sep))
                if not os.path.isfile(file_path):
                    self._send(404, "not found", "text/plain; charset=utf-8")
                    return
                content_type = "image/svg+xml" if file_path.endswith(".svg") else "text/plain; charset=utf-8"
                with open(file_path, "rb") as handle:
                    self._send(200, handle.read(), content_type)
                return
        self._send(404, "not found", "text/plain; charset=utf-8")

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._read_json()
            if path == "/api/capture":
                _start_capture(
                    body.get("scope"),
                    body.get("host") or HOST_15,
                    body.get("presets") or ["std"],
                )
            elif path == "/api/run":
                _start_run(
                    body.get("mode"),
                    body.get("speed"),
                    body.get("speed15"),
                    body.get("speed2"),
                    body.get("arm"),
                    body.get("target"),
                    body.get("host15") or HOST_15,
                    body.get("host2") or HOST_2,
                    body.get("trajectory"),
                    body.get("trajectory_style") or body.get("trajectoryStyle"),
                )
            elif path == "/api/estop":
                _estop_both(body.get("host15") or HOST_15, body.get("host2") or HOST_2)
            elif path == "/api/run_mode_compare":
                _start_mode_compare(
                    body.get("generation"),
                    body.get("speed15"),
                    body.get("speed2"),
                    body.get("arm"),
                    body.get("trajectory"),
                    body.get("trajectory_style") or body.get("trajectoryStyle"),
                    body.get("host15") or HOST_15,
                    body.get("host2") or HOST_2,
                    body.get("modes"),
                    bool(body.get("plot_only")),
                )
            elif path == "/api/save_archive_gen":
                record = archive_gen_history(body)
                detail = record_detail(record.get("id"))
                self._json({
                    "ok": True,
                    "record_id": record.get("id"),
                    "folder": "history/{}".format(record.get("id")),
                    "record": detail,
                })
                return
            elif path == "/api/save_archive_modecmp":
                record = archive_modecmp_history(body)
                detail = record_modecmp_detail(record.get("id"))
                self._json({
                    "ok": True,
                    "record_id": record.get("id"),
                    "folder": "history_modecmp/{}".format(record.get("id")),
                    "record": detail,
                })
                return
            else:
                self._json({"ok": False, "error": "没有这个操作"}, 404)
                return
            self._json({"ok": True})
        except Exception as exc:
            self._json({"ok": False, "error": str(exc)}, 400)


def main():
    class Server(ThreadingHTTPServer):
        allow_reuse_address = False

    server = Server(("127.0.0.1", PAGE_PORT), Handler)
    print("测试页 http://127.0.0.1:{}/".format(PAGE_PORT), flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
