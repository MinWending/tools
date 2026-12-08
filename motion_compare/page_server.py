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

PAGE_PORT = 8765
API_VERSION = 2
PYTHON = sys.executable
ROOT = motion_common.ROOT
PAGE_FILE = os.path.join(ROOT, "page", "index.html")
HISTORY_DIR = os.path.join(ROOT, "history")
HISTORY_INDEX = os.path.join(HISTORY_DIR, "index.json")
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
    def _chart_order(path):
        name = os.path.basename(path)
        if name.startswith("overview_scorecard"):
            return (0, name)
        if name.startswith("overview_duration"):
            return (1, name)
        if name.startswith("overview_progress"):
            return (2, name)
        if name.startswith("overview_delta"):
            return (3, name)
        if name.startswith("overview_"):
            return (4, name)
        return (5, name)

    charts.sort(key=_chart_order)
    record = {
        "id": folder_name,
        "session": session_name,
        "title": spec.get("title") or session_name,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "images": [os.path.basename(path) for path in charts],
    }
    items = _read_history()
    items.insert(0, record)
    _write_history(items)
    _append("对比已保存到 history/{}".format(folder_name))
    return record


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
    detail = dict(match)
    detail["metrics"] = metrics
    detail["images"] = images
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
        for prefix, root in (("/history/", HISTORY_DIR),):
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
