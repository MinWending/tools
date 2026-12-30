#!/usr/bin/env python3
"""从某台人形的左右臂标定参数生成整机 URDF。

输入是一台机器目录，或包含多台机器目录的上层目录。
数字编号 14–33 是 2 米带底盘人形，躯干加头共 6 轴；
数字编号 34 及以上是 1.8 米带底盘人形，躯干加头共 6 轴；
名称含「半身」的目录是半身人形，没有底盘，躯干加头共 4 轴。
2 米机和半身目录下有两条臂的 xlsx。型号里的 0.8L / 0.8R 区分左右。
1.8 米机优先读 iNex DH yaml。本机参数还没写进去时，也可以用旧的左右臂标定 xlsx，
或 xCalib 标定 PDF。ISO 测试报告不参与生成。
只把标定 DH 的 7 个臂关节写进 URDF，躯干、头、轮子、
相机、肩部安装和法兰沿用对应机型的标参节点。
2 米带底盘机型的标参节点来自 Rokae_Robot_2.1_AR5_v1.1，写在脚本末尾。
1.8 米带底盘机型按 CAD 规则写：保留关节轴和网格坐标系，只改臂关节 origin。
1.8 米标参来自同目录 wheeled18_template.urdf。
半身机型按现场 MeiKa 规则写：保留 CAD 关节轴和网格坐标系，只改臂关节 origin。
半身标参来自同目录 half_body_template.urdf。
2 米带底盘网格在 meshes，1.8 米网格在 wheeled18_meshes，半身网格在 half_meshes。
输出是 Mech-Viz 能加载的包，写在所选机器目录下。

双击上一层目录的「生成整机URDF.bat」会弹出窗口选择目录。
"""

from __future__ import annotations

import argparse
import ctypes
import io
import math
import os
import re
import shutil
import subprocess
import sys
import traceback
import zipfile
import zlib
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

NS = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
CELL_TAG = "{http://schemas.openxmlformats.org/spreadsheetml/2006/main}"
REL_NS = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}"

ARM_JOINTS = {
    "wheeled": {
        "left": ["left_joint_%d" % i for i in range(1, 8)],
        "right": ["right_joint_%d" % i for i in range(1, 8)],
    },
    "wheeled18": {
        "left": ["left_joint_%d" % i for i in range(1, 8)],
        "right": ["right_joint_%d" % i for i in range(1, 8)],
    },
    "half": {
        "left": ["AR5-5_08L-W4C5C11_joint_%d" % i for i in range(1, 8)],
        "right": ["AR5-5_08R-W4C5C11_joint_%d" % i for i in range(1, 8)],
    },
}
FLANGE_JOINTS = {
    "wheeled18": {"left": "left_flan_joint", "right": "right_flan_joint"},
    "half": {
        "left": "AR5-5_08L-W4C5C11_flan_joint",
        "right": "AR5-5_08R-W4C5C11_flan_joint",
    },
}
KIND_LABEL = {
    "wheeled": "2米带底盘人形",
    "wheeled18": "1.8米带底盘人形",
    "half": "半身人形",
}
WHEELED18_MIN_ID = 34
WHEELED18_URDF = Path(__file__).resolve().parent / "wheeled18_template.urdf"
WHEELED18_MESHES = Path(__file__).resolve().parent / "wheeled18_meshes"
HALF_NOMINAL_MDH = (
    {"a_im1": 0.0, "alpha_im1": 0.0, "d": 0.1745, "theta": 0.0},
    {"a_im1": 0.0, "alpha_im1": -math.pi / 2.0, "d": 0.0, "theta": 0.0},
    {"a_im1": 0.0, "alpha_im1": math.pi / 2.0, "d": 0.332, "theta": 0.0},
    {"a_im1": 0.0105, "alpha_im1": -math.pi / 2.0, "d": 0.0, "theta": 0.0},
    {"a_im1": -0.0105, "alpha_im1": math.pi / 2.0, "d": 0.278, "theta": 0.0},
    {"a_im1": 0.0, "alpha_im1": -math.pi / 2.0, "d": 0.0, "theta": -math.pi / 2.0},
    {"a_im1": 0.0, "alpha_im1": -math.pi / 2.0, "d": 0.0, "theta": math.pi / 2.0},
)
HALF_FLANGE_MDH = {
    "a_im1": 0.0,
    "alpha_im1": math.pi / 2.0,
    "d": 0.09,
    "theta": math.pi / 2.0,
}
LINK_CHILD_ORDER = ("inertial", "visual", "collision")
JOINT_CHILD_ORDER = ("origin", "parent", "child", "axis", "limit")
INERTIAL_CHILD_ORDER = ("origin", "mass", "inertia")
VISUAL_CHILD_ORDER = ("origin", "geometry", "material")
INERTIA_KEYS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
LIMIT_KEYS = ("lower", "upper", "effort", "velocity")
SIDE_LABEL = {"left": "左臂", "right": "右臂"}


class RobotDataError(Exception):
    """某台机器的输入对不上，不写出 URDF。"""


def format_float(value):
    value = float(value)
    if abs(value) < 1e-12:
        value = 0.0
    text = "%.10g" % value
    if "." not in text and "e" not in text.lower():
        text += ".0"
    return text


def format_vec3(values):
    return "%s %s %s" % (
        format_float(values[0]),
        format_float(values[1]),
        format_float(values[2]),
    )


def rpy_to_R(rpy):
    roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def R_to_rpy(rotation):
    rotation = np.asarray(rotation, dtype=float)
    sy = math.sqrt(rotation[0, 0] ** 2 + rotation[1, 0] ** 2)
    if sy > 1e-8:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        pitch = math.atan2(-rotation[2, 0], sy)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = math.atan2(-rotation[1, 2], rotation[1, 1])
        pitch = math.atan2(-rotation[2, 0], sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=float)


def T_from_xyz_rpy(xyz, rpy):
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rpy_to_R(rpy)
    transform[:3, 3] = np.asarray(xyz, dtype=float)
    return transform


def invert_T(transform):
    rotation = transform[:3, :3]
    translation = transform[:3, 3]
    inverse = np.eye(4, dtype=float)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -rotation.T @ translation
    return inverse


def parse_origin(element):
    xyz = np.zeros(3, dtype=float)
    rpy = np.zeros(3, dtype=float)
    if element is None:
        return xyz, rpy
    xyz_text = element.get("xyz")
    if xyz_text:
        parts = xyz_text.split()
        xyz = np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)
    rpy_text = element.get("rpy")
    if rpy_text:
        parts = rpy_text.split()
        rpy = np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)
    return xyz, rpy


def mdh_T(a_im1, alpha_im1, d_value, theta):
    """i-1 T i = Rx(alpha) Tx(a) Rz(theta) Tz(d)。"""
    ca, sa = math.cos(alpha_im1), math.sin(alpha_im1)
    ct, st = math.cos(theta), math.sin(theta)
    rx = np.eye(4, dtype=float)
    rx[:3, :3] = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]], dtype=float)
    tx = np.eye(4, dtype=float)
    tx[0, 3] = a_im1
    rz = np.eye(4, dtype=float)
    rz[:3, :3] = np.array([[ct, -st, 0], [st, ct, 0], [0, 0, 1]], dtype=float)
    tz = np.eye(4, dtype=float)
    tz[2, 3] = d_value
    return rx @ tx @ rz @ tz


def origin_from_row(row):
    transform = mdh_T(row["a_im1"], row["alpha_im1"], row["d"], row["theta"])
    return transform[:3, 3].copy(), R_to_rpy(transform[:3, :3])


def _column_index(ref):
    letters = ""
    for char in ref:
        if char.isalpha():
            letters += char
        else:
            break
    index = 0
    for char in letters:
        index = index * 26 + ord(char.upper()) - 64
    return index - 1


def _cell_text(cell, shared):
    cell_type = cell.attrib.get("t")
    value = cell.find(CELL_TAG + "v")
    inline = cell.find(CELL_TAG + "is")
    if cell_type == "s" and value is not None and value.text:
        return shared[int(value.text)]
    if cell_type == "inlineStr" and inline is not None:
        return "".join(node.text or "" for node in inline.iter(CELL_TAG + "t"))
    if value is not None and value.text:
        return value.text
    return ""


def read_xlsx_sheets(path):
    archive = zipfile.ZipFile(str(path))
    shared = []
    if "xl/sharedStrings.xml" in archive.namelist():
        root = ET.fromstring(archive.read("xl/sharedStrings.xml"))
        for item in root.findall("m:si", NS):
            shared.append("".join(node.text or "" for node in item.iter(CELL_TAG + "t")))
    workbook = ET.fromstring(archive.read("xl/workbook.xml"))
    relations = ET.fromstring(archive.read("xl/_rels/workbook.xml.rels"))
    targets = {}
    for rel in relations:
        targets[rel.attrib["Id"]] = rel.attrib["Target"]
    sheets = {}
    for sheet in workbook.findall("m:sheets/m:sheet", NS):
        target = targets[sheet.attrib[REL_NS + "id"]].lstrip("/")
        if not target.startswith("xl/"):
            target = "xl/" + target
        root = ET.fromstring(archive.read(target))
        rows = {}
        for cell in root.iter(CELL_TAG + "c"):
            ref = cell.attrib.get("r")
            if not ref:
                continue
            rows.setdefault(int(re.search(r"(\d+)$", ref).group(1)) - 1, {})[
                _column_index(ref)
            ] = _cell_text(cell, shared)
        sheets[sheet.attrib["name"]] = rows
    return sheets


def _row_values(rows, index):
    columns = rows.get(index, {})
    if not columns:
        return []
    width = max(columns) + 1
    return [columns.get(col, "") for col in range(width)]


def parse_arm_xlsx(path):
    sheets = read_xlsx_sheets(path)
    rows = sheets.get("标定汇总")
    if rows is None:
        raise RobotDataError("%s 没有「标定汇总」表" % path.name)
    model = ""
    header_index = None
    for index in sorted(rows):
        values = _row_values(rows, index)
        if not values:
            continue
        label = values[0].strip()
        if label.startswith("机器人型号") and len(values) > 1:
            model = values[1].strip()
        if label == "关节" and any("α" in cell or "alpha" in cell.lower() for cell in values):
            header_index = index
            header = values
    if not model:
        raise RobotDataError("%s 没有机器人型号" % path.name)
    if header_index is None:
        raise RobotDataError("%s 没有 DH 表头" % path.name)
    columns = {}
    for index, title in enumerate(header):
        title = title.strip()
        if title == "关节":
            columns["joint"] = index
        elif title.startswith("α") or title.lower().startswith("alpha"):
            columns["alpha"] = index
        elif title.startswith("a"):
            columns["a"] = index
        elif title.startswith("d"):
            columns["d"] = index
        elif title.startswith("θ") or title.lower().startswith("theta"):
            columns["theta"] = index
    missing = [name for name in ("joint", "alpha", "a", "d", "theta") if name not in columns]
    if missing:
        raise RobotDataError("%s 的 DH 表头缺 %s" % (path.name, ", ".join(missing)))
    found = {}
    for index in range(header_index + 1, header_index + 12):
        values = _row_values(rows, index)
        if len(values) <= columns["joint"]:
            continue
        match = re.match(r"joint\s*(\d+)", values[columns["joint"]].strip(), re.I)
        if not match:
            continue
        joint_index = int(match.group(1))
        found[joint_index] = {
            "a_im1": float(values[columns["a"]]) / 1000.0,
            "alpha_im1": math.radians(float(values[columns["alpha"]])),
            "d": float(values[columns["d"]]) / 1000.0,
            "theta": math.radians(float(values[columns["theta"]])),
        }
    if sorted(found) != list(range(1, 8)):
        raise RobotDataError("%s 的 DH 不是 Joint 1 到 Joint 7" % path.name)
    side = _side_from_model(model, path)
    return {
        "path": path,
        "model": model,
        "side": side,
        "serial": path.parent.name,
        "rows": [found[i] for i in range(1, 8)],
    }


def _pdf_objects(data):
    objects = {}
    for match in re.finditer(rb"(\d+) 0 obj\s*(.*?)\s*endobj", data, re.S):
        objects[int(match.group(1))] = match.group(2)
    return objects


def _pdf_length(header, objects):
    match = re.search(rb"/Length\s+(\d+)\s+0\s+R", header)
    if match:
        if not objects:
            return None
        try:
            return int(objects[int(match.group(1))].strip())
        except (KeyError, ValueError):
            return None
    match = re.search(rb"/Length\s+(\d+)", header)
    if match:
        return int(match.group(1))
    return None


def _pdf_stream(body, objects=None):
    marker = re.search(rb"stream\r\n|stream\n|stream\r", body)
    if marker is None:
        return None
    header = body[: marker.start()]
    raw = body[marker.end() :]
    length = _pdf_length(header, objects)
    if length is not None:
        raw = raw[:length]
    else:
        end = re.search(rb"\r\nendstream|\nendstream|\rendstream", raw)
        if end is None:
            return None
        raw = raw[: end.start()]
    if b"/FlateDecode" in header:
        return zlib.decompress(raw)
    return raw


def _pdf_tounicode(cmap):
    mapping = {}
    text = cmap.decode("latin1")
    for block in re.finditer(r"beginbfrange\s*(.*?)\s*endbfrange", text, re.S):
        for item in re.finditer(
            r"<([0-9A-Fa-f]+)>\s*<([0-9A-Fa-f]+)>\s*(\[[^\]]*\]|<[0-9A-Fa-f]+>)",
            block.group(1),
        ):
            start = int(item.group(1), 16)
            end = int(item.group(2), 16)
            dest = item.group(3)
            if dest.startswith("["):
                values = re.findall(r"<([0-9A-Fa-f]+)>", dest)
                for index, code in enumerate(range(start, end + 1)):
                    mapping[code] = "".join(
                        chr(int(values[index][offset : offset + 4], 16))
                        for offset in range(0, len(values[index]), 4)
                    )
            else:
                base = int(dest[1:-1], 16)
                for index, code in enumerate(range(start, end + 1)):
                    mapping[code] = chr(base + index)
    for block in re.finditer(r"beginbfchar\s*(.*?)\s*endbfchar", text, re.S):
        for src, dst in re.findall(r"<([0-9A-Fa-f]+)>\s*<([0-9A-Fa-f]+)>", block.group(1)):
            mapping[int(src, 16)] = "".join(
                chr(int(dst[offset : offset + 4], 16)) for offset in range(0, len(dst), 4)
            )
    return mapping


def _pdf_unescape(raw):
    out = bytearray()
    index = 0
    table = {110: 10, 114: 13, 116: 9, 98: 8, 102: 12, 40: 40, 41: 41, 92: 92}
    while index < len(raw):
        if raw[index] == 0x5C and index + 1 < len(raw):
            nxt = raw[index + 1]
            if nxt in table:
                out.append(table[nxt])
                index += 2
                continue
            if 48 <= nxt <= 55:
                octs = bytes([nxt])
                index += 2
                while index < len(raw) and len(octs) < 3 and 48 <= raw[index] <= 55:
                    octs += bytes([raw[index]])
                    index += 1
                out.append(int(octs, 8))
                continue
            out.append(nxt)
            index += 2
            continue
        out.append(raw[index])
        index += 1
    return bytes(out)


def _pdf_decode_string(raw, mapping):
    data = _pdf_unescape(raw)
    if len(data) % 2 == 0 and data and all(data[i] == 0 for i in range(0, len(data), 2)):
        codes = [(data[i] << 8) | data[i + 1] for i in range(0, len(data), 2)]
    else:
        codes = list(data)
    return "".join(mapping.get(code, "") for code in codes)


def read_calib_pdf_text(path):
    objects = _pdf_objects(path.read_bytes())
    fonts = {}
    for number, body in objects.items():
        match = re.search(rb"/ToUnicode\s+(\d+)\s+0\s+R", body)
        if match and b"/Type /Font" in body:
            fonts[number] = _pdf_tounicode(_pdf_stream(objects[int(match.group(1))], objects))
    pages = []
    for number, body in objects.items():
        if b"/Type /Page" in body and b"/Type /Pages" not in body:
            pages.append((number, body))
    pages.sort()
    lines = []
    token = re.compile(
        r"/(F\d+)\s+[\d.]+\s+Tf|\[(.*?)\]\s*TJ|\((?:\\.|[^\\)])*\)\s*Tj",
        re.S,
    )
    for _, body in pages:
        resources = int(re.search(rb"/Resources\s+(\d+)\s+0\s+R", body).group(1))
        contents = re.search(rb"/Contents\s+(\d+)\s+0\s+R", body)
        if contents is None:
            raise RobotDataError("%s 的页面内容读不出" % path.name)
        resource_body = objects[resources]
        font_ref = re.search(rb"/Font\s+(\d+)\s+0\s+R", resource_body)
        font_body = objects[int(font_ref.group(1))] if font_ref else resource_body
        font_map = {}
        for name, ref in re.findall(rb"/(F\d+)\s+(\d+)\s+0\s+R", font_body):
            font_map[name.decode("ascii")] = fonts.get(int(ref), {})
        stream = _pdf_stream(objects[int(contents.group(1))], objects).decode("latin1")
        current = {}
        for match in token.finditer(stream):
            if match.group(1):
                current = font_map.get(match.group(1), {})
            elif match.group(2) is not None:
                parts = re.findall(r"\((?:\\.|[^\\)])*\)", match.group(2))
                text = "".join(
                    _pdf_decode_string(part[1:-1].encode("latin1"), current) for part in parts
                )
                if text:
                    lines.append(text)
            else:
                literal = re.search(r"\((?:\\.|[^\\)])*\)", match.group(0)).group(0)
                text = _pdf_decode_string(literal[1:-1].encode("latin1"), current)
                if text:
                    lines.append(text)
    return lines


def parse_arm_pdf(path):
    try:
        lines = read_calib_pdf_text(path)
    except (OSError, zlib.error, ValueError, KeyError, AttributeError) as exc:
        raise RobotDataError("%s 读不出标定 PDF：%s" % (path.name, exc))
    text = "\n".join(lines)
    if "ISO" in text and "测试报告" in text and "J1" not in lines:
        raise RobotDataError("%s 是 ISO 测试报告，不是标定 DH" % path.name)
    model = ""
    serial = path.parent.name
    for line in lines:
        if "AR5" in line and ("0.8" in line or "08L" in line or "08R" in line):
            model = line.strip()
        if re.fullmatch(r"X[A-Z0-9]+", line.strip()):
            serial = line.strip()
    if not model:
        raise RobotDataError("%s 没有机器人型号" % path.name)
    found = {}
    index = 0
    while index < len(lines):
        match = re.fullmatch(r"J([1-7])", lines[index].strip())
        if match and index + 4 < len(lines):
            try:
                alpha = float(lines[index + 1])
                a_mm = float(lines[index + 2])
                d_mm = float(lines[index + 3])
                theta = float(lines[index + 4])
            except ValueError:
                index += 1
                continue
            found[int(match.group(1))] = _mdh_row(alpha, a_mm, d_mm, theta)
            index += 5
            continue
        index += 1
    if sorted(found) != list(range(1, 8)):
        raise RobotDataError("%s 的 DH 不是 J1 到 J7" % path.name)
    side = _side_from_model(model, path)
    return {
        "path": path,
        "model": model,
        "side": side,
        "serial": serial,
        "rows": [found[i] for i in range(1, 8)],
    }


def _mdh_row(alpha_deg, a_mm, d_mm, theta_deg):
    return {
        "a_im1": float(a_mm) / 1000.0,
        "alpha_im1": math.radians(float(alpha_deg)),
        "d": float(d_mm) / 1000.0,
        "theta": math.radians(float(theta_deg)),
    }


def _rows_from_mdh_list(values, path, side):
    if not isinstance(values, (list, tuple)):
        raise RobotDataError("%s 的 %s MDH 不是列表" % (path.name, SIDE_LABEL[side]))
    if len(values) not in (28, 32):
        raise RobotDataError(
            "%s 的 %s MDH 长度是 %d，需要 28 或 32" % (path.name, SIDE_LABEL[side], len(values))
        )
    rows = []
    for index in range(7):
        chunk = values[index * 4 : index * 4 + 4]
        rows.append(_mdh_row(chunk[0], chunk[1], chunk[2], chunk[3]))
    return rows


def parse_dh_yaml(path):
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise RobotDataError("%s 读不出 YAML：%s" % (path.name, exc))
    if not isinstance(data, dict):
        raise RobotDataError("%s 不是 DH YAML" % path.name)
    kinematics = data.get("kinematics")
    if not isinstance(kinematics, dict):
        raise RobotDataError("%s 没有 kinematics" % path.name)
    arms = {}
    for side, key in (("left", "left_arm"), ("right", "right_arm")):
        block = kinematics.get(key)
        if not isinstance(block, dict) or "mdh" not in block:
            raise RobotDataError("%s 没有 %s.mdh" % (path.name, key))
        arms[side] = {
            "path": path,
            "model": key,
            "side": side,
            "serial": path.stem,
            "rows": _rows_from_mdh_list(block["mdh"], path, side),
        }
    return arms


def _side_from_model(model, path):
    left = re.search(r"(?:0\.8|08)L", model) is not None
    right = re.search(r"(?:0\.8|08)R", model) is not None
    if left and not right:
        return "left"
    if right and not left:
        return "right"
    raise RobotDataError("%s 的型号 %s 分不出左右臂" % (path.name, model))


def list_arm_books(folder):
    books = list(folder.glob("*.xlsx"))
    for child in folder.iterdir():
        if child.is_dir():
            books.extend(child.glob("*.xlsx"))
    return books


def list_calib_pdfs(folder):
    paths = list(folder.glob("*.pdf"))
    for child in folder.iterdir():
        if child.is_dir():
            paths.extend(child.glob("*.pdf"))
    found = []
    for path in paths:
        if path.name.lower().endswith("_iso.pdf"):
            continue
        try:
            parse_arm_pdf(path)
        except RobotDataError:
            continue
        found.append(path)
    return found


def list_dh_yamls(folder):
    paths = list(folder.glob("*.yaml")) + list(folder.glob("*.yml"))
    for child in folder.iterdir():
        if child.is_dir():
            paths.extend(child.glob("*.yaml"))
            paths.extend(child.glob("*.yml"))
    found = []
    for path in paths:
        try:
            parse_dh_yaml(path)
        except RobotDataError:
            continue
        found.append(path)
    return found


def collect_robot_dirs(folder):
    if _contains_arm_input(folder):
        return [folder]
    children = []
    for child in sorted(folder.iterdir(), key=lambda item: item.name):
        if child.is_dir() and _contains_arm_input(child):
            children.append(child)
    if children:
        return children
    raise RobotDataError("%s 下没有带标定 xlsx、DH yaml 或标定 PDF 的机器目录" % folder)


def _contains_arm_xlsx(folder):
    if not folder.is_dir():
        return False
    for path in list_arm_books(folder):
        try:
            sheets = read_xlsx_sheets(path)
        except (zipfile.BadZipFile, KeyError, ET.ParseError):
            continue
        if "标定汇总" in sheets:
            return True
    return False


def _contains_arm_input(folder):
    return _contains_arm_xlsx(folder) or bool(list_dh_yamls(folder)) or bool(list_calib_pdfs(folder))


def _group_arms(arms):
    grouped = {"left": [], "right": []}
    for arm in arms:
        grouped[arm["side"]].append(arm)
    problems = []
    for side in ("left", "right"):
        if len(grouped[side]) != 1:
            detail = ", ".join(
                "%s %s (%s)" % (SIDE_LABEL[item["side"]], item["serial"], item["model"])
                for item in arms
            )
            problems.append(detail)
            break
    if problems:
        raise RobotDataError("需要一条左臂和一条右臂，实际是 %s" % problems[0])
    return {"left": grouped["left"][0], "right": grouped["right"][0]}


def load_arms(folder):
    yamls = list_dh_yamls(folder)
    if yamls:
        if len(yamls) != 1:
            names = ", ".join(path.name for path in yamls)
            raise RobotDataError("%s 下有多份 DH yaml：%s" % (folder.name, names))
        return parse_dh_yaml(yamls[0])
    books = list_arm_books(folder)
    if books:
        return _group_arms([parse_arm_xlsx(path) for path in books])
    pdfs = list_calib_pdfs(folder)
    if not pdfs:
        raise RobotDataError("%s 下没有 xlsx、DH yaml 或标定 PDF" % folder.name)
    return _group_arms([parse_arm_pdf(path) for path in pdfs])


def _set_attrib_order(element, keys):
    existing = [(key, element.attrib[key]) for key in keys if key in element.attrib]
    rest = [(key, value) for key, value in element.attrib.items() if key not in keys]
    element.attrib.clear()
    for key, value in existing + rest:
        element.set(key, value)


def _reorder_children(element, order):
    groups = {}
    for tag in order:
        groups[tag] = []
    rest = []
    for child in list(element):
        if child.tag in groups:
            groups[child.tag].append(child)
        else:
            rest.append(child)
    for child in list(element):
        element.remove(child)
    for tag in order:
        for child in groups[tag]:
            element.append(child)
    for child in rest:
        element.append(child)


def _canonicalize_origin(element):
    if element is not None and element.tag == "origin":
        _set_attrib_order(element, ("xyz", "rpy"))


def unify_node_format(root):
    for link in root.findall("link"):
        _reorder_children(link, LINK_CHILD_ORDER)
        for inertial in link.findall("inertial"):
            _reorder_children(inertial, INERTIAL_CHILD_ORDER)
            _canonicalize_origin(inertial.find("origin"))
            inertia = inertial.find("inertia")
            if inertia is not None:
                _set_attrib_order(inertia, INERTIA_KEYS)
        for tag in ("visual", "collision"):
            for block in link.findall(tag):
                _reorder_children(block, VISUAL_CHILD_ORDER)
                _canonicalize_origin(block.find("origin"))
    for joint in root.findall("joint"):
        _reorder_children(joint, JOINT_CHILD_ORDER)
        _canonicalize_origin(joint.find("origin"))
        limit = joint.find("limit")
        if limit is not None:
            _set_attrib_order(limit, LIMIT_KEYS)


def _set_origin(joint, xyz, rpy):
    origin = joint.find("origin")
    if origin is None:
        origin = ET.Element("origin")
        joint.insert(0, origin)
    origin.attrib.clear()
    origin.set("xyz", format_vec3(xyz))
    origin.set("rpy", format_vec3(rpy))


def _set_axis_z(joint):
    axis = joint.find("axis")
    if axis is None:
        axis = ET.Element("axis")
        joint.append(axis)
    axis.set("xyz", "0 0 1")


def build_link_world(root):
    children = {}
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        parent_name = parent.get("link")
        children.setdefault(parent_name, []).append(joint)
    world = {}

    def walk(link_name, transform):
        world[link_name] = transform
        for joint in children.get(link_name, []):
            xyz, rpy = parse_origin(joint.find("origin"))
            child_name = joint.find("child").get("link")
            walk(child_name, transform @ T_from_xyz_rpy(xyz, rpy))

    if root.find("link[@name='base_link']") is None:
        raise RobotDataError("模板缺少 base_link")
    walk("base_link", np.eye(4, dtype=float))
    return world


def _update_link_geometry(link, old_world, new_world):
    name = link.get("name")
    changed = invert_T(new_world[name]) @ old_world[name]
    for tag in ("visual", "collision"):
        for block in link.findall(tag):
            origin = block.find("origin")
            xyz, rpy = parse_origin(origin)
            updated = changed @ T_from_xyz_rpy(xyz, rpy)
            if origin is None:
                origin = ET.SubElement(block, "origin")
            origin.attrib.clear()
            origin.set("xyz", format_vec3(updated[:3, 3]))
            origin.set("rpy", format_vec3(R_to_rpy(updated[:3, :3])))
    inertial = link.find("inertial")
    if inertial is None:
        return
    origin = inertial.find("origin")
    inertia = inertial.find("inertia")
    if origin is None or inertia is None:
        return
    com, rpy = parse_origin(origin)
    if float(np.linalg.norm(rpy)) > 1e-8:
        raise RobotDataError("%s 的 inertial rpy 不是 0，不能随关节系一起改" % name)
    point = np.array([com[0], com[1], com[2], 1.0], dtype=float)
    moved = changed @ point
    matrix = np.array(
        [
            [
                float(inertia.get("ixx", "0")),
                float(inertia.get("ixy", "0")),
                float(inertia.get("ixz", "0")),
            ],
            [
                float(inertia.get("ixy", "0")),
                float(inertia.get("iyy", "0")),
                float(inertia.get("iyz", "0")),
            ],
            [
                float(inertia.get("ixz", "0")),
                float(inertia.get("iyz", "0")),
                float(inertia.get("izz", "0")),
            ],
        ],
        dtype=float,
    )
    rotation = changed[:3, :3]
    updated = rotation @ matrix @ rotation.T
    origin.attrib.clear()
    origin.set("xyz", format_vec3(moved[:3]))
    origin.set("rpy", "0 0 0")
    inertia.set("ixx", format_float(updated[0, 0]))
    inertia.set("ixy", format_float(updated[0, 1]))
    inertia.set("ixz", format_float(updated[0, 2]))
    inertia.set("iyy", format_float(updated[1, 1]))
    inertia.set("iyz", format_float(updated[1, 2]))
    inertia.set("izz", format_float(updated[2, 2]))


def _axis_rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-12:
        raise RobotDataError("关节轴长度是 0")
    axis = axis / norm
    x, y, z = axis
    cosine, sine = math.cos(angle), math.sin(angle)
    remain = 1.0 - cosine
    rotation = np.array(
        [
            [cosine + x * x * remain, x * y * remain - z * sine, x * z * remain + y * sine],
            [y * x * remain + z * sine, cosine + y * y * remain, y * z * remain - x * sine],
            [z * x * remain - y * sine, z * y * remain + x * sine, cosine + z * z * remain],
        ],
        dtype=float,
    )
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rotation
    return transform


def _joint_axis(joint):
    axis = joint.find("axis")
    if axis is None or not axis.get("xyz"):
        return np.array([0.0, 0.0, 1.0], dtype=float)
    parts = axis.get("xyz").split()
    return np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)


def _arm_joint_records(root, joint_names):
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    records = []
    for name in joint_names:
        joint = joints.get(name)
        if joint is None:
            raise RobotDataError("模板缺少 %s" % name)
        xyz, rpy = parse_origin(joint.find("origin"))
        records.append(
            {
                "name": name,
                "joint": joint,
                "axis": _joint_axis(joint),
                "T": T_from_xyz_rpy(xyz, rpy),
            }
        )
    return records


def _cad_frames(records, angles):
    transform = np.eye(4, dtype=float)
    frames = [transform.copy()]
    for record, angle in zip(records, angles):
        transform = transform @ record["T"] @ _axis_rotation(record["axis"], angle)
        frames.append(transform.copy())
    return frames


def _mdh_frames(rows, angles):
    transform = np.eye(4, dtype=float)
    frames = [transform.copy()]
    for row, angle in zip(rows, angles):
        transform = transform @ mdh_T(
            row["a_im1"], row["alpha_im1"], row["d"], row["theta"] + angle
        )
        frames.append(transform.copy())
    return frames


def _flange_transform(root, flange_name):
    joint = None
    for item in root.findall("joint"):
        if item.get("name") == flange_name:
            joint = item
            break
    if joint is None:
        raise RobotDataError("模板缺少 %s" % flange_name)
    xyz, rpy = parse_origin(joint.find("origin"))
    return T_from_xyz_rpy(xyz, rpy)


def _cad_frame_maps(template_root, joint_names):
    maps = {}
    zeros = [0.0] * 7
    nominal = _mdh_frames(HALF_NOMINAL_MDH, zeros)
    for side in ("left", "right"):
        records = _arm_joint_records(template_root, joint_names[side])
        cad = _cad_frames(records, zeros)
        maps[side] = [invert_T(nominal[index]) @ cad[index] for index in range(8)]
    return maps


def apply_cad_arm_dh(root, template_root, arms, joint_names):
    maps = _cad_frame_maps(template_root, joint_names)
    zeros = [0.0] * 7
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    for side in ("left", "right"):
        mdh = _mdh_frames(arms[side]["rows"], zeros)
        cad = [mdh[index] @ maps[side][index] for index in range(8)]
        for index, name in enumerate(joint_names[side]):
            origin = invert_T(cad[index]) @ cad[index + 1]
            _set_origin(joints[name], origin[:3, 3], R_to_rpy(origin[:3, :3]))


def apply_arm_dh(root, arms, joint_names):
    joints = {}
    for joint in root.findall("joint"):
        joints[joint.get("name")] = joint
    old_world = build_link_world(root)
    replaced = []
    for side in ("left", "right"):
        for joint_name, row in zip(joint_names[side], arms[side]["rows"]):
            joint = joints.get(joint_name)
            if joint is None:
                raise RobotDataError("模板缺少 %s" % joint_name)
            xyz, rpy = origin_from_row(row)
            _set_origin(joint, xyz, rpy)
            _set_axis_z(joint)
            replaced.append(joint_name)
    new_world = build_link_world(root)
    for link in root.findall("link"):
        name = link.get("name")
        if name not in old_world or name not in new_world:
            continue
        if np.max(np.abs(old_world[name] - new_world[name])) < 1e-12:
            continue
        _update_link_geometry(link, old_world, new_world)
    return replaced


def _escape(text):
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def _write_element(lines, element, indent):
    pad = "  " * indent
    attrs = "".join(' %s="%s"' % (key, _escape(value)) for key, value in element.attrib.items())
    children = list(element)
    text = (element.text or "").strip()
    if not children and not text:
        lines.append("%s<%s%s />" % (pad, element.tag, attrs))
        return
    if not children:
        lines.append("%s<%s%s>%s</%s>" % (pad, element.tag, attrs, _escape(text), element.tag))
        return
    lines.append("%s<%s%s>" % (pad, element.tag, attrs))
    if text:
        lines.append("%s  %s" % (pad, _escape(text)))
    for child in children:
        _write_element(lines, child, indent + 1)
    lines.append("%s</%s>" % (pad, element.tag))


def render_urdf(root):
    lines = ['<?xml version="1.0" encoding="utf-8"?>']
    _write_element(lines, root, 0)
    return "\n".join(lines) + "\n"


def _snapshot(root):
    data = {"joints": {}, "meshes": [], "masses": []}
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        limit = joint.find("limit")
        axis = joint.find("axis")
        data["joints"][joint.get("name")] = {
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "child": joint.find("child").get("link"),
            "xyz": None if origin is None else origin.get("xyz"),
            "rpy": None if origin is None else origin.get("rpy"),
            "axis": None if axis is None else axis.get("xyz"),
            "limit": None if limit is None else dict(limit.attrib),
        }
    for mesh in root.iter("mesh"):
        data["meshes"].append((mesh.get("filename"), mesh.get("scale")))
    for mass in root.iter("mass"):
        data["masses"].append(mass.get("value"))
    return data


def _transforms_close(left, right):
    return np.max(np.abs(left - right)) < 1e-8


def _flange_pose_error(left, right):
    translation = np.linalg.norm(left[:3, 3] - right[:3, 3])
    rotation = left[:3, :3].T @ right[:3, :3]
    cosine = max(-1.0, min(1.0, (np.trace(rotation) - 1.0) / 2.0))
    sine = 0.5 * np.linalg.norm(
        (
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        )
    )
    return translation, math.atan2(sine, cosine)


def verify_cad_output(template_root, output_root, arms, robot_name, joint_names, flange_names):
    if output_root.get("name") != robot_name:
        raise RobotDataError("robot name 写成了 %s" % output_root.get("name"))
    before = _snapshot(template_root)
    after = _snapshot(output_root)
    if before["masses"] != after["masses"]:
        raise RobotDataError("质量被改动")
    replaced = set(joint_names["left"] + joint_names["right"])
    for name, old in before["joints"].items():
        new = after["joints"].get(name)
        if new is None:
            raise RobotDataError("输出缺少关节 %s" % name)
        if (old["type"], old["parent"], old["child"], old["limit"], old["axis"]) != (
            new["type"],
            new["parent"],
            new["child"],
            new["limit"],
            new["axis"],
        ):
            raise RobotDataError("%s 的连接、轴向或限位被改动" % name)
        if name not in replaced:
            if (old["xyz"], old["rpy"]) != (new["xyz"], new["rpy"]):
                raise RobotDataError("%s 的 origin 应保持模板原文" % name)
    samples = (
        [0.0] * 7,
        [0.2, -0.3, 0.4, -0.5, 0.6, -0.2, 0.1],
        [-0.7, 0.5, -0.2, 0.8, -0.4, 0.3, -0.6],
    )
    flange_mdh = mdh_T(
        HALF_FLANGE_MDH["a_im1"],
        HALF_FLANGE_MDH["alpha_im1"],
        HALF_FLANGE_MDH["d"],
        HALF_FLANGE_MDH["theta"],
    )
    for side in ("left", "right"):
        records = _arm_joint_records(output_root, joint_names[side])
        flange = _flange_transform(output_root, flange_names[side])
        for angles in samples:
            cad = _cad_frames(records, angles)[-1] @ flange
            mdh = _mdh_frames(arms[side]["rows"], angles)[-1] @ flange_mdh
            translation, rotation = _flange_pose_error(cad, mdh)
            if translation > 1e-8 or rotation > 1e-8:
                raise RobotDataError("%s 的法兰位姿和 DH 不一致" % SIDE_LABEL[side])


def verify_output(template_root, output_root, arms, robot_name, joint_names):
    if output_root.get("name") != robot_name:
        raise RobotDataError("robot name 写成了 %s" % output_root.get("name"))
    before = _snapshot(template_root)
    after = _snapshot(output_root)
    if before["meshes"] != after["meshes"]:
        raise RobotDataError("网格路径被改动")
    if before["masses"] != after["masses"]:
        raise RobotDataError("质量被改动")
    replaced = set(joint_names["left"] + joint_names["right"])
    for name, old in before["joints"].items():
        new = after["joints"].get(name)
        if new is None:
            raise RobotDataError("输出缺少关节 %s" % name)
        if (old["type"], old["parent"], old["child"], old["limit"]) != (
            new["type"],
            new["parent"],
            new["child"],
            new["limit"],
        ):
            raise RobotDataError("%s 的连接或限位被改动" % name)
        if name not in replaced:
            if (old["xyz"], old["rpy"], old["axis"]) != (new["xyz"], new["rpy"], new["axis"]):
                raise RobotDataError("%s 的 origin 应保持模板原文" % name)
            continue
        if new["axis"] != "0 0 1":
            raise RobotDataError("%s 的轴不是 0 0 1" % name)
    for side in ("left", "right"):
        composed = np.eye(4, dtype=float)
        mdh = np.eye(4, dtype=float)
        for joint_name, row in zip(joint_names[side], arms[side]["rows"]):
            joint = None
            for item in output_root.findall("joint"):
                if item.get("name") == joint_name:
                    joint = item
                    break
            xyz, rpy = parse_origin(joint.find("origin"))
            from_urdf = T_from_xyz_rpy(xyz, rpy)
            from_mdh = mdh_T(row["a_im1"], row["alpha_im1"], row["d"], row["theta"])
            if not _transforms_close(from_urdf, from_mdh):
                raise RobotDataError("%s 的 origin 和 DH 不一致" % joint_name)
            composed = composed @ from_urdf
            mdh = mdh @ from_mdh
        if not _transforms_close(composed, mdh):
            raise RobotDataError("%s 7 个关节串起来和 MDH 不一致" % SIDE_LABEL[side])
    for link in output_root.findall("link"):
        tags = [child.tag for child in list(link)]
        expected = [tag for tag in LINK_CHILD_ORDER if tag in tags]
        if tags[: len(expected)] != expected:
            raise RobotDataError("%s 的子节点顺序不是 inertial、visual、collision" % link.get("name"))
    for joint in output_root.findall("joint"):
        tags = [child.tag for child in list(joint)]
        expected = [tag for tag in JOINT_CHILD_ORDER if tag in tags]
        if tags[: len(expected)] != expected:
            raise RobotDataError("%s 的子节点顺序不统一" % joint.get("name"))


def robot_kind(folder):
    name = folder.name.strip()
    if re.fullmatch(r"\d+", name):
        if int(name) >= WHEELED18_MIN_ID:
            return "wheeled18"
        return "wheeled"
    if "半身" in name:
        return "half"
    raise RobotDataError(
        "%s 的目录名分不出机型：数字编号是带底盘人形，名称含「半身」的是半身人形" % name
    )


def robot_package_name(folder, kind):
    if kind == "half":
        return "MeiKa1.1.2_%s" % folder.name
    if kind == "wheeled18":
        return "Rokae_Robot_2.1.1_AR5_%s" % folder.name
    return "Rokae_Robot_2.1_AR5_%s" % folder.name


def parse_template(template_path, kind):
    if template_path is not None:
        return ET.parse(str(template_path))
    if kind == "half":
        path = Path(__file__).resolve().parent / "half_body_template.urdf"
        if not path.is_file():
            raise RobotDataError("找不到半身标参模板 %s" % path)
        return ET.parse(str(path))
    if kind == "wheeled18":
        if not WHEELED18_URDF.is_file():
            raise RobotDataError("找不到 1.8 米标参模板 %s" % WHEELED18_URDF)
        return ET.parse(str(WHEELED18_URDF))
    return ET.parse(io.BytesIO(TEMPLATE_URDF.strip().encode("utf-8")))


def pick_folder(initial_dir):
    """弹出系统目录窗口。取消时返回 None。"""
    output = Path(os.environ.get("TEMP", ".")) / "gen_machine_urdf_pick.txt"
    try:
        output.unlink()
    except OSError:
        pass
    command = r"""
Add-Type -AssemblyName System.Drawing
Add-Type -AssemblyName System.Windows.Forms
$owner = New-Object System.Windows.Forms.Form
$owner.TopMost = $true
$owner.ShowInTaskbar = $false
$owner.StartPosition = [System.Windows.Forms.FormStartPosition]::Manual
$owner.Location = New-Object System.Drawing.Point(-32000, -32000)
$owner.Size = New-Object System.Drawing.Size(1, 1)
$null = $owner.Show()
$dialog = New-Object System.Windows.Forms.FolderBrowserDialog
$dialog.Description = "选择一台机器的目录，或包含多台机器的上层目录。14-33 是 2 米带底盘人形，34 及以上是 1.8 米带底盘人形，名称含半身的是半身人形"
$dialog.ShowNewFolderButton = $false
if ($env:URDF_PICK_INITIAL -and (Test-Path -LiteralPath $env:URDF_PICK_INITIAL)) {
  $dialog.SelectedPath = $env:URDF_PICK_INITIAL
}
$result = $dialog.ShowDialog($owner)
$owner.Dispose()
if ($result -ne [System.Windows.Forms.DialogResult]::OK) { exit 2 }
$utf8 = New-Object System.Text.UTF8Encoding $false
[System.IO.File]::WriteAllText($env:URDF_PICK_OUT, $dialog.SelectedPath, $utf8)
exit 0
"""
    env = os.environ.copy()
    env["URDF_PICK_INITIAL"] = str(initial_dir)
    env["URDF_PICK_OUT"] = str(output)
    completed = subprocess.run(
        ["powershell.exe", "-NoProfile", "-STA", "-Command", command],
        env=env,
        capture_output=True,
    )
    if completed.returncode != 0 or not output.is_file():
        return None
    chosen = output.read_text(encoding="utf-8-sig").strip()
    try:
        output.unlink()
    except OSError:
        pass
    if not chosen:
        return None
    return Path(chosen)


def alert(text, error):
    flags = 0x00050000 | (0x10 if error else 0x40)
    ctypes.windll.user32.MessageBoxW(None, text, "生成整机 URDF", flags)


def mesh_source_dir(kind):
    script_dir = Path(__file__).resolve().parent
    if kind == "half":
        library = script_dir / "half_meshes"
    elif kind == "wheeled18":
        library = WHEELED18_MESHES
    else:
        library = script_dir / "meshes"
    if (library / "base_link.STL").is_file():
        return library
    raise RobotDataError("找不到网格库 %s，里面需要有 base_link.STL" % library)


def retarget_mesh_paths(root, package_name):
    prefix = "package://%s/meshes/" % package_name
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename") or ""
        marker = "/meshes/"
        if marker not in filename:
            continue
        mesh.set("filename", prefix + filename.split(marker, 1)[1])


def copy_meshes(mesh_dir, kind):
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for item in mesh_source_dir(kind).iterdir():
        if not item.is_file():
            continue
        target = mesh_dir / item.name
        if target.is_file() and target.stat().st_size == item.stat().st_size:
            continue
        shutil.copy2(str(item), str(target))


def generate_robot(folder, template_path):
    kind = robot_kind(folder)
    joint_names = ARM_JOINTS[kind]
    arms = load_arms(folder)
    template_tree = parse_template(template_path, kind)
    output_tree = parse_template(template_path, kind)
    root = output_tree.getroot()
    robot_name = robot_package_name(folder, kind)
    root.set("name", robot_name)
    if kind in ("half", "wheeled18"):
        apply_cad_arm_dh(root, template_tree.getroot(), arms, joint_names)
        verify_cad_output(
            template_tree.getroot(),
            root,
            arms,
            robot_name,
            joint_names,
            FLANGE_JOINTS[kind],
        )
    else:
        apply_arm_dh(root, arms, joint_names)
        unify_node_format(root)
        verify_output(template_tree.getroot(), root, arms, robot_name, joint_names)
    retarget_mesh_paths(root, robot_name)
    package_dir = folder / robot_name
    copy_meshes(package_dir / "meshes", kind)
    destination = package_dir / "urdf" / ("%s.urdf" % robot_name)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8", newline="\n") as handle:
        handle.write(render_urdf(root))
    stale = folder / ("%s.urdf" % folder.name)
    if stale.is_file():
        stale.unlink()
    return destination, arms


def generate_all(folder, template):
    notes = []
    errors = []
    robots = collect_robot_dirs(folder)
    for robot_dir in robots:
        try:
            destination, arms = generate_robot(robot_dir, template)
        except RobotDataError as exc:
            errors.append("%s: %s" % (robot_dir.name, exc))
            continue
        notes.append(
            "%s %s -> %s  %s %s  %s %s"
            % (
                KIND_LABEL[robot_kind(robot_dir)],
                robot_dir.name,
                destination,
                SIDE_LABEL["left"],
                arms["left"]["serial"],
                SIDE_LABEL["right"],
                arms["right"]["serial"],
            )
        )
    return notes, errors


def main(argv=None):
    parser = argparse.ArgumentParser(description="用左右臂标定参数生成整机 URDF")
    parser.add_argument(
        "folder",
        nargs="?",
        type=Path,
        help="一台机器的目录，或包含 14、38、半身2号 这类目录的上层目录",
    )
    parser.add_argument(
        "--pick-folder",
        action="store_true",
        help="弹出窗口选择目录",
    )
    parser.add_argument(
        "--template",
        type=Path,
        default=None,
        help="另指定整机 URDF；默认使用脚本内记录的标参节点",
    )
    args = parser.parse_args(argv)
    try:
        return _run(args)
    except Exception:
        if args.pick_folder:
            alert(traceback.format_exc(), error=True)
            return 1
        raise


def _run(args):
    if args.pick_folder:
        folder = pick_folder(Path(__file__).resolve().parent.parent)
        if folder is None:
            return 0
    elif args.folder is None:
        print("请传入目录，或双击「生成整机URDF.bat」选择目录。", file=sys.stderr)
        return 2
    else:
        folder = args.folder
    folder = folder.resolve()
    template = None
    if not folder.is_dir():
        message = "目录不存在: %s" % folder
        print(message, file=sys.stderr)
        if args.pick_folder:
            alert(message, error=True)
        return 1
    if args.template is not None:
        template = args.template.resolve()
        if not template.is_file():
            message = "模板不存在: %s" % template
            print(message, file=sys.stderr)
            if args.pick_folder:
                alert(message, error=True)
            return 1
    try:
        notes, errors = generate_all(folder, template)
    except RobotDataError as exc:
        print(str(exc), file=sys.stderr)
        if args.pick_folder:
            alert(str(exc), error=True)
        return 1
    for line in notes:
        print(line)
    for line in errors:
        print(line, file=sys.stderr)
    if args.pick_folder:
        text = "\n".join(notes + errors) or "没有生成文件"
        alert(text, error=bool(errors))
    if errors:
        return 1
    return 0


TEMPLATE_URDF = r"""
<?xml version="1.0" encoding="utf-8"?>
<robot name="Rokae_Robot_2.1_AR5_v1.1">
  <link name="base_link">
    <inertial>
      <origin xyz="-0.062542 -0.020096 -0.085486" rpy="0 0 0" />
      <mass value="83.6" />
      <inertia ixx="1.0333" ixy="0.0094127" ixz="-0.016613" iyy="0.96438" iyz="0.00013001" izz="1.8726" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/base_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/base_link.STL" />
      </geometry>
    </collision>
  </link>
  <link name="body_link_1">
    <inertial>
      <origin xyz="-0.0029481 0.0088579 0.19638" rpy="0 0 0" />
      <mass value="5.9893" />
      <inertia ixx="0.07318" ixy="3.5806E-06" ixz="0.0022345" iyy="0.082692" iyz="-5.6153E-05" izz="0.015388" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_1.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_1.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="body_joint_1" type="revolute">
    <origin xyz="0 0 0" rpy="0 0 0" />
    <parent link="base_link" />
    <child link="body_link_1" />
    <axis xyz="0 1 0" />
    <limit lower="-1.2217" upper="0.0873" effort="281" velocity="0.5236" />
  </joint>
  <link name="body_link_2">
    <inertial>
      <origin xyz="4.4623E-07 -0.005157 0.15316" rpy="0 0 0" />
      <mass value="12.921" />
      <inertia ixx="0.20489" ixy="3.5678E-05" ixz="0.0010863" iyy="0.21762" iyz="0.00039069" izz="0.032122" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_2.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_2.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="body_joint_2" type="revolute">
    <origin xyz="0 0 0.35" rpy="0 0 0" />
    <parent link="body_link_1" />
    <child link="body_link_2" />
    <axis xyz="0 1 0" />
    <limit lower="-1.5708" upper="2.4435" effort="281" velocity="0.5236" />
  </joint>
  <link name="body_link_3">
    <inertial>
      <origin xyz="-0.00011603 -0.0060745 0.089021" rpy="0 0 0" />
      <mass value="15.046" />
      <inertia ixx="0.048185" ixy="0.00017048" ixz="-2.7368E-05" iyy="0.052785" iyz="-6.6485E-05" izz="0.04767" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_3.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_3.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="body_joint_3" type="revolute">
    <origin xyz="0 0 0.48" rpy="0 0 0" />
    <parent link="body_link_2" />
    <child link="body_link_3" />
    <axis xyz="0 1 0" />
    <limit lower="-1.5708" upper="1.5708" effort="281" velocity="0.5236" />
  </joint>
  <link name="body_link_4">
    <inertial>
      <origin xyz="-0.0048531 0.00064495 0.11985" rpy="0 0 0" />
      <mass value="7.3291" />
      <inertia ixx="0.090119" ixy="1.5373E-05" ixz="0.00026557" iyy="0.079492" iyz="1.4974E-05" izz="0.043903" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_4.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/body_link_4.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="body_joint_4" type="revolute">
    <origin xyz="0 0 0.2705" rpy="0 0 0" />
    <parent link="body_link_3" />
    <child link="body_link_4" />
    <axis xyz="0 0 1" />
    <limit lower="-3.1416" upper="1.5708" effort="281" velocity="0.5236" />
  </joint>
  <link name="head_link_1">
    <inertial>
      <origin xyz="0.018697 0.0028471 0.14136" rpy="0 0 0" />
      <mass value="0.61661" />
      <inertia ixx="0.0010627" ixy="4.282E-06" ixz="0.00024141" iyy="0.001245" iyz="-1.4367E-06" izz="0.00099829" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/head_link_1.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/head_link_1.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="head_joint_1" type="revolute">
    <origin xyz="-0.00252238448590017 0 0.229803285362652" rpy="0 0 0" />
    <parent link="body_link_4" />
    <child link="head_link_1" />
    <axis xyz="0 0 1" />
    <limit lower="-1.5708" upper="1.5708" effort="8.9" velocity="0.5236" />
  </joint>
  <link name="head_link_2">
    <inertial>
      <origin xyz="0.018491 -0.031392 0.03449" rpy="0 0 0" />
      <mass value="0.72296" />
      <inertia ixx="0.002745" ixy="1.712E-06" ixz="0.00070123" iyy="0.0026279" iyz="1.0898E-06" izz="0.0022976" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/head_link_2.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/head_link_2.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="head_joint_2" type="revolute">
    <origin xyz="0.025 0.0331 0.2071" rpy="0 0 0" />
    <parent link="head_link_1" />
    <child link="head_link_2" />
    <axis xyz="0 1 0" />
    <limit lower="-0.5236" upper="0.6981" effort="8.9" velocity="0.5236" />
  </joint>
  <link name="HeadRGBD_link">
    <inertial>
      <origin xyz="-0.0233900141285374 0.00213983845322284 0.000260516215706996" rpy="0 0 0" />
      <mass value="0.024189602455003" />
      <inertia ixx="2.78677770052274E-05" ixy="6.42620467090694E-07" ixz="1.5175122870824E-08" iyy="2.95623918414136E-06" iyz="2.69041647612079E-08" izz="2.71053251140366E-05" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/HeadRGBD_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/HeadRGBD_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="HeadRGBD_joint" type="fixed">
    <origin xyz="0.086335 -0.033474 0.054805" rpy="0 0.35779 0" />
    <parent link="head_link_2" />
    <child link="HeadRGBD_link" />
    <axis xyz="0 0 0" />
  </joint>
  <link name="RGB1_link">
    <inertial>
      <origin xyz="-0.0236454417078984 -2.5730067542834E-06 0.000124020223352561" rpy="0 0 0" />
      <mass value="0.0446856753002165" />
      <inertia ixx="3.69621623326889E-06" ixy="-1.5315212022345E-09" ixz="9.93920876236928E-08" iyy="6.37300184592305E-06" iyz="1.52595506398376E-08" izz="6.35278526353905E-06" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB1_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB1_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="RGB1_joint" type="fixed">
    <origin xyz="0.102124216724257 -0.0336083217083023 -0.0435939008017718" rpy="0 0 0" />
    <parent link="head_link_2" />
    <child link="RGB1_link" />
    <axis xyz="0 0 0" />
  </joint>
  <link name="RGB2_link">
    <inertial>
      <origin xyz="-0.0236454396243847 -2.95400024549058E-06 0.000124014772851622" rpy="0 0 0" />
      <mass value="0.0446856332754002" />
      <inertia ixx="3.69621047012963E-06" ixy="-1.839360115435E-09" ixz="9.93865226592657E-08" iyy="6.37290446270986E-06" iyz="1.53205993124987E-08" izz="6.35287665312876E-06" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB2_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB2_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="RGB2_joint" type="fixed">
    <origin xyz="-0.0648469218039654 0.0376618884099945 0.0296798422814248" rpy="0 0 2.18932207562711" />
    <parent link="head_link_2" />
    <child link="RGB2_link" />
    <axis xyz="0 0 0" />
  </joint>
  <link name="RGB3_link">
    <inertial>
      <origin xyz="-0.02364544113924 -2.18188498279925E-06 0.000124027434194707" rpy="0 0 0" />
      <mass value="0.0446856371513266" />
      <inertia ixx="3.69621012208073E-06" ixy="-1.22218017622941E-09" ixz="9.93972460919438E-08" iyy="6.37309530825887E-06" iyz="1.51951091735438E-08" izz="6.35268722576402E-06" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB3_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/RGB3_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="RGB3_joint" type="fixed">
    <origin xyz="-0.0648474332123124 -0.104878167871931 0.0296798442308868" rpy="0 0 -2.18932207562833" />
    <parent link="head_link_2" />
    <child link="RGB3_link" />
    <axis xyz="0 0 0" />
  </joint>
  <link name="ChestRGBD_link">
    <inertial>
      <origin xyz="-0.0233900157565549 0.00213985995001073 0.00026052251354125" rpy="0 0 0" />
      <mass value="0.0241895980984355" />
      <inertia ixx="2.78677895277896E-05" ixy="6.4262324359771E-07" ixz="1.51752948769404E-08" iyy="2.95623874710424E-06" iyz="2.69044085097687E-08" izz="2.71053375548949E-05" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/ChestRGBD_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/ChestRGBD_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="ChestRGBD_joint" type="fixed">
    <origin xyz="0.13804 0 0.0091651" rpy="0 0.34907 0" />
    <parent link="body_link_4" />
    <child link="ChestRGBD_link" />
    <axis xyz="0 0 0" />
  </joint>
  <link name="Wheel1_link">
    <inertial>
      <origin xyz="-2.77067280229915E-09 -0.0408624749868499 -8.89298606976396E-10" rpy="0 0 0" />
      <mass value="3.25250981316147" />
      <inertia ixx="0.00551977962314625" ixy="-2.42305622530634E-10" ixz="1.20750838945057E-07" iyy="0.00738466268442587" iyz="-2.12243935261137E-10" izz="0.00551972067686582" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel1_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel1_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="Wheel1_joint" type="fixed">
    <origin xyz="0.18979 -0.172 -0.243" rpy="0 0 0" />
    <parent link="base_link" />
    <child link="Wheel1_link" />
    <axis xyz="0 1 0" />
  </joint>
  <link name="Wheel2_link">
    <inertial>
      <origin xyz="-1.79114134635228E-09 0.0408624750349133 -2.29029327447616E-09" rpy="0 0 0" />
      <mass value="3.25250980921071" />
      <inertia ixx="0.00551980930616696" ixy="-2.06660839218534E-08" ixz="9.53338040960542E-08" iyy="0.0073846859202394" iyz="-4.44313780512955E-09" izz="0.00551968976279389" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel2_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel2_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="Wheel2_joint" type="fixed">
    <origin xyz="0.18979 0.172 -0.243" rpy="0 0 0" />
    <parent link="base_link" />
    <child link="Wheel2_link" />
    <axis xyz="0 1 0" />
  </joint>
  <link name="Wheel3_link">
    <inertial>
      <origin xyz="-2.43411951705852E-09 -0.0408624749868499 1.59453412973409E-09" rpy="0 0 0" />
      <mass value="3.25250981316147" />
      <inertia ixx="0.00551985515541376" ixy="2.09923316773696E-08" ixz="-3.88000348363184E-08" iyy="0.00738468592057006" iyz="2.4799602620943E-09" izz="0.00551964391388367" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel3_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel3_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="Wheel3_joint" type="fixed">
    <origin xyz="-0.31979 -0.172 -0.243" rpy="0 0 0" />
    <parent link="base_link" />
    <child link="Wheel3_link" />
    <axis xyz="0 1 0" />
  </joint>
  <link name="Wheel4_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <mass value="0" />
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0" />
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel4_link.STL" />
      </geometry>
      <material name="">
        <color rgba="1 1 1 1" />
      </material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0" />
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/Wheel4_link.STL" />
      </geometry>
    </collision>
  </link>
  <joint name="Wheel4_joint" type="fixed">
    <origin xyz="-0.319792266019537 0.172000000000004 -0.243000000000001" rpy="0 0 0" />
    <parent link="base_link" />
    <child link="Wheel4_link" />
    <axis xyz="0 1 0" />
  </joint>
  <joint name="left_fixed" type="fixed">
    <parent link="body_link_4" />
    <child link="left_base" />
    <origin xyz="-0.00109234234471721 0.0767398991492738 0.169871451048887" rpy="-1.4835273401367 0.00759597571992165 -0.0866018880051087" />
  </joint>
  <link name="left_base">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_base.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0 0 0" xyz="0.0 0.0 0.0" />
      <material name="white" />
    </visual>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_base.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0 0 0" xyz="0.0 0.0 0.0" />
    </collision>
  </link>
  <joint name="left_joint_1" type="revolute">
    <parent link="left_base" />
    <child link="left_link_1" />
    <limit effort="113" lower="-3.1067" upper="3.1067" velocity="3.0543261909900763" />
    <axis xyz="0 0 1" />
    <origin rpy="0.0 -0.0 0.001454993731" xyz="0.0 0.0 0.1745" />
  </joint>
  <link name="left_link_1">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_1.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0 -0.0 -0.001454993731" xyz="0.0 0.0 -0.1745" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="2.166" />
      <inertia ixx="0.003322489421" ixy="-7.180651672e-07" ixz="-5.016206911e-07" iyy="0.002609040579" iyz="-1.485928587e-05" izz="0.00317691" />
      <origin rpy="0 0 0" xyz="-0.0001817183759 0.001568266059 -0.001696" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_1.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0 -0.0 -0.001454993731" xyz="0.0 0.0 -0.1745" />
    </collision>
  </link>
  <joint name="left_joint_2" type="revolute">
    <parent link="left_link_1" />
    <child link="left_link_2" />
    <limit effort="113" lower="-2.0944" upper="2.0944" velocity="3.0543261909900763" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.57184623 -9.115849659e-05 9.57075973e-08" xyz="4.8869e-05 -5.53399695e-06 5.810161092e-09" />
  </joint>
  <link name="left_link_2">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_2.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.571846231 0.001454992929 9.26861502e-05" xyz="-4.88689998e-05 -4.454829172e-09 5.534e-06" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.903" />
      <inertia ixx="0.007798034412" ixy="3.40851597e-06" ixz="9.110343732e-07" iyy="0.003054039814" iyz="0.0004889477782" izz="0.006749215774" />
      <origin rpy="0 0 0" xyz="-5.353148829e-05 -0.1066908311 0.001688542744" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_2.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.571846231 0.001454992929 9.26861502e-05" xyz="-4.88689998e-05 -4.454829172e-09 5.534e-06" />
    </collision>
  </link>
  <joint name="left_joint_3" type="revolute">
    <parent link="left_link_2" />
    <child link="left_link_3" />
    <limit effort="70" lower="-3.1067" upper="3.1067" velocity="4.71238898038469" />
    <axis xyz="0 0 1" />
    <origin rpy="1.571642794 0.0003089406202 2.61508183e-07" xyz="2.3833e-05 -0.3315292612 -0.0002806287237" />
  </joint>
  <link name="left_link_3">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_3.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0002033031822 9.145441571e-05 -0.001146130139" xyz="-4.241822054e-05 -6.201984762e-05 0.0004706115494" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.845" />
      <inertia ixx="0.006412933575" ixy="8.44766627e-06" ixz="0.0003472922816" iyy="0.005915939262" iyz="-2.289845055e-05" izz="0.002765757163" />
      <origin rpy="0 0 0" xyz="0.008181237131 -0.001340255756 -0.02014139914" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_3.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0002033031822 9.145441571e-05 -0.001146130139" xyz="-4.241822054e-05 -6.201984762e-05 0.0004706115494" />
    </collision>
  </link>
  <joint name="left_joint_4" type="revolute">
    <parent link="left_link_3" />
    <child link="left_link_4" />
    <limit effort="70" lower="-1.0472" upper="2.5307" velocity="5.235987755982989" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.569292848 0.0001697679845 2.552427905e-07" xyz="0.010347862 -0.0003642925883 -5.477066608e-07" />
  </joint>
  <link name="left_link_4">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_4.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569496255 0.001146266338 -8.003698639e-05" xyz="0.0001096330868 -0.0004697807052 0.0002909449828" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.037" />
      <inertia ixx="0.002946353023" ixy="0.0001216243711" ixz="-2.493077697e-05" iyy="0.001409019485" iyz="-0.0002190815688" izz="0.002445097492" />
      <origin rpy="0 0 0" xyz="-0.009141451947 -0.08451379328 -0.001761197436" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_4.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569496255 0.001146266338 -8.003698639e-05" xyz="0.0001096330868 -0.0004697807052 0.0002909449828" />
    </collision>
  </link>
  <joint name="left_joint_5" type="revolute">
    <parent link="left_link_4" />
    <child link="left_link_5" />
    <limit effort="19" lower="-3.1067" upper="3.1067" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="1.569725026 4.031708259e-06 -4.31917292e-09" xyz="-0.010481303 -0.2772517159 0.0002970200289" />
  </joint>
  <link name="left_link_5">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_5.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.0002286799157 -7.880889234e-05 -0.001142319717" xyz="6.910556259e-05 0.0003660766633 0.001217381501" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.279" />
      <inertia ixx="0.002413409595" ixy="-3.855498528e-05" ixz="-4.521057636e-05" iyy="0.002002577817" iyz="6.618365654e-05" izz="0.001586892588" />
      <origin rpy="0 0 0" xyz="-0.0006792529267 0.001070090784 -0.08554684088" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_5.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.0002286799157 -7.880889234e-05 -0.001142319717" xyz="6.910556259e-05 0.0003660766633 0.001217381501" />
    </collision>
  </link>
  <joint name="left_joint_6" type="revolute">
    <parent link="left_link_5" />
    <child link="left_link_6" />
    <limit effort="19" lower="-1.0472" upper="1.0472" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="0.8062010077 -1.568636792 -2.376998499" xyz="-0.000268327 6.670192547e-05 9.971457456e-08" />
  </joint>
  <link name="left_link_6">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_6.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569072629 0.001142201008 1.572274267" xyz="0.001216305531 0.0003393285334 0.0003011941494" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="0.906" />
      <inertia ixx="0.000758968194" ixy="1.254828325e-06" ixz="-4.508770739e-07" iyy="0.0006142915611" iyz="-7.263661859e-07" izz="0.0007478102449" />
      <origin rpy="0 0 0" xyz="0.001279415714 -0.004764293636 0.0005581199324" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_6.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569072629 0.001142201008 1.572274267" xyz="0.001216305531 0.0003393285334 0.0003011941494" />
    </collision>
  </link>
  <joint name="left_joint_7" type="revolute">
    <parent link="left_link_6" />
    <child link="left_link_7" />
    <limit effort="19" lower="-1.5708" upper="1.5708" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.570796327 1.568388121 2.542649563e-14" xyz="0.0 0.0 0.0" />
  </joint>
  <link name="left_link_7">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_7.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.6562307936 -1.568928459 0.9152491974" xyz="-0.0002982641648 -0.001217027341 0.0003393285331" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="0.33" />
      <inertia ixx="0.0006865148262" ixy="-8.291297801e-07" ixz="-2.919572419e-06" iyy="0.0004393145798" iyz="-3.855936207e-05" izz="0.000460740594" />
      <origin rpy="0 0 0" xyz="0.0001028655622 -0.05513901858 -0.001143289329" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/left_link_7.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.6562307936 -1.568928459 0.9152491974" xyz="-0.0002982641648 -0.001217027341 0.0003393285331" />
    </collision>
  </link>
  <link name="left_flan_link">
    <inertial>
      <origin rpy="0 0 0" xyz="0 0 0" />
      <mass value="0" />
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0" />
    </inertial>
  </link>
  <joint name="left_flan_joint" type="fixed">
    <parent link="left_link_7" />
    <child link="left_flan_link" />
    <origin rpy="1.570796327 -1.570796327 0.0" xyz="0.0 -0.09 5.510910596e-18" />
  </joint>
  <joint name="right_fixed" type="fixed">
    <parent link="body_link_4" />
    <child link="right_base" />
    <origin xyz="-0.00109234234471728 -0.0767398991492542 0.169871451048887" rpy="1.48352734013671 0.00759597571992152 0.0866018880051084" />
  </joint>
  <link name="right_base">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_base.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0 0 0" xyz="0.0 0.0 0.0" />
      <material name="white" />
    </visual>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_base.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0 0 0" xyz="0.0 0.0 0.0" />
    </collision>
  </link>
  <joint name="right_joint_1" type="revolute">
    <parent link="right_base" />
    <child link="right_link_1" />
    <limit effort="113" lower="-3.1067" upper="3.1067" velocity="3.0543261909900763" />
    <axis xyz="0 0 1" />
    <origin rpy="0.0 -0.0 -0.00236499095" xyz="0.0 0.0 0.1745" />
  </joint>
  <link name="right_link_1">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_1.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0 -0.0 0.00236499095" xyz="0.0 0.0 -0.1745" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="2.166" />
      <inertia ixx="0.003293734681" ixy="1.958893697e-06" ixz="4.44618426e-07" iyy="0.002588075319" iyz="1.496109336e-05" izz="0.00314817" />
      <origin rpy="0 0 0" xyz="0.0001896486575 -0.001542555797 -0.001716" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_1.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.0 -0.0 0.00236499095" xyz="0.0 0.0 -0.1745" />
    </collision>
  </link>
  <joint name="right_joint_2" type="revolute">
    <parent link="right_link_1" />
    <child link="right_link_2" />
    <limit effort="113" lower="-2.0944" upper="2.0944" velocity="3.0543261909900763" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.571143218 0.006434190807 -2.231949949e-06" xyz="3.28e-05 0.0001249199925 -4.3332772e-08" />
  </joint>
  <link name="right_link_2">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_2.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.571143212 -0.002364990809 -0.006435011573" xyz="-3.279932106e-05 2.110399945e-07 -0.00012492" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.903" />
      <inertia ixx="0.007798041952" ixy="-3.161085295e-05" ixz="1.78306976e-06" iyy="0.00305573281" iyz="-0.0004941466845" izz="0.006748105238" />
      <origin rpy="0 0 0" xyz="-0.0006980161623 -0.1066880882 -0.00195688407" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_2.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.571143212 -0.002364990809 -0.006435011573" xyz="-3.279932106e-05 2.110399945e-07 -0.00012492" />
    </collision>
  </link>
  <joint name="right_joint_3" type="revolute">
    <parent link="right_link_2" />
    <child link="right_link_3" />
    <limit effort="70" lower="-3.1067" upper="3.1067" velocity="4.71238898038469" />
    <axis xyz="0 0 1" />
    <origin rpy="1.572066814 0.003803313717 4.832050486e-06" xyz="-0.000140601 -0.3319171021 -0.0004216934444" />
  </joint>
  <link name="right_link_3">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_3.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.0009388346878 -0.006431983654 0.006176530259" xyz="-0.002029011336 0.0001739884035 7.556391607e-05" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.845" />
      <inertia ixx="0.006351698632" ixy="1.929617212e-05" ixz="0.0003227037938" iyy="0.005816393116" iyz="4.59939184e-05" izz="0.002695068252" />
      <origin rpy="0 0 0" xyz="0.007115416792 0.001111769767 -0.0198028309" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_3.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.0009388346878 -0.006431983654 0.006176530259" xyz="-0.002029011336 0.0001739884035 7.556391607e-05" />
    </collision>
  </link>
  <joint name="right_joint_4" type="revolute">
    <parent link="right_link_3" />
    <child link="right_link_4" />
    <limit effort="70" lower="-1.0472" upper="2.5307" velocity="5.235987755982989" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.570612297 -0.005227749713 -9.620585708e-07" xyz="0.010423868 0.000119362998 2.196607631e-08" />
  </joint>
  <link name="right_link_4">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_4.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569713193 -0.006177586067 -0.001203219813" xyz="-0.001952522265 -0.0001532646689 0.0001195035475" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.037" />
      <inertia ixx="0.002946055613" ixy="0.0001153094457" ixz="2.804803772e-05" iyy="0.001409538322" iyz="0.0002219251501" izz="0.002444396065" />
      <origin rpy="0 0 0" xyz="-0.01133941814 -0.08418163238 0.002322209676" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_4.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569713193 -0.006177586067 -0.001203219813" xyz="-0.001952522265 -0.0001532646689 0.0001195035475" />
    </collision>
  </link>
  <joint name="right_joint_5" type="revolute">
    <parent link="right_link_4" />
    <child link="right_link_5" />
    <limit effort="19" lower="-3.1067" upper="3.1067" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="1.571516116 -0.01180695735 -8.498322592e-06" xyz="-0.010373761 -0.2777071731 -0.0001998766834" />
  </joint>
  <link name="right_link_5">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_5.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.001810292869 -0.00119875032 -0.005628505498" xyz="-0.002408176221 0.0005844063486 0.0004326914449" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="1.279" />
      <inertia ixx="0.002410066676" ixy="3.920763448e-05" ixz="-4.256270594e-05" iyy="0.002000459289" iyz="-6.537892115e-05" izz="0.001582794035" />
      <origin rpy="0 0 0" xyz="-0.003085603584 -0.0003728084687 -0.08630057887" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_5.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="-0.001810292869 -0.00119875032 -0.005628505498" xyz="-0.002408176221 0.0005844063486 0.0004326914449" />
    </collision>
  </link>
  <joint name="right_joint_6" type="revolute">
    <parent link="right_link_5" />
    <child link="right_link_6" />
    <limit effort="19" lower="-1.0472" upper="1.0472" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="1.598908228 -1.559298267 3.11348261" xyz="-3.566e-06 -0.0001303909932 4.214010396e-08" />
  </joint>
  <link name="right_link_6">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_6.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569302474 0.005628888924 1.581092894" xyz="0.000460488521 -0.00239947619 0.0007146574805" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="0.906" />
      <inertia ixx="0.0007605659898" ixy="5.261613207e-07" ixz="-4.651283211e-07" iyy="0.0006148799935" iyz="1.671190709e-06" izz="0.0007494140166" />
      <origin rpy="0 0 0" xyz="0.0004579680217 -0.007460097931 0.0004930559581" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_6.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="1.569302474 0.005628888924 1.581092894" xyz="0.000460488521 -0.00239947619 0.0007146574805" />
    </collision>
  </link>
  <joint name="right_joint_7" type="revolute">
    <parent link="right_link_6" />
    <child link="right_link_7" />
    <limit effort="19" lower="-1.5708" upper="1.5708" velocity="4.1887902047863905" />
    <axis xyz="0 0 1" />
    <origin rpy="-1.570796327 1.569852034 6.484462529e-14" xyz="0.0 0.0 0.0" />
  </joint>
  <link name="right_link_7">
    <visual>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_7.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.4987768885 -1.559061653 1.071440899" xyz="-0.000714222326 -0.000461163161 -0.00239947619" />
      <material name="white" />
    </visual>
    <inertial>
      <mass value="0.33" />
      <inertia ixx="0.0006870070675" ixy="3.889458033e-06" ixz="1.323186829e-06" iyy="0.000438789826" iyz="-4.044353422e-05" izz="0.0004610131065" />
      <origin rpy="0 0 0" xyz="-0.001423735806 -0.05445444775 -0.003059321199" />
    </inertial>
    <collision>
      <geometry>
        <mesh filename="package://Rokae_Robot_2.1_AR5_v1.1/meshes/right_link_7.stl" scale="0.001 0.001 0.001" />
      </geometry>
      <origin rpy="0.4987768885 -1.559061653 1.071440899" xyz="-0.000714222326 -0.000461163161 -0.00239947619" />
    </collision>
  </link>
  <link name="right_flan_link">
    <inertial>
      <origin rpy="0 0 0" xyz="0 0 0" />
      <mass value="0" />
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0" />
    </inertial>
  </link>
  <joint name="right_flan_joint" type="fixed">
    <parent link="right_link_7" />
    <child link="right_flan_link" />
    <origin rpy="1.570796327 -1.570796327 0.0" xyz="0.0 -0.09 5.510910596e-18" />
  </joint>
</robot>
"""


if __name__ == "__main__":
    sys.exit(main())
