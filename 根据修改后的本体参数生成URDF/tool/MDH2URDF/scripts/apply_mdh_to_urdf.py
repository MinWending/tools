#!/usr/bin/env python3
"""
Apply Modified DH (Craig) parameters to a URDF:
  i-1 T i = Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i)

At URDF joint angle q=0, theta_i in the file is the constant offset inside Rz.
Each revolute joint uses axis xyz="0 0 1" (MDH: joint axis is z_i).

Visual/collision origins are adjusted so mesh poses in world frame at q=0 match
the previous URDF (plan goal B). Inertial tensors and COM are expressed in the
new link frames.

Requires: numpy, json (stdlib)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

# -----------------------------------------------------------------------------
# URDF RPY: roll, pitch, yaw about fixed X, Y, Z (same order as common ROS use)
# R = Rz(yaw) @ Ry(pitch) @ Rx(roll)


def rpy_to_R(rpy: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return Rz @ Ry @ Rx


def R_to_rpy(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> roll, pitch, yaw (URDF convention)."""
    R = np.asarray(R, dtype=float)
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-8:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=float)


def T_from_xyz_rpy(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = rpy_to_R(rpy)
    T[:3, 3] = xyz
    return T


def parse_origin(elem: Optional[ET.Element]) -> Tuple[np.ndarray, np.ndarray]:
    if elem is None:
        return np.zeros(3), np.zeros(3)
    xyz = np.zeros(3)
    rpy = np.zeros(3)
    xs = elem.get("xyz")
    if xs:
        parts = xs.split()
        xyz = np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)
    rs = elem.get("rpy")
    if rs:
        parts = rs.split()
        rpy = np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)
    return xyz, rpy


def format_float(x: float) -> str:
    s = f"{x:.10g}"
    if "." not in s and "e" not in s.lower():
        s += ".0"
    return s


def format_vec3(v: np.ndarray) -> str:
    return f"{format_float(v[0])} {format_float(v[1])} {format_float(v[2])}"


def list_urdf_paths(urdf_dir: Path, include_generated: bool = True) -> List[Path]:
    """
    Return sorted paths to `*.urdf` under `urdf_dir` (non-recursive).
    When `include_generated` is False, skip files produced by this script
    (matching `*_mdh.urdf` or `*_mdh_v*.urdf`).
    """
    if not urdf_dir.is_dir():
        return []
    paths = sorted(urdf_dir.glob("*.urdf"))
    if include_generated:
        return paths
    return [p for p in paths if not _is_generated_output(p)]


def _is_generated_output(p: Path) -> bool:
    stem = p.stem
    if stem.endswith("_mdh"):
        return True
    # e.g. RobotName_mdh_v2
    if "_mdh_v" in stem and stem.split("_mdh_v", 1)[0]:
        return True
    return False


def resolve_default_urdf_path(urdf_dir: Path) -> Path:
    """
    Pick the default input URDF from `urdf_dir`.
    Script-generated outputs (`*_mdh*.urdf`) are ignored so repeated runs do not
    collide with their own output. Requires exactly one candidate among the rest.
    """
    paths = list_urdf_paths(urdf_dir, include_generated=False)
    if not paths:
        raise SystemExit(f"No input .urdf files in {urdf_dir} (generated _mdh outputs are ignored)")
    if len(paths) > 1:
        raise SystemExit(
            f"Multiple .urdf files in {urdf_dir}; pass --in PATH. "
            f"Found: {', '.join(p.name for p in paths)}"
        )
    return paths[0]


def parse_robot_name(root: ET.Element) -> Optional[str]:
    """Read `name` from the URDF root element `<robot name="...">` (informational only)."""
    if root.tag != "robot":
        return None
    return root.get("name") or None


def count_revolute_joints(root: ET.Element) -> int:
    """Number of revolute joints declared in the URDF."""
    return sum(1 for j in root.findall("joint") if j.get("type") == "revolute")


def load_mdh_and_tcp(cfg: dict, n_joints: int) -> Tuple[List[dict], Optional[dict]]:
    """
    Load MDH rows and optional tcp_mdh directly from the config (no robot-name lookup).

    Expected config shape:
      { "MDH": [ ... rows ... ], "tcp_mdh": { ... } }   # optional tcp_mdh

    `n_joints` is the revolute joint count from the URDF. If the MDH array has
    n_joints+1 rows, the last row is treated as the fixed TCP row.
    """
    rows_all = cfg.get("MDH") or cfg.get("joints")
    if rows_all is None:
        raise SystemExit(
            'Config must contain key "MDH" (preferred) or "joints" (legacy).'
        )
    tcp_row = cfg.get("tcp_mdh")
    if tcp_row is None and len(rows_all) == n_joints + 1:
        rows = rows_all[:n_joints]
        tcp_row = rows_all[n_joints]
    else:
        rows = rows_all
    if len(rows) != n_joints:
        raise SystemExit(
            f"Expected {n_joints} MDH joint rows (URDF has {n_joints} revolute joints), "
            f"got {len(rows)}. Provide {n_joints} joint rows, or {n_joints + 1} rows to "
            f"include the TCP row as the last entry."
        )
    return rows, tcp_row


# -----------------------------------------------------------------------------
# MDH


def mdh_T(a_im1: float, alpha_im1: float, d: float, theta: float) -> np.ndarray:
    """One MDH row: i-1 T i = Rx(alpha) Tx(a) Rz(theta) Tz(d)."""
    ca, sa = math.cos(alpha_im1), math.sin(alpha_im1)
    ct, st = math.cos(theta), math.sin(theta)
    Rxa = np.eye(4, dtype=float)
    Rxa[:3, :3] = np.array(
        [[1, 0, 0], [0, ca, -sa], [0, sa, ca]], dtype=float
    )
    Ta = np.eye(4, dtype=float)
    Ta[0, 3] = a_im1
    Rzt = np.eye(4, dtype=float)
    Rzt[:3, :3] = np.array(
        [[ct, -st, 0], [st, ct, 0], [0, 0, 1]], dtype=float
    )
    Tzd = np.eye(4, dtype=float)
    Tzd[2, 3] = d
    return Rxa @ Ta @ Rzt @ Tzd


def joint_origin_from_mdh_row(row: dict) -> Tuple[np.ndarray, np.ndarray]:
    T = mdh_T(
        float(row["a_im1"]),
        float(row["alpha_im1"]),
        float(row["d"]),
        float(row["theta"]),
    )
    xyz = T[:3, 3].copy()
    rpy = R_to_rpy(T[:3, :3])
    return xyz, rpy


# -----------------------------------------------------------------------------
# URDF kinematics (q=0)


def joint_transform_at_zero(origin_el: Optional[ET.Element], joint_type: str) -> np.ndarray:
    xyz, rpy = parse_origin(origin_el)
    return T_from_xyz_rpy(xyz, rpy)


def axis_to_vec(axis_el: Optional[ET.Element]) -> np.ndarray:
    if axis_el is None:
        return np.array([0.0, 0.0, 1.0])
    p = axis_el.get("xyz", "0 0 1").split()
    v = np.array([float(p[0]), float(p[1]), float(p[2])], dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        return np.array([0.0, 0.0, 1.0])
    return v / n


def rot_about_axis(axis_unit: np.ndarray, q: float) -> np.ndarray:
    """Rodrigues rotation matrix R such that v' = R @ v, rotation angle q about axis through origin."""
    k = axis_unit / (np.linalg.norm(axis_unit) + 1e-15)
    x, y, z = k
    c, s = math.cos(q), math.sin(q)
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
    R = np.eye(3) + s * K + (1 - c) * (K @ K)
    return R


def build_link_world_transforms(
    root: ET.Element,
    joint_q: Optional[List[float]] = None,
) -> Tuple[Dict[str, np.ndarray], List[str]]:
    """
    Returns world_T_link for every link name, and ordered list of revolute joint names (DFS from world).
    joint_q: optional list of angles (rad) for revolute joints in chain order.
    """
    joints = root.findall("joint")
    by_parent: Dict[str, List[ET.Element]] = {}
    for j in joints:
        p = j.find("parent")
        c = j.find("child")
        if p is None or c is None:
            continue
        pn = p.get("link")
        if pn not in by_parent:
            by_parent[pn] = []
        by_parent[pn].append(j)
    for pn in by_parent:
        by_parent[pn].sort(key=lambda x: x.get("name") or "")

    world_T: Dict[str, np.ndarray] = {}
    revolute_names: List[str] = []
    qi = [0]

    def walk(link_name: str, T_accum: np.ndarray) -> None:
        world_T[link_name] = T_accum.copy()
        for j in by_parent.get(link_name, []):
            ctype = j.get("type", "fixed")
            origin_el = j.find("origin")
            T0 = joint_transform_at_zero(origin_el, ctype)
            cname = j.find("child").get("link")
            if ctype == "revolute":
                axis_el = j.find("axis")
                ax = axis_to_vec(axis_el)
                q = 0.0
                if joint_q is not None and qi[0] < len(joint_q):
                    q = joint_q[qi[0]]
                    qi[0] += 1
                Rq = rot_about_axis(ax, q)
                Tq = np.eye(4)
                Tq[:3, :3] = Rq
                T_child = T_accum @ T0 @ Tq
                revolute_names.append(j.get("name", ""))
            else:
                T_child = T_accum @ T0
            walk(cname, T_child)

    walk("world", np.eye(4))
    return world_T, revolute_names


def _urdf_joint_maps(root: ET.Element) -> Tuple[Dict[str, ET.Element], Dict[str, ET.Element]]:
    joints_by_name: Dict[str, ET.Element] = {}
    joints_by_child: Dict[str, ET.Element] = {}
    for j in root.findall("joint"):
        name = j.get("name") or ""
        if name:
            joints_by_name[name] = j
        child = j.find("child")
        child_link = child.get("link") if child is not None else None
        if child_link:
            joints_by_child[child_link] = j
    return joints_by_name, joints_by_child


def _find_tcp_joint(root: ET.Element) -> Optional[ET.Element]:
    """
    Find the fixed joint that connects the last wrist link to the TCP/tool link.
    Preference order:
      1) fixed joint whose parent is the last revolute child link (serial chain tip)
      2) fixed joint whose name/parent/child contains 'tcp' or 'tool' (case-insensitive)
      3) fixed joint whose child link is a leaf link (no outgoing joints)
    """
    joints = root.findall("joint")
    _, joints_by_child = _urdf_joint_maps(root)

    # Strong preference: the fixed joint attached to the end of the revolute chain.
    try:
        n = count_revolute_joints(root)
        rev_chain = _infer_revolute_chain(root, n)
        tip_link = rev_chain[-1].find("child").get("link")
        tip_fixed = _find_fixed_child_joint_of_parent(root, tip_link)
        if tip_fixed is not None:
            return tip_fixed
    except SystemExit:
        pass

    # Links that appear as a parent of some joint (i.e., have outgoing joints)
    parent_links = set()
    for j in joints:
        parent = j.find("parent")
        pl = parent.get("link") if parent is not None else None
        if pl:
            parent_links.add(pl)

    def score(j: ET.Element) -> int:
        if j.get("type") != "fixed":
            return -10**9
        name = (j.get("name") or "").lower()
        parent = j.find("parent")
        child = j.find("child")
        pl = (parent.get("link") if parent is not None else "").lower()
        cl = (child.get("link") if child is not None else "").lower()
        s = 0
        if any(k in name for k in ("tcp", "tool")):
            s += 100
        if any(k in pl for k in ("tcp", "tool")):
            s += 50
        if any(k in cl for k in ("tcp", "tool")):
            s += 50
        if child is not None:
            child_link = child.get("link")
            if child_link and child_link not in parent_links:
                s += 10
        return s

    best: Optional[ET.Element] = None
    best_score = -10**9
    for j in joints:
        sc = score(j)
        if sc > best_score:
            best_score = sc
            best = j

    # Require some evidence this is a TCP/tool joint. A fixed joint with score 0
    # is typically the world->base attachment and must not be treated as TCP.
    if best is None or best_score < 10:
        return None
    return best


def _find_revolute_chain_to_parent(
    root: ET.Element, tip_parent_link: str, expected_len: int
) -> List[ET.Element]:
    """
    Return revolute joints in base->tip order by walking from tip_parent_link
    upward via child->joint mapping.
    """
    _, joints_by_child = _urdf_joint_maps(root)
    chain_rev: List[ET.Element] = []
    cur_link = tip_parent_link
    while True:
        j = joints_by_child.get(cur_link)
        if j is None:
            break
        if j.get("type") == "revolute":
            chain_rev.append(j)
        parent = j.find("parent")
        pl = parent.get("link") if parent is not None else None
        if not pl:
            break
        cur_link = pl
        if len(chain_rev) > expected_len + 5:
            break
    chain_rev.reverse()
    if len(chain_rev) != expected_len:
        raise SystemExit(
            f"Could not infer a {expected_len}-joint revolute chain to TCP parent "
            f"(got {len(chain_rev)})."
        )
    return chain_rev


def _infer_revolute_chain(root: ET.Element, expected_len: int) -> List[ET.Element]:
    """
    Infer the main revolute kinematic chain (base->tip) without relying on TCP naming.
    Works when the URDF is a simple serial chain with `expected_len` revolute joints.
    """
    rev = [j for j in root.findall("joint") if j.get("type") == "revolute"]
    if len(rev) != expected_len:
        raise SystemExit(
            f"Expected {expected_len} revolute joints in URDF, got {len(rev)}."
        )

    # Map parent_link -> revolute joint (serial chain expects unique outgoing revolute per parent)
    by_parent: Dict[str, ET.Element] = {}
    child_links = set()
    for j in rev:
        p = j.find("parent")
        c = j.find("child")
        if p is None or c is None:
            raise SystemExit("Malformed revolute joint: missing parent/child.")
        pl = p.get("link")
        cl = c.get("link")
        if not pl or not cl:
            raise SystemExit("Malformed revolute joint: missing link names.")
        child_links.add(cl)
        if pl in by_parent:
            raise SystemExit(
                f"URDF is not a simple serial revolute chain: parent link {pl} "
                f"has multiple revolute children."
            )
        by_parent[pl] = j

    # Start at the revolute joint whose parent link is not any revolute child link.
    start: Optional[ET.Element] = None
    for j in rev:
        pl = j.find("parent").get("link")
        if pl not in child_links:
            start = j
            break
    if start is None:
        raise SystemExit("Could not infer base revolute joint (cycle or disconnected chain).")

    chain: List[ET.Element] = []
    cur = start
    seen = set()
    while True:
        name = cur.get("name") or ""
        if name in seen:
            raise SystemExit("Detected cycle while inferring revolute chain.")
        seen.add(name)
        chain.append(cur)
        cl = cur.find("child").get("link")
        nxt = by_parent.get(cl)
        if nxt is None:
            break
        cur = nxt

    if len(chain) != expected_len:
        raise SystemExit(
            f"Could not infer a {expected_len}-joint revolute chain (got {len(chain)})."
        )
    return chain


def _find_fixed_child_joint_of_parent(root: ET.Element, parent_link: str) -> Optional[ET.Element]:
    """Find a fixed joint whose parent link matches `parent_link`."""
    best: Optional[ET.Element] = None
    best_score = -10**9
    for j in root.findall("joint"):
        if j.get("type") != "fixed":
            continue
        p = j.find("parent")
        c = j.find("child")
        pl = p.get("link") if p is not None else None
        if pl != parent_link:
            continue
        name = (j.get("name") or "").lower()
        cl = (c.get("link") if c is not None else "").lower()
        s = 0
        if any(k in name for k in ("tcp", "tool")):
            s += 100
        if any(k in cl for k in ("tcp", "tool")):
            s += 50
        if s > best_score:
            best_score = s
            best = j
    return best


def _ensure_tcp_fixed_joint(
    root: ET.Element, parent_link: str
) -> ET.Element:
    """
    Ensure there is a fixed joint from `parent_link` to a TCP link.
    If missing, create:
      - link: <prefix>_link_tcp
      - joint: <prefix>_joint_tcp (fixed)
    Names are derived from `parent_link` to avoid hardcoding a robot model name.
    """
    existing = _find_fixed_child_joint_of_parent(root, parent_link)
    if existing is not None:
        return existing

    # Derive a stable prefix from the last revolute link name.
    prefix = parent_link
    if prefix.endswith("_link7"):
        prefix = prefix[: -len("_link7")]
    elif prefix.endswith("_link6"):
        prefix = prefix[: -len("_link6")]
    elif prefix.endswith("_link"):
        prefix = prefix[: -len("_link")]

    tcp_link_name = f"{prefix}_link_tcp"
    tcp_joint_name = f"{prefix}_joint_tcp"

    # Avoid accidental collisions by appending a counter if needed.
    existing_joint_names = {j.get("name") for j in root.findall("joint")}
    existing_link_names = {l.get("name") for l in root.findall("link")}
    if tcp_link_name in existing_link_names:
        k = 2
        while f"{tcp_link_name}_v{k}" in existing_link_names:
            k += 1
        tcp_link_name = f"{tcp_link_name}_v{k}"
    if tcp_joint_name in existing_joint_names:
        k = 2
        while f"{tcp_joint_name}_v{k}" in existing_joint_names:
            k += 1
        tcp_joint_name = f"{tcp_joint_name}_v{k}"

    # Create TCP link.
    link_el = ET.SubElement(root, "link", {"name": tcp_link_name})
    # Minimal inertial (optional, but keeps URDF parsers happy in some stacks).
    inertial = ET.SubElement(link_el, "inertial")
    ET.SubElement(inertial, "mass", {"value": "0.0"})
    ET.SubElement(
        inertial,
        "inertia",
        {"ixx": "1e-6", "ixy": "0", "ixz": "0", "iyy": "1e-6", "iyz": "0", "izz": "1e-6"},
    )

    # Create fixed joint parent_link -> tcp_link.
    joint_el = ET.SubElement(root, "joint", {"name": tcp_joint_name, "type": "fixed"})
    ET.SubElement(joint_el, "parent", {"link": parent_link})
    ET.SubElement(joint_el, "child", {"link": tcp_link_name})
    return joint_el


def fk_world_tcp_old(
    root: ET.Element,
    joint_q: List[float],
    tcp_link: str | None = None,
) -> np.ndarray:
    """End-effector (TCP link) pose in world for old URDF."""
    if tcp_link is None:
        tcp_joint = _find_tcp_joint(root)
        if tcp_joint is not None:
            child = tcp_joint.find("child")
            tcp_link = child.get("link") if child is not None else None
        # Last resort: use the last link in the main revolute chain (end-effector link).
        if tcp_link is None:
            try:
                n = count_revolute_joints(root)
                rev_chain = _infer_revolute_chain(root, n)
                tip = rev_chain[-1].find("child")
                tcp_link = tip.get("link") if tip is not None else None
            except SystemExit:
                tcp_link = None
    world_T, _ = build_link_world_transforms(root, joint_q)
    return world_T.get(tcp_link, np.eye(4))


def fk_world_tcp_mdh(
    rows: List[dict],
    joint_q: List[float],
    world_T_base: np.ndarray,
    tcp_after_rows: np.ndarray,
) -> np.ndarray:
    """TCP pose: base * prod_i MDH_i(q_i) * tcp_fixed."""
    T = world_T_base.copy()
    for i, row in enumerate(rows):
        qi = joint_q[i] if i < len(joint_q) else 0.0
        th = float(row["theta"]) + qi
        Ti = mdh_T(
            float(row["a_im1"]),
            float(row["alpha_im1"]),
            float(row["d"]),
            th,
        )
        T = T @ Ti
    return T @ tcp_after_rows


def apply_mdh(tree: ET.ElementTree, rows: List[dict]) -> None:
    root = tree.getroot()
    # Snapshot old world transforms at q=0
    old_world, _ = build_link_world_transforms(root, None)
    links = root.findall("link")

    # Update revolute joints in the main serial chain (do not rely on TCP naming).
    rev_joints = _infer_revolute_chain(root, len(rows))

    for j_el, row in zip(rev_joints, rows):
        xyz, rpy = joint_origin_from_mdh_row(row)
        origin_el = j_el.find("origin")
        if origin_el is None:
            origin_el = ET.SubElement(j_el, "origin")
        origin_el.set("xyz", format_vec3(xyz))
        origin_el.set("rpy", format_vec3(rpy))
        axis_el = j_el.find("axis")
        if axis_el is None:
            axis_el = ET.SubElement(j_el, "axis")
        axis_el.set("xyz", "0 0 1")

    # New world transforms at q=0 (re-parse)
    new_world, _ = build_link_world_transforms(tree.getroot(), None)

    # Per-link: update visual, collision, inertial
    for ln in links:
        name = ln.get("name")
        if not name or name not in old_world or name not in new_world:
            continue
        T_w_old = old_world[name]
        T_w_new = new_world[name]
        T_new_old = np.linalg.inv(T_w_new) @ T_w_old
        R_no = T_new_old[:3, :3]
        for tag in ("visual", "collision"):
            for sub in ln.findall(tag):
                oel = sub.find("origin")
                xyz, rpy = parse_origin(oel)
                T_vis = T_from_xyz_rpy(xyz, rpy)
                T_vis_new = T_new_old @ T_vis
                nxyz = T_vis_new[:3, 3]
                nrpy = R_to_rpy(T_vis_new[:3, :3])
                if oel is None:
                    oel = ET.SubElement(sub, "origin")
                oel.set("xyz", format_vec3(nxyz))
                oel.set("rpy", format_vec3(nrpy))

        iner = ln.find("inertial")
        if iner is not None:
            origin_el = iner.find("origin")
            inertia_el = iner.find("inertia")
            if origin_el is not None and inertia_el is not None:
                com_old, _ = parse_origin(origin_el)
                p_old = np.array([com_old[0], com_old[1], com_old[2], 1.0])
                p_new = T_new_old @ p_old
                ixx = float(inertia_el.get("ixx", "0"))
                ixy = float(inertia_el.get("ixy", "0"))
                ixz = float(inertia_el.get("ixz", "0"))
                iyy = float(inertia_el.get("iyy", "0"))
                iyz = float(inertia_el.get("iyz", "0"))
                izz = float(inertia_el.get("izz", "0"))
                I_old = np.array(
                    [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float
                )
                I_new = R_no @ I_old @ R_no.T
                origin_el.set("xyz", format_vec3(p_new[:3]))
                origin_el.set("rpy", "0 0 0")
                inertia_el.set("ixx", format_float(I_new[0, 0]))
                inertia_el.set("ixy", format_float(I_new[0, 1]))
                inertia_el.set("ixz", format_float(I_new[0, 2]))
                inertia_el.set("iyy", format_float(I_new[1, 1]))
                inertia_el.set("iyz", format_float(I_new[1, 2]))
                inertia_el.set("izz", format_float(I_new[2, 2]))


def get_tcp_transform(root: ET.Element) -> np.ndarray:
    tcp_T = np.eye(4)
    j = _find_tcp_joint(root)
    if j is None:
        # Fallback: treat the fixed joint attached to the last revolute link as TCP.
        rev_chain = _infer_revolute_chain(root, count_revolute_joints(root))
        last_link = rev_chain[-1].find("child").get("link")
        j = _find_fixed_child_joint_of_parent(root, last_link)
    if j is not None:
        o = j.find("origin")
        xyz, rpy = parse_origin(o)
        tcp_T = T_from_xyz_rpy(xyz, rpy)
    return tcp_T


def tcp_transform_from_mdh_row(row: dict) -> np.ndarray:
    """Fixed TCP: one MDH row as 4x4 (no extra joint variable)."""
    return mdh_T(
        float(row["a_im1"]),
        float(row["alpha_im1"]),
        float(row["d"]),
        float(row["theta"]),
    )


def apply_tcp_joint_from_mdh(root: ET.Element, tcp_row: dict) -> None:
    """Set *_joint_tcp origin from the fixed MDH TCP row."""
    xyz, rpy = joint_origin_from_mdh_row(tcp_row)
    j = _find_tcp_joint(root)
    if j is None:
        # Fallback: set (or create) the fixed joint attached to the last revolute link.
        rev_chain = _infer_revolute_chain(root, count_revolute_joints(root))
        last_link = rev_chain[-1].find("child").get("link")
        j = _ensure_tcp_fixed_joint(root, last_link)
    o = j.find("origin")
    if o is None:
        o = ET.SubElement(j, "origin")
    o.set("xyz", format_vec3(xyz))
    o.set("rpy", format_vec3(rpy))


def verify_old_urdf_vs_mdh(root: ET.Element, rows: List[dict], tcp_T: np.ndarray) -> None:
    """Compare legacy URDF (mixed joint axes) to analytic MDH FK."""
    rng = np.random.default_rng(0)
    max_err = 0.0
    for _ in range(20):
        q = [float(rng.uniform(-0.5, 0.5)) for _ in range(len(rows))]
        T_old = fk_world_tcp_old(root, q)
        T_new = fk_world_tcp_mdh(rows, q, np.eye(4), tcp_T)
        err = np.linalg.norm(T_old[:3, 3] - T_new[:3, 3])
        max_err = max(max_err, err)
    print(
        f"Pre-apply: max ||p_tcp_urdf - p_tcp_mdh|| = {max_err:.6e} m "
        f"(nonzero if previous URDF axes differ from MDH z-axis convention).",
        file=sys.stderr,
    )


def verify_new_urdf_matches_mdh(root: ET.Element, rows: List[dict], tcp_T: np.ndarray) -> None:
    """After conversion, parsed URDF FK must match MDH chain."""
    rng = np.random.default_rng(1)
    max_err = 0.0
    for _ in range(50):
        q = [float(rng.uniform(-0.8, 0.8)) for _ in range(len(rows))]
        T_urdf = fk_world_tcp_old(root, q)
        T_mdh = fk_world_tcp_mdh(rows, q, np.eye(4), tcp_T)
        err = np.linalg.norm(T_urdf[:3, 3] - T_mdh[:3, 3])
        max_err = max(max_err, err)
    print(
        f"Post-apply: max ||p_tcp_urdf - p_tcp_mdh|| = {max_err:.6e} m (expect ~0).",
        file=sys.stderr,
    )


def main() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="Apply MDH calibration to URDF.")
    ap.add_argument(
        "--config",
        type=Path,
        default=repo_root / "config" / "mdh_calibration.json",
    )
    ap.add_argument(
        "--urdf-dir",
        type=Path,
        default=repo_root / "urdf",
        help="Directory containing *.urdf (used when --in is omitted and to resolve a single default file).",
    )
    ap.add_argument(
        "--in",
        dest="in_path",
        type=Path,
        default=None,
        help="Input URDF path. If omitted, the only *.urdf under --urdf-dir is used.",
    )
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--verify-only", action="store_true")
    args = ap.parse_args()

    urdf_dir = args.urdf_dir.resolve()
    in_path = args.in_path.resolve() if args.in_path is not None else resolve_default_urdf_path(urdf_dir)

    with open(args.config, encoding="utf-8") as f:
        cfg = json.load(f)

    tree0 = ET.parse(in_path)
    root0 = tree0.getroot()
    robot_name = parse_robot_name(root0)
    n_joints = count_revolute_joints(root0)
    rows, tcp_row = load_mdh_and_tcp(cfg, n_joints)
    label = f'"{robot_name}" ' if robot_name else ""
    print(f"Loaded MDH for {label}({n_joints} revolute joints) from {args.config}", file=sys.stderr)

    if args.verify_only:
        tree = tree0
        root = tree.getroot()
        tcp_T = (
            tcp_transform_from_mdh_row(tcp_row)
            if tcp_row
            else get_tcp_transform(root)
        )
        verify_old_urdf_vs_mdh(root, rows, tcp_T)
        return

    def default_out_path(in_path: Path) -> Path:
        """
        Never overwrite the input URDF by default.
        If --out is not provided, write to a sibling file with suffix _mdh / _mdh_vN.
        """
        base = in_path.with_name(f"{in_path.stem}_mdh{in_path.suffix}")
        if not base.exists():
            return base
        k = 2
        while True:
            cand = in_path.with_name(f"{in_path.stem}_mdh_v{k}{in_path.suffix}")
            if not cand.exists():
                return cand
            k += 1

    out = args.out or default_out_path(in_path)
    tree = tree0
    root = tree.getroot()
    tcp_T = (
        tcp_transform_from_mdh_row(tcp_row)
        if tcp_row
        else get_tcp_transform(root)
    )

    verify_old_urdf_vs_mdh(root, rows, tcp_T)

    apply_mdh(tree, rows)
    if tcp_row:
        apply_tcp_joint_from_mdh(root, tcp_row)

    root_el = tree.getroot()
    ET.register_namespace("xacro", "http://www.ros.org/wiki/xacro")
    try:
        ET.indent(tree, space="  ")
    except AttributeError:
        pass  # Python < 3.9: skip indent
    xml_str = ET.tostring(root_el, encoding="unicode")
    if 'xmlns:xacro' not in xml_str:
        xml_str = xml_str.replace(
            "<robot name=",
            '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name=',
            1,
        )
    header = "<?xml version='1.0' encoding='UTF-8'?>\n"
    out.write_text(header + xml_str, encoding="utf-8")
    print(f"Wrote {out}", file=sys.stderr)

    new_tree = ET.parse(out)
    verify_new_urdf_matches_mdh(new_tree.getroot(), rows, tcp_T)


if __name__ == "__main__":
    main()
