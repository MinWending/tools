# -*- coding: utf-8 -*-
"""把 1.5 代手臂点位换成 2 代点位，使法兰在胸口坐标系下的位置和姿态不变。

1.5 代模型是 wheel_robot_bak.urdf（07 臂，基座装在 Chest_link）。
2 代模型是 wheel_robot.urdf（2.1 臂，基座装在 body_link_4）。
两代基座相对胸口的位置和朝向不同，手臂杆长也不完全一样，所以不能只平移坐标。

关节点：用 1.5 正运动学得到胸口下的法兰位姿，再在 2 代模型上求逆解。
直线点：位姿按 1.5 臂基座标系给出（x y z qw qx qy qz），先变到 2 代臂基座标系，再求关节。

假定 Chest_link 与 body_link_4 是同一个胸口参考。腰的关节角不在这个转换里。
"""

from __future__ import print_function

import argparse
import json
import math
import os
import sys

import numpy as np
import xml.etree.ElementTree as ET

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
URDF_15 = os.path.join(
    ROOT,
    "RokaeStandardRobot",
    "src",
    "rokae",
    "2",
    "inex_arm",
    "third_party",
    "inex-client-sdk-v1.1.11",
    "config",
    "robot",
    "wheel_robot_urdf",
    "urdf",
    "wheel_robot_bak.urdf",
)
URDF_2 = os.path.join(
    ROOT,
    "RokaeStandardRobot",
    "src",
    "rokae",
    "2",
    "inex_arm",
    "third_party",
    "inex-client-sdk-v1.1.11",
    "config",
    "robot",
    "wheel_robot_urdf",
    "urdf",
    "wheel_robot.urdf",
)

ARM = {
    "15": {
        "left": {
            "mount": "left_fixed",
            "joints": ["AR5-5_07L-W4C1C1_joint_%d" % i for i in range(1, 8)],
            "flange": "AR5-5_07L-W4C1C1_flan_joint",
        },
        "right": {
            "mount": "right_fixed",
            "joints": ["AR5-5_07R-W4C1C1_joint_%d" % i for i in range(1, 8)],
            "flange": "AR5-5_07R-W4C1C1_flan_joint",
        },
    },
    "2": {
        "left": {
            "mount": "left_fixed",
            "joints": ["left_joint_%d" % i for i in range(1, 8)],
            "flange": "left_flan_joint",
        },
        "right": {
            "mount": "right_fixed",
            "joints": ["right_joint_%d" % i for i in range(1, 8)],
            "flange": "right_flan_joint",
        },
    },
}


def rpy_matrix(roll, pitch, yaw):
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz.dot(ry).dot(rx)


def make_tf(xyz, rpy):
    tf = np.eye(4)
    tf[:3, :3] = rpy_matrix(rpy[0], rpy[1], rpy[2])
    tf[:3, 3] = np.asarray(xyz, dtype=float)
    return tf


def quat_from_R(rot):
    trace = rot[0, 0] + rot[1, 1] + rot[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        w = (rot[2, 1] - rot[1, 2]) / s
        x = 0.25 * s
        y = (rot[0, 1] + rot[1, 0]) / s
        z = (rot[0, 2] + rot[2, 0]) / s
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        w = (rot[0, 2] - rot[2, 0]) / s
        x = (rot[0, 1] + rot[1, 0]) / s
        y = 0.25 * s
        z = (rot[1, 2] + rot[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        w = (rot[1, 0] - rot[0, 1]) / s
        x = (rot[0, 2] + rot[2, 0]) / s
        y = (rot[1, 2] + rot[2, 1]) / s
        z = 0.25 * s
    quat = np.array([w, x, y, z], dtype=float)
    quat /= np.linalg.norm(quat)
    if quat[0] < 0.0:
        quat = -quat
    return quat


def R_from_quat(quat):
    w, x, y, z = quat
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def pose_from_xyz_quat(values):
    tf = np.eye(4)
    tf[:3, 3] = np.asarray(values[:3], dtype=float)
    quat = np.asarray(values[3:7], dtype=float)
    quat = quat / np.linalg.norm(quat)
    tf[:3, :3] = R_from_quat(quat)
    return tf


def xyz_quat(tf):
    quat = quat_from_R(tf[:3, :3])
    return [float(tf[0, 3]), float(tf[1, 3]), float(tf[2, 3]), float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])]


def parse_urdf(path):
    root = ET.parse(path).getroot()
    joints = {}
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            if origin.get("xyz"):
                xyz = [float(v) for v in origin.get("xyz").split()]
            if origin.get("rpy"):
                rpy = [float(v) for v in origin.get("rpy").split()]
        axis = [0.0, 0.0, 1.0]
        axis_node = joint.find("axis")
        if axis_node is not None and axis_node.get("xyz"):
            axis = [float(v) for v in axis_node.get("xyz").split()]
        lower, upper = -math.pi, math.pi
        limit = joint.find("limit")
        if limit is not None:
            if limit.get("lower") is not None:
                lower = float(limit.get("lower"))
            if limit.get("upper") is not None:
                upper = float(limit.get("upper"))
        joints[joint.get("name")] = {
            "type": joint.get("type"),
            "origin": make_tf(xyz, rpy),
            "axis": np.asarray(axis, dtype=float),
            "lower": lower,
            "upper": upper,
        }
    return joints


def chain_of(joints, spec):
    names = list(spec["joints"]) + [spec["flange"]]
    chain = []
    for name in names:
        if name not in joints:
            raise KeyError("URDF 里没有关节 %s" % name)
        chain.append(joints[name])
    return chain


def fk(chain, q):
    tf = np.eye(4)
    qi = 0
    for joint in chain:
        tf = tf.dot(joint["origin"])
        if joint["type"] == "revolute":
            axis = joint["axis"]
            angle = float(q[qi])
            qi += 1
            rot = np.eye(4)
            c, s = math.cos(angle), math.sin(angle)
            x, y, z = axis
            rot[:3, :3] = np.array(
                [
                    [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                    [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                    [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
                ]
            )
            tf = tf.dot(rot)
    return tf


def pose_error(current, target):
    err = np.zeros(6)
    err[:3] = target[:3, 3] - current[:3, 3]
    rd = current[:3, :3].T.dot(target[:3, :3])
    err[3] = 0.5 * (rd[2, 1] - rd[1, 2])
    err[4] = 0.5 * (rd[0, 2] - rd[2, 0])
    err[5] = 0.5 * (rd[1, 0] - rd[0, 1])
    err[3:6] = current[:3, :3].dot(err[3:6])
    return err


def ik(chain, target, seed, max_iter=800):
    q = np.array(seed, dtype=float).copy()
    limits = [(joint["lower"], joint["upper"]) for joint in chain if joint["type"] == "revolute"]
    for _ in range(int(max_iter)):
        current = fk(chain, q)
        err = pose_error(current, target)
        if np.linalg.norm(err[:3]) < 1e-4 and np.linalg.norm(err[3:]) < 1e-3:
            return q, True
        jac = np.zeros((6, 7))
        for axis in range(7):
            nudged = q.copy()
            nudged[axis] += 1e-5
            jac[:, axis] = (pose_error(fk(chain, nudged), target) - err) / 1e-5
        a = jac.dot(jac.T) + 1e-4 * np.eye(6)
        try:
            y = np.linalg.solve(a, -err)
        except np.linalg.LinAlgError:
            break
        dq = jac.T.dot(y)
        step = np.max(np.abs(dq))
        if step > 0.2:
            dq *= 0.2 / step
        q = q + dq
        for i, (lower, upper) in enumerate(limits):
            q[i] = min(upper, max(lower, q[i]))
    current = fk(chain, q)
    err = pose_error(current, target)
    ok = np.linalg.norm(err[:3]) < 1e-3 and np.linalg.norm(err[3:]) < 1e-2
    return q, ok


def _candidate_seeds(seed2, joints15):
    """多初值，尽量在同一构型分支上走直线逆解。"""
    seeds = []
    if seed2 is not None:
        seeds.append([float(v) for v in seed2])
        base = seeds[0]
        for delta in (-1.5, -1.0, -0.5, 0.5, 1.0, 1.5):
            alt = list(base)
            alt[2] += float(delta)
            seeds.append(alt)
        for delta in (-0.5, 0.5):
            alt = list(base)
            alt[1] += float(delta)
            seeds.append(alt)
    seeds.append([float(v) for v in joints15])
    deduped = []
    seen = set()
    for item in seeds:
        key = tuple(round(v, 5) for v in item)
        if key in seen:
            continue
        seen.add(key)
        deduped.append(item)
    return deduped


def _slerp_quat(q0, q1, t):
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        out = q0 + t * (q1 - q0)
        return out / np.linalg.norm(out)
    theta = math.acos(max(-1.0, min(1.0, dot)))
    s = math.sin(theta)
    return (math.sin((1.0 - t) * theta) / s) * q0 + (math.sin(t * theta) / s) * q1


def _interp_chest_tf(tf_a, tf_b, t):
    out = np.eye(4)
    ta = float(t)
    out[:3, 3] = (1.0 - ta) * tf_a[:3, 3] + ta * tf_b[:3, 3]
    quat_a = quat_from_R(tf_a[:3, :3])
    quat_b = quat_from_R(tf_b[:3, :3])
    out[:3, :3] = R_from_quat(_slerp_quat(quat_a, quat_b, ta))
    return out


def _chest_flange_15(pair, side, joints15):
    spec15 = ARM["15"][side]
    mount15 = pair.urdf15[spec15["mount"]]["origin"]
    return mount15.dot(fk(chain_of(pair.urdf15, spec15), joints15))


def _pick_ik_solution(candidates, seed2, max_jump):
    best = None
    best_key = None
    for joints2 in candidates:
        jump = max(abs(joints2[i] - seed2[i]) for i in range(7)) if seed2 is not None else 0.0
        if seed2 is not None and jump > max_jump:
            continue
        arm_span = (
            sum(abs(joints2[i] - seed2[i]) for i in range(4))
            if seed2 is not None
            else 0.0
        )
        key = (jump, arm_span)
        if best_key is None or key < best_key:
            best_key = key
            best = joints2
    return best


def retarget_point(pair, side, joints15, seed2=None, max_jump=1.5):
    """1.5 关节角 -> 胸口法兰 -> 2 代关节 + 臂基座下法兰位姿。"""
    chest = _chest_flange_15(pair, side, joints15)
    return retarget_chest(pair, side, chest, seed2, max_jump, joints15)


def retarget_chest(pair, side, chest_tf, seed2=None, max_jump=1.5, joints15=None):
    spec2 = ARM["2"][side]
    mount2 = pair.urdf2[spec2["mount"]]["origin"]
    target_base2 = np.linalg.inv(mount2).dot(chest_tf)
    chain2 = chain_of(pair.urdf2, spec2)
    candidates = []
    hint15 = joints15 if joints15 is not None else (seed2 or [0.0] * 7)
    for seed in _candidate_seeds(seed2, hint15):
        solved, ok = ik(chain2, target_base2, seed)
        if not ok:
            continue
        candidates.append([float(v) for v in solved])
    best = _pick_ik_solution(candidates, seed2, max_jump)
    if best is None and candidates:
        best = _pick_ik_solution(candidates, seed2, max_jump * 10.0)
    if best is None:
        return None, None, False
    pose6 = xyz_quat(fk(chain2, best))
    return best, pose6, True


def retarget_trajectory(points, side, line_steps=0, max_jump=1.5):
    """整条轨迹重定向到 2 代。

    line_steps>=2 时直线在胸口插值并收成关节密点；line_steps<2（对比默认 0）保持与 1.5 相同的关节/直线交替。
    """
    pair = ArmPair()
    out = []
    seed2 = None
    steps = int(line_steps)
    for index, point in enumerate(points):
        joints15 = [float(v) for v in point["joints"]]
        if point["kind"] == "line" and index > 0 and steps >= 2:
            start15 = [float(v) for v in points[index - 1]["joints"]]
            chest_a = _chest_flange_15(pair, side, start15)
            chest_b = _chest_flange_15(pair, side, joints15)
            for step in range(1, steps + 1):
                t = float(step) / float(steps)
                chest_t = _interp_chest_tf(chest_a, chest_b, t)
                joints2, pose6, ok = retarget_chest(
                    pair, side, chest_t, seed2, max_jump, joints15)
                if not ok:
                    raise RuntimeError(
                        "%s 第 %d 段直线插值 step %d 在 2 代逆解失败"
                        % (side, index, step)
                    )
                seed2 = joints2
                # 胸口插值点用关节下发；每段都带与 1.5 直线相同的转弯半径，避免 threshold=0 段段急停
                line_blend = int(point["threshold_mm"])
                item = {
                    "kind": "joint",
                    "joints": list(joints2),
                    "threshold_mm": line_blend,
                }
                out.append(item)
            continue
        joints2, pose6, ok = retarget_point(pair, side, joints15, seed2, max_jump)
        if not ok:
            raise RuntimeError("%s 第 %d 点在 2 代逆解失败" % (side, index))
        seed2 = joints2
        item = {
            "kind": point["kind"],
            "joints": list(joints2),
            "threshold_mm": int(point["threshold_mm"]),
        }
        if point["kind"] == "line":
            item["pose"] = {
                "position": [float(pose6[0]), float(pose6[1]), float(pose6[2])],
                "orientation": [
                    float(pose6[3]),
                    float(pose6[4]),
                    float(pose6[5]),
                    float(pose6[6]),
                ],
            }
        out.append(item)
    return out


class ArmPair(object):
    def __init__(self):
        self.urdf15 = parse_urdf(URDF_15)
        self.urdf2 = parse_urdf(URDF_2)

    def convert_joints(self, side, joints15, seed=None):
        spec15 = ARM["15"][side]
        spec2 = ARM["2"][side]
        mount15 = self.urdf15[spec15["mount"]]["origin"]
        mount2 = self.urdf2[spec2["mount"]]["origin"]
        flange15 = mount15.dot(fk(chain_of(self.urdf15, spec15), joints15))
        target_base2 = np.linalg.inv(mount2).dot(flange15)
        solved, ok = ik(chain_of(self.urdf2, spec2), target_base2, joints15 if seed is None else seed)
        return solved, xyz_quat(target_base2), ok

    def convert_pose(self, side, pose15, seed):
        spec15 = ARM["15"][side]
        spec2 = ARM["2"][side]
        mount15 = self.urdf15[spec15["mount"]]["origin"]
        mount2 = self.urdf2[spec2["mount"]]["origin"]
        flange_chest = mount15.dot(pose_from_xyz_quat(pose15))
        target_base2 = np.linalg.inv(mount2).dot(flange_chest)
        solved, ok = ik(chain_of(self.urdf2, spec2), target_base2, seed)
        return solved, xyz_quat(target_base2), ok


def _as_list(values):
    if isinstance(values, str):
        values = values.replace(",", " ").split()
    return [float(v) for v in values]


def convert_record(pair, record):
    side = record.get("arm") or record.get("side")
    if side not in ("left", "right"):
        raise ValueError("arm 只能是 left 或 right")
    seed = _as_list(record["joints"]) if record.get("joints") is not None else [0.0] * 7
    if len(seed) != 7:
        raise ValueError("关节必须是 7 个数")
    out = {"arm": side}
    if record.get("name"):
        out["name"] = record["name"]
    if record.get("joints") is not None and record.get("pose") is None:
        joints2, pose2, ok = pair.convert_joints(side, seed)
    else:
        pose = _as_list(record["pose"])
        if len(pose) != 7:
            raise ValueError("位姿必须是 x y z qw qx qy qz")
        joints2, pose2, ok = pair.convert_pose(side, pose, seed)
    out["joints"] = [round(float(v), 6) for v in joints2]
    out["pose"] = [round(float(v), 6) for v in pose2]
    out["ok"] = bool(ok)
    return out


def self_check(pair):
    worst = 0.0
    for side in ("left", "right"):
        for joints in (
            [0.2, -0.4, 0.3, 0.5, -0.2, 0.4, -0.3],
            [0.0, 0.6, 0.0, 1.2, 0.0, 0.0, 0.0],
        ):
            solved, pose2, ok = pair.convert_joints(side, joints)
            spec15 = ARM["15"][side]
            spec2 = ARM["2"][side]
            chest15 = pair.urdf15[spec15["mount"]]["origin"].dot(
                fk(chain_of(pair.urdf15, spec15), joints)
            )
            chest2 = pair.urdf2[spec2["mount"]]["origin"].dot(
                fk(chain_of(pair.urdf2, spec2), solved)
            )
            err = np.linalg.norm(chest15[:3, 3] - chest2[:3, 3])
            worst = max(worst, err)
            if not ok or err > 1e-3:
                raise SystemExit("%s 自检失败 ok=%s 位置差 %.4f m" % (side, ok, err))
    print("自检通过，胸口法兰位置差最大 %.4f mm" % (worst * 1000.0))


def main(argv):
    parser = argparse.ArgumentParser(description="1.5 代手臂点位转到 2 代")
    parser.add_argument("--file", help="JSON 文件，内容是点位数组")
    parser.add_argument("--out", help="写出 JSON。不写则打印到屏幕")
    parser.add_argument("--check", action="store_true", help="只用两代模型对一下转换")
    parser.add_argument("arm", nargs="?", choices=["left", "right"])
    parser.add_argument("joints", nargs="*", help="7 个关节角，单位弧度")
    args = parser.parse_args(argv)
    pair = ArmPair()
    if args.check:
        self_check(pair)
        return 0
    if args.file:
        with open(args.file, "r", encoding="utf-8") as handle:
            records = json.load(handle)
        if isinstance(records, dict):
            records = records.get("points", [records])
        converted = [convert_record(pair, item) for item in records]
    elif args.arm and len(args.joints) == 7:
        converted = [convert_record(pair, {"arm": args.arm, "joints": args.joints})]
    else:
        parser.print_help()
        return 2
    text = json.dumps(converted, ensure_ascii=False, indent=2)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
    else:
        print(text)
    failed = [item.get("name") or item["arm"] for item in converted if not item["ok"]]
    if failed:
        print("这些点没有对上 2 代模型：%s" % ", ".join(failed), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
