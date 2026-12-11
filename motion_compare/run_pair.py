# -*- coding: utf-8 -*-
"""两台机器同时跑同一次测试，方便对着拍。

两边都订上关节后，默认各自先走到本机路点 0，再倒计时同时下发正式轨迹。
用 --no-align-start 可跳过对齐（两代起跑不一致时不建议）。

示例:
  python run_pair.py --session nrt_single_speed50 --host-15 192.168.71.51 --host-2 192.168.0.161
"""
from __future__ import print_function

import argparse
import os
import sys
import threading
import time

import motion_common
import run_motion

ARM = run_motion.ARM


def prepare(robot, points_by_part, align_start, align_speed, align_tol, timeout, errors):
    try:
        parts = motion_common.motion_record_parts(points_by_part)
        label = motion_common.dispatch_label(robot.get("spec") or {})
        recorder = motion_common.JointRecorder(
            robot["host"], robot["ros_port"], robot["generation"], parts=parts)
        print("[{}] 订阅{} ws://{}:{}".format(
            robot["generation"], label, robot["host"], robot["ros_port"]))
        recorder.start()
        robot["recorder"] = recorder
        robot["parts"] = parts
        tag = "[{}]".format(robot["generation"])
        motion_common.ensure_gateway_motion_gate(
            robot["host"], robot["http_port"], label=tag)
        recorder.wait_first(8.0)
        if align_start:
            run_motion.align_to_start(
                robot["host"], robot["http_port"], robot["generation"],
                recorder, points_by_part, timeout, speed=align_speed,
                tol=align_tol, label=tag)
        else:
            print("{}臂停在当前位置，不单独走到路点 0".format(tag))
            recorder.clear()
        tag_sp = "[{}] ".format(robot["generation"])
        scope = (robot.get("spec") or {}).get("dispatch_scope") or "dual"
        if robot["generation"] == "1.5" and motion_common.motion_mode(
                robot.get("spec") or {}) == "nrt":
            run_motion.demote_lines_to_joints_for_15(
                points_by_part, scope, label=tag_sp)
        run_motion.drop_leading_coincident_arm_points(
            points_by_part, robot["host"], robot["http_port"], label=tag_sp,
            dispatch_scope=scope)
        run_motion.assert_arm_trajectory_movable(points_by_part, label=tag)
    except Exception as exc:
        errors.append("[{}] 就位: {}".format(robot["generation"], exc))
        rec = robot.get("recorder")
        if rec is not None:
            rec.stop()
        robot["recorder"] = None


def fire(robot, points_by_part, speed, mode, errors):
    tag = "[{}] ".format(robot["generation"])
    try:
        motion_common.ensure_gateway_motion_gate(
            robot["host"], robot["http_port"], label=tag)
        time.sleep(0.2)
        task_id = run_motion.send_motion_resilient(
            robot["host"], robot["http_port"], points_by_part,
            robot["generation"], speed, mode, label=tag)
        robot["task_id"] = task_id
        print("[{}] 任务已受理 task_id={}".format(robot["generation"], task_id))
        if run_motion._pending_body_threads and "body" in points_by_part:
            print("[{}] 等待躯干插入…".format(robot["generation"]))
            run_motion.join_body_insert_threads()
    except Exception as exc:
        errors.append("[{}] {}".format(robot["generation"], exc))


def wait_done(robot, timeout):
    recorder = robot["recorder"]
    parts = robot["parts"]
    label = motion_common.dispatch_label(robot.get("spec") or {})

    def finished():
        if recorder.error:
            raise RuntimeError(recorder.error)
        _latest, series = recorder.snapshot()
        rows = motion_common.grid_series(series, parts)
        return run_motion.motion_segment_finished(rows, parts)

    def progress_note():
        run_motion.watch_motion_tasks(
            robot["host"], robot["http_port"], parts, robot.get("task_id"),
            generation=robot["generation"])
        _latest, series = recorder.snapshot()
        rows = motion_common.grid_series(series, parts)
        extra = ""
        if len(rows) >= 2:
            detect = run_motion.parts_for_motion_detect(parts)
            peaks = run_motion.combined_peak_speed(rows, detect)
            tail = peaks[-min(8, len(peaks)):]
            extra = "，臂峰值 {:.3f} rad/s".format(max(tail))
        elif len(rows) < 5:
            extra = "，录数点 {}（不足 5 点视为尚未起步）".format(len(rows))
        return "[{}] {}动作进行中{}".format(robot["generation"], label, extra)

    def finished_checked():
        run_motion.watch_motion_tasks(
            robot["host"], robot["http_port"], parts, robot.get("task_id"),
            generation=robot["generation"])
        return finished()

    ok = run_motion.wait_until(finished_checked, timeout, "", progress_fn=progress_note)
    if not ok:
        _latest, series = recorder.snapshot()
        rows = motion_common.grid_series(series, parts)
        hint = ""
        detect = run_motion.parts_for_motion_detect(parts)
        if rows and max(run_motion.combined_peak_speed(rows, detect)) < run_motion.V_ON:
            hint = "（全程关节速度未超过 {:.2f} rad/s，可能有一条臂未启动）".format(
                run_motion.V_ON)
        raise RuntimeError("[{}] {}在 {} 秒内没有停稳{}".format(
            robot["generation"], label, timeout, hint))


def save(robot, speed, sent_spec, session_name):
    recorder = robot["recorder"]
    parts = robot["parts"]
    _latest, series = recorder.snapshot()
    rows = motion_common.grid_series(series, parts)
    trimmed, depart = run_motion.trim_to_motion(rows, parts)
    if depart is None:
        detect = run_motion.parts_for_motion_detect(parts)
        hint = ""
        if rows:
            peaks = run_motion.combined_peak_speed(rows, detect)
            hint = "（臂峰值 {:.3f} rad/s，阈值出发 {:.2f}）".format(
                max(peaks) if peaks else 0.0, run_motion.V_ON)
        raise RuntimeError(
            "[{}] 没有检测到可裁剪的运动段，未写曲线{}".format(
                robot["generation"], hint))
    stayed = run_motion.parts_that_stayed(
        trimmed, parts, generation=robot["generation"])
    if stayed:
        extra = run_motion._body_waist_spans_report(
            trimmed, parts, robot["generation"])
        hint = "[{}] {}没有离开起点，未写曲线。1.5 代右臂若已被受理但没启动，再跑一次同一条命令。".format(
            robot["generation"], "、".join(stayed))
        if extra and "body" in stayed:
            hint += " " + extra
        raise RuntimeError(hint)
    directory = os.path.join(motion_common.runs_dir(session_name), robot["generation"])
    csv_path = run_motion.write_run(
        directory, robot["generation"], speed, robot["host"],
        robot.get("task_id"), trimmed, sent_spec, parts)
    duration = trimmed[-1][0] - trimmed[0][0] if len(trimmed) >= 2 else 0.0
    print("[{}] 已写入 {} ，时长 {:.3f} s".format(robot["generation"], csv_path, duration))


def main(argv):
    parser = argparse.ArgumentParser(description="两台机器同时跑同一次测试")
    parser.add_argument("--session", default=None)
    parser.add_argument("--mode", default="nrt", choices=["nrt", "rt", "fc"])
    parser.add_argument("--speed", type=int, default=None)
    parser.add_argument("--speed-15", type=int, default=None, help="覆盖 1.5 代速度 %")
    parser.add_argument("--speed-2", type=int, default=None, help="覆盖 2 代速度 %")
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
        help="blend=混合 J/L，joint=全关节")
    parser.add_argument("--host-15", default="192.168.71.51")
    parser.add_argument("--host-2", default="192.168.0.161")
    parser.add_argument("--http-port", type=int, default=motion_common.HTTP_PORT)
    parser.add_argument("--ros-port", type=int, default=motion_common.ROS_PORT)
    parser.add_argument("--countdown", type=float, default=5.0, help="两边就位后、下发前的倒计时秒数")
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument(
        "--no-align-start",
        action="store_true",
        help="不先走到路点 0（默认会对齐后再倒计时开跑）")
    parser.add_argument("--align-speed", type=int, default=run_motion.ALIGN_SPEED)
    parser.add_argument("--align-tol", type=float, default=run_motion.ALIGN_JOINT_TOL_RAD)
    parser.add_argument(
        "--gen2-line-steps",
        type=int,
        default=None,
        help="2 代 blend 直线插值步数；默认 0=J/L 交替；>=2 才把直线收成关节（如 4）")
    parser.add_argument(
        "--with-body-waist",
        action="store_true",
        help="单臂对比时腰 1/2 轴与臂同步小幅摆动")
    parser.add_argument(
        "--body-amp-deg",
        type=float,
        nargs=2,
        default=list(motion_common.DEFAULT_BODY_WAIST_AMP_DEG),
        metavar=("WAIST1", "WAIST2"),
        help="腰 1/2 轴幅度（度），默认 4 3")
    parser.add_argument(
        "--body-waist-cycles",
        type=float,
        default=motion_common.DEFAULT_BODY_WAIST_CYCLES,
        help="整段轨迹内腰完整来回次数，默认 2")
    args = parser.parse_args(argv)
    align_start = not args.no_align_start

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
    speed15 = int(spec.get("speed_15") or spec["speed"])
    speed2 = int(spec.get("speed_2") or spec["speed"])
    if args.speed_15 is not None:
        speed15 = int(args.speed_15)
    if args.speed_2 is not None:
        speed2 = int(args.speed_2)
    mode = motion_common.motion_mode(spec)
    force = bool(spec.get("force_control"))
    session_name = spec["session"]
    if force:
        for host in (args.host_15, args.host_2):
            print("先让 {} 回到非高频并关闭力控".format(host))
            run_motion.leave_force(host, args.http_port)
    elif mode == "rt":
        for host, gen in ((args.host_15, "1.5"), (args.host_2, "2")):
            print("结束 {} 残留的高频会话".format(host))
            run_motion.finish_servo(host, args.http_port, parts, generation=gen)

    preset = spec.get("trajectory_preset") or "std"
    raw_by_part = {
        part: [dict(p) for p in points_by_part[part]] for part in parts
    }
    pair_mode = motion_common.motion_mode(spec)
    pair_force = bool(spec.get("force_control"))
    dispatch_scope = spec.get("dispatch_scope") or spec.get("arm") or "right"
    traj_style = motion_common.normalize_trajectory_style(
        spec.get("trajectory_style") or "blend")
    if pair_mode == "nrt":
        scope15 = motion_common.normalize_scope(dispatch_scope)
        if traj_style == "joint":
            print("1.5 NRT：全关节路点（与 2 代 joint 会话一致，不密化 MoveL）")
        elif scope15 in ("full", "dual"):
            print("1.5 {} NRT：保留关节/直线交替（不密化 MoveL）".format(
                "全身" if scope15 == "full" else "双臂"))
        else:
            print("1.5 NRT：密化 MoveL + {} mm 转弯".format(
                motion_common.CONTINUOUS_BLEND_MM))
    else:
        print("1.5 {}：保留关节/直线交替（不做 MoveL 密化）".format(
            "力控" if pair_force else "RT"))
    gen2_line_steps = run_motion.resolve_gen2_line_steps(
        args.gen2_line_steps, spec, preset)
    if traj_style == "joint":
        print("2 代：URDF 胸口对齐；全关节下发")
    elif gen2_line_steps >= 2:
        print(
            "2 代：URDF 胸口对齐，直线段插值收成关节（line_steps={}，显式指定）".format(
                gen2_line_steps))
    else:
        print("2 代：URDF 胸口对齐，保持关节/直线交替（line_steps=0）")
    points15 = {
        part: run_motion.prepare_points_for_15(
            raw_by_part[part], part, preset, pair_mode,
            dispatch_scope=dispatch_scope, trajectory_style=traj_style)
        for part in parts
    }
    points2 = {
        part: run_motion.retarget_to_gen2(
            raw_by_part[part], part, preset, line_steps=gen2_line_steps)
        for part in parts
    }
    if traj_style == "joint":
        points2 = {
            part: (
                run_motion.finalize_continuous_points(points2[part], part, "2")
                if part != "body"
                else points2[part]
            )
            for part in parts
        }
        motion_common.assert_joint_trajectory_pure(points15, "1.5")
        motion_common.assert_joint_trajectory_pure(points2, "2 代")
    if motion_common.should_attach_body_waist(spec, args.with_body_waist):
        amp = tuple(args.body_amp_deg)
        waist_n = None
        if motion_common.normalize_scope(dispatch_scope) == "full":
            waist_n = motion_common.trajectory_point_count(points15)
        cycles = float(args.body_waist_cycles)
        motion_common.add_body_waist_motion(
            points15, args.host_15, args.http_port, amp, spec=spec, generation="1.5",
            n_points=waist_n, waist_cycles=cycles)
        motion_common.add_body_waist_motion(
            points2, args.host_2, args.http_port, amp, spec=spec, generation="2",
            n_points=waist_n, waist_cycles=cycles)
        print("躯干：腰 1/2 轴 ±{:.1f}° / ±{:.1f}°，{} 次来回摆（各机以当前姿态为 home）".format(
            amp[0], amp[1], cycles))
    cap_scope = motion_common.waypoint_storage_scope(spec.get("dispatch_scope") or "right")
    wp_src = os.path.basename(
        motion_common.captured_path(cap_scope, preset, traj_style))
    print("--- 下发路点摘要（源: waypoints/{}）---".format(wp_src))
    summary_parts = motion_common.motion_record_parts(points15)
    for part in summary_parts:
        run_motion.summarize_waypoints("1.5 {}".format(part), points15[part])
        run_motion.summarize_waypoints("2   {}".format(part), points2[part])
    print("---")
    def pack_spec(points_map):
        out = dict(spec)
        if "body" in points_map:
            out["points"] = dict(points_map)
            if motion_common.should_attach_body_waist(spec, args.with_body_waist):
                out["body_waist_amp_deg"] = list(args.body_amp_deg)
                out["body_waist_cycles"] = float(args.body_waist_cycles)
        else:
            out["points"] = points_map if len(parts) > 1 else points_map[parts[0]]
        return out

    spec2 = pack_spec(points2)
    spec2["frame"] = "gen2_arm_base_from_urdf"
    robots = [
        {
            "generation": "1.5",
            "host": args.host_15,
            "http_port": args.http_port,
            "ros_port": args.ros_port,
            "points": points15,
            "spec": pack_spec(points15),
            "speed": speed15,
        },
        {
            "generation": "2",
            "host": args.host_2,
            "http_port": args.http_port,
            "ros_port": args.ros_port,
            "points": points2,
            "spec": spec2,
            "speed": speed2,
        },
    ]
    print("速度 1.5={}%  2={}%".format(speed15, speed2))
    if traj_style == "joint" and speed15 == speed2:
        hint = motion_common.suggest_speed_2_joint_match(speed15)
        print(
            "提示：两代 50% 不是同一物理速度。1.5 为指令×30 mm/s；2 代为 yaml 上限×比例。"
            "若 2 代明显更快，可试 --speed-2 {}（约为 1.5 的 27%）".format(hint))
    if align_start:
        print("正式轨迹前：两代各自对齐本机路点 0（胸口轨迹一致、关节角不同）")
    try:
        prep_errors = []
        prep_threads = []
        for robot in robots:
            thread = threading.Thread(
                target=prepare,
                args=(robot, robot["points"], align_start, args.align_speed,
                      args.align_tol, args.timeout, prep_errors),
                name="prepare-{}".format(robot["generation"]))
            prep_threads.append(thread)
            thread.start()
        for thread in prep_threads:
            thread.join()
        if prep_errors:
            raise RuntimeError("；".join(prep_errors))
        if force:
            print(
                "提示：1.5 力控会同时对左右臂下发力控意图；若工具/负载与实机不符，"
                "右臂可能 FcStart 被拒且关节速度一直为 0。")
            for robot in robots:
                print("[{}] 切到高频，开启关节阻抗".format(robot["generation"]))
                run_motion.set_motion_mode(robot["host"], robot["http_port"], "rt")
                run_motion.set_force_control(
                    robot["host"], robot["http_port"], True, spec.get("force_control_params"))
        seconds = max(1, int(round(args.countdown)))
        print("两边已对齐路点 0。{} 秒后同时下发正式轨迹，可以开始拍。".format(seconds))
        for left in range(seconds, 0, -1):
            print(left)
            time.sleep(1.0)
        for robot in robots:
            tag = "[{}] ".format(robot["generation"])
            motion_common.ensure_gateway_motion_gate(
                robot["host"], robot["http_port"], label=tag)
        time.sleep(0.25)
        for robot in robots:
            if robot.get("recorder"):
                robot["recorder"].clear()
        errors = []
        threads = []
        for robot in robots:
            if not robot.get("recorder"):
                raise RuntimeError("[{}] 就位失败，未启动录制".format(robot["generation"]))
            thread = threading.Thread(
                target=fire, args=(robot, robot["points"], robot["speed"], mode, errors))
            threads.append(thread)
            thread.start()
        for thread in threads:
            thread.join()
        if errors:
            raise RuntimeError("；".join(errors))
        time.sleep(0.35)
        for robot in robots:
            try:
                run_motion.watch_motion_tasks(
                    robot["host"], robot["http_port"], robot["parts"],
                    robot.get("task_id"), generation=robot["generation"])
            except RuntimeError as task_exc:
                raise RuntimeError("[{}] {}".format(robot["generation"], task_exc))
        for robot in robots:
            wait_done(robot, args.timeout)
        for robot in robots:
            save(robot, robot["speed"], robot["spec"], session_name)
    finally:
        if force:
            for robot in robots:
                try:
                    print("[{}] 关闭力控，回到非高频".format(robot["generation"]))
                    run_motion.leave_force(robot["host"], robot["http_port"])
                except Exception as exc:
                    print("[{}] 关闭力控失败: {}".format(robot["generation"], exc))
        elif mode == "rt":
            for robot in robots:
                try:
                    print("[{}] 退出高频".format(robot["generation"]))
                    run_motion.finish_servo(
                        robot["host"], robot["http_port"], parts,
                        generation=robot["generation"])
                except Exception as exc:
                    print("[{}] 退出高频失败: {}".format(robot["generation"], exc))
        for robot in robots:
            recorder = robot.get("recorder")
            if recorder is not None:
                recorder.stop()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except Exception as exc:
        print("运行失败: {}".format(exc), file=sys.stderr)
        sys.exit(1)
