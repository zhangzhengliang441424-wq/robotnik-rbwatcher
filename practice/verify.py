"""Exercise the two interactive platform modes in fresh Gazebo worlds."""
import argparse
import csv
from decimal import Decimal
import json
import math
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
import time
from uuid import uuid4

import yaml

BASE = Path(__file__).resolve().parent
MODES = ("task8", "fleet", "dynamic", "static", "workshop")


def read_rows(path):
    with path.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def check_sample(path):
    from PIL import Image

    if path.suffix in (".png", ".jpg"):
        with Image.open(path) as image:
            if image.format != {".png": "PNG", ".jpg": "JPEG"}[path.suffix]:
                raise RuntimeError(f"照片格式异常 {path}")
            image.load()
    else:
        header, data = path.read_bytes().split(b"DATA binary\n", 1)
        count = int(re.search(rb"(?m)^POINTS (\d+)$", header)[1])
        if (count == 0 or len(data) != count * 12
                or not all(math.isfinite(x) for x, in struct.iter_unpack("<f", data))):
            raise RuntimeError(f"XYZ 点云不完整 {path}")


def read_fleet_report(report):
    expected = {"p1": ("robot", ".png"), "p2": ("robot", ".png"),
                "p3": ("robot_2", ".pcd"), "p4": ("robot_2", ".pcd")}
    found = set()
    for row in read_rows(report):
        file = report.parent / row["evidence"]
        key = file.parent.name
        if (row["state"] != "已采集" or expected.get(key) != (row["robot"], file.suffix)
                or key in found):
            raise RuntimeError(f"点位或采集结果异常 {row}")
        check_sample(file)
        found.add(key)
    if found != set(expected):
        raise RuntimeError(f"未采齐四点 {found}")


def check_equipment_patrol(directory):
    points = yaml.safe_load((directory / "route.yaml").read_text())["points"]
    rows = read_rows(directory / "photos.csv")
    if not points or len(rows) != len(points):
        raise ValueError("照片索引与路线点数不符")
    previous_stamp = -1
    photos = set()
    for index, (point, row) in enumerate(zip(points, rows), 1):
        path = directory / row["photo"]
        x, y = float(row["actual_x"]), float(row["actual_y"])
        tx, ty = point["look_at"]
        yaw_error = math.remainder(math.atan2(ty-y, tx-x) - float(row["yaw_rad"]), math.tau)
        stamp = int(row["image_stamp_ns"])
        if (row["id"] != point["id"] or int(row["order"]) != index or row["model"] != point["model"]
                or row["equipment"] != point["equipment"] or math.dist((x, y), point["xy"]) >= 0.4
                or abs(yaw_error) >= 0.30 or stamp <= previous_stamp
                or path.name != f"photo-{stamp}.png"
                or path.parent != directory / f"{index:02d}-{point['id']}"):
            raise ValueError(f"点位 {point['id']} 的位置、朝向、顺序或图像记录错误")
        if "aim_height" in point:
            yaw = float(row["yaw_rad"])
            dx = tx - (x - 0.118*math.cos(yaw))
            dy = ty - (y - 0.118*math.sin(yaw))
            pan = math.remainder(math.atan2(dy, dx)-yaw, math.tau)
            tilt = math.atan2(point["aim_height"]-0.798, math.hypot(dx, dy))
            if (row["camera"] != "/robot/top_ptz_rgbd_camera/color/image_raw"
                    or float(row["aim_height"]) != point["aim_height"]
                    or abs(math.remainder(float(row["pan_rad"])-pan, math.tau)) > 0.08
                    or abs(float(row["tilt_rad"])-tilt) > 0.08):
                raise ValueError(f"点位 {point['id']} 的云台取景方向错误")
        check_sample(path)
        photos.add(path)
        previous_stamp = stamp
    if set(directory.glob("*/*.png")) != photos:
        raise ValueError("照片与索引不一致")
    return {"points": len(points), "models": len({p["model"] for p in points}),
            "report": str(Path(directory.name) / "photos.csv")}


def verify_trial(rows, policy):
    events = [row for row in rows if row["task"] == "access_check" or row["event"] == "online"]
    expected = ["dispatch", "moving", "offline", "result", "waiting", "dispatch", "moving", "result"]
    actual = [row["event"] for row in events]
    if [event for event in actual if event not in ("trial_start", "online")] != expected:
        raise RuntimeError(f"{policy} 实验事件异常 {actual}")
    dispatches = [row for row in events if row["event"] == "dispatch"]
    results = [row for row in events if row["event"] == "result"]
    offline = next(row for row in events if row["event"] == "offline")
    online = next(row for row in events if row["event"] == "online")
    initial, assigned = (row["robot"] for row in dispatches)
    if (initial != offline["robot"] or initial != online["robot"] or initial != results[0]["robot"]
            or not results[0]["detail"].startswith("canceled") or results[1]["robot"] != assigned
            or results[1]["detail"] != "succeeded" or ((initial == assigned) != (policy == "static"))):
        raise RuntimeError(f"{policy} 改派或到达失败 {events}")
    def t(row):
        return Decimal(row["sim_s"])
    if t(online) - t(offline) < 12 or ((t(dispatches[1]) >= t(online)) != (policy == "static")):
        raise RuntimeError(f"{policy} 下线恢复时序异常 {events}")
    return {"initial_robot": initial, "final_robot": assigned,
            "wait_sim_s": float(round(t(dispatches[1]) - t(offline), 3)),
            "total_sim_s": float(round(t(results[1]) - t(dispatches[0]), 3))}


def run_case(mode, out):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from action_msgs.msg import GoalStatus
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry
    from rbwatcher_behaviors.action import ExecuteBehaviorTree
    from rosidl_runtime_py.set_message import set_message_fields
    from std_srvs.srv import SetBool, Trigger

    single_robot = mode in ("task8", "workshop")
    os.environ["RB_SIM_ODOM"] = "1" if single_robot else "0"
    subprocess.run(["bash", "/usr/local/bin/rb-workshop", "_drive"], check=True)
    out.mkdir(parents=True)
    log_dir = out / "ros"
    log_dir.mkdir()
    proc = None
    rclpy.init()
    node = rclpy.create_node("station_acceptance")
    def wait(check, seconds, label):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if proc.poll() is not None:
                raise RuntimeError(f"平台提前退出 {proc.returncode}")
            value = check()
            if value:
                return value
            rclpy.spin_once(node, timeout_sec=0.15)
        raise TimeoutError(label)

    try:
        with (out / "launch.log").open("w") as log:
            policy = "static" if mode == "static" else "dynamic"
            platform = "task8" if single_robot else "fleet"
            proc = subprocess.Popen(["ros2", "launch", "station_fleet", "platform.launch.py",
                                     "gui:=false", "rviz:=false", f"mode:={platform}", f"policy:={policy}", f"result_dir:={out}"],
                                    start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                                    env=dict(os.environ, ROS_LOG_DIR=str(log_dir)))
            print(f"{mode} 运行中，日志 {out}/launch.log", flush=True)
            def call(client, request, timeout=8):
                future = client.call_async(request)
                try:
                    wait(future.done, timeout, client.srv_name)
                except TimeoutError:
                    client.remove_pending_request(future)
                    raise
                return future.result()

            def active(state):
                try:
                    return call(state, GetState.Request(), timeout=3).current_state.label == "active"
                except TimeoutError:
                    return False

            for robot in (["robot"] if single_robot else ["robot", "robot_2"]):
                names = ("bt_navigator", "waypoint_follower") if single_robot else ("bt_navigator",)
                for name in names:
                    state = node.create_client(GetState, f"/{robot}/{name}/get_state")
                    wait(state.service_is_ready, 180, state.srv_name)
                    wait(lambda: active(state), 100, state.srv_name)
                    print(f"{robot}/{name} active", flush=True)
            if mode == "task8":
                subprocess.run(["bash", "/usr/local/bin/rb-workshop", "_task8_mission"], check=True,
                               env=dict(os.environ, RB_EVIDENCE_ROOT=str(out)))
                directory, = out.glob("equipment-patrol-*")
                check_sample(directory / "photos-preview.jpg")
                return check_equipment_patrol(directory)
            if platform == "fleet":
                service = "/fleet/patrol" if mode == "fleet" else "/fleet/trial"
                command = node.create_client(Trigger, service)
                wait(command.service_is_ready, 30, service)
                trace = wait(lambda: next(out.glob(f"{policy}-*.csv"), None), 10, "调度日志")
                def start():
                    reply = call(command, Trigger.Request())
                    if reply.success:
                        return True
                    if "尚未就绪" not in reply.message and "请等两台车" not in reply.message:
                        raise RuntimeError(reply.message)
                    time.sleep(0.6)
                    return False
                wait(start, 60, "双车定位与派发")
                if mode != "fleet":
                    def trial_ended():
                        rows = read_rows(trace)
                        results = [row for row in rows if row["event"] == "result" and row["task"] == "access_check"]
                        return rows if len(results) >= 2 and any(row["event"] == "online" for row in rows) else None
                    rows = wait(trial_ended, 180, "双车改派实验结单")
                    return dict(verify_trial(rows, policy), trace=trace.name)

                def finished():
                    for file in out.glob("patrol-*/report.csv"):
                        rows = read_rows(file)
                        if len(rows) == 4 and all(r["state"] in ("已采集", "漏检") for r in rows):
                            return file
                report = wait(finished, 360, "双车四点结单")
                read_fleet_report(report)
                inspection = node.create_client(Trigger, "/fleet/inspection")
                review = node.create_client(SetBool, "/fleet/review")
                wait(inspection.service_is_ready, 15, inspection.srv_name)
                wait(review.service_is_ready, 15, review.srv_name)
                reply = call(inspection, Trigger.Request())
                if not reply.success:
                    raise RuntimeError(reply.message)
                ticket = wait(lambda: next(out.glob("inspection-*"), None), 10, "复核工单目录")
                def ticket_stage(stage):
                    return any(row["event"] == "inspection" and row["task"] == stage
                               for row in read_rows(trace))
                wait(lambda: ticket_stage("review") or ticket_stage("closed"), 120, "一号车拍照")
                reply = call(review, SetBool.Request(data=True))
                if not reply.success:
                    raise RuntimeError(reply.message)
                wait(lambda: ticket_stage("closed"), 120, "二号车扫描并结单")
                samples = list(ticket.glob("*.png")) + list(ticket.glob("*.pcd"))
                if sorted(path.suffix for path in samples) != [".pcd", ".png"]:
                    raise RuntimeError("复核工单须包含一张照片和一份点云")
                for sample in samples:
                    check_sample(sample)
                return {"points": 4, "report": str(report.relative_to(out)),
                        "inspection_samples": sorted(str(p.relative_to(out)) for p in samples)}
            import cv2
            from cv_bridge import CvBridge
            from message_filters import Subscriber, TimeSynchronizer
            from sensor_msgs.msg import Image
            from vision_msgs.msg import Detection2DArray

            person_image = out / "person.png"
            def capture_person(frame, detections):
                if not person_image.exists() and detections.detections:
                    if not cv2.imwrite(str(person_image), CvBridge().imgmsg_to_cv2(frame, "bgr8")):
                        raise OSError(person_image)

            camera = Subscriber(node, Image, "/person_detector/image_annotated", qos_profile=qos_profile_sensor_data)
            detector = Subscriber(node, Detection2DArray, "/person_detector/detection_array", qos_profile=qos_profile_sensor_data)
            sync = TimeSynchronizer([camera, detector], 5)
            sync.registerCallback(capture_person)
            motion = []
            def odom(msg):
                t = msg.twist.twist
                moving = abs(t.linear.x) > 0.04 or abs(t.angular.z) > 0.08
                if not motion or motion[-1][1] != moving:
                    motion.append((time.time(), moving))
            node.create_subscription(Odometry, "/robot/sim_odom", odom, qos_profile_sensor_data)
            client = ActionClient(node, ExecuteBehaviorTree, "/execute_behavior_tree")
            wait(client.server_is_ready, 45, "行为树服务器")
            goal = ExecuteBehaviorTree.Goal()
            set_message_fields(goal, yaml.safe_load((BASE / "task8-goal.yaml").read_text()))
            send = client.send_goal_async(goal)
            wait(send.done, 10, "行为树接单")
            handle = send.result()
            if not handle.accepted:
                raise RuntimeError("行为树拒单")
            print("官方行为树已接单", flush=True)
            future = handle.get_result_async()
            wait(future.done, 480, "官方四点巡逻未在 480 秒内结束")
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.success:
                raise RuntimeError(f"行为树结束状态 {result.status} {result.result.error_message}")
            def inspect_logs():
                lines = (out / "launch.log").read_text(errors="replace")
                arrivals = re.findall(r"Succeeded processing waypoint (\d+)", lines)
                expected = [str(i) for i in range(len(goal.target_waypoints))] * (goal.waypoint_loops + 1)
                if arrivals[-len(expected):] != expected or "missed waypoint(s)" in lines:
                    return False
                events = [(float(t), event) for t,event in re.findall(
                    r'\[(\d+\.\d+)\] \[rbwatcher_behavior_server\]: (PTZTracker goal dispatched|FollowWaypoints goal with)', lines)]
                for (_, first),(t, track),(u, resume) in zip(events,events[1:],events[2:]):
                    if first.startswith("Follow") and track.startswith("PTZ") and resume.startswith("Follow"):
                        stopped = any(not moving and max(ts,t)+0.3 <= min(end,u)
                                      for (ts,moving),(end,_) in zip(motion,motion[1:]))
                        if stopped and person_image.exists() and any(ts>=u and moving for ts,moving in motion):
                            return {"waypoints": sorted(set(arrivals)), "arrivals": arrivals,
                                    "tracking_start": t, "resume": u, "photo": person_image.name}
                return False
            return wait(inspect_logs, 8, "须有四点到达、停车跟踪、恢复运动，且无漏点")
    finally:
        if proc is not None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            except ProcessLookupError:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("modes", nargs="*", default=list(MODES[:4]))
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if not all(m in MODES for m in args.modes):
        parser.error("modes: " + " ".join(MODES))
    if args.out:
        try:
            evidence = run_case(args.modes[0], args.out)
            summary = {"passed": True, "evidence": evidence}
        except Exception as error:
            summary = {"passed": False, "error": str(error)}
        args.out.mkdir(exist_ok=True, parents=True)
        (args.out / "result.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        print(summary, flush=True)
        sys.exit(int(not summary["passed"]))
    run = BASE / "results" / ("verify-" + uuid4().hex[:12])
    run.mkdir(parents=True)
    errors = 0
    for mode in args.modes:
        env = dict(os.environ, ROS_DOMAIN_ID=str(87 + MODES.index(mode)),
                   GZ_PARTITION=run.name + "-" + mode)
        child = subprocess.run([sys.executable, __file__, mode, "--out", str(run / mode)], env=env)
        errors += child.returncode != 0
    sys.exit(int(bool(errors)))
