"""Experiments for the Robotnik ROS 2 Jazzy simulation."""
import itertools
import json
import math
import re
import shutil
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

# Simulation-world metres. The two routes start in the station access lane.
SPAWNS = {"robot": (-19., 6.), "robot_2": (-19., 4.)}
SPEEDS = {"robot": 0.5, "robot_2": 0.25}
CAPABILITIES = {"robot": {"rgb", "visit"}, "robot_2": {"lidar", "visit"}}
TASKS = [("cabinet_photo", "rgb", (-16., 6.)),
         ("aisle_scan", "lidar", (-16., 4.)),
         ("access_check", "visit", (-14., 6.))]


def allocate(tasks):
    """Enumerate feasible routes for this small batch, minimize latest arrival."""
    best = None
    for sequence in itertools.permutations(tasks):
        for cut in range(len(tasks) + 1):
            routes = dict(zip(SPAWNS, (sequence[:cut], sequence[cut:])))
            times = []
            for robot, route in routes.items():
                if any(skill not in CAPABILITIES[robot] for _, skill, _ in route):
                    break
                pos, length = SPAWNS[robot], 0.
                for _, _, dest in route:
                    length += math.dist(pos, dest)
                    pos = dest
                times.append(length / SPEEDS[robot])
            else:
                score = max(times), sum(times)
                if best is None or score < best[0]:
                    best = score, routes
    if best is None:
        raise ValueError("No feasible assignment")
    return best[1]


def overlay(root, robot, get_share):
    """Private launch/config copies allow both stacks to use their own frames."""
    for suffix in ("bringup", "localization", "navigation"):
        pkg = "robotnik_simulation_" + suffix
        share = root / "share"
        out = share / pkg
        shutil.copytree(get_share(pkg), out)
        marker = share / "ament_index/resource_index/packages" / pkg
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()
        for p in out.rglob("*"):
            if p.suffix not in (".py", ".yaml"):
                continue
            s = p.read_text().replace("/robot/", "/" + robot + "/")
            s = re.sub(r"\brobot_(map|odom|base_link|base_footprint)\b", robot + r"_\1", s)
            if p.name == "laser_filters.launch.py":
                s = s.replace("name='pointcloud_to_laserscan',", f"name='pointcloud_to_laserscan', namespace='{robot}',")
            if p.name == "controller_server.yaml":
                s = re.sub(r"(\b(?:max_vel_x|max_speed_xy): )\d+\.\d+", lambda m: m[1]+str(SPEEDS[robot]), s)
            if p.name=="waypoint_follower.yaml":
                s=s.replace("stop_on_failure: false","stop_on_failure: true")
            p.write_text(s)


def actor_crossing(world, model):
    # A repeatable encounter across the first patrol leg. Keep the original world assets.
    doc = ET.parse(world)
    worker = next(i for i in doc.findall(".//world/include") if i.findtext("name") == "station_worker_actor")
    worker.find("pose").text = "-14 6 0 0 0 0"
    doc.write(world)
    doc = ET.parse(model)
    for element, path in (("skin", "SKIN_man_green_shirt.dae"), ("animation", "ANIMATION_walking.dae")):
        local = Path("/opt/rb-actor") / path
        if local.is_file():
            doc.find(".//actor/" + element + "/filename").text = str(local)
    track = doc.find(".//trajectory")
    for wp in list(track):
        track.remove(wp)
    for sec, y, yaw in [(0,-5,1.57),(8,-5,1.57),(18,0,1.57),(22,0,1.57),
                        (32,5,1.57),(40,5,-1.57),(60,-5,-1.57)]:
        wp = ET.SubElement(track, "waypoint")
        ET.SubElement(wp,"time").text = str(sec)
        ET.SubElement(wp,"pose").text = f"0 {y} 1 0 0 {yaw}"
    doc.write(model)


def run(phase):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from nav2_msgs.action import NavigateToPose
    from rbwatcher_behaviors.action import ExecuteBehaviorTree
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, TransformListener, TransformException
    from rclpy.time import Time
    from rclpy.parameter import Parameter
    rclpy.init()
    node = rclpy.create_node("inspection_experiment", parameter_overrides=[Parameter("use_sim_time",value=True)])
    tf = Buffer()
    listener = TransformListener(tf, node)
    robots = list(SPAWNS) if phase == 2 else ["robot"]
    maps, frames, sensors, goals = set(), {}, {}, []
    status = {"event":"waiting", "seen":False, "stop_since":None, "cancelled":False, "tracking":False}
    start = time.monotonic()

    def log(event, **details):
        print(json.dumps(dict(event=event, seconds=round(time.monotonic()-start,2), **details), ensure_ascii=False), flush=True)

    def until(condition, limit, label):
        deadline = time.monotonic()+limit
        while rclpy.ok():
            result = condition()
            if result:
                return result
            if time.monotonic() >= deadline:
                raise RuntimeError("Timed out: "+label)
            rclpy.spin_once(node,timeout_sec=0.1)
        raise RuntimeError("ROS stopped")

    def position(robot):
        try:
            t=tf.lookup_transform(robot+"_map",robot+"_base_link",Time()).transform
        except TransformException:
            return None
        q=t.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return t.translation.x,t.translation.y,yaw

    def pose(robot, destination):
        x,y,yaw=frames[robot]
        dx,dy=(b-a for a,b in zip(SPAWNS[robot],destination))
        p=PoseStamped()
        p.header.frame_id=robot+"_map"
        p.pose.position.x=x+dx*math.cos(yaw)-dy*math.sin(yaw)
        p.pose.position.y=y+dx*math.sin(yaw)+dy*math.cos(yaw)
        p.pose.orientation.z=math.sin(yaw/2)
        p.pose.orientation.w=math.cos(yaw/2)
        return p

    def detect(msg):
        if msg.data != status["seen"]:
            log("camera_detection",detected=msg.data)
        status["seen"]=msg.data
        if msg.data and status["event"] in ("moving","cleared"):
            status.update(event="detected",stop_since=None,cancelled=False,tracking=False)
        if not msg.data and status["event"]=="stopped":
            status["event"]="cleared"
            log("person_cleared")

    def motion(msg):
        v=msg.twist.twist
        moving=math.hypot(v.linear.x,v.linear.y)>0.04 or abs(v.angular.z)>0.08
        sec=msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        e=status["event"]
        if moving and e in ("waiting","cleared"):
            status["event"]="moving" if e=="waiting" else "resumed"
            log(status["event"])
        elif e=="detected":
            if not status["seen"]:
                status["event"]="moving"
            elif moving:
                status["stop_since"]=None
            elif status["stop_since"] is None:
                status["stop_since"]=sec
            elif sec-status["stop_since"]>=0.5 and status["cancelled"] and status["tracking"]:
                status["event"]="stopped"
                log("patrol_paused")

    def action_status(msg,kind):
        if status["event"]!="detected":
            return
        for item in msg.status_list:
            uid=bytes(item.goal_info.goal_id.uuid)
            if kind=="cancelled" and item.status==GoalStatus.STATUS_CANCELED and uid not in old_cancels:
                status[kind]=True
            if kind=="tracking" and item.status==GoalStatus.STATUS_EXECUTING:
                status[kind]=True

    old_cancels=set()
    def follow_status(msg):
        action_status(msg,"cancelled")
        old_cancels.update(bytes(i.goal_info.goal_id.uuid) for i in msg.status_list if i.status==GoalStatus.STATUS_CANCELED)

    latched=QoSProfile(depth=5,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def sensor(robot,kind,msg):
        if len(msg.data):
            sensors[robot,kind]=(time.monotonic(), msg.header.stamp.sec, msg.header.stamp.nanosec)
    for r in robots:
        node.create_subscription(OccupancyGrid,f"/{r}/map",lambda m,r=r: maps.add(r) if m.info.width and m.header.frame_id==r+"_map" else None,latched)
    if phase==1:
        node.create_subscription(Bool,"/person_detector/detected",detect,10)
        node.create_subscription(Odometry,"/robot/robotnik_base_control/odom",motion,qos_profile_sensor_data)
        node.create_subscription(GoalStatusArray,"/robot/follow_waypoints/_action/status",follow_status,latched)
        node.create_subscription(GoalStatusArray,"/ptz_tracker/start_tracking/_action/status",lambda m:action_status(m,"tracking"),latched)
    else:
        node.create_subscription(Image,"/robot/front_rgbd_camera/color/image_raw",lambda m:sensor("robot","rgb",m),qos_profile_sensor_data)
        node.create_subscription(PointCloud2,"/robot_2/top_laser/points",lambda m:sensor("robot_2","lidar",m),qos_profile_sensor_data)
    try:
        for r in robots:
            frames[r]=until(lambda:r in maps and position(r),240,r+" SLAM map and TF")
            log("slam_ready",robot=r,pose=frames[r])
            for component in (["bt_navigator", "waypoint_follower"] if phase==1 else ["bt_navigator"]):
                state=node.create_client(GetState, f"/{r}/{component}/get_state")
                until(state.service_is_ready,120,component+" lifecycle service")
                def active():
                    f=state.call_async(GetState.Request())
                    until(f.done,8,component+" state")
                    if f.result().current_state.label=="active":
                        return True
                    time.sleep(0.4)
                    return False
                until(active,120,component+" activation")
        if phase==1:
            client=ActionClient(node,ExecuteBehaviorTree,"/execute_behavior_tree")
            until(client.server_is_ready,90,"behavior tree server")
            g=ExecuteBehaviorTree.Goal()
            g.target_waypoints=[pose("robot",pt) for pt in [(-16.,6.),(-17.,6.),(-16.,6.)]]
            g.waypoint_loops=1
            g.tree_path="config/default_tree.xml"
            future=client.send_goal_async(g)
            until(future.done,30,"mission acceptance")
            handle=future.result()
            if not handle.accepted: raise RuntimeError("Patrol rejected")
            goals.append(handle)
            future=handle.get_result_async()
            until(future.done,600,"patrol result")
            result=future.result()
            last=g.target_waypoints[-1].pose.position
            observed=until(lambda:position("robot"),5,"final patrol position")
            error=math.dist(observed[:2],(last.x,last.y))
            log("patrol_result",nav_status=result.status,arrival_error_m=round(error,3),event_state=status["event"])
            if result.status!=GoalStatus.STATUS_SUCCEEDED or not result.result.success or status["event"]!="resumed" or error>0.35:
                raise RuntimeError(f"Patrol status={result.status}, observed event={status['event']}")
        else:
            routes=allocate(TASKS)
            log("allocation",routes=routes,speeds_mps=SPEEDS)
            clients={r:ActionClient(node,NavigateToPose,f"/{r}/navigate_to_pose") for r in robots}
            for r in robots: until(clients[r].server_is_ready,90,r+" Nav2 server")
            pending={r:list(routes[r]) for r in robots}
            while any(pending.values()):
                active={}
                for r in robots:
                    if not pending[r]: continue
                    task,kind,dest=pending[r].pop(0)
                    target=pose(r,dest)
                    g=NavigateToPose.Goal(pose=target)
                    f=clients[r].send_goal_async(g)
                    until(f.done,30,"goal acceptance")
                    h=f.result()
                    if not h.accepted: raise RuntimeError(f"{r} rejected {task}")
                    goals.append(h)
                    active[r]=(task,kind,target,h.get_result_async())
                    log("dispatched",robot=r,task=task)
                for r,(task,kind,target,f) in active.items():
                    until(f.done,360,task)
                    if f.result().status!=GoalStatus.STATUS_SUCCEEDED: raise RuntimeError(task+" navigation failed")
                    loc=until(lambda:position(r),5,"arrival TF")
                    pt=target.pose.position
                    error=math.dist(loc[:2],(pt.x,pt.y))
                    if error>0.35: raise RuntimeError(f"{task} arrival error {error:.2f} m")
                    stamp=None
                    if kind!="visit":
                        arrival=node.get_clock().now().nanoseconds
                        def fresh_sample():
                            sample=sensors.get((r,kind))
                            if sample and sample[1]*10**9+sample[2]>arrival:
                                return sample
                        stamp=until(fresh_sample,45,task+" fresh sensor sample")[1:]
                    log("completed",robot=r,task=task,arrival_error_m=round(error,3),sensor_stamp=stamp)
        log("PASS",phase=phase)
    finally:
        for h in goals:
            if h.status in (GoalStatus.STATUS_ACCEPTED,GoalStatus.STATUS_EXECUTING):
                rclpy.spin_until_future_complete(node,h.cancel_goal_async(),timeout_sec=3)
        node.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    if sys.argv[1]=="overlay":
        from ament_index_python.packages import get_package_share_directory
        overlay(Path(sys.argv[2]),sys.argv[3],get_package_share_directory)
    elif sys.argv[1]=="actor":
        actor_crossing(*sys.argv[2:])
    else:
        run(int(sys.argv[1]))
