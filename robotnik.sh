#!/usr/bin/env bash
set -eo pipefail

# Run from a terminal in the local Ubuntu desktop.
root=$(cd -- "$(dirname -- "$0")" && pwd)
repo=https://github.com/RobotnikAutomation/roscon2025_rbwatcher_workshop.git
image=localhost/liang-rbwatcher:jazzy
runtime_image="${image}-cyclone"
name=liang-rbwatcher
use_ros() {
    source /opt/ros/jazzy/setup.bash
    source /ws/install/setup.bash
}

configure_drive() {
        if [[ -s /opt/rb-actor/walk.dae ]]; then
            local actor_model
            actor_model="$(ros2 pkg prefix --share electrical_substation_world)/models/station_worker_actor/model.sdf"
            sed -i 's@https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae@/opt/rb-actor/walk.dae@g' "$actor_model"
        fi
        # Apply the simulation profile to the disposable container's installed files.
        python3 - \
            "$(ros2 pkg prefix --share robotnik_description)/simulators/gazebo_ignition/rbwatcher/rbwatcher_controller_params.yaml" \
            "$(ros2 pkg prefix --share robotnik_gazebo_ignition)/config/profile/rbwatcher/ros2_control.yaml" <<'DRIVE'
from pathlib import Path
import sys
import os
import yaml

manager_path, profile_path = map(Path, sys.argv[1:])
description = manager_path.parents[3]
model = description / "robots/rbwatcher/rbwatcher.urdf.xacro"
wheel = description / "urdf/wheels/rubber_wheel/rubber_wheel.urdf.xacro"
wheel_xacro = wheel.read_text()
# The simulation body controller and the physical wheel controller have separate commands.
# Reduce tire drag only when the simulation body controller is selected.
for tag, value in (("mu1", "0.9"), ("mu2", "0.5")):
    wheel_xacro = wheel_xacro.replace(
        f"<{tag}>{value}</{tag}>",
        f"<{tag}>${{0.01 if '$(optenv RB_SIM_ODOM 0)' == '1' else {value}}}</{tag}>")
wheel.write_text(wheel_xacro)
body = model.read_text()
plugin = '<gazebo><plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"><topic>/model/robot/patrol_velocity</topic></plugin></gazebo>'
body = body.replace(plugin, "")
if os.environ.get("RB_SIM_ODOM") == "1":
    body = body.replace("</robot>", plugin + "</robot>")
model.write_text(body)
manager = yaml.safe_load(manager_path.read_text())
profile = yaml.safe_load(profile_path.read_text())
controller = "robotnik_base_control"
frame = "$(var frame_prefix)"
manager["/**"]["controller_manager"]["ros__parameters"][controller]["type"] = "diff_drive_controller/DiffDriveController"
profile["/**"][controller]["ros__parameters"] = {
    "left_wheel_names": [frame + end + "_left_wheel_joint" for end in ("front", "back")],
    "right_wheel_names": [frame + end + "_right_wheel_joint" for end in ("front", "back")],
    "wheel_separation": 0.452,
    "wheel_radius": 0.11,
    "publish_rate": 50.0,
    "cmd_vel_timeout": 2.0,
    "tf_frame_prefix_enable": False,
    "odom_frame_id": frame + "odom",
    "base_frame_id": frame + "base_footprint",
    "enable_odom_tf": os.environ.get("RB_SIM_ODOM") != "1",
    "open_loop": False,
}
for path, config in ((manager_path, manager), (profile_path, profile)):
    path.write_text(yaml.safe_dump(config, explicit_start=True, sort_keys=False))
DRIVE
}

prepare_platform() {
    use_ros
    if ! ros2 pkg prefix diff_drive_controller >/dev/null 2>&1; then
        echo "运行镜像缺少双车差速控制器，请先运行 bash robotnik.sh build 更新镜像。" >&2
        exit 1
    fi
    configure_drive
    if [[ ! -s /practice/fleet_ws/install/setup.bash ||
          ! -x /practice/fleet_ws/install/station_fleet/lib/station_fleet/sim_odometry ||
          ! -r /practice/fleet_ws/install/station_fleet/share/station_fleet/config/equipment-inspection.xml ||
          ! -r /practice/fleet_ws/install/station_fleet/share/station_fleet/srv/OathCommand.srv ]]; then
        (cd /practice/fleet_ws && flock .build.lock colcon build --packages-select station_fleet --symlink-install)
    fi
    if [[ -d /opt/rb-behaviors && ( ! -x /practice/fleet_ws/install/rbwatcher_behaviors/lib/rbwatcher_behaviors/behavior_tree_action_server ||
          /opt/rb-behaviors/src/behavior_tree_action_server.cpp -nt /practice/fleet_ws/install/rbwatcher_behaviors/lib/rbwatcher_behaviors/behavior_tree_action_server ) ]]; then
        (cd /practice/fleet_ws && flock .build.lock env CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
            --base-paths /opt/rb-behaviors --packages-select rbwatcher_behaviors --cmake-args -DBUILD_TESTING=OFF)
    fi
    source /practice/fleet_ws/install/setup.bash
}

start_xvfb() {
    [[ "${RB_HEADLESS:-}" == 1 ]] || return 0
    if ! command -v Xvfb >/dev/null; then
        echo "无头相机渲染需要 Xvfb，请重建运行镜像。" >&2
        exit 1
    fi
    export DISPLAY=:91
    rm -f /tmp/.X91-lock /tmp/.X11-unix/X91
    Xvfb "$DISPLAY" -screen 0 1280x720x24 -nolisten tcp &
    local xvfb_pid=$! i
    for ((i=0; i<50; i++)); do
        [[ -S /tmp/.X11-unix/X91 ]] && return 0
        kill -0 "$xvfb_pid" 2>/dev/null || { echo "Xvfb 启动失败。" >&2; exit 1; }
        sleep .1
    done
    echo "等待 Xvfb 就绪超时。" >&2
    exit 1
}

# These actions run only inside the dedicated simulation container.
case ${1:-} in
    _drive) use_ros; configure_drive; exit ;;
    _platform)
        if [[ "$RB_MODE" == task8 ]]; then export RB_SIM_ODOM=1; fi
        start_xvfb
        prepare_platform
        if [[ -d /opt/rb-px4/models ]]; then
            export GZ_SIM_RESOURCE_PATH="/opt/rb-px4/models:${GZ_SIM_RESOURCE_PATH:-}"
        fi
        mkdir -p /practice/results
        session=$(mktemp -d "/practice/results/session-${RB_MODE}-XXXXXXXX")
        # A mapped root and the host operator can have different UIDs.
        # Keep session directories private and let the host validate sensor files.
        chown --reference=/practice/results "$session"
        umask 022
        export ROS_LOG_DIR="$session/ros"
        mkdir "$ROS_LOG_DIR"
        echo "运行记录 $session"
        shift
        exec > >(tee -a "$session/launch.log") 2>&1
        exec ros2 launch station_fleet platform.launch.py "$@" "mode:=$RB_MODE" "result_dir:=$session" ;;
    _fleet_console|_platform_status|_task8_mission)
        use_ros
        source /practice/fleet_ws/install/setup.bash
        case "$1" in
            _fleet_console) exec ros2 run station_fleet console ;;
            _platform_status)
                if [[ "$RB_MODE" == fleet ]]; then
                    exec timeout 10 ros2 service call /fleet/status std_srvs/srv/Trigger '{}'
                fi
                timeout 10 ros2 lifecycle get /robot/bt_navigator
                timeout 10 ros2 lifecycle get /robot/waypoint_follower
                exec timeout 10 ros2 action info /execute_behavior_tree ;;
            _task8_mission)
                shift
                deadline=$((SECONDS + 180))
                for node in bt_navigator waypoint_follower; do
                    next_update=$((SECONDS + 10))
                    until timeout 6 ros2 lifecycle get "/robot/$node" 2>/dev/null | grep -q '^active '; do
                        if (( SECONDS >= deadline )); then
                            echo "等待导航节点 $node 超时。请查看 bash robotnik.sh logs task8。" >&2
                            exit 1
                        fi
                        if (( SECONDS >= next_update )); then
                            echo "仿真正在初始化，等待导航节点 $node 就绪…"
                            next_update=$((SECONDS + 10))
                        fi
                        sleep 2
                    done
                done
                echo "导航已就绪，正在提交案例八的任务。"
                if [[ "${1:-}" != --workshop ]]; then
                    exec flock -n -E 75 /tmp/rb-equipment-patrol.lock python3 /practice/fleet_ws/src/station_fleet/scripts/equipment_patrol "$@"
                fi
                exec flock -n -E 75 /tmp/rb-equipment-patrol.lock ros2 action send_goal --feedback /execute_behavior_tree \
                    rbwatcher_behaviors/action/ExecuteBehaviorTree "$(< /practice/task8-goal.yaml)" ;;
        esac ;;
    _verify)
        start_xvfb
        prepare_platform
        shift
        exec python3 /practice/verify.py "$@" ;;
    _build_deps)
        source /opt/ros/jazzy/setup.bash
        apt-get update
        arch=$(dpkg --print-architecture)
        debs=()
        keys=()
        while IFS= read -r -d '' file; do
            a=$(dpkg-deb -f "$file" Architecture)
            [[ "$a" == "$arch" || "$a" == all ]] || continue
            debs+=("$file")
            pkg=$(dpkg-deb -f "$file" Package)
            key=${pkg#ros-jazzy-}
            keys+=("${key//-/_}")
        done < <(find /ws/src -type f -name '*ros-jazzy-robotnik*.deb' -print0)
        (( ${#debs[@]} )) || { echo "Missing Robotnik packages for $arch"; exit 1; }
        # configure_drive uses this plugin even when the upstream workshop omits it.
        apt-get install -y ros-jazzy-diff-drive-controller "${debs[@]}"
        if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi
        rosdep update --rosdistro jazzy
        packages=$(colcon list --base-paths src --paths-only)
        test -n "$packages"
        mapfile -t paths <<< "$packages"
        rosdep install --from-paths "${paths[@]}" --ignore-src --rosdistro jazzy -y --skip-keys "${keys[*]}"
        rm -rf /var/lib/apt/lists/*
        exit ;;
    _compile)
        source /opt/ros/jazzy/setup.bash
        MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
        source install/setup.bash
        ros2 pkg prefix diff_drive_controller >/dev/null
        test -s "$(ros2 pkg prefix --share electrical_substation_world)/worlds/electrical_substation.world"
        test -s "$(ros2 pkg prefix --share rbwatcher_behaviors)/config/default_tree.xml"
        for launch in robotnik_gazebo_ignition/launch/{spawn_world,spawn_robot}.launch.py \
            robotnik_simulation_bringup/launch/laser_filters.launch.py \
            robotnik_simulation_localization/launch/localization.launch.py \
            robotnik_simulation_navigation/launch/navigation.launch.py \
            rbwatcher_behaviors/launch/behavior_tree_action_server.launch.py \
            ptz_tracker/launch/ptz_tracker.launch.py simple_person_detector/launch/simple_person_detector.launch.py; do
            test -s "$(ros2 pkg prefix --share "${launch%%/*}")/${launch#*/}"
        done
        exit ;;
    _manual)
        use_ros
        configure_drive
        # The first and subsequent interactive terminals use the same ROS overlay.
        cat >> /root/.bashrc <<'RC'
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
if [[ -r /practice/fleet_ws/install/setup.bash ]]; then source /practice/fleet_ws/install/setup.bash; fi
PS1="(${RB_LAB_NAME:-rb-lab}) \w $ "
RC
        exec /bin/bash -i ;;
    _bringup)
        start_xvfb
        use_ros
        configure_drive
        declare -a jobs=()
        cleanup() {
            if (( ${#jobs[@]} )); then
                kill -INT "${jobs[@]}" 2>/dev/null || true
            fi
        }
        trap cleanup EXIT
        trap 'exit 130' INT TERM
        launch() {
            ros2 launch "$@" &
            jobs+=("$!")
        }
        world="$(ros2 pkg prefix --share electrical_substation_world)/worlds/electrical_substation.world"
        phase=${3:-0}
        if [[ "$phase" == 1 ]]; then
            actor_dir="$(ros2 pkg prefix --share electrical_substation_world)/models/station_worker_actor"
            python3 /opt/rb-experiment.py actor "$world" "$actor_dir/model.sdf"
        fi
        launch robotnik_gazebo_ignition spawn_world.launch.py "world_path:=$world" "gui:=${2:-true}"
        # Gazebo transport exposes the create service once the world is ready.
        ready=false
        for ((i=0; i<120; i++)); do
            kill -0 "${jobs[0]}" || { echo "Gazebo exited before loading the world."; exit 1; }
            if timeout 4 gz service -l | grep -E '^/world/[^/]+/create$' >/dev/null; then ready=true; break; fi
            sleep 1
        done
        "$ready" || { echo "Timed out waiting for the Gazebo world creation service."; exit 1; }
        launch robotnik_gazebo_ignition spawn_robot.launch.py robot:=rbwatcher x:=-19 y:=6 "run_rviz:=${2:-true}"
        if [[ "$phase" != 0 ]]; then
            simulation_stack() {
                local robot=$1 overlay
                overlay=$(mktemp -d)
                python3 /opt/rb-experiment.py overlay "$overlay" "$robot"
                # Set the package search path for each launch process separately.
                AMENT_PREFIX_PATH="$overlay:$AMENT_PREFIX_PATH" launch robotnik_simulation_bringup laser_filters.launch.py
                AMENT_PREFIX_PATH="$overlay:$AMENT_PREFIX_PATH" launch robotnik_simulation_localization localization.launch.py "robot_id:=$robot" run_mapping:=true
                AMENT_PREFIX_PATH="$overlay:$AMENT_PREFIX_PATH" launch robotnik_simulation_navigation navigation.launch.py "robot_id:=$robot"
            }
            simulation_stack robot
            if [[ "$phase" == 2 ]]; then
                launch robotnik_gazebo_ignition spawn_robot.launch.py robot:=rbwatcher x:=-19 y:=4 robot_id:=robot_2 run_rviz:=false
                simulation_stack robot_2
            else
                launch simple_person_detector simple_person_detector.launch.py
                launch ptz_tracker ptz_tracker.launch.py
                launch rbwatcher_behaviors behavior_tree_action_server.launch.py
            fi
            python3 -u /opt/rb-experiment.py "$phase"
            exit
        fi
        launch robotnik_simulation_bringup laser_filters.launch.py
        launch robotnik_simulation_localization localization.launch.py
        launch robotnik_simulation_navigation navigation.launch.py
        launch simple_person_detector simple_person_detector.launch.py
        launch ptz_tracker ptz_tracker.launch.py
        launch rbwatcher_behaviors behavior_tree_action_server.launch.py
        wait -n
        echo "A simulation launch process exited. Inspect the preceding ROS log."
        exit 1 ;;
    _check)
        use_ros
        timeout 60 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock >/dev/null
        echo "PASS Gazebo clock"
        timeout 90 ros2 topic echo --once --qos-reliability best_effort /robot/robotnik_base_control/odom nav_msgs/msg/Odometry >/dev/null
        echo "PASS robot odometry"
        for action in /robot/follow_waypoints /ptz_tracker/start_tracking /execute_behavior_tree; do
            ros2 action info "$action" | grep -Eq 'Action servers: [1-9][0-9]*' || { echo "Missing action server: $action"; exit 1; }
            echo "PASS $action"
        done
        exit ;;
    _patrol)
        use_ros
        tree="$(ros2 pkg prefix --share rbwatcher_behaviors)/config/default_tree.xml"
        test -s "$tree"
        goal=$(python3 - "$tree" <<'PY'
import json
import sys
points = [(0, 0, 0, 1), (6, 0, -.7071, .7071), (6, -6, -.7071, .7071), (0, -6, -.7071, .7071)]
poses = []
for x, y, z, w in points:
    poses.append(dict(header=dict(frame_id="robot_map"), pose=dict(
        position=dict(x=x, y=y), orientation=dict(z=z, w=w))))
print(json.dumps(dict(target_waypoints=poses, waypoint_loops=1, waypoint_start_index=0,
                      tree_xml="", tree_path=sys.argv[1])))
PY
)
        exec ros2 action send_goal --feedback /execute_behavior_tree rbwatcher_behaviors/action/ExecuteBehaviorTree "$goal" ;;
    _second)
        use_ros
        exec ros2 launch robotnik_gazebo_ignition spawn_robot.launch.py robot:=rbwatcher x:=-19 y:=4 robot_id:=robot_2 run_rviz:=false ;;
esac

engine() {
    if command -v podman >/dev/null; then runner=podman
    elif command -v docker >/dev/null; then runner=docker
    else
        echo "缺少容器引擎。请在 Ubuntu 桌面终端执行本脚本的 install 命令。" >&2
        return 1
    fi
}
fetch_source() {
    local src="$root/src/workshop" tmp
    mkdir -p "$root/src"
    if [[ ! -d "$src/.git" ]]; then
        tmp=$(mktemp -d "$root/src/clone.XXXXXXXX")
        if git clone --branch jazzy-devel --single-branch "$repo" "$tmp"; then
            git -C "$tmp" checkout --detach 9ef92fb7e652293c9c66a713c4d937700023ea96
            mv -T "$tmp" "$src"
        else
            rmdir "$tmp" 2>/dev/null || true
            return 1
        fi
    fi
    [[ "$(git -C "$src" remote get-url origin)" == "$repo" ]] || { echo "src/workshop 指向其他仓库。"; return 1; }
    git -C "$src" submodule update --init --recursive --jobs 3
    local module patch
    for module in rbwatcher_behaviors simple_person_detector; do
        patch="$root/patches/workshop/$module.patch"
        if git -C "$src/src/$module" apply --reverse --check "$patch" 2>/dev/null; then
            continue
        fi
        git -C "$src/src/$module" apply --check "$patch" || {
            echo "工作区与补丁不匹配，已保留现有文件。请检查 $module" >&2
            return 1
        }
        git -C "$src/src/$module" apply "$patch"
    done
}
# Only disposable download steps may see an explicitly supplied public CA bundle.
download_options() {
    download_args=()
    [[ -n "${RB_BUILD_CA:-}" ]] || return 0
    local bundle
    bundle=$(realpath -e -- "$RB_BUILD_CA")
    [[ -f "$bundle" && -s "$bundle" ]] || { echo "找不到构建用公共 CA 文件。" >&2; return 1; }
    download_args=(-v "$bundle:/run/rb-build-ca.pem:ro" -e SSL_CERT_FILE=/run/rb-build-ca.pem
                   -e PIP_CERT=/run/rb-build-ca.pem -e GIT_SSL_CAINFO=/run/rb-build-ca.pem
                   -e CURL_CA_BUNDLE=/run/rb-build-ca.pem -e REQUESTS_CA_BUNDLE=/run/rb-build-ca.pem)
}
build() {
    engine
    fetch_source
    local ctx="$root/.build-context"
    mkdir -p "$ctx"
    cp "${BASH_SOURCE[0]}" "$ctx/robotnik.sh"
    local -a options=()
    local files="$root/containers" storage=
    if [[ "$runner" == docker ]]; then
        storage=$("$runner" info --format '{{.Driver}}')
    fi
    if [[ "$runner" == docker && ( "$storage" == vfs || -n "${RB_BUILD_CA:-}" ) ]]; then
        # Keep the desktop base for ordinary Docker builds with a private CA.
        # VFS instead installs the required tools on ROS Core in a single layer.
        if [[ "$storage" == vfs ]]; then
            options+=(--build-arg ROS_IMAGE=docker.io/library/ros:jazzy-ros-core)
        fi
        if [[ -n "${RB_BUILD_CA:-}" ]]; then
            [[ -f "$RB_BUILD_CA" && -s "$RB_BUILD_CA" ]] || { echo "找不到构建用公共 CA 文件。" >&2; return 1; }
            options+=(--secret "id=build_ca,src=$RB_BUILD_CA")
        fi
        DOCKER_BUILDKIT=1 "$runner" build "${options[@]}" -t "$image" -t "$runtime_image" -f "$files/WorkshopVfs.Containerfile" "$root"
    else
        "$runner" build -t "$image" -f "$files/Workshop.Containerfile" "$root"
        if "$runner" image inspect "$runtime_image" >/dev/null 2>&1; then
            build_runtime --refresh
        fi
    fi
    git -C "$root/src/workshop" rev-parse HEAD > "$root/logs/upstream-commit.txt"
    git -C "$root/src/workshop" submodule status --recursive >> "$root/logs/upstream-commit.txt"
}
build_runtime() {
    if [[ ${1:-} != --refresh ]] && "$runner" image inspect "$runtime_image" >/dev/null 2>&1; then
        return 0
    fi
    mkdir -p "$root/.build-context"
    if [[ "$runner" == docker ]] && [[ "$("$runner" image inspect \
            --format '{{ index .Config.Labels "org.robotnik.oath.cyclone" }}' "$image" 2>/dev/null)" == 1 ]]; then
        "$runner" tag "$image" "$runtime_image"
    else
        "$runner" build -t "$runtime_image" --build-arg "BASE_IMAGE=$image" \
            -f "$root/containers/Cyclone.Containerfile" "$root/.build-context"
    fi
}
build_gazebo_px4() (
    engine
    local target="$root/.run/px4-gazebo" code="$root/practice/drone" stage
    local -a download_args
    exec 9>"$root/.run/px4-gazebo.lock"
    flock -n 9 || { echo "另一项 PX4 构建正在进行。" >&2; return 1; }
    # Host assets, image tags and the PX4 package have independent lifetimes.
    if ! "$runner" image inspect "$image" >/dev/null 2>&1; then
        build
    elif [[ ! -f "$root/src/workshop/src/rbwatcher_behaviors/package.xml" ||
            ! -f "$root/src/workshop/src/simple_person_detector/simple_person_detector/detector_node.py" ]]; then
        fetch_source
    fi
    build_runtime
    worker_asset
    if [[ -d "$target" ]] && python3 "$code/gazebo/runtime.py" "$target"; then
        echo "已有 Gazebo 飞控 $target"
        return
    fi
    # Never combine two PX4 builds or replace the last package with a failed build.
    stage=$(mktemp -d "$root/.run/px4-build.XXXXXXXX")
    echo "正在准备 PX4 仿真包 $stage"
    mkdir "$stage/new"
    download_options
    "$runner" run --rm --init "${download_args[@]}" --entrypoint /bin/bash \
        -v "$code/gazebo/build.sh:/build-px4.sh:ro" -v "$code/px4-revisions.txt:/px4-revisions.txt:ro" \
        -v "$stage/new:/opt/rb-px4" -e OATH_BUILD_JOBS="${OATH_BUILD_JOBS:-2}" "$runtime_image" /build-px4.sh
    python3 "$code/gazebo/runtime.py" "$stage/new"
    if [[ -e "$target" || -L "$target" ]]; then
        mv -T -- "$target" "$stage/previous"
        echo "上一版仿真包已保留在 $stage/previous"
    fi
    mv -T -- "$stage/new" "$target"
    rmdir "$stage" 2>/dev/null || true
)
worker_asset() (
    local mesh="$root/.run/workshop-actor.dae" download
    [[ -s "$mesh" ]] && return
    mkdir -p -m 700 "$root/.run"
    download=$(mktemp "$root/.run/workshop-actor.XXXXXXXX")
    trap 'rm -f -- "$download"' EXIT
    local -a download_args fetch=(curl)
    if command -v curl >/dev/null; then
        if [[ -n "${RB_BUILD_CA:-}" ]]; then fetch+=(--cacert "$RB_BUILD_CA"); fi
    else
        download_options
        fetch=("$runner" run --rm "${download_args[@]}" --entrypoint curl "$image")
    fi
    "${fetch[@]}" -fsSL --retry 2 --max-time 300 \
        'https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae' > "$download"
    test "$(wc -c < "$download")" -gt 100000
    mv -- "$download" "$mesh"
)
start_sim() (
    engine
    if [[ "$1" == platform && "$("$runner" inspect --format '{{.State.Running}}' "rb-$2" 2>/dev/null)" == true ]]; then
        echo "rb-$2 已运行。可用 status、logs 或 stop 管理。"
        return
    fi
    local gui=true
    local domain=42
    local -a opts=(-v "$root/robotnik.sh:/usr/local/bin/rb-workshop:ro")
    local phase=0
    local -a entry=(_bringup)
    local run_image="$image" mode cookie=
    if [[ "$1" != platform && "$1" != verify && "$1" != shell ]]; then opts+=(-w /ws); fi
    if [[ "$1" == platform || "$1" == verify || ( "$1" == shell && -n "${2:-}" ) ]]; then
        build_runtime
        run_image="$runtime_image"
        opts+=(-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
               -e 'CYCLONEDDS_URI=<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')
    fi
    if [[ "$1" == verify || "$1" == platform || ( "$1" == shell && -n "${2:-}" ) ]]; then
        local cjk_font=/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
        if [[ -r "$cjk_font" ]]; then
            opts+=(-v "$cjk_font:$cjk_font:ro")
        fi
        if [[ -d "$root/src/workshop/src/rbwatcher_behaviors" ]]; then
            opts+=(-v "$root/src/workshop/src/rbwatcher_behaviors:/opt/rb-behaviors:ro")
        fi
        worker_asset
        opts+=(-v "$root/.run/workshop-actor.dae:/opt/rb-actor/walk.dae:ro")
        local detector="$root/src/workshop/src/simple_person_detector/simple_person_detector/detector_node.py"
        if [[ -f "$detector" ]]; then
            opts+=(-v "$detector:/ws/install/simple_person_detector/lib/python3.12/site-packages/simple_person_detector/detector_node.py:ro")
        fi
    fi
    if [[ "$1" == platform ]]; then
        mode=$2
        name=rb-$mode
        case "$mode" in task8) domain=43 ;; fleet) domain=44 ;; esac
        opts+=(-d -v "$root/practice:/practice" -w /practice -e "RB_MODE=$mode" -e "GZ_PARTITION=$name")
        if [[ "$mode" == fleet && -n "${RB_TRIAL_TOKEN:-}" ]]; then
            [[ "$RB_TRIAL_TOKEN" =~ ^[0-9a-f]{32}$ ]] || { echo "实验编号无效" >&2; exit 2; }
            opts+=(--label "org.robotnik.oath.trial=$RB_TRIAL_TOKEN")
        fi
        if [[ " ${*:3} " == *" px4:=true "* ]]; then
            python3 "$root/practice/drone/gazebo/runtime.py" "$root/.run/px4-gazebo" || {
                echo '请先运行 bash robotnik.sh drone setup。' >&2
                exit 1
            }
            opts+=(-v "$root/.run/px4-gazebo:/opt/rb-px4:ro")
        fi
        entry=(_platform "${@:3}")
    fi
    if [[ "$1" == verify ]]; then
        name=rb-verify
        opts+=(-v "$root/practice:/practice" -w /practice)
        entry=(_verify "${@:2}")
    fi
    if [[ "$1" == shell ]]; then
        name=rb-lab
        case ${2:-} in
            task8) name=rb-task8; domain=43 ;;
            fleet) name=rb-fleet; domain=44 ;;
            "") ;;
            *) echo "用法: bash robotnik.sh shell [task8|fleet]" >&2; return 2 ;;
        esac
        if [[ "$("$runner" inspect --format '{{.State.Running}}' "$name" 2>/dev/null)" == true ]]; then
            "$runner" exec -it "$name" bash
            return
        fi
        mkdir -p "$root/practice"
        opts+=(-it -v "$root/practice:/practice" -w /practice -e "RB_LAB_NAME=$name")
        if [[ -n "${2:-}" ]]; then opts+=(-e "RB_MODE=$2" -e "GZ_PARTITION=$name"); fi
        entry=(_manual)
    fi
    if [[ "$1" == phase1 || "$1" == phase2 ]]; then
        phase=${1#phase}
        opts+=(-v "$root/experiment.py:/opt/rb-experiment.py:ro")
    fi
    if [[ ( "$1" == platform && " $* " == *" gui:=false "* && " $* " == *" rviz:=false "* ) || "$1" == verify || "$1" == headless ]]; then
        gui=false
        opts+=(-e RB_HEADLESS=1)
    else
        : "${DISPLAY:?请在 Ubuntu 桌面终端运行，或使用 headless 模式}"
        mkdir -p -m 700 "$root/.run"
        cookie=$(mktemp "$root/.run/xauth.XXXXXXXX")
        trap 'rm -f -- "$cookie"' EXIT
        # Grant this container the current display cookie, without changing X server access rules.
        xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$cookie" nmerge -
        [[ -s "$cookie" ]] || { echo "无法获取当前桌面 X11 凭据。"; return 1; }
        opts+=(-e DISPLAY -e XAUTHORITY=/tmp/rb.xauth -v "$cookie:/tmp/rb.xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    fi
    if [[ "$1" == start-gpu || ( ( "$phase" != 0 || "$1" == shell || "$1" == verify || "$1" == platform ) && -c /dev/nvidia0 ) ]]; then
        local driver_dir=/usr/lib/x86_64-linux-gnu
        local egl_vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
        local device library platform
        if [[ ! -c /dev/nvidia0 || ! -c /dev/nvidiactl || ! -r "$driver_dir/libGLX_nvidia.so.0" || ! -r "$egl_vendor" ]]; then
            echo "Ubuntu 桌面终端中需要能访问 NVIDIA 设备和 OpenGL 驱动。" >&2
            return 1
        fi
        for device in /dev/nvidia0 /dev/nvidiactl /dev/nvidia-modeset /dev/nvidia-uvm /dev/dri/renderD*; do
            [[ -c "$device" ]] || continue
            opts+=(--device "$device")
        done
        if [[ "$runner" == podman ]]; then opts+=(--group-add keep-groups); fi

        # Use host NVIDIA graphics libraries that match the running kernel driver.
        for library in "$driver_dir"/lib{GLX_nvidia,EGL_nvidia,nvidia-eglcore,nvidia-glcore,nvidia-glsi,nvidia-tls,nvidia-gpucomp,nvidia-allocator,nvidia-egl-gbm,nvidia-egl-xcb,nvidia-egl-xlib}.so.*; do
            [[ -f "$library" ]] || continue
            opts+=(-v "$(readlink -f "$library"):/opt/rb-nvidia/${library##*/}:ro")
        done
        for platform in /usr/share/egl/egl_external_platform.d/{15_nvidia_gbm,20_nvidia_xcb,20_nvidia_xlib}.json; do
            [[ -f "$platform" ]] || continue
            opts+=(-v "$platform:$platform:ro")
        done
        opts+=(-v "$egl_vendor:$egl_vendor:ro" -e LD_LIBRARY_PATH=/opt/rb-nvidia \
            -e __GLX_VENDOR_LIBRARY_NAME=nvidia -e "__EGL_VENDOR_LIBRARY_FILENAMES=$egl_vendor")
        echo "启动模式：NVIDIA OpenGL"
    else
        opts+=(-e LIBGL_ALWAYS_SOFTWARE=1)
        echo "启动模式：CPU 软件渲染"
    fi
    if [[ "$1" != shell && "$1" != verify && "$1" != platform ]]; then entry+=("$gui" "$phase"); fi
    "$runner" run --rm --init --name "$name" --shm-size=1g -e "ROS_DOMAIN_ID=$domain" \
        -e QT_X11_NO_MITSHM=1 -e LOW_PERFORMANCE_SIMULATION=true \
        "${opts[@]}" "$run_image" "${entry[@]}"
    if [[ "$1" == platform ]]; then
        echo "$name 已启动。bash robotnik.sh status $mode"
    fi
)
mkdir -p "$root/logs"
case ${1:-help} in
    install)
        if ! command -v podman >/dev/null && ! command -v docker >/dev/null; then
            sudo apt-get update
            sudo apt-get install -y podman uidmap slirp4netns fuse-overlayfs catatonit
        fi
        bash "$0" build
        exec bash "$0" start ;;
    drone)
        shift
        drone_python="$root/.run/drone-env/bin/python"
        if [[ "${1:-}" == setup ]]; then
            case "${2:-}" in
                --help|-h) echo 'drone setup [--gazebo|--sitl|--host]'; exit 0 ;;
                --gazebo|--sitl|--host|"") ;;
                *) echo 'drone setup [--gazebo|--sitl|--host]' >&2; exit 2 ;;
            esac
            [[ $# -le 2 ]] || { echo '一次只选一个准备环境。' >&2; exit 2; }
            mkdir -p "$root/.run"
            [[ -x "$drone_python" ]] || python3 -m venv "$root/.run/drone-env"
            pip_args=(-r "$root/practice/drone/requirements.txt")
            if "$drone_python" -c 'import sys; raise SystemExit(0 if sys.version_info[:2] == (3, 12) else 1)'; then
                pip_args+=(-c "$root/docs/results/verification/constraints-py312.txt")
            fi
            "$drone_python" -m pip install "${pip_args[@]}"
            case "${2:-}" in
                --host) exit 0 ;;
                --sitl) exec bash "$root/practice/drone/setup_sitl.sh" ;;
                *) build_gazebo_px4; exit ;;
            esac
        fi
        if [[ ! -x "$drone_python" ]]; then
            case "${1:-}" in
                --help|-h|sites|status|setup|"") drone_python=python3 ;;
                *) echo '请先执行 bash robotnik.sh drone setup，离线核查只需 setup --host。' >&2; exit 1 ;;
            esac
        fi
        export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
        if [[ $# == 0 ]]; then set -- --help; fi
        exec "$drone_python" -m practice.drone "$@" ;;
    lab|air-demo|air-status|air-field|algorithm|test|oath-test)
        host_python="${OATH_PYTHON:-$root/.run/oath-env/bin/python}"
        [[ -x "$host_python" ]] || { echo '请先运行 bash robotnik.sh setup。' >&2; exit 1; }
        export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}" OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
        exec "$host_python" "$root/practice/oath/cli.py" "$@" ;;
    setup|oath-setup)
        if [[ "${2:-}" == --gazebo && $# == 2 ]]; then
            bash "$root/practice/oath/bootstrap.sh"
            build_gazebo_px4
        else
            exec bash "$root/practice/oath/bootstrap.sh" "${@:2}"
        fi ;;
    fetch) fetch_source ;;
    build) build 2>&1 | tee "$root/logs/build.log" ;;
    phase1|phase2)
        start_sim "$1" 2>&1 | tee "$root/logs/$1-$(date +%Y%m%d-%H%M%S).log" ;;
    shell)
        case ${2:-} in
            task8|fleet)
                engine
                start_sim platform "$2"
                "$runner" exec -it "rb-$2" bash -c 'source /practice/fleet_ws/install/setup.bash; exec bash -i' ;;
            "") start_sim shell ;;
            *) echo "用法: shell [task8|fleet]" >&2; exit 2 ;;
        esac ;;
    verify)
        shift
        for mode in "$@"; do
            case "$mode" in task8|fleet|dynamic|static|workshop) ;; *) echo "verify [task8|fleet|dynamic|static|workshop]" >&2; exit 2 ;; esac
        done
        if [[ -r /practice/verify.py && -r /opt/ros/jazzy/setup.bash ]]; then
            source /practice/fleet_ws/install/setup.bash
            exec python3 /practice/verify.py "$@"
        fi
        start_sim verify "$@" ;;
    start)
        case ${2:-} in
            task8|fleet) start_sim platform "${@:2}" ;;
            "") start_sim start 2>&1 | tee "$root/logs/simulation.log" ;;
            *) echo "用法: bash robotnik.sh start [task8|fleet] [启动参数]" >&2; exit 2 ;;
        esac ;;
    status|logs)
        engine
        case ${2:-} in task8|fleet) name="rb-$2" ;; *) echo "用法: $1 task8|fleet" >&2; exit 2 ;; esac
        if [[ "$1" == logs ]]; then
            "$runner" logs --follow "$name"
        elif [[ "$("$runner" inspect --format '{{.State.Running}}' "$name" 2>/dev/null)" == true ]]; then
            echo "$name 运行中"
            "$runner" exec "$name" bash /usr/local/bin/rb-workshop _platform_status
        else
            echo "$name 未启动"
            exit 1
        fi ;;
    mission)
        echo "正在启动或连接案例八的变电站仿真…"
        engine
        mission_flags=()
        if [[ -z "${DISPLAY:-}" ]]; then
            mission_flags=(gui:=false rviz:=false)
        fi
        start_sim platform task8 "${mission_flags[@]}"
        echo "正在等待机器人导航就绪，巡检进度会显示在此终端。"
        rc=0
        "$runner" exec -e "RB_HOST_RESULTS=$root/practice/results" rb-task8 \
            bash /usr/local/bin/rb-workshop _task8_mission "${@:2}" || rc=$?
        if (( rc == 75 )); then echo "案例 8 已有任务在运行。" >&2; fi
        exit "$rc" ;;
    mission-window)
        rc=0
        bash "$0" mission || rc=$?
        if (( rc != 0 )); then echo "案例八退出，状态码 $rc。" >&2; fi
        read -r -p '按回车关闭本窗口。' || true
        exit "$rc" ;;
    sim|sim-air|sim-gz|oath|oath-air|oath-gz)
        engine
        air_flags=()
        platform_flags=()
        if [[ "$1" == sim-gz || "$1" == oath-gz ]]; then
            air_flags=(--air-plan "$root/practice/oath/fixtures/air-gazebo.json" --gazebo-engine "$runner")
            platform_flags=(px4:=true)
        elif [[ "$1" == sim-air || "$1" == oath-air ]]; then
            air_flags=(--air-plan "$root/practice/oath/fixtures/air-sitl.json"
                       --px4-sitl "${OATH_PX4_BUILD:-$root/.run/PX4-Autopilot/build/px4_sitl_default}")
        fi
        station_seed="$root/practice/results/oath-station-roadmap-aligned"
        station_map="${OATH_MAP:-$station_seed/occupancy.npz}"
        station_sites="${OATH_SITES:-$station_seed/targets.csv}"
        station_ref="${OATH_UPSTREAM:-$root/../references/OATH_Planner}"
        station_python="${OATH_PYTHON:-$root/../references/oath-env/bin/python}"
        if [[ ( "$1" != sim && "$1" != oath ) || ( -x "$root/.run/oath-env/bin/python" &&
                ( ! -x "$station_python" || ! -e "$station_map" || ! -e "$station_sites" || ! -d "$station_ref" ) ) ]]; then
            station_map="${OATH_MAP:-$root/.run/oath/occupancy.npz}"
            station_ref="${OATH_UPSTREAM:-$root/.run/oath}"
            station_python="${OATH_PYTHON:-$root/.run/oath-env/bin/python}"
            if [[ "$1" != sim && "$1" != oath ]]; then
                station_sites="${OATH_SITES:-$root/practice/oath/fixtures/station-coop.csv}"
            else
                station_sites="${OATH_SITES:-$root/practice/oath/fixtures/station-eight.csv}"
            fi
        fi
        [[ -x "$station_python" && -r "$station_map" && -r "$station_sites" ]] || {
            echo "缺少平台 Python 环境或地图、点位文件。请先运行 bash robotnik.sh setup。" >&2
            exit 1
        }
        if [[ -z "${DISPLAY:-}" ]]; then
            platform_flags+=(gui:=false rviz:=false)
        fi
        start_sim platform fleet "${platform_flags[@]}"
        if [[ "$1" == sim-gz || "$1" == oath-gz ]] && ! "$runner" exec rb-fleet test -s /opt/rb-px4/revision; then
            echo "当前 fleet 没有加载 PX4，请先结束旧实验，再用 sim-gz 启动。" >&2
            exit 1
        fi
        "$runner" exec rb-fleet bash -ec '
            cd /practice/fleet_ws
            # A symlinked .srv appears before colcon has finished the ROS overlay.
            for ((attempt=0; attempt<180; attempt++)); do
                if [[ -s install/setup.bash && -s install/station_fleet/share/station_fleet/srv/OathCommand.srv ]]; then
                    exec 9>.build.lock
                    flock 9
                    source install/setup.bash
                    exec colcon build --symlink-install --packages-select oath_fleet_planner
                fi
                sleep 1
            done
            echo "等待 station_fleet 编译超时，请检查仿真日志。" >&2
            exit 1
        '
        station_socket_dir=$(mktemp -d "$root/practice/.oath-XXXXXXXX")
        station_socket=$(basename "$station_socket_dir")
        station_out="$root/practice/results/oath-live-$(date +%Y%m%d-%H%M%S)-${station_socket#.oath-}"
        station_truth_dir="/practice/results/$(basename "$station_out")"
        extra_args=("${@:2}")
        for ((idx=0; idx<${#extra_args[@]}; idx++)); do
            custom_out=""
            if [[ "${extra_args[$idx]}" == --out && $((idx + 1)) -lt ${#extra_args[@]} ]]; then
                custom_out="${extra_args[$((idx + 1))]}"
            elif [[ "${extra_args[$idx]}" == --out=* ]]; then
                custom_out="${extra_args[$idx]#--out=}"
            fi
            if [[ -n "$custom_out" ]]; then
                custom_out_abs=$(realpath -m -- "$custom_out")
                if [[ "$custom_out_abs" == "$root/practice/"* ]]; then
                    station_truth_dir="/practice/${custom_out_abs#"$root/practice/"}"
                fi
            fi
        done
        station_python="$(realpath "$(dirname "$station_python")")/$(basename "$station_python")"
        station_map=$(realpath "$station_map")
        station_sites=$(realpath "$station_sites")
        station_ref=$(realpath "$station_ref")
        (
            export OATH_CALLER_DIR="$PWD"
            cd "$station_socket_dir"
            exec "$station_python" "$root/practice/oath/live.py" --socket planner.sock --fleet-engine "$runner" \
                --upstream "$station_ref" --map "$station_map" --sites "$station_sites" \
                --out "$station_out" "${air_flags[@]}" "${@:2}"
        ) &
        planner_pid=$!
        cleanup_oath() {
            kill "$planner_pid" 2>/dev/null || true
            wait "$planner_pid" 2>/dev/null || true
            rm -f -- "$station_socket_dir/planner.sock"
            rmdir -- "$station_socket_dir"
        }
        trap cleanup_oath EXIT
        for ((attempt=0; attempt<900; attempt++)); do
            [[ -S "$station_socket_dir/planner.sock" ]] && break
            kill -0 "$planner_pid" 2>/dev/null || { wait "$planner_pid"; exit 1; }
            sleep .1
        done
        [[ -S "$station_socket_dir/planner.sock" ]] || { echo "调度桥接启动超时" >&2; exit 1; }
        "$runner" exec rb-fleet bash -lc '
            source /practice/fleet_ws/install/setup.bash
            if [[ "$3" == 1 ]]; then
                # live.py creates the run directory while initializing the planner.
                for ((attempt=0; attempt<300; attempt++)); do
                    [[ -d "$2" ]] && break
                    sleep .1
                done
                [[ -d "$2" ]] || exit 1
                python3 /practice/oath/amcl_pose_probe.py "$2/gazebo-poses.csv" &
                pose_pid=$!
                trap "kill $pose_pid 2>/dev/null || true; wait $pose_pid 2>/dev/null || true" EXIT
                ros2 launch oath_fleet_planner station.launch.py "socket:=$1"
            else
                exec ros2 launch oath_fleet_planner station.launch.py "socket:=$1"
            fi
        ' sim "/practice/$station_socket/planner.sock" "$station_truth_dir" "${OATH_RECORD_TRUTH:-0}" ;;
    sim-map|oath-map)
        engine
        "$runner" exec rb-fleet bash -ec '
            source /practice/fleet_ws/install/setup.bash
            [[ -n "${DISPLAY:-}" ]] || { echo "巡检地图需要图形桌面。无桌面时请用 sim-ctl select_target。" >&2; exit 1; }
            exec ros2 launch oath_fleet_planner inspection_map.launch.py
        ' ;;
    sim-ctl|oathctl)
        engine
        [[ $# -ge 2 ]] || { echo "用法: bash robotnik.sh sim-ctl 操作 [JSON]" >&2; exit 2; }
        payload=$(python3 -c 'import json,sys; print(json.dumps(dict(operation=sys.argv[1],payload_json=sys.argv[2])))' "$2" "${3:-"{}"}")
        "$runner" exec rb-fleet bash -lc '
            source /practice/fleet_ws/install/setup.bash
            exec timeout 18 ros2 service call /oath/command station_fleet/srv/OathCommand "$1"
        ' sim-ctl "$payload" ;;
    console)
        engine
        "$runner" exec -it rb-fleet bash /usr/local/bin/rb-workshop _fleet_console ;;
    start-gpu|headless) start_sim "$1" 2>&1 | tee "$root/logs/simulation.log" ;;
    check|patrol|second)
        engine
        "$runner" exec "$name" bash /usr/local/bin/rb-workshop "_$1" 2>&1 | tee "$root/logs/$1.log" ;;
    stop)
        case ${2:-} in task8|fleet) name="rb-$2" ;; "") ;; *) echo "stop [task8|fleet]" >&2; exit 2 ;; esac
        engine; "$runner" stop --time 25 "$name" ;;
    help|-h|--help)
        echo "start task8|fleet 启动仿真 | mission 单圈设备拍照巡检（--workshop 原演示） | console 打开双车操作台"
        echo "status task8|fleet 查看状态 | logs task8|fleet 跟踪日志 | stop task8|fleet 停止"
        echo "setup [--map-only|--with-oath-upstream|--sitl|--gazebo] 准备巡检环境（默认仅离线地图，无需 OATH 上游），可选编译 PX4"
        echo "lab list | inspect | plan | run | trace | check | archive | compare | batch  分步学习与批量对照（OATH 作为 practice/algorithms/ 可选插件）"
        echo "drone 独立 PX4 无人机 | drone setup 准备 | drone start 启动 | drone status 状态 | drone fly N08 仿真飞行"
        echo "test 运行离线测试 | air-demo 运行 PX4 与地面路网回放 | sim-air 独立飞控 | sim-gz 变电站双车与 PX4 共用物理场景"
        echo "algorithm install 文件.py / algorithm list 安装或列出伴随计算机程序"
        echo "air-status 查看串口遥测 | air-field 单次实机许可，参数见 --help"
        echo "sim 启动调度器和 ROS 2 适配器 | sim-ctl 操作 [JSON] 控制已启动的调度器"
        echo "sim-map 打开 RViz 巡检地图，paired 场景支持在仿真开始前选点"
        echo "兼容别名：oath-setup / oath-test / oath / oath-air / oath-gz / oathctl / oath-map 仍可继续使用"
        echo "verify [task8|fleet|dynamic|static|workshop] 实测（默认四项） | shell 进入旧版练习环境 | build 构建" ;;
    *) echo "未知命令 $1" >&2; exit 2 ;;
esac
