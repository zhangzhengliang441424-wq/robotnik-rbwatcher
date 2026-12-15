#!/usr/bin/env python3
"""Controlled Gazebo runner for a single OATH or baseline mode using robotnik.sh."""
from __future__ import annotations

import argparse
import json
import os
import signal
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
RESULTS_DIR = REPO_ROOT / "practice" / "results"
DEFAULT_ENV_PY = Path(os.environ.get("OATH_PYTHON", sys.executable))
DEFAULT_SITES = REPO_ROOT / "practice" / "oath" / "fixtures" / "station-eight.csv"
DEFAULT_MAP = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-aligned" / "occupancy.npz"
if not DEFAULT_MAP.exists():
    DEFAULT_MAP = REPO_ROOT / ".run/oath/occupancy.npz"
ENGINE = "podman" if shutil.which("podman") else "docker"
DEFAULT_CHECK_LIVE = REPO_ROOT / "practice" / "oath" / "check_live.py"
DEFAULT_AUDIT = REPO_ROOT / "practice" / "oath_review" / "analyze_live_run.py"

VIZ_PROBE_SCRIPT = r"""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray

TOPICS = [
    "/oath/viz/roadmap",
    "/oath/viz/obstacles",
    "/oath/viz/clusters",
    "/oath/viz/tasks",
    "/oath/viz/robots",
    "/oath/viz/assignments",
    "/oath/viz/hud",
]

rclpy.init()
node = Node("oath_viz_live_probe")
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
received = {}
for t in TOPICS:
    node.create_subscription(MarkerArray, t, lambda msg, k=t: received.__setitem__(k, len(msg.markers)), qos)
deadline = time.monotonic() + 12.0
while time.monotonic() < deadline and len(received) < len(TOPICS):
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.try_shutdown()
print(json.dumps({"received_topics": received, "all_7_received": len(received) == len(TOPICS)}))
"""


def run_cmd(cmd: list[str], env: dict[str, str] | None = None, timeout: int = 30) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=str(REPO_ROOT), env=env, text=True, capture_output=True, timeout=timeout)


def stop_fleet() -> None:
    run_cmd(["bash", "robotnik.sh", "stop", "fleet"], timeout=60)


def start_fleet_and_wait(profile_args: list[str], ready_timeout: int = 120) -> tuple[str, int]:
    """Start fleet platform with controlled profile; retry once on cold-start failure."""
    for attempt in (1, 2):
        stop_fleet()
        res = run_cmd(["bash", "robotnik.sh", "start", "fleet", *profile_args], timeout=120)
        if res.returncode != 0:
            if attempt == 2:
                raise RuntimeError(f"start fleet failed: {res.stdout}\n{res.stderr}")
            continue
        deadline = time.monotonic() + ready_timeout
        while time.monotonic() < deadline:
            st = run_cmd(["bash", "robotnik.sh", "status", "fleet"], timeout=20)
            out = st.stdout + st.stderr
            if out.count("nav=True") == 2 and "rb-fleet 运行中" in out:
                return out, attempt
            time.sleep(2.0)
    raise RuntimeError("Gazebo fleet did not reach 2x nav=True after cold-start retry")


def terminate_process_group(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=8)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["oath", "dijkstra_nearest", "euclid_nearest"], required=True)
    parser.add_argument("--sites", type=Path, default=DEFAULT_SITES)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--max-batch", type=int, default=1)
    parser.add_argument("--profile-arg", action="append", default=["truth_map_tf:=true"])
    parser.add_argument("--enable-viz", action="store_true")
    parser.add_argument("--timeout", type=int, default=360)
    parser.add_argument("--env-python", type=Path, default=DEFAULT_ENV_PY)
    args = parser.parse_args()

    sites_path = args.sites.resolve()
    map_path = args.map.resolve()

    print(f"[{args.mode}] Starting fresh rb-fleet with profile {args.profile_arg}...", flush=True)
    ready_text, attempts = start_fleet_and_wait(args.profile_arg)
    print(f"[{args.mode}] Both robots nav=True (startup attempt {attempts})", flush=True)

    before_dirs = {p.name for p in RESULTS_DIR.glob("oath-live-*")}
    oath_env = os.environ.copy()
    oath_env["OATH_SITES"] = str(sites_path)
    oath_env["OATH_MAP"] = str(map_path)

    bridge_proc = subprocess.Popen(
        ["bash", "robotnik.sh", "oath", "--mode", args.mode, "--max-batch", str(args.max_batch)],
        cwd=str(REPO_ROOT),
        env=oath_env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )

    run_dir: Path | None = None
    viz_checked = False
    viz_result: dict[str, Any] | None = None

    try:
        # 1. Wait for new oath-live-* dir and lease readiness (/oath/command status)
        lease_deadline = time.monotonic() + 90.0
        while time.monotonic() < lease_deadline:
            if bridge_proc.poll() is not None:
                out = bridge_proc.stdout.read() if bridge_proc.stdout else ""
                raise RuntimeError(f"robotnik.sh oath exited early ({bridge_proc.returncode}):\n{out}")
            candidates = [p for p in RESULTS_DIR.glob("oath-live-*") if p.name not in before_dirs]
            if candidates:
                cand = max(candidates, key=lambda p: p.stat().st_mtime)
                if (cand / "status.json").exists():
                    st_ctl = run_cmd(["bash", "robotnik.sh", "oathctl", "status"], timeout=15)
                    if st_ctl.returncode == 0 and "success=True" in st_ctl.stdout:
                        run_dir = cand
                        break
            time.sleep(1.0)
        if run_dir is None:
            raise RuntimeError("Timed out waiting for OATH lease and run directory")

        (run_dir / "platform-ready.txt").write_text(ready_text, encoding="utf-8")

        # 2. Optionally start RViz observer node inside rb-fleet
        if args.enable_viz:
            run_cmd(
                [
                    ENGINE,
                    "exec",
                    "-d",
                    "rb-fleet",
                    "bash",
                    "-lc",
                    "source /practice/fleet_ws/install/setup.bash; exec python3 /practice/oath_review/oath_rviz_viz.py",
                ],
                timeout=15,
            )

        # 3. Start OATH execution
        start_res = run_cmd(["bash", "robotnik.sh", "oathctl", "start"], timeout=25)
        (run_dir / "operator-start.txt").write_text(start_res.stdout + start_res.stderr, encoding="utf-8")
        if start_res.returncode != 0 or "success=True" not in start_res.stdout:
            raise RuntimeError(f"oathctl start failed:\n{start_res.stdout}\n{start_res.stderr}")
        print(f"[{args.mode}] Started mission in {run_dir.relative_to(REPO_ROOT)}", flush=True)

        # 4. Monitor terminal completion
        terminal_states = {"completed", "failed", "blocked", "impossible"}
        mission_deadline = time.monotonic() + args.timeout
        last_log = 0.0
        final_state: dict[str, Any] = {}
        while time.monotonic() < mission_deadline:
            time.sleep(2.0)
            if not (run_dir / "status.json").exists():
                continue
            try:
                state = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
            except json.JSONDecodeError:
                continue
            final_state = state

            if args.enable_viz and not viz_checked and state.get("round", 0) >= 1:
                probe = run_cmd(
                    [
                        ENGINE,
                        "exec",
                        "rb-fleet",
                        "bash",
                        "-lc",
                        f"source /practice/fleet_ws/install/setup.bash; python3 - <<'PY'\n{VIZ_PROBE_SCRIPT}\nPY",
                    ],
                    timeout=25,
                )
                if probe.returncode == 0 and probe.stdout.strip():
                    try:
                        viz_result = json.loads(probe.stdout.strip().splitlines()[-1])
                        (run_dir / "rviz_viz_live_check.json").write_text(
                            json.dumps(viz_result, indent=2) + "\n", encoding="utf-8"
                        )
                        viz_checked = True
                        print(f"[{args.mode}] Live RViz MarkerArray check: {viz_result}", flush=True)
                    except json.JSONDecodeError:
                        pass

            now = time.monotonic()
            counts = state.get("metrics", {}).get("task_counts", {})
            if now - last_log >= 15.0:
                print(
                    f"[{args.mode}] round={state.get('round')} sim={state.get('metrics', {}).get('sim_seconds', 0):.1f}s counts={counts}",
                    flush=True,
                )
                last_log = now

            tasks = state.get("tasks", {})
            robots = state.get("robots", {})
            all_terminal = bool(tasks) and all(t.get("state") in terminal_states for t in tasks.values())
            none_active = all(r.get("active") is None and not r.get("queue") for r in robots.values())
            if all_terminal and none_active:
                break
        else:
            raise TimeoutError(f"[{args.mode}] Mission timed out after {args.timeout}s (last counts={final_state.get('metrics', {}).get('task_counts')})")

        time.sleep(1.5)
        pause_res = run_cmd(["bash", "robotnik.sh", "oathctl", "pause"], timeout=20)
        rel_res = run_cmd(["bash", "robotnik.sh", "oathctl", "release"], timeout=20)
        (run_dir / "operator-stop.txt").write_text(
            pause_res.stdout + pause_res.stderr + "\n" + rel_res.stdout + rel_res.stderr, encoding="utf-8"
        )
    finally:
        if args.enable_viz:
            run_cmd([ENGINE, "exec", "rb-fleet", "pkill", "-f", "oath_rviz_viz.py"], timeout=10)
        terminate_process_group(bridge_proc)
        stop_fleet()

    # 5. Independent verification
    assert run_dir is not None
    state = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
    blocked = [tid for tid, t in state["tasks"].items() if t["state"] == "blocked"]
    failed = [tid for tid, t in state["tasks"].items() if t["state"] == "failed"]

    check_cmd = [str(args.env_python), str(DEFAULT_CHECK_LIVE), str(run_dir)]
    if blocked:
        check_cmd.extend(["--blocked", *blocked])
    if failed:
        check_cmd.extend(["--failed", *failed])
    check_res = run_cmd(check_cmd, timeout=30)
    (run_dir / "verification.log").write_text(check_res.stdout + check_res.stderr, encoding="utf-8")

    audit_res = run_cmd(
        [str(args.env_python), str(DEFAULT_AUDIT), str(run_dir), "--out", str(run_dir / "independent_audit.json")],
        timeout=30,
    )
    if audit_res.returncode != 0:
        raise RuntimeError(f"analyze_live_run.py failed:\n{audit_res.stdout}\n{audit_res.stderr}")

    result_summary = {
        "mode": args.mode,
        "run_dir": str(run_dir.relative_to(REPO_ROOT)),
        "startup_attempts": attempts,
        "profile_args": args.profile_arg,
        "check_live_exit": check_res.returncode,
        "task_counts": state.get("metrics", {}).get("task_counts", {}),
        "metrics": state.get("metrics", {}),
        "viz_live_check": viz_result,
    }
    print(json.dumps(result_summary, indent=2, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
