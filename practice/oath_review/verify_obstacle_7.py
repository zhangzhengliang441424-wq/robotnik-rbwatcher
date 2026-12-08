#!/usr/bin/env python3
"""Independent auditor and comparison plotter for OATH-7 10-point obstacle-bay benchmarks."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from math import hypot, isfinite
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt
from shapely.geometry import box

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
REVIEW_DIR = Path(__file__).resolve().parent
for p in (str(REVIEW_DIR), str(OATH_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from analyze_live_run import audit_run  # noqa: E402
from check_live import check_sample
from core import Robot, Task  # noqa: E402
from inspection import ALLOCATION_MODES, InspectionFleet  # noqa: E402
from station_roadmap import StationRoadmap  # noqa: E402
from summarize_gazebo_bench import summarize_mode  # noqa: E402
from verify_dynamic_6a import check_csv_match  # noqa: E402

DEFAULT_STAGE7_DIR = REPO_ROOT / "practice" / "results" / "oath-stage7-obstacle-showcase"
DEFAULT_ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-aligned"
DEFAULT_SITES = OATH_DIR / "fixtures" / "station-obstacle-showcase.csv"
DEFAULT_TIMELINE = OATH_DIR / "fixtures" / "obstacle-showcase-events.json"
DEFAULT_UPSTREAM = REPO_ROOT.parent / "references" / "OATH_Planner"
DEFAULT_OUT = DEFAULT_ROADMAP_DIR / "regression" / "audit_8_aligned.json"

MODE_LABELS = {
    "euclid_nearest": "Euclid Nearest",
    "dijkstra_nearest": "Dijkstra Nearest",
    "oath": "OATH (Paper)",
    "oath_scarcity": "OATH-Scarcity",
}


def audit_geometry_and_detours(
    roadmap_dir: Path, sites_csv: Path, timeline_json: Path, upstream: Path
) -> dict[str, Any]:
    with (roadmap_dir / "occupancy.npz").open("rb") as stream:
        snap = np.load(stream)
        occ = snap["occupancy"].copy()
        res = float(snap["resolution"])
        origin = snap["origin"].copy()
        np.testing.assert_allclose(origin, [-10.371, -66.367, 0.0], rtol=0, atol=1e-8)
        if str(snap["frame"]) != "robot_map" or occ.shape != (1549, 789):
            raise ValueError("Unexpected fleet map frame or dimensions")

    clear = distance_transform_edt(np.pad(occ == 0, 1))[1:-1, 1:-1] * res
    with sites_csv.open(newline="", encoding="utf-8") as stream:
        tasks = [Task(r["task"], 2 if r["type"] == "special" else 1, (float(r["x"]), float(r["y"])))
                 for r in csv.DictReader(stream)]

    def direct_occ_blocked(a: tuple[float, float], b: tuple[float, float]) -> bool:
        steps = max(2, int(hypot(b[0] - a[0], b[1] - a[1]) / (res * 0.5)) + 1)
        for k in range(steps + 1):
            t = k / steps
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            c = int(np.floor((x - origin[0]) / res))
            r = int(np.floor((y - origin[1]) / res))
            if occ[r, c] > 0:
                return True
        return False

    source = upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner"
    graph = StationRoadmap(source, occ, res, origin, [t.pickup for t in tasks], 0.40, 2400)

    clearances = {}
    for t in tasks:
        c = int(np.floor((t.pickup[0] - origin[0]) / res))
        r = int(np.floor((t.pickup[1] - origin[1]) / res))
        clearances[t.id] = round(float(clear[r, c]), 4)

    occ_blocked = 0
    vis_blocked = 0
    total_pairs = len(tasks) * (len(tasks) - 1) // 2
    for i in range(len(tasks)):
        for j in range(i + 1, len(tasks)):
            if direct_occ_blocked(tasks[i].pickup, tasks[j].pickup):
                occ_blocked += 1
            if not graph.visible(tasks[i].pickup, tasks[j].pickup):
                vis_blocked += 1

    robots = [Robot("robot", (0.0, 0.0), (1, 0), speed=0.5), Robot("robot_2", (0.0, -2.0), (1, 1), speed=0.25)]
    fl = InspectionFleet(graph, robots, tasks, source / "nodes/taskassign_cluster_node.py", 1, "oath")
    groups, _, _ = fl.cluster_and_bid(tasks, robots)
    round1_oath_clusters = [[t.id for t in g] for g in groups]

    # Dynamic obstacle impact check on offline roadmap (static tasks + D01)
    timeline = json.loads(timeline_json.read_text(encoding="utf-8"))
    obs_ev = next(e["payload"] for e in timeline if e["operation"] == "inject_obstacle")
    d01_ev = next(e["payload"] for e in timeline if e["operation"] == "add_task")
    ox, oy = map(float, obs_ev["xy"])
    ow, ol = map(float, obs_ev["size"])
    d01_xy = (float(d01_ev["xy"][0]), float(d01_ev["xy"][1]))

    g_dyn = StationRoadmap(source, occ, res, origin, [*(t.pickup for t in tasks), d01_xy], 0.40, 2400)
    named = [("robot_init", (0.0, 0.0)), ("robot_2_init", (0.0, -2.0)),
             *((t.id, t.pickup) for t in tasks), (d01_ev["id"], d01_xy)]
    before = {
        (named[i][0], named[j][0]): float(g_dyn.distance(named[i][1], named[j][1]))
        for i in range(len(named)) for j in range(i + 1, len(named))
    }
    g_dyn.add_obstacle(box(ox - ow / 2.0, oy - ol / 2.0, ox + ow / 2.0, oy + ol / 2.0))
    after = {
        pair: float(g_dyn.distance(dict(named)[pair[0]], dict(named)[pair[1]]))
        for pair in before
    }
    detours = [
        {"pair": list(p), "delta_m": round(after[p] - d0, 4)}
        for p, d0 in before.items()
        if isfinite(d0) and isfinite(after[p]) and after[p] - d0 > 1e-6
    ]
    detours.sort(key=lambda x: -x["delta_m"])
    disconnected = [list(p) for p, d0 in before.items() if isfinite(d0) and not isfinite(after[p])]

    passed = (
        min(clearances.values()) >= 1.1
        and len(round1_oath_clusters) == 4
        and occ_blocked >= 30
        and min(len(g) for g in round1_oath_clusters) >= 2
        and len(disconnected) == 0
        and len(detours) > 0
    )
    return {
        "passed": passed,
        "min_clearance_m": min(clearances.values()),
        "clearances_m": clearances,
        "occupied_occluded_pairs": occ_blocked,
        "clearance_blocked_pairs": vis_blocked,
        "total_pairs": total_pairs,
        "round1_oath_clusters": round1_oath_clusters,
        "dynamic_obstacle_xy": [ox, oy],
        "dynamic_detour_pairs": len(detours),
        "dynamic_max_detour_m": detours[0]["delta_m"] if detours else 0.0,
        "top_dynamic_detours": detours[:5],
        "disconnected_pairs": disconnected,
    }


def audit_run_events(run_dir: Path, sites: dict, timeline: list) -> dict[str, Any]:
    status = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
    events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    t0 = next(float(e["sim_s"]) for e in events if e.get("event") == "allocation")

    actual_sites = {tid: (info["kind"], info["pickup"]) for tid, info in status["tasks"].items()}
    execs: dict[str, list[tuple[int, str]]] = {}
    succeeded: list[dict[str, Any]] = []
    seqs: dict[str, list[dict[str, Any]]] = {"robot": [], "robot_2": []}
    for idx, ev in enumerate(events):
        kind = ev.get("event")
        if kind == "executing":
            execs.setdefault(ev["task"], []).append((idx, ev["token"]))
        elif kind == "succeeded":
            artifact = REPO_ROOT / "practice" / Path(ev["evidence"]).relative_to("/practice")
            check_sample(artifact, status["tasks"][ev["task"]]["kind"])
            succeeded.append(ev)
            seqs.setdefault(ev["robot"], []).append(
                {
                    "task": ev["task"],
                    "kind": status["tasks"][ev["task"]]["kind"],
                    "rel_sim_s": round(float(ev["sim_s"]) - t0, 2),
                }
            )

    token_violations = []
    for tid, lst in execs.items():
        for a, b in zip(lst, lst[1:]):
            terms = [
                e for e in events[a[0] + 1 : b[0]]
                if e.get("token") == a[1] and e.get("event") in ("interrupted", "failed", "succeeded")
            ]
            if not terms or a[1] == b[1]:
                token_violations.append(tid)

    cap_ok = all(
        (status["tasks"][e["task"]]["kind"] == 2 and e["robot"] == "robot_2" and e["evidence"].endswith(".pcd"))
        or (status["tasks"][e["task"]]["kind"] == 1 and e["evidence"].endswith(".png"))
        for e in succeeded
    )
    # Ground truth comes directly from Gazebo dynamic_pose/info via amcl_pose_probe.py.
    p05 = next((e for e in succeeded if e["task"] == "P05"), None)
    world_xy = None
    near_cabinet = False
    if p05:
        with (run_dir / "gazebo-poses.csv").open() as stream:
            pose = min((r for r in csv.DictReader(stream) if r["robot"] == p05["robot"]),
                       key=lambda r: abs(float(r["sim_s"]) - p05["sim_s"]), default=None)
        if pose and abs(float(pose["sim_s"]) - p05["sim_s"]) <= 0.20:
            x, y = float(pose["truth_x"]) - 19.0, float(pose["truth_y"]) + 6.0
            world_xy = [x, y]
            near_cabinet = 4.28 <= x <= 7.28 and -31.08 <= y <= -28.58
    gen_ord = [item["task"] for item in seqs.get("robot_2", []) if item["kind"] == 1]

    out: dict[str, Any] = {
        "p05_world_xy": world_xy,
        "p05_south_of_cabinet": near_cabinet,
        "succeeded_count": len(succeeded),
        "unique_succeeded_count": len({e["task"] for e in succeeded}),
        "token_order_violations": token_violations,
        "capability_and_sensor_ok": cap_ok,
        "robot_sequences": seqs,
        "generalist_ordinary_tasks": len(gen_ord),
        "generalist_ordinary_ids": gen_ord,
    }

    if timeline:
        scheduled = json.loads((run_dir / "scheduled-events.json").read_text(encoding="utf-8"))
        cost_before = json.loads((run_dir / "costmap-before.json").read_text(encoding="utf-8"))
        cost_after = json.loads((run_dir / "costmap-after.json").read_text(encoding="utf-8"))
        d01_done = next((e for e in succeeded if e["task"] == "D01"), None)
        d01_added = next((e for e in events if e.get("event") == "added" and e["task"] == "D01"), None)
        d01_exec = next((e for e in events if e.get("event") == "executing" and e["task"] == "D01"), None)
        out.update(
            scheduled_events=[
                {
                    "operation": e["operation"],
                    "requested_at": round(e["requested_at"], 3),
                    "acknowledged_at": round(e["acknowledged_at"], 3),
                }
                for e in scheduled
            ],
            costmap_before=cost_before,
            costmap_after=cost_after,
            d01_executed_by=d01_done["robot"] if d01_done else None,
            d01_assign_wait_s=(round(float(d01_exec["sim_s"]) - float(d01_added["sim_s"]), 2)
                               if d01_added and d01_exec else None),
            d01_finish_wait_s=(round(float(d01_done["sim_s"]) - float(d01_added["sim_s"]), 2)
                               if d01_added and d01_done else None),
            obstacle_verified=(sum(cost_before.values()) == 0 and sum(cost_after.values()) > 0),
        )
        applied = [{k: event[k] for k in ("at", "operation", "payload")} for event in scheduled]
        fence = next(event["payload"] for event in timeline if event["operation"] == "inject_obstacle")
        actual_fences = [{k: obs[k] for k in ("xy", "size")} for obs in status["obstacles"]]
        inv_ok = (out["obstacle_verified"] and out["d01_executed_by"] == "robot_2"
                  and applied == timeline and actual_fences == [fence])
    else:
        inv_ok = True

    out["invariants_ok"] = (
        actual_sites == sites and len(succeeded) == len({e["task"] for e in succeeded}) == len(sites)
        and len(token_violations) == 0
        and near_cabinet
        and cap_ok
        and inv_ok
    )
    return out


def audit_gazebo_table(csv_path: Path, sites: dict, timeline: list) -> dict[str, Any]:
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    modes_out = {}
    for row in rows:
        mode = row["mode"]
        run_dir = (REPO_ROOT / row["run_dir"]).resolve()
        csv_check = check_csv_match(mode, run_dir, row)
        ev_check = audit_run_events(run_dir, sites, timeline)
        ok = (
            csv_check["recomputed"]["recorded_mode"] == mode
            and csv_check["matches_csv"]
            and csv_check["traj_cross_check_ok"]
            and csv_check["all_evidence_verified"]
            and csv_check["recomputed"]["completed_tasks"] == len(sites)
            and csv_check["recomputed"]["execution_failures"] == 0
            and ev_check["invariants_ok"]
        )
        modes_out[mode] = {"passed": ok, **csv_check, **ev_check}

    skew = {}
    if timeline and modes_out:
        ops = [e["operation"] for e in next(iter(modes_out.values()))["scheduled_events"]]
        for idx, op in enumerate(ops):
            reqs = [modes_out[m]["scheduled_events"][idx]["requested_at"] for m in modes_out]
            acks = [modes_out[m]["scheduled_events"][idx]["acknowledged_at"] for m in modes_out]
            skew[op] = {
                "req_skew_s": round(max(reqs) - min(reqs), 3),
                "ack_skew_s": round(max(acks) - min(acks), 3),
            }

    return {
        "passed": list(modes_out.keys()) == list(ALLOCATION_MODES) and all(v["passed"] for v in modes_out.values()),
        "timing_skew_s": skew,
        "modes": modes_out,
    }


def make_comparison_figure(static_res: dict[str, Any], dynamic_res: dict[str, Any], out_png: Path) -> None:
    modes = list(ALLOCATION_MODES)
    labels = [MODE_LABELS[m] for m in modes]
    x = np.arange(len(modes))
    width = 0.36

    st = [static_res["modes"][m]["recomputed"] for m in modes]
    dy = [dynamic_res["modes"][m]["recomputed"] for m in modes]

    fig, axes = plt.subplots(2, 2, figsize=(12.5, 8.2))
    panels = [
        ("Makespan (sim s)", [r["makespan_sim_s"] for r in st], [r["makespan_sim_s"] for r in dy]),
        ("Total Trajectory Distance (m)", [r["total_distance_m"] for r in st], [r["total_distance_m"] for r in dy]),
        ("Special Assign Wait Mean (s)", [r["special_assign_wait_mean_s"] for r in st], [r["special_assign_wait_mean_s"] for r in dy]),
        ("Fast Robot (robot) Idle Time (s)", [r["idle_robot_s"] for r in st], [r["idle_robot_s"] for r in dy]),
    ]
    for ax, (title, vals_s, vals_d) in zip(axes.ravel(), panels):
        bars1 = ax.bar(x - width / 2, vals_s, width, label="Static 10-site", color="#4C78A8")
        bars2 = ax.bar(x + width / 2, vals_d, width, label="Dynamic 11-task (fence + D01 + fault)", color="#F58518")
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9)
        ax.set_ylim(0, max(max(vals_s), max(vals_d)) * 1.18)
        ax.grid(axis="y", alpha=0.28)
        for bars in (bars1, bars2):
            for b in bars:
                h = b.get_height()
                ax.annotate(f"{h:.1f}", xy=(b.get_x() + b.get_width() / 2, h),
                            xytext=(0, 3), textcoords="offset points", ha="center", va="bottom", fontsize=8)
    handles, leg_labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, leg_labels, loc="upper center", bbox_to_anchor=(0.5, 0.945), ncol=2, frameon=True, fontsize=9.5)
    fig.suptitle("OATH-8 Aligned Substation Obstacle-Bay Showcase (10 Static / 11 Dynamic Tasks, N=1 Gazebo Truth-TF)",
                 fontsize=12.5, fontweight="bold")
    fig.tight_layout(rect=[0, 0.02, 1, 0.91])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage7-dir", type=Path, default=DEFAULT_STAGE7_DIR)
    parser.add_argument("--roadmap-dir", type=Path, default=DEFAULT_ROADMAP_DIR)
    parser.add_argument("--sites", type=Path, default=DEFAULT_SITES)
    parser.add_argument("--timeline", type=Path, default=DEFAULT_TIMELINE)
    parser.add_argument("--upstream", type=Path, default=DEFAULT_UPSTREAM)
    parser.add_argument("--static-subdir", default="gazebo-static-aligned")
    parser.add_argument("--dynamic-subdir", default="gazebo-dynamic-aligned")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    geom = audit_geometry_and_detours(args.roadmap_dir, args.sites, args.timeline, args.upstream)
    with args.sites.open(newline="") as stream:
        sites = {r["task"]: (2 if r["type"] == "special" else 1, [float(r["x"]), float(r["y"])])
                 for r in csv.DictReader(stream)}
    timeline = json.loads(args.timeline.read_text())
    added = next(e["payload"] for e in timeline if e["operation"] == "add_task")
    dynamic_sites = {**sites, added["id"]: (2 if added["type"] == "special" else 1, added["xy"])}
    if len(sites) != 10 or len(dynamic_sites) != 11:
        raise ValueError("Expected ten static sites and one additional dynamic task")
    static_gz = audit_gazebo_table(args.stage7_dir / args.static_subdir / "gazebo_static_benchmark.csv", sites, [])
    dynamic_gz = audit_gazebo_table(
        args.stage7_dir / args.dynamic_subdir / "gazebo_dynamic_benchmark.csv",
        dynamic_sites, timeline,
    )
    fig_path = args.stage7_dir / args.dynamic_subdir / "gazebo_obstacle_comparison.png"
    make_comparison_figure(static_gz, dynamic_gz, fig_path)

    all_passed = geom["passed"] and static_gz["passed"] and dynamic_gz["passed"]
    payload = {
        "all_passed": all_passed,
        "comparison_figure": str(fig_path.relative_to(REPO_ROOT)),
        "geometry_and_detours": geom,
        "gazebo_static_10pt": static_gz,
        "gazebo_dynamic_11task": dynamic_gz,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps({"all_passed": all_passed, "comparison_figure": payload["comparison_figure"]}, indent=2))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
