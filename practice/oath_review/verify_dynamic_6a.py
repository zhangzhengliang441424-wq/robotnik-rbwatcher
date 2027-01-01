#!/usr/bin/env python3
"""Independent auditor for OATH-6a dynamic 3-mode Gazebo experiment artifacts."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from math import hypot, isfinite
from pathlib import Path
from typing import Any

import numpy as np
from shapely.geometry import box

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
REVIEW_DIR = Path(__file__).resolve().parent
for p in (str(REVIEW_DIR), str(OATH_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from analyze_live_run import audit_run  # noqa: E402
from station_roadmap import StationRoadmap  # noqa: E402
from summarize_gazebo_bench import summarize_mode  # noqa: E402

DEFAULT_STAGE6A_DIR = REPO_ROOT / "practice" / "results" / "oath-stage6a-dynamic-20261128"
DEFAULT_ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-20261128"
DEFAULT_SITES = OATH_DIR / "fixtures" / "station-eight.csv"
DEFAULT_UPSTREAM = REPO_ROOT.parent / "references" / "OATH_Planner"
DEFAULT_OUT = REPO_ROOT / "practice" / "results" / "oath-review-stage6a" / "audit_6a.json"

DYNAMIC_TASK_D01 = ("D01", 2, (3.0, -2.0))
OBSTACLE_XY = (-2.0, -1.5)
OBSTACLE_SIZE = (0.6, 0.6)


def parse_csv_row_value(raw: str) -> Any:
    if raw in ("True", "False"):
        return raw == "True"
    try:
        if "." in raw or "e" in raw or "E" in raw:
            return float(raw)
        return int(raw)
    except ValueError:
        return raw


def check_csv_match(mode: str, run_dir: Path, csv_row: dict[str, str]) -> dict[str, Any]:
    recomputed = summarize_mode(mode, run_dir)
    mismatches = {}
    for key, val in recomputed.items():
        if key not in csv_row:
            continue
        reported = parse_csv_row_value(csv_row[key])
        if isinstance(val, float) and isinstance(reported, (int, float)):
            if abs(val - float(reported)) > 1e-4:
                mismatches[key] = {"recomputed": val, "reported": reported}
        elif val != reported:
            mismatches[key] = {"recomputed": val, "reported": reported}
    return {
        "recomputed": recomputed,
        "csv_mismatches": mismatches,
        "matches_csv": len(mismatches) == 0,
        "traj_cross_check_ok": recomputed["traj_cross_check_max_diff_m"] == 0.0,
        "all_evidence_verified": recomputed["all_evidence_verified"],
    }


def check_events_and_tokens(run_dir: Path) -> dict[str, Any]:
    status = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
    events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    scheduled = json.loads((run_dir / "scheduled-events.json").read_text(encoding="utf-8"))
    cost_before = json.loads((run_dir / "costmap-before.json").read_text(encoding="utf-8"))
    cost_after = json.loads((run_dir / "costmap-after.json").read_text(encoding="utf-8"))

    audit = audit_run(run_dir, REPO_ROOT)
    t0 = audit["inferred_window_sim_s"]["started_sim"]

    # Token & execution invariants
    active_tokens: dict[str, list[tuple[int, str, str, float]]] = {}
    succeeded: list[dict[str, Any]] = []
    robot_sequences: dict[str, list[dict[str, Any]]] = {"robot": [], "robot_2": []}
    for idx, ev in enumerate(events):
        kind = ev.get("event")
        if kind == "executing":
            active_tokens.setdefault(ev["task"], []).append((idx, ev["token"], ev["robot"], float(ev["sim_s"])))
        elif kind == "succeeded":
            succeeded.append(ev)
            robot_sequences.setdefault(ev["robot"], []).append(
                {
                    "task": ev["task"],
                    "kind": status["tasks"][ev["task"]]["kind"],
                    "sim_s": round(float(ev["sim_s"]) - t0, 3),
                    "evidence": ev["evidence"],
                }
            )

    # Check terminal state emitted on old token before any new dispatch of the same task
    token_order_violations = []
    for task_id, execs in active_tokens.items():
        if len(execs) <= 1:
            continue
        for pos in range(len(execs) - 1):
            prev_idx, prev_tok, _, _ = execs[pos]
            next_idx, next_tok, _, _ = execs[pos + 1]
            terminals_between = [
                e for e in events[prev_idx + 1 : next_idx]
                if e.get("token") == prev_tok and e.get("event") in ("interrupted", "failed", "succeeded")
            ]
            if not terminals_between or prev_tok == next_tok:
                token_order_violations.append({"task": task_id, "prev_token": prev_tok, "next_token": next_tok})

    # Verify D01 execution and evidence type (.pcd for kind=2, .png for kind=1)
    d01_events = [e for e in succeeded if e["task"] == "D01"]
    d01_added = next((e for e in events if e.get("event") == "added" and e["task"] == "D01"), None)
    d01_exec = next((e for e in events if e.get("event") == "executing" and e["task"] == "D01"), None)
    capability_ok = all(
        (status["tasks"][e["task"]]["kind"] == 2 and e["robot"] == "robot_2" and e["evidence"].endswith(".pcd"))
        or (status["tasks"][e["task"]]["kind"] == 1 and e["evidence"].endswith(".png"))
        for e in succeeded
    )

    # Nearest robot positions to obstacle around costmap-after capture (~45s relative sim_s)
    target_after_abs = t0 + max(e["acknowledged_at"] for e in scheduled) + 2.0
    nearest_pose: dict[str, dict[str, float]] = {}
    with (run_dir / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            sim_s = float(row["sim_s"])
            rid = row["robot"]
            dt = abs(sim_s - target_after_abs)
            if rid not in nearest_pose or dt < nearest_pose[rid]["dt"]:
                rx, ry = float(row["x"]), float(row["y"])
                nearest_pose[rid] = {
                    "dt": dt,
                    "rel_sim_s": round(sim_s - t0, 2),
                    "x": round(rx, 3),
                    "y": round(ry, 3),
                    "dist_to_obstacle_m": round(hypot(rx - OBSTACLE_XY[0], ry - OBSTACLE_XY[1]), 3),
                }

    robot2_kind1_tasks = [item["task"] for item in robot_sequences.get("robot_2", []) if item["kind"] == 1]

    return {
        "started_sim_s": round(t0, 3),
        "scheduled_events": [
            {
                "operation": e["operation"],
                "target_at": e["at"],
                "requested_at": round(e["requested_at"], 3),
                "acknowledged_at": round(e["acknowledged_at"], 3),
                "ack_latency_s": round(e["acknowledged_at"] - e["requested_at"], 3),
            }
            for e in scheduled
        ],
        "d01_timing_s": {
            "added_rel": round(float(d01_added["sim_s"]) - t0, 3) if d01_added else None,
            "assigned_after_added": round(float(d01_exec["sim_s"]) - float(d01_added["sim_s"]), 3) if d01_added and d01_exec else None,
            "finished_after_added": round(float(d01_events[0]["sim_s"]) - float(d01_added["sim_s"]), 3) if d01_added and d01_events else None,
            "executed_by": d01_events[0]["robot"] if d01_events else None,
        },
        "succeeded_count": len(succeeded),
        "unique_succeeded_count": len({e["task"] for e in succeeded}),
        "token_order_violations": token_order_violations,
        "capability_and_sensor_ok": capability_ok,
        "costmap_before": cost_before,
        "costmap_after": cost_after,
        "poses_near_costmap_after": nearest_pose,
        "robot_sequences": robot_sequences,
        "robot_2_kind1_count": len(robot2_kind1_tasks),
        "robot_2_kind1_tasks": robot2_kind1_tasks,
    }


def compute_obstacle_roadmap_impact(roadmap_dir: Path, sites_csv: Path, upstream: Path) -> dict[str, Any]:
    with sites_csv.open(newline="", encoding="utf-8") as stream:
        anchors = [(row["task"], (float(row["x"]), float(row["y"]))) for row in csv.DictReader(stream)]
    anchors.append((DYNAMIC_TASK_D01[0], DYNAMIC_TASK_D01[2]))
    named_points = [("robot_init", (0.0, 0.0)), ("robot_2_init", (0.0, -2.0)), *anchors]

    candidate = (upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner") if upstream else None
    with np.load(roadmap_dir / "occupancy.npz") as snap:
        graph = StationRoadmap(
            candidate if (candidate and candidate.is_dir()) else None,
            snap["occupancy"],
            float(snap["resolution"]),
            snap["origin"],
            [xy for _, xy in anchors],
            0.40,
            2400,
        )

    def pairwise(g: StationRoadmap) -> dict[tuple[str, str], float]:
        out: dict[tuple[str, str], float] = {}
        for i, (na, xa) in enumerate(named_points):
            for nb, xb in named_points[i + 1 :]:
                out[(na, nb)] = float(g.distance(xa, xb))
        return out

    before = pairwise(graph)
    ox, oy = OBSTACLE_XY
    ow, ol = OBSTACLE_SIZE
    graph.add_obstacle(box(ox - ow / 2.0, oy - ol / 2.0, ox + ow / 2.0, oy + ol / 2.0))
    after = pairwise(graph)

    increased = []
    disconnected = []
    for pair, d0 in before.items():
        d1 = after[pair]
        if not isfinite(d1) and isfinite(d0):
            disconnected.append(list(pair))
        elif isfinite(d0) and isfinite(d1) and d1 - d0 > 1e-6:
            increased.append({"pair": list(pair), "before_m": round(d0, 4), "after_m": round(d1, 4), "delta_m": round(d1 - d0, 4)})
    increased.sort(key=lambda item: -item["delta_m"])
    return {
        "total_pairs": len(before),
        "increased_pair_count": len(increased),
        "disconnected_pair_count": len(disconnected),
        "max_detour_m": increased[0]["delta_m"] if increased else 0.0,
        "top_detours": increased[:5],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage6a-dir", type=Path, default=DEFAULT_STAGE6A_DIR)
    parser.add_argument("--roadmap-dir", type=Path, default=DEFAULT_ROADMAP_DIR)
    parser.add_argument("--sites", type=Path, default=DEFAULT_SITES)
    parser.add_argument("--upstream", type=Path, default=DEFAULT_UPSTREAM)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    with (args.stage6a_dir / "gazebo_dynamic_benchmark.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    verified_json = json.loads((args.stage6a_dir / "verified-dynamic-events.json").read_text(encoding="utf-8"))
    verified_by_mode = {item["mode"]: item for item in verified_json}

    modes_report: dict[str, Any] = {}
    for row in rows:
        mode = row["mode"]
        run_dir = (REPO_ROOT / row["run_dir"]).resolve()
        csv_check = check_csv_match(mode, run_dir, row)
        ev_check = check_events_and_tokens(run_dir)
        vref = verified_by_mode.get(mode, {})
        verified_match = (
            abs(ev_check["d01_timing_s"]["assigned_after_added"] - vref.get("added_to_assigned_sim_s", -999)) <= 0.1
            and abs(ev_check["d01_timing_s"]["finished_after_added"] - vref.get("added_to_finished_sim_s", -999)) <= 0.1
            and ev_check["costmap_after"] == vref.get("costmaps")
        )
        modes_report[mode] = {
            **csv_check,
            **ev_check,
            "verified_events_json_match": verified_match,
        }

    # Cross-mode relative timing skew per event operation
    ops = [e["operation"] for e in next(iter(modes_report.values()))["scheduled_events"]]
    timing_skew = {}
    for idx, op in enumerate(ops):
        reqs = [modes_report[m]["scheduled_events"][idx]["requested_at"] for m in modes_report]
        acks = [modes_report[m]["scheduled_events"][idx]["acknowledged_at"] for m in modes_report]
        timing_skew[op] = {
            "req_min_s": min(reqs),
            "req_max_s": max(reqs),
            "req_skew_s": round(max(reqs) - min(reqs), 3),
            "ack_min_s": min(acks),
            "ack_max_s": max(acks),
            "ack_skew_s": round(max(acks) - min(acks), 3),
        }

    obstacle_impact = compute_obstacle_roadmap_impact(args.roadmap_dir, args.sites, args.upstream)

    all_passed = all(
        rep["matches_csv"]
        and rep["traj_cross_check_ok"]
        and rep["all_evidence_verified"]
        and rep["recomputed"]["completed_tasks"] == 9
        and rep["recomputed"]["execution_failures"] == 0
        and rep["unique_succeeded_count"] == 9
        and rep["succeeded_count"] == 9
        and len(rep["token_order_violations"]) == 0
        and rep["capability_and_sensor_ok"]
        and rep["d01_timing_s"]["executed_by"] == "robot_2"
        and sum(rep["costmap_before"].values()) == 0
        and sum(rep["costmap_after"].values()) > 0
        and rep["verified_events_json_match"]
        for rep in modes_report.values()
    ) and obstacle_impact["increased_pair_count"] > 0

    payload = {
        "all_passed": all_passed,
        "timing_skew_across_modes": timing_skew,
        "obstacle_roadmap_impact": obstacle_impact,
        "modes": modes_report,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
