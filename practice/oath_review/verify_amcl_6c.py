#!/usr/bin/env python3
"""Independent auditor for OATH-6c deliverables (0.8m recovery, AMCL 8/12-site runs, LTL-D* probe)."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from math import hypot, isfinite
from pathlib import Path
from statistics import median, quantiles
from typing import Any

import numpy as np
from shapely.geometry import Point, box

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
REVIEW_DIR = Path(__file__).resolve().parent
for p in (str(REVIEW_DIR), str(OATH_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from analyze_live_run import audit_run  # noqa: E402
from station_roadmap import StationRoadmap  # noqa: E402
from summarize_gazebo_bench import summarize_mode  # noqa: E402
from verify_scarcity_6b import parse_csv_val  # noqa: E402

DEFAULT_STAGE6C_DIR = REPO_ROOT / "practice" / "results" / "oath-stage6c-amcl-20261128"
DEFAULT_ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-20261128"
DEFAULT_UPSTREAM = REPO_ROOT.parent / "references" / "OATH_Planner"
DEFAULT_OUT = REPO_ROOT / "practice" / "results" / "oath-review-stage6c" / "audit_6c.json"
ROBOTS = ("robot", "robot_2")


def check_amcl_config(config_path: Path) -> dict[str, Any]:
    text = config_path.read_text(encoding="utf-8")
    has_r1 = "/robot/amcl" in text
    has_r2 = "/robot_2/amcl" in text
    has_truth_node = "_map_truth" in text or "truth_map" in text
    tf_broadcast_true_count = text.count("Boolean value is: True")
    return {
        "has_robot_amcl": has_r1,
        "has_robot_2_amcl": has_r2,
        "no_truth_tf_node": not has_truth_node,
        "tf_broadcast_true_count": tf_broadcast_true_count,
        "passed": has_r1 and has_r2 and (not has_truth_node) and tf_broadcast_true_count == 2,
    }


def recompute_localization_metrics(trial_dir: Path, summary: dict[str, Any]) -> dict[str, Any]:
    events = [json.loads(line) for line in (trial_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    starts = [float(e["sim_s"]) for e in events if e.get("event") == "executing"]
    stops = [float(e["sim_s"]) for e in events if e.get("event") in ("succeeded", "failed", "interrupted")]
    start = min(starts)
    stop = max(stops) if summary["outcome"] == "terminal" else start + float(summary["makespan_sim_s"])

    with (trial_dir / "localization.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    max_formula_diff = 0.0
    recomputed = {}
    matches = True
    for rid in ROBOTS:
        samples = [r for r in rows if r["robot"] == rid and start <= float(r["sim_s"]) <= stop]
        aligned = []
        for r in samples:
            err_col = float(r["error_m"])
            err_calc = hypot(float(r["truth_x"]) - float(r["tf_x"]), float(r["truth_y"]) - float(r["tf_y"]))
            max_formula_diff = max(max_formula_diff, abs(err_col - err_calc))
            if abs(float(r["sim_s"]) - float(r["tf_sim_s"])) <= 0.20:
                aligned.append(err_col)
        dist_m = sum(
            hypot(float(a["truth_x"]) - float(b["truth_x"]), float(a["truth_y"]) - float(b["truth_y"]))
            for a, b in zip(samples, samples[1:])
        )
        rec = {
            "gazebo_distance_m": round(dist_m, 4),
            "samples": len(samples),
            "aligned_samples": len(aligned),
            "median_error_m": round(median(aligned), 4),
            "p95_error_m": round(quantiles(aligned, n=20, method="inclusive")[-1], 4),
            "max_error_m": round(max(aligned), 4),
        }
        recomputed[rid] = rec
        reported = summary["localization"][rid]
        if (
            abs(dist_m - reported["gazebo_distance_m"]) > 1e-4
            or rec["samples"] != reported["samples"]
            or rec["aligned_samples"] != reported["aligned_samples"]
            or abs(rec["median_error_m"] - reported["median_error_m"]) > 1e-4
            or abs(rec["p95_error_m"] - reported["p95_error_m"]) > 1e-4
            or abs(rec["max_error_m"] - reported["max_error_m"]) > 1e-4
        ):
            matches = False

    return {
        "matches_summary_json": matches and max_formula_diff <= 1e-6,
        "max_error_formula_diff_m": round(max_formula_diff, 8),
        "robots": recomputed,
    }


def check_trial(case_name: str, trial_dir: Path, csv_row: dict[str, str], evidence_ref: dict[str, Any]) -> dict[str, Any]:
    summary = json.loads((trial_dir / "summary.json").read_text(encoding="utf-8"))
    raw_run_dir = (REPO_ROOT / summary["run_dir"]).resolve()
    recomputed_mode = summarize_mode(summary["mode"], raw_run_dir)
    live_audit = audit_run(raw_run_dir, REPO_ROOT)

    cfg = check_amcl_config(trial_dir / "localization-config.txt")
    loc = recompute_localization_metrics(trial_dir, summary)

    events = [json.loads(line) for line in (trial_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    status = json.loads((trial_dir / "status.json").read_text(encoding="utf-8"))
    succeeded = [e for e in events if e.get("event") == "succeeded"]
    completed_ids = sorted(e["task"] for e in succeeded)

    # Check copied samples exist & match event succeeded count, plus kind/capability rule
    sample_files = sorted((trial_dir / "samples").iterdir())
    samples_ok = (
        len(sample_files) == len(succeeded)
        and all(f.is_file() and f.stat().st_size > 0 for f in sample_files)
        and all(
            (status["tasks"][e["task"]]["kind"] == 2 and e["robot"] == "robot_2" and e["evidence"].endswith(".pcd"))
            or (status["tasks"][e["task"]]["kind"] == 1 and e["evidence"].endswith(".png"))
            for e in succeeded
        )
    )

    # Token order invariant on retries
    execs_by_task: dict[str, list[tuple[int, str]]] = {}
    for idx, ev in enumerate(events):
        if ev.get("event") == "executing":
            execs_by_task.setdefault(ev["task"], []).append((idx, ev["token"]))
    token_violations = []
    for tid, lst in execs_by_task.items():
        for a, b in zip(lst, lst[1:]):
            terms = [
                e for e in events[a[0] + 1 : b[0]]
                if e.get("token") == a[1] and e.get("event") in ("failed", "interrupted", "succeeded")
            ]
            if not terms or a[1] == b[1]:
                token_violations.append(tid)

    # Active tokens at end & failure/reassignment ledger
    active_at_end = {
        r["active"][0]: r["active"]
        for _, r in status["robots"].items()
        if r.get("active")
    }
    failures_by_task = {}
    for ev in events:
        if ev.get("event") == "failed":
            failures_by_task.setdefault(ev["task"], []).append(ev["robot"])

    with (trial_dir / "attempt_positions.csv").open(newline="", encoding="utf-8") as stream:
        attempt_rows = list(csv.DictReader(stream))

    csv_checks = {
        "completed": recomputed_mode["completed_tasks"] == int(csv_row["completed"]),
        "tasks": recomputed_mode["total_tasks"] == int(csv_row["tasks"]),
        "tf_distance_m": abs(recomputed_mode["total_distance_m"] - float(csv_row["tf_distance_m"])) <= 1e-4,
        "elapsed_sim_s": abs(recomputed_mode["makespan_sim_s"] - float(csv_row["elapsed_sim_s"])) <= 1e-3,
        "gazebo_distance_m": abs(
            sum(loc["robots"][r]["gazebo_distance_m"] for r in ROBOTS) - float(csv_row["gazebo_distance_m"])
        ) <= 1e-3,
        "navigation_failures": recomputed_mode["execution_failures"] == int(csv_row["navigation_failures"]),
        "reassignments": recomputed_mode["reassignments"] == int(csv_row["reassignments"]),
        "verified_artifacts": recomputed_mode["evidence_verified_count"] == int(csv_row["verified_artifacts"]),
    }

    nav2_log_findings: dict[str, Any] = {}
    if case_name == "twelve":
        log_text = (trial_dir / "gazebo-nav2.log").read_text(encoding="utf-8", errors="replace")
        nav2_log_findings = {
            "mentions_start_occupied": "Start occupied" in log_text,
            "mentions_goal_blocked_or_lethal": ("Goal was in lethal cost" in log_text or "lethal" in log_text.lower()),
            "mentions_zero_poses_in_plan": "Resulting plan has 0 poses in it" in log_text,
        }

    return {
        "passed": (
            cfg["passed"]
            and loc["matches_summary_json"]
            and samples_ok
            and live_audit["all_evidence_verified"]
            and recomputed_mode["traj_cross_check_max_diff_m"] == 0.0
            and len(token_violations) == 0
            and all(csv_checks.values())
            and completed_ids == sorted(evidence_ref["completed"])
        ),
        "config_auth": cfg,
        "localization_recheck": loc,
        "csv_checks": csv_checks,
        "recomputed_mode": recomputed_mode,
        "samples_verified_count": len(sample_files),
        "token_order_violations": token_violations,
        "completed_tasks": completed_ids,
        "failures_by_task": failures_by_task,
        "peer_reassignments": recomputed_mode["peer_reassignments"],
        "active_at_end": status["robots"],
        "active_tokens_summary": {rid: r["active"] for rid, r in status["robots"].items() if r.get("active")},
        "attempt_positions_count": len(attempt_rows),
        "p03_attempt_offsets": [
            {k: r[k] for k in ("task", "robot", "outcome", "distance_to_goal_m", "tf_error_m")}
            for r in attempt_rows if r["task"] == "P03"
        ],
        "nav2_log_findings": nav2_log_findings,
    }


def check_recovery_bounds(roadmap_dir: Path, upstream: Path) -> dict[str, Any]:
    with (roadmap_dir / "targets.csv").open(newline="", encoding="utf-8") as stream:
        pts = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(stream)]
    candidate = (upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner") if upstream else None
    with np.load(roadmap_dir / "occupancy.npz") as snap:
        graph = StationRoadmap(
            candidate if (candidate and candidate.is_dir()) else None,
            snap["occupancy"],
            float(snap["resolution"]),
            snap["origin"],
            pts,
            0.40,
            2400,
        )

    # Locate a real coordinate that is free cell in occupancy, outside allowed polygon (margin), and within 0.6m of a graph vertex
    res = graph.resolution
    origin = graph.grid_origin
    free_indices = np.argwhere(graph.free_cells)
    margin_pt = None
    margin_snap = None
    for row, col in free_indices[::17]:
        xy = tuple((np.array([col + 0.5, row + 0.5]) * res @ graph.grid_rotation.T + origin).tolist())
        if not graph.connectors(xy):
            snap_res = graph.recovery_start(xy, 0.8)
            if snap_res is not None and 0.05 < snap_res[1] <= 0.75:
                margin_pt = (round(xy[0], 4), round(xy[1], 4))
                margin_snap = snap_res
                break

    assert margin_pt is not None and margin_snap is not None, "Expected at least one known-free clearance-margin test point"
    d_rec = graph.robot_distance(margin_pt, pts[0])
    far_outside = (99.0, 99.0)
    far_snap = graph.recovery_start(far_outside, 0.8)
    far_dist = graph.robot_distance(far_outside, pts[0])

    # Occupied / unknown cell check
    occ_idx = np.argwhere(~graph.free_cells)[0]
    occ_xy = tuple((np.array([occ_idx[1] + 0.5, occ_idx[0] + 0.5]) * res @ graph.grid_rotation.T + origin).tolist())
    occ_snap = graph.recovery_start(occ_xy, 0.8)

    # Dynamic obstacle invalidates recovery edge across the chord
    vx, vy = graph.points[margin_snap[0]]
    mx, my = (margin_pt[0] + vx) / 2.0, (margin_pt[1] + vy) / 2.0
    chord_obs = box(mx - 0.15, my - 0.15, mx + 0.15, my + 0.15)
    after_vis = StationRoadmap.recovery_visible(graph, margin_pt, (vx, vy))
    graph.add_obstacle(chord_obs)
    blocked_after_obs = not graph.recovery_visible(margin_pt, (vx, vy))

    passed = (
        after_vis
        and isfinite(d_rec)
        and margin_snap[1] <= 0.8
        and far_snap is None
        and not isfinite(far_dist)
        and occ_snap is None
        and blocked_after_obs
    )
    return {
        "passed": passed,
        "margin_point": margin_pt,
        "margin_snap_distance_m": round(margin_snap[1], 4),
        "robot_distance_finite": isfinite(d_rec),
        "far_outside_rejected": far_snap is None and not isfinite(far_dist),
        "occupied_cell_rejected": occ_snap is None,
        "obstacle_invalidates_recovery_chord": blocked_after_obs,
    }


def check_ltl_logs(ltl_dir: Path) -> dict[str, Any]:
    build_txt = (ltl_dir / "ros-build-and-buchi.log").read_text(encoding="utf-8", errors="replace")
    smoke_txt = (ltl_dir / "dstar-smoke.log").read_text(encoding="utf-8", errors="replace")
    probe_txt = (ltl_dir / "dstar-queue-probe.log").read_text(encoding="utf-8", errors="replace")
    checks = {
        "ltl2ba_built": "Finished <<< ltl2ba" in build_txt,
        "upstream_empty_queue_error": "ValueError: min() iterable argument is empty" in smoke_txt,
        "patched_dstar_reroute_pass": "PASS: upstream D* preserved ordered task visits after deleting a route edge" in probe_txt,
    }
    return {"passed": all(checks.values()), **checks}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage6c-dir", type=Path, default=DEFAULT_STAGE6C_DIR)
    parser.add_argument("--roadmap-dir", type=Path, default=DEFAULT_ROADMAP_DIR)
    parser.add_argument("--upstream", type=Path, default=DEFAULT_UPSTREAM)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    with (args.stage6c_dir / "localization_comparison.csv").open(newline="", encoding="utf-8") as stream:
        csv_by_case = {
            (r["case"], r["localization"]): r for r in csv.DictReader(stream)
        }
    evidence_ref = json.loads((args.stage6c_dir / "evidence_audit.json").read_text(encoding="utf-8"))

    eight_report = check_trial("eight", args.stage6c_dir / "eight", csv_by_case[("eight", "amcl")], evidence_ref["eight"])
    twelve_report = check_trial("twelve", args.stage6c_dir / "twelve", csv_by_case[("twelve", "amcl")], evidence_ref["twelve"])
    recovery_report = check_recovery_bounds(args.roadmap_dir, args.upstream)
    ltl_report = check_ltl_logs(args.stage6c_dir / "ltl")

    all_passed = (
        eight_report["passed"]
        and twelve_report["passed"]
        and recovery_report["passed"]
        and ltl_report["passed"]
    )
    payload = {
        "all_passed": all_passed,
        "recovery_0_8m": recovery_report,
        "eight_amcl": eight_report,
        "twelve_amcl": twelve_report,
        "ltl_dstar_offline": ltl_report,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
