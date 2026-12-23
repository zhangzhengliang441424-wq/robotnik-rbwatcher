#!/usr/bin/env python3
"""Summarize 3-mode Gazebo experiment directories into controlled 8-metric Table IV/V outputs."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

from analyze_live_run import audit_run

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT_DIR = REPO_ROOT / "practice" / "results" / "oath-review-stage2"


def summarize_mode(mode_label: str, run_dir: Path) -> dict[str, Any]:
    status = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
    audit = audit_run(run_dir.resolve(), REPO_ROOT)
    metrics = status.get("metrics", {})
    dist_map = metrics.get("distance_m", {})
    idle_map = metrics.get("idle_seconds", {})
    spec_wait = metrics.get("special_wait_seconds", {})
    tasks = status.get("tasks", {})

    total_tasks = len(tasks)
    completed = sum(1 for t in tasks.values() if t.get("state") == "completed")
    blocked = sum(1 for t in tasks.values() if t.get("state") == "blocked")
    failed = sum(1 for t in tasks.values() if t.get("state") == "failed")
    impossible = sum(1 for t in tasks.values() if t.get("state") == "impossible")
    feasible = total_tasks - blocked - impossible

    events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    added_at = {e["task"]: float(e["sim_s"]) for e in events if e.get("event") == "added"}
    done_at = {e["task"]: float(e["sim_s"]) for e in events if e.get("event") == "succeeded"}
    special_finish_waits = [
        done_at[tid] - added_at[tid]
        for tid, info in tasks.items()
        if info.get("kind") == 2 and tid in done_at and tid in added_at
    ]

    return {
        "mode": mode_label,
        "recorded_mode": status.get("mode"),
        "run_dir": str(run_dir.relative_to(REPO_ROOT) if run_dir.is_relative_to(REPO_ROOT) else run_dir),
        "total_tasks": total_tasks,
        "feasible_tasks": feasible,
        "completed_tasks": completed,
        # Keep the historical column for existing comparison scripts.
        "completion_rate": round(completed / feasible, 4) if feasible else 0.0,
        "completion_all": round(completed / total_tasks, 4) if total_tasks else None,
        "completion_feasible": round(completed / feasible, 4) if feasible else None,
        "impossible_tasks": impossible,
        "total_distance_m": round(float(sum(dist_map.values())), 4),
        "distance_robot_m": round(float(dist_map.get("robot", 0.0)), 4),
        "distance_robot_2_m": round(float(dist_map.get("robot_2", 0.0)), 4),
        "traj_cross_check_max_diff_m": round(
            max((v["abs_diff_m"] for v in audit["distance_cross_check"].values()), default=0.0), 4
        ),
        "makespan_sim_s": round(float(metrics.get("sim_seconds", 0.0)), 3),
        "makespan_wall_s": round(float(metrics.get("wall_seconds", 0.0)), 3),
        "alloc_rounds": int(status.get("round", 0)),
        "alloc_wall_ms_total": audit["alloc_solve_wall_ms"]["total"],
        "alloc_wall_ms_mean": audit["alloc_solve_wall_ms"]["mean"],
        "reassignments": int(metrics.get("reassignments", 0)),
        "interrupt_reassignments": int(metrics.get("interrupt_reassignments", 0)),
        "peer_reassignments": int(metrics.get("peer_reassignments", 0)),
        "special_assign_wait_mean_s": round(float(np.mean(list(spec_wait.values()))), 3) if spec_wait else 0.0,
        "special_assign_wait_max_s": round(float(np.max(list(spec_wait.values()))), 3) if spec_wait else 0.0,
        "special_finish_wait_mean_s": round(float(np.mean(special_finish_waits)), 3) if special_finish_waits else 0.0,
        "special_finish_wait_max_s": round(float(np.max(special_finish_waits)), 3) if special_finish_waits else 0.0,
        "idle_total_s": round(float(sum(idle_map.values())), 3),
        "idle_robot_s": round(float(idle_map.get("robot", 0.0)), 3),
        "idle_robot_2_s": round(float(idle_map.get("robot_2", 0.0)), 3),
        "execution_failures": int(metrics.get("execution_failures", 0)),
        "terminal_failed_tasks": failed,
        "blocked_tasks": blocked,
        "evidence_verified_count": sum(1 for item in audit["evidence_checks"] if item["exists_nonempty"]),
        "all_evidence_verified": audit["all_evidence_verified"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--euclid", type=Path, required=True)
    parser.add_argument("--dijkstra", type=Path, required=True)
    parser.add_argument("--oath", type=Path, required=True)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    args = parser.parse_args()

    rows = [
        summarize_mode("euclid_nearest", args.euclid.resolve()),
        summarize_mode("dijkstra_nearest", args.dijkstra.resolve()),
        summarize_mode("oath", args.oath.resolve()),
    ]
    args.out_dir.mkdir(parents=True, exist_ok=True)
    json_path = args.out_dir / "gazebo_benchmark_8pt.json"
    csv_path = args.out_dir / "gazebo_benchmark_8pt.csv"
    json_path.write_text(json.dumps({"runs": rows}, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    fieldnames = list(rows[0].keys())
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    print(json.dumps({"runs": rows}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
