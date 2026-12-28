#!/usr/bin/env python3
"""Independent auditor for host live OATH run artifacts (events.jsonl, trajectory.csv, status.json)."""
from __future__ import annotations

import argparse
from io import StringIO
import csv
import json
from math import hypot
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO_ROOT / "practice" / "results" / "oath-review-stage2" / "live_audit.json"


def map_container_evidence_path(raw: str, repo_root: Path) -> Path | None:
    if not raw:
        return None
    if raw.startswith("/practice/"):
        return repo_root / raw.lstrip("/")
    if raw.startswith("/work/practice/"):
        return repo_root / raw.removeprefix("/work/")
    return Path(raw)


def audit_run(run_dir: Path, repo_root: Path) -> dict[str, Any]:
    events_path = run_dir / "events.jsonl"
    traj_path = run_dir / "trajectory.csv"
    status_path = run_dir / "status.json"

    events = [json.loads(line) for line in events_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    status = json.loads(status_path.read_text(encoding="utf-8"))

    # Recompute trajectory distances from trajectory.csv
    last_xy: dict[str, tuple[float, float]] = {}
    traj_dist: dict[str, float] = {}
    first_sim_s: float | None = None
    last_sim_s: float | None = None
    traj_rows = 0

    sim_seconds_reported = float(status.get("metrics", {}).get("sim_seconds", 0.0))
    # Infer execution window [started_sim, finished_sim] if terminal
    exec_events = [e for e in events if e.get("event") in ("executing", "succeeded", "failed", "interrupted")]
    max_ev_sim = max((float(e['sim_s'] or 0.) for e in exec_events), default=0.0)
    # Use trajectory final sim_s or max event sim_s
    with (traj_path.open(newline="", encoding="utf-8") if traj_path.exists() else StringIO()) as stream:
        reader = csv.DictReader(stream)
        for row in reader:
            traj_rows += 1
            sim_s = float(row["sim_s"])
            if first_sim_s is None:
                first_sim_s = sim_s
            last_sim_s = sim_s

    terminal = set(status.get("metrics", {}).get("task_counts", {}).keys()) <= {"completed", "failed", "blocked", "impossible"}
    finished_sim = max_ev_sim if (terminal and events) else (last_sim_s or max_ev_sim)
    started_sim = finished_sim - sim_seconds_reported if sim_seconds_reported > 0 else (first_sim_s or 0.0)

    with (traj_path.open(newline="", encoding="utf-8") if traj_path.exists() else StringIO()) as stream:
        for row in csv.DictReader(stream):
            sim_s = float(row["sim_s"])
            if sim_s < started_sim - 1e-6 or sim_s > finished_sim + 1e-6:
                continue
            rid = row["robot"]
            xy = (float(row["x"]), float(row["y"]))
            if rid in last_xy:
                traj_dist[rid] = traj_dist.get(rid, 0.0) + hypot(xy[0] - last_xy[rid][0], xy[1] - last_xy[rid][1])
            last_xy[rid] = xy

    # Audit events: rounds, solve wall times, duplicate dispatch, special wait, evidence files
    alloc_events = [e for e in events if e.get("event") == "allocation"]
    alloc_ms = [float(e.get("duration_s", 0.0)) * 1000.0 for e in alloc_events]
    succeeded_events = [e for e in events if e.get("event") == "succeeded"]
    added_at = {e["task"]: max(started_sim, float(e["sim_s"] or 0.)) for e in events if e.get("event") == "added"}
    exec_first: dict[str, float] = {}
    for e in exec_events:
        if e.get("event") == "executing":
            exec_first.setdefault(e["task"], float(e["sim_s"]))

    evidence_checks = []
    for e in succeeded_events:
        ev_raw = e.get("evidence", "")
        mapped = map_container_evidence_path(ev_raw, repo_root)
        if mapped is not None and not mapped.is_absolute():
            mapped = run_dir / mapped
        exists = mapped is not None and mapped.is_file()
        size_bytes = mapped.stat().st_size if exists and mapped is not None else 0
        evidence_checks.append(
            {
                "task": e["task"],
                "robot": e["robot"],
                "container_path": ev_raw,
                "host_path": str(mapped) if mapped else None,
                "exists_nonempty": exists and size_bytes > 0,
                "size_bytes": size_bytes,
            }
        )

    reported_dist = status.get("metrics", {}).get("distance_m", {})
    dist_comparison = {
        rid: {
            "reported_m": round(float(reported_dist.get(rid, 0.0)), 4),
            "recomputed_window_m": round(float(traj_dist.get(rid, 0.0)), 4),
            "abs_diff_m": round(abs(float(reported_dist.get(rid, 0.0)) - float(traj_dist.get(rid, 0.0))), 4),
        }
        for rid in sorted(set(reported_dist) | set(traj_dist))
    }

    return {
        "run_dir": str(run_dir.relative_to(repo_root) if run_dir.is_relative_to(repo_root) else run_dir),
        "mode": status.get("mode"),
        "rounds": status.get("round"),
        "revision": status.get("revision"),
        "paused": status.get("paused"),
        "trajectory_rows": traj_rows,
        "inferred_window_sim_s": {"started_sim": round(started_sim, 3), "finished_sim": round(finished_sim, 3)},
        "reported_metrics": status.get("metrics", {}),
        "distance_cross_check": dist_comparison,
        "alloc_solve_wall_ms": {
            "count": len(alloc_ms),
            "total": round(sum(alloc_ms), 3),
            "mean": round(sum(alloc_ms) / len(alloc_ms), 3) if alloc_ms else 0.0,
            "max": round(max(alloc_ms), 3) if alloc_ms else 0.0,
        },
        "special_first_exec_wait_from_events_s": {
            tid: round(exec_first[tid] - added_at[tid], 3)
            for tid, info in status.get("tasks", {}).items()
            if info.get("kind") == 2 and tid in exec_first and tid in added_at
        },
        "reassignments_in_events": sum(e.get("event") in ("interrupted", "failed") for e in events),
        "duplicate_succeeded_tasks": len(succeeded_events) != len({e["task"] for e in succeeded_events}),
        "evidence_checks": evidence_checks,
        "all_evidence_verified": len(evidence_checks) > 0 and all(item["exists_nonempty"] for item in evidence_checks) and len(evidence_checks) == len(succeeded_events),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    audits = [audit_run(run_dir.resolve(), REPO_ROOT) for run_dir in args.runs]
    payload = {"runs": audits}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
