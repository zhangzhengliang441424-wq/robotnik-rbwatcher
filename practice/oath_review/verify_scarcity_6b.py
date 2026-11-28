#!/usr/bin/env python3
"""Independent auditor for OATH-6b scarcity-aware ablation (offline 12-site + Gazebo static & dynamic)."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
REVIEW_DIR = Path(__file__).resolve().parent
for p in (str(REVIEW_DIR), str(OATH_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import benchmark_station as benchmark  # noqa: E402
from inspection import ALLOCATION_MODES  # noqa: E402
from verify_dynamic_6a import check_csv_match, check_events_and_tokens  # noqa: E402

DEFAULT_STAGE6B_DIR = REPO_ROOT / "practice" / "results" / "oath-stage6b-20261128"
DEFAULT_STAGE2_CSV = REPO_ROOT / "practice" / "results" / "oath-review-stage2" / "benchmark_station.csv"
DEFAULT_OUT = REPO_ROOT / "practice" / "results" / "oath-review-stage6b" / "audit_6b.json"

DETERMINISTIC_OFFLINE_KEYS = (
    "total_tasks",
    "feasible_tasks",
    "completed_tasks",
    "completion_rate_feasible",
    "completion_rate_total",
    "total_distance_m",
    "distance_robot_m",
    "distance_robot_2_m",
    "makespan_s",
    "alloc_rounds",
    "reassignments_events",
    "special_assign_wait_mean_s",
    "special_finish_wait_mean_s",
    "special_finish_wait_max_s",
    "idle_total_s",
    "idle_robot_s",
    "idle_robot_2_s",
    "offline_robot_s",
    "failure_or_blocked_count",
)


def parse_csv_val(raw: str) -> Any:
    if raw in ("True", "False"):
        return raw == "True"
    try:
        if "." in raw or "e" in raw or "E" in raw:
            return float(raw)
        return int(raw)
    except ValueError:
        return raw


def audit_offline_12site(stage6b_dir: Path, stage2_csv: Path) -> dict[str, Any]:
    with (stage6b_dir / "offline" / "offline_12site.csv").open(newline="", encoding="utf-8") as stream:
        csv_by_mode = {row["mode"]: row for row in csv.DictReader(stream)}
    stage2_by_key = {}
    if stage2_csv.is_file():
        with stage2_csv.open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                stage2_by_key[(row["scenario"], row["method"])] = row

    tasks, grid = benchmark.load_station_inputs(benchmark.DEFAULT_ROADMAP_DIR)
    order_json = json.loads((stage6b_dir / "offline" / "offline_execution_order.json").read_text(encoding="utf-8"))

    reports = {}
    for mode in ALLOCATION_MODES:
        recomputed = benchmark.run_single(benchmark.DEFAULT_UPSTREAM, grid, tasks, scenario="static", label=mode, mode=mode, batch_size=1)
        reported_row = csv_by_mode[mode]
        mismatches = {}
        for key in DETERMINISTIC_OFFLINE_KEYS:
            rep = parse_csv_val(reported_row[key])
            val = recomputed[key]
            if isinstance(val, float):
                if abs(val - float(rep)) > 1e-4:
                    mismatches[key] = {"recomputed": val, "reported": rep}
            elif val != rep:
                mismatches[key] = {"recomputed": val, "reported": rep}
        seq = order_json[mode]
        ord_by_gen = [item["task"] for item in seq if item["robot"] == "robot_2" and item["kind"] == 1]
        gen_ok = (
            len(ord_by_gen) == int(reported_row["generalist_ordinary_tasks"])
            and " ".join(ord_by_gen) == reported_row["generalist_ordinary_ids"]
        )
        reports[mode] = {
            "deterministic_matches_csv": len(mismatches) == 0,
            "mismatches": mismatches,
            "makespan_s": recomputed["makespan_s"],
            "total_distance_m": recomputed["total_distance_m"],
            "idle_robot_s": recomputed["idle_robot_s"],
            "generalist_ordinary_tasks": len(ord_by_gen),
            "generalist_ordinary_ids": ord_by_gen,
            "generalist_counts_ok": gen_ok,
        }

    # Check Stage-2 euclid_nearest continuity explicitly; note R7/R8 commit a03d493 explains dijkstra_nearest/oath delta vs Stage-2
    stage2_euclid = stage2_by_key.get(("static", "euclid_nearest"), {})
    euclid_matches_stage2 = bool(
        stage2_euclid
        and abs(reports["euclid_nearest"]["makespan_s"] - float(stage2_euclid["makespan_s"])) <= 1e-4
        and abs(reports["euclid_nearest"]["total_distance_m"] - float(stage2_euclid["total_distance_m"])) <= 1e-4
    )
    return {
        "euclid_matches_pre_r7_stage2": euclid_matches_stage2,
        "modes": reports,
        "passed": all(r["deterministic_matches_csv"] and r["generalist_counts_ok"] for r in reports.values()),
    }


def extract_scarcity_round_details(run_dir: Path) -> list[dict[str, Any]]:
    events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    t0 = next(float(e["sim_s"]) for e in events if e.get("event") == "allocation")
    rounds = []
    for ev in events:
        if ev.get("event") != "allocation":
            continue
        bids_summary = [
            {
                "robot": b["robot"],
                "kind": b.get("kind"),
                "tasks": b["tasks"],
                "score": round(float(b["score"]), 3),
                "scarcity_factor": b.get("scarcity_factor"),
                "reserved_kinds": b.get("reserved_kinds"),
            }
            for b in ev.get("bids", [])
        ]
        rounds.append(
            {
                "round": ev["round"],
                "rel_sim_s": round(float(ev["sim_s"]) - t0, 2),
                "batches": [(b["robot"], b["tasks"]) for b in ev["batches"]],
                "bids": bids_summary,
            }
        )
    return rounds


def audit_gazebo_table(csv_path: Path, expected_tasks: int, dynamic: bool) -> dict[str, Any]:
    with csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    modes_out = {}
    for row in rows:
        mode = row["mode"]
        run_dir = (REPO_ROOT / row["run_dir"]).resolve()
        csv_check = check_csv_match(mode, run_dir, row)
        status = json.loads((run_dir / "status.json").read_text(encoding="utf-8"))
        events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]

        # Recompute generalist ordinary count independently from events.jsonl
        robot2_k1 = [
            e["task"] for e in events
            if e.get("event") == "succeeded" and e.get("robot") == "robot_2" and status["tasks"][e["task"]]["kind"] == 1
        ]
        gen_ok = (
            len(robot2_k1) == int(row["generalist_ordinary_tasks"])
            and " ".join(robot2_k1) == row["generalist_ordinary_ids"]
        )

        extra: dict[str, Any] = {}
        if dynamic:
            ev_check = check_events_and_tokens(run_dir)
            extra.update(ev_check)
            dynamic_invariant_ok = (
                ev_check["succeeded_count"] == ev_check["unique_succeeded_count"] == expected_tasks
                and len(ev_check["token_order_violations"]) == 0
                and ev_check["capability_and_sensor_ok"]
                and ev_check["d01_timing_s"]["executed_by"] == "robot_2"
                and sum(ev_check["costmap_before"].values()) == 0
                and sum(ev_check["costmap_after"].values()) > 0
            )
        else:
            succeeded = [e for e in events if e.get("event") == "succeeded"]
            t0 = next(float(e["sim_s"]) for e in events if e.get("event") == "allocation")
            seq = {rid: [
                {"task": e["task"], "kind": status["tasks"][e["task"]]["kind"], "rel_sim_s": round(float(e["sim_s"]) - t0, 2)}
                for e in succeeded if e["robot"] == rid
            ] for rid in ("robot", "robot_2")}
            cap_ok = all(
                (status["tasks"][e["task"]]["kind"] == 2 and e["robot"] == "robot_2" and e["evidence"].endswith(".pcd"))
                or (status["tasks"][e["task"]]["kind"] == 1 and e["evidence"].endswith(".png"))
                for e in succeeded
            )
            extra = {
                "succeeded_count": len(succeeded),
                "unique_succeeded_count": len({e["task"] for e in succeeded}),
                "capability_and_sensor_ok": cap_ok,
                "robot_sequences": seq,
            }
            dynamic_invariant_ok = len(succeeded) == len({e["task"] for e in succeeded}) == expected_tasks and cap_ok

        if mode == "oath_scarcity":
            extra["scarcity_rounds"] = extract_scarcity_round_details(run_dir)

        ok = (
            csv_check["matches_csv"]
            and csv_check["traj_cross_check_ok"]
            and csv_check["all_evidence_verified"]
            and csv_check["recomputed"]["completed_tasks"] == expected_tasks
            and csv_check["recomputed"]["execution_failures"] == 0
            and gen_ok
            and dynamic_invariant_ok
        )
        modes_out[mode] = {
            "passed": ok,
            **csv_check,
            "generalist_counts_ok": gen_ok,
            "generalist_ordinary_tasks": len(robot2_k1),
            "generalist_ordinary_ids": robot2_k1,
            **extra,
        }

    skew = {}
    if dynamic:
        ops = [e["operation"] for e in next(iter(modes_out.values()))["scheduled_events"]]
        for idx, op in enumerate(ops):
            reqs = [modes_out[m]["scheduled_events"][idx]["requested_at"] for m in modes_out]
            acks = [modes_out[m]["scheduled_events"][idx]["acknowledged_at"] for m in modes_out]
            skew[op] = {
                "req_min_s": min(reqs),
                "req_max_s": max(reqs),
                "req_skew_s": round(max(reqs) - min(reqs), 3),
                "ack_min_s": min(acks),
                "ack_max_s": max(acks),
                "ack_skew_s": round(max(acks) - min(acks), 3),
            }

    return {
        "passed": list(modes_out.keys()) == list(ALLOCATION_MODES) and all(v["passed"] for v in modes_out.values()),
        "timing_skew_4mode": skew,
        "modes": modes_out,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage6b-dir", type=Path, default=DEFAULT_STAGE6B_DIR)
    parser.add_argument("--stage2-csv", type=Path, default=DEFAULT_STAGE2_CSV)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    offline = audit_offline_12site(args.stage6b_dir, args.stage2_csv)
    static_gz = audit_gazebo_table(args.stage6b_dir / "gazebo_static_benchmark.csv", expected_tasks=8, dynamic=False)
    dynamic_gz = audit_gazebo_table(args.stage6b_dir / "gazebo_dynamic_benchmark.csv", expected_tasks=9, dynamic=True)

    # Verify dynamic_event_comparison.json against independently parsed D01 waits
    dyn_cmp = json.loads((args.stage6b_dir / "dynamic_event_comparison.json").read_text(encoding="utf-8"))
    dyn_cmp_ok = all(
        abs(dynamic_gz["modes"][m]["d01_timing_s"]["assigned_after_added"] - dyn_cmp[m]["d01_assign_wait_sim_s"]) <= 0.1
        and abs(dynamic_gz["modes"][m]["d01_timing_s"]["finished_after_added"] - dyn_cmp[m]["d01_total_wait_sim_s"]) <= 0.1
        for m in ALLOCATION_MODES
    )

    all_passed = offline["passed"] and static_gz["passed"] and dynamic_gz["passed"] and dyn_cmp_ok
    payload = {
        "all_passed": all_passed,
        "dynamic_event_comparison_match": dyn_cmp_ok,
        "offline_12site": offline,
        "gazebo_static_8pt": static_gz,
        "gazebo_dynamic_9task": dynamic_gz,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
