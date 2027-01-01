#!/usr/bin/env python3
"""Controlled 3-baseline substation benchmark (euclid_nearest, dijkstra_nearest, oath)."""
from __future__ import annotations

import argparse
import csv
import heapq
import json
import os
import sys
from math import dist, inf, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter
from typing import Any

import numpy as np
from shapely.geometry import box

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
if str(OATH_DIR) not in sys.path:
    sys.path.insert(0, str(OATH_DIR))

from allocation_api import ExternalAllocator  # noqa: E402
from core import Robot, Task  # noqa: E402
from inspection import InspectionFleet, compatible  # noqa: E402
from policies import resolve_allocator_mode  # noqa: E402
from station_roadmap import StationRoadmap  # noqa: E402

DEFAULT_UPSTREAM = Path(os.environ.get("OATH_UPSTREAM", REPO_ROOT.parent / "references/OATH_Planner"))
DEFAULT_ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-20261128"
DEFAULT_OUT_DIR = REPO_ROOT / "practice" / "results" / "oath-review-stage2"


def load_station_inputs(roadmap_dir: Path) -> tuple[list[Task], dict[str, Any]]:
    tasks: list[Task] = []
    with (roadmap_dir / "targets.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            kind = 2 if row["type"].strip() == "special" else 1
            tasks.append(Task(row["task"].strip(), kind, (float(row["x"]), float(row["y"]))))
    with np.load(roadmap_dir / "occupancy.npz") as snap:
        grid = {
            "occupancy": snap["occupancy"].copy(),
            "resolution": float(snap["resolution"]),
            "origin": snap["origin"].copy(),
        }
    return tasks, grid


def shortest_vertex_path(
    graph: StationRoadmap,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
) -> list[tuple[float, float]]:
    if start_xy == goal_xy:
        return [start_xy]
    s_links = graph.connectors(start_xy)
    g_links = graph.connectors(goal_xy)
    if not s_links or not g_links:
        return []
    best_cost = inf
    best_chain: list[tuple[float, float]] = []
    for s_idx, s_cost in s_links:
        dist_map = {s_idx: 0.0}
        prev: dict[int, int] = {}
        pq = [(0.0, s_idx)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist_map.get(u, inf):
                continue
            for v, w in graph.graph[u]:
                nd = d + w
                if nd < dist_map.get(v, inf):
                    dist_map[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        for g_idx, g_cost in g_links:
            total = s_cost + dist_map.get(g_idx, inf) + g_cost
            if total < best_cost:
                best_cost = total
                chain = []
                cur: int | None = g_idx
                while cur is not None:
                    chain.append(graph.points[cur])
                    cur = prev.get(cur)
                chain.reverse()
                best_chain = [start_xy, *chain, goal_xy]
    return best_chain


def advance_along_path(
    path: list[tuple[float, float]],
    distance_traveled: float,
) -> tuple[float, float]:
    if not path:
        raise ValueError("Empty path")
    if len(path) == 1 or distance_traveled <= 0.0:
        return path[0]
    rem = distance_traveled
    for a, b in zip(path, path[1:]):
        seg = dist(a, b)
        if seg <= 1e-12:
            continue
        if rem <= seg:
            ratio = rem / seg
            return (a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1]))
        rem -= seg
    return path[-1]


def find_free_site_near(graph: StationRoadmap, target_xy: tuple[float, float], avoid: list[tuple[float, float]]) -> tuple[float, float]:
    """Return closest free off-vertex site near target_xy."""
    best = None
    best_d = inf
    for p in graph.points:
        d = dist(p, target_xy)
        if d < best_d and all(dist(p, a) > 1.0 for a in avoid):
            best = (round(p[0], 3), round(p[1], 3))
            if graph.point_allowed(best) and graph.connectors(best):
                best_d = d
    if best is None:
        raise RuntimeError("No free site available for dynamic special task")
    return best


def run_single(
    upstream: Path | None,
    grid: dict[str, Any],
    base_tasks: list[Task],
    *,
    scenario: str,
    label: str,
    mode: str,
    batch_size: int,
    dwell_s: float = 2.0,
) -> dict[str, Any]:
    candidate = (upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner") if upstream else None
    source_dir = candidate if (candidate and candidate.is_dir()) else None
    graph = StationRoadmap(
        source_dir,
        grid["occupancy"],
        grid["resolution"],
        grid["origin"],
        [t.pickup for t in base_tasks],
        radius=0.40,
        samples=2400,
    )
    robots = [
        Robot("robot", (0.0, 0.0), (1, 0), capacity=3, speed=0.50),
        Robot("robot_2", (0.0, -2.0), (1, 1), capacity=3, speed=0.25),
    ]
    resolved_mode, allocator_path = resolve_allocator_mode(mode)
    fleet = InspectionFleet(
        graph,
        robots,
        base_tasks,
        batch_size=batch_size,
        mode=resolved_mode,
    )
    allocator_tmp = TemporaryDirectory() if allocator_path else None
    allocator = (
        ExternalAllocator(
            allocator_path,
            Path(allocator_tmp.name),
            10.0,
            lambda: dict(fleet.snapshot(), api_version=1),
        )
        if allocator_path
        else None
    )
    if allocator is not None:
        fleet.allocator = allocator
    fleet.paused = False

    sim_t = 0.0
    in_flight: dict[str, dict[str, Any]] = {}
    robot_distance = {rid: 0.0 for rid in fleet.robots}
    idle_time = {rid: 0.0 for rid in fleet.robots}
    offline_time = {rid: 0.0 for rid in fleet.robots}
    release_time: dict[str, float] = {t.id: 0.0 for t in base_tasks}
    assign_time: dict[str, float] = {}
    complete_time: dict[str, float] = {}
    alloc_wall_times_s: list[float] = []

    dyn_xy = find_free_site_near(graph, (2.0, -14.0), [t.pickup for t in base_tasks])
    blocked_target = next(t for t in base_tasks if t.id == "P01")  # far south (-4.35, -59.34)

    scheduled_events: list[tuple[float, str]] = []
    if scenario == "dynamic":
        scheduled_events = [
            (20.0, "dyn_add_and_block"),
            (40.0, "robot_offline"),
            (70.0, "robot_online"),
        ]

    def dispatch_idle(now_t: float) -> None:
        t0 = perf_counter()
        fleet.allocate()
        wall = perf_counter() - t0
        if fleet.latest and fleet.latest.get("round", 0) > len(alloc_wall_times_s):
            alloc_wall_times_s.append(float(fleet.latest.get("duration_s", wall)))
        for rid in sorted(fleet.robots):
            if rid in in_flight or not fleet.online[rid]:
                continue
            job = fleet.next_job(rid)
            if job is not None:
                tid = job["task"]["id"]
                goal_xy = fleet.tasks[tid].pickup
                start_xy = fleet.robots[rid].xy
                leg_m = fleet.graph.distance(start_xy, goal_xy)
                if not isfinite(leg_m):
                    # Impossible leg cleanly rejected/failed
                    fleet.finish(rid, job["token"], "failed")
                    continue
                path = shortest_vertex_path(fleet.graph, start_xy, goal_xy)
                travel_s = leg_m / fleet.robots[rid].speed
                assign_time.setdefault(tid, now_t)
                in_flight[rid] = {
                    "task_id": tid,
                    "token": job["token"],
                    "start_t": now_t,
                    "arrive_t": now_t + travel_s,
                    "finish_t": now_t + travel_s + dwell_s,
                    "start_xy": start_xy,
                    "goal_xy": goal_xy,
                    "path": path,
                    "leg_m": leg_m,
                }

    def advance_time(next_t: float) -> None:
        nonlocal sim_t
        dt = max(0.0, next_t - sim_t)
        if dt > 0.0:
            for rid in fleet.robots:
                if not fleet.online[rid]:
                    offline_time[rid] += dt
                elif rid not in in_flight:
                    idle_time[rid] += dt
        sim_t = next_t

    try:
        guard = 0
        while guard < 300:
            guard += 1
            dispatch_idle(sim_t)

            # Find earliest completion or scheduled dynamic event
            candidates: list[tuple[float, str, str]] = []
            if scheduled_events:
                ev_t, ev_kind = scheduled_events[0]
                candidates.append((ev_t, "event", ev_kind))
            for rid, rec in in_flight.items():
                candidates.append((rec["finish_t"], "finish", rid))
            if not candidates:
                break

            next_t, kind, payload = min(candidates, key=lambda x: x[0])
            advance_time(next_t)

            if kind == "event":
                scheduled_events.pop(0)
                if payload == "dyn_add_and_block":
                    fleet.add_task(Task("DynSpecial", 2, dyn_xy, priority="high"))
                    release_time["DynSpecial"] = sim_t
                    bx, by = blocked_target.pickup
                    fleet.graph.add_obstacle(box(bx - 0.35, by - 0.35, bx + 0.35, by + 0.35))
                    fleet.geometry_changed()
                    # Cancel any in-flight robot whose target or path became blocked
                    for rid, rec in list(in_flight.items()):
                        if not fleet.graph.point_allowed(rec["goal_xy"]):
                            elapsed = sim_t - rec["start_t"]
                            moved_m = min(rec["leg_m"], elapsed * fleet.robots[rid].speed)
                            new_xy = advance_along_path(rec["path"], moved_m)
                            if fleet.graph.point_allowed(new_xy):
                                fleet.robots[rid] = Robot(rid, new_xy, fleet.robots[rid].capability, 3, fleet.robots[rid].speed)
                            robot_distance[rid] += moved_m
                            in_flight.pop(rid)
                            fleet.finish(rid, rec["token"], "interrupted")
                elif payload == "robot_offline":
                    fleet.set_online("robot", False)
                    if "robot" in in_flight:
                        rec = in_flight.pop("robot")
                        elapsed = sim_t - rec["start_t"]
                        moved_m = min(rec["leg_m"], elapsed * fleet.robots["robot"].speed)
                        new_xy = advance_along_path(rec["path"], moved_m)
                        fleet.robots["robot"] = Robot("robot", new_xy, (1, 0), 3, 0.50)
                        robot_distance["robot"] += moved_m
                        fleet.finish("robot", rec["token"], "interrupted")
                elif payload == "robot_online":
                    fleet.set_online("robot", True)
            else:
                rid = payload
                rec = in_flight.pop(rid)
                tid = rec["task_id"]
                assert compatible(fleet.robots[rid], fleet.tasks[tid])
                robot_distance[rid] += rec["leg_m"]
                fleet.robots[rid] = Robot(
                    rid,
                    rec["goal_xy"],
                    fleet.robots[rid].capability,
                    fleet.robots[rid].capacity,
                    fleet.robots[rid].speed,
                )
                ok = fleet.finish(rid, rec["token"], "succeeded", evidence=f"bench://{tid}.png")
                assert ok
                complete_time[tid] = sim_t
    finally:
        if allocator is not None:
            allocator.close()
        if allocator_tmp is not None:
            allocator_tmp.cleanup()

    counts = {state: list(fleet.status.values()).count(state) for state in set(fleet.status.values())}
    completed_n = counts.get("completed", 0)
    blocked_n = counts.get("blocked", 0)
    failed_n = counts.get("failed", 0)
    impossible_n = counts.get("impossible", 0)
    total_n = len(fleet.tasks)
    feasible_n = total_n - blocked_n - impossible_n

    special_assign_waits = [
        assign_time[tid] - release_time[tid]
        for tid, task in fleet.tasks.items()
        if task.kind == 2 and tid in assign_time
    ]
    special_finish_waits = [
        complete_time[tid] - release_time[tid]
        for tid, task in fleet.tasks.items()
        if task.kind == 2 and tid in complete_time
    ]
    event_reassignments = sum(ev["event"] in ("interrupted", "failed") for ev in fleet.events)

    return {
        "scenario": scenario,
        "method": label,
        "mode": mode,
        "batch_size": batch_size,
        "total_tasks": total_n,
        "feasible_tasks": feasible_n,
        "completed_tasks": completed_n,
        "completion_rate_feasible": round(completed_n / feasible_n, 4) if feasible_n else 0.0,
        "completion_rate_total": round(completed_n / total_n, 4) if total_n else 0.0,
        "total_distance_m": round(sum(robot_distance.values()), 4),
        "distance_robot_m": round(robot_distance["robot"], 4),
        "distance_robot_2_m": round(robot_distance["robot_2"], 4),
        "makespan_s": round(sim_t, 4),
        "alloc_rounds": fleet.round,
        "alloc_wall_ms_total": round(sum(alloc_wall_times_s) * 1000.0, 4),
        "alloc_wall_ms_mean": round((sum(alloc_wall_times_s) / len(alloc_wall_times_s)) * 1000.0, 4) if alloc_wall_times_s else 0.0,
        "reassignments_events": event_reassignments,
        "special_assign_wait_mean_s": round(float(np.mean(special_assign_waits)), 4) if special_assign_waits else 0.0,
        "special_finish_wait_mean_s": round(float(np.mean(special_finish_waits)), 4) if special_finish_waits else 0.0,
        "special_finish_wait_max_s": round(float(np.max(special_finish_waits)), 4) if special_finish_waits else 0.0,
        "idle_total_s": round(sum(idle_time.values()), 4),
        "idle_robot_s": round(idle_time["robot"], 4),
        "idle_robot_2_s": round(idle_time["robot_2"], 4),
        "offline_robot_s": round(offline_time["robot"], 4),
        "failure_or_blocked_count": blocked_n + failed_n + impossible_n,
        "task_counts": counts,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, default=DEFAULT_UPSTREAM)
    parser.add_argument("--roadmap-dir", type=Path, default=DEFAULT_ROADMAP_DIR)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    args = parser.parse_args()

    base_tasks, grid = load_station_inputs(args.roadmap_dir)
    configs = [
        ("euclid_nearest", "euclid_nearest", 1),
        ("dijkstra_nearest", "dijkstra_nearest", 1),
        ("oath_b1", "oath", 1),
        ("oath_b2", "oath", 2),
        ("oath_b3", "oath", 3),
    ]
    rows: list[dict[str, Any]] = []
    for scenario in ("static", "dynamic"):
        for label, mode, batch_size in configs:
            rows.append(
                run_single(
                    args.upstream,
                    grid,
                    base_tasks,
                    scenario=scenario,
                    label=label,
                    mode=mode,
                    batch_size=batch_size,
                )
            )

    args.out_dir.mkdir(parents=True, exist_ok=True)
    json_path = args.out_dir / "benchmark_station.json"
    csv_path = args.out_dir / "benchmark_station.csv"

    json_path.write_text(
        json.dumps(
            {
                "roadmap_dir": str(args.roadmap_dir),
                "robots": {
                    "robot": {"xy": [0.0, 0.0], "capability": [1, 0], "speed_mps": 0.50, "capacity": 3},
                    "robot_2": {"xy": [0.0, -2.0], "capability": [1, 1], "speed_mps": 0.25, "capacity": 3},
                },
                "dwell_s": 2.0,
                "distance_note": "All modes execute navigation legs measured along obstacle-aware StationRoadmap Dijkstra distances.",
                "results": rows,
            },
            indent=2,
            ensure_ascii=False,
        )
        + "\n",
        encoding="utf-8",
    )

    fieldnames = [k for k in rows[0] if k != "task_counts"]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row[k] for k in fieldnames})

    print(f"Wrote {len(rows)} benchmark runs to {json_path} and {csv_path}")


if __name__ == "__main__":
    main()
