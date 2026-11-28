#!/usr/bin/env python3
"""Independent Stage-2 verification suite for OATH InspectionFleet & StationRoadmap (Case 1-6)."""
from __future__ import annotations

import argparse
import csv
import heapq
import json
import sys
from math import dist, inf, isfinite
from pathlib import Path
from typing import Any

import numpy as np
from shapely.geometry import box

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
if str(OATH_DIR) not in sys.path:
    sys.path.insert(0, str(OATH_DIR))

from core import Robot, Task  # noqa: E402
from inspection import InspectionFleet, PRIORITY, compatible  # noqa: E402
from station_roadmap import StationRoadmap  # noqa: E402

DEFAULT_UPSTREAM = Path("/home/liang/文档/ChatGPT/作业：找项目/references/OATH_Planner")
DEFAULT_ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-20261128"
DEFAULT_OUT = REPO_ROOT / "practice" / "results" / "oath-review-stage2" / "dynamic_cases.json"


def load_station_inputs(roadmap_dir: Path) -> tuple[list[Task], dict[str, Any]]:
    """Load the 12 substation targets and occupancy grid snapshot."""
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


def build_station_graph(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> StationRoadmap:
    """Construct a real StationRoadmap matching live.py parameters."""
    source = upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner"
    return StationRoadmap(
        source,
        grid["occupancy"],
        grid["resolution"],
        grid["origin"],
        [t.pickup for t in tasks],
        radius=0.40,
        samples=2400,
    )


def make_station_robots() -> list[Robot]:
    """Substation heterogeneous dual-robot team matching live.py."""
    return [
        Robot("robot", (0.0, 0.0), (1, 0), capacity=3, speed=0.50),
        Robot("robot_2", (0.0, -2.0), (1, 1), capacity=3, speed=0.25),
    ]


def shortest_vertex_path(graph: StationRoadmap, start_xy: tuple[float, float], goal_xy: tuple[float, float]) -> list[tuple[float, float]]:
    """Recover an actual waypoint polyline between two graph points using Dijkstra."""
    s_links = graph.connectors(start_xy)
    g_links = graph.connectors(goal_xy)
    if not s_links or not g_links:
        return []
    best_cost = inf
    best_path: list[tuple[float, float]] = []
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
                best_path = [start_xy, *chain, goal_xy]
    return best_path


def find_unused_allowed_point(graph: StationRoadmap, avoid_xy: list[tuple[float, float]]) -> tuple[float, float]:
    """Find an allowed free-space coordinate off the existing graph vertices."""
    for p in graph.points:
        for dx, dy in ((0.18, 0.0), (-0.18, 0.0), (0.0, 0.18), (0.0, -0.18)):
            cand = (round(p[0] + dx, 4), round(p[1] + dy, 4))
            if (
                cand not in graph.index
                and graph.point_allowed(cand)
                and graph.connectors(cand)
                and all(dist(cand, a) > 0.15 for a in avoid_xy)
            ):
                return cand
    raise RuntimeError("Could not find an unused collision-free point off roadmap vertices")


def simulate_fleet(
    fleet: InspectionFleet,
    dwell_s: float = 2.0,
    max_rounds: int = 80,
) -> dict[str, Any]:
    """Drive discrete-event execution to completion (or max_rounds) using roadmap travel times."""
    sim_t = 0.0
    in_flight: dict[str, tuple[float, str, str, float]] = {}  # robot -> (finish_t, tid, token, leg_m)
    completed_order: list[dict[str, Any]] = []
    robot_distance = {rid: 0.0 for rid in fleet.robots}
    step_guard = 0

    while step_guard < max_rounds:
        step_guard += 1
        fleet.allocate()
        for rid in sorted(fleet.robots):
            if rid not in in_flight:
                job = fleet.next_job(rid)
                if job is not None:
                    tid = job["task"]["id"]
                    tok = job["token"]
                    leg = fleet.graph.distance(fleet.robots[rid].xy, fleet.tasks[tid].pickup)
                    assert isfinite(leg), f"Infinite leg assigned to {rid} for {tid}"
                    assert compatible(fleet.robots[rid], fleet.tasks[tid]), (
                        f"Incompatible task {tid} (kind={fleet.tasks[tid].kind}) assigned to {rid}"
                    )
                    dur = leg / fleet.robots[rid].speed + dwell_s
                    in_flight[rid] = (sim_t + dur, tid, tok, leg)
        if not in_flight:
            break
        next_rid = min(in_flight, key=lambda r: in_flight[r][0])
        finish_t, tid, tok, leg = in_flight.pop(next_rid)
        sim_t = finish_t
        target_xy = fleet.tasks[tid].pickup
        fleet.robots[next_rid] = Robot(
            next_rid,
            target_xy,
            fleet.robots[next_rid].capability,
            fleet.robots[next_rid].capacity,
            fleet.robots[next_rid].speed,
        )
        robot_distance[next_rid] += leg
        ok = fleet.finish(next_rid, tok, "succeeded", evidence=f"sim://{tid}.png")
        assert ok, f"fleet.finish returned False for {next_rid} / {tid}"
        completed_order.append({"t_s": round(sim_t, 4), "robot": next_rid, "task": tid, "leg_m": round(leg, 4)})

    return {
        "sim_makespan_s": round(sim_t, 4),
        "rounds": fleet.round,
        "status": dict(fleet.status),
        "completed_count": len(completed_order),
        "completed_order": completed_order,
        "robot_distance_m": {k: round(v, 4) for k, v in robot_distance.items()},
        "duplicate_completions": len(completed_order) != len({item["task"] for item in completed_order}),
    }


def run_case1(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 1: Normal heterogeneous 12-site substation allocation."""
    graph = build_station_graph(upstream, grid, tasks)
    robots = make_station_robots()
    fleet = InspectionFleet(
        graph,
        robots,
        tasks,
        upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py",
        batch_size=3,
        mode="oath",
    )
    fleet.paused = False
    sim = simulate_fleet(fleet)
    special_by_robot = {
        item["task"]: item["robot"]
        for item in sim["completed_order"]
        if fleet.tasks[item["task"]].kind == 2
    }
    passed = (
        sim["completed_count"] == 12
        and not sim["duplicate_completions"]
        and all(v == "completed" for v in sim["status"].values())
        and all(rid == "robot_2" for rid in special_by_robot.values())
    )
    return {
        "status": "PASS" if passed else "FAIL",
        "details": sim,
        "special_task_executors": special_by_robot,
    }


def run_case2(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 2: Dynamic task injection mid-execution & off-vertex anchor connection."""
    graph = build_station_graph(upstream, grid, tasks)
    robots = make_station_robots()
    fleet = InspectionFleet(
        graph,
        robots,
        tasks,
        upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py",
        batch_size=1,
        mode="oath",
    )
    fleet.paused = False
    fleet.allocate()
    r1_job = fleet.next_job("robot")
    r2_job = fleet.next_job("robot_2")
    assert r1_job is not None and r2_job is not None
    rev_before = graph.revision
    new_xy = find_unused_allowed_point(graph, [t.pickup for t in tasks])
    fleet.add_task(Task("DynNew1", 1, new_xy, priority="normal"))
    assert fleet.finish("robot", r1_job["token"], "succeeded", evidence="sim://first.png")
    fleet.robots["robot"] = Robot("robot", fleet.tasks[r1_job["task"]["id"]].pickup, (1, 0), 3, 0.50)
    fleet.allocate()
    assert new_xy in graph.index, "allocate() failed to anchor dynamically added task"
    rev_after = graph.revision

    # Complete robot_2's first job, then finish everything cleanly via discrete simulation
    fleet.robots["robot_2"] = Robot("robot_2", fleet.tasks[r2_job["task"]["id"]].pickup, (1, 1), 3, 0.25)
    assert fleet.finish("robot_2", r2_job["token"], "succeeded", evidence="sim://r2_first.png")
    # Clear any active job assigned to robot in that allocate() call before loop
    r1_second = fleet.next_job("robot")
    if r1_second is not None:
        fleet.robots["robot"] = Robot("robot", fleet.tasks[r1_second["task"]["id"]].pickup, (1, 0), 3, 0.50)
        assert fleet.finish("robot", r1_second["token"], "succeeded", evidence="sim://r1_second.png")
    rest = simulate_fleet(fleet)
    passed = (
        rest["status"].get("DynNew1") == "completed"
        and all(v == "completed" for v in rest["status"].values())
        and len(rest["status"]) == 13
        and rev_after > rev_before
    )
    return {
        "status": "PASS" if passed else "FAIL",
        "new_task_xy": list(new_xy),
        "revision_before_alloc": rev_before,
        "revision_after_anchor": rev_after,
        "final_task_count": len(rest["status"]),
        "dyn_task_state": rest["status"].get("DynNew1"),
    }


def run_case3(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 3: Dynamic obstacle blocking a task & corridor obstacle cache invalidation."""
    # 3a: Direct task-blocking obstacle
    graph = build_station_graph(upstream, grid, tasks)
    robots = make_station_robots()
    fleet = InspectionFleet(
        graph,
        robots,
        tasks,
        upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py",
        batch_size=2,
        mode="oath",
    )
    fleet.paused = False
    target = tasks[7]  # P08
    dist_before_block = graph.distance(robots[0].xy, target.pickup)
    rev0 = graph.revision
    ox, oy = target.pickup
    graph.add_obstacle(box(ox - 0.3, oy - 0.3, ox + 0.3, oy + 0.3))
    fleet.geometry_changed()
    rev1 = graph.revision
    dist_after_block = graph.distance(robots[0].xy, target.pickup)
    sim = simulate_fleet(fleet)
    all_edges_visible = all(graph.visible(graph.points[a], graph.points[b]) for a, b in graph.edges)

    # 3b: Corridor obstacle invalidation between two reachable tasks without covering endpoints
    graph_b = build_station_graph(upstream, grid, tasks)
    a_xy, b_xy = tasks[2].pickup, tasks[8].pickup  # P03 -> P09 across station corridor
    d_corridor_before = graph_b.distance(a_xy, b_xy)
    poly_path = shortest_vertex_path(graph_b, a_xy, b_xy)
    corridor_tested = False
    d_corridor_after = d_corridor_before
    obs_xy = None
    # Pick an interior vertex at least 1.5m from both endpoints
    for pt in poly_path[1:-1]:
        if dist(pt, a_xy) > 1.5 and dist(pt, b_xy) > 1.5:
            obs_xy = pt
            graph_b.add_obstacle(box(pt[0] - 0.4, pt[1] - 0.4, pt[0] + 0.4, pt[1] + 0.4))
            d_corridor_after = graph_b.distance(a_xy, b_xy)
            corridor_tested = graph_b.point_allowed(a_xy) and graph_b.point_allowed(b_xy)
            if corridor_tested and (d_corridor_after > d_corridor_before + 1e-4 or not isfinite(d_corridor_after)):
                break
    edges_visible_b = all(graph_b.visible(graph_b.points[a], graph_b.points[b]) for a, b in graph_b.edges)

    passed = (
        isfinite(dist_before_block)
        and not isfinite(dist_after_block)
        and rev1 > rev0
        and sim["status"][target.id] == "blocked"
        and sim["completed_count"] == 11
        and all_edges_visible
        and corridor_tested
        and (d_corridor_after > d_corridor_before + 1e-4 or not isfinite(d_corridor_after))
        and edges_visible_b
    )
    return {
        "status": "PASS" if passed else "FAIL",
        "task_block_3a": {
            "blocked_task": target.id,
            "dist_before_m": round(dist_before_block, 4),
            "dist_after_inf": not isfinite(dist_after_block),
            "revision_before": rev0,
            "revision_after": rev1,
            "task_state": sim["status"][target.id],
            "remaining_completed": sim["completed_count"],
            "all_edges_collision_free": all_edges_visible,
        },
        "corridor_detour_3b": {
            "pair": [tasks[2].id, tasks[8].id],
            "obstacle_xy": list(obs_xy) if obs_xy else None,
            "dist_before_m": round(d_corridor_before, 4),
            "dist_after_m": None if not isfinite(d_corridor_after) else round(d_corridor_after, 4),
            "dist_increased_or_cut": d_corridor_after > d_corridor_before + 1e-4 or not isfinite(d_corridor_after),
            "all_edges_collision_free": edges_visible_b,
        },
    }


def run_case4(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 4: Dynamic priority escalation (4a single free robot, 4b dual-idle starvation probe)."""
    source_node = upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py"

    # 4a: Single free robot picks newly escalated high-priority task immediately
    graph_a = build_station_graph(upstream, grid, tasks)
    robots_a = make_station_robots()
    fleet_a = InspectionFleet(graph_a, robots_a, tasks, source_node, batch_size=2, mode="oath")
    fleet_a.paused = False
    fleet_a.set_online("robot", False)  # only robot_2 active
    target_high = "P01"  # furthest normal task (-4.35, -59.34), would not normally be first!
    fleet_a.set_priority(target_high, "high")
    fleet_a.allocate()
    batches_4a = fleet_a.latest.get("batches", [])
    chosen_4a = [t for b in batches_4a for t in b["tasks"]]
    single_ok = target_high in chosen_4a

    # 4b: Both heterogeneous robots idle, 1 kind=1 task escalated to 'high'
    graph_b = build_station_graph(upstream, grid, tasks)
    robots_b = make_station_robots()
    fleet_b = InspectionFleet(graph_b, robots_b, tasks, source_node, batch_size=2, mode="oath")
    fleet_b.paused = False
    fleet_b.set_priority("P01", "high")
    fleet_b.allocate()
    bids_4b = fleet_b.latest.get("bids", [])
    batches_4b = fleet_b.latest.get("batches", [])
    nonzero_bids_per_robot = {
        rid: sum(1 for b in bids_4b if b["robot"] == rid and b["score"] > 0.0)
        for rid in ("robot", "robot_2")
    }
    dual_assigned = len(batches_4b) == 2

    return {
        "status": "DEFECT_REPRODUCED" if (single_ok and not dual_assigned) else ("PASS" if single_ok else "FAIL"),
        "single_free_robot_4a": {
            "passed": single_ok,
            "escalated_task": target_high,
            "assigned_batches": batches_4a,
        },
        "dual_idle_starvation_probe_4b": {
            "escalated_kind1_task": "P01",
            "batches_assigned_count": len(batches_4b),
            "assigned_batches": batches_4b,
            "nonzero_bid_clusters_per_robot": nonzero_bids_per_robot,
            "starvation_observed": not dual_assigned,
            "cause_ref": "practice/oath/inspection.py:235-254 (top_priorities masks other clusters to score=0.0 for both idle robots)",
        },
    }


def run_case5(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 5: Asynchronous completion triggers reclustering while peer stays busy."""
    graph = build_station_graph(upstream, grid, tasks)
    robots = make_station_robots()
    fleet = InspectionFleet(
        graph,
        robots,
        tasks,
        upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py",
        batch_size=2,
        mode="oath",
    )
    fleet.paused = False
    fleet.allocate()
    r1_job = fleet.next_job("robot")
    r2_job = fleet.next_job("robot_2")
    assert r1_job is not None and r2_job is not None
    r2_active_before = fleet.active["robot_2"]
    r2_queue_before = list(fleet.queues["robot_2"])

    # Drain robot's remaining queue asynchronously while robot_2 stays busy on r2_job
    r1_cur = r1_job
    while r1_cur is not None:
        tid = r1_cur["task"]["id"]
        fleet.robots["robot"] = Robot("robot", fleet.tasks[tid].pickup, (1, 0), 3, 0.50)
        assert fleet.finish("robot", r1_cur["token"], "succeeded", evidence=f"sim://{tid}.png")
        r1_cur = fleet.next_job("robot")

    round_before = fleet.round
    fleet.allocate()
    round_after = fleet.round
    r2_active_after = fleet.active.get("robot_2")
    r2_queue_after = list(fleet.queues["robot_2"])
    r1_new_batch = [b for b in fleet.latest.get("batches", []) if b["robot"] == "robot"]

    passed = (
        round_after == round_before + 1
        and len(r1_new_batch) == 1
        and r2_active_after == r2_active_before
        and r2_queue_after == r2_queue_before
        and all(b["robot"] != "robot_2" for b in fleet.latest.get("batches", []))
    )
    return {
        "status": "PASS" if passed else "FAIL",
        "round_before": round_before,
        "round_after": round_after,
        "robot_reclustered_batch": r1_new_batch,
        "robot2_untouched_active": list(r2_active_after) if r2_active_after else None,
        "robot2_untouched_queue": r2_queue_after,
    }


def run_case6(upstream: Path, grid: dict[str, Any], tasks: list[Task]) -> dict[str, Any]:
    """Case 6: Capability incompatibility (6a), navigation failure/retry cap (6b), and extended offline takeover (6c)."""
    source_node = upstream / "lmco/ltl_automaton_planner/ltl_automaton_planner/nodes/taskassign_cluster_node.py"
    graph = build_station_graph(upstream, grid, tasks)
    robots = make_station_robots()
    sub_tasks = [
        Task("Norm1", 1, tasks[10].pickup),   # P11
        Task("Norm2", 1, tasks[1].pickup),    # P02
        Task("Spec1", 2, tasks[8].pickup),    # P09
        Task("Unk3", 3, tasks[6].pickup),     # kind=3 incompatible with both
    ]
    fleet = InspectionFleet(graph, robots, sub_tasks, source_node, batch_size=1, mode="oath")
    fleet.paused = False

    # 6a: impossible task marked immediately; offline robot_2 leaves Spec1 un-given to robot
    imp_state_at_add = fleet.status["Unk3"]
    fleet.set_online("robot_2", False)
    fleet.allocate()
    bids_6a = fleet.latest.get("batches", [])
    r1_job = fleet.next_job("robot")
    assert r1_job is not None and r1_job["task"]["kind"] == 1
    case6a_ok = (imp_state_at_add == "impossible" and all(b["tasks"][0] != "Spec1" for b in bids_6a))

    # 6b: robot fails its kind=1 task -> failed_robots excludes robot and robot_2 takes over & succeeds
    failed_tid = r1_job["task"]["id"]
    fleet.finish("robot", r1_job["token"], "failed")
    assert "robot" in fleet.failed_robots[failed_tid]
    fleet.set_online("robot_2", True)
    fleet.allocate()
    # robot_2 should take failed_tid or Spec1; make sure failed_tid is NOT given back to robot while robot_2 is online
    other_tid = "Norm2" if failed_tid == "Norm1" else "Norm1"
    # Drain until both Norm tasks and Spec1 handled cleanly, while probing 3-fail limit on Spec1
    reassigned_to_r2 = False
    for _ in range(6):
        j_r1 = fleet.next_job("robot")
        j_r2 = fleet.next_job("robot_2")
        if j_r1 is not None:
            assert j_r1["task"]["id"] != failed_tid, "Failed task bounced back to robot despite healthy robot_2!"
            fleet.finish("robot", j_r1["token"], "succeeded", evidence="sim://r1_ok.png")
        if j_r2 is not None:
            tid2 = j_r2["task"]["id"]
            if tid2 == failed_tid:
                reassigned_to_r2 = True
                fleet.finish("robot_2", j_r2["token"], "succeeded", evidence="sim://r2_takeover.png")
            elif tid2 == "Spec1":
                # 6b retry limit test: fail Spec1 3 times on robot_2 -> transitions to 'failed'
                fleet.finish("robot_2", j_r2["token"], "failed")
                break
            else:
                fleet.finish("robot_2", j_r2["token"], "succeeded", evidence="sim://r2_other.png")
        fleet.allocate()

    # Complete remaining attempts on Spec1 to verify attempts==3 -> 'failed'
    while fleet.status["Spec1"] == "pending":
        fleet.allocate()
        j2 = fleet.next_job("robot_2")
        if j2 is None:
            break
        fleet.finish("robot_2", j2["token"], "failed")
    spec_final = fleet.status["Spec1"]
    spec_attempts = fleet.attempts["Spec1"]

    # 6c (extension: true): robot goes offline during execution (interrupted) -> robot_2 takes over, then robot recovers
    graph_c = build_station_graph(upstream, grid, tasks)
    fleet_c = InspectionFleet(
        graph_c,
        make_station_robots(),
        [Task("ExtA", 1, tasks[10].pickup), Task("ExtB", 1, tasks[1].pickup)],
        source_node,
        batch_size=1,
        mode="oath",
    )
    fleet_c.paused = False
    fleet_c.allocate()
    ja = fleet_c.next_job("robot")
    jb = fleet_c.next_job("robot_2")
    assert ja is not None and jb is not None
    interrupted_tid = ja["task"]["id"]
    fleet_c.set_online("robot", False)
    assert fleet_c.finish("robot", ja["token"], "interrupted")
    assert fleet_c.finish("robot_2", jb["token"], "succeeded", evidence="sim://jb.png")
    fleet_c.allocate()
    takeover = fleet_c.next_job("robot_2")
    assert takeover is not None and takeover["task"]["id"] == interrupted_tid
    assert fleet_c.finish("robot_2", takeover["token"], "succeeded", evidence="sim://takeover.png")
    fleet_c.set_online("robot", True)
    sim_c = simulate_fleet(fleet_c)

    case6b_ok = reassigned_to_r2 and spec_final == "failed" and spec_attempts == 3
    case6c_ok = sim_c["status"][interrupted_tid] == "completed" and sim_c["status"][other_tid if False else "ExtB"] == "completed"
    passed = case6a_ok and case6b_ok and case6c_ok

    return {
        "status": "PASS" if passed else "FAIL",
        "incompatibility_6a": {
            "passed": case6a_ok,
            "kind3_state": imp_state_at_add,
            "robot_skipped_spec1": all(b["tasks"][0] != "Spec1" for b in bids_6a),
        },
        "nav_failure_and_retry_cap_6b": {
            "passed": case6b_ok,
            "robot1_failed_task": failed_tid,
            "robot2_took_over_and_succeeded": reassigned_to_r2,
            "spec1_final_state": spec_final,
            "spec1_attempts": spec_attempts,
        },
        "extended_offline_recovery_6c": {
            "extension": True,
            "passed": case6c_ok,
            "interrupted_task": interrupted_tid,
            "takeover_by": "robot_2",
            "final_status": sim_c["status"],
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, default=DEFAULT_UPSTREAM)
    parser.add_argument("--roadmap-dir", type=Path, default=DEFAULT_ROADMAP_DIR)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()

    tasks, grid = load_station_inputs(args.roadmap_dir)
    results = {
        "roadmap_dir": str(args.roadmap_dir),
        "cases": {
            "case_1_heterogeneous_12site": run_case1(args.upstream, grid, tasks),
            "case_2_dynamic_add_task": run_case2(args.upstream, grid, tasks),
            "case_3_dynamic_obstacle": run_case3(args.upstream, grid, tasks),
            "case_4_priority_escalation": run_case4(args.upstream, grid, tasks),
            "case_5_async_reclustering": run_case5(args.upstream, grid, tasks),
            "case_6_incompat_fail_offline": run_case6(args.upstream, grid, tasks),
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    summary = {k: v["status"] for k, v in results["cases"].items()}
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
