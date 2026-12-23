"""Independent verification and defect reproduction tests for OATH Stage 1.

Reads Codex's Stage-1 implementation in `practice/oath/` and artifacts in
`practice/results/oath-stage1-20261128-112146/` without modifying any files
in `practice/oath/`, `src/workshop/`, or `practice/fleet_ws/`.
"""
from __future__ import annotations

import argparse
import csv
import inspect
import json
from math import dist, isclose, isfinite
from pathlib import Path
import sys
import traceback

import numpy as np
from shapely.geometry import LineString, box
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
OATH_DIR = REPO_ROOT / "practice" / "oath"
if str(OATH_DIR) not in sys.path:
    sys.path.insert(0, str(OATH_DIR))

import core  # noqa: E402
import run as oath_run  # noqa: E402
from inspection import InspectionFleet  # noqa: E402


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def verify_roadmap_and_distances(variant_dir: Path, reference_dir: Path, scenario: str) -> dict:
    """Verify obstacle clearance of all Halton edges and metric validity of distances."""
    walls = yaml.safe_load((reference_dir / "lmco/ltl_automaton_planner/config/wall.yaml").read_text())
    lines = [LineString(coords) for coords in walls["lines"]]
    obstacles = [line.buffer(0.1, cap_style="square") for line in lines]

    pts = [(float(r["x"]), float(r["y"])) for r in read_csv(variant_dir / "roadmap_points.csv")]
    edges = [(int(r["from_node"]), int(r["to_node"]), float(r["length"]))
             for r in read_csv(variant_dir / "roadmap_edges.csv")]

    intersecting_edges = 0
    length_mismatches = 0
    for a, b, length in edges:
        seg = LineString([pts[a], pts[b]])
        if any(seg.intersects(obs) for obs in obstacles):
            intersecting_edges += 1
        if not isclose(dist(pts[a], pts[b]), length, rel_tol=1e-9, abs_tol=1e-9):
            length_mismatches += 1

    dist_rows = read_csv(variant_dir / "distances.csv")
    labels = [r["source"] for r in dist_rows]
    mat = np.asarray([[float(r[k]) for k in labels] for r in dist_rows], dtype=float)
    finite_ok = bool(np.isfinite(mat).all())
    sym_ok = bool(np.allclose(mat, mat.T, rtol=1e-9, atol=1e-9))
    diag_zero_ok = bool(np.allclose(np.diag(mat), 0.0, atol=1e-12))

    # Triangle inequality check across all (i, j, k)
    tri_violations = 0
    n = len(labels)
    for i in range(n):
        for j in range(n):
            if mat[i, j] > np.min(mat[i, :] + mat[:, j]) + 1e-7:
                tri_violations += 1

    # Compare Dijkstra distances vs Euclidean distances for pickup/delivery points
    tasks, _ = oath_run.load_scenario(
        reference_dir / "lmco/ltl_automaton_planner/config/Task_Points.yaml", scenario
    )
    pts_map = {t.id: t.pickup for t in tasks.values()}
    pts_map.update({t.delivery_id: t.delivery for t in tasks.values()})
    idx_map = {lbl: i for i, lbl in enumerate(labels)}
    detour_pairs = []
    shortcut_violations = 0
    for a in pts_map:
        for b in pts_map:
            if a >= b:
                continue
            d_graph = float(mat[idx_map[a], idx_map[b]])
            d_euclid = dist(pts_map[a], pts_map[b])
            if d_graph + 1e-7 < d_euclid:
                shortcut_violations += 1
            if d_graph > d_euclid * 1.15:
                detour_pairs.append({"pair": [a, b], "euclid": round(d_euclid, 3), "dijkstra": round(d_graph, 3)})

    return {
        "points": len(pts),
        "edges": len(edges),
        "intersecting_edges": intersecting_edges,
        "length_mismatches": length_mismatches,
        "finite_ok": finite_ok,
        "symmetry_ok": sym_ok,
        "diag_zero_ok": diag_zero_ok,
        "triangle_violations": tri_violations,
        "shortcut_violations": shortcut_violations,
        "detour_pair_count": len(detour_pairs),
        "sample_detours": detour_pairs[:5],
    }


def verify_bids_and_assignments(variant_dir: Path, reference_dir: Path, scenario: str,
                                theta: float = 1e-3, epsilon: float = 1e-6) -> dict:
    """Independently re-verify CWA equations (6)-(9) and MAPD route constraints (2a)-(2g)."""
    tasks, robots = oath_run.load_scenario(
        reference_dir / "lmco/ltl_automaton_planner/config/Task_Points.yaml", scenario
    )
    robot_map = {r.id: r for r in robots}
    num_types = len(robots[0].capability)

    bids = read_csv(variant_dir / "bids.csv")
    psi_errors = 0
    gamma_errors = 0
    score_errors = 0
    for row in bids:
        members = row["members"].split()
        counts = np.bincount([tasks[m].kind - 1 for m in members], minlength=num_types)
        expected_psi = (counts + theta) / (counts.sum() + num_types * theta)
        actual_psi = np.asarray(json.loads(row["psi"]), dtype=float)
        if not np.allclose(expected_psi, actual_psi, rtol=1e-9, atol=1e-9):
            psi_errors += 1

        cap = np.asarray(robot_map[row["robot"]].capability, dtype=float)
        zeta = cap / np.sum(cap)
        expected_gamma = float(np.dot(expected_psi, zeta))
        actual_gamma = float(row["gamma"])
        if not isclose(expected_gamma, actual_gamma, rel_tol=1e-9, abs_tol=1e-9):
            gamma_errors += 1

        compatible = (row["compatible"] == "True")
        expected_compat = bool(np.dot(counts, cap) > 0)
        if compatible != expected_compat:
            score_errors += 1
        delta = float(row["delta"])
        expected_score = (delta + epsilon) / expected_gamma if expected_compat else 0.0
        if not isclose(expected_score, float(row["score"]), rel_tol=1e-9, abs_tol=1e-9):
            score_errors += 1

    assignments = read_csv(variant_dir / "assignments.csv")
    seen_pickups = []
    capability_violations = 0
    precedence_violations = 0
    capacity_violations = 0
    total_distance = 0.0
    total_solver_s = 0.0

    for row in assignments:
        robot = robot_map[row["robot"]]
        route = json.loads(row["route"])
        held = set()
        delivered = set()
        for action, label in route:
            task = tasks[label]
            if action == "pickup":
                if robot.capability[task.kind - 1] != 1:
                    capability_violations += 1
                held.add(label)
                if len(held) > robot.capacity:
                    capacity_violations += 1
                seen_pickups.append(label)
            elif action == "delivery":
                if label not in held:
                    precedence_violations += 1
                held.discard(label)
                delivered.add(label)
        if held:
            precedence_violations += len(held)
        total_distance += float(row["roadmap_distance"])
        total_solver_s += float(row["solver_wall_s"])

    duplicate_pickups = len(seen_pickups) - len(set(seen_pickups))
    missing_tasks = sorted(set(tasks) - set(seen_pickups))
    extra_tasks = sorted(set(seen_pickups) - set(tasks))

    rounds = read_csv(variant_dir / "rounds.csv")
    async_rounds = [
        int(r["round"]) for r in rounds
        if r["finished_robots"] and len(r["bidders"].split()) == 1 and len(r["active"].split()) >= 2
    ]

    result_json = json.loads((variant_dir / "result.json").read_text())
    return {
        "bid_rows": len(bids),
        "psi_errors": psi_errors,
        "gamma_errors": gamma_errors,
        "score_errors": score_errors,
        "assignment_batches": len(assignments),
        "rounds": len(rounds),
        "async_single_bidder_rounds": async_rounds,
        "capability_violations": capability_violations,
        "precedence_violations": precedence_violations,
        "capacity_violations": capacity_violations,
        "duplicate_pickups": duplicate_pickups,
        "missing_tasks": missing_tasks,
        "extra_tasks": extra_tasks,
        "total_roadmap_distance": round(total_distance, 4),
        "virtual_makespan": round(float(result_json["virtual_makespan"]), 4),
        "allocation_wall_s": round(float(result_json["allocation_wall_s"]), 4),
        "solver_wall_s": round(total_solver_s, 4),
    }


def case1_heterogeneous_assignment(stage1_dir: Path, reference_dir: Path) -> dict:
    checks = {}
    for variant, scenario in [("official-paper", "official"), ("two-paper", "two")]:
        vdir = stage1_dir / variant
        rm_res = verify_roadmap_and_distances(vdir, reference_dir, scenario)
        ba_res = verify_bids_and_assignments(vdir, reference_dir, scenario)
        passed = (
            rm_res["intersecting_edges"] == 0
            and rm_res["length_mismatches"] == 0
            and rm_res["finite_ok"]
            and rm_res["symmetry_ok"]
            and rm_res["diag_zero_ok"]
            and rm_res["triangle_violations"] == 0
            and rm_res["shortcut_violations"] == 0
            and ba_res["psi_errors"] == 0
            and ba_res["gamma_errors"] == 0
            and ba_res["score_errors"] == 0
            and ba_res["capability_violations"] == 0
            and ba_res["precedence_violations"] == 0
            and ba_res["capacity_violations"] == 0
            and ba_res["duplicate_pickups"] == 0
            and not ba_res["missing_tasks"]
            and not ba_res["extra_tasks"]
        )
        checks[variant] = {"passed": passed, "roadmap": rm_res, "allocation": ba_res}
    return {
        "case": "Case 1: Normal Heterogeneous Task Assignment",
        "status": "PASS" if all(c["passed"] for c in checks.values()) else "FAIL",
        "details": checks,
    }


def case2_dynamic_add_task() -> dict:
    roadmap_methods = [m for m in dir(core.Roadmap) if not m.startswith("_")]
    run_funcs = [n for n, _ in inspect.getmembers(oath_run, inspect.isfunction)]
    has_add = "add_task_anchor" in roadmap_methods and callable(getattr(InspectionFleet, "add_task", None))
    return {
        "case": "Case 2: Dynamic Task Addition During Execution",
        "status": "NOT_IMPLEMENTED" if not has_add else "IMPLEMENTED",
        "details": {
            "roadmap_methods": roadmap_methods,
            "run_functions": run_funcs,
            "finding": "API inventory only. Live task insertion is exercised by test_oath_dynamic.py.",
        },
    }


def case3_obstacle_update_and_clustering_edge(reference_dir: Path) -> dict:
    root = reference_dir / "lmco/ltl_automaton_planner"
    pkg_dir = root / "ltl_automaton_planner"
    walls = yaml.safe_load((root / "config/wall.yaml").read_text())
    lines = [LineString(coords) for coords in walls["lines"]]
    tasks, robots = oath_run.load_scenario(root / "config/Task_Points.yaml", "two")
    anchors = sorted({t.pickup for t in tasks.values()} | {t.delivery for t in tasks.values()} | {r.xy for r in robots})
    graph = core.Roadmap(pkg_dir, lines, anchors)

    # Verify wall-blocked tasks have Dijkstra > Euclidean
    sample_pairs = []
    for a, b in [("bb", "bc"), ("cb", "db"), ("bc", "bd")]:
        d_e = dist(tasks[a].pickup, tasks[b].pickup)
        d_g = graph.distance(tasks[a].pickup, tasks[b].pickup)
        sample_pairs.append({"pair": [a, b], "euclid": round(d_e, 3), "dijkstra": round(d_g, 3)})

    # Check whether Roadmap supports runtime obstacle updates and cache clearing
    has_obs_api = hasattr(graph, "add_obstacle") or hasattr(graph, "update_obstacles")
    cached_methods = [m for m in ("distances_from", "connectors", "distance") if hasattr(getattr(graph, m), "cache_clear")]

    # Test official CostMapClusterer behavior when an obstacle isolates one task (distance -> inf)
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from ltl_automaton_planner.CostMapClusterer import CostMapClusterer  # type: ignore

    clusterer = CostMapClusterer.__new__(CostMapClusterer)
    clusterer.num_clusters = 4
    ids = sorted(tasks)
    clusterer.task_points = ids
    clusterer.task_coords = [tasks[k].pickup for k in ids]
    mat = np.array([[graph.distance(tasks[a].pickup, tasks[b].pickup) for b in ids] for a in ids], dtype=float)
    # Simulate task 0 completely walled off by new obstacle -> distance = inf
    mat[0, 1:] = np.inf
    mat[1:, 0] = np.inf
    clusterer.distance_matrix = mat

    inf_cluster_exception = None
    try:
        clusterer.cluster(ids, clusterer.task_coords)
    except Exception as exc:
        inf_cluster_exception = f"{type(exc).__name__}: {exc}"

    # Exercise a cached distance on our implementation, separately from the frozen author class.
    start, end = (tasks[k].pickup for k in ("bb", "bc"))
    before = graph.distance(start, end)
    x, y = end
    graph.add_obstacle(box(x - .1, y - .1, x + .1, y + .1))
    invalidated = isfinite(before) and not isfinite(graph.distance(start, end)) and not graph.connectors(end)
    return {
        "case": "Case 3: Dynamic Obstacle Update & Path/Distance Recalculation",
        "status": "PASS" if invalidated else "FAIL",
        "details": {
            "local_cache_invalidated": invalidated,
            "static_obstacle_detours": sample_pairs,
            "runtime_obstacle_api_present": has_obs_api,
            "lru_cached_methods_needing_invalidation": cached_methods,
            "disconnected_task_clustering_error": inf_cluster_exception,
            "finding": (
                "The local cache check and upstream clustering probe have different scopes. "
                "The frozen author class receives an intentionally disconnected matrix. "
                "The live allocator clusters reachable components separately."
            ),
        },
    }


def case4_priority_change() -> dict:
    task_fields = list(core.Task.__dataclass_fields__)
    has_task_priority = "priority" in task_fields and callable(getattr(InspectionFleet, "set_priority", None))
    return {
        "case": "Case 4: Task Priority Modification",
        "status": "NOT_IMPLEMENTED" if not has_task_priority else "IMPLEMENTED",
        "details": {
            "task_dataclass_fields": task_fields,
            "task_priority_api_present": has_task_priority,
            "finding": "API inventory only. See test_oath_dynamic.py for pending-task priority and starvation.",
        },
    }


def case5_async_reclustering_and_upstream_comparison(stage1_dir: Path, reference_dir: Path) -> dict:
    summary = {}
    for variant, scenario in [("official-upstream", "official"), ("official-paper", "official"), ("two-paper", "two")]:
        vdir = stage1_dir / variant
        res = verify_bids_and_assignments(vdir, reference_dir, scenario)
        assignments = read_csv(vdir / "assignments.csv")
        batch_sizes = [len(r["chosen"].split()) for r in assignments]
        summary[variant] = {
            "rounds": res["rounds"],
            "assignment_batches": res["assignment_batches"],
            "batch_sizes": batch_sizes,
            "async_single_bidder_rounds": res["async_single_bidder_rounds"],
            "total_roadmap_distance": res["total_roadmap_distance"],
            "virtual_makespan": res["virtual_makespan"],
            "allocation_wall_s": res["allocation_wall_s"],
            "solver_wall_s": res["solver_wall_s"],
        }
    upstream_single_only = all(s == 1 for s in summary["official-upstream"]["batch_sizes"])
    paper_multitask = any(s > 1 for s in summary["official-paper"]["batch_sizes"])
    async_verified = (
        len(summary["official-paper"]["async_single_bidder_rounds"]) > 0
        and len(summary["two-paper"]["async_single_bidder_rounds"]) > 0
    )
    return {
        "case": "Case 5: Asynchronous Completion & Remaining-Task Reclustering",
        "status": "PASS" if (async_verified and paper_multitask) else "FAIL",
        "details": {
            "async_reclustering_verified": async_verified,
            "upstream_milp_single_pickup_bug_confirmed": upstream_single_only,
            "paper_milp_multi_pickup_verified": paper_multitask,
            "comparison": summary,
        },
    }


def case6_incompatible_and_failure_handling(stage1_dir: Path, reference_dir: Path) -> dict:
    # 6a: Verify two-paper round 7 skips incompatible task for Robot A, and probe solve_mapd directly
    bids = read_csv(stage1_dir / "two-paper/bids.csv")
    r7_a = [b for b in bids if int(b["round"]) == 7 and b["robot"] == "A"]
    r8_b = [b for b in bids if int(b["round"]) == 8 and b["robot"] == "B"]
    cwa_skips_incompat = (
        len(r7_a) == 1 and r7_a[0]["members"] == "dc"
        and r7_a[0]["compatible"] == "False" and float(r7_a[0]["score"]) == 0.0
        and len(r8_b) == 1 and r8_b[0]["members"] == "dc" and r8_b[0]["compatible"] == "True"
    )

    # Probe solve_mapd directly WITHOUT caller-side pre-filtering to verify Eq. (10f) enforcement
    root = reference_dir / "lmco/ltl_automaton_planner"
    pkg_dir = root / "ltl_automaton_planner"
    walls = yaml.safe_load((root / "config/wall.yaml").read_text())
    lines = [LineString(coords) for coords in walls["lines"]]
    tasks, robots = oath_run.load_scenario(root / "config/Task_Points.yaml", "two")
    anchors = sorted({t.pickup for t in tasks.values()} | {t.delivery for t in tasks.values()} | {r.xy for r in robots})
    graph = core.Roadmap(pkg_dir, lines, anchors)

    robot_a = robots[0]  # capability = (1, 0), can only handle kind == 1
    mixed = [tasks["bb"], tasks["dc"]]  # bb is kind=1, dc is kind=2
    route, cost = core.solve_mapd(robot_a, mixed, graph.distance, batch_size=3)
    picked_incompat = any(act == "pickup" and tasks[lbl].kind == 2 for act, lbl in route)
    validate_rejected = False
    validate_err = ""
    try:
        core.validate_mapd(robot_a, tasks, route, graph.distance)
    except AssertionError as exc:
        validate_rejected = True
        validate_err = "AssertionError at validate_mapd capability check"
    except Exception as exc:
        validate_rejected = True
        validate_err = f"{type(exc).__name__}: {exc}"

    # 6b: Check the lease lifecycle, rather than scanning for words such as "recover".
    robot_b = robots[1]
    probe = InspectionFleet(graph, robots, [core.Task("check", 1, tasks["bb"].pickup)],
                            pkg_dir / "nodes/taskassign_cluster_node.py")
    probe.paused = False
    probe.allocate(available={robot_a.id})
    job = probe.next_job(robot_a.id)
    failed = job and probe.finish(robot_a.id, job["token"], "failed")
    probe.allocate()
    next_job = probe.next_job(robot_b.id)
    has_failure_handling = bool(failed and next_job and probe.finish(
        robot_b.id, next_job["token"], "succeeded", "sim://takeover") and probe.status["check"] == "completed")

    finding_6a = (
        "CWA and core.solve_mapd() both enforce capability filtering (Eq. 10f); direct mixed call excluded type-2 task dc."
        if not picked_incompat
        else "CWA skipped incompatible cluster, but core.solve_mapd() lacks internal capability constraint (Eq. 10f)."
    )
    finding_6b = (
        "InspectionFleet reassigned a failed visit from A to B in the offline probe."
        if has_failure_handling
        else "The offline takeover probe failed."
    )
    status = "PASS" if (cwa_skips_incompat and not picked_incompat and not validate_rejected and has_failure_handling) else (
        "PARTIAL_DEFECT_FOUND" if picked_incompat else "PARTIAL_NOT_IMPLEMENTED"
    )
    return {
        "case": "Case 6: Incompatible Tasks (Paper) & Failure Handling (Paper + Extended)",
        "status": status,
        "details": {
            "6a_cwa_skips_incompatible_cluster": cwa_skips_incompat,
            "6a_solve_mapd_unfiltered_route": route,
            "6a_solve_mapd_picked_incompatible_task": picked_incompat,
            "6a_validate_mapd_caught_mismatch": validate_rejected,
            "6a_validate_error": validate_err,
            "6b_navigation_or_robot_failure_recovery_implemented": has_failure_handling,
            "finding": f"{finding_6a} {finding_6b}",
        },
    }


def verify_station_roadmap(station_dir: Path) -> dict:
    """Independently verify Codex OATH-2a Substation Halton Roadmap artifacts."""
    if not (station_dir / "station-halton-result.json").exists():
        return {"case": "OATH-2a", "status": "SKIPPED", "reason": f"Missing {station_dir}"}
    from scipy.ndimage import distance_transform_edt
    from shapely.geometry import Point

    targets_rows = read_csv(station_dir / "targets.csv")
    targets = {r["task"]: (float(r["x"]), float(r["y"])) for r in targets_rows}
    pts_rows = read_csv(station_dir / "station-halton-points.csv")
    pts = [(float(r["x"]), float(r["y"])) for r in pts_rows]
    edges_rows = read_csv(station_dir / "station-halton-edges.csv")
    edges = [(int(r["from_node"]), int(r["to_node"]), float(r["length_m"])) for r in edges_rows]

    with np.load(station_dir / "occupancy.npz") as snap:
        occ = snap["occupancy"]
        res = float(snap["resolution"])
        x0, y0, yaw = map(float, snap["origin"])

    free = occ == 0
    clear = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * res
    radius_threshold = 0.40 + np.sqrt(2) * res
    cos_y, sin_y = np.cos(yaw), np.sin(yaw)

    # Sample along every edge at 0.5*res step and verify clearance >= radius_threshold
    unsafe_edges = 0
    length_mismatches = 0
    for a, b, elen in edges:
        pa, pb = pts[a], pts[b]
        d_ab = dist(pa, pb)
        if not isclose(d_ab, elen, rel_tol=1e-6, abs_tol=1e-6):
            length_mismatches += 1
        steps = max(2, int(np.ceil(d_ab / (0.5 * res))) + 1)
        ts = np.linspace(0.0, 1.0, steps)
        xs = pa[0] + ts * (pb[0] - pa[0]) - x0
        ys = pa[1] + ts * (pb[1] - pa[1]) - y0
        u = cos_y * xs + sin_y * ys
        v = -sin_y * xs + cos_y * ys
        cols = np.floor(u / res).astype(int)
        rows = np.floor(v / res).astype(int)
        if (np.any(cols < 0) or np.any(rows < 0)
                or np.any(cols >= clear.shape[1]) or np.any(rows >= clear.shape[0])
                or np.any(clear[rows, cols] < radius_threshold - 1e-6)):
            unsafe_edges += 1

    dist_rows = read_csv(station_dir / "station-halton-distance.csv")
    labels = [r["source"] for r in dist_rows]
    mat = np.asarray([[float(r[k]) for k in labels] for r in dist_rows], dtype=float)
    euclid = np.asarray([[dist(targets[a], targets[b]) for b in labels] for a in labels], dtype=float)
    max_detour = float(np.max(mat - euclid))
    passed = (
        unsafe_edges == 0
        and length_mismatches == 0
        and bool(np.isfinite(mat).all())
        and bool(np.allclose(mat, mat.T, rtol=1e-7, atol=1e-7))
        and bool(np.allclose(np.diag(mat), 0.0, atol=1e-9))
        and bool(np.all(mat >= euclid - 1e-7))
    )
    return {
        "case": "OATH-2a: Substation OccupancyGrid Halton Roadmap",
        "status": "PASS" if passed else "FAIL",
        "details": {
            "vertices": len(pts),
            "edges": len(edges),
            "unsafe_edges_clearance_check": unsafe_edges,
            "length_mismatches": length_mismatches,
            "targets": len(labels),
            "finite_symmetric_zero_diag": bool(np.isfinite(mat).all() and np.allclose(mat, mat.T)),
            "min_graph_minus_euclid": float(np.min(mat - euclid)),
            "max_graph_minus_euclid": round(max_detour, 4),
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--stage1",
        type=Path,
        default=REPO_ROOT / "practice/results/oath-stage1-20261128-112146",
    )
    parser.add_argument(
        "--station-roadmap",
        type=Path,
        default=REPO_ROOT / "practice/results/oath-station-roadmap-20261128",
    )
    parser.add_argument(
        "--upstream",
        type=Path,
        default=REPO_ROOT.parent / "references/OATH_Planner",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=REPO_ROOT / "practice/results/oath-review-stage1/summary.json",
    )
    args = parser.parse_args()

    results = [
        case1_heterogeneous_assignment(args.stage1, args.upstream),
        case2_dynamic_add_task(),
        case3_obstacle_update_and_clustering_edge(args.upstream),
        case4_priority_change(),
        case5_async_reclustering_and_upstream_comparison(args.stage1, args.upstream),
        case6_incompatible_and_failure_handling(args.stage1, args.upstream),
        verify_station_roadmap(args.station_roadmap),
    ]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote independent test results to {args.out}")
    for r in results:
        print(f"- {r['case']} => {r['status']}")
    if any(r["status"] not in ("PASS", "IMPLEMENTED", "SKIPPED") for r in results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
