#!/usr/bin/env python3
"""Unit tests for oath_rviz_viz geometry and MarkerSpec generation against fleet & estimator snapshots."""
from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import Counter
from copy import deepcopy
from math import isclose, isfinite
from pathlib import Path

REVIEW_DIR = Path(__file__).resolve().parent
REPO_ROOT = REVIEW_DIR.parents[1]
if str(REVIEW_DIR) not in sys.path:
    sys.path.insert(0, str(REVIEW_DIR))

from oath_rviz_viz import build_roadmap_specs, build_status_specs, cluster_outline  # noqa: E402

ROADMAP_DIR = REPO_ROOT / "practice" / "results" / "oath-station-roadmap-20261128"
LIVE_SMOKE_DIR = REPO_ROOT / "practice" / "results" / "oath-live-20261128-114237-0fErTtza"
OUT_PATH = REPO_ROOT / "practice" / "results" / "oath-review-stage2" / "rviz_viz_test.json"


def legacy_snapshot():
    # Preserve the historical dual-ground recording if the operator has it.
    with (ROADMAP_DIR / "station-halton-points.csv").open(newline="", encoding="utf-8") as stream:
        nodes = [[float(r["x"]), float(r["y"])] for r in csv.DictReader(stream)]
    with (ROADMAP_DIR / "station-halton-edges.csv").open(newline="", encoding="utf-8") as stream:
        edges = [[int(r["from_node"]), int(r["to_node"])] for r in csv.DictReader(stream)]

    events = [json.loads(line) for line in (LIVE_SMOKE_DIR / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    final_status = json.loads((LIVE_SMOKE_DIR / "status.json").read_text(encoding="utf-8"))
    round1_alloc = next(e for e in events if e.get("event") == "allocation" and e.get("round") == 1)

    mid_status = {
        "round": 1,
        "mode": final_status["mode"],
        "paused": False,
        "revision": 2,
        "tasks": dict(final_status["tasks"]),
        "robots": {
            "robot": {**final_status["robots"]["robot"], "active": ["P1", "tok1"], "queue": ["P4"]},
            "robot_2": {**final_status["robots"]["robot_2"], "active": ["NewSpecial", "tok2"], "queue": ["P2"]},
        },
        "allocation": round1_alloc,
        "obstacles": final_status["obstacles"],
        "metrics": final_status["metrics"],
    }
    mid_status["tasks"]["P1"] = {**mid_status["tasks"]["P1"], "state": "executing"}
    mid_status["tasks"]["P4"] = {**mid_status["tasks"]["P4"], "state": "assigned"}
    mid_status["tasks"]["NewSpecial"] = {**mid_status["tasks"]["NewSpecial"], "state": "executing"}

    return dict(nodes=nodes, edges=edges, mid=mid_status, final=final_status, source="legacy")


def portable_snapshot():
    """Rebuild the seeded Halton roadmap via halton_oath and combine real mission data into a visualization test case."""
    from tempfile import TemporaryDirectory

    sys.path.insert(0, str(REVIEW_DIR.parent / "oath"))
    from lab import PreviewAircraft, parser_for_lab, setup
    from session import Experiment

    source = REPO_ROOT / "docs/results/gazebo-dynamic"
    run = json.loads((source / "run.json").read_text())
    with TemporaryDirectory() as scratch:
        default_args = parser_for_lab().parse_args([
            "run", "air-ground", "--seed", str(run["seed"]),
            "--out", str(Path(scratch) / "rviz-default"),
        ])
        _, default_plan = setup(default_args)
        with Experiment(default_args, plan=default_plan, source="model", executor=PreviewAircraft) as exp:
            default_roadmap = exp.command("roadmap", {})
        assert default_roadmap["nodes"] == [] and default_roadmap["edges"] == []
        assert build_roadmap_specs(default_roadmap) == []
        args = parser_for_lab().parse_args([
            "run", "air-ground", "--seed", str(run["seed"]),
            "--estimator", "halton_oath", "--out", str(Path(scratch) / "rviz-prep"),
        ])
        _, plan = setup(args)
        with Experiment(args, plan=plan, source="model", executor=PreviewAircraft) as exp:
            roadmap = exp.command("roadmap", {})
    final = json.loads((source / "status.json").read_text())
    events = map(json.loads, (source / "events.jsonl").read_text().splitlines())
    first = next(e for e in events if e["event"] == "allocation" and e["round"] == 1)
    mid = deepcopy(final)
    # Exercise every layer together. This synthetic overlay is not a replay of a particular instant.
    mid.update(round=1, allocation=first, paused=False, obstacles=[dict(name="test", xy=[2., -1.], size=[.8, .6])])
    for batch in first["batches"]:
        task = batch["tasks"][0]
        mid["tasks"][task]["state"] = "executing"
        mid["robots"][batch["robot"]]["active"] = [task, "test-" + task]
    mid["tasks"]["D01"]["state"] = "assigned"
    mid["robots"]["robot"]["queue"] = ["D01"]
    mid["metrics"]["task_counts"] = dict(Counter(t["state"] for t in mid["tasks"].values()))
    return dict(nodes=roadmap["nodes"], edges=roadmap["edges"], mid=mid, final=final, source="gazebo-dynamic")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ros", action="store_true", help="Also test ROS 2 message serialization")
    parser.add_argument("--legacy", action="store_true", help="Load local legacy 20261128 Halton artifacts if present")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--snapshot", type=Path, help="Read host-generated test input in a ROS container")
    group.add_argument("--export", type=Path, help="Save portable input for a container with no OATH dependencies")
    parser.add_argument("--out", type=Path, default=OUT_PATH)
    args = parser.parse_args()
    if args.snapshot:
        sample = json.loads(args.snapshot.read_text())
    elif args.legacy and all(p.is_file() for p in (
            ROADMAP_DIR / "station-halton-points.csv", ROADMAP_DIR / "station-halton-edges.csv",
            LIVE_SMOKE_DIR / "events.jsonl", LIVE_SMOKE_DIR / "status.json")):
        sample = legacy_snapshot()
    else:
        sample = portable_snapshot()
    if args.export:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        with args.export.open("x") as stream:
            json.dump(sample, stream, allow_nan=False)
    nodes, edges = sample["nodes"], sample["edges"]
    roadmap_specs = build_roadmap_specs({"nodes": nodes, "edges": edges, "revision": 0, "frame": "robot_map"})
    assert len(roadmap_specs) == 2
    assert roadmap_specs[0].ns == "roadmap_nodes" and len(roadmap_specs[0].points) == len(nodes)
    assert roadmap_specs[1].ns == "roadmap_edges" and len(roadmap_specs[1].points) == 2 * len(edges)
    mid_status, final_status = sample["mid"], sample["final"]
    layers = build_status_specs(mid_status, frame="robot_map")
    if "uav_1" in mid_status["robots"]:
        assert {"air_pad", "air_body", "air_trail"} <= {m.ns for m in layers["robots"]}
        assert sum(m.ns == "air_rotors" for m in layers["robots"]) == 4
        assert any(m.ns == "assignment_arrows" and m.points[-1][2] > 1. for m in layers["assignments"])
    for layer_name in ("obstacles", "clusters", "tasks", "robots", "assignments", "hud"):
        assert layers[layer_name], f"Empty MarkerSpec layer: {layer_name}"
        for spec in layers[layer_name]:
            assert all(isfinite(v) for v in (*spec.pose_xyz, *spec.scale_xyz, *spec.color_rgba))
            assert all(isfinite(v) for pt in spec.points for v in pt)

    assert any(s.ns == "task_priority_rings" for s in layers["tasks"]), "Missing high-priority ring"
    assert any(s.ns == "dynamic_obstacles" and s.marker_type == "CUBE" for s in layers["obstacles"])
    assert any(s.ns == "assignment_arrows" and len(s.points) == 2 for s in layers["assignments"])
    assert layers["hud"][0].ns == "planner_hud"
    assert "FLEET HUD |" in layers["hud"][0].text and "mode=oath" in layers["hud"][0].text and "reassg=1" in layers["hud"][0].text

    # External allocator + neutral/external estimator snapshot: empty bids and custom names
    ext_status = deepcopy(mid_status)
    ext_status["mode"] = "external"
    ext_status["allocator"] = {"name": "demo_regret_auction"}
    ext_status["estimator"] = {"name": "demo_clearance_astar"}
    ext_status["allocation"] = {"round": 1, "bids": [], "batches": mid_status["allocation"]["batches"]}
    ext_layers = build_status_specs(ext_status, frame="robot_map")
    assert ext_layers["clusters"] == []
    assert ext_layers["hud"][0].ns == "planner_hud"
    assert "FLEET HUD | mode=demo_regret_auction est=demo_clearance_astar " in ext_layers["hud"][0].text
    assert ext_layers["tasks"] and ext_layers["robots"] and ext_layers["assignments"]
    assert all("bid=none" not in s.text for s in ext_layers["robots"] if s.ns == "robot_labels")

    capsule = cluster_outline([(0, 0), (6, 8)])
    transverse = [(-8*x + 6*y)/10 for x, y, _ in capsule]
    assert capsule[0] == capsule[-1] and abs(max(transverse)-min(transverse)-1.2) < 1e-8
    triangle = [(0, 0), (4, 1), (1, 4)]
    outline = cluster_outline(triangle)
    for (x, y, _), (u, v, _) in zip(outline, outline[1:]):
        for px, py in triangle:
            assert (u-x)*(py-y) - (v-y)*(px-x) > 0
    original = [m for m in layers["clusters"] if m.ns in ("cluster_hulls", "cluster_labels")]
    original_hulls = [m for m in original if m.ns == "cluster_hulls"]
    assert any(m.ns == "cluster_task_rings" for m in layers["clusters"]), "Missing per-task cluster halos"
    history_specs = build_status_specs(final_status, initial_clusters=original)["clusters"]
    history = [m for m in history_specs if m.ns == "initial_cluster_hulls"]
    history_labels = [m for m in history_specs if m.ns == "initial_cluster_labels"]
    assert len(history) == len(original_hulls) > 0
    assert len(history_labels) == sum(m.ns == "cluster_labels" for m in original) > 0
    assert all(m.text.startswith("[R1] ") for m in history_labels)
    assert all(isfinite(x) and isfinite(y) and z == 0.04 for m in history for x,y,z in m.points)

    if args.ros:
        from builtin_interfaces.msg import Time
        from oath_rviz_viz import _specs_to_marker_array
        from rclpy.serialization import deserialize_message, serialize_message
        from visualization_msgs.msg import MarkerArray
        specs = [*history, *roadmap_specs, *(m for layer in layers.values() for m in layer)]
        message = _specs_to_marker_array(specs, "robot_map", Time())
        wire = serialize_message(message)
        decoded = deserialize_message(wire, MarkerArray)
        assert serialize_message(decoded) == wire
        assert len(decoded.markers) == len(message.markers)
        for actual, expected in zip(decoded.markers, message.markers):
            assert (actual.ns, actual.id, actual.points) == (expected.ns, expected.id, expected.points)
            # ColorRGBA uses float32 on the wire.
            assert isclose(actual.color.a, expected.color.a, abs_tol=1e-7)
        empty_roadmap = _specs_to_marker_array(build_roadmap_specs({"nodes": [], "edges": []}), "robot_map", Time())
        assert len(empty_roadmap.markers) == 1
        ext_message = _specs_to_marker_array([m for layer in ext_layers.values() for m in layer], "robot_map", Time())
        assert len(deserialize_message(serialize_message(ext_message), MarkerArray).markers) == len(ext_message.markers)

    report = {
        "status": "PASS",
        "source": sample["source"],
        "ros_serialization": args.ros,
        "roadmap_nodes": len(roadmap_specs[0].points),
        "roadmap_edge_vertices": len(roadmap_specs[1].points),
        "layer_marker_counts": {k: len(v) for k, v in layers.items()},
        "hud_sample": layers["hud"][0].text,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
