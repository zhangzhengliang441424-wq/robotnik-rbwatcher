#!/usr/bin/env python3
"""Unit tests for oath_rviz_viz geometry and MarkerSpec generation against real OATH logs & roadmap."""
from __future__ import annotations

import csv
import json
import sys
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


def main() -> None:
    # 1. Load real Halton nodes/edges and test build_roadmap_specs
    with (ROADMAP_DIR / "station-halton-points.csv").open(newline="", encoding="utf-8") as stream:
        nodes = [[float(r["x"]), float(r["y"])] for r in csv.DictReader(stream)]
    with (ROADMAP_DIR / "station-halton-edges.csv").open(newline="", encoding="utf-8") as stream:
        edges = [[int(r["from_node"]), int(r["to_node"])] for r in csv.DictReader(stream)]

    roadmap_specs = build_roadmap_specs({"nodes": nodes, "edges": edges, "revision": 0, "frame": "robot_map"})
    assert len(roadmap_specs) == 2
    assert roadmap_specs[0].ns == "halton_nodes" and len(roadmap_specs[0].points) == len(nodes)
    assert roadmap_specs[1].ns == "halton_edges" and len(roadmap_specs[1].points) == 2 * len(edges)

    # 2. Construct mid-run dynamic status snapshot from real events.jsonl (round 2) + final status.json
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

    layers = build_status_specs(mid_status, frame="robot_map")
    for layer_name in ("obstacles", "clusters", "tasks", "robots", "assignments", "hud"):
        assert layers[layer_name], f"Empty MarkerSpec layer: {layer_name}"
        for spec in layers[layer_name]:
            assert all(isfinite(v) for v in (*spec.pose_xyz, *spec.scale_xyz, *spec.color_rgba))
            assert all(isfinite(v) for pt in spec.points for v in pt)

    assert any(s.ns == "task_priority_rings" for s in layers["tasks"]), "Missing high-priority ring"
    assert any(s.ns == "dynamic_obstacles" and s.marker_type == "CUBE" for s in layers["obstacles"])
    assert any(s.ns == "assignment_arrows" and len(s.points) == 2 for s in layers["assignments"])
    assert "mode=oath" in layers["hud"][0].text and "reassg=1" in layers["hud"][0].text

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

    if "--ros" in sys.argv:
        from builtin_interfaces.msg import Time
        from rclpy.serialization import deserialize_message, serialize_message
        from visualization_msgs.msg import MarkerArray
        from oath_rviz_viz import _specs_to_marker_array
        message = _specs_to_marker_array(history, "robot_map", Time())
        wire = serialize_message(message)
        decoded = deserialize_message(wire, MarkerArray)
        assert serialize_message(decoded) == wire
        assert len(decoded.markers) == len(message.markers)
        for actual, expected in zip(decoded.markers, message.markers):
            assert (actual.ns, actual.id, actual.points) == (expected.ns, expected.id, expected.points)
            # ColorRGBA uses float32 on the wire.
            assert isclose(actual.color.a, expected.color.a, abs_tol=1e-7)

    report = {
        "status": "PASS",
        "roadmap_nodes": len(roadmap_specs[0].points),
        "roadmap_edge_vertices": len(roadmap_specs[1].points),
        "layer_marker_counts": {k: len(v) for k, v in layers.items()},
        "hud_sample": layers["hud"][0].text,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
