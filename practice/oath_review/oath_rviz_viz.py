#!/usr/bin/env python3
"""Independent ROS 2 RViz MarkerArray observer for fleet roadmap, clusters, bids, tasks, and metrics.

Subscribes only to public TRANSIENT_LOCAL topics published by oath_station:
  - /oath/roadmap (std_msgs/String JSON)
  - /oath/status  (std_msgs/String JSON)

Publishes layered visualization_msgs/MarkerArray topics:
  - /oath/viz/roadmap
  - /oath/viz/obstacles
  - /oath/viz/clusters
  - /oath/viz/tasks
  - /oath/viz/robots
  - /oath/viz/assignments
  - /oath/viz/hud
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import atan2, ceil, cos, pi, sin
import json
from typing import Any

VIZ_TOPICS = {
    "roadmap": "/oath/viz/roadmap",
    "obstacles": "/oath/viz/obstacles",
    "clusters": "/oath/viz/clusters",
    "tasks": "/oath/viz/tasks",
    "robots": "/oath/viz/robots",
    "assignments": "/oath/viz/assignments",
    "hud": "/oath/viz/hud",
}

CLUSTER_PALETTE = [
    (0.05, 0.90, 1.00, 0.95),
    (1.00, 0.65, 0.05, 0.95),
    (0.85, 0.35, 1.00, 0.95),
    (0.25, 0.95, 0.45, 0.95),
    (1.00, 0.25, 0.58, 0.95),
    (1.00, 0.92, 0.15, 0.95),
    (0.35, 0.65, 1.00, 0.95),
    (1.00, 0.40, 0.25, 0.95),
]

TASK_STATE_COLORS = {
    "pending": (0.28, 0.64, 0.98, 0.92),
    "assigned": (1.00, 0.76, 0.14, 0.95),
    "executing": (0.14, 0.94, 0.36, 1.00),
    "completed": (0.22, 0.65, 0.34, 0.48),
    "blocked": (0.94, 0.14, 0.42, 0.95),
    "failed": (1.00, 0.12, 0.12, 0.98),
    "impossible": (0.52, 0.52, 0.56, 0.62),
}

ROBOT_COLORS = {
    "robot": (0.08, 0.90, 0.98, 0.96),
    "robot_2": (1.00, 0.56, 0.12, 0.96),
    "uav_1": (0.20, 1.0, 0.52, 1.0),
}


@dataclass
class MarkerSpec:
    """ROS-independent Marker specification for testable geometry construction."""

    ns: str
    marker_id: int
    marker_type: str  # CUBE, SPHERE, CYLINDER, LINE_LIST, LINE_STRIP, SPHERE_LIST, TEXT_VIEW_FACING, ARROW
    frame_id: str = "robot_map"
    pose_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    scale_xyz: tuple[float, float, float] = (0.2, 0.2, 0.2)
    color_rgba: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    points: list[tuple[float, float, float]] = field(default_factory=list)
    colors: list[tuple[float, float, float, float]] = field(default_factory=list)
    text: str = ""


def _circle_ring(cx: float, cy: float, radius: float, z: float = 0.05, segments: int = 24) -> list[tuple[float, float, float]]:
    pts: list[tuple[float, float, float]] = []
    for i in range(segments + 1):
        ang = 2.0 * pi * (i % segments) / segments
        pts.append((cx + radius * cos(ang), cy + radius * sin(ang), z))
    return pts


def _convex_hull_2d(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    unique = sorted(set((float(p[0]), float(p[1])) for p in pts))
    if len(unique) <= 2:
        return unique

    def cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    for p in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[tuple[float, float]] = []
    for p in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def build_roadmap_specs(roadmap_msg: dict[str, Any]) -> list[MarkerSpec]:
    """Build MarkerSpecs for optional roadmap estimator vertices and collision-free edges."""
    frame = str(roadmap_msg.get("frame", "robot_map"))
    nodes = roadmap_msg.get("nodes") or []
    edges = roadmap_msg.get("edges") or []
    specs: list[MarkerSpec] = []

    if nodes:
        specs.append(
            MarkerSpec(
                ns="roadmap_nodes",
                marker_id=0,
                marker_type="SPHERE_LIST",
                frame_id=frame,
                scale_xyz=(0.09, 0.09, 0.09),
                color_rgba=(0.65, 0.78, 0.92, 0.55),
                points=[(float(pt[0]), float(pt[1]), 0.03) for pt in nodes],
            )
        )

    if nodes and edges:
        edge_pts: list[tuple[float, float, float]] = []
        n_nodes = len(nodes)
        for edge in edges:
            a, b = int(edge[0]), int(edge[1])
            if 0 <= a < n_nodes and 0 <= b < n_nodes:
                pa, pb = nodes[a], nodes[b]
                edge_pts.append((float(pa[0]), float(pa[1]), 0.02))
                edge_pts.append((float(pb[0]), float(pb[1]), 0.02))
        if edge_pts:
            specs.append(
                MarkerSpec(
                    ns="roadmap_edges",
                    marker_id=1,
                    marker_type="LINE_LIST",
                    frame_id=frame,
                    scale_xyz=(0.03, 0.0, 0.0),
                    color_rgba=(0.40, 0.62, 0.85, 0.38),
                    points=edge_pts,
                )
            )

    return specs


def cluster_outline(points, z: float = 0.10):
    hull = _convex_hull_2d(points)
    if len(hull) == 1:
        return _circle_ring(*hull[0], 0.65, z=z)
    radius = 0.60 if len(hull) == 2 else 0.55
    ring = []
    for index, (x, y) in enumerate(hull):
        px, py = hull[index - 1]
        nx, ny = hull[(index + 1) % len(hull)]
        # A CCW hull has outward normals to the right of each edge.
        start = atan2(y - py, x - px) - pi / 2
        stop = atan2(ny - y, nx - x) - pi / 2
        sweep = (stop - start) % (2 * pi)
        steps = max(1, ceil(sweep / (pi / 12)))
        for step in range(steps + 1):
            angle = start + sweep * step / steps
            ring.append((x + radius * cos(angle), y + radius * sin(angle), z))
    return ring + ring[:1]


def aircraft_specs(frame, robot, flight, color):
    """A map-frame pad, an estimated body position and a short, bounded telemetry trail."""
    hx, hy = flight["home_xy"]
    specs = [MarkerSpec("air_pad", 0, "LINE_STRIP", frame, scale_xyz=(.07, 0., 0.),
                        color_rgba=color, points=_circle_ring(hx, hy, .7, .08))]
    if robot.get("phase") == "unknown" or "z" not in robot:
        return specs
    x, y = robot["xy"]
    z = max(.12, float(robot["z"]))
    specs.append(MarkerSpec("air_body", 0, "SPHERE", frame, (x, y, z), (.38, .32, .15), color))
    spokes = []
    for i, (dx, dy) in enumerate(((.26, .26), (.26, -.26), (-.26, .26), (-.26, -.26))):
        spokes.extend([(x, y, z), (x + dx, y + dy, z)])
        specs.append(MarkerSpec("air_rotors", i, "LINE_STRIP", frame, scale_xyz=(.025, 0., 0.),
                                color_rgba=color, points=_circle_ring(x + dx, y + dy, .15, z)))
    specs.append(MarkerSpec("air_arms", 0, "LINE_LIST", frame, scale_xyz=(.045, 0., 0.),
                            color_rgba=color, points=spokes))
    trail = robot.get("trail_xyz", [])
    if len(trail) > 1:
        specs.append(MarkerSpec("air_trail", 0, "LINE_STRIP", frame, scale_xyz=(.045, 0., 0.),
                                color_rgba=(*color[:3], .65), points=trail))
    return specs


def shared_status(status, frame):
    """Keep the equipment readout still as the robots move under the top-down camera."""
    goal, tasks, flight = status["shared_goal"], status["tasks"], status["flight"]
    points = [flight["home_xy"], *(tasks[name]["pickup"] for name in goal["views"]),
              *(flight["sites"][name]["xy"] for name in goal["views"].values())]
    x = (min(p[0] for p in points) + max(p[0] for p in points)) / 2
    y = max(p[1] for p in points) + 2.5
    metrics = status.get("metrics", {})
    completed = sum(t.get("state") == "completed" for t in tasks.values())
    mode = "PAUSED" if status.get("paused") else "RUNNING"
    if completed == len(tasks):
        mode = "DONE"
    aircraft = status["robots"].get("uav_1", {})
    phase = aircraft.get("phase", "unknown")
    height = "" if phase == "unknown" or "z" not in aircraft else f" {aircraft['z']:.1f}m"
    title = f"{mode}   {goal['task']} + {goal['site']}"
    detail = (f"{completed}/{len(tasks)} done | {metrics.get('sim_seconds', 0.):.1f}s"
              f" | UAV {phase}{height}")
    return [
        MarkerSpec("goal_panel", 0, "CUBE", frame, pose_xyz=(x, y, 1.9),
                   scale_xyz=(11.6, 1.40, .03), color_rgba=(.05, .10, .17, .94)),
        MarkerSpec("goal_status", 0, "TEXT_VIEW_FACING", frame, pose_xyz=(x, y + .28, 2.15),
                   scale_xyz=(0., 0., .37), color_rgba=(.95, .99, 1., 1.), text=title),
        MarkerSpec("goal_progress", 0, "TEXT_VIEW_FACING", frame, pose_xyz=(x, y - .27, 2.15),
                   scale_xyz=(0., 0., .305), color_rgba=(.68, .88, .99, 1.), text=detail),
    ]


def build_status_specs(status_msg: dict[str, Any], frame: str = "robot_map", initial_clusters=None) -> dict[str, list[MarkerSpec]]:
    """Build layered MarkerSpecs for obstacles, clusters, tasks, robots, assignments, and HUD."""
    tasks: dict[str, dict[str, Any]] = status_msg.get("tasks", {})
    robots: dict[str, dict[str, Any]] = status_msg.get("robots", {})
    obstacles: list[dict[str, Any]] = status_msg.get("obstacles", [])
    alloc: dict[str, Any] = status_msg.get("allocation", {}) or {}
    metrics: dict[str, Any] = status_msg.get("metrics", {}) or {}

    layers: dict[str, list[MarkerSpec]] = {
        "obstacles": [],
        "clusters": [],
        "tasks": [],
        "robots": [],
        "assignments": [],
        "hud": [],
    }

    goal = status_msg.get("shared_goal")
    choosing = goal and not goal["locked"]

    # 1. Dynamic obstacles
    for idx, obs in enumerate(obstacles):
        ox, oy = float(obs["xy"][0]), float(obs["xy"][1])
        w, l = float(obs["size"][0]), float(obs["size"][1])
        name = obs.get("name") or f"obstacle_{idx}"
        layers["obstacles"].append(
            MarkerSpec(
                ns="dynamic_obstacles",
                marker_id=idx * 2,
                marker_type="CUBE",
                frame_id=frame,
                pose_xyz=(ox, oy, 0.5),
                scale_xyz=(w, l, 1.0),
                color_rgba=(0.95, 0.22, 0.12, 0.78),
            )
        )
        layers["obstacles"].append(
            MarkerSpec(
                ns="dynamic_obstacle_labels",
                marker_id=idx * 2 + 1,
                marker_type="TEXT_VIEW_FACING",
                frame_id=frame,
                pose_xyz=(ox, oy, 1.25),
                scale_xyz=(0.0, 0.0, 0.30),
                color_rgba=(1.0, 0.85, 0.85, 0.95),
                text=f"OBS {name}\n({w:.2f}x{l:.2f}m)",
            )
        )

    # 2. Clusters & auction bids
    bids: list[dict[str, Any]] = alloc.get("bids") or []
    batches: list[dict[str, Any]] = alloc.get("batches") or []
    cluster_bids: dict[int, list[dict[str, Any]]] = {}
    for bid in bids:
        cid = int(bid.get("cluster", 0))
        cluster_bids.setdefault(cid, []).append(bid)

    winner_by_task: dict[str, str] = {}
    for batch in batches:
        for tid in batch.get("tasks", []):
            winner_by_task[tid] = batch["robot"]

    mid = 0
    for cid, cbids in sorted(cluster_bids.items()):
        color = CLUSTER_PALETTE[cid % len(CLUSTER_PALETTE)]
        rep = cbids[0]
        member_ids = rep.get("tasks", [])
        cz = max((tasks.get(tid, {}).get("height_m", 0.) for tid in member_ids), default=0.)
        member_pts = [
            (float(tasks[tid]["pickup"][0]), float(tasks[tid]["pickup"][1]))
            for tid in member_ids
            if tid in tasks
        ]
        if not member_pts:
            continue
        cx = sum(x for x, _ in member_pts) / len(member_pts)
        cy = sum(y for _, y in member_pts) / len(member_pts)
        # Spokes from cluster center to member tasks
        spokes: list[tuple[float, float, float]] = []
        for mx, my in member_pts:
            spokes.append((cx, cy, cz + 0.09))
            spokes.append((mx, my, cz + 0.09))
        if spokes:
            layers["clusters"].append(
                MarkerSpec(
                    ns="cluster_spokes",
                    marker_id=mid,
                    marker_type="LINE_LIST",
                    frame_id=frame,
                    scale_xyz=(0.09, 0.0, 0.0),
                    color_rgba=color,
                    points=spokes,
                )
            )
            mid += 1

        # Task-level colored cluster halos so membership reads clearly from afar
        for mx, my in member_pts:
            layers["clusters"].append(
                MarkerSpec(
                    ns="cluster_task_rings",
                    marker_id=mid,
                    marker_type="LINE_STRIP",
                    frame_id=frame,
                    scale_xyz=(0.10, 0.0, 0.0),
                    color_rgba=color,
                    points=_circle_ring(mx, my, 0.58, z=cz + 0.09),
                )
            )
            mid += 1

        # Cluster perimeter ring/hull
        ring_pts = cluster_outline(member_pts, z=cz + 0.10)

        layers["clusters"].append(
            MarkerSpec(
                ns="cluster_hulls",
                marker_id=mid,
                marker_type="LINE_STRIP",
                frame_id=frame,
                scale_xyz=(0.18, 0.0, 0.0),
                color_rgba=color,
                points=ring_pts,
            )
        )
        mid += 1

        psi_str = ",".join(f"{float(v):.2f}" for v in rep.get("psi", []))
        bid_parts = []
        for b in sorted(cbids, key=lambda x: x["robot"]):
            sc = b.get("score", 0.0)
            gm = b.get("gamma", 0.0)
            bid_parts.append(f"{b['robot']}:g={gm:.2f},s={sc:.1f}")
        layers["clusters"].append(
            MarkerSpec(
                ns="cluster_labels",
                marker_id=mid,
                marker_type="TEXT_VIEW_FACING",
                frame_id=frame,
                pose_xyz=(cx, cy, cz + 0.95),
                scale_xyz=(0.0, 0.0, 0.42),
                color_rgba=color,
                text=f"C{cid} {member_ids} psi=[{psi_str}]\n" + " | ".join(bid_parts),
            )
        )
        mid += 1

    current_round = int(status_msg.get("round", 0) or 0)
    for spec in initial_clusters or []:
        if spec.ns == "cluster_hulls":
            layers["clusters"].append(replace(
                spec, ns="initial_cluster_hulls", frame_id=frame,
                scale_xyz=(0.11, 0.0, 0.0),
                color_rgba=(*spec.color_rgba[:3], 0.55),
                points=[(x, y, 0.04) for x, y, _ in spec.points]))
        elif spec.ns == "cluster_labels" and current_round > 1:
            layers["clusters"].append(replace(
                spec, ns="initial_cluster_labels", frame_id=frame,
                pose_xyz=(spec.pose_xyz[0], spec.pose_xyz[1], 0.55),
                scale_xyz=(0.0, 0.0, 0.38),
                color_rgba=(*spec.color_rgba[:3], 0.65),
                text=f"[R1] {spec.text.splitlines()[0]}"))

    # 3. Tasks (kind shape + state color + high-priority halo ring)
    t_mid = 0
    for tid, tinfo in sorted(tasks.items()):
        tx, ty = float(tinfo["pickup"][0]), float(tinfo["pickup"][1])
        kind = int(tinfo.get("kind", 1))
        state = str(tinfo.get("state", "pending"))
        priority = str(tinfo.get("priority", "normal"))
        color = TASK_STATE_COLORS.get(state, (0.8, 0.8, 0.8, 0.9))
        is_special = kind == 2
        height = float(tinfo.get("height_m", 0.0))
        layers["tasks"].append(
            MarkerSpec(
                ns="task_markers",
                marker_id=t_mid,
                marker_type="SPHERE" if kind == 3 else "CUBE" if is_special else "CYLINDER",
                frame_id=frame,
                pose_xyz=(tx, ty, height if kind == 3 else 0.22 if is_special else 0.16),
                scale_xyz=(0.42, 0.42, 0.44) if is_special else (0.36, 0.36, 0.32),
                color_rgba=color,
            )
        )
        t_mid += 1
        if choosing and tid in goal["views"]:
            continue
        if priority == "high":
            layers["tasks"].append(
                MarkerSpec(
                    ns="task_priority_rings",
                    marker_id=t_mid,
                    marker_type="LINE_STRIP",
                    frame_id=frame,
                    scale_xyz=(0.06, 0.0, 0.0),
                    color_rgba=(1.0, 0.86, 0.08, 1.0),
                    points=_circle_ring(tx, ty, 0.50, z=height + 0.26),
                )
            )
            t_mid += 1
        kind_tag = {1: "N", 2: "S", 3: "AIR"}.get(kind, f"K{kind}")
        owner = winner_by_task.get(tid, "")
        owner_tag = f"->{owner}" if owner else ""
        label = str(tinfo.get("site") or tid) if goal else f"{tid} [{kind_tag}|{priority}|{state}{owner_tag}]"
        layers["tasks"].append(
            MarkerSpec(
                ns="task_labels",
                marker_id=t_mid,
                marker_type="TEXT_VIEW_FACING",
                frame_id=frame,
                pose_xyz=(tx, ty - .88 if goal else ty, height + 0.65),
                scale_xyz=(0.0, 0.0, 0.34),
                color_rgba=(1.0, 1.0, 1.0, 0.96),
                text=label,
            )
        )
        t_mid += 1

    # Shared equipment choice. Show the pair as labels only, not a straight-line flight path.
    if choosing:
        for i, (task_id, site) in enumerate(sorted(goal["views"].items())):
            tx, ty = tasks[task_id]["pickup"]
            selected = task_id == goal["task"]
            color = (0.22, 1.0, 0.59, 1.0) if selected else (0.46, 0.81, 1.0, 0.94)
            layers["tasks"].append(MarkerSpec(
                "goal_candidates", i, "LINE_STRIP", frame, scale_xyz=(.07 if selected else .035, 0., 0.),
                color_rgba=color, points=_circle_ring(tx, ty, .75, z=.33)))
            layers["tasks"].append(MarkerSpec(
                "goal_views", i, "TEXT_VIEW_FACING", frame, pose_xyz=(tx, ty - 1.10, .48),
                scale_xyz=(0., 0., .37), color_rgba=color,
                text=f"{task_id}/{site}"))

    # 4. Robots & 5. Assignment order arrows
    latest_bid_by_robot: dict[str, dict[str, Any]] = {}
    for b in bids:
        rname = b["robot"]
        if b.get("score", 0.0) > 0.0:
            prev = latest_bid_by_robot.get(rname)
            if prev is None or b["score"] < prev["score"]:
                latest_bid_by_robot[rname] = b

    r_mid = 0
    a_mid = 0
    for rid, rinfo in sorted(robots.items()):
        rx, ry = float(rinfo["xy"][0]), float(rinfo["xy"][1])
        online = bool(rinfo.get("online", True))
        cap = tuple(rinfo.get("capability", []))
        speed = float(rinfo.get("speed", 0.0))
        active = rinfo.get("active")
        active_tid = active[0] if active else None
        queue = list(rinfo.get("queue", []))
        r_color = ROBOT_COLORS.get(rid, (0.9, 0.9, 0.9, 0.95)) if online else (0.95, 0.18, 0.18, 0.95)

        layers["robots"].append(
            MarkerSpec(
                ns="robot_rings",
                marker_id=r_mid,
                marker_type="LINE_STRIP",
                frame_id=frame,
                scale_xyz=(0.05, 0.0, 0.0),
                color_rgba=r_color,
                points=_circle_ring(rx, ry, 0.42, z=0.06),
            )
        )
        r_mid += 1

        air = rinfo.get("mobility") == "air"
        z = float(rinfo.get("z", 0.)) if air else 0.
        if air and status_msg.get("flight"):
            layers["robots"].extend(aircraft_specs(frame, rinfo, status_msg["flight"], r_color))
        if goal:
            layers["robots"].append(MarkerSpec(
                "robot_labels", r_mid, "TEXT_VIEW_FACING", frame,
                pose_xyz=(rx, ry + .78, z + .6), scale_xyz=(0., 0., .31),
                color_rgba=r_color, text=rid))
            r_mid += 1
            if choosing:
                continue
        else:
            best_bid = latest_bid_by_robot.get(rid)
            bid_note = (
                f"bid C{best_bid['cluster']} g={best_bid['gamma']:.2f} s={best_bid['score']:.1f}"
                if best_bid
                else ("bid=none" if bids else "")
            )
            status_tag = "ONLINE" if online else "OFFLINE"
            if air:
                status_tag = f"{rinfo.get('profile', '')} {rinfo.get('phase', 'unknown')}"
                bid_note = f"z={z:.1f}m  battery={rinfo.get('battery_pct', '?')}%  {rinfo.get('reason', '')}"
            label_lines = [
                f"{rid} [{status_tag}]",
                f"cap={list(cap)} v={speed:.2f}m/s",
                f"active={active_tid} queue={queue}",
            ]
            if bid_note:
                label_lines.append(bid_note)
            layers["robots"].append(
                MarkerSpec(
                    ns="robot_labels",
                    marker_id=r_mid,
                    marker_type="TEXT_VIEW_FACING",
                    frame_id=frame,
                    # Screen-facing text stays above the vehicle in the north-up demo view.
                    pose_xyz=(rx, ry + 1.30, z + 1.30),
                    scale_xyz=(0.0, 0.0, 0.38),
                    color_rgba=r_color,
                    text="\n".join(label_lines),
                )
            )
            r_mid += 1

        seq = ([active_tid] if active_tid else []) + queue
        prev_pt = (rx, ry, z + 0.20)
        for step_idx, tid in enumerate(seq, start=1):
            if tid not in tasks:
                continue
            tx, ty = float(tasks[tid]["pickup"][0]), float(tasks[tid]["pickup"][1])
            tz = float(tasks[tid].get("height_m", 0.))
            if air and rinfo.get("phase") in ("return", "landing"):
                tx, ty = status_msg["flight"]["home_xy"]
                if rinfo["phase"] == "landing":
                    tz = 0.
            nxt_pt = (tx, ty, tz + .20)
            layers["assignments"].append(
                MarkerSpec(
                    ns="assignment_arrows",
                    marker_id=a_mid,
                    marker_type="ARROW",
                    frame_id=frame,
                    scale_xyz=(0.06, 0.14, 0.22),
                    color_rgba=r_color,
                    points=[prev_pt, nxt_pt],
                )
            )
            a_mid += 1
            if goal and len(seq) == 1:
                prev_pt = nxt_pt
                continue
            layers["assignments"].append(
                MarkerSpec(
                    ns="assignment_order",
                    marker_id=a_mid,
                    marker_type="TEXT_VIEW_FACING",
                    frame_id=frame,
                    pose_xyz=(tx, ty, tz + 0.92),
                    scale_xyz=(0.0, 0.0, 0.24),
                    color_rgba=r_color,
                    text=f"{rid}#{step_idx}",
                )
            )
            a_mid += 1
            prev_pt = nxt_pt

    # A shared selection keeps the task/vehicle identifiers, arrows and hulls visible.
    # Detailed bids remain in /oath/status and the ordinary comparison display.
    if goal and not choosing:
        layers["clusters"] = [spec for spec in layers["clusters"] if spec.marker_type != "TEXT_VIEW_FACING"]
        layers["hud"] = shared_status(status_msg, frame)
        return layers

    # 6. HUD summary anchored near northernmost-western bound
    all_xy = [(float(t["pickup"][0]), float(t["pickup"][1])) for t in tasks.values()] + [
        (float(r["xy"][0]), float(r["xy"][1])) for r in robots.values()
    ]
    hud_x = min((p[0] for p in all_xy), default=0.0) - 1.5
    hud_y = max((p[1] for p in all_xy), default=0.0) + 2.5
    if choosing:
        center = (min((x for x, _ in all_xy), default=0.0) + max((x for x, _ in all_xy), default=0.0)) / 2.
        layers["hud"].append(MarkerSpec(
            "goal_choice", 0, "TEXT_VIEW_FACING", frame, pose_xyz=(center, hud_y, 2.2),
            scale_xyz=(0., 0., .42), color_rgba=(.93, .98, 1., 1.),
            text=f"PAUSED  |  {goal['task']} + {goal['site']}"))
        return layers
    counts = metrics.get("task_counts", {})
    dist_map = metrics.get("distance_m", {})
    dist_txt = ", ".join(f"{k}:{v:.1f}m" for k, v in sorted(dist_map.items())) or "0.0m"
    alloc_label = (status_msg.get("allocator") or {}).get("name") or status_msg.get("mode") or "unknown"
    est_label = (status_msg.get("estimator") or {}).get("name") or status_msg.get("world") or "none"
    layers["hud"].append(
        MarkerSpec(
            ns="planner_hud",
            marker_id=0,
            marker_type="TEXT_VIEW_FACING",
            frame_id=frame,
            pose_xyz=(hud_x, hud_y, 2.2),
            scale_xyz=(0.0, 0.0, 0.55),
            color_rgba=(0.95, 0.98, 1.0, 0.98),
            text=(
                f"FLEET HUD | mode={alloc_label} est={est_label} round={status_msg.get('round')} "
                f"paused={status_msg.get('paused')} rev={status_msg.get('revision')}\n"
                f"tasks={counts} | dist=({dist_txt}) | reassg={metrics.get('reassignments', 0)} "
                f"fail={metrics.get('execution_failures', 0)} sim={metrics.get('sim_seconds', 0):.1f}s"
            ),
        )
    )

    return layers


def _to_ros_marker(spec: MarkerSpec, stamp_msg: Any) -> Any:
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker

    type_map = {
        "ARROW": Marker.ARROW,
        "CUBE": Marker.CUBE,
        "SPHERE": Marker.SPHERE,
        "CYLINDER": Marker.CYLINDER,
        "LINE_STRIP": Marker.LINE_STRIP,
        "LINE_LIST": Marker.LINE_LIST,
        "SPHERE_LIST": Marker.SPHERE_LIST,
        "TEXT_VIEW_FACING": Marker.TEXT_VIEW_FACING,
    }
    marker = Marker()
    marker.header.frame_id = spec.frame_id
    marker.header.stamp = stamp_msg
    marker.ns = spec.ns
    marker.id = spec.marker_id
    marker.type = type_map[spec.marker_type]
    marker.action = Marker.ADD
    marker.pose.position.x = float(spec.pose_xyz[0])
    marker.pose.position.y = float(spec.pose_xyz[1])
    marker.pose.position.z = float(spec.pose_xyz[2])
    marker.pose.orientation.w = 1.0
    marker.scale.x = float(spec.scale_xyz[0])
    marker.scale.y = float(spec.scale_xyz[1])
    marker.scale.z = float(spec.scale_xyz[2])
    marker.color = ColorRGBA(
        r=float(spec.color_rgba[0]),
        g=float(spec.color_rgba[1]),
        b=float(spec.color_rgba[2]),
        a=float(spec.color_rgba[3]),
    )
    marker.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in spec.points]
    marker.text = spec.text
    return marker


def _specs_to_marker_array(specs: list[MarkerSpec], frame_id: str, stamp_msg: Any) -> Any:
    from visualization_msgs.msg import Marker, MarkerArray

    array = MarkerArray()
    clear = Marker()
    clear.header.frame_id = frame_id
    clear.header.stamp = stamp_msg
    clear.action = Marker.DELETEALL
    array.markers.append(clear)
    for spec in specs:
        array.markers.append(_to_ros_marker(spec, stamp_msg))
    return array


def run_ros_node() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray

    class OathRvizVisualizer(Node):
        def __init__(self) -> None:
            super().__init__("oath_rviz_visualizer")
            self.frame_id = "robot_map"
            sub_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            pub_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.initial_clusters = []
            self.viz_pubs = {
                name: self.create_publisher(MarkerArray, topic, pub_qos)
                for name, topic in VIZ_TOPICS.items()
            }
            self.create_subscription(String, "/oath/roadmap", self.on_roadmap, sub_qos)
            self.create_subscription(String, "/oath/status", self.on_status, sub_qos)
            self.get_logger().info("Fleet RViz MarkerArray observer initialized")

        def on_roadmap(self, msg: String) -> None:
            payload = json.loads(msg.data)
            self.frame_id = str(payload.get("frame", "robot_map"))
            specs = build_roadmap_specs(payload)
            stamp = self.get_clock().now().to_msg()
            self.viz_pubs["roadmap"].publish(_specs_to_marker_array(specs, self.frame_id, stamp))

        def on_status(self, msg: String) -> None:
            payload = json.loads(msg.data)
            if payload.get("round", 0) == 0:
                self.initial_clusters = []
            elif not self.initial_clusters and (payload.get("allocation") or {}).get("bids"):
                current = build_status_specs(payload, frame=self.frame_id)
                self.initial_clusters = [
                    m for m in current["clusters"] if m.ns in ("cluster_hulls", "cluster_labels")
                ]
            layers = build_status_specs(payload, self.frame_id, self.initial_clusters)
            stamp = self.get_clock().now().to_msg()
            for name, specs in layers.items():
                self.viz_pubs[name].publish(_specs_to_marker_array(specs, self.frame_id, stamp))

    rclpy.init()
    node = OathRvizVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run_ros_node()
