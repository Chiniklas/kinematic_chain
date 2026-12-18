"""Shared planar hand/link collision geometry used by optimization and validation."""
from __future__ import annotations
import math
from typing import Any
import numpy as np
Point = tuple[float, float]
Problem = Any
Objective = Any

def joint_flexion_rad(target: dict, progress):
    """Nominal flexion, with optional per-joint quadratic phase corrections."""
    schedule = target.get("joint_flexion_schedule_deg")
    if schedule:
        # Uniform phase knots, with independent angles for MCP, PIP and DIP.
        size = len(schedule["mcp"])
        position = np.clip(progress, 0., 1.) * (size - 1)
        if np.ndim(progress) == 0:
            left = min(int(position), size - 2)
            blend = position - left
            return tuple(math.radians(values[left] + blend * (values[left+1] - values[left]))
                         for values in (schedule[k] for k in ("mcp", "pip", "dip")))
        knots = np.arange(size)
        return tuple(np.deg2rad(np.interp(position, knots, schedule[k])) for k in ("mcp", "pip", "dip"))
    limits = target["joint_flexion_ranges_deg"]
    shape = target.get("joint_phase_curvature", (0.0, 0.0, 0.0))
    return tuple(math.radians(limits[key]["max"]) * (progress + c * progress * (1 - progress))
                 for key, c in zip(("mcp", "pip", "dip"), shape, strict=True))


def _hand_joint_geometry(
    problem: Problem, objective: Objective, progress: float,
) -> tuple[tuple[Point, Point, Point, Point], tuple[float, float, float]]:
    if not 0.0 <= progress <= 1.0:
        raise ValueError("finger trajectory progress must be within [0, 1]")
    lengths = objective.data["phalanx_lengths_mm"]
    mcp, pip, dip = joint_flexion_rad(objective.data, progress)
    headings = (-mcp, -(mcp + pip), -(mcp + pip + dip))
    segment_lengths = (
        float(lengths["proximal"]),
        float(lengths["middle"]),
        float(lengths["distal"]),
    )
    joints: list[Point] = [(0.0, -problem.dorsal_clearance_mm)]
    for length, heading in zip(segment_lengths, headings):
        joints.append((
            joints[-1][0] + length * math.cos(heading),
            joints[-1][1] + length * math.sin(heading),
        ))
    return tuple(joints), headings  # type: ignore[return-value]


def _point_segment_distance(point: Point, start: Point, end: Point) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared <= 1e-18:
        return math.dist(point, start)
    fraction = max(0.0, min(
        1.0,
        ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy)
        / length_squared,
    ))
    projection = (start[0] + fraction * dx, start[1] + fraction * dy)
    return math.dist(point, projection)


def _cross(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    tolerance = 1e-10
    ab_c, ab_d = _cross(a, b, c), _cross(a, b, d)
    cd_a, cd_b = _cross(c, d, a), _cross(c, d, b)
    if ((ab_c > tolerance and ab_d < -tolerance)
            or (ab_c < -tolerance and ab_d > tolerance)) and (
        (cd_a > tolerance and cd_b < -tolerance)
        or (cd_a < -tolerance and cd_b > tolerance)
    ):
        return True
    return any((
        abs(ab_c) <= tolerance and _point_segment_distance(c, a, b) <= tolerance,
        abs(ab_d) <= tolerance and _point_segment_distance(d, a, b) <= tolerance,
        abs(cd_a) <= tolerance and _point_segment_distance(a, c, d) <= tolerance,
        abs(cd_b) <= tolerance and _point_segment_distance(b, c, d) <= tolerance,
    ))


def _segment_distance(a: Point, b: Point, c: Point, d: Point) -> float:
    if _segments_intersect(a, b, c, d):
        return 0.0
    return min(
        _point_segment_distance(a, c, d),
        _point_segment_distance(b, c, d),
        _point_segment_distance(c, a, b),
        _point_segment_distance(d, a, b),
    )


def _trim_segment_endpoint(
    start: Point, end: Point, trim_mm: float, trim_start: bool,
) -> tuple[Point, Point] | None:
    length = math.dist(start, end)
    if length <= trim_mm:
        return None
    fraction = trim_mm / length
    if trim_start:
        start = (
            start[0] + fraction * (end[0] - start[0]),
            start[1] + fraction * (end[1] - start[1]),
        )
    else:
        end = (
            end[0] + fraction * (start[0] - end[0]),
            end[1] + fraction * (start[1] - end[1]),
        )
    return start, end


def _hand_capsules(
    problem: Problem, objective: Objective, progress: float,
) -> tuple[tuple[str, Point, Point, float], ...]:
    joints, headings = _hand_joint_geometry(problem, objective, progress)
    hand = problem.nominal_design["human_hand_model"]
    palm = hand["palm"]
    palm_width = float(palm["width_mm"])
    palm_y = -problem.dorsal_clearance_mm - palm_width / 2.0
    capsules: list[tuple[str, Point, Point, float]] = [(
        "palm",
        (-float(palm["length_mm"]), palm_y),
        (0.0, palm_y),
        palm_width / 2.0,
    )]
    phalanx_rows = {
        row["id"]: row for row in hand["phalanges"]
    }
    segment_ids = ("proximal_phalanx", "middle_phalanx", "distal_phalanx")
    for index, (segment_id, heading) in enumerate(zip(segment_ids, headings)):
        width = float(phalanx_rows[segment_id]["width_mm"])
        dorsal_normal = (-math.sin(heading), math.cos(heading))
        offset = (-width * dorsal_normal[0] / 2.0, -width * dorsal_normal[1] / 2.0)
        capsules.append((
            segment_id,
            (joints[index][0] + offset[0], joints[index][1] + offset[1]),
            (joints[index + 1][0] + offset[0], joints[index + 1][1] + offset[1]),
            width / 2.0,
        ))
    return tuple(capsules)


def _mechanism_segments(
    problem: Problem, positions: dict[str, Point], mount_exclusion_mm: float,
) -> tuple[tuple[str, Point, Point], ...]:
    segments: list[tuple[str, Point, Point]] = []
    mount = next(a for a in problem.nominal_design['exoskeleton_attachments'] if a['id']=='dorsal_input_mount')['mechanism_node']
    for dimension in problem.nominal_design["dimensions"]:
        if dimension["body"] == "ground":
            continue
        first_id, second_id = dimension["nodes"]
        start, end = positions[first_id], positions[second_id]
        if first_id == mount:
            trimmed = _trim_segment_endpoint(start, end, mount_exclusion_mm, True)
        elif second_id == mount:
            trimmed = _trim_segment_endpoint(start, end, mount_exclusion_mm, False)
        else:
            trimmed = (start, end)
        if trimmed is not None:
            segments.append((dimension["id"], *trimmed))
    return tuple(segments)


def _mechanism_polygons(
    problem: Problem, positions: dict[str, Point], mount_exclusion_mm: float,
) -> tuple[tuple[str, tuple[Point, ...]], ...]:
    polygons: list[tuple[str, tuple[Point, ...]]] = []
    mount = next(a for a in problem.nominal_design['exoskeleton_attachments'] if a['id']=='dorsal_input_mount')['mechanism_node']
    for body in problem.nominal_design["bodies"]:
        node_ids = body["nodes"]
        if body["kind"] == "ground" or len(node_ids) < 3:
            continue
        points = [positions[node_id] for node_id in node_ids]
        if mount in node_ids:
            index = node_ids.index(mount)
            previous_point = points[index - 1]
            d_point = points[index]
            next_point = points[(index + 1) % len(points)]
            previous_trim = _trim_segment_endpoint(
                d_point, previous_point, mount_exclusion_mm, True,
            )
            next_trim = _trim_segment_endpoint(
                d_point, next_point, mount_exclusion_mm, True,
            )
            if previous_trim is None or next_trim is None:
                continue
            points = (
                points[:index]
                + [previous_trim[0], next_trim[0]]
                + points[index + 1:]
            )
        polygons.append((body["id"], tuple(points)))
    return tuple(polygons)


def _point_in_polygon(point: Point, polygon: tuple[Point, ...]) -> bool:
    inside = False
    x, y = point
    previous = polygon[-1]
    for current in polygon:
        x1, y1 = previous
        x2, y2 = current
        if ((y1 > y) != (y2 > y)):
            crossing_x = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < crossing_x:
                inside = not inside
        previous = current
    return inside


def _point_polygon_signed_distance(point: Point, polygon: tuple[Point, ...]) -> float:
    distance = min(
        _point_segment_distance(point, polygon[index - 1], polygon[index])
        for index in range(len(polygon))
    )
    return -distance if _point_in_polygon(point, polygon) else distance


def _segment_polygon_signed_distance(
    start: Point, end: Point, polygon: tuple[Point, ...], samples: int,
) -> float:
    if any(
        _segments_intersect(start, end, polygon[index - 1], polygon[index])
        for index in range(len(polygon))
    ):
        return 0.0
    return min(
        _point_polygon_signed_distance((
            start[0] + fraction * (end[0] - start[0]),
            start[1] + fraction * (end[1] - start[1]),
        ), polygon)
        for fraction in np.linspace(0.0, 1.0, samples)
    )


def _softplus(value: float, width: float) -> float:
    scaled = value / width
    if scaled > 40.0:
        return value
    if scaled < -40.0:
        return width * math.exp(scaled)
    return width * math.log1p(math.exp(scaled))


def _smooth_max(values: list[float], temperature: float) -> float:
    maximum = max(values)
    return maximum + temperature * math.log(
        sum(math.exp((value - maximum) / temperature) for value in values)
        / len(values)
    )


def _sampled_capsule_clearances(
    start: Point,
    end: Point,
    radius: float,
    hand_start: Point,
    hand_end: Point,
    hand_radius: float,
    samples: int,
) -> tuple[float, ...]:
    """Provide collision gradients even while two finite segment axes intersect."""
    return tuple(
        _point_segment_distance(
            (
                start[0] + fraction * (end[0] - start[0]),
                start[1] + fraction * (end[1] - start[1]),
            ),
            hand_start,
            hand_end,
        ) - radius - hand_radius
        for fraction in np.linspace(0.0, 1.0, samples)
    )
