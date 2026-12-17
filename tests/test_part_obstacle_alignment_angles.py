"""Letter B: part×obstacle flush angles include triangle hypotenuse docks."""

import math

from shapely.geometry import box

from nest_graph.placement.common import (
    part_obstacle_alignment_angles,
    placement_angle_grid,
)
from nest_graph.shapes_catalog import make_tri


def test_triangle_flush_theta_against_axis_edge():
    tri = make_tri(1.5, 0.7)
    wall = box(0, 0, 2, 0.01)  # near-horizontal obstacle edge
    angs = part_obstacle_alignment_angles(tri, [wall], ref_xy=(1.0, 1.0))
    assert len(angs) >= 2
    # Hypotenuse dock onto horizontal: θ ≈ −atan2(h, w) (+π companions).
    coords = list(tri.exterior.coords)
    # Longest edge of the right triangle is the hypotenuse.
    edges = []
    for i in range(len(coords) - 1):
        dx = coords[i + 1][0] - coords[i][0]
        dy = coords[i + 1][1] - coords[i][1]
        edges.append((math.hypot(dx, dy), math.atan2(dy, dx)))
    edges.sort(reverse=True)
    hyp = edges[0][1]
    want = (-hyp) % (2.0 * math.pi)
    assert any(abs(((a - want + math.pi) % (2 * math.pi)) - math.pi) < 0.05 for a in angs)
    sheet = box(0, 0, 12, 12)
    base = placement_angle_grid(sheet, wall, 8)
    with_part = placement_angle_grid(sheet, wall, 8, shape_to_place=tri)
    assert len(with_part) >= len(base)


def test_empty_obstacles_returns_empty():
    tri = make_tri(1.5, 0.7)
    assert part_obstacle_alignment_angles(tri, []) == []
