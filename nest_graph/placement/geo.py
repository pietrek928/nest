import math
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
from shapely import MultiPoint, Point, Polygon
from shapely.geometry.base import BaseGeometry

from nest_graph.utils import get_shape_exteriors

from nest_graph.geometry import Geometry, voronoi_vertices
from nest_graph.propose.context import search_region_for_placement
from nest_graph.geometry import batch_evaluate_local_placement_validity
from nest_graph.placement.common import resolve_placement_angles
from nest_graph.placement.guidance import propose_placements_guidance_cast
from nest_graph.placement.pattern import emit_packing_clear_batch
from nest_graph.placement.perimeter import (
    harvest_boundary_ring_coords,
    vertex_anchors_from_geom,
)
from nest_graph.placement.scene import placement_clearance_epsilon
from nest_graph.propose.geometry import (
    ProposeGeometry,
    batch_valid_flags,
    filter_candidates_batch,
)


def _append_ray_hit_pairs(
    pts: Sequence[tuple[float, float]],
    out: list[tuple[float, float, float, int, float]],
    *,
    attract_x: float,
    attract_y: float,
    frac_den: float,
    ray_len: float,
) -> None:
    """Append (x, y, span, is_mouth, attract_dist) from ordered frac pairs."""
    i = 0
    n = len(pts)
    while i < n:
        if i + 1 < n:
            x0, y0 = float(pts[i][0]), float(pts[i][1])
            x1, y1 = float(pts[i + 1][0]), float(pts[i + 1][1])
            span = math.hypot(x1 - x0, y1 - y0) / frac_den
            a0 = math.hypot(x0 - attract_x, y0 - attract_y)
            a1 = math.hypot(x1 - attract_x, y1 - attract_y)
            out.append((x0, y0, span, 1, a0))
            out.append((x1, y1, span, 0, a1))
            i += 2
        else:
            x0, y0 = float(pts[i][0]), float(pts[i][1])
            a0 = math.hypot(x0 - attract_x, y0 - attract_y)
            out.append((x0, y0, float(ray_len), 1, a0))
            i += 1


def _corridor_rank_span(span: float, span_floor: float, med_span: float) -> int:
    """0 = usable corridor band [floor, med]; 1 = noise/fat (demoted)."""
    if span_floor - 1e-12 <= span <= med_span + 1e-12:
        return 0
    return 1


def _ray_filter_guidance_split(
    propose_geom: ProposeGeometry,
    ordered: Sequence[tuple[float, float, float]],
    pt_push: Point,
    top_n: int,
) -> tuple[
    list[tuple[float, float, float]],
    list[tuple[float, float, float]],
    int,
    int,
]:
    """Guidance-margin filter with pen vs margin reject split (L2)."""
    margin = 0.0
    min_dist = float(getattr(propose_geom, "_min_dist", 0.0) or 0.0)
    if min_dist > 0.0:
        margin = min_dist + placement_clearance_epsilon(
            min_dist,
            ratio=float(getattr(propose_geom, "_epsilon_ratio", 0.05) or 0.05),
        )
    obstacles = propose_geom.obstacle_geoms_for_batch()
    cfg = propose_geom._propose_guidance_cfg(pt_push)
    kept: list[tuple[float, float, float]] = []
    rejected: list[tuple[float, float, float]] = []
    rej_pen = 0
    rej_margin = 0
    chunk = max(int(top_n) * 2, 32)
    for start in range(0, len(ordered), chunk):
        block = list(ordered[start:start + chunk])
        rows = batch_evaluate_local_placement_validity(
            propose_geom.part,
            [(float(c[0]), float(c[1]), float(c[2])) for c in block],
            obstacles,
            cfg,
        )
        for coords, (is_pen, clearance) in zip(block, rows, strict=True):
            if is_pen:
                rej_pen += 1
                rejected.append(coords)
                continue
            if margin > 0.0 and float(clearance) < margin:
                rej_margin += 1
                rejected.append(coords)
                continue
            kept.append(coords)
            if len(kept) >= int(top_n):
                return kept[: int(top_n)], rejected, rej_pen, rej_margin
        if len(kept) >= int(top_n):
            break
    return kept[: int(top_n)], rejected, rej_pen, rej_margin


def densify_points(geometry, distance, *, include_holes: bool = False):
    """Arc-length densify of boundary rings for Voronoi / free-space seeds.

    Prefers native ``Geometry.sample_boundary_rings``; Shapely path samples
    ring segments without per-step ``interpolate``.
    """
    if distance <= 0 or getattr(geometry, "is_empty", False):
        return MultiPoint()

    if isinstance(geometry, Geometry):
        pts = geometry.sample_boundary_rings(
            float(distance), exteriors_only=not include_holes
        )
        return MultiPoint([(x, y) for x, y in pts]) if pts else MultiPoint()

    rings, _, _ = harvest_boundary_ring_coords(
        geometry,
        exteriors_only=not include_holes,
        close_rings=True,
    )
    if not rings:
        for ring in get_shape_exteriors(geometry):
            coords = [(float(x), float(y)) for x, y in ring.coords]
            if coords:
                rings.append(coords)

    points: list[tuple[float, float]] = []
    step = float(distance)
    for coords in rings:
        n = len(coords)
        if n < 2:
            continue
        for i in range(n - 1):
            x0, y0 = coords[i]
            x1, y1 = coords[i + 1]
            dx = x1 - x0
            dy = y1 - y0
            length = math.hypot(dx, dy)
            if length <= 1e-15:
                continue
            points.append((x0, y0))
            n_mid = int(math.floor(length / step))
            for k in range(1, n_mid + 1):
                t = (k * step) / length
                if t >= 1.0 - 1e-15:
                    break
                points.append((x0 + t * dx, y0 + t * dy))
    return MultiPoint(points) if points else MultiPoint()


def propose_placements_voronoi(
    base_shape: BaseGeometry,
    shape_to_place: Polygon,
    sheet: Polygon,
    min_dist: float,
    *,
    use_free_region: bool = False,
    num_angles: int = 8,
    top_n: int = 3,
    densify_divisor: float = 20.0,
    max_sites: int = 64,
    focal_shape: Optional[BaseGeometry] = None,
    border_focus: bool = False,
    propose_geom: ProposeGeometry,
    pt_push: Point,
) -> List[Tuple[float, float, float]]:
    """
    Proposes placements using Voronoi vertices as candidate centers.

    Vertices from native Delaunay dual (``voronoi_vertices``); in-region filter
    via batch ``contains_point`` SoT (no Shapely diagram).
    """
    del shape_to_place  # clearance via propose_geom
    if max_sites <= 0 or top_n <= 0:
        return []
    region = search_region_for_placement(
        base_shape, sheet, sheet, min_dist,
        use_free_region=use_free_region, border_focus=border_focus,
    )
    if region.is_empty:
        return []

    attract = (
        focal_shape.centroid
        if focal_shape is not None and not focal_shape.is_empty
        else region.centroid
    )
    region_g = propose_geom.region_geometry(region)
    if region_g is None:
        return []

    extent = max(region.bounds[2] - region.bounds[0], region.bounds[3] - region.bounds[1])
    step = max(extent / densify_divisor, 1e-4)
    # Native densify: exteriors + hole walls (V2); dual → batch contains.
    sites = region_g.sample_boundary_rings(float(step), exteriors_only=False)
    if not sites:
        return []

    verts = voronoi_vertices(sites)
    if not verts:
        return []
    inside = region_g.contains_points_batch(verts)
    seen: set[tuple[float, float]] = set()
    candidate_points: list[tuple[float, float]] = []
    for (x, y), ok in zip(verts, inside, strict=True):
        if not ok:
            continue
        key = (round(float(x), 4), round(float(y), 4))
        if key in seen:
            continue
        seen.add(key)
        candidate_points.append((float(x), float(y)))
    if not candidate_points:
        return []

    attract_x, attract_y = float(attract.x), float(attract.y)
    # Attract-nearest max_sites (medial + near-focal); lex cover left seed0 starved.
    candidate_points.sort(
        key=lambda p: math.hypot(p[0] - attract_x, p[1] - attract_y)
    )
    if len(candidate_points) > max_sites:
        candidate_points = candidate_points[: int(max_sites)]

    angles = np.linspace(0, 2 * np.pi, num_angles, endpoint=False)
    raw: list[tuple[float, float, float]] = []
    costs: list[float] = []
    for px, py in candidate_points:
        cost = math.hypot(px - attract_x, py - attract_y)
        for angle in angles:
            raw.append((float(px), float(py), float(angle)))
            costs.append(cost)
    if not raw:
        return []

    valid_set = set(filter_candidates_batch(propose_geom, raw, pt_push))
    propositions = [
        {"coords": c, "cost": cost}
        for c, cost in zip(raw, costs, strict=True)
        if c in valid_set
    ]
    propositions.sort(key=lambda x: x["cost"])
    return [p["coords"] for p in propositions[:top_n]]

def propose_placements_raycasting(
    base_shape: BaseGeometry,
    shape_to_place: Polygon,
    sheet: Polygon,
    min_dist: float,
    *,
    use_free_region: bool = False,
    num_rays: int = 12,
    num_angles: int = 8,
    top_n: int = 3,
    anchor_stride: int = 2,
    focal_shape: Optional[BaseGeometry] = None,
    border_focus: bool = False,
    propose_geom: ProposeGeometry,
    pt_push: Point,
    rim_anchor_geoms: Sequence[BaseGeometry | Geometry] | None = None,
    attract_xy: tuple[float, float] | None = None,
    placement_angles: np.ndarray | Sequence[float] | None = None,
    propose_cfg=None,
) -> List[Tuple[float, float, float]]:
    """Cast rays from boundary vertices; filter guidance then emit/cast repair (L2)."""
    region = search_region_for_placement(
        base_shape, sheet, sheet, min_dist,
        use_free_region=use_free_region, border_focus=border_focus,
    )
    if region.is_empty:
        return []

    if focal_shape is not None and not focal_shape.is_empty:
        anchor_source = focal_shape
    elif use_free_region:
        anchor_source = region
    else:
        anchor_source = base_shape if not base_shape.is_empty else region

    if attract_xy is not None:
        attract_x, attract_y = float(attract_xy[0]), float(attract_xy[1])
    else:
        attract = (
            focal_shape.centroid
            if focal_shape is not None and not focal_shape.is_empty
            else region.centroid
        )
        attract_x, attract_y = float(attract.x), float(attract.y)

    t_ray0 = time.perf_counter()
    region_g = propose_geom.region_geometry(region)
    if region_g is None:
        return []

    src_for_harvest: BaseGeometry | Geometry = anchor_source
    if anchor_source is region:
        src_for_harvest = region_g
    anchors_xy, native_n, from_n = vertex_anchors_from_geom(src_for_harvest)
    if rim_anchor_geoms:
        for geom in rim_anchor_geoms:
            if geom is None or getattr(geom, "is_empty", True):
                continue
            extra, n_nat, n_fs = vertex_anchors_from_geom(geom)
            anchors_xy.extend(extra)
            native_n += n_nat
            from_n += n_fs
    propose_geom._last_ray_anchor_native_n = int(native_n)
    propose_geom._last_ray_anchor_from_shapely_n = int(from_n)

    max_anchors = 200
    if len(anchors_xy) > max_anchors:
        step = len(anchors_xy) / max_anchors
        anchors_xy = [anchors_xy[int(i * step)] for i in range(max_anchors)]

    min_x, min_y, max_x, max_y = region.bounds
    ray_len = np.sqrt((max_x - min_x) ** 2 + (max_y - min_y) ** 2)

    ray_angles = np.linspace(0, 2 * np.pi, num_rays, endpoint=False)
    # L2: A′ grain via resolve_placement_angles (same as erosion/walk).
    place_angles = resolve_placement_angles(
        np.asarray(placement_angles, dtype=np.float64)
        if placement_angles is not None
        else None,
        int(num_angles),
    )

    stride = max(1, anchor_stride)
    sample_fracs = (0.1, 0.5)
    origins: list[tuple[float, float]] = []
    directions: list[tuple[float, float]] = []
    for ax, ay in anchors_xy[::stride]:
        for r_angle in ray_angles:
            dx = ray_len * float(np.cos(r_angle))
            dy = ray_len * float(np.sin(r_angle))
            origins.append((float(ax), float(ay)))
            directions.append((dx, dy))
    n_frac = len(sample_fracs)
    mouth_frac = float(sample_fracs[0]) if n_frac else 0.1
    mid_frac = float(sample_fracs[1]) if n_frac >= 2 else mouth_frac
    frac_den = max(abs(mid_frac - mouth_frac), 1e-9)

    hits_meta: list[tuple[float, float, float, int, float]] = []
    ray_except_n = 0
    if origins:
        try:
            coords_flat, offsets = region_g.clip_ray_interior_batch(
                origins, directions, float(ray_len), sample_fracs,
            )
            n_rays = len(offsets) - 1
            for i in range(n_rays):
                a = int(offsets[i])
                b = int(offsets[i + 1])
                pts = [
                    (float(coords_flat[2 * k]), float(coords_flat[2 * k + 1]))
                    for k in range(a, b)
                ]
                _append_ray_hit_pairs(
                    pts,
                    hits_meta,
                    attract_x=attract_x,
                    attract_y=attract_y,
                    frac_den=frac_den,
                    ray_len=float(ray_len),
                )
        except Exception:
            ray_except_n += 1
            for (ox, oy), (dx, dy) in zip(origins, directions, strict=True):
                try:
                    hits = region_g.clip_ray_interior(
                        (ox, oy), (dx, dy), float(ray_len), sample_fracs,
                    )
                except Exception:
                    ray_except_n += 1
                    hits = []
                _append_ray_hit_pairs(
                    [(float(x), float(y)) for x, y in hits],
                    hits_meta,
                    attract_x=attract_x,
                    attract_y=attract_y,
                    frac_den=frac_den,
                    ray_len=float(ray_len),
                )

    pose_list: list[tuple[float, float, float]] = []
    cost_list: list[float] = []
    span_list: list[float] = []
    rank_span_list: list[float] = []
    mouth_list: list[int] = []
    seen: set[tuple[float, float, float]] = set()
    # peak_ray telem = max emit across iters; densify ray=0/0 is kept count.
    expand_cap = max(int(top_n) * 4, int(top_n))
    span_floor = max(float(ray_len) / 32.0, 1e-6)
    min_span = -1.0
    short_n = 0
    med_span = 0.0
    if hits_meta:
        spans = [h[2] for h in hits_meta]
        min_span = float(min(spans))
        usable = [s for s in spans if s >= span_floor - 1e-12]
        spans_sorted = sorted(usable) if usable else sorted(spans)
        med_span = float(spans_sorted[len(spans_sorted) // 2])
        short_n = sum(
            1 for s in spans if span_floor - 1e-12 <= s <= med_span + 1e-12
        )

    hits_meta.sort(
        key=lambda h: (
            h[4],
            _corridor_rank_span(h[2], span_floor, med_span),
            0 if h[3] else 1,
        )
    )
    for pt_x, pt_y, span, is_mouth, hit_cost in hits_meta:
        for p_angle in place_angles:
            coords = (pt_x, pt_y, float(p_angle))
            key = (round(coords[0], 4), round(coords[1], 4), round(coords[2], 4))
            if key in seen:
                continue
            seen.add(key)
            pose_list.append(coords)
            cost_list.append(hit_cost)
            span_list.append(span)
            rank_span_list.append(
                float(_corridor_rank_span(span, span_floor, med_span))
            )
            mouth_list.append(int(is_mouth))
            if len(pose_list) >= expand_cap:
                break
        if len(pose_list) >= expand_cap:
            break

    propose_geom._last_ray_except_n = int(ray_except_n)
    propose_geom._last_ray_rej_pen = 0
    propose_geom._last_ray_rej_margin = 0
    propose_geom._last_ray_rejected = []
    if not pose_list:
        propose_geom._last_ray_short_span_kept = 0
        propose_geom._last_ray_short_span_n = int(short_n)
        propose_geom._last_ray_min_span = float(min_span)
        return []
    _ray_ms = (time.perf_counter() - t_ray0) * 1000.0
    propose_geom._last_raycast_ms = float(
        getattr(propose_geom, "_last_raycast_ms", 0.0) or 0.0
    ) + _ray_ms
    span_map = {c: sp for c, sp in zip(pose_list, span_list, strict=True)}
    order = sorted(
        range(len(pose_list)),
        key=lambda i: (
            rank_span_list[i],
            0 if mouth_list[i] else 1,
            cost_list[i],
        ),
    )
    ordered = [pose_list[i] for i in order]
    kept, rejected, rej_pen, rej_margin = _ray_filter_guidance_split(
        propose_geom, ordered, pt_push, int(top_n),
    )
    propose_geom._last_ray_rej_pen = int(rej_pen)
    propose_geom._last_ray_rej_margin = int(rej_margin)
    propose_geom._last_ray_rejected = list(rejected[: max(int(top_n) * 2, 16)])

    # L2 repair: margin-dominated → emit SoT; pen-dominated → guidance_cast.
    if not kept and ordered:
        if int(rej_margin) >= int(rej_pen):
            emit_flags = emit_packing_clear_batch(propose_geom, ordered)
            kept = [
                c for c, ok in zip(ordered, emit_flags, strict=True) if ok
            ][: int(top_n)]
            propose_geom._last_ray_emit_repair = int(len(kept))
        elif propose_cfg is not None and rejected:
            cast_out = propose_placements_guidance_cast(
                rejected[: max(int(top_n) * 2, 8)],
                pt_push,
                propose_geom,
                propose_cfg,
                min_dist=float(min_dist),
                top_n=int(top_n),
            )
            kept = list(cast_out)[: int(top_n)]
            propose_geom._last_ray_cast_repair = int(len(kept))
        else:
            propose_geom._last_ray_emit_repair = 0
            propose_geom._last_ray_cast_repair = 0
    else:
        propose_geom._last_ray_emit_repair = 0
        propose_geom._last_ray_cast_repair = 0

    short_kept = sum(
        1
        for c in kept
        if span_floor - 1e-12 <= span_map.get(c, 1e9) <= med_span + 1e-12
    )
    propose_geom._last_ray_short_span_kept = int(short_kept)
    propose_geom._last_ray_short_span_n = int(short_n)
    propose_geom._last_ray_min_span = float(min_span)
    return kept
