import math
from typing import Sequence

import numpy as np
from shapely import MultiPolygon, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from nest_graph.geometry import (
    Geometry,
    StaticCollisionScene,
    find_polygon_distances_bipartite,
    find_polygon_intersections,
    find_polygon_intersections_bipartite,
)
from nest_graph.placement.outline import outline_ring_geom
from nest_graph.utils import transform_poly

_MAX_OBSTACLE_PARTS = 32
# Prefer bbox safe-zone when it retains enough area for sampling; else Minkowski.
_SAFE_ZONE_BBOX_AREA_FRAC = 1e-3
_SAFE_ZONE_BBOX_AREA_FLOOR = 1e-6


def as_geometry(g) -> Geometry | None:
    """Coerce Shapely / Geometry / None → Geometry | None."""
    if g is None:
        return None
    if isinstance(g, Geometry):
        return g
    if hasattr(g, "is_empty") and g.is_empty:
        return None
    return Geometry.from_shapely(g)


def dual_pose_from_base(
    part_base: Geometry,
    part_poly: Polygon,
    tr: Sequence[float] | np.ndarray,
) -> tuple[Geometry, BaseGeometry]:
    """Native clearance pose + matching Shapely poly (one sync site)."""
    t = np.asarray(tr, dtype=np.float64).reshape(3)
    native = part_base.apply_transform(float(t[0]), float(t[1]), float(t[2]))
    return native, transform_poly(part_poly, t)


def part_base_geoms(
    part_by_group: dict[int, Polygon],
    *,
    part_bases: dict[int, Geometry] | None = None,
) -> dict[int, Geometry]:
    """Reuse caller natives when present; otherwise build once per gid."""
    out: dict[int, Geometry] = {}
    if part_bases:
        for gid, g in part_bases.items():
            if g is not None and not getattr(g, "is_empty", False):
                out[int(gid)] = g
    for gid, poly in part_by_group.items():
        ig = int(gid)
        if ig in out or poly is None or getattr(poly, "is_empty", False):
            continue
        out[ig] = Geometry.from_shapely(poly)
    return out


def is_board_adj(
    poly,
    sheet: Polygon,
    min_dist: float,
    *,
    gap: float | None = None,
    ring: Geometry | None = None,
) -> bool:
    """Board-adjacent if standoff ≤ min_dist + 2*gap (edge-to-edge)."""
    if poly is None or (hasattr(poly, "is_empty") and poly.is_empty):
        return False
    if sheet is None or sheet.is_empty:
        return False
    board_ring = ring if ring is not None else outline_ring_geom(sheet)
    if board_ring is None:
        return False
    if gap is not None:
        g_gap = float(gap)
    else:
        # Cycle: placement.common → propose.context → propose.__init__/pipeline →
        # placement.edge → common.
        from nest_graph.propose.context import _cluster_merge_gap

        g_gap = float(_cluster_merge_gap([poly], min_dist, sheet))
    geom = as_geometry(poly)
    if geom is None:
        return False
    try:
        return float(geom.standoff_distance(board_ring)) <= float(min_dist) + 2.0 * g_gap + 1e-9
    except Exception:
        return False


def part_void_adj(
    part: BaseGeometry | Geometry | None,
    void: BaseGeometry | Polygon | None,
    min_dist: float,
    *,
    void_geom: Geometry | None = None,
    part_geom: Geometry | None = None,
) -> bool:
    """True if part intersects or is within 2·min_dist of the free void region."""
    if void is None and void_geom is None:
        return False
    if part is None:
        return False
    pg = part_geom
    if pg is None:
        if isinstance(part, Geometry):
            pg = part
        else:
            if getattr(part, "is_empty", True):
                return False
            pg = as_geometry(part)
    if pg is None or getattr(pg, "is_empty", False):
        return False
    vg = void_geom
    if vg is None:
        if void is None:
            return False
        if isinstance(void, Geometry):
            vg = void
        else:
            if getattr(void, "is_empty", True):
                return False
            vg = as_geometry(void)
    if vg is None:
        return False
    try:
        thr = 2.0 * float(min_dist) + 1e-9
        return pg.intersects(vg) or float(pg.distance(vg)) <= thr
    except Exception:
        return False


def placement_obstacles(voids, packed) -> list[Geometry]:
    """Assemble voids + packed into one obstacle list (board membership + packing)."""
    obs: list[Geometry] = []
    if voids:
        if isinstance(voids, Geometry):
            obs.append(voids)
        else:
            for v in voids:
                vg = as_geometry(v)
                if vg is not None:
                    obs.append(vg)
    if packed is None:
        return obs
    if isinstance(packed, Geometry):
        obs.append(packed)
        return obs
    for o in packed:
        og = as_geometry(o)
        if og is not None:
            obs.append(og)
    return obs


def _coerce_geom_list(
    polys: Sequence | None,
    indices: Sequence[int] | None,
    geoms: Sequence[Geometry | None] | None,
) -> tuple[list[Geometry], int, int]:
    """Build Geometry list for packing-clear; returns (geoms, native_n, from_shapely_n)."""
    out: list[Geometry] = []
    native_n = 0
    from_shapely_n = 0
    if indices is None:
        idxs = list(range(len(polys or ())))
    else:
        idxs = [int(i) for i in indices]
    for ia in idxs:
        g: Geometry | None = None
        if geoms is not None and 0 <= ia < len(geoms) and geoms[ia] is not None:
            g = geoms[ia]
            if isinstance(g, Geometry):
                native_n += 1
                out.append(g)
                continue
        if polys is None or ia < 0 or ia >= len(polys):
            continue
        pa = polys[ia]
        if pa is None or (hasattr(pa, "is_empty") and pa.is_empty):
            continue
        if isinstance(pa, Geometry):
            native_n += 1
            out.append(pa)
            continue
        cg = as_geometry(pa)
        if cg is not None:
            from_shapely_n += 1
            out.append(cg)
    return out, native_n, from_shapely_n


def selection_packing_clear(
    polys: Sequence | None,
    selected_indices: Sequence[int],
    *,
    fixed_obstacles: Sequence | None = None,
    geoms: Sequence[Geometry | None] | None = None,
    fixed_geoms: Sequence[Geometry | None] | None = None,
    min_dist: float = 0.0,
    require_clearance: bool = False,
    telem: dict | None = None,
) -> bool:
    """One packing-clear SoT: C++ find_polygon_intersections (Penetrating; kisses OK).

    Optional ``geoms`` / ``fixed_geoms`` skip ``from_shapely``. Clearance distance
    is only checked when ``require_clearance`` (pairwise path).
    """
    sel = [int(i) for i in selected_indices]
    sel_geoms, native_n, from_n = _coerce_geom_list(polys, sel, geoms)
    if telem is not None:
        telem["packing_clear_native_n"] = int(
            telem.get("packing_clear_native_n", 0) or 0
        ) + int(native_n)
        telem["packing_clear_from_shapely_n"] = int(
            telem.get("packing_clear_from_shapely_n", 0) or 0
        ) + int(from_n)
    if len(sel_geoms) >= 2:
        hits = find_polygon_intersections(sel_geoms)
        if hits:
            return False
    if require_clearance and float(min_dist) > 0.0 and len(sel_geoms) >= 2:
        for a in range(len(sel_geoms)):
            for b in range(a + 1, len(sel_geoms)):
                if float(sel_geoms[a].distance(sel_geoms[b])) < float(min_dist):
                    return False
    fixed_list: list[Geometry] = []
    if fixed_geoms is not None:
        for g in fixed_geoms:
            if g is not None and isinstance(g, Geometry):
                fixed_list.append(g)
    elif fixed_obstacles:
        for obs in fixed_obstacles:
            if obs is None or getattr(obs, "is_empty", False):
                continue
            if isinstance(obs, Geometry):
                fixed_list.append(obs)
                continue
            og = as_geometry(obs)
            if og is not None:
                fixed_list.append(og)
                if telem is not None:
                    telem["packing_clear_from_shapely_n"] = int(
                        telem.get("packing_clear_from_shapely_n", 0) or 0
                    ) + 1
    if sel_geoms and fixed_list:
        bi = find_polygon_intersections_bipartite(sel_geoms, fixed_list)
        if bi:
            return False
    return True


def is_pose_clear_vs_fixed(
    candidate_poly: BaseGeometry | Geometry,
    fixed_obstacles: Sequence[BaseGeometry] | None,
    overlap_area_tol: float = 1e-12,
    *,
    fixed_geoms: Sequence[Geometry | None] | None = None,
) -> bool:
    """Hard-overlap gate vs locked seeds (packing Penetrating SoT).

    ``overlap_area_tol`` ignored (Penetrating intersects).
    """
    del overlap_area_tol
    if candidate_poly is None or getattr(candidate_poly, "is_empty", False):
        return False
    cand_g = (
        candidate_poly
        if isinstance(candidate_poly, Geometry)
        else as_geometry(candidate_poly)
    )
    if cand_g is None:
        return False
    return selection_packing_clear(
        None,
        [0],
        geoms=[cand_g],
        fixed_obstacles=fixed_obstacles,
        fixed_geoms=fixed_geoms,
    )


# Compat alias for call sites / tests still importing the old name.
is_pose_clear_vs_fixed_shapely = is_pose_clear_vs_fixed


def post_pack_overlap_ok(
    polys: Sequence[BaseGeometry],
    selected_indices: Sequence[int],
    *,
    fixed_obstacles: Sequence[BaseGeometry] | None = None,
    overlap_area_tol: float = 1e-12,
    geoms: Sequence[Geometry | None] | None = None,
    fixed_geoms: Sequence[Geometry | None] | None = None,
    telem: dict | None = None,
) -> bool:
    """Post-pack / path overlap SoT via packing Penetrating intersects."""
    del overlap_area_tol
    return selection_packing_clear(
        polys,
        selected_indices,
        fixed_obstacles=fixed_obstacles,
        geoms=geoms,
        fixed_geoms=fixed_geoms,
        telem=telem,
    )


def selection_pairwise_independent(
    polys: Sequence[BaseGeometry],
    selected_indices: Sequence[int],
    min_dist: float = 0.0,
    *,
    require_clearance: bool = False,
    geoms: Sequence[Geometry | None] | None = None,
    telem: dict | None = None,
) -> bool:
    """Cheap independence check on the selected subset only.

    Matches ``make_polygon_graph`` / C++ packing intersects: hard overlap only
    (EPA penetration depth > 1e-9). Zero-depth edge kisses are independent.
    Pass ``require_clearance=True`` to also enforce pairwise ``min_dist``.
    """
    return selection_packing_clear(
        polys,
        selected_indices,
        geoms=geoms,
        min_dist=float(min_dist),
        require_clearance=bool(require_clearance),
        telem=telem,
    )


def is_pose_clear(
    candidate,
    voids,
    packed,
    min_dist: float,
    *,
    obs: list[Geometry] | None = None,
    scene: StaticCollisionScene | None = None,
) -> bool:
    """Clearance SoT: StaticCollisionScene / Penetrating vs voids+packed (no fully_inside).

    Optional ``obs`` must be ``placement_obstacles(...)`` (or equivalent Geometry
    list) — not a second assembler. Optional ``scene`` reuses a prebuilt
    ``StaticCollisionScene`` when voids+packed are fixed across candidates.
    """
    cand_g = as_geometry(candidate)
    if cand_g is None:
        return False
    obstacles = obs if obs is not None else placement_obstacles(voids, packed)
    if not obstacles:
        return True
    md = float(min_dist)
    if md <= 0.0:
        return clear_of_geoms(cand_g, obstacles, 0.0)
    if scene is not None:
        return bool(scene.is_valid_placement(cand_g, min_dist=md))
    built = StaticCollisionScene.build(obstacles, aura=0.5)
    return bool(built.is_valid_placement(cand_g, min_dist=md))


def clearance_scene(
    voids,
    packed,
    min_dist: float,
    *,
    obs: list[Geometry] | None = None,
) -> tuple[list[Geometry], StaticCollisionScene | None]:
    """One obs list + optional Scene for looped ``is_pose_clear`` (cluster_repack SoT)."""
    obstacles = obs if obs is not None else placement_obstacles(voids, packed)
    if float(min_dist) <= 0.0 or not obstacles:
        return obstacles, None
    return obstacles, StaticCollisionScene.build(obstacles, aura=0.5)


def clear_of_geoms(candidate: Geometry, others: list[Geometry], min_dist: float) -> bool:
    if not others:
        return True
    results = find_polygon_distances_bipartite([candidate], others, aura=0.5)
    for r in results:
        if r.intersect:
            return False
        if math.sqrt(r.distance_sq) < min_dist - 1e-9:
            return False
    return True


def obstacle_parts(
    base_shape: BaseGeometry,
    *,
    max_parts: int | None = _MAX_OBSTACLE_PARTS,
) -> list[Polygon]:
    """Split packed layout into individual polygons for per-neighbor slides."""
    if base_shape is None or base_shape.is_empty:
        return []
    if isinstance(base_shape, MultiPolygon):
        parts = [
            g for g in base_shape.geoms
            if isinstance(g, Polygon) and not g.is_empty
        ]
    elif isinstance(base_shape, Polygon):
        parts = [base_shape]
    else:
        parts = []
    if max_parts is None or max_parts <= 0:
        return parts
    return parts[:max_parts]


def _boundary_alignment_angles(poly: Polygon) -> list[float]:
    out: list[float] = []
    coords = list(poly.exterior.coords)
    for i in range(len(coords) - 1):
        dx = coords[i + 1][0] - coords[i][0]
        dy = coords[i + 1][1] - coords[i][1]
        if abs(dx) + abs(dy) < 1e-9:
            continue
        edge = math.atan2(dy, dx)
        out.append(edge)
        out.append(edge + math.pi / 2)
        out.append(edge - math.pi / 2)
    return out


def _angle_delta(a: float, b: float) -> float:
    """Smallest absolute angle difference on the circle."""
    d = (float(a) - float(b) + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d)


def angle_near_any(
    theta: float,
    allowed: Sequence[float],
    *,
    tol: float = 0.05,
) -> bool:
    """True when ``theta`` is within ``tol`` rad of any allowed angle."""
    th = float(theta)
    for a in allowed:
        if _angle_delta(th, float(a)) <= float(tol):
            return True
    return False


def count_edge_parallel_transforms(
    transforms: Sequence,
    selected: Sequence[int],
    sheet: Polygon | None,
    *,
    tol: float = 0.05,
) -> int:
    """Count selected poses whose θ aligns with sheet edge angles (N0/N2 telem)."""
    if sheet is None or not isinstance(sheet, Polygon) or sheet.is_empty:
        return 0
    if not selected or not transforms:
        return 0
    allowed = _boundary_alignment_angles(sheet)
    if not allowed:
        return 0
    n = 0
    n_tf = len(transforms)
    for idx in selected:
        i = int(idx)
        if i < 0 or i >= n_tf:
            continue
        t = transforms[i]
        if t is None:
            continue
        th = float(t[2]) if len(t) > 2 else 0.0
        if angle_near_any(th, allowed, tol=tol):
            n += 1
    return int(n)


def resolve_group_allowed_angles(
    sheet: Polygon | None,
    parts: Sequence,
    existing: Sequence[tuple[float, ...] | None] | None = None,
    *,
    max_angles: int = 12,
    obstacles: Sequence[BaseGeometry] | None = None,
) -> tuple[tuple[float, ...] | None, ...]:
    """Fill ``group_allowed_angles`` when grain is empty (N2 / A').

    Existing non-empty grain is kept. Empty grain: HEAD absolute
    ``_boundary_alignment_angles`` (raw, no wrap) so checkpoint incumbents
    keep ±π/2 companions under ``project_angles_to_allowed``. Letter B
    hyp-flush lives on ``placement_angle_grid`` — duals showed injecting it
    into this override collapses late Δ.
    """
    del obstacles  # packed reserved; flush not injected into override
    n = len(parts) if parts is not None else 0
    if n <= 0:
        return ()
    prev = list(existing or ())
    while len(prev) < n:
        prev.append(None)
    has_grain = any(a is not None and len(a) > 0 for a in prev[:n])
    if has_grain:
        return tuple(prev[i] if i < len(prev) else None for i in range(n))

    sheet_angles: list[float] = []
    if sheet is not None and isinstance(sheet, Polygon) and not sheet.is_empty:
        sheet_angles = _boundary_alignment_angles(sheet)

    out: list[tuple[float, ...] | None] = []
    cap = max(int(max_angles), 1)
    for i in range(n):
        part = parts[i]
        poly = part[0] if isinstance(part, tuple) else part
        merged: list[float] = []
        seen_raw: set[float] = set()
        extras: list[float] = list(sheet_angles)
        if isinstance(poly, Polygon) and not poly.is_empty:
            extras.extend(_boundary_alignment_angles(poly))
        for ang in extras:
            key = round(float(ang), 3)
            if key in seen_raw:
                continue
            seen_raw.add(key)
            merged.append(float(ang))
            if len(merged) >= cap:
                break
        # Hyp-flush stays on placement_angle_grid (Letter B); see docstring.
        out.append(tuple(merged) if merged else None)
    return tuple(out)


def part_obstacle_alignment_angles(
    shape_to_place: Polygon,
    obstacles: Sequence[BaseGeometry],
    *,
    ref_xy: tuple[float, float] | None = None,
    max_angles: int = 24,
) -> list[float]:
    """θ that flush a moving-part edge to an obstacle edge (Letter B).

    ``θ = obstacle_edge − part_edge`` and ``+ π`` so a triangle hypotenuse can
    sit on an axis-aligned neighbor. Obstacles nearer ``ref_xy`` are preferred;
    existing cap still applied by the caller via ``placement_angle_grid``.
    """
    if (
        shape_to_place is None
        or getattr(shape_to_place, "is_empty", True)
        or not isinstance(shape_to_place, Polygon)
    ):
        return []
    part_edges = _boundary_alignment_angles(shape_to_place)
    # Only true edge headings (skip ±π/2 companions) for relative flush.
    part_heads: list[float] = []
    seen_p: set[float] = set()
    coords = list(shape_to_place.exterior.coords)
    for i in range(len(coords) - 1):
        dx = coords[i + 1][0] - coords[i][0]
        dy = coords[i + 1][1] - coords[i][1]
        if abs(dx) + abs(dy) < 1e-9:
            continue
        h = float(math.atan2(dy, dx))
        key = round(h, 3)
        if key in seen_p:
            continue
        seen_p.add(key)
        part_heads.append(h)
    if not part_heads:
        part_heads = list(part_edges[: max(len(part_edges), 1)])

    scored: list[tuple[float, BaseGeometry]] = []
    rx, ry = (None, None) if ref_xy is None else (float(ref_xy[0]), float(ref_xy[1]))
    for obs in obstacles:
        if obs is None or getattr(obs, "is_empty", True):
            continue
        if not isinstance(obs, Polygon):
            continue
        if rx is None:
            dist = 0.0
        else:
            c = obs.centroid
            dist = float(math.hypot(float(c.x) - rx, float(c.y) - ry))
        scored.append((dist, obs))
    scored.sort(key=lambda t: t[0])

    out: list[float] = []
    seen: set[float] = set()
    for _dist, obs in scored:
        obs_heads: list[float] = []
        ocoords = list(obs.exterior.coords)
        for i in range(len(ocoords) - 1):
            dx = ocoords[i + 1][0] - ocoords[i][0]
            dy = ocoords[i + 1][1] - ocoords[i][1]
            if abs(dx) + abs(dy) < 1e-9:
                continue
            obs_heads.append(float(math.atan2(dy, dx)))
        for o_edge in obs_heads:
            for p_edge in part_heads:
                for flip in (0.0, math.pi):
                    ang = float(o_edge - p_edge + flip)
                    # Wrap to (-π, π] then to [0, 2π).
                    ang = (ang + math.pi) % (2.0 * math.pi) - math.pi
                    if ang < 0.0:
                        ang += 2.0 * math.pi
                    key = round(ang, 3)
                    if key in seen:
                        continue
                    seen.add(key)
                    out.append(ang)
                    if len(out) >= max(int(max_angles), 1):
                        return out
    return out


def placement_angle_grid(
    sheet: Polygon,
    base_shape: BaseGeometry | None,
    num_angles: int,
    shape_to_place: Polygon | None = None,
) -> np.ndarray:
    """Uniform grid plus board/obstacle/part×obstacle edge-alignment angles."""
    grid = list(np.linspace(0, 2 * np.pi, num_angles, endpoint=False))
    extra: list[float] = []
    if isinstance(sheet, Polygon):
        extra.extend(_boundary_alignment_angles(sheet))
    obs_list: list[BaseGeometry] = []
    if base_shape is not None and not base_shape.is_empty:
        obs_list = list(obstacle_parts(base_shape))
        # Nearer obstacles first so the cap keeps contact-relevant edges.
        if isinstance(sheet, Polygon) and not sheet.is_empty:
            sc = sheet.centroid
            obs_list.sort(
                key=lambda p: float(
                    math.hypot(
                        float(p.centroid.x) - float(sc.x),
                        float(p.centroid.y) - float(sc.y),
                    )
                )
            )
    # Relative flush before absolute obstacle headings so the cap keeps B angles.
    if shape_to_place is not None and isinstance(sheet, Polygon):
        ref = (float(sheet.centroid.x), float(sheet.centroid.y))
        flush_obs: list[BaseGeometry] = [sheet]
        flush_obs.extend(obs_list)
        extra.extend(
            part_obstacle_alignment_angles(
                shape_to_place,
                flush_obs,
                ref_xy=ref,
                max_angles=max(int(num_angles) * 3, 12),
            )
        )
    for part in obs_list:
        extra.extend(_boundary_alignment_angles(part))
    merged: list[float] = []
    seen: set[float] = set()
    for angle in grid + extra:
        key = round(angle, 3)
        if key in seen:
            continue
        seen.add(key)
        merged.append(float(angle))
    cap = min(len(merged), max(num_angles, num_angles * 3))
    return np.asarray(merged[:cap], dtype=np.float64)


def resolve_placement_angles(
    angles: np.ndarray | None,
    num_angles: int,
) -> np.ndarray:
    if angles is not None and len(angles) > 0:
        return np.asarray(angles, dtype=np.float64)
    return np.linspace(0, 2 * np.pi, num_angles, endpoint=False)


def cluster_seed_coords(
    candidates: list[tuple[float, float, float]],
    *,
    dist_tol: float = 1.0,
    angle_tol: float = 0.15,
) -> list[tuple[float, float, float]]:
    """Greedy spatial dedupe before cast-refine."""
    if len(candidates) <= 1:
        return list(candidates)
    kept: list[tuple[float, float, float]] = []
    for coords in candidates:
        if any(
            math.hypot(coords[0] - k[0], coords[1] - k[1]) < dist_tol
            and abs(coords[2] - k[2]) < angle_tol
            for k in kept
        ):
            continue
        kept.append(coords)
    return kept


def _rotated_max_dim(rotated: Polygon) -> float:
    bounds = rotated.bounds
    return max(bounds[2] - bounds[0], bounds[3] - bounds[1]) / 2


def _expanded_aabb(geom: BaseGeometry, radius: float) -> Polygon:
    minx, miny, maxx, maxy = geom.bounds
    return box(minx - radius, miny - radius, maxx + radius, maxy + radius)


def placement_safe_zone_bbox(
    region: BaseGeometry,
    base_shape: BaseGeometry,
    rotated: Polygon,
    min_dist: float,
) -> BaseGeometry:
    """Cheap AABB erosion: shrink region bounds, subtract expanded obstacle AABBs."""
    total_buf = _rotated_max_dim(rotated) + min_dist
    minx, miny, maxx, maxy = region.bounds
    if (maxx - minx) <= 2.0 * total_buf or (maxy - miny) <= 2.0 * total_buf:
        return Polygon()
    zone: BaseGeometry = box(
        minx + total_buf, miny + total_buf, maxx - total_buf, maxy - total_buf,
    )
    if base_shape is None or base_shape.is_empty:
        return zone
    parts = obstacle_parts(base_shape, max_parts=None)
    if not parts:
        return zone.difference(_expanded_aabb(base_shape, total_buf))
    for part in parts:
        zone = zone.difference(_expanded_aabb(part, total_buf))
        if zone.is_empty:
            return zone
    return zone


def _placement_safe_zone_minkowski(
    region: BaseGeometry,
    base_shape: BaseGeometry,
    rotated: Polygon,
    min_dist: float,
) -> BaseGeometry:
    """Eroded search region minus per-part Minkowski buffers (same radius as NFP)."""
    total_buf = _rotated_max_dim(rotated) + min_dist
    safe_zone = region.buffer(-total_buf)
    if safe_zone.is_empty:
        return safe_zone
    if base_shape is not None and not base_shape.is_empty:
        parts = obstacle_parts(base_shape, max_parts=None)
        if parts:
            obstacle_union = unary_union([p.buffer(total_buf) for p in parts])
            safe_zone = safe_zone.difference(obstacle_union)
        else:
            safe_zone = safe_zone.difference(base_shape.buffer(total_buf))
    return safe_zone


def placement_safe_zone(
    region: BaseGeometry,
    base_shape: BaseGeometry,
    rotated: Polygon,
    min_dist: float,
) -> BaseGeometry:
    """Search domain for placement seeds: bbox A/B first, Minkowski fallback."""
    bbox_zone = placement_safe_zone_bbox(region, base_shape, rotated, min_dist)
    min_area = max(
        _SAFE_ZONE_BBOX_AREA_FLOOR,
        float(rotated.area) * _SAFE_ZONE_BBOX_AREA_FRAC,
    )
    if not bbox_zone.is_empty and float(bbox_zone.area) >= min_area:
        return bbox_zone
    return _placement_safe_zone_minkowski(region, base_shape, rotated, min_dist)
