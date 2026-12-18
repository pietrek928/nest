"""Void-aware selection scoring, pin repair, and propose-funnel telemetry.

Extracted from ``build_graph`` so the demo loop and ``nesting_evaluator`` share
one implementation. Graph objects are duck-typed (``collisions`` / ``group_id``)
so this module stays free of ``graph`` imports.
"""

import time
from typing import Mapping, Sequence

import numpy as np
from shapely import Point
from shapely.geometry.base import BaseGeometry

from nest_graph.placement.outline import (
    outline_kiss_tolerance,
    outline_ring_geom,
    outline_standoff_distance,
)
from nest_graph.geometry import (
    Geometry,
    PlacementRankConfig,
    PlacementRankMode,
    batch_score_placed_contact_hybrid,
)
from nest_graph.utils import transform_row_key
from nest_graph.free_kind_util import is_large_void
from nest_graph.graph import PlaceZone
from nest_graph.place_zone_util import is_void_seek, place_zone_from_any
from nest_graph.propose.motif_keys import (
    boost_score_indices,
    cohort_keys_from_cohorts,
    count_proposer_on_selection,
    proposer_survivors_on_graph,
    resolve_motif_keys,
    VOID_EMIT_PROPOSERS,
)


def pose_key_to_index(
    group_id: Sequence[int],
    transform: Sequence,
) -> dict[tuple[int, tuple[float, float, float]], int]:
    """Last-wins (gid, round-4 key) → vertex index."""
    out: dict[tuple[int, tuple[float, float, float]], int] = {}
    for i, (gid, tr) in enumerate(zip(group_id, transform, strict=False)):
        out[(int(gid), transform_row_key(tr))] = int(i)
    return out


def pose_key_to_verts(
    group_id: Sequence[int],
    transform: Sequence,
) -> dict[tuple[int, tuple[float, float, float]], list[int]]:
    """(gid, round-4 key) → all matching vertex indices."""
    out: dict[tuple[int, tuple[float, float, float]], list[int]] = {}
    for i, (gid, tr) in enumerate(zip(group_id, transform, strict=False)):
        out.setdefault((int(gid), transform_row_key(tr)), []).append(int(i))
    return out


def _sel_area(
    idxs: Sequence[int],
    group_id: Sequence[int] | None,
    part_areas: Sequence[float] | None,
    *,
    empty_as_count: bool = False,
) -> float:
    if not group_id or not part_areas:
        return float(len(idxs)) if empty_as_count else 0.0
    total = 0.0
    n_areas = len(part_areas)
    n_gid = len(group_id)
    for i in idxs:
        gi = int(group_id[int(i)]) if 0 <= int(i) < n_gid else -1
        if 0 <= gi < n_areas:
            total += float(part_areas[gi])
    return total


def void_attractor_radius(
    min_dist: float,
    sheet_diag: float,
    place_rule_radius: float,
) -> float:
    """Sheet-aware PointPlaceRule radius (legacy local r is too sharp for large voids)."""
    return max(float(place_rule_radius), float(min_dist) * 4.0, 0.25 * float(sheet_diag))


def void_pole_near_radius(sheet_diag: float, ratio: float = 0.25) -> float:
    """Shared radius for densify pole_near accept and void_leak props_pole telem.

    Densify measures placed *centroid* distance; props_pole measures transform
    *(x, y)* — same radius, different measure.
    """
    if float(sheet_diag) <= 1e-12 or float(ratio) <= 0.0:
        return 0.0
    return float(ratio) * float(sheet_diag)


_CLEARANCE_EPS = 1e-9


class FreeCentroidPredicate:
    """One SoT for part-centroid and anchor point membership in free void."""

    __slots__ = (
        "_free_poly", "_margin", "_boundary", "_free_geom", "_geoms",
        "_buffer_collapsed", "_covers_memo",
    )

    def __init__(
        self,
        free_poly: BaseGeometry | None,
        interior_margin: float = 0.0,
        *,
        free_geom: Geometry | None = None,
        geoms: Sequence[Geometry] | None = None,
        buffer_collapsed: bool | None = None,
    ) -> None:
        self._free_poly = free_poly
        self._margin = float(interior_margin)
        self._boundary: BaseGeometry | None = None
        self._free_geom = free_geom
        self._geoms = geoms
        self._covers_memo: dict[int, bool] = {}
        if buffer_collapsed is not None:
            self._buffer_collapsed = bool(buffer_collapsed)
        else:
            self._buffer_collapsed = _free_buffer_collapsed(
                free_poly, self._margin,
            )

    @classmethod
    def from_shapely(
        cls,
        free_poly: BaseGeometry | None,
        interior_margin: float = 0.0,
        *,
        geoms: Sequence[Geometry] | None = None,
    ) -> "FreeCentroidPredicate":
        free_geom = None
        margin = float(interior_margin)
        collapsed = _free_buffer_collapsed(free_poly, margin)
        if free_poly is not None and not getattr(free_poly, "is_empty", True):
            try:
                free_geom = Geometry.from_shapely(free_poly)
            except Exception:
                free_geom = None
        return cls(
            free_poly,
            interior_margin,
            free_geom=free_geom,
            geoms=geoms,
            buffer_collapsed=collapsed,
        )

    def _effective_margin(self) -> float:
        if self._margin <= 1e-12 or self._buffer_collapsed:
            return 0.0
        return self._margin

    def _boundary_geom(self) -> BaseGeometry | None:
        if self._boundary is None and self._free_poly is not None:
            try:
                self._boundary = self._free_poly.boundary
            except Exception:
                self._boundary = None
        return self._boundary

    def _covers_point(self, x: float, y: float) -> bool:
        free_poly = self._free_poly
        if free_poly is None or getattr(free_poly, "is_empty", True):
            return False
        margin = self._effective_margin()
        if self._free_geom is not None:
            if not self._free_geom.contains_point(x, y):
                return False
            if margin <= 1e-12:
                return True
            clearance = float(self._free_geom.boundary_clearance(x, y))
            return clearance >= margin - _CLEARANCE_EPS
        p = Point(float(x), float(y))
        if not free_poly.covers(p):
            return False
        if margin <= 1e-12:
            return True
        boundary = self._boundary_geom()
        if boundary is None or getattr(boundary, "is_empty", True):
            return False
        return float(p.distance(boundary)) >= margin - _CLEARANCE_EPS

    def covers_part(self, poly, *, index: int | None = None) -> bool:
        # Native Geometry path first (skip Shapely is_empty on hot colonize walks).
        if (
            self._geoms is not None
            and index is not None
            and 0 <= int(index) < len(self._geoms)
        ):
            ik = int(index)
            hit = self._covers_memo.get(ik)
            if hit is not None:
                return hit
            g = self._geoms[ik]
            if g is None:
                ok = False
            else:
                cx, cy = g.centroid()
                ok = self._covers_point(float(cx), float(cy))
            self._covers_memo[ik] = ok
            return ok
        if poly is None or getattr(poly, "is_empty", True):
            return False
        if isinstance(poly, Geometry):
            cx, cy = poly.centroid()
            return self._covers_point(float(cx), float(cy))
        c = poly.centroid
        return self._covers_point(float(c.x), float(c.y))

    def covers_anchor(self, x: float, y: float) -> bool:
        return self._covers_point(float(x), float(y))

    def __call__(self, poly, *, index: int | None = None) -> bool:
        return self.covers_part(poly, index=index)

    def with_margin(self, interior_margin: float) -> "FreeCentroidPredicate":
        collapsed = _free_buffer_collapsed(self._free_poly, float(interior_margin))
        return FreeCentroidPredicate(
            self._free_poly,
            interior_margin,
            free_geom=self._free_geom,
            geoms=self._geoms,
            buffer_collapsed=collapsed,
        )


def _free_buffer_collapsed(
    free_poly: BaseGeometry | None,
    margin: float,
) -> bool:
    """Legacy: when ``buffer(-margin)`` vanishes, old code used full free (margin=0)."""
    if (
        free_poly is None
        or getattr(free_poly, "is_empty", True)
        or float(margin) <= 1e-12
    ):
        return False
    try:
        core = free_poly.buffer(-float(margin))
        return core is None or getattr(core, "is_empty", True)
    except Exception:
        return True


def _void_pole_proximity_factor(
    poly: BaseGeometry,
    pole: Point | None,
    *,
    diag: float,
) -> float:
    """Q118 / E1: inverse-square decay toward void pole (shared with island boost)."""
    if pole is None or getattr(pole, "is_empty", True) or diag <= 1e-12:
        return 1.0
    try:
        c = poly.centroid
        dist = float(Point(float(c.x), float(c.y)).distance(pole))
    except Exception:
        return 1.0
    norm = max(dist / float(diag), 0.0)
    return 1.0 / (1.0 + norm * norm)


def apply_void_centroid_score_term(
    polys: Sequence,
    scores: list[float],
    *,
    free_info,
    free_poly: BaseGeometry | None,
    void_term: float,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    """Add free-centroid void term to nest/refine scores (L1; one SoT).

    Returns number of nodes that received the term.
    E1 parked: pole proximity multiply erased by score/(1+deg) on void cliques.
    """
    if (
        void_term <= 0.0
        or free_info is None
        or not is_large_void(free_info)
        or free_poly is None
        or getattr(free_poly, "is_empty", True)
    ):
        return 0
    pred = predicate or FreeCentroidPredicate(free_poly, 0.0)
    hits = 0
    for i, poly in enumerate(polys):
        if i >= len(scores):
            break
        try:
            if pred.covers_part(poly, index=int(i)):
                scores[i] = float(scores[i]) + float(void_term)
                hits += 1
        except Exception:
            continue
    return hits


def boost_free_centroid_scores(
    polys: Sequence,
    scores: list[float],
    free_poly: BaseGeometry | None,
    weight: float,
    *,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    """Extra in-free score boost for graph_to_nest hollow compose retry."""
    if weight <= 0.0 or free_poly is None or getattr(free_poly, "is_empty", True):
        return 0
    pred = predicate or FreeCentroidPredicate(free_poly, 0.0)
    hits = 0
    for i, poly in enumerate(polys):
        if i >= len(scores):
            break
        try:
            if pred.covers_part(poly, index=int(i)):
                scores[i] = float(scores[i]) + float(weight)
                hits += 1
        except Exception:
            continue
    return hits


def boost_border_scores(
    polys: list,
    scores: list[float],
    outline: BaseGeometry,
    min_dist: float,
    *,
    weight: float = 8.0,
) -> None:
    """Favor graph nodes flush to the nest outline when scoring nest/DFS."""
    scale = outline_kiss_tolerance(min_dist)
    for i, sc in enumerate(scores):
        err = abs(outline_standoff_distance(polys[i], outline) - min_dist)
        scores[i] = sc + weight * max(0.0, 1.0 - err / scale)


def boost_void_island_scores(
    polys: list,
    scores: list[float],
    free_poly: BaseGeometry | None,
    *,
    weight: float,
    pole: Point | None = None,
    pole_radius: float = 0.0,
    sheet_diag: float = 0.0,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    """EMS-style distance-to-pole boost for Python DFS/finalize scores.

    ``weight`` scales ``max(0, 1 - dist/pole_norm)`` for nodes in the free
    poly (or within ``pole_radius`` of the pole). Flat legacy boost when
    ``sheet_diag <= 0`` and pole is unset beyond the in_free check.
    """
    if weight <= 0.0 or not scores:
        return 0
    pred = predicate
    if pred is None and free_poly is not None and not free_poly.is_empty:
        pred = FreeCentroidPredicate(free_poly, 0.0)
    diag = float(sheet_diag)
    if diag <= 1e-12 and free_poly is not None and not free_poly.is_empty:
        minx, miny, maxx, maxy = free_poly.bounds
        diag = float(np.hypot(maxx - minx, maxy - miny))
    if diag <= 1e-12 and pole is not None and pole_radius > 0.0:
        diag = float(pole_radius) * 4.0
    if diag <= 1e-12:
        diag = 1.0

    n = 0
    for i, sc in enumerate(scores):
        if i >= len(polys):
            break
        poly = polys[i]
        if poly is None or poly.is_empty:
            continue
        c = poly.centroid
        in_free = pred is not None and pred.covers_part(poly)
        near_pole = (
            pole is not None
            and pole_radius > 0.0
            and float(c.distance(pole)) <= float(pole_radius)
        )
        if not (in_free or near_pole):
            continue
        factor = _void_pole_proximity_factor(
            poly, pole if pole is not None else None, diag=diag
        )
        scores[i] = float(sc) + float(weight) * factor
        n += 1
    return n


def boost_keyed_proposal_scores(
    group_id: Sequence[int],
    transforms: Sequence,
    scores: list[float],
    keys_by_group: dict[int, set[tuple[float, float, float]]] | None,
    *,
    weight: float,
    key_to_verts: Mapping[
        tuple[int, tuple[float, float, float]], Sequence[int]
    ] | None = None,
) -> int:
    """Add ``weight`` to scores whose (group, transform key) is in ``keys_by_group``."""
    if weight <= 0.0 or not scores or not keys_by_group:
        return 0
    n = 0
    if key_to_verts is not None:
        for gid, keys in keys_by_group.items():
            if not keys:
                continue
            gi = int(gid)
            for key in keys:
                for i in key_to_verts.get((gi, key), ()):
                    ix = int(i)
                    if 0 <= ix < len(scores):
                        scores[ix] = float(scores[ix]) + float(weight)
                        n += 1
        return n
    for i, sc in enumerate(scores):
        if i >= len(group_id) or i >= len(transforms):
            break
        gid = int(group_id[i])
        keys = keys_by_group.get(gid)
        if not keys:
            continue
        key = transform_row_key(np.asarray(transforms[i], dtype=np.float64))
        if key not in keys:
            continue
        scores[i] = float(sc) + float(weight)
        n += 1
    return n


def boost_small_part_scores(
    group_id: Sequence[int],
    scores: list[float],
    part_areas: Sequence[float],
    *,
    weight: float,
) -> int:
    """Boost smaller catalog groups: weight * (1 - area/max_area) on large_void."""
    if weight <= 0.0 or not scores or not part_areas:
        return 0
    areas = [float(a) for a in part_areas]
    max_a = max(areas) if areas else 0.0
    if max_a <= 1e-12:
        return 0
    n = 0
    for i, sc in enumerate(scores):
        if i >= len(group_id):
            break
        gid = int(group_id[i])
        if gid < 0 or gid >= len(areas):
            continue
        factor = max(0.0, 1.0 - areas[gid] / max_a)
        if factor <= 0.0:
            continue
        scores[i] = float(sc) + float(weight) * factor
        n += 1
    return n


def boost_large_part_scores(
    group_id: Sequence[int],
    scores: list[float],
    part_areas: Sequence[float],
    *,
    weight: float,
) -> int:
    """Prefer larger catalog groups into open basins (scrap density)."""
    if weight <= 0.0 or not scores or not part_areas:
        return 0
    areas = [float(a) for a in part_areas]
    max_a = max(areas) if areas else 0.0
    if max_a <= 1e-12:
        return 0
    n = 0
    for i, sc in enumerate(scores):
        if i >= len(group_id):
            break
        gid = int(group_id[i])
        if gid < 0 or gid >= len(areas):
            continue
        factor = max(0.0, areas[gid] / max_a)
        if factor <= 0.0:
            continue
        scores[i] = float(sc) + float(weight) * factor
        n += 1
    return n


def boost_selection_geom_quality(
    candidate_geoms: list[Geometry],
    scores: list[float],
    *,
    board_ring: Geometry,
    packed: list[Geometry],
    min_dist: float,
    part_areas: Sequence[float],
    group_id: Sequence[int],
    sheet_area: float,
    propose_cfg,
    stats_out: dict | None = None,
) -> int:
    """Add non-negative C++ contact_hybrid quality into nest/DFS scores."""
    w = float(getattr(propose_cfg, "selection_geom_weight", 0.0) or 0.0)
    if w <= 0.0 or not scores or not candidate_geoms:
        if stats_out is not None:
            stats_out["geom_ms"] = 0.0
            stats_out["geom_share"] = 0.0
            stats_out["geom_hits"] = 0
        return 0
    t0 = time.perf_counter()
    band = float(getattr(propose_cfg, "edge_free_band_min_dist_mult", 3.5)) * float(min_dist)
    cfg = PlacementRankConfig()
    cfg.min_dist = float(min_dist)
    cfg.clearance_weight = float(propose_cfg.contact_clearance_hybrid_weight)
    cfg.tightness_weight = float(propose_cfg.contact_tightness_hybrid_weight)
    cfg.edge_free_weight = float(propose_cfg.edge_free_weight)
    cfg.edge_free_band_mult = float(getattr(propose_cfg, "edge_free_band_min_dist_mult", 3.5))
    cfg.kiss_tol = float(outline_kiss_tolerance(min_dist))
    cfg.tight_scale = max(band, 1e-6)
    cfg.sheet_area = max(float(sheet_area), 1e-12)
    cfg.mode = PlacementRankMode.contact_hybrid
    # Batch API uses one part_area for edge_free area_frac; mean is fine for MIS ordering.
    areas = [float(a) for a in part_areas] if part_areas else [1.0]
    cfg.part_area = float(np.mean(areas)) if areas else 1.0
    _ = group_id  # reserved for per-group area_frac if a follow-up batches by group

    results = batch_score_placed_contact_hybrid(
        candidate_geoms,
        board_ring,
        list(packed),
        None,
        cfg,
    )
    geom_added = 0.0
    n = 0
    for i, res in enumerate(results):
        if i >= len(scores):
            break
        q = max(0.0, float(res.quality))
        delta = w * q
        scores[i] = float(scores[i]) + delta
        geom_added += delta
        n += 1
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    total = sum(abs(float(s)) for s in scores) + 1e-12
    if stats_out is not None:
        stats_out["geom_ms"] = float(elapsed_ms)
        stats_out["geom_share"] = float(geom_added / total)
        stats_out["geom_hits"] = int(n)
    return n


_UNTAGGED_KIND = 255
_RIM_KIND = 0
_VOID_KIND = 1
_SHEET_KIND = 2
_MOTIF_KIND = 3


def boost_scores_by_pose_kind(
    dg,
    scores: list[float],
    *,
    pocket_w: float,
    mcts_zone: str,
    free_info,
) -> int:
    """G1b (Q175): Kind CSR overlay — one predicate with bind_epoch pose_kind[].

    L1: trust pose_kind[] (no hard Void/Rim AND with zone). Soft ×0.75 off-zone so
    Motif→void_seek still boosts honest Rim/Void without full zone hijack (full
    off-zone weight failed early dual vs H3).
    """
    if dg is None or pocket_w <= 0.0:
        return 0
    try:
        kinds = list(dg.pose_kind())
    except Exception:
        return 0
    if len(kinds) != len(scores):
        return 0
    large_void = (
        free_info is not None
        and is_large_void(free_info)
    )
    pz = place_zone_from_any(mcts_zone)
    void_zone = pz == PlaceZone.VoidSeek or large_void
    rim_zone = pz in (PlaceZone.ClusterEdge, PlaceZone.EmptyBorder)
    hits = 0
    for i, raw in enumerate(kinds):
        k = int(raw)
        if k == _UNTAGGED_KIND:
            continue
        if k == _VOID_KIND:
            scores[i] += float(pocket_w) if void_zone else float(pocket_w) * 0.75
            hits += 1
        elif k == _RIM_KIND:
            scores[i] += float(pocket_w) if rim_zone else float(pocket_w) * 0.75
            hits += 1
        elif k == _SHEET_KIND:
            scores[i] += float(pocket_w) * 0.5
            hits += 1
    return hits


def apply_void_selection_boosts(
    *,
    polys: list,
    group_id: Sequence[int],
    transform: Sequence,
    scores: list[float],
    free_info,
    free_poly,
    part_areas: Sequence[float],
    propose_stats: dict | None,
    cfg,
    sheet_diag: float,
    void_r: float,
    candidate_geoms: list[Geometry] | None = None,
    packed_geoms: list[Geometry] | None = None,
    outline: BaseGeometry | None = None,
    min_dist: float = 0.0,
    sheet_area: float = 0.0,
    geom_stats_out: dict | None = None,
    dg=None,
    free_predicate: FreeCentroidPredicate | None = None,
    key_to_verts: Mapping[
        tuple[int, tuple[float, float, float]], Sequence[int]
    ] | None = None,
) -> dict[str, int]:
    """Apply void-island, pocket-key, small-part, and selection-geom score boosts."""
    hits = {
        "void_island": 0,
        "pocket_keys": 0,
        "motif_keys": 0,
        "kind_keys": 0,
        "small_part": 0,
        "large_part": 0,
        "selection_geom": 0,
        "pose_kind": 0,
    }
    pole_w = float(cfg.propose.void_island_score_boost)
    pocket_w = float(getattr(cfg.propose, "pocket_score_boost", 0.0) or 0.0)
    motif_w = float(getattr(cfg.propose, "motif_score_boost", 0.0) or 0.0)
    small_w = float(getattr(cfg.propose, "small_part_void_score_boost", 0.0) or 0.0)
    geom_w = float(getattr(cfg.propose, "selection_geom_weight", 0.0) or 0.0)
    # Soft nest scale on large_void (decision + evaluator share this SoT).
    mcts_zone = (propose_stats or {}).get("mcts_zone")
    if free_info is not None and is_large_void(free_info) and pole_w > 0.0:
        scale = 1.5 if is_void_seek(mcts_zone) else 1.25
        pole_w = float(pole_w) * scale
        if propose_stats is not None:
            propose_stats["void_island_soft_scale"] = float(scale)
            # Letter B parked: pole ×(1−p) dumped late Δ below open (research loop).
            propose_stats["void_pole_conflict_scale"] = 1.0
            fit_bit = 1.0 if bool(getattr(free_info, "fits_part", True)) else 0.0
            need_r = float(getattr(free_info, "fit_need_r", 0.0) or 0.0)
            in_r = float(getattr(free_info, "fit_in_r", 0.0) or 0.0)
            if need_r > 1e-12:
                propose_stats["void_fit_ratio"] = max(0.0, min(1.0, in_r / need_r))
            else:
                propose_stats["void_fit_ratio"] = float(fit_bit)
    # Dh1: when Motif joins exist but nest materialization is weak, nudge motif weight
    # (island boost already applied below — scale motif only here).
    if propose_stats is not None and free_info is not None and is_large_void(free_info):
        hollow_graph = int(propose_stats.get("graph_to_nest_hollow", 0) or 0) > 0
        mat_motif = int(propose_stats.get("materialized_motif", 0) or 0)
        join_n = int(propose_stats.get("motif_join_n", 0) or 0)
        if hollow_graph or (join_n > 0 and mat_motif <= 0):
            motif_w = float(motif_w) * 1.15
            propose_stats["hollow_motif_boost_scale"] = 1.15
    if is_large_void(free_info) and pole_w > 0.0:
        hits["void_island"] = boost_void_island_scores(
            polys,
            scores,
            free_poly,
            weight=pole_w,
            pole=free_info.target_pt,
            pole_radius=void_r,
            sheet_diag=sheet_diag,
            predicate=free_predicate,
        )
    if pocket_w > 0.0 and propose_stats is not None:
        keys = propose_stats.get("pocket_keys") or {}
        hits["pocket_keys"] = boost_keyed_proposal_scores(
            group_id,
            transform,
            scores,
            keys,
            weight=pocket_w,
            key_to_verts=key_to_verts,
        )
        pose_kind_hits = boost_scores_by_pose_kind(
            dg,
            scores,
            pocket_w=pocket_w,
            mcts_zone=mcts_zone,
            free_info=free_info,
        )
        hits["pose_kind"] = int(pose_kind_hits)
        if pose_kind_hits <= 0:
            kind_keys = propose_stats.get("kind_keys") or {}
            densify = propose_stats.get("densify_stats") or {}
            motif_for_kind = resolve_motif_keys(propose_stats, densify=densify)
            void_kind: dict[int, set[tuple[float, float, float]]] = {}
            for gid, kset in kind_keys.items():
                gi = int(gid)
                void_kind[gi] = set(kset or ()) - set(motif_for_kind.get(gi) or ())
            hits["kind_keys"] = boost_keyed_proposal_scores(
                group_id,
                transform,
                scores,
                void_kind,
                weight=pocket_w,
                key_to_verts=key_to_verts,
            )
    if motif_w > 0.0 and propose_stats is not None:
        densify = propose_stats.get("densify_stats") or {}
        motif_keys = resolve_motif_keys(propose_stats, densify=densify)
        pk = propose_stats.get("proposer_keys") or {}
        dens_pk = densify.get("proposer_keys") or {}
        merged_pk = dict(dens_pk)
        for name, keys in pk.items():
            merged_pk.setdefault(name, set()).update(keys or ())
        for gid, kset in proposer_survivors_on_graph(
            group_id,
            transform,
            merged_pk,
            VOID_EMIT_PROPOSERS,
            key_to_verts=key_to_verts,
        ).items():
            motif_keys.setdefault(int(gid), set()).update(kset)
        if (
            free_info is not None
            and is_large_void(free_info)
            and bool(propose_stats.get("on_plateau", False))
            and int(propose_stats.get("motif_graph_hit_n", 0) or 0) > 0
        ):
            motif_w = float(motif_w) * 1.25
        hits["motif_keys"] = boost_keyed_proposal_scores(
            group_id,
            transform,
            scores,
            motif_keys,
            weight=motif_w,
            key_to_verts=key_to_verts,
        )
        cohort_keys = cohort_keys_from_cohorts(propose_stats.get("motif_cohorts"))
        if cohort_keys and int(propose_stats.get("motif_graph_hit_n", 0) or 0) > 0:
            hits["motif_cohort"] = boost_keyed_proposal_scores(
                group_id,
                transform,
                scores,
                cohort_keys,
                weight=float(motif_w) * 0.35,
                key_to_verts=key_to_verts,
            )
    # Open basin (high void ratio): prefer large parts for scrap density;
    # swiss-cheese / modest voids keep small-part pocket fill.
    void_ratio = float(getattr(free_info, "max_void_ratio", 0.0) or 0.0)
    if (
        free_info is not None
        and is_large_void(free_info)
        and void_ratio >= 8.0
        and small_w > 0.0
    ):
        hits["large_part"] = boost_large_part_scores(
            group_id, scores, part_areas, weight=small_w,
        )
    elif small_w > 0.0:
        hits["small_part"] = boost_small_part_scores(
            group_id, scores, part_areas, weight=small_w,
        )
    if geom_w > 0.0 and candidate_geoms is not None and outline is not None:
        board_ring = outline_ring_geom(outline)
        if board_ring is None and isinstance(outline, Geometry):
            board_ring = outline
        if board_ring is not None:
            hits["selection_geom"] = boost_selection_geom_quality(
                candidate_geoms,
                scores,
                board_ring=board_ring,
                packed=list(packed_geoms or []),
                min_dist=float(min_dist),
                part_areas=part_areas,
                group_id=group_id,
                sheet_area=float(sheet_area) if sheet_area > 0 else float(getattr(outline, "area", 1.0) or 1.0),
                propose_cfg=cfg.propose,
                stats_out=geom_stats_out,
            )
    return hits


def apply_motif_packing_score_steer(
    scores: list[float],
    packing_idxs: Sequence[int],
    *,
    motif_weight: float,
    scale: float = 0.4,
) -> int:
    """Q262 hybrid: packing-clear indices → MIS soft boost (Scene locks stay separate)."""
    return boost_score_indices(
        scores,
        packing_idxs,
        float(motif_weight) * float(scale),
    )


def centroid_in_free(
    poly,
    free_poly: BaseGeometry | None,
    *,
    interior_margin: float = 0.0,
    predicate: FreeCentroidPredicate | None = None,
) -> bool:
    """Centroid in free; optional eroded core via boundary distance (not buffer)."""
    if predicate is not None:
        return predicate.covers_part(poly)
    return FreeCentroidPredicate(
        free_poly, interior_margin,
    ).covers_part(poly)


def xy_in_free(
    x: float,
    y: float,
    free_poly: BaseGeometry | None,
    *,
    predicate: FreeCentroidPredicate | None = None,
) -> bool:
    if predicate is not None:
        return predicate.covers_anchor(x, y)
    return FreeCentroidPredicate(free_poly, 0.0).covers_anchor(x, y)


def count_selected_in_free(
    polys: Sequence,
    selected: Sequence[int],
    free_poly: BaseGeometry | None,
    *,
    interior_margin: float = 0.0,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    pred = predicate or FreeCentroidPredicate(free_poly, interior_margin)
    return sum(
        1
        for i in selected
        if pred.covers_part(polys[i], index=int(i))
    )


def count_graph_in_free(
    polys: list,
    free_poly: BaseGeometry | None,
    *,
    interior_margin: float = 0.0,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    pred = predicate or FreeCentroidPredicate(free_poly, interior_margin)
    return sum(
        1 for i, p in enumerate(polys)
        if pred.covers_part(p, index=int(i))
    )


def graph_indices_in_free(
    polys: list,
    free_poly: BaseGeometry | None,
    *,
    interior_margin: float = 0.0,
    predicate: FreeCentroidPredicate | None = None,
) -> list[int]:
    """Indices of graph polys whose parts sit in the free region."""
    pred = predicate or FreeCentroidPredicate(free_poly, interior_margin)
    return [
        int(i)
        for i, p in enumerate(polys)
        if pred.covers_part(p, index=int(i))
    ]


def greedy_void_capacity(
    graph,
    void_indices: Sequence[int],
    *,
    scores: Sequence[float] | None = None,
) -> int:
    """Greedy MIS size over void-indexed verts (Letter L1 void_cap).

    Reuses ``colonize_pin_clear`` / ``_collision_neighbor_sets`` — one pin SoT.
    """
    idxs = [int(i) for i in void_indices]
    if graph is None or not idxs:
        return 0
    collisions = getattr(graph, "collisions", None)
    if collisions is None:
        return len(idxs)
    if scores is not None and len(scores) > 0:
        idxs.sort(
            key=lambda i: (
                -float(scores[i]) if 0 <= i < len(scores) else 0.0
            ),
        )
    coll_sets = _collision_neighbor_sets(collisions)
    _cur, _cur_set, add, _blk = colonize_pin_clear(idxs, coll_sets, [], set())
    return int(add)


def count_props_in_free(
    proposed_by_group: Sequence[np.ndarray] | None,
    free_poly: BaseGeometry | None,
    *,
    predicate: FreeCentroidPredicate | None = None,
) -> int:
    if not proposed_by_group or free_poly is None or free_poly.is_empty:
        return 0
    pred = predicate or FreeCentroidPredicate(free_poly, 0.0)
    n = 0
    for arr in proposed_by_group:
        if arr is None or len(arr) == 0:
            continue
        for row in np.asarray(arr, dtype=np.float64).reshape(-1, 3):
            if pred.covers_anchor(float(row[0]), float(row[1])):
                n += 1
    return n


def count_props_near_pole(
    proposed_by_group: Sequence[np.ndarray] | None,
    pole: Point | None,
    radius: float,
) -> int:
    """Count proposals whose (x,y) lies within ``radius`` of the void pole."""
    if not proposed_by_group or pole is None or float(radius) <= 0.0:
        return 0
    r = float(radius)
    n = 0
    for arr in proposed_by_group:
        if arr is None or len(arr) == 0:
            continue
        for row in np.asarray(arr, dtype=np.float64).reshape(-1, 3):
            d = float(
                np.hypot(float(row[0]) - float(pole.x), float(row[1]) - float(pole.y))
            )
            if d <= r:
                n += 1
    return n


def proposer_key_owner(
    proposer_keys: dict[str, set[tuple[float, float, float]]] | None,
) -> dict[tuple[float, float, float], str]:
    """Map transform key → first-writer proposer name."""
    owner: dict[tuple[float, float, float], str] = {}
    if not proposer_keys:
        return owner
    for name, keys in proposer_keys.items():
        for key in keys:
            if key not in owner:
                owner[key] = name
    return owner


def count_selected_by_proposer(
    transforms: Sequence,
    selected: Sequence[int],
    proposer_keys: dict[str, set[tuple[float, float, float]]] | None,
) -> dict[str, int]:
    owner = proposer_key_owner(proposer_keys)
    counts: dict[str, int] = {}
    for i in selected:
        if i < 0 or i >= len(transforms):
            continue
        key = transform_row_key(np.asarray(transforms[i], dtype=np.float64))
        name = owner.get(key)
        if name is None:
            continue
        counts[name] = counts.get(name, 0) + 1
    return counts


def format_prop_accept(
    emitted: dict[str, int],
    pool: dict[str, int],
    nest: dict[str, int],
    refine: dict[str, int],
    *,
    limit: int = 8,
) -> str:
    """AGENTS funnel line: ``name:e/p/n/r`` per proposer, emit-count ordered."""
    names = sorted(
        set(emitted) | set(pool) | set(nest) | set(refine),
        key=lambda n: (-int(emitted.get(n, 0)), n),
    )
    parts = []
    for name in names[:limit]:
        parts.append(
            f"{name}:e{int(emitted.get(name, 0))}/p{int(pool.get(name, 0))}/"
            f"n{int(nest.get(name, 0))}/r{int(refine.get(name, 0))}"
        )
    return " ".join(parts)


def _collision_neighbor_sets(collisions) -> list[set[int]]:
    """Precompute neighbor sets once per colonize call (isdisjoint SoT)."""
    out: list[set[int]] = []
    for row in collisions:
        if isinstance(row, set):
            out.append(row)
        else:
            out.append({int(u) for u in row})
    return out


def colonize_pin_clear(
    candidates: Sequence[int],
    collisions,
    cur: list[int],
    cur_set: set[int],
) -> tuple[list[int], set[int], int, int]:
    """Pin collision-clear void candidates onto ``cur`` (one SoT walk).

    ``collisions`` may be raw adjacency lists or precomputed ``set`` rows;
    set rows use ``isdisjoint`` against ``cur_set``.
    """
    add = 0
    blk = 0
    for v in candidates:
        vi = int(v)
        if vi in cur_set:
            continue
        nbrs = collisions[vi]
        if isinstance(nbrs, set):
            blocked = not nbrs.isdisjoint(cur_set)
        else:
            blocked = any(int(u) in cur_set for u in nbrs)
        if blocked:
            blk += 1
            continue
        cur.append(vi)
        cur_set.add(vi)
        add += 1
    return cur, cur_set, add, blk


def colonize_blocker_order(
    candidates: Sequence[int],
    collisions,
    out_set: set[int],
    polys: list,
    free_poly: BaseGeometry | None,
    margin: float,
    *,
    predicate: FreeCentroidPredicate | None = None,
) -> list[int]:
    """Prefer rim plugs; protect free-core residents; fall back to any plug."""
    core_m = float(margin) if float(margin) > 1e-12 else 1e-6
    pred_core = (
        predicate.with_margin(core_m)
        if predicate is not None
        else FreeCentroidPredicate(free_poly, core_m)
    )
    unlocks: dict[int, int] = {}
    for v in list(candidates)[:64]:
        hit = [int(u) for u in collisions[int(v)] if int(u) in out_set]
        if not hit:
            continue
        for ui in hit:
            if pred_core.covers_part(polys[ui], index=int(ui)):
                continue
            unlocks[ui] = int(unlocks.get(ui, 0)) + 1
    if not unlocks:
        # All plugs sit on the free fringe — still drop highest-degree plugs.
        for v in list(candidates)[:64]:
            for u in collisions[int(v)]:
                ui = int(u)
                if ui in out_set:
                    unlocks[ui] = int(unlocks.get(ui, 0)) + 1
    if not unlocks:
        return []
    return sorted(unlocks.keys(), key=lambda ui: -int(unlocks[ui]))


def _colonize_trial_better(
    trial: Sequence[int],
    cur: Sequence[int],
    *,
    base_len: int,
    base_area: float,
    group_id: Sequence[int] | None,
    part_areas: Sequence[float] | None,
    n_drop: int,
    add: int,
) -> bool:
    """Accept unlock when area holds and void pins replace rim plugs."""
    if add <= 0:
        return False
    t_area = _sel_area(trial, group_id, part_areas, empty_as_count=True)
    c_area = _sel_area(cur, group_id, part_areas, empty_as_count=True)
    # Hybrid: allow a small dip when the unlock nets more void pins than plugs.
    area_floor = base_area
    if add > n_drop:
        area_floor = 0.95 * base_area
    if t_area + 1e-12 < area_floor:
        return False
    if t_area > c_area + 1e-12:
        return True
    if t_area + 1e-12 < c_area:
        return False
    if len(trial) > len(cur):
        return True
    if len(trial) < len(cur):
        return False
    return add >= n_drop and len(trial) >= max(base_len, len(cur))


def colonize_void_onto_base(
    graph,
    base: Sequence[int],
    polys: list,
    free_poly: BaseGeometry | None,
    scores: list[float] | None = None,
    *,
    stats_out: dict | None = None,
    interior_margin: float = 0.0,
    max_rim_drop: int = 16,
    group_id: Sequence[int] | None = None,
    part_areas: Sequence[float] | None = None,
    predicate: FreeCentroidPredicate | None = None,
    prefer_core: bool = False,
    prefer_idxs: Sequence[int] | None = None,
) -> list[int]:
    """Pin free-centroid graph nodes onto ``base`` if collision-clear.

    Same collision walk as ``pin_nest_void_independent`` (one SoT). Used after
    incumbent hold so rim density and void pins hybridize.

    V2: ``interior_margin`` prefers true free core. V3: iterative rim-blocker
    unlock — drop ≤``max_rim_drop`` plugs when area-aware retry is non-worse.
    F3: ``prefer_core`` sorts ``pred_core`` hits before free-margin peers (Q375
    accept unchanged).
    F1: ``prefer_idxs`` fronts Scene-cohort members still in the candidate pool
    (before prefer_core / score sort) so post-hold pin can realize sticky locks.
    """
    t0 = time.perf_counter()
    out = list(base)
    out_set = set(int(i) for i in out)
    base_set = set(out_set)
    collisions = getattr(graph, "collisions", None)
    margin = float(interior_margin)
    pred = predicate or FreeCentroidPredicate.from_shapely(free_poly, margin)
    pred_zero = pred.with_margin(0.0) if margin > 1e-12 else pred
    core_m = margin if margin > 1e-12 else 1e-6
    pred_core = pred.with_margin(core_m)
    if collisions is None or free_poly is None or getattr(free_poly, "is_empty", True):
        if stats_out is not None:
            stats_out["colonize_candidates"] = 0
            stats_out["colonize_pinned"] = 0
            stats_out["colonize_pinned_idxs"] = []
            stats_out["colonize_blocked"] = 0
            stats_out["colonize_rim_drop"] = 0
            stats_out["colonize_prefer"] = 0
            stats_out["colonize_cohort_prefer"] = 0
            stats_out["colonize_ms"] = (time.perf_counter() - t0) * 1000.0
        return out
    coll_sets = _collision_neighbor_sets(collisions)
    candidates = [
        i
        for i in range(len(coll_sets))
        if i not in out_set
        and i < len(polys)
        and pred.covers_part(polys[i], index=int(i))
    ]
    # Fallback to full free if eroded core empties candidates.
    if not candidates and margin > 1e-12:
        candidates = [
            i
            for i in range(len(coll_sets))
            if i not in out_set
            and i < len(polys)
            and pred_zero.covers_part(polys[i], index=int(i))
        ]
    pinned = 0
    blocked = 0
    rim_drop = 0
    base_len = len(out)
    base_area = _sel_area(out, group_id, part_areas, empty_as_count=True)
    if stats_out is not None:
        stats_out["colonize_prefer"] = 0
        stats_out["colonize_cohort_prefer"] = 0
    # F1/J: front only prefer∩candidates that pin-clear vs base (idle if add=0).
    # Full prefer_cohort stays at hold / pin_if_in_nest callers — not rewritten here.
    cohort_front: list[int] = []
    if prefer_idxs and candidates:
        pref_set = {int(i) for i in prefer_idxs if int(i) >= 0}
        if pref_set:
            cohort_probe = [i for i in candidates if int(i) in pref_set]
            if cohort_probe:
                base_snap = set(out_set)
                probe = list(out)
                probe_set = set(out_set)
                _, _, add, _ = colonize_pin_clear(
                    cohort_probe, coll_sets, probe, probe_set
                )
                if add > 0:
                    cohort_front = [
                        i
                        for i in cohort_probe
                        if int(i) in probe_set and int(i) not in base_snap
                    ]
                if cohort_front:
                    pref_keep = {int(i) for i in cohort_front}
                    rest = [i for i in candidates if int(i) not in pref_keep]
                    candidates = rest
                    if stats_out is not None:
                        stats_out["colonize_cohort_prefer"] = int(len(cohort_front))
    if prefer_core and candidates:
        core_first = [
            i for i in candidates
            if pred_core.covers_part(polys[i], index=int(i))
        ]
        if core_first:
            core_set = set(int(i) for i in core_first)
            rest = [i for i in candidates if int(i) not in core_set]
            if scores is not None and len(scores) >= len(coll_sets):
                core_first.sort(key=lambda v: float(scores[v]), reverse=True)
                rest.sort(key=lambda v: float(scores[v]), reverse=True)
            candidates = core_first + rest
            if stats_out is not None:
                stats_out["colonize_prefer"] = int(len(core_first))
        elif scores is not None and len(scores) >= len(coll_sets):
            candidates.sort(key=lambda v: float(scores[v]), reverse=True)
    elif scores is not None and len(scores) >= len(coll_sets):
        candidates.sort(key=lambda v: float(scores[v]), reverse=True)
    if cohort_front:
        if scores is not None and len(scores) >= len(coll_sets):
            cohort_front.sort(key=lambda v: float(scores[v]), reverse=True)
        candidates = cohort_front + candidates

    out, out_set, pinned, blocked = colonize_pin_clear(
        candidates, coll_sets, out, out_set,
    )
    drop_budget = max(0, int(max_rim_drop))
    tried_victims: set[frozenset[int]] = set()
    while drop_budget > 0 and blocked > 0 and candidates:
        # Map still-blocked cands → rim plugs (protect free-core residents).
        blocked_plugs: list[tuple[int, list[int]]] = []
        for v in candidates:
            vi = int(v)
            if vi in out_set:
                continue
            plugs = [int(u) for u in coll_sets[vi] if int(u) in out_set]
            if not plugs:
                continue
            rim_plugs = [
                ui for ui in plugs
                if not pred_core.covers_part(polys[ui], index=int(ui))
            ]
            if not rim_plugs:
                rim_plugs = list(plugs)
            blocked_plugs.append((vi, rim_plugs))
        if not blocked_plugs:
            ordered = colonize_blocker_order(
                candidates, coll_sets, out_set, polys, free_poly, margin,
                predicate=pred,
            )
            if not ordered:
                break
            blocked_plugs = [(-1, [int(ordered[0])])]
        # Prefer unlocks that clear ≥ as many void cands as plugs dropped
        # (area-safe fanout); then fewest plugs; then highest void score.
        def _unlock_key(item: tuple[int, list[int]]) -> tuple:
            vi, rim_plugs = item
            drop_set = frozenset(rim_plugs)
            cover = sum(
                1 for _w, plugs in blocked_plugs
                if drop_set.issuperset(plugs)
            )
            sc = (
                float(scores[vi])
                if scores is not None and 0 <= vi < len(scores)
                else 0.0
            )
            return (-cover, len(rim_plugs), -sc)

        blocked_plugs.sort(key=_unlock_key)
        progressed = False
        for vi, rim_plugs in blocked_plugs:
            if not rim_plugs:
                continue
            # V3 minimal drop: at most 2 highest-cover plugs, not the full collision star
            # (stars of 10–20 rim hits were skipped by drop_budget and never unlocked).
            if len(rim_plugs) > 2:
                deg: dict[int, int] = {}
                for u in rim_plugs:
                    deg[int(u)] = sum(
                        1 for _w, plugs in blocked_plugs if int(u) in plugs
                    )
                rim_plugs = sorted(rim_plugs, key=lambda u: -int(deg.get(int(u), 0)))[:2]
            if len(rim_plugs) > drop_budget:
                rim_plugs = list(rim_plugs)[:drop_budget]
            if not rim_plugs:
                continue
            drop_set = frozenset(int(u) for u in rim_plugs)
            if drop_set in tried_victims:
                continue
            tried_victims.add(drop_set)
            trial = [i for i in out if int(i) not in drop_set]
            trial_set = set(int(i) for i in trial)
            trial, trial_set, add, blk = colonize_pin_clear(
                candidates, coll_sets, trial, trial_set,
            )
            n_drop = len(drop_set)
            if not _colonize_trial_better(
                trial,
                out,
                base_len=base_len,
                base_area=base_area,
                group_id=group_id,
                part_areas=part_areas,
                n_drop=n_drop,
                add=add,
            ):
                continue
            out = trial
            out_set = trial_set
            pinned += add
            blocked = blk
            rim_drop += n_drop
            drop_budget -= n_drop
            progressed = True
            break
        if not progressed:
            break
    # Cohort unlock: drop the top-k highest-degree rim plugs together when
    # single-set V3 stalls (many void cands share a small plug clique).
    if drop_budget >= 2 and blocked > 0:
        ordered = colonize_blocker_order(
            candidates, coll_sets, out_set, polys, free_poly, margin,
            predicate=pred,
        )
        k = min(4, int(drop_budget), len(ordered))
        if k >= 2:
            drop_set = frozenset(int(u) for u in ordered[:k])
            trial = [i for i in out if int(i) not in drop_set]
            trial_set = set(int(i) for i in trial)
            trial, trial_set, add, blk = colonize_pin_clear(
                candidates, coll_sets, trial, trial_set,
            )
            if _colonize_trial_better(
                trial,
                out,
                base_len=base_len,
                base_area=base_area,
                group_id=group_id,
                part_areas=part_areas,
                n_drop=k,
                add=add,
            ):
                out = trial
                out_set = trial_set
                pinned += add
                blocked = blk
                rim_drop += k
    pinned_idxs = [int(i) for i in out if int(i) not in base_set]
    if stats_out is not None:
        stats_out["colonize_candidates"] = len(candidates)
        stats_out["colonize_pinned"] = pinned
        stats_out["colonize_pinned_idxs"] = list(pinned_idxs)
        stats_out["colonize_blocked"] = blocked
        stats_out["colonize_rim_drop"] = rim_drop
        stats_out["colonize_ms"] = (time.perf_counter() - t0) * 1000.0
    return out


def void_core_then_rim(
    graph,
    polys: list,
    free_poly: BaseGeometry | None,
    scores: list[float] | None = None,
    *,
    interior_margin: float = 0.0,
    stats_out: dict | None = None,
    predicate: FreeCentroidPredicate | None = None,
    seed_core: Sequence[int] | None = None,
) -> list[int]:
    """Void-first MIS then rim fill (hybrid complement to rim-first colonize)."""
    t0 = time.perf_counter()
    collisions = getattr(graph, "collisions", None)
    if collisions is None or free_poly is None or getattr(free_poly, "is_empty", True):
        if stats_out is not None:
            stats_out["void_core_n"] = 0
            stats_out["void_core_rim_add"] = 0
            stats_out["void_core_ms"] = (time.perf_counter() - t0) * 1000.0
        return []
    coll_sets = _collision_neighbor_sets(collisions)
    margin = float(interior_margin)
    pred = predicate or FreeCentroidPredicate.from_shapely(free_poly, margin)
    pred_zero = pred.with_margin(0.0) if margin > 1e-12 else pred
    void_cands = [
        i
        for i in range(len(coll_sets))
        if i < len(polys)
        and pred.covers_part(polys[i], index=int(i))
    ]
    if not void_cands and margin > 1e-12:
        void_cands = [
            i
            for i in range(len(coll_sets))
            if i < len(polys)
            and pred_zero.covers_part(polys[i], index=int(i))
        ]
    if scores is not None and len(scores) >= len(coll_sets):
        void_cands.sort(key=lambda v: float(scores[v]), reverse=True)
    core: list[int] = []
    core_set: set[int] = set()
    for raw in seed_core or ():
        vi = int(raw)
        if vi in core_set or vi >= len(coll_sets) or vi >= len(polys):
            continue
        if not pred.covers_part(polys[vi], index=vi):
            if margin > 1e-12 and not pred_zero.covers_part(polys[vi], index=vi):
                continue
        if not coll_sets[vi].isdisjoint(core_set):
            continue
        core.append(vi)
        core_set.add(vi)
    for v in void_cands:
        vi = int(v)
        if vi in core_set:
            continue
        if not coll_sets[vi].isdisjoint(core_set):
            continue
        core.append(vi)
        core_set.add(vi)
    rest = [
        i for i in range(len(coll_sets))
        if i not in core_set and i < len(polys)
    ]
    if scores is not None and len(scores) >= len(coll_sets):
        rest.sort(key=lambda v: float(scores[v]), reverse=True)
    out, out_set, add, _blk = colonize_pin_clear(rest, coll_sets, core, core_set)
    if stats_out is not None:
        stats_out["void_core_n"] = len(core)
        stats_out["void_core_rim_add"] = int(add)
        stats_out["void_core_total"] = len(out)
        stats_out["void_core_ms"] = (time.perf_counter() - t0) * 1000.0
    return out


def pin_nest_void_independent(
    graph,
    selected_nest: Sequence[int],
    selected_refine: Sequence[int],
    polys: list,
    free_poly: BaseGeometry | None,
    scores: list[float] | None = None,
    *,
    stats_out: dict | None = None,
) -> list[int]:
    """P3: re-add nest-void nodes missing from refine if collision-clear."""
    t0 = time.perf_counter()
    refine = list(selected_refine)
    refine_set = set(refine)
    candidates = [
        i for i in selected_nest
        if i not in refine_set and centroid_in_free(polys[i], free_poly)
    ]
    if stats_out is not None:
        stats_out["pin_candidates"] = len(candidates)
    if not candidates:
        if stats_out is not None:
            stats_out["pin_added"] = 0
            stats_out["pin_blocked_collision"] = 0
            stats_out["pin_ms"] = (time.perf_counter() - t0) * 1000.0
        return refine
    if scores is not None and len(scores) == len(graph.group_id):
        candidates.sort(key=lambda v: scores[v], reverse=True)
    coll_sets = _collision_neighbor_sets(graph.collisions)
    refine, refine_set, pin_added, pin_blocked = colonize_pin_clear(
        candidates,
        coll_sets,
        refine,
        refine_set,
    )
    if stats_out is not None:
        stats_out["pin_added"] = int(pin_added)
        stats_out["pin_blocked_collision"] = int(pin_blocked)
        stats_out["pin_ms"] = (time.perf_counter() - t0) * 1000.0
    return refine


def zones_have_void_hijack(zones: Sequence[str] | None) -> bool:
    if not zones:
        return False
    return any("void_seek(large_void)" in str(z) for z in zones)
