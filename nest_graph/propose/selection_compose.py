"""Compose nest/DFS selection scores and choose the nest seed.

Shared by ``build_graph`` mid-pack and ``nesting_evaluator`` so geom/void/border
policy (G22/G24) cannot drift. Propose ranking stays in ``ranking.py``.
"""

from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence

import numpy as np
from shapely import Point
from shapely.geometry.base import BaseGeometry

from nest_graph.graph import (
    PlacementRuleSet,
    SelectMode,
    SelectOptions,
    nest_by_scores,
)
from nest_graph.geometry import Geometry
from nest_graph.propose.context import outline_coverage_ratio, should_use_border_focus
from nest_graph.propose.transform_batch import allowed_for_gid, project_row_key
from nest_graph.propose.telem import void_graph_to_nest_hollow
from nest_graph.propose.void_selection import (
    apply_void_centroid_score_term,
    apply_void_selection_boosts,
    apply_motif_packing_score_steer,
    boost_border_scores,
    colonize_void_onto_base,
    count_proposer_on_selection,
    count_graph_in_free,
    count_selected_in_free,
    FreeCentroidPredicate,
    graph_indices_in_free,
    greedy_void_capacity,
    pose_key_to_index,
    pose_key_to_verts,
    transform_row_key,
    void_attractor_radius,
    void_core_then_rim,
    _sel_area,
)
from nest_graph.propose.block_replace import (
    _packing_independent,
    lex_count_area_better,
    try_block_cohort_swap,
)
from nest_graph.propose.motif_lock import (
    compose_motif_pipeline,
    hybrid_compose_pick,
    hollow_cc_score_steer,
    motif_join_lock_sets,
    pin_if_in_nest,
    scene_pair_locks_from_indices,
    stamp_cross_cohort_motif_joins,
    _sort_lock_sets_bonded,
)
from nest_graph.propose.first_pass_border import border_kiss_indices
from nest_graph.propose.motif_keys import (
    cluster_copy_lock_pool,
    ensure_fringe_swap_cohort,
    ensure_locked_motif_cohort,
    merge_motif_cohorts,
    resolve_motif_keys,
)
from nest_graph.board import board_context_from_geometry
from nest_graph.pack.epoch import bind_epoch
from nest_graph.pack.cache_key import cheap_lock_fingerprint
from shapely.geometry import Polygon
import math
from nest_graph.free_kind_util import is_large_void
from nest_graph.place_zone_util import is_void_seek


def _motif_key_density(
    sel: Sequence[int],
    transform: Sequence,
    motif_key_set: set,
) -> float:
    """Fraction of selection poses whose transform key is in the motif set (Q187/Q198)."""
    if not sel or not motif_key_set:
        return 0.0
    hits = 0
    for i in sel:
        ii = int(i)
        if ii < 0 or ii >= len(transform):
            continue
        if transform_row_key(np.asarray(transform[ii], dtype=np.float64)) in motif_key_set:
            hits += 1
    return float(hits) / float(len(sel))


def dual_nest_for(
    free_info: Any,
    *,
    last_leaf: bool = False,
    do_heavy: bool | None = None,
    sterile_hold: bool = False,
    cheap_expand: bool = False,
) -> bool:
    """Q105: dual lex when last leaf OR large_void basin.

    P5: ``cheap_expand`` is accepted for callers but does **not** skip large_void
    dual — hard skip dropped late Δ med below P1 (research loop). Path thrift
    stays polish_budget mid DFS only.
    ``sterile_hold`` reserved for D1b experiments.
    """
    del sterile_hold, cheap_expand
    if do_heavy is not None:
        last_leaf = bool(do_heavy)
    if bool(last_leaf):
        return True
    return free_info is not None and is_large_void(free_info)


def free_basin_is_fat(
    free_poly: BaseGeometry | None,
    part_areas: Sequence[float] | None,
    *,
    erode: float = 0.04,
) -> bool:
    """True when eroded free still holds ≥2× smallest catalog part (stampable basin)."""
    if free_poly is None or getattr(free_poly, "is_empty", True):
        return False
    try:
        min_part = max(
            min((float(a) for a in (part_areas or [0.01])), default=0.01),
            0.01,
        )
        return float(free_poly.buffer(-float(erode)).area) > 2.0 * min_part
    except Exception:
        return False


def prefer_void_core_selection(
    *,
    rim_sel: Sequence[int],
    void_sel: Sequence[int],
    polys: list,
    free_poly: BaseGeometry,
    group_id: Sequence[int],
    part_areas: Sequence[float],
) -> bool:
    """Hybrid: take void-first when it wins area, or soft-keeps area with more void.

    Fat basin (early large_void): softer floors so void packs before rim ribbons
    the residual. Thin basin: require near area parity.
    """
    if not void_sel:
        return False
    rim_area = float(_sel_area(rim_sel, group_id, part_areas))
    vf_area = float(_sel_area(void_sel, group_id, part_areas))
    if vf_area > rim_area + 1e-12:
        return True
    vf_void = count_selected_in_free(polys, void_sel, free_poly)
    rim_void = count_selected_in_free(polys, rim_sel, free_poly)
    if vf_void <= rim_void:
        return False
    fat = free_basin_is_fat(free_poly, part_areas)
    if fat and vf_void >= 8 and vf_area + 1e-12 >= 0.90 * rim_area:
        return True
    area_floor = 0.90 if fat else 0.94
    count_floor = 0.85 if fat else 0.90
    return (
        vf_area + 1e-12 >= area_floor * rim_area
        and len(void_sel) >= int(count_floor * max(len(rim_sel), 1))
    )


def compose_nest_kwargs(
    *,
    graph,
    rule_sets: list,
    active_rules,
    scores: list[float],
    polys: list,
    group_id: Sequence[int],
    transform: Sequence,
    candidate_geoms: list | None,
    packed_geoms: list,
    part_areas: Sequence[float],
    free_info,
    cfg,
    selection,
    first_pass: bool,
    outline: BaseGeometry,
    min_dist: float,
    sheet_area: float,
    sheet_diag: float,
    propose_stats: dict | None,
    ngroups: int,
    packed_group_id: Sequence[int] | None = None,
    packed_transform: Sequence | None = None,
    last_leaf: bool = False,
    void_geoms: Sequence | None = None,
    locked_seed: Sequence[int] | None = None,
    dg=None,
    motif_base=None,
    survive_by_motif: dict | None = None,
    grow_classify_seed: Sequence | None = None,
    grow_classify_mapped: Sequence | None = None,
    grow_classify_unmapped: Sequence | None = None,
    cheap_expand: bool = False,
) -> dict:
    """One kwargs dict for ``compose_and_nest_selection`` (Uh + mid + evaluator)."""
    return {
        "graph": graph,
        "rule_sets": rule_sets,
        "active_rules": active_rules,
        "scores": scores,
        "polys": polys,
        "group_id": group_id,
        "transform": transform,
        "candidate_geoms": candidate_geoms,
        "packed_geoms": packed_geoms,
        "part_areas": part_areas,
        "free_info": free_info,
        "cfg": cfg,
        "selection": selection,
        "first_pass": first_pass,
        "outline": outline,
        "min_dist": min_dist,
        "sheet_area": sheet_area,
        "sheet_diag": sheet_diag,
        "propose_stats": propose_stats,
        "ngroups": ngroups,
        "packed_group_id": packed_group_id,
        "packed_transform": packed_transform,
        "dual_nest": dual_nest_for(
            free_info, last_leaf=last_leaf, cheap_expand=cheap_expand,
        ),
        "void_geoms": void_geoms,
        "locked_seed": locked_seed,
        "dg": dg,
        "motif_base": motif_base,
        "survive_by_motif": survive_by_motif,
        "grow_classify_seed": grow_classify_seed,
        "grow_classify_mapped": grow_classify_mapped,
        "grow_classify_unmapped": grow_classify_unmapped,
    }


def kiss_lock_subset(
    polys: Sequence,
    outline: BaseGeometry,
    min_dist: float,
    candidates: Sequence[int],
    *,
    max_n: int = 3,
) -> list[int]:
    """Top kiss-outline anchors among ``candidates`` (L2: ≤3 keystones)."""
    if not candidates or max_n <= 0:
        return []
    cand_set = {int(i) for i in candidates}
    kiss = [
        int(i)
        for i in border_kiss_indices(list(polys), outline, float(min_dist))
        if int(i) in cand_set
    ]
    return kiss[: max(0, int(max_n))]


def sheet_diag_from(sheet) -> float:
    if sheet is None or getattr(sheet, "is_empty", True):
        return 0.0
    minx, miny, maxx, maxy = sheet.bounds
    return float(math.hypot(maxx - minx, maxy - miny))


def _map_incumbent_indices(
    *,
    group_id: Sequence[int],
    transform: Sequence,
    packed_group_id: Sequence[int] | None,
    packed_transform: Sequence | None,
    graph,
    key_map: dict | None = None,
    group_allowed_angles: Sequence | None = None,
    propose_stats: dict | None = None,
    use_projected_keys: bool = False,
) -> list[int]:
    """Map last packed (gid, key) into this graph; empty if not packing-independent.

    L0: when ``propose_stats`` is set, records ``incumbent_key_miss`` (raw key miss)
    and ``incumbent_proj_snap`` (raw miss but projected N2 key hits).
    L1: ``use_projected_keys=True`` falls back to ``project_row_key`` (same as mix).
    When the full projected set is not packing-independent (angle snap collisions),
    keep a greedy independent subset rather than emptying (telem
    ``incumbent_proj_indep_n``).
    """
    if not packed_group_id or packed_transform is None:
        return []
    if key_map is None:
        key_map = pose_key_to_index(group_id, transform)
    angles = group_allowed_angles
    if angles is None and propose_stats is not None:
        raw_ang = propose_stats.get("group_allowed_angles")
        if isinstance(raw_ang, (list, tuple)):
            angles = raw_ang
    idxs: list[int] = []
    seen: set[int] = set()
    key_miss = 0
    proj_snap = 0
    for gid, tr in zip(packed_group_id, packed_transform, strict=False):
        gid_i = int(gid)
        raw_key = transform_row_key(tr)
        ix = key_map.get((gid_i, raw_key))
        if ix is None:
            key_miss += 1
            allowed = allowed_for_gid(angles or (), gid_i) if angles else None
            proj_key = project_row_key(tr, allowed) if allowed else raw_key
            proj_ix = (
                key_map.get((gid_i, proj_key))
                if proj_key != raw_key
                else None
            )
            if proj_ix is not None:
                proj_snap += 1
                if use_projected_keys and int(proj_ix) not in seen:
                    idxs.append(int(proj_ix))
                    seen.add(int(proj_ix))
        else:
            ii = int(ix)
            if ii not in seen:
                idxs.append(ii)
                seen.add(ii)
    if propose_stats is not None:
        propose_stats["incumbent_key_miss"] = int(key_miss)
        propose_stats["incumbent_proj_snap"] = int(proj_snap)
    if not idxs:
        return []
    if _packing_independent(idxs, graph):
        if propose_stats is not None:
            propose_stats["incumbent_proj_indep_n"] = int(len(idxs))
        return idxs
    # L1: only when angle-snap projections were used — raw-only collisions
    # keep legacy empty (no hold) so early cold behavior stays unchanged.
    if use_projected_keys and proj_snap > 0:
        kept: list[int] = []
        for i in idxs:
            trial = kept + [int(i)]
            if _packing_independent(trial, graph):
                kept.append(int(i))
        if propose_stats is not None:
            propose_stats["incumbent_proj_indep_n"] = int(len(kept))
        return kept
    if propose_stats is not None:
        propose_stats["incumbent_proj_indep_n"] = 0
    return []


def _nest_with_locks(
    graph,
    scores: Sequence[float],
    locked: Sequence[int],
    *,
    group_id: Sequence[int] | None = None,
    part_areas: Sequence[float] | None = None,
    dual: bool = True,
    hollow_weighted: bool = False,
    propose_stats: dict | None = None,
) -> list[int]:
    nest_opts = SelectOptions()
    if locked:
        nest_opts.local_swap = False
        nest_opts.mode = SelectMode.greedy_score
        nest_opts.locked_indices = [int(i) for i in locked]
        if not scores:
            return []
        # D1 unify2: hollow locked MIS uses weighted_greedy only (locks stay).
        # Lex vs greedy_score was floor-noisy; area-scale unify degraded further.
        if hollow_weighted:
            nest_opts.mode = SelectMode.weighted_greedy
            # E2 parked: residual GWMIN hollow degraded med area (0.568/0.578) and
            # left nest_r flat; keep static weighted_greedy (D1). residual_degree
            # stays off (SelectOptions default).
            if not scores:
                return []
            cand_w = list(nest_by_scores(graph, scores, nest_opts))
            if propose_stats is not None:
                propose_stats["nest_weighted_lex"] = int(
                    propose_stats.get("nest_weighted_lex", 0) or 0
                ) + 1
            return cand_w
        return list(nest_by_scores(graph, scores, nest_opts)) if scores else []
    # Q105: dual=False → cheap local_swap=False; dual=True → lex on/off (heavy OR large_void).
    if not dual:
        nest_opts.local_swap = False
        nest_opts.mode = SelectMode.greedy_score
        return list(nest_by_scores(graph, scores, nest_opts)) if scores else []
    nest_opts.local_swap = True
    cand_on = list(nest_by_scores(graph, scores, nest_opts)) if scores else []
    if group_id is None or part_areas is None:
        return cand_on
    nest_off = SelectOptions()
    nest_off.local_swap = False
    cand_off = list(nest_by_scores(graph, scores, nest_off)) if scores else []
    if _lex_pick_better(
        best=cand_on,
        cand=cand_off,
        group_id=group_id,
        part_areas=part_areas,
    ):
        return cand_off
    return cand_on


def nest_border_kiss_selection(
    graph,
    polys: Sequence,
    outline: BaseGeometry,
    min_dist: float,
    scores: Sequence[float],
    *,
    locked: Sequence[int] | None = None,
) -> list[int]:
    """Greedy MIS on outline-kiss nodes; optional locks (Ua: first+mid kiss SoT)."""
    border = set(border_kiss_indices(polys, outline, min_dist))
    n = len(scores)
    nest_scores = [0.0] * n
    for i in border:
        if 0 <= i < n:
            nest_scores[i] = float(scores[i])
    locked_list = [int(i) for i in (locked or ()) if 0 <= int(i) < n]
    for i in locked_list:
        nest_scores[i] = max(nest_scores[i], float(scores[i]), 1.0)
    if not border and not locked_list:
        return []
    return _nest_with_locks(graph, nest_scores, locked_list, dual=False)


def _survive_mid_total(survive_by_motif: Mapping | None, propose_stats: dict | None) -> int:
    """Last-iter MotifJoin survival count for R3 hybrid_compose_pick soft floor."""
    if propose_stats is not None:
        n = int(propose_stats.get("survive_motif_n", 0) or 0)
        if n > 0:
            return n
    sc = survive_by_motif or {}
    if isinstance(sc, Mapping):
        return int(sum(int(v) for v in sc.values()) or 0)
    return 0


def _lex_pick_better(
    *,
    best: Sequence[int],
    cand: Sequence[int],
    group_id: Sequence[int],
    part_areas: Sequence[float],
) -> bool:
    return lex_count_area_better(
        old_count=len(best),
        old_area=_sel_area(best, group_id, part_areas),
        new_count=len(cand),
        new_area=_sel_area(cand, group_id, part_areas),
    )


def _record_lock_incumbent_split(
    propose_stats: dict,
    locked_motif: Sequence[int],
    *,
    incumbent: Sequence[int],
) -> None:
    """F0: lock members already on incumbent vs new-to-incumbent (telem)."""
    inc_set = {int(i) for i in incumbent if int(i) >= 0}
    lock_idxs = [int(i) for i in locked_motif if int(i) >= 0]
    lock_inc = sum(1 for i in lock_idxs if i in inc_set)
    lock_new = len(lock_idxs) - lock_inc
    propose_stats["lock_inc_n"] = int(lock_inc)
    propose_stats["lock_new_n"] = int(lock_new)


@dataclass
class ComposedSelection:
    """Result of score compose + nest seed (before DFS / pin)."""

    scores: list[float]
    refine_scores: list[float]
    selected_nest: list[int]
    nest_rules: list
    refine_rules: Any
    free_info: Any
    free_poly: Any
    sheet_diag: float
    geom_w: float
    use_nest_by_scores: bool
    boost_hits: dict[str, int] = field(default_factory=dict)
    geom_stats: dict = field(default_factory=dict)
    void_r: float = 0.0
    n_void_nest: int = 0


def active_rule_set(
    rule_sets: list[PlacementRuleSet],
    rule_id: int = 0,
) -> PlacementRuleSet:
    if not rule_sets:
        return PlacementRuleSet()
    rid = int(rule_id)
    if 0 <= rid < len(rule_sets):
        return rule_sets[rid]
    return rule_sets[0]


def compose_and_nest_selection(
    *,
    graph,
    rule_sets: list,
    active_rules,
    scores: list[float],
    polys: list,
    group_id: Sequence[int],
    transform: Sequence,
    candidate_geoms: list[Geometry] | None,
    packed_geoms: list[Geometry],
    part_areas: Sequence[float],
    free_info,
    cfg,
    selection,
    first_pass: bool,
    outline: BaseGeometry,
    min_dist: float,
    sheet_area: float,
    sheet_diag: float,
    propose_stats: dict | None,
    ngroups: int,
    packed_group_id: Sequence[int] | None = None,
    packed_transform: Sequence | None = None,
    dual_nest: bool = True,
    void_geoms: Sequence | None = None,
    locked_seed: Sequence[int] | None = None,
    dg=None,
    motif_base=None,
    survive_by_motif: dict | None = None,
    grow_classify_seed: Sequence | None = None,
    grow_classify_mapped: Sequence | None = None,
    grow_classify_unmapped: Sequence | None = None,
) -> ComposedSelection:
    """Apply void/geom boosts, pick nest seed, prepare refine_scores (G22/G24).

    ``dual_nest`` (Q105): False → cheap ``local_swap=False``; True → lex on/off.
    build_graph sets True on heavy leaf or large_void. ``void_geoms`` from board
    prep (Ua); ``locked_seed`` optional kiss/motif locks — unlocked dual is always
    beamed when ``dual_nest`` (L2; locks kill local_swap inside one nest call).
    ``motif_base`` (Wp): optional MotifBase for bonded lock ranking (W4);
    staged on PackIterCtx / pack_cache / kwargs — not propose_stats.
    ``survive_by_motif``: last-iter MotifJoin survival soft prior for RCL (P3).
    """
    free_poly = free_info.target_poly
    survive_mid = dict(survive_by_motif or {})
    survive_mid_n = _survive_mid_total(survive_mid, propose_stats)
    nest_rules = rule_sets
    refine_rules = active_rules
    scores = list(scores)
    sel = selection
    geom_w = float(getattr(cfg.propose, "selection_geom_weight", 0.0) or 0.0)
    void_r = void_attractor_radius(
        min_dist, sheet_diag, cfg.rules.place_rule_radius,
    )
    use_nest_by_scores = bool(scores)

    # G6: one FreeCentroid + pose key maps for boosts / hollow / void-core.
    free_predicate: FreeCentroidPredicate | None = None
    if (
        free_info is not None
        and is_large_void(free_info)
        and free_poly is not None
        and not getattr(free_poly, "is_empty", True)
    ):
        free_predicate = FreeCentroidPredicate.from_shapely(
            free_poly,
            float(min_dist) * 0.25,
            geoms=candidate_geoms,
        )
    key_to_verts = (
        pose_key_to_verts(group_id, transform)
        if group_id is not None and transform is not None
        else None
    )
    key_to_ix = (
        pose_key_to_index(group_id, transform)
        if group_id is not None and transform is not None
        else None
    )

    geom_stats: dict = {}
    boost_hits = apply_void_selection_boosts(
        polys=polys,
        group_id=group_id,
        transform=transform,
        scores=scores,
        free_info=free_info,
        free_poly=free_poly,
        part_areas=part_areas,
        propose_stats=propose_stats,
        cfg=cfg,
        sheet_diag=sheet_diag,
        void_r=void_r,
        candidate_geoms=candidate_geoms if geom_w > 0.0 else None,
        packed_geoms=packed_geoms,
        outline=outline,
        min_dist=min_dist,
        sheet_area=sheet_area,
        geom_stats_out=geom_stats,
        dg=dg,
        free_predicate=free_predicate.with_margin(0.0) if free_predicate else None,
        key_to_verts=key_to_verts,
    )
    if geom_stats and propose_stats is not None:
        propose_stats["geom_ms"] = geom_stats.get("geom_ms", 0.0)
        propose_stats["geom_share"] = geom_stats.get("geom_share", 0.0)

    # L1: void-centroid term on nest scores before MIS (refine shares same helper).
    # Q118: deepen island boost under large_void / void_seek.
    void_scale = 2.0
    mcts_zone = (propose_stats or {}).get("mcts_zone")
    if is_void_seek(mcts_zone):
        void_scale = 2.5
    if free_info is not None and is_large_void(free_info):
        void_scale = max(void_scale, 4.0)
    on_plateau = bool((propose_stats or {}).get("on_plateau", False))
    if on_plateau and is_void_seek(mcts_zone):
        void_scale = max(void_scale, 5.0)
    if on_plateau and free_info is not None and is_large_void(free_info):
        void_scale = max(void_scale, 5.0)
    void_scale = min(float(void_scale), 5.0)
    void_term = float(getattr(cfg.propose, "void_island_score_boost", 0.0) or 0.0) * void_scale
    nest_void_hits = apply_void_centroid_score_term(
        polys,
        scores,
        free_info=free_info,
        free_poly=free_poly,
        void_term=void_term,
        predicate=free_predicate.with_margin(0.0) if free_predicate else None,
    )
    if propose_stats is not None:
        propose_stats["nest_void_term_hits"] = int(nest_void_hits)
        propose_stats["void_scale_applied"] = float(void_scale)

    if hasattr(graph, "size"):
        n_graph = int(graph.size())
    elif hasattr(graph, "elems"):
        n_graph = len(graph.elems)
    else:
        n_graph = len(getattr(graph, "collisions", []))
    if len(scores) != n_graph:
        raise AssertionError(
            f"selection scores length {len(scores)} != graph size {n_graph}"
        )

    locked_motif: list[int] = []
    lock_sets: list[list[int]] = []
    void_geoms_list: list = list(void_geoms) if void_geoms is not None else []
    merged_cohorts = merge_motif_cohorts(
        (propose_stats or {}).get("motif_cohorts"),
        ((propose_stats or {}).get("densify_stats") or {}).get("motif_cohorts"),
    )
    if bool(getattr(cfg.propose, "enable_motif_sequential_accept", False)):
        if not void_geoms_list:
            try:
                _sheet, void_geoms_list = board_context_from_geometry(outline)
                void_geoms_list = list(void_geoms_list or [])
            except Exception:
                void_geoms_list = []
        pre_result = compose_motif_pipeline(
            "pre_nest",
            graph=graph,
            scores=scores,
            group_id=group_id,
            transform=transform,
            cohorts=merged_cohorts,
            candidate_geoms=candidate_geoms,
            void_geoms=void_geoms_list,
            packed_geoms=packed_geoms,
            min_dist=float(min_dist),
            pole=getattr(free_info, "target_pt", None),
            max_accept=int(
                getattr(cfg.propose, "motif_sequential_accept_max", 3) or 3
            ),
            rcl_top_k=10,
            large_void=bool(
                free_info is not None and is_large_void(free_info)
            ),
            polys=polys,
            free_poly=free_poly,
            classify_seed=grow_classify_seed,
            classify_mapped=grow_classify_mapped,
            classify_unmapped=grow_classify_unmapped,
            motif_base=motif_base,
            survive_by_motif=survive_mid,
        )
        lock_sets = list(pre_result.lock_sets)
        boost_hits = dict(boost_hits)
        boost_hits["motif_sequential"] = int(
            pre_result.telem.get("motif_sequential_full", 0)
        )
        # D1: post-accept sparse MotifJoin bridges between accepted cohorts.
        accepted_for_stamp = list(
            pre_result.telem.get("motif_accepted_lock_sets") or lock_sets
        )
        if dg is not None and motif_base is not None and len(accepted_for_stamp) >= 2:
            cross_telem: dict = {}
            stamp_cross_cohort_motif_joins(
                dg,
                accepted_for_stamp,
                group_id=group_id,
                transform=transform,
                motif_base=motif_base,
                telem=cross_telem,
            )
            pre_result.telem.update(cross_telem)
        if propose_stats is not None:
            propose_stats.update(pre_result.telem)
            boost_idxs = pre_result.boost_idxs
            motif_w = float(getattr(cfg.propose, "motif_score_boost", 0.0) or 0.0)
            if boost_idxs and motif_w > 0.0:
                n_boost = apply_motif_packing_score_steer(
                    scores, boost_idxs, motif_weight=motif_w,
                )
                propose_stats["motif_packing_score_boost_n"] = int(n_boost)
                boost_hits["motif_packing_soft"] = int(n_boost)

    seed_lock = [int(i) for i in (locked_seed or ()) if 0 <= int(i) < n_graph]
    # L2: always beam unlocked dual when dual_nest (locks kill dual inside one call).
    selected_nest = _nest_with_locks(
        graph,
        scores,
        [],
        group_id=group_id,
        part_areas=part_areas,
        dual=bool(dual_nest),
    )
    beam_unlocked = 1
    if seed_lock:
        locked_cand = _nest_with_locks(
            graph,
            scores,
            seed_lock,
            group_id=group_id,
            part_areas=part_areas,
            dual=bool(dual_nest),
        )
        if _lex_pick_better(
            best=selected_nest,
            cand=locked_cand,
            group_id=group_id,
            part_areas=part_areas,
        ):
            selected_nest = locked_cand
            locked_motif = list(seed_lock)
    # F1: map incumbent before beam so pin-first can require lock_new >= 1
    # (avoid consuming beam slots that finalize hygiene would drop).
    incumbent = _map_incumbent_indices(
        group_id=group_id,
        transform=transform,
        packed_group_id=packed_group_id,
        packed_transform=packed_transform,
        graph=graph,
        key_map=key_to_ix,
        propose_stats=propose_stats,
        use_projected_keys=True,
    )
    inc_set = {int(i) for i in incumbent}
    motif_beam_trials = 0
    motif_beam_wins = 0
    beamed_tried: set[tuple[int, ...]] = set()
    beamed_sigs: set[tuple[int, ...]] = set()
    pk_merged: dict[str, set[tuple[float, float, float]]] = {}
    if propose_stats is not None:
        pk = propose_stats.get("proposer_keys") or {}
        dens_pk = (propose_stats.get("densify_stats") or {}).get("proposer_keys") or {}
        pk_merged = dict(dens_pk)
        for name, keys in pk.items():
            pk_merged.setdefault(name, set()).update(keys or ())

    def _beam_locks(locks: Sequence[Sequence[int]]) -> None:
        """F1: pin-first ⊆ nest when lock_new>=1; else nest+hybrid_compose_pick."""
        nonlocal selected_nest, locked_motif, motif_beam_trials, motif_beam_wins
        seq_full = int((propose_stats or {}).get("motif_sequential_full", 0) or 0) > 0
        a_orig = float(_sel_area(selected_nest, group_id, part_areas))
        vf_orig = (
            count_selected_in_free(polys, selected_nest, free_poly)
            if free_poly is not None and not getattr(free_poly, "is_empty", True)
            else 0
        )
        for lock in locks:
            sig = tuple(sorted(int(i) for i in lock))
            if len(sig) < 2 or sig in beamed_tried:
                continue
            beamed_tried.add(sig)
            motif_beam_trials += 1
            pinned = pin_if_in_nest(
                lock,
                selected_nest,
                graph,
                propose_stats=propose_stats,
                source="beam_pin",
            )
            if pinned is not None:
                lock_new = sum(1 for i in pinned if int(i) not in inc_set)
                # Cold start (no incumbent): pin is honest sticky. Else require
                # at least one non-incumbent so finalize hygiene keeps the lock.
                if lock_new >= 1 or not inc_set:
                    locked_motif = list(pinned)
                    motif_beam_wins += 1
                    beamed_sigs.add(sig)
                    if propose_stats is not None:
                        propose_stats["motif_lock_source"] = "beam_pin"
                        propose_stats["beamed_won_n"] = int(
                            propose_stats.get("beamed_won_n", 0) or 0
                        ) + 1
                    continue
                # M1: seq_full Scene-clear cohort already in nest — pin keep
                # (hybrid re-nest often reject_area; hygiene seq_keep mirrors).
                if seq_full and len(pinned) >= 2:
                    locked_motif = list(pinned)
                    motif_beam_wins += 1
                    beamed_sigs.add(sig)
                    if propose_stats is not None:
                        propose_stats["motif_lock_source"] = "beam_pin_seq"
                        propose_stats["seq_full_beam_pin_keep"] = 1
                        propose_stats["beamed_won_n"] = int(
                            propose_stats.get("beamed_won_n", 0) or 0
                        ) + 1
                    continue
                # Incumbent-only pin: fall through to nest+hybrid for new members.
            cand = _nest_with_locks(
                graph,
                scores,
                lock,
                group_id=group_id,
                part_areas=part_areas,
                dual=bool(dual_nest),
            )
            pick_telem: dict = {}
            a_cand = float(_sel_area(cand, group_id, part_areas))
            vf_cand = (
                count_selected_in_free(polys, cand, free_poly)
                if free_poly is not None and not getattr(free_poly, "is_empty", True)
                else 0
            )
            _cg2, cc_n2 = count_proposer_on_selection(
                group_id,
                transform,
                cand,
                pk_merged,
                "cluster_copy",
                key_to_verts=key_to_verts,
            )
            lex_win = _lex_pick_better(
                best=selected_nest,
                cand=cand,
                group_id=group_id,
                part_areas=part_areas,
            )
            hybrid_ok = hybrid_compose_pick(
                graph=graph,
                lock=lock,
                area_cand=a_cand,
                area_orig=a_orig,
                void_cand=int(vf_cand),
                void_orig=int(vf_orig),
                cc_n2=int(cc_n2),
                lex_better=lex_win,
                telem=pick_telem,
                join_prefer=seq_full,
                count_cand=len(cand),
                count_orig=len(selected_nest),
                motif_complete=True,
                survive_mid=survive_mid_n,
            )
            # M1: trust Q362 hybrid_compose_pick fully — outer lex/count gates were
            # dropping soft wins (pick>0, beam_won=0, compose_sz=0). join_prefer
            # already gates count inside the helper when seq_full.
            if hybrid_ok:
                selected_nest = cand
                locked_motif = list(lock)
                motif_beam_wins += 1
                beamed_sigs.add(sig)
                a_orig = a_cand
                vf_orig = int(vf_cand)
                if propose_stats is not None:
                    propose_stats.update(pick_telem)
                    propose_stats["motif_lock_source"] = "beam_hybrid"
                    propose_stats["compose_motif_hold"] = 1
                    propose_stats["beamed_won_n"] = int(
                        propose_stats.get("beamed_won_n", 0) or 0
                    ) + 1
            elif propose_stats is not None and pick_telem:
                for k, v in pick_telem.items():
                    if k.startswith("hybrid_pick_"):
                        propose_stats[k] = int(propose_stats.get(k, 0) or 0) + int(v)

    # W4: bonded-component tie-break before beam; one [:4] cut (Q239).
    lock_sets, bonded_max = _sort_lock_sets_bonded(
        list(lock_sets),
        candidate_geoms=candidate_geoms,
        contact_gap=0.0,
    )
    lock_sets = lock_sets[:4]
    if propose_stats is not None:
        propose_stats["motif_lock_bonded_max"] = int(bonded_max)
    _beam_locks(lock_sets)
    if propose_stats is not None:
        union_raw = propose_stats.get("motif_union_lock_idxs")
        if (
            isinstance(union_raw, (list, tuple))
            and len(union_raw) >= 2
            and locked_motif
            and tuple(sorted(int(i) for i in locked_motif))
            == tuple(sorted(int(i) for i in union_raw))
        ):
            propose_stats["motif_union_beam_win"] = 1

    graph_to_nest_hollow = False
    nest_void_ratio = 1.0
    if (
        free_info is not None
        and is_large_void(free_info)
        and free_poly is not None
        and not getattr(free_poly, "is_empty", True)
    ):
        n_void_graph_pre = count_graph_in_free(
            polys,
            free_poly,
            predicate=free_predicate.with_margin(0.0) if free_predicate else None,
        )
        n_void_nest_pre = count_selected_in_free(
            polys,
            selected_nest,
            free_poly,
            predicate=free_predicate.with_margin(0.0) if free_predicate else None,
        )
        if n_void_graph_pre > 0:
            nest_void_ratio = float(n_void_nest_pre) / float(n_void_graph_pre)
        # L1: void_cap = greedy MIS over in-void verts (shared with funnel).
        void_idxs = graph_indices_in_free(
            polys,
            free_poly,
            predicate=free_predicate.with_margin(0.0) if free_predicate else None,
        )
        void_cap_n = greedy_void_capacity(graph, void_idxs, scores=scores)
        # L1: funnel uses void_cap; compose hollow = classic nest/graph OR
        # capacity-starved (nest < 0.75·cap). Cap-only was too strict when
        # nest≈cap and disarmed post_hollow (cli_hard early med drop).
        classic_hollow = void_graph_to_nest_hollow(
            n_void_graph=n_void_graph_pre,
            n_void_nest=n_void_nest_pre,
            void_cap=None,
            graph_min=20,
        )
        cap_hollow = void_graph_to_nest_hollow(
            n_void_graph=n_void_graph_pre,
            n_void_nest=n_void_nest_pre,
            void_cap=void_cap_n,
            graph_min=0,
        )
        ratio_hollow = bool(classic_hollow or cap_hollow)
        # M4: when stamped cohorts already have ≥2 members and the free basin
        # is fat, arm hollow even if nest_void_ratio is milder — Scene ≥2
        # locks still required downstream (not packing-clear→lock).
        cohort_pair = False
        for _coh in merged_cohorts or ():
            _mk = _coh.get("member_keys") if isinstance(_coh, dict) else None
            if _mk is not None and len(_mk) >= 2:
                cohort_pair = True
                break
        fat_basin = free_basin_is_fat(free_poly, part_areas)
        fat_hollow = bool(
            cohort_pair
            and fat_basin
            and n_void_graph_pre > 0
            and nest_void_ratio <= 0.55
        )
        graph_to_nest_hollow = bool(ratio_hollow or fat_hollow)
        if propose_stats is not None and fat_hollow and not ratio_hollow:
            propose_stats["hollow_fat_cohort_arm"] = 1
        if propose_stats is not None:
            propose_stats["nest_void_ratio"] = float(nest_void_ratio)
            propose_stats["graph_to_nest_hollow"] = int(graph_to_nest_hollow)
            propose_stats["graph_void_n"] = int(n_void_graph_pre)
            propose_stats["void_cap"] = int(void_cap_n)
            if graph_to_nest_hollow and "nest_weighted_lex" not in propose_stats:
                propose_stats["nest_weighted_lex"] = 0
        if pk_merged:
            cc_g, cc_n = count_proposer_on_selection(
                group_id,
                transform,
                selected_nest,
                pk_merged,
                "cluster_copy",
                key_to_verts=key_to_verts,
            )
            if propose_stats is not None:
                propose_stats["cluster_copy_graph_n"] = int(cc_g)
                propose_stats["cluster_copy_nest_n"] = int(cc_n)
            if graph_to_nest_hollow and not void_geoms_list:
                try:
                    _sheet, void_geoms_list = board_context_from_geometry(outline)
                    void_geoms_list = list(void_geoms_list or [])
                except Exception:
                    void_geoms_list = []
            post_result = compose_motif_pipeline(
                "post_hollow",
                graph=graph,
                scores=scores,
                group_id=group_id,
                transform=transform,
                cohorts=merged_cohorts,
                candidate_geoms=candidate_geoms,
                void_geoms=void_geoms_list,
                packed_geoms=packed_geoms,
                min_dist=float(min_dist),
                selected_nest=selected_nest,
                polys=polys,
                sheet=outline,
                proposer_keys=pk_merged,
                cc_graph_n=int(cc_g),
                cc_nest_n=int(cc_n),
                graph_to_nest_hollow=graph_to_nest_hollow,
                pole=getattr(free_info, "target_pt", None),
                free_poly=free_poly,
                classify_seed=grow_classify_seed,
                classify_mapped=grow_classify_mapped,
                classify_unmapped=grow_classify_unmapped,
                motif_base=motif_base,
                survive_by_motif=survive_mid,
            )
            hollow_locks = post_result.lock_sets
            hollow_telem = post_result.telem
            if propose_stats is not None:
                for _gk in (
                    "grow_reject_first_obstacle",
                    "grow_reject_first_void",
                    "grow_reject_first_packed",
                    "grow_reject_first_both",
                    "grow_reject_first_seed",
                    "grow_reject_first_mapped",
                    "grow_reject_first_unmapped",
                    "grow_reject_later_obstacle",
                    "grow_reject_later_glue",
                    "grow_reject_geom_missing",
                    "grow_reject_none_cg",
                    "grow_member_touch_n",
                ):
                    hollow_telem[_gk] = int(propose_stats.get(_gk, 0) or 0) + int(
                        hollow_telem.get(_gk, 0) or 0
                    )
                propose_stats.update(hollow_telem)
            join_lock_fallback = False
            if not hollow_locks and dg is not None:
                hollow_locks = motif_join_lock_sets(dg, graph, max_locks=4)
                join_lock_fallback = bool(hollow_locks)
                if hollow_locks and propose_stats is not None:
                    propose_stats["hollow_join_lock_sets"] = int(len(hollow_locks))
            cc_pair_won = False
            pick_telem: dict = {}
            void_scene_locks = bool(
                (hollow_telem or {}).get("hollow_lock_void_hit", 0)
            )
            # M1: soft-try sequential union under hybrid_compose_pick even if lex beam lost.
            if (
                graph_to_nest_hollow
                and propose_stats is not None
                and not locked_motif
            ):
                union_raw = propose_stats.get("motif_union_lock_idxs")
                if isinstance(union_raw, (list, tuple)) and len(union_raw) >= 2:
                    union_lock = [int(i) for i in union_raw]
                    union_sig = tuple(sorted(union_lock))
                    propose_stats["motif_union_hollow_tried"] = int(
                        propose_stats.get("motif_union_hollow_tried", 0) or 0
                    ) + 1
                    if union_sig in beamed_sigs:
                        propose_stats["motif_union_hollow_skip_beamed"] = int(
                            propose_stats.get("motif_union_hollow_skip_beamed", 0) or 0
                        ) + 1
                    elif union_sig in beamed_tried:
                        propose_stats["hollow_lock_retry_n"] = int(
                            propose_stats.get("hollow_lock_retry_n", 0) or 0
                        ) + 1
                        propose_stats["motif_union_hollow_after_beam_loss"] = int(
                            propose_stats.get("motif_union_hollow_after_beam_loss", 0)
                            or 0
                        ) + 1
                    if union_sig not in beamed_sigs:
                        a_orig_u = float(_sel_area(selected_nest, group_id, part_areas))
                        vf_orig_u = count_selected_in_free(
                            polys, selected_nest, free_poly,
                        )
                        score_use_u = list(scores)
                        if void_scene_locks and void_term > 0.0:
                            for i in union_lock:
                                ix = int(i)
                                if 0 <= ix < len(score_use_u):
                                    score_use_u[ix] = float(score_use_u[ix]) + float(
                                        void_term
                                    )
                        cc_nest_u = _nest_with_locks(
                            graph,
                            score_use_u,
                            union_lock,
                            group_id=group_id,
                            part_areas=part_areas,
                            dual=bool(dual_nest),
                            hollow_weighted=True,
                            propose_stats=propose_stats,
                        )
                        _cg2_u, cc_n2_u = count_proposer_on_selection(
                            group_id, transform, cc_nest_u, pk_merged, "cluster_copy",
                            key_to_verts=key_to_verts,
                        )
                        a_cc_u = float(_sel_area(cc_nest_u, group_id, part_areas))
                        vf_cc_u = count_selected_in_free(
                            polys, cc_nest_u, free_poly,
                        )
                        lex_win_u = _lex_pick_better(
                            best=selected_nest,
                            cand=cc_nest_u,
                            group_id=group_id,
                            part_areas=part_areas,
                        )
                        if hybrid_compose_pick(
                            graph=graph,
                            lock=union_lock,
                            area_cand=a_cc_u,
                            area_orig=a_orig_u,
                            void_cand=int(vf_cc_u),
                            void_orig=int(vf_orig_u),
                            cc_n2=int(cc_n2_u),
                            lex_better=lex_win_u,
                            telem=pick_telem,
                            join_prefer=bool(void_scene_locks),
                            void_scene=bool(void_scene_locks),
                            count_cand=len(cc_nest_u),
                            count_orig=len(selected_nest),
                            motif_complete=True,
                            survive_mid=survive_mid_n,
                        ):
                            selected_nest = cc_nest_u
                            locked_motif = list(union_lock)
                            cc_pair_won = True
                            beamed_sigs.add(union_sig)
                            motif_beam_trials += 1
                            motif_beam_wins += 1
                            propose_stats["motif_union_hollow_win"] = 1
                            propose_stats["motif_lock_source"] = "union_hollow"
            if hollow_locks and not cc_pair_won:
                a_orig = float(_sel_area(selected_nest, group_id, part_areas))
                vf_orig = count_selected_in_free(
                    polys, selected_nest, free_poly,
                )
                for lock in hollow_locks:
                    sig = tuple(sorted(int(i) for i in lock))
                    if sig in beamed_sigs:
                        continue
                    if sig in beamed_tried and propose_stats is not None:
                        propose_stats["hollow_lock_retry_n"] = int(
                            propose_stats.get("hollow_lock_retry_n", 0) or 0
                        ) + 1
                    # G4: pin when lock already in MIS before any hollow re-nest.
                    pinned = pin_if_in_nest(
                        lock,
                        selected_nest,
                        graph,
                        propose_stats=propose_stats,
                        source=(
                            "join_in_nest" if join_lock_fallback else "hollow_in_nest"
                        ),
                    )
                    if pinned is not None:
                        locked_motif = pinned
                        cc_pair_won = True
                        beamed_sigs.add(sig)
                        motif_beam_trials += 1
                        motif_beam_wins += 1
                        break
                    score_use = list(scores)
                    if void_scene_locks and void_term > 0.0:
                        for i in lock:
                            ix = int(i)
                            if 0 <= ix < len(score_use):
                                score_use[ix] = float(score_use[ix]) + float(void_term)
                    cc_nest = _nest_with_locks(
                        graph,
                        score_use,
                        lock,
                        group_id=group_id,
                        part_areas=part_areas,
                        dual=bool(dual_nest),
                        hollow_weighted=True,
                        propose_stats=propose_stats,
                    )
                    _cg2, cc_n2 = count_proposer_on_selection(
                        group_id, transform, cc_nest, pk_merged, "cluster_copy",
                        key_to_verts=key_to_verts,
                    )
                    a_cc = float(_sel_area(cc_nest, group_id, part_areas))
                    vf_cc = count_selected_in_free(
                        polys, cc_nest, free_poly,
                    )
                    lex_win = _lex_pick_better(
                        best=selected_nest,
                        cand=cc_nest,
                        group_id=group_id,
                        part_areas=part_areas,
                    )
                    if hybrid_compose_pick(
                        graph=graph,
                        lock=lock,
                        area_cand=a_cc,
                        area_orig=a_orig,
                        void_cand=int(vf_cc),
                        void_orig=int(vf_orig),
                        cc_n2=int(cc_n2),
                        lex_better=lex_win,
                        telem=pick_telem,
                        join_prefer=bool(join_lock_fallback or void_scene_locks),
                        void_scene=bool(void_scene_locks),
                        count_cand=len(cc_nest),
                        count_orig=len(selected_nest),
                        motif_complete=True,
                        survive_mid=survive_mid_n,
                    ):
                        selected_nest = cc_nest
                        locked_motif = list(lock)
                        cc_pair_won = True
                        beamed_sigs.add(sig)
                        motif_beam_trials += 1
                        motif_beam_wins += 1
                        if void_scene_locks and score_use is not scores:
                            scores[:] = score_use
                        if propose_stats is not None:
                            propose_stats.update(pick_telem)
                            propose_stats["cluster_copy_pair_lock"] = 1
                            propose_stats["cluster_copy_nest_n"] = int(cc_n2)
                            propose_stats["compose_motif_hold"] = 1
                            propose_stats["motif_lock_source"] = (
                                "hybrid_void_scene"
                                if void_scene_locks
                                else ("hybrid_join" if join_lock_fallback else "hybrid_pick")
                            )
                        break
                    beamed_sigs.add(sig)
                    motif_beam_trials += 1
                if propose_stats is not None and pick_telem:
                    for k, v in pick_telem.items():
                        if k.startswith("hybrid_pick_"):
                            propose_stats[k] = int(propose_stats.get(k, 0) or 0) + int(v)
                if not cc_pair_won and dg is not None:
                    for lock in motif_join_lock_sets(dg, graph, max_locks=4):
                        pinned = pin_if_in_nest(
                            lock,
                            selected_nest,
                            graph,
                            propose_stats=propose_stats,
                            source="join_in_nest",
                        )
                        if pinned is not None:
                            locked_motif = pinned
                            cc_pair_won = True
                            break
                if not cc_pair_won:
                    # D2: one void-pole Scene-clear cc pair before Q377 unlocked.
                    if (
                        int(cc_g) >= 2
                        and int(cc_n) == 0
                        and candidate_geoms is not None
                    ):
                        cc_pool = cluster_copy_lock_pool(
                            group_id,
                            transform,
                            pk_merged,
                            merged_cohorts,
                            key_to_ix,
                        )
                        pole_pt = getattr(free_info, "target_pt", None)
                        pole_pairs = scene_pair_locks_from_indices(
                            graph=graph,
                            indices=cc_pool,
                            candidate_geoms=candidate_geoms,
                            void_geoms=void_geoms_list,
                            packed_geoms=packed_geoms,
                            min_dist=float(min_dist),
                            scores=scores,
                            max_pairs=1,
                            pole=pole_pt,
                            polys=candidate_geoms,
                        )
                        if propose_stats is not None and pole_pairs:
                            propose_stats["hollow_void_pole_pair_try"] = 1
                        for lock in pole_pairs:
                            score_use = list(scores)
                            if void_scene_locks and void_term > 0.0:
                                for i in lock:
                                    ix = int(i)
                                    if 0 <= ix < len(score_use):
                                        score_use[ix] = float(score_use[ix]) + float(
                                            void_term
                                        )
                            cc_nest = _nest_with_locks(
                                graph,
                                score_use,
                                lock,
                                group_id=group_id,
                                part_areas=part_areas,
                                dual=bool(dual_nest),
                                hollow_weighted=True,
                                propose_stats=propose_stats,
                            )
                            _cg2, cc_n2 = count_proposer_on_selection(
                                group_id,
                                transform,
                                cc_nest,
                                pk_merged,
                                "cluster_copy",
                                key_to_verts=key_to_verts,
                            )
                            a_cc = float(_sel_area(cc_nest, group_id, part_areas))
                            vf_cc = count_selected_in_free(
                                polys, cc_nest, free_poly,
                            )
                            lex_win = _lex_pick_better(
                                best=selected_nest,
                                cand=cc_nest,
                                group_id=group_id,
                                part_areas=part_areas,
                            )
                            pole_telem: dict = {}
                            if hybrid_compose_pick(
                                graph=graph,
                                lock=lock,
                                area_cand=a_cc,
                                area_orig=a_orig,
                                void_cand=int(vf_cc),
                                void_orig=int(vf_orig),
                                cc_n2=int(cc_n2),
                                lex_better=lex_win,
                                telem=pole_telem,
                                join_prefer=True,
                                void_scene=True,
                                count_cand=len(cc_nest),
                                count_orig=len(selected_nest),
                                motif_complete=True,
                                survive_mid=survive_mid_n,
                            ):
                                selected_nest = cc_nest
                                locked_motif = list(lock)
                                cc_pair_won = True
                                if propose_stats is not None:
                                    propose_stats.update(pole_telem)
                                    propose_stats["hollow_void_pole_pair_win"] = 1
                                    propose_stats["cluster_copy_pair_lock"] = 1
                                    propose_stats["cluster_copy_nest_n"] = int(cc_n2)
                                    propose_stats["motif_lock_source"] = "void_pole_pair"
                                break
                # Q377: when pick=0 on hollow, unlocked re-nest @ 0.88× + void rise.
                if not cc_pair_won:
                    a_orig = float(_sel_area(selected_nest, group_id, part_areas))
                    vf_orig = count_selected_in_free(
                        polys, selected_nest, free_poly,
                    )
                    pick_wins = int(pick_telem.get("hybrid_pick_wins", 0) or 0)
                    cc_keys = pk_merged.get("cluster_copy") or set()
                    emit_scores = list(scores)
                    motif_w = float(getattr(cfg.propose, "motif_score_boost", 0.0) or 0.0)
                    n_steer = hollow_cc_score_steer(
                        emit_scores,
                        transform,
                        cc_keys,
                        motif_weight=motif_w,
                        void_term=float(void_term),
                    )
                    if n_steer > 0 or pick_wins == 0:
                        score_use = emit_scores if n_steer > 0 else scores
                        cc_nest = _nest_with_locks(
                            graph,
                            score_use,
                            [],
                            group_id=group_id,
                            part_areas=part_areas,
                            dual=bool(dual_nest),
                        )
                        if not _packing_independent(cc_nest, graph):
                            cc_nest = []
                        _cg2, cc_n2 = count_proposer_on_selection(
                            group_id, transform, cc_nest, pk_merged, "cluster_copy",
                            key_to_verts=key_to_verts,
                        ) if cc_nest else (0, 0)
                        a_cc = float(_sel_area(cc_nest, group_id, part_areas)) if cc_nest else 0.0
                        vf_cc = count_selected_in_free(
                            polys, cc_nest, free_poly,
                        ) if cc_nest else 0
                        void_rise = int(vf_cc) > int(vf_orig)
                        lex_ok = bool(cc_nest) and lex_count_area_better(
                            old_count=len(selected_nest),
                            old_area=a_orig,
                            new_count=len(cc_nest),
                            new_area=a_cc,
                        )
                        # Q377: unlocked void arms void soft floor in hybrid_compose_pick.
                        unlock_telem: dict = {}
                        accept_unlock = bool(cc_nest) and hybrid_compose_pick(
                            graph=graph,
                            lock=[],
                            lock_len=0,
                            unlocked_void=bool(pick_wins == 0 and void_rise),
                            area_cand=a_cc,
                            area_orig=a_orig,
                            void_cand=int(vf_cc),
                            void_orig=int(vf_orig),
                            cc_n2=int(cc_n2),
                            lex_better=lex_ok,
                            telem=unlock_telem,
                        )
                        if accept_unlock:
                            selected_nest = cc_nest
                            if n_steer > 0:
                                scores[:] = emit_scores
                            if propose_stats is not None:
                                propose_stats.update(unlock_telem)
                                propose_stats["cluster_copy_nest_retry"] = 1
                                propose_stats["cluster_copy_nest_n"] = int(cc_n2)
                                propose_stats["hollow_void_bridge"] = int(
                                    pick_wins == 0 and void_rise
                                )
                                if n_steer > 0:
                                    propose_stats["motif_packing_score_boost_n"] = int(
                                        propose_stats.get("motif_packing_score_boost_n", 0) or 0
                                    ) + int(n_steer)
                            # Pin MotifJoin / Scene hollow on unlocked nest.
                            if not locked_motif:
                                if dg is not None:
                                    for lock in motif_join_lock_sets(
                                        dg, graph, max_locks=4,
                                    ):
                                        pinned = pin_if_in_nest(
                                            lock,
                                            selected_nest,
                                            graph,
                                            propose_stats=propose_stats,
                                            source="join_after_unlock",
                                        )
                                        if pinned is not None:
                                            locked_motif = pinned
                                            break
                                if not locked_motif and void_scene_locks:
                                    for lock in hollow_locks:
                                        pinned = pin_if_in_nest(
                                            lock,
                                            selected_nest,
                                            graph,
                                            propose_stats=propose_stats,
                                            source="void_scene_in_nest",
                                        )
                                        if pinned is not None:
                                            locked_motif = pinned
                                            break

    # Beam void-core MIS before incumbent hold so fat-basin void packs can
    # survive S0 via the same void_override path (one prefer helper).
    if free_predicate is not None:
        interior_m = float(min_dist) * 0.25
        core_stats: dict = {}
        void_seed = (
            list(locked_motif)
            if graph_to_nest_hollow and locked_motif
            else None
        )
        void_first = void_core_then_rim(
            graph,
            polys,
            free_poly,
            scores,
            interior_margin=interior_m,
            stats_out=core_stats,
            predicate=free_predicate,
            seed_core=void_seed,
        )
        if not void_first and interior_m > 1e-12:
            void_first = void_core_then_rim(
                graph,
                polys,
                free_poly,
                scores,
                interior_margin=0.0,
                stats_out=core_stats,
                predicate=free_predicate.with_margin(0.0),
                seed_core=void_seed,
            )
        if propose_stats is not None:
            propose_stats.update(core_stats)
        take_void_core = False
        pred0 = free_predicate.with_margin(0.0)
        if void_first:
            vf_void = count_selected_in_free(
                polys, void_first, free_poly, predicate=pred0,
            )
            rim_void = count_selected_in_free(
                polys, selected_nest, free_poly, predicate=pred0,
            )
            vf_area = float(_sel_area(void_first, group_id, part_areas))
            rim_area = float(_sel_area(selected_nest, group_id, part_areas))
            if graph_to_nest_hollow and vf_void > rim_void and (
                vf_area + 1e-12 >= 0.87 * rim_area
                or (vf_void >= rim_void + 5 and vf_area + 1e-12 >= 0.84 * rim_area)
            ):
                take_void_core = True
            elif prefer_void_core_selection(
                rim_sel=selected_nest,
                void_sel=void_first,
                polys=polys,
                free_poly=free_poly,
                group_id=group_id,
                part_areas=part_areas,
            ):
                take_void_core = True
        if take_void_core:
            selected_nest = list(void_first)
            if propose_stats is not None:
                propose_stats["void_core_accepted"] = 1
                propose_stats["void_core_fat_free"] = int(
                    free_basin_is_fat(free_poly, part_areas)
                )
                propose_stats["fits_part"] = int(
                    bool(getattr(free_info, "fits_part", True))
                )
                propose_stats["fit_in_r"] = float(
                    getattr(free_info, "fit_in_r", 0.0) or 0.0
                )
                propose_stats["fit_need_r"] = float(
                    getattr(free_info, "fit_need_r", 0.0) or 0.0
                )
                propose_stats["fit_need_w"] = float(
                    getattr(free_info, "fit_need_w", 0.0) or 0.0
                )
        elif propose_stats is not None:
            propose_stats["void_core_accepted"] = 0
            propose_stats["void_core_fat_free"] = int(
                free_basin_is_fat(free_poly, part_areas)
            )
            propose_stats["fits_part"] = int(
                bool(getattr(free_info, "fits_part", True))
            )
            propose_stats["fit_in_r"] = float(
                getattr(free_info, "fit_in_r", 0.0) or 0.0
            )
            propose_stats["fit_need_r"] = float(
                getattr(free_info, "fit_need_r", 0.0) or 0.0
            )
            propose_stats["fit_need_w"] = float(
                getattr(free_info, "fit_need_w", 0.0) or 0.0
            )

    # incumbent mapped before beam (F1 pin-new gate); reuse for hold.
    incumbent_hold = 0
    void_override_flag = 0
    if propose_stats is not None:
        propose_stats["incumbent_mapped"] = int(len(incumbent))
        if free_info is not None:
            propose_stats["fits_part"] = int(
                bool(getattr(free_info, "fits_part", True))
            )
            propose_stats["fit_in_r"] = float(
                getattr(free_info, "fit_in_r", 0.0) or 0.0
            )
            propose_stats["fit_need_r"] = float(
                getattr(free_info, "fit_need_r", 0.0) or 0.0
            )
            propose_stats["fit_need_w"] = float(
                getattr(free_info, "fit_need_w", 0.0) or 0.0
            )
    if incumbent and not _lex_pick_better(
        best=incumbent,
        cand=selected_nest,
        group_id=group_id,
        part_areas=part_areas,
    ):
        # Soft void override when MIS already fills free with near area parity.
        void_override = False
        if (
            free_info is not None
            and is_large_void(free_info)
            and free_poly is not None
            and not getattr(free_poly, "is_empty", True)
            and len(incumbent) > 0
        ):
            pred0 = free_predicate.with_margin(0.0) if free_predicate else None
            void_cand = count_selected_in_free(
                polys, selected_nest, free_poly, predicate=pred0,
            )
            void_inc = count_selected_in_free(
                polys, incumbent, free_poly, predicate=pred0,
            )
            void_gain = int(void_cand) - int(void_inc)
            cand_area = float(_sel_area(selected_nest, group_id, part_areas))
            inc_area = float(_sel_area(incumbent, group_id, part_areas))
            fat_free = free_basin_is_fat(free_poly, part_areas)
            fits_part = bool(getattr(free_info, "fits_part", True))
            if void_inc <= 2 and void_gain >= 8:
                area_ok = cand_area + 1e-12 >= (0.88 if fat_free else 0.93) * inc_area
                count_ok = len(selected_nest) >= int(0.75 * len(incumbent))
            else:
                area_floor = 0.90 if fat_free else 0.97
                area_ok = cand_area + 1e-12 >= area_floor * inc_area
                count_ok = len(selected_nest) >= int(0.9 * len(incumbent))
                if (
                    not count_ok
                    and area_ok
                    and void_gain >= 3
                    and len(selected_nest) >= int(0.85 * len(incumbent))
                ):
                    count_ok = True
            # P: fits_part telem only for override until D1 (fat/core fits gate dumped Δ).
            _ = fits_part
            void_override = bool(void_gain > 0 and area_ok and count_ok)
            # Fat basin / void-core beam: skip hold so rim incumbent does not
            # restore a hollow pack after void-first MIS.
            if (
                not void_override
                and fat_free
                and void_gain >= 5
                and cand_area + 1e-12 >= 0.85 * inc_area
            ):
                void_override = True
            if (
                not void_override
                and int((propose_stats or {}).get("void_core_accepted", 0) or 0) > 0
                and void_gain >= 1
                and cand_area + 1e-12 >= 0.92 * inc_area
            ):
                void_override = True
            if void_override:
                high_void_gain = int(void_gain) >= 8
                drop_allow = 0.10 if fat_free else (
                    0.08 if (void_inc <= 2 and void_gain >= 8) else (
                        0.06 if void_gain >= 3 else 0.02
                    )
                )
                # L1: high void_gain already passed area_ok at ~0.88 — allow that
                # dip through S1 (accidental N2 rebuild was ~0.12 relative).
                if high_void_gain:
                    drop_allow = max(float(drop_allow), 0.12)
                # S1: rim-saturated / high outline — cap drop so override cannot
                # dump ≥~10pp absolute coverage (one gate, same outline check).
                rim_hi = float(
                    (propose_stats or {}).get("rim_progress", 0.0) or 0.0
                ) >= 0.9
                try:
                    nest_polys = [
                        polys[i] for i in selected_nest if 0 <= int(i) < len(polys)
                    ]
                    inc_polys = [
                        polys[i] for i in incumbent if 0 <= int(i) < len(polys)
                    ]
                    nest_pack = (
                        [candidate_geoms[i] for i in selected_nest
                         if candidate_geoms is not None and 0 <= int(i) < len(candidate_geoms)]
                        if candidate_geoms is not None else None
                    )
                    inc_pack = (
                        [candidate_geoms[i] for i in incumbent
                         if candidate_geoms is not None and 0 <= int(i) < len(candidate_geoms)]
                        if candidate_geoms is not None else None
                    )
                    cov_cand = float(outline_coverage_ratio(
                        nest_polys, outline, float(min_dist), pack_geoms=nest_pack,
                    ))
                    cov_inc = float(outline_coverage_ratio(
                        inc_polys, outline, float(min_dist), pack_geoms=inc_pack,
                    ))
                    rim_or_outline = bool(rim_hi or cov_inc >= 0.25)
                    if rim_or_outline and not high_void_gain:
                        drop_allow = min(float(drop_allow), 0.03)
                    elif rim_or_outline and high_void_gain:
                        if propose_stats is not None:
                            propose_stats["void_override_rim_relax"] = 1
                    if cov_cand + 1e-9 < cov_inc - drop_allow:
                        void_override = False
                        if rim_or_outline and propose_stats is not None:
                            propose_stats["void_override_area_cap"] = 1
                    # Absolute area coverage (outline can rise while area crashes).
                    if (
                        void_override
                        and rim_or_outline
                        and cand_area + 1e-12 < (1.0 - drop_allow) * inc_area
                    ):
                        void_override = False
                        if propose_stats is not None:
                            propose_stats["void_override_area_cap"] = 1
                except Exception:
                    pass
            if void_override:
                void_override_flag = 1
                if int((propose_stats or {}).get("void_override_rim_relax", 0) or 0) > 0:
                    if propose_stats is not None:
                        propose_stats["incumbent_release"] = 1
            else:
                # Q342: hollow + plateau + large_void — area near-tie + void gain.
                hollow_miss = bool((propose_stats or {}).get("hollow_miss", False))
                on_plateau = bool((propose_stats or {}).get("on_plateau", False))
                if (
                    (hollow_miss or graph_to_nest_hollow)
                    and on_plateau
                    and void_gain > 0
                    and cand_area + 1e-12 >= 0.99 * inc_area
                ):
                    void_override = True
                    void_override_flag = 1
            hollow_escape_set = False
            if (
                not void_override
                and graph_to_nest_hollow
                and void_gain >= 1
            ):
                # S2: extreme hollow (nest≪graph) — early mild escape at 0.95×
                # instead of late 0.82 crash; rim-high also uses 0.95×.
                n_void_g = int((propose_stats or {}).get("graph_void_n", 0) or 0)
                extreme_hollow = (
                    n_void_g > 0
                    and float(nest_void_ratio) <= 0.10
                )
                if extreme_hollow:
                    hollow_floor = 0.95
                    hollow_count = 0.85
                else:
                    hollow_floor = 0.82 if void_gain >= 5 else 0.86
                    hollow_count = 0.70
                if (
                    cand_area + 1e-12 >= hollow_floor * inc_area
                    and len(selected_nest) >= int(hollow_count * len(incumbent))
                ):
                    void_override = True
                    void_override_flag = 1
                    hollow_escape_set = True
                    if propose_stats is not None and extreme_hollow:
                        propose_stats["hollow_escape_strict"] = 1
            # D2b/G5: Motif locks soft-escape sterile rim hold (sticky compose).
            # When prior compose_sz≥2, deepen escape (looser area floor).
            motif_lock_n = len(locked_motif) if locked_motif else 0
            prior_compose_sz = int(
                (propose_stats or {}).get("motif_compose_accepted_size", 0) or 0
            )
            escape_area = 0.80 if prior_compose_sz >= 2 else 0.84
            escape_count = 0.70 if prior_compose_sz >= 2 else 0.75
            if (
                not void_override
                and motif_lock_n >= 2
                and void_gain >= 1
                and cand_area + 1e-12 >= escape_area * inc_area
                and len(selected_nest) >= int(escape_count * len(incumbent))
            ):
                void_override = True
                void_override_flag = 1
                hollow_escape_set = True
                if propose_stats is not None:
                    propose_stats["motif_lock_void_escape"] = 1
                    if prior_compose_sz >= 2:
                        propose_stats["motif_lock_void_escape_deep"] = 1
            # S2: area absolute cap only on hollow/motif escape (primary path
            # already passed S1 drop_allow — do not double-reject).
            if hollow_escape_set and void_override:
                rim_hi_cap = float(
                    (propose_stats or {}).get("rim_progress", 0.0) or 0.0
                ) >= 0.9
                if (
                    rim_hi_cap
                    and cand_area + 1e-12 < 0.97 * inc_area
                ):
                    void_override = False
                    void_override_flag = 0
                    if propose_stats is not None:
                        propose_stats["void_override_area_cap"] = 1
                        propose_stats["hollow_escape_area_reject"] = 1
            if not void_override:
                # Q187/Q198: motif soft override — key-hit fraction (not MotifBase GCI).
                # Q199: if incumbent has 0 key-hit (stringy rim), allow cand with dens>0.
                # Q220/Q221: must also pass void_override coverage drop_allow (OR accept).
                motif_override = False
                if bool(getattr(cfg.propose, "enable_inward_bridge", True)):
                    motif_keys_map = resolve_motif_keys(
                        propose_stats,
                        densify=(propose_stats or {}).get("densify_stats"),
                    )
                    motif_key_set: set = set()
                    for raw_set in motif_keys_map.values():
                        for raw in raw_set or ():
                            motif_key_set.add(
                                tuple(raw) if not isinstance(raw, tuple) else raw
                            )
                    if motif_key_set and transform is not None:
                        dens_cand = _motif_key_density(
                            selected_nest, transform, motif_key_set,
                        )
                        dens_inc = _motif_key_density(
                            incumbent, transform, motif_key_set,
                        )
                        count_ok = len(selected_nest) >= len(incumbent)
                        if count_ok and (
                            dens_cand > dens_inc + 1e-12
                            or (dens_inc <= 1e-12 and dens_cand > 1e-12)
                        ):
                            motif_override = True
                            drop_allow = 0.10 if fat_free else (
                                0.08 if (void_inc <= 2 and void_gain >= 8) else (
                                    0.06 if void_gain >= 3 else 0.02
                                )
                            )
                            try:
                                cov_cand = float(outline_coverage_ratio(
                                    [
                                        polys[i] for i in selected_nest
                                        if 0 <= int(i) < len(polys)
                                    ],
                                    outline,
                                    float(min_dist),
                                ))
                                cov_inc = float(outline_coverage_ratio(
                                    [
                                        polys[i] for i in incumbent
                                        if 0 <= int(i) < len(polys)
                                    ],
                                    outline,
                                    float(min_dist),
                                ))
                                if cov_cand + 1e-9 < cov_inc - drop_allow:
                                    motif_override = False
                            except Exception:
                                motif_override = False
                if motif_override:
                    void_override_flag = 1
                    if propose_stats is not None:
                        propose_stats["motif_override"] = 1
                else:
                    selected_nest = list(incumbent)
                    if (
                        int((propose_stats or {}).get("motif_sequential_full", 0) or 0) <= 0
                        and not int((propose_stats or {}).get("cluster_copy_pair_lock", 0) or 0)
                        and not locked_motif
                    ):
                        locked_motif = []
                    elif locked_motif:
                        if propose_stats is not None:
                            propose_stats["compose_motif_hold"] = 1
                    incumbent_hold = 1
                    if propose_stats is not None:
                        propose_stats["motif_override"] = 0
    # F1: prefer Scene cohort with ≥1 non-incumbent (sticky lock_new fuel).
    prefer_cohort: list[int] = []
    cohort_cands: list[list[int]] = []
    if locked_motif and len(locked_motif) >= 2:
        cohort_cands.append([int(i) for i in locked_motif])
    if propose_stats is not None:
        union_raw = propose_stats.get("motif_union_lock_idxs")
        if isinstance(union_raw, (list, tuple)) and len(union_raw) >= 2:
            cohort_cands.append([int(i) for i in union_raw])
    for ls in lock_sets:
        if ls and len(ls) >= 2:
            cohort_cands.append([int(i) for i in ls])
    for cand in cohort_cands:
        n_new = sum(1 for i in cand if int(i) not in inc_set)
        if n_new >= 1 or not inc_set:
            prefer_cohort = cand
            break
    if not prefer_cohort and cohort_cands:
        prefer_cohort = cohort_cands[0]
    # F1 late: inject packing-clear cohort members onto held base (full re-nest
    # was reject=1 — lock conflicts drop count). Q374: only full cohort pins.
    if prefer_cohort and len(prefer_cohort) >= 2:
        if propose_stats is not None:
            propose_stats["hold_cohort_try"] = int(
                propose_stats.get("hold_cohort_try", 0) or 0
            ) + 1
        pinned = pin_if_in_nest(
            prefer_cohort,
            selected_nest,
            graph,
            propose_stats=propose_stats,
            source="hold_cohort_pin",
        )
        lock_new_pin = (
            sum(1 for i in pinned if int(i) not in inc_set) if pinned else 0
        )
        if pinned is not None and (lock_new_pin >= 1 or not inc_set):
            locked_motif = list(pinned)
            if propose_stats is not None:
                propose_stats["hold_cohort_pin"] = 1
        else:
            trial = list(selected_nest)
            trial_set = {int(i) for i in trial}
            collisions = getattr(graph, "collisions", None) if graph is not None else None
            added = 0
            for i in prefer_cohort:
                ii = int(i)
                if ii in trial_set or ii < 0:
                    continue
                if collisions is not None:
                    if ii >= len(collisions):
                        continue
                    if any(int(u) in trial_set for u in collisions[ii]):
                        continue
                trial.append(ii)
                trial_set.add(ii)
                added += 1
            cohort_ok = set(int(i) for i in prefer_cohort) <= trial_set
            lock_new_inj = sum(1 for i in prefer_cohort if int(i) not in inc_set)
            realized = False
            if (
                added >= 1
                and cohort_ok
                and (lock_new_inj >= 1 or not inc_set)
                and _packing_independent(prefer_cohort, graph)
            ):
                selected_nest = trial
                locked_motif = list(prefer_cohort)
                realized = True
                if propose_stats is not None:
                    propose_stats["hold_cohort_nest"] = 1
                    propose_stats["hold_cohort_inject"] = int(added)
                    propose_stats["motif_lock_source"] = "hold_cohort_inject"
                    propose_stats["compose_motif_hold"] = 1
                    propose_stats["refine_skip_motif_lock"] = 1
            elif (
                (lock_new_inj >= 1 or not inc_set)
                and collisions is not None
                and int((propose_stats or {}).get("f1_sticky_spent", 0) or 0) <= 0
                # Defer sticky to near-last leaf so early late-iters keep Δ path.
                and (
                    bool((propose_stats or {}).get("near_last", False))
                    or bool((propose_stats or {}).get("is_last_leaf", False))
                )
            ):
                # Clear colliding plugs (not in cohort) then inject — colonize-style.
                # Once-per-session via f1_sticky_spent (build_graph pack_cache).
                cohort_set = {int(i) for i in prefer_cohort}
                plug_trial = list(selected_nest)
                plug_set = {int(i) for i in plug_trial}
                a_orig = float(_sel_area(selected_nest, group_id, part_areas))
                plugs_dropped = 0
                for i in prefer_cohort:
                    ii = int(i)
                    if ii in plug_set or ii < 0 or ii >= len(collisions):
                        continue
                    plugs = [
                        int(u)
                        for u in collisions[ii]
                        if int(u) in plug_set and int(u) not in cohort_set
                    ]
                    if not plugs and any(int(u) in plug_set for u in collisions[ii]):
                        continue
                    drop_set = set(plugs)
                    cand = [x for x in plug_trial if int(x) not in drop_set]
                    cand_set = {int(x) for x in cand}
                    if any(int(u) in cand_set for u in collisions[ii]):
                        continue
                    cand.append(ii)
                    a_cand = float(_sel_area(cand, group_id, part_areas))
                    # Allow drop ≤ plugs when adding lock member; area ≥0.90×.
                    # refine_skip_motif_lock avoids refine 1.05× tax on sticky.
                    if len(cand) < len(selected_nest) - max(len(plugs), 1) + 1:
                        continue
                    if a_cand + 1e-12 < 0.90 * a_orig:
                        continue
                    plug_trial = cand
                    plug_set = {int(x) for x in plug_trial}
                    plugs_dropped += len(plugs)
                cohort_in = cohort_set <= plug_set
                a_final = float(_sel_area(plug_trial, group_id, part_areas))
                if (
                    cohort_in
                    and plugs_dropped + added >= 1
                    and a_final + 1e-12 >= 0.90 * a_orig
                    and _packing_independent(prefer_cohort, graph)
                ):
                    selected_nest = plug_trial
                    locked_motif = list(prefer_cohort)
                    realized = True
                    if propose_stats is not None:
                        propose_stats["hold_cohort_nest"] = 1
                        propose_stats["hold_cohort_plug"] = int(plugs_dropped)
                        propose_stats["motif_lock_source"] = "hold_cohort_plug"
                        propose_stats["compose_motif_hold"] = 1
                        # Sticky for consumers; skip refine lock tax (F1).
                        propose_stats["refine_skip_motif_lock"] = 1
                        propose_stats["f1_sticky_spent"] = 1
            if not realized and propose_stats is not None:
                propose_stats["hold_cohort_reject"] = int(
                    propose_stats.get("hold_cohort_reject", 0) or 0
                ) + 1
                propose_stats["hold_cohort_add"] = int(added)
                propose_stats["hold_cohort_in"] = int(bool(cohort_ok))
                propose_stats["hold_cohort_new"] = int(lock_new_inj)
    # One colonize walk onto the held/MIS base (rim density + void pins).
    if (
        free_predicate is not None
        and free_poly is not None
        and not getattr(free_poly, "is_empty", True)
    ):
        interior_m = float(min_dist) * 0.25
        on_plateau_void_col = bool((propose_stats or {}).get("on_plateau", False)) and (
            free_info is not None and is_large_void(free_info)
        )
        # Q344: plateau + large_void colonize margin 1 (margin 0 on hollow hurt area).
        if on_plateau_void_col:
            interior_m = min(1.0, float(min_dist))
        void_base = count_selected_in_free(
            polys, selected_nest, free_poly, interior_margin=interior_m,
            predicate=free_predicate,
        )
        n_void_graph = count_graph_in_free(
            polys, free_poly, interior_margin=interior_m,
            predicate=free_predicate,
        )
        use_margin = interior_m
        pred_use = free_predicate
        if n_void_graph <= void_base:
            pred_zero = free_predicate.with_margin(0.0)
            void_base = count_selected_in_free(
                polys, selected_nest, free_poly, predicate=pred_zero,
            )
            n_void_graph = count_graph_in_free(
                polys, free_poly, predicate=pred_zero,
            )
            use_margin = 0.0
            pred_use = pred_zero
        if n_void_graph > void_base:
            colonize_stats: dict = {}
            rim_hi = float(
                (propose_stats or {}).get("rim_progress", 0.0) or 0.0
            ) >= 0.95
            colonized = colonize_void_onto_base(
                graph,
                selected_nest,
                polys,
                free_poly,
                scores,
                stats_out=colonize_stats,
                interior_margin=use_margin,
                max_rim_drop=20,
                group_id=group_id,
                part_areas=part_areas,
                predicate=pred_use,
                prefer_core=rim_hi,
                prefer_idxs=prefer_cohort or None,
            )
            if propose_stats is not None:
                propose_stats.update(colonize_stats)
            pinned_n = int(colonize_stats.get("colonize_pinned", 0) or 0)
            if pinned_n > 0 or len(colonized) != len(selected_nest):
                # Q375: colonize accept via lex only (no flat-area part inflate).
                if lex_count_area_better(
                    old_count=len(selected_nest),
                    old_area=float(_sel_area(selected_nest, group_id, part_areas)),
                    new_count=len(colonized),
                    new_area=float(_sel_area(colonized, group_id, part_areas)),
                ):
                    selected_nest = colonized
                    # Q374: do not union generic colonize pins into motif_locked.
                elif propose_stats is not None:
                    propose_stats["colonize_area_reject"] = 1
            # F1: after colonize, pin full Scene cohort if ⊆ nest (sticky lock).
            pin_tries: list[Sequence[int]] = []
            if prefer_cohort and len(prefer_cohort) >= 2:
                pin_tries.append(prefer_cohort)
            for ls in lock_sets:
                if ls and len(ls) >= 2:
                    pin_tries.append(ls)
            for cand_lock in pin_tries:
                pinned = pin_if_in_nest(
                    cand_lock,
                    selected_nest,
                    graph,
                    propose_stats=propose_stats,
                    source="colonize_cohort",
                )
                if pinned is None:
                    continue
                lock_new_c = sum(1 for i in pinned if int(i) not in inc_set)
                if lock_new_c < 1 and inc_set:
                    continue
                locked_motif = list(pinned)
                if propose_stats is not None:
                    propose_stats["colonize_cohort_pin"] = 1
                    propose_stats["refine_skip_motif_lock"] = 1
                break
        elif propose_stats is not None and on_plateau_void_col:
            propose_stats["colonize_skipped"] = int(
                propose_stats.get("colonize_skipped", 0) or 0
            ) + 1
    if propose_stats is not None:
        propose_stats["incumbent_hold"] = int(incumbent_hold)
        propose_stats["void_override"] = int(void_override_flag)
        # F1 hygiene: sticky lock only if ⊆ selected and lock_new_n >= 1.
        sel_set = {int(i) for i in selected_nest}
        if locked_motif:
            lock_idxs = [int(i) for i in locked_motif if int(i) >= 0]
            if len(lock_idxs) < 2 or not set(lock_idxs) <= sel_set:
                locked_motif = []
            else:
                _record_lock_incumbent_split(
                    propose_stats, locked_motif, incumbent=incumbent,
                )
                if int(propose_stats.get("lock_new_n", 0) or 0) < 1:
                    # Letter D: hollow + wang agree + seq_full → keep Scene-clear
                    # locks even when all members were already incumbent (lock_new=0).
                    hollow_keep = (
                        int(propose_stats.get("graph_to_nest_hollow", 0) or 0) > 0
                        and int(propose_stats.get("wang_edge_agree", 0) or 0) > 0
                        and int(
                            propose_stats.get("motif_sequential_full", 0) or 0
                        )
                        > 0
                    )
                    # M1: seq_full Scene-clear sticky — same hygiene keep without
                    # requiring hollow/wang (seed0 pick wins were cleared here).
                    seq_keep = (
                        int(propose_stats.get("motif_sequential_full", 0) or 0) > 0
                        and len(lock_idxs) >= 2
                    )
                    if hollow_keep:
                        propose_stats["hollow_agree_lock_keep"] = 1
                    elif seq_keep:
                        propose_stats["seq_full_lock_keep"] = 1
                    else:
                        locked_motif = []
                        propose_stats["lock_new_n"] = 0
                        propose_stats["lock_inc_n"] = 0
        if not locked_motif:
            propose_stats["lock_new_n"] = 0
            propose_stats["lock_inc_n"] = 0
        else:
            _record_lock_incumbent_split(
                propose_stats, locked_motif, incumbent=incumbent,
            )
        propose_stats["motif_locked"] = list(locked_motif)
        compose_sz = len(locked_motif)
        propose_stats["motif_compose_accepted_size"] = int(compose_sz)
        propose_stats["cache_key_lock_fp"] = cheap_lock_fingerprint(locked_motif)
        propose_stats["lock_n_compose"] = int(compose_sz)
        propose_stats["refine_lock_n"] = int(compose_sz)
        propose_stats["motif_beam_sets"] = int(len(lock_sets))
        propose_stats["motif_beam_trials"] = int(motif_beam_trials)
        propose_stats["motif_beam_wins"] = int(motif_beam_wins)
        propose_stats["uh_beam_unlocked"] = int(beam_unlocked)
        propose_stats["compose_beam_unlocked"] = int(beam_unlocked)

    if (
        not first_pass
        and bool(getattr(cfg.propose, "enable_block_replace", True))
        and locked_motif
    ):
        # F3: sticky + beam lock_sets → motif_cohorts (PLACE_COHORT). Fringe B
        # is 3a-local only (agent merge dumped early).
        for li, ls in enumerate(lock_sets or ()):
            if ls and len(ls) >= 2:
                ensure_locked_motif_cohort(
                    propose_stats,
                    ls,
                    group_id,
                    transform,
                    motif_id=-10 - int(li),
                )
        ensure_locked_motif_cohort(
            propose_stats, locked_motif, group_id, transform, motif_id=-2
        )
        cohorts_3a = list((propose_stats or {}).get("motif_cohorts") or [])
        fringe_ps: dict = {}
        ensure_fringe_swap_cohort(
            fringe_ps,
            locked_motif,
            selected_nest,
            graph,
            group_id,
            transform,
        )
        if fringe_ps.get("motif_cohorts"):
            cohorts_3a = list(cohorts_3a) + list(fringe_ps["motif_cohorts"])
            if propose_stats is not None:
                propose_stats["fringe_swap_cohort_n"] = int(
                    fringe_ps.get("sticky_lock_cohort_n", 0) or 0
                )
        void_geoms_swap = void_geoms_list
        selected_nest, locked_motif, swap_telem = try_block_cohort_swap(
            graph=graph,
            scores=scores,
            selected=selected_nest,
            locked_motif=locked_motif,
            cohorts=cohorts_3a,
            candidate_geoms=candidate_geoms,
            void_geoms=void_geoms_swap,
            group_id=group_id,
            transform=transform,
            part_areas=part_areas,
            min_dist=float(min_dist),
        )
        boost_hits = dict(boost_hits)
        boost_hits["block_cohort_accepted"] = int(swap_telem.get("block_cohort_accepted", 0))
        if propose_stats is not None:
            propose_stats.update(swap_telem)
            propose_stats["motif_locked"] = list(locked_motif)
            compose_sz = len(locked_motif)
            propose_stats["motif_compose_accepted_size"] = int(compose_sz)
            propose_stats["cache_key_lock_fp"] = cheap_lock_fingerprint(locked_motif)
            propose_stats["lock_n_compose"] = int(compose_sz)
            propose_stats["refine_lock_n"] = int(compose_sz)
            _record_lock_incumbent_split(
                propose_stats, locked_motif, incumbent=incumbent,
            )
            if int(swap_telem.get("block_cohort_accepted", 0) or 0) > 0:
                propose_stats["motif_lock_source"] = str(
                    propose_stats.get("motif_lock_source") or ""
                ) + "+block_swap"


    refine_scores = list(scores)
    # Q175 exception: first-pass border boost is refine-only rim bias (nest already ran).
    if (
        first_pass
        and should_use_border_focus(Polygon(), cfg.propose)
        and not is_large_void(free_info)
        and geom_w <= 0.0  # G22: skip border boost when selection geom on
    ):
        boost_border_scores(
            polys, refine_scores, outline, min_dist,
            weight=cfg.propose.border_selection_score_boost,
        )

    return ComposedSelection(
        scores=scores,
        refine_scores=refine_scores,
        selected_nest=selected_nest,
        nest_rules=nest_rules,
        refine_rules=refine_rules,
        free_info=free_info,
        free_poly=free_poly,
        sheet_diag=sheet_diag,
        geom_w=geom_w,
        use_nest_by_scores=use_nest_by_scores,
        boost_hits=boost_hits,
        geom_stats=geom_stats,
        void_r=void_r,
        n_void_nest=count_selected_in_free(polys, selected_nest, free_poly),
    )
