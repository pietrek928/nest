"""Propose/build_graph telemetry helpers (void_leak + motif_telem)."""

from typing import Any, Mapping, Sequence

import numpy as np
from dataclasses import dataclass

from nest_graph.free_kind_util import free_kind_token
from nest_graph.placement.common import count_edge_parallel_transforms
from nest_graph.propose.void_selection import (
    centroid_in_free,
    count_graph_in_free,
    count_props_in_free,
    count_props_near_pole,
    count_selected_by_proposer,
    count_selected_in_free,
    format_prop_accept,
    void_pole_near_radius,
    zones_have_void_hijack,
)


def apply_pairing_edge_slot_census(
    propose_stats: dict,
    *,
    free_info: Any,
    transforms: Sequence | None = None,
    selected: Sequence[int] | None = None,
    sheet: Any = None,
) -> dict[str, Any]:
    """N0 census: pair_contact_n / edge_parallel_n / largest_slot_area into propose_stats."""
    pair_n = int(propose_stats.get("kiss_pairs", 0) or 0)
    slot = float(getattr(free_info, "largest_area", 0.0) or 0.0)
    if slot <= 0.0:
        slot = float(propose_stats.get("largest_slot_area", 0.0) or 0.0)
    edge_n = int(propose_stats.get("edge_parallel_n", 0) or 0)
    if transforms is not None and selected is not None and sheet is not None:
        edge_n = int(
            count_edge_parallel_transforms(transforms, selected, sheet)
        )
    propose_stats["pair_contact_n"] = int(pair_n)
    propose_stats["edge_parallel_n"] = int(edge_n)
    propose_stats["largest_slot_area"] = float(slot)
    return {
        "pair_contact_n": int(pair_n),
        "edge_parallel_n": int(edge_n),
        "largest_slot_area": float(slot),
    }


@dataclass
class VoidLeakPayload:
    """Scalars for void_leak line + dict (gather → assemble)."""
    free_kind: Any
    max_void_ratio: float
    n_void_props: int
    n_props_pole: int
    hijack: int | bool
    n_void_graph: int
    n_void_nest: int
    n_void_refine: int
    nest_refine_delta: int
    outline_cov: float
    sat_override: int | bool
    rim_progress: float
    plateau: Any
    pin_all_blocked_streak: int
    propose_stats: Mapping[str, Any]
    zones: Sequence
    pf_em: int
    pf_att: int
    pf_sel: int
    pin_stats: Mapping[str, Any]
    pf_surv: int
    pocket_key_hits: int
    motif_key_hits: int
    island_hits: int
    small_hits: int
    densify_f: int
    densify_a: int
    densify_reason: Any
    pocket_skip: Sequence
    emitted_bp: dict
    pool_bp: dict
    nest_bp: dict
    refine_bp: dict
    pocket_by_tag: dict
    prop_accept: str
    densify: Mapping[str, Any]
    elite_seeded: int
    elite_next: int
    cc_e: int
    cc_p: int
    sp_e: int
    sp_p: int
    fsc_e: int
    fsc_p: int
    n_patterns: int
    attract_edges: int
    attract_pairs_selected: int
    attract_bonus: float
    zone_snip: str
    skip_snip: str

def format_void_leak_line(p: VoidLeakPayload) -> str:
    """One-line void_leak print string (keys unchanged)."""
    free_kind = p.free_kind
    max_void_ratio = p.max_void_ratio
    n_void_props = p.n_void_props
    n_props_pole = p.n_props_pole
    hijack = p.hijack
    n_void_graph = p.n_void_graph
    n_void_nest = p.n_void_nest
    n_void_refine = p.n_void_refine
    nest_refine_delta = p.nest_refine_delta
    outline_cov = p.outline_cov
    sat_override = p.sat_override
    rim_progress = p.rim_progress
    plateau = p.plateau
    pin_all_blocked_streak = p.pin_all_blocked_streak
    propose_stats = p.propose_stats
    zones = p.zones
    pf_em = p.pf_em
    pf_att = p.pf_att
    pf_sel = p.pf_sel
    pin_stats = p.pin_stats
    pf_surv = p.pf_surv
    pocket_key_hits = p.pocket_key_hits
    motif_key_hits = p.motif_key_hits
    island_hits = p.island_hits
    small_hits = p.small_hits
    densify_f = p.densify_f
    densify_a = p.densify_a
    densify_reason = p.densify_reason
    pocket_skip = p.pocket_skip
    emitted_bp = p.emitted_bp
    pool_bp = p.pool_bp
    nest_bp = p.nest_bp
    refine_bp = p.refine_bp
    pocket_by_tag = p.pocket_by_tag
    prop_accept = p.prop_accept
    densify = p.densify
    elite_seeded = p.elite_seeded
    elite_next = p.elite_next
    cc_e = p.cc_e
    cc_p = p.cc_p
    sp_e = p.sp_e
    sp_p = p.sp_p
    fsc_e = p.fsc_e
    fsc_p = p.fsc_p
    n_patterns = p.n_patterns
    attract_edges = p.attract_edges
    attract_pairs_selected = p.attract_pairs_selected
    attract_bonus = p.attract_bonus
    zone_snip = p.zone_snip
    skip_snip = p.skip_snip
    border_only = bool(propose_stats.get("border_only", False))
    on_plateau = bool(getattr(plateau, "on_plateau", False))
    reason = f" reason={densify_reason}" if densify_reason else ""
    pocket = f" pocket_skip=[{skip_snip}]" if skip_snip else ""
    prop = f" prop_accept {prop_accept}" if prop_accept else ""
    return (
        f"void_leak free={free_kind_token(free_kind)} ratio={max_void_ratio:.1f} "
        f"props={n_void_props} props_pole={n_props_pole} hijack={hijack} "
        f"graph={n_void_graph} "
        f"nest={n_void_nest} refine={n_void_refine} delta={nest_refine_delta} "
        f"border_only={bool(border_only)} "
        f"outline_cov={outline_cov:.3f} sat_override={sat_override} "
        f"rim={rim_progress:.3f} plateau={int(on_plateau)} "
        f"zones=[{zone_snip}] "
        f"force_zone={propose_stats.get('dg_force_zone') or '-'} "
        f"en_prop={int(propose_stats.get('enabled_proposers_n', 0))} "
        f"pocket={pf_em}/{pf_att} sel={pf_sel} valid={pf_surv}% "
        f"key_boost={pocket_key_hits} motif_boost={motif_key_hits} "
        f"island_boost={island_hits} "
        f"small_boost={small_hits} "
        f"pin={pin_stats.get('pin_added', 0)}/"
        f"{pin_stats.get('pin_candidates', 0)}"
        f"(block={pin_stats.get('pin_blocked_collision', 0)},"
        f"{pin_stats.get('pin_ms', 0.0):.1f}ms) "
        f"elite={elite_seeded}->{elite_next} "
        f"arch_elite={int(propose_stats.get('archive_elite_n', 0))} "
        f"browse={int(propose_stats.get('browse_jump', 0))} "
        f"amaf_hits={int(propose_stats.get('amaf_hits', 0) or (propose_stats.get('mcts') or {}).get('amaf_hits', 0) or 0)} "
        f"amaf_miss={int(propose_stats.get('amaf_miss', 0))} "
        f"extend_scaled={int(propose_stats.get('extend_scaled_n', 0) or 0)}/"
        f"{int(propose_stats.get('extend_dropped_n', 0) or 0)} "
        f"conflict_p={int(propose_stats.get('conflict_p_soft_n', 0) or 0)}/"
        f"{float(propose_stats.get('conflict_p_mean', 0.0) or 0.0):.2f} "
        f"fit_ratio={float(propose_stats.get('void_fit_ratio', 0.0) or 0.0):.2f} "
        f"pole_c={float(propose_stats.get('void_pole_conflict_scale', 1.0) or 1.0):.2f} "
        f"kind_survive={int(propose_stats.get('kind_survive', 0))} "
        f"motif_credit={int(propose_stats.get('motif_nest_credit', 0))} "
        f"hollow={int(propose_stats.get('hollow_miss', 0))} "
        f"cluster_copy={cc_e}/{cc_p} patterns={n_patterns} "
        f"side_pack={sp_e}/{sp_p} cloud={fsc_e}/{fsc_p}"
        f"{('/' + str(propose_stats.get('free_space_cloud_skip') or (densify.get('free_space_cloud_skip') or '') or '-')) if int(fsc_e) == 0 else ''} "

        # densify ray=e/p is last densify pass only; peak_ray (letter telem) is
        # max primary∪densify emit across iters (inward_peak.raycasting).
        f"ray={int((densify.get('emitted_by_proposer') or {}).get('raycasting', 0))}/"
        f"{int((densify.get('pool_by_proposer') or {}).get('raycasting', 0))} "
        f"voronoi={int((densify.get('emitted_by_proposer') or {}).get('voronoi', 0))}/"
        f"{int((densify.get('pool_by_proposer') or {}).get('voronoi', 0))} "
        f"erosion={int((densify.get('emitted_by_proposer') or {}).get('erosion', 0))}/"
        f"{int((densify.get('pool_by_proposer') or {}).get('erosion', 0))} "
        f"carry={int(propose_stats.get('carry_n', 0))}/"
        f"{int(propose_stats.get('carry_n_next', 0))} "
        f"hist_q={int(propose_stats.get('hist_q', 0))} "
        f"gvalid={int(propose_stats.get('graph_valid_n', 0))} "
        f"mix_props={int(propose_stats.get('mix_props', 0))} "
        f"rim_skip={int(propose_stats.get('rim_skip', 0))} "
        f"sel_kept={int(propose_stats.get('sel_kept', 0))} "
        f"incumbent_hold={int(propose_stats.get('incumbent_hold', 0))} "
        f"incumbent_mapped={int(propose_stats.get('incumbent_mapped', 0))} "
        f"incumbent_key_miss={int(propose_stats.get('incumbent_key_miss', 0))} "
        f"incumbent_proj_snap={int(propose_stats.get('incumbent_proj_snap', 0))} "
        f"incumbent_proj_indep_n={int(propose_stats.get('incumbent_proj_indep_n', 0))} "
        f"void_override={int(propose_stats.get('void_override', 0))} "
        f"void_override_area_cap={int(propose_stats.get('void_override_area_cap', 0))} "
        f"void_override_rim_relax={int(propose_stats.get('void_override_rim_relax', 0))} "
        f"incumbent_release={int(propose_stats.get('incumbent_release', 0))} "
        f"colonize={int(propose_stats.get('colonize_pinned', 0))}/"
        f"{int(propose_stats.get('colonize_blocked', 0))} "
        f"col_pref={int(propose_stats.get('colonize_prefer', 0))}/"
        f"{int(propose_stats.get('colonize_cohort_prefer', 0))}/"
        f"{int(propose_stats.get('escape_prefer_colonize', 0))} "
        f"col_rej={int(propose_stats.get('colonize_area_reject', 0))} "
        f"col_pa={int(propose_stats.get('colonize_prefer_accept', 0))} "
        f"hold_coh={int(propose_stats.get('hold_cohort_try', 0))}/"
        f"{int(propose_stats.get('hold_cohort_nest', 0))}/"
        f"{int(propose_stats.get('hold_cohort_reject', 0))}/"
        f"{int(propose_stats.get('hold_cohort_pin', 0))}/"
        f"{int(propose_stats.get('hold_cohort_new', 0))}/"
        f"{int(propose_stats.get('hold_cohort_add', 0))} "
        f"nest_void_term_hits={int(propose_stats.get('nest_void_term_hits', 0))} "
        f"void_refine_hold={int(propose_stats.get('void_refine_hold', 0))} "
        f"dfs_passes={int(propose_stats.get('dfs_passes', 0))} "
        f"dfs_mode={propose_stats.get('dfs_mode', '-')} "
        f"refine_ms={float(propose_stats.get('refine_ms', 0.0) or 0.0):.1f} "
        f"densify={densify_a}/{densify_f}"
        f"{reason}{pocket}"
        f" densify_xy_in={int(densify.get('densify_xy_in', 0) or 0)}"
        f"{_motif_skip_snip(propose_stats, n_patterns, densify=densify)}"
        f" cascade={densify.get('cascade_stopped_after', 'none')}"
        f" nms={int(densify.get('nms_kept', 0))}/{int(densify.get('nms_dropped', 0))}"
        f" attract={attract_edges}/{attract_pairs_selected}"
        f" flush={int(propose_stats.get('attract_flush_n', 0) or 0)}"
        f"/{float(propose_stats.get('attract_flush_ms', 0.0) or 0.0):.1f}"
        f" 3a={int(propose_stats.get('block_cohort_accepted', 0))}/"
        f"{int(propose_stats.get('block_cohort_related', 0))}"
        f" 3b={int(propose_stats.get('block_hole_accepted', 0))}/"
        f"{int(propose_stats.get('block_hole_emit_in_hull', 0))}/"
        f"mate={int(propose_stats.get('block_hole_mate_n', 0))}"
        f" d={int(propose_stats.get('block_hole_dcount', 0) or 0)}"
        f"/{float(propose_stats.get('block_hole_darea', 0.0) or 0.0):.4f}"
        f" tie={int(propose_stats.get('block_hole_tie_acc', 0) or 0)}/"
        f"{float(propose_stats.get('block_hole_dfit', 0.0) or 0.0):.4f}"
        f" rej={propose_stats.get('block_hole_reject_reason', '') or '-'}"
        f"{prop}"
    )


def _motif_skip_snip(
    propose_stats: Mapping[str, Any],
    n_patterns: int,
    *,
    densify: Mapping[str, Any] | None = None,
) -> str:
    """Named motif skip keys when patterns>0 (T1/M0). Prefer count maps over key lists."""
    if int(n_patterns) <= 0:
        return ""
    dens = densify if isinstance(densify, Mapping) else {}
    if not dens:
        nested = propose_stats.get("densify_stats")
        dens = nested if isinstance(nested, Mapping) else {}
    skip: Any = propose_stats.get("motif_skip")
    if not isinstance(skip, Mapping) or not skip:
        skip = dens.get("motif_skip")
    if not isinstance(skip, Mapping) or not skip:
        skip = dens.get("pocket_skip_map")
    if not isinstance(skip, Mapping):
        return ""
    keys = (
        "collide_at_pole",
        "collide_topo",
        "same_gid_dual_rel_fail",
        "same_gid_identity_primary",
        "anchor_clear_fail",
        "anchor_clear_kept",
        "clear_xy_ok",
        "clear_xy_fail",
        "clear_xy_none",
        "clear_xy_topo_fallback",
        "clear_xy_topo_fallback_clear",
        "clear_xy_topo_fallback_unclear",
        "clear_xy_topo_fallback_refuse",
        "fallback_clear_xy_identity",
        "topo_off_pole_n",
        "topo_near_pole_n",
        "fit_probe_ok",
        "fit_probe_fail",
        "fit_obs_inradius",
        "fit_void_inradius",
        "fit_part_max_extent",
        "fit_bound_inradius",
        "fit_bound_need",
        "fit_bound_ok",
        "void_clear_rate",
        "void_clear_ok",
        "void_clear_try",
        "wedge_grain_n",
        "fit_stop_all_groups",
        "cc_stamp_n",
        "cc_claim_dup",
        "cc_claim_xfer",
        "cc_dry_drop",
        "cc_dry_skip_unlock",
        "pair_union_fit_ok",
        "pair_union_fit_fail",
        "clear_xy_slide_ok",
        "clear_xy_ok_grain",
        "clear_xy_fail_near",
        "clear_xy_jostle_ok",
        "pole_ring_anchors",
        "pole_ring_clear",
        "pocket_align_args",
        "free_void_cent_anchors",
        "no_clear_anchors",
        "no_rels",
        "collide",
        "leader_fail",
        "no_anchors",
        "fallback_leader",
        "full_motif_clear",
        "lattice_anchors_added",
        "lattice_anchors_kept",
        "clear_xy_lattice_slide_seed",
        "clear_xy_lattice_fallback_clear",
        "clear_xy_lattice_fallback_refuse",
        "anchor_clear_kept",
    )
    parts = []
    seen_labels: set[str] = set()
    # T0: always surface clear-rate when sampled (0 is diagnostic).
    try_n = int(skip.get("void_clear_try", 0) or skip.get("motif_void_clear_try", 0) or 0)
    if try_n > 0:
        rate = int(skip.get("void_clear_rate", 0) or skip.get("motif_void_clear_rate", 0) or 0)
        ok_n = int(skip.get("void_clear_ok", 0) or skip.get("motif_void_clear_ok", 0) or 0)
        parts.append(f"void_clear_rate={rate}")
        parts.append(f"void_clear_ok={ok_n}")
        parts.append(f"void_clear_try={try_n}")
        seen_labels.update({"void_clear_rate", "void_clear_ok", "void_clear_try"})
    # T: always surface fit radii trio when densify fit probe ran.
    if int(skip.get("fit_probe_ok", 0) or 0) > 0 or int(skip.get("fit_probe_fail", 0) or 0) > 0:
        for fk in (
            "fit_void_inradius",
            "fit_obs_inradius",
            "fit_part_max_extent",
            "fit_bound_inradius",
            "fit_bound_need",
            "fit_bound_ok",
        ):
            parts.append(f"{fk}={int(skip.get(fk, 0) or 0)}")
            seen_labels.add(fk)
    for k in keys:
        v = int(skip.get(k, 0) or skip.get(f"motif_{k}", 0) or 0)
        if v <= 0:
            continue
        label = k[6:] if k.startswith("motif_") else k
        if label in seen_labels:
            continue
        seen_labels.add(label)
        parts.append(f"{label}={v}")
    if not parts:
        return ""
    return f" motif_skip=[{','.join(parts)}]"


def build_void_leak_dict(p: VoidLeakPayload) -> dict:
    """void_leak dict for propose_stats (keys unchanged)."""
    free_kind = p.free_kind
    max_void_ratio = p.max_void_ratio
    n_void_props = p.n_void_props
    n_props_pole = p.n_props_pole
    hijack = p.hijack
    n_void_graph = p.n_void_graph
    n_void_nest = p.n_void_nest
    n_void_refine = p.n_void_refine
    nest_refine_delta = p.nest_refine_delta
    outline_cov = p.outline_cov
    sat_override = p.sat_override
    rim_progress = p.rim_progress
    plateau = p.plateau
    pin_all_blocked_streak = p.pin_all_blocked_streak
    propose_stats = p.propose_stats
    zones = p.zones
    pf_em = p.pf_em
    pf_att = p.pf_att
    pf_sel = p.pf_sel
    pin_stats = p.pin_stats
    pf_surv = p.pf_surv
    pocket_key_hits = p.pocket_key_hits
    motif_key_hits = p.motif_key_hits
    island_hits = p.island_hits
    small_hits = p.small_hits
    densify_f = p.densify_f
    densify_a = p.densify_a
    densify_reason = p.densify_reason
    pocket_skip = p.pocket_skip
    emitted_bp = p.emitted_bp
    pool_bp = p.pool_bp
    nest_bp = p.nest_bp
    refine_bp = p.refine_bp
    pocket_by_tag = p.pocket_by_tag
    prop_accept = p.prop_accept
    densify = p.densify
    elite_seeded = p.elite_seeded
    elite_next = p.elite_next
    cc_e = p.cc_e
    cc_p = p.cc_p
    sp_e = p.sp_e
    sp_p = p.sp_p
    fsc_e = p.fsc_e
    fsc_p = p.fsc_p
    n_patterns = p.n_patterns
    attract_edges = p.attract_edges
    attract_pairs_selected = p.attract_pairs_selected
    attract_bonus = p.attract_bonus
    zone_snip = p.zone_snip
    skip_snip = p.skip_snip
    hijack = bool(hijack)
    sat_override = bool(sat_override)
    # GE1: non-saturating void progress (shared with board_snapshot_from_selection).
    _r0 = 10.0
    _ratio = float(max_void_ratio)
    if _ratio > 0.0:
        _void_fill = float(1.0 / (1.0 + (_ratio / _r0)))
    else:
        _void_fill = 0.0
    _void_fill = float(max(0.0, min(1.0, _void_fill)))
    return {
        "free_kind": free_kind_token(free_kind),
        "max_void_ratio": float(max_void_ratio),
        "void_fill": float(_void_fill),
        "props": n_void_props,
        "props_pole": n_props_pole,
        "hijack": bool(hijack),
        "graph": n_void_graph,
        "nest": n_void_nest,
        "refine": n_void_refine,
        "nest_refine_delta": nest_refine_delta,
        "border_only": bool(propose_stats.get("border_only", False)),
        "outline_cov": outline_cov,
        "sat_override": bool(sat_override),
        "rim_progress": rim_progress,
        "on_plateau": bool(plateau.on_plateau),
        "plateau_streak": int(plateau.streak),
        "pin_all_blocked_streak": int(pin_all_blocked_streak),
        "rim_saturated_skip": bool(propose_stats.get("rim_saturated_skip", False)),
        "mix_props": int(propose_stats.get("mix_props", 0)),
        "rim_skip": int(propose_stats.get("rim_skip", 0)),
        "sel_kept": int(propose_stats.get("sel_kept", 0)),
        "incumbent_hold": int(propose_stats.get("incumbent_hold", 0)),
        "incumbent_mapped": int(propose_stats.get("incumbent_mapped", 0)),
        "incumbent_key_miss": int(propose_stats.get("incumbent_key_miss", 0)),
        "incumbent_proj_snap": int(propose_stats.get("incumbent_proj_snap", 0)),
        "void_override": int(propose_stats.get("void_override", 0)),
        "void_override_area_cap": int(propose_stats.get("void_override_area_cap", 0)),
        "colonize_pinned": int(propose_stats.get("colonize_pinned", 0)),
        "colonize_blocked": int(propose_stats.get("colonize_blocked", 0)),
        "colonize_rim_drop": int(propose_stats.get("colonize_rim_drop", 0)),
        "colonize_candidates": int(propose_stats.get("colonize_candidates", 0)),
        "colonize_area_reject": int(propose_stats.get("colonize_area_reject", 0)),
        "nest_void_term_hits": int(propose_stats.get("nest_void_term_hits", 0)),
        "void_refine_hold": int(propose_stats.get("void_refine_hold", 0)),
        "dfs_passes": int(propose_stats.get("dfs_passes", 0)),
        "dfs_mode": str(propose_stats.get("dfs_mode", "")),
        "refine_ms": float(propose_stats.get("refine_ms", 0.0) or 0.0),
        "zones_used": list(zones),
        "pocket_fit_emitted": pf_em,
        "pocket_fit_attempts": pf_att,
        "pocket_fit_selected": pf_sel,
        "pin_candidates": int(pin_stats.get("pin_candidates", 0)),
        "pin_added": int(pin_stats.get("pin_added", 0)),
        "pin_blocked_collision": int(pin_stats.get("pin_blocked_collision", 0)),
        "pin_ms": float(pin_stats.get("pin_ms", 0.0)),
        "pocket_fit_survival_pct": pf_surv,
        "pocket_key_boost_hits": pocket_key_hits,
        "motif_key_boost_hits": motif_key_hits,
        "void_island_boost_hits": island_hits,
        "small_part_boost_hits": small_hits,
        "densify_fired": densify_f,
        "densify_accepted": densify_a,
        "densify_on_primary_void": int(
            densify.get("densify_on_primary_void", 0) or 0
        ),
        "void_hijack_over_mcts": int(
            densify.get("void_hijack_over_mcts", 0) or 0
        ),
        "densify_reason": densify_reason,
        "densify_xy_in": int(densify.get("densify_xy_in", 0) or 0),
        "void_yield_tag": str(
            densify.get("void_yield_tag")
            or propose_stats.get("void_yield_tag")
            or ""
        ),
        "pocket_skip": list(pocket_skip),
        "emitted_by_proposer": emitted_bp,
        "pool_by_proposer": pool_bp,
        "nest_by_proposer": nest_bp,
        "refine_by_proposer": refine_bp,
        "pocket_by_tag": pocket_by_tag,
        "prop_accept": prop_accept,
        "cascade_stopped_after": densify.get("cascade_stopped_after", "none"),
        "cascade_skipped_proposers": list(
            densify.get("cascade_skipped_proposers") or []
        ),
        "nms_kept": int(densify.get("nms_kept", 0)),
        "nms_dropped": int(densify.get("nms_dropped", 0)),
        "conflict_penalty_applied": int(
            densify.get("conflict_penalty_applied", 0)
        ),
        "multi_pole_count": int(densify.get("multi_pole_count", 0) or 0),
        "void_elite_seeded": elite_seeded,
        "void_elite_archived": elite_next,
        "cluster_copy_emitted": cc_e,
        "cluster_copy_pool": cc_p,
        "side_pack_emitted": sp_e,
        "side_pack_pool": sp_p,
        "free_space_cloud_emitted": fsc_e,
        "free_space_cloud_pool": fsc_p,
        "cluster_patterns": n_patterns,
        "carry_n": int(propose_stats.get("carry_n", 0)),
        "carry_n_next": int(propose_stats.get("carry_n_next", 0)),
        "hist_niche_n": int(propose_stats.get("hist_niche_n", 0)),
        "hist_q": int(propose_stats.get("hist_q", 0)),
        "graph_valid_n": int(propose_stats.get("graph_valid_n", 0)),
        "attract_edges": attract_edges,
        "attract_pairs_selected": attract_pairs_selected,
        "attract_flush_n": int(propose_stats.get("attract_flush_n", 0) or 0),
        "attract_flush_ms": float(propose_stats.get("attract_flush_ms", 0.0) or 0.0),
        "attract_bonus": attract_bonus,
        "attach_n": int(propose_stats.get("attach_n", 0)),
        "kind_n": int(propose_stats.get("kind_n", 0)),
        "mutex_n": int(propose_stats.get("mutex_n", 0)),
        "kind_keys_n": sum(
            len(v) for v in (propose_stats.get("kind_keys") or {}).values()
        ),
        "member_hits": int(propose_stats.get("member_hits", 0)),
        "materialized_attach": int(propose_stats.get("materialized_attach", 0)),
        "kind_survive": int(
            propose_stats.get("kind_survive", 0)
            or (propose_stats.get("mcts") or {}).get("kind_survive", 0)
            or 0
        ),
        # L0: Rim/Void/Sheet/Motif survive hist (sum alone hides basin collapse).
        "kind_survive_hist": [
            int(x)
            for x in (
                propose_stats.get("kind_survive_hist")
                or (propose_stats.get("mcts") or {}).get("kind_survive_hist")
                or [0, 0, 0, 0]
            )
        ][:4],
        "motif_nest_credit": int(propose_stats.get("motif_nest_credit", 0)),
        "amaf_hits": int(
            propose_stats.get("amaf_hits", 0)
            or (propose_stats.get("mcts") or {}).get("amaf_hits", 0)
            or 0
        ),
        "block_cohort_accepted": int(propose_stats.get("block_cohort_accepted", 0)),
        "block_cohort_related": int(propose_stats.get("block_cohort_related", 0)),
        "block_hole_accepted": int(propose_stats.get("block_hole_accepted", 0)),
        "block_hole_emit_in_hull": int(propose_stats.get("block_hole_emit_in_hull", 0)),
        "block_hole_tried": int(propose_stats.get("block_hole_tried", 0) or 0),
        "prefer_void_facing": int(propose_stats.get("prefer_void_facing", 0) or 0),
        "nfp_lite_ok": int(propose_stats.get("nfp_lite_ok", 0) or 0),
        "nfp_lite_keep": int(propose_stats.get("nfp_lite_keep", 0) or 0),
        "inject_polish": int(propose_stats.get("inject_polish", 0) or 0),
        "inject_polish_plateau_lv": int(
            propose_stats.get("inject_polish_plateau_lv", 0) or 0
        ),
        "inject_polish_hollow_nfp": int(
            propose_stats.get("inject_polish_hollow_nfp", 0) or 0
        ),
        "block_hole_mate_n": int(propose_stats.get("block_hole_mate_n", 0) or 0),
        "block_hole_dcount": int(propose_stats.get("block_hole_dcount", 0) or 0),
        "block_hole_darea": float(propose_stats.get("block_hole_darea", 0.0) or 0.0),
        "block_hole_tie_acc": int(propose_stats.get("block_hole_tie_acc", 0) or 0),
        "block_hole_dfit": float(propose_stats.get("block_hole_dfit", 0.0) or 0.0),
        "block_hole_reject_reason": str(
            propose_stats.get("block_hole_reject_reason", "") or ""
        ),
        "block_hole_victim_pole_d": float(
            propose_stats.get("block_hole_victim_pole_d", -1.0) or -1.0
        ),
        # R0/R1: IR vs local — gainful 3a/3b clears hollow; repair Δ backprop.
        "hole_expand_gain": int(propose_stats.get("hole_expand_gain", 0) or 0),
        "repair_bp_delta": float(propose_stats.get("repair_bp_delta", 0.0) or 0.0),
        "amaf_miss": int(
            propose_stats.get("amaf_miss", 0)
            or (propose_stats.get("mcts") or {}).get("amaf_miss", 0)
            or 0
        ),
        # H0: niche AMAF key beside 3a/3b for path/expand lag census.
        "niche_amaf_region": int(propose_stats.get("niche_amaf_region", -1) or -1),
        "niche_amaf_rule": int(propose_stats.get("niche_amaf_rule", 0) or 0),
        "niche_amaf_motif": int(propose_stats.get("niche_amaf_motif", -1) or -1),
        "keep_history_on_sterile": bool(
            propose_stats.get("keep_history_on_sterile", False)
        ),
        # R2/R3 letter telem (Q186–Q192).
        "cluster_copy_mix_floor_hits": int(
            propose_stats.get("cluster_copy_mix_floor_hits", 0) or 0
        ),
        "motif_override": int(propose_stats.get("motif_override", 0) or 0),
        "plateau_props_boost": int(propose_stats.get("plateau_props_boost", 0) or 0),
        "run_3b": int(propose_stats.get("run_3b", 0) or 0),
        "refine_rejected": int(bool(propose_stats.get("refine_rejected", False))),
        "motif_refine_hits": int(propose_stats.get("motif_refine_hits", 0) or 0),
        "accepted_patterns_archived": int(
            propose_stats.get("accepted_patterns_archived", 0)
            or propose_stats.get("motif_library_n", 0)
            or 0
        ),
        "inward_bridge_attempt": int(
            propose_stats.get("inward_bridge_attempt", 0)
            or (propose_stats.get("densify_stats") or {}).get("inward_bridge_attempt", 0)
            or 0
        ),
        "ray_short_span_kept": int(
            propose_stats.get("ray_short_span_kept", 0)
            or densify.get("ray_short_span_kept", 0)
            or 0
        ),
        "ray_short_span_n": int(
            propose_stats.get("ray_short_span_n", 0)
            or densify.get("ray_short_span_n", 0)
            or 0
        ),
        "ray_min_span": float(
            densify["ray_min_span"]
            if "ray_min_span" in densify
            else propose_stats.get("ray_min_span", -1.0)
        ),
        # F0/Q211 repair + repack stamp telem (aliases until RepairCohort).
        "repair_mode": int(propose_stats.get("repair_mode", 0) or 0),
        "repair_patterns_n": int(propose_stats.get("repair_patterns_n", 0) or 0),
        "repack_motif_accepted": int(
            (propose_stats.get("repack") or {}).get("motif_accepted", 0)
            or propose_stats.get("repack_motif_accepted", 0)
            or 0
        ),
        "repack_pattern_fallback": int(
            (propose_stats.get("repack") or {}).get("pattern_fallback", 0)
            or propose_stats.get("repack_pattern_fallback", 0)
            or 0
        ),
        "repack_accepted": int(
            (propose_stats.get("repack") or {}).get("accepted", 0)
            or propose_stats.get("repack_accepted", 0)
            or 0
        ),
        "repack_attempted": int(
            (propose_stats.get("repack") or {}).get("attempted", 0)
            or propose_stats.get("repack_attempted", 0)
            or 0
        ),
        # L0: flatten relocate / se2 (nested dicts already written by post_pack).
        "relocate_attempted": int(
            (propose_stats.get("relocate") or {}).get("attempted", 0)
            or propose_stats.get("relocate_attempted", 0)
            or 0
        ),
        "relocate_accepted": int(
            (propose_stats.get("relocate") or {}).get("accepted", 0)
            or propose_stats.get("relocate_accepted", 0)
            or 0
        ),
        "relocate_moved": int(
            (propose_stats.get("relocate") or {}).get("moved", 0)
            or propose_stats.get("relocate_moved", 0)
            or 0
        ),
        "local_se2_attempted": int(
            (propose_stats.get("local_se2") or {}).get("attempted", 0)
            or propose_stats.get("local_se2_attempted", 0)
            or 0
        ),
        "local_se2_moved": int(
            (propose_stats.get("local_se2") or {}).get("moved", 0)
            or propose_stats.get("local_se2_moved", 0)
            or 0
        ),
        "pole_distance_delta": float(
            (propose_stats.get("local_se2") or {}).get("pole_distance_delta", 0.0)
            or propose_stats.get("pole_distance_delta", 0.0)
            or 0.0
        ),
        "hole_open_away": int(
            (propose_stats.get("local_se2") or {}).get("hole_open_away", 0)
            or propose_stats.get("hole_open_away", 0)
            or 0
        ),
        "arch_pref_n": int(propose_stats.get("arch_pref_n", 0) or 0),
        "niche_feed_placed": int(propose_stats.get("niche_feed_placed", 0) or 0),
        "motif_sequential_partial": int(
            propose_stats.get("motif_sequential_partial", 0) or 0
        ),
        "motif_sequential_rcl": int(
            propose_stats.get("motif_sequential_rcl", 0) or 0
        ),
    }


def build_motif_telem(
    *,
    skip_map: Mapping[str, int],
    motif_refine_n: int,
    propose_stats: Mapping[str, Any],
    archive_len: int,
) -> dict:
    """motif_telem dict (keys unchanged until M2 renames)."""

    def _skip(name: str) -> int:
        return int(
            skip_map.get(f"motif_{name}", 0) or skip_map.get(name, 0) or 0
        )

    motif_telem = {
        "full_motif_clear": _skip("full_motif_clear"),
        "fallback_leader": _skip("fallback_leader"),
        "leader_fail": _skip("leader_fail"),
        "collide": _skip("collide") or _skip("motif_collide"),
        "collide_at_pole": _skip("collide_at_pole"),
        "collide_topo": _skip("collide_topo"),
        "same_gid_dual_rel_fail": _skip("same_gid_dual_rel_fail"),
        "lattice_anchors_added": _skip("lattice_anchors_added"),
        "lattice_anchors_kept": _skip("lattice_anchors_kept"),
        "foreign_clear_fail_sheet": _skip("foreign_clear_fail_sheet"),
        "foreign_clear_fail_obs": _skip("foreign_clear_fail_obs"),
        "foreign_clear_fail_empty": _skip("foreign_clear_fail_empty"),
        "soft_foreign_incumbent_n": _skip("soft_foreign_incumbent_n"),
        "motif_key_boost_hits": 0,
        "motif_refine_hits": int(motif_refine_n),
        "accepted_patterns_n": int(propose_stats.get("accepted_patterns_n", 0)),
        "accepted_patterns_archived": int(archive_len),
    }
    if isinstance(propose_stats.get("void_leak"), dict):
        motif_telem["motif_key_boost_hits"] = int(
            propose_stats["void_leak"].get("motif_key_boost_hits", 0)
        )
    return motif_telem


def void_graph_to_nest_hollow(
    *,
    n_void_graph: int,
    n_void_nest: int,
    void_cap: int | None = None,
    graph_min: int = 20,
) -> bool:
    """Shared hollow predicate (funnel + compose). Letter L1.

    With ``void_cap`` (greedy MIS over in-void verts): hollow when nest is
    below 75% of that capacity. Without cap: classic nest ≤ 25% of graph
    (and graph > ``graph_min``).
    """
    g = int(n_void_graph)
    n = int(n_void_nest)
    if g <= 0:
        return False
    if void_cap is not None and int(void_cap) > 0:
        return n < max(1, int(0.75 * int(void_cap)))
    return g > int(graph_min) and n <= max(1, int(0.25 * g))


def void_funnel_credit_hollow(
    *,
    bottleneck: str,
    n_void_graph: int,
    n_void_nest: int,
    void_cap: int | None = None,
) -> bool:
    """AMAF / niche hollow arm (distinct from funnel label).

    ``graph_to_nest`` / nest=0 → hollow. On ``props_empty`` (emitter drought):
    poison only when still capacity-starved (nest < 0.75·cap). Nest≈cap is
    exempt even if classic nest≪graph (carried graph) — Neon L1 closure.
    Compose hollow stays classic∨cap separately.
    """
    bn = str(bottleneck or "")
    if bn == "graph_to_nest" or int(n_void_nest) <= 0:
        return True
    if bn != "props_empty":
        return False
    if void_cap is not None and int(void_cap) > 0:
        return void_graph_to_nest_hollow(
            n_void_graph=n_void_graph,
            n_void_nest=n_void_nest,
            void_cap=void_cap,
            graph_min=0,
        )
    # No capacity estimate: keep classic nest≪graph as the drought signal.
    return void_graph_to_nest_hollow(
        n_void_graph=n_void_graph,
        n_void_nest=n_void_nest,
        void_cap=None,
        graph_min=20,
    )


def classify_void_funnel(
    *,
    n_void_props: int,
    n_void_graph: int,
    n_void_nest: int,
    n_void_refine: int,
    densify_a: int,
    densify_f: int,
    pin_added: int,
    pin_cands: int,
    void_cap: int | None = None,
) -> dict:
    """R0: name ONE bottleneck stage from void funnel ratios.

    Letter L1: fresh void props = 0 → ``props_empty`` first (even if densify
    fired / nest > 0 from carry). ``graph_to_nest`` only vs void capacity when
    ``void_cap`` is set; else classic nest/graph ratio.
    """
    stages = {
        "props": int(n_void_props),
        "graph": int(n_void_graph),
        "nest": int(n_void_nest),
        "refine": int(n_void_refine),
        "densify": int(densify_a),
        "pin": int(pin_added),
        "cap": int(void_cap) if void_cap is not None else -1,
    }
    bottleneck = "ok"
    # L1: sterile void emit wins over densify/carry nest counts.
    if int(n_void_props) <= 0:
        bottleneck = "props_empty"
    elif n_void_props > 0 and n_void_graph <= max(1, int(0.15 * n_void_props)):
        bottleneck = "props_to_graph"
    elif void_graph_to_nest_hollow(
        n_void_graph=n_void_graph,
        n_void_nest=n_void_nest,
        void_cap=void_cap,
        graph_min=0,
    ):
        bottleneck = "graph_to_nest"
    elif n_void_nest > 0 and n_void_refine < n_void_nest:
        bottleneck = "nest_to_refine"
    elif densify_f > 0 and densify_a <= 0:
        bottleneck = "densify_reject"
    elif pin_cands > 0 and pin_added <= 0:
        bottleneck = "pin_blocked"
    elif n_void_refine <= 2 and n_void_props > 10:
        bottleneck = "residual_fill"
    return {
        "funnel_stages": stages,
        "bottleneck": bottleneck,
        "densify_fired": int(densify_f),
        "pin_cands": int(pin_cands),
        "void_cap": int(void_cap) if void_cap is not None else -1,
    }


def classify_board_edge_corners(
    *,
    emitted_bp: Mapping[str, Any],
    pool_bp: Mapping[str, Any],
    nest_bp: Mapping[str, Any],
    refine_bp: Mapping[str, Any],
) -> dict:
    """R0: board_edge / sheet_corners survival through pool→nest→refine."""
    be_e = int(emitted_bp.get("board_edge", 0))
    be_p = int(pool_bp.get("board_edge", 0))
    be_n = int(nest_bp.get("board_edge", 0))
    be_r = int(refine_bp.get("board_edge", 0))
    sc_e = int(emitted_bp.get("sheet_corners", 0))
    sc_p = int(pool_bp.get("sheet_corners", 0))
    sc_n = int(nest_bp.get("sheet_corners", 0))
    sc_r = int(refine_bp.get("sheet_corners", 0))
    return {
        "board_edge_emitted": be_e,
        "board_edge_pool": be_p,
        "board_edge_nest": be_n,
        "board_edge_refine": be_r,
        "sheet_corners_emitted": sc_e,
        "sheet_corners_pool": sc_p,
        "sheet_corners_nest": sc_n,
        "sheet_corners_refine": sc_r,
        "corner_in": be_e + sc_e,
        "corner_kept": be_r + sc_r,
    }


def _proposer_e_p_n_r(
    name: str,
    *,
    emitted_bp: Mapping[str, Any],
    pool_bp: Mapping[str, Any],
    nest_bp: Mapping[str, Any],
    refine_bp: Mapping[str, Any],
) -> tuple[int, int, int, int]:
    return (
        int(emitted_bp.get(name, 0)),
        int(pool_bp.get(name, 0)),
        int(nest_bp.get(name, 0)),
        int(refine_bp.get(name, 0)),
    )


def classify_inward_explorers(
    *,
    emitted_bp: Mapping[str, Any],
    pool_bp: Mapping[str, Any],
    nest_bp: Mapping[str, Any],
    refine_bp: Mapping[str, Any],
) -> dict:
    """R0: raycasting / voronoi / erosion survival (edge→center funnel)."""
    ray_e, ray_p, ray_n, ray_r = _proposer_e_p_n_r(
        "raycasting",
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
    )
    vor_e, vor_p, vor_n, vor_r = _proposer_e_p_n_r(
        "voronoi",
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
    )
    ero_e, ero_p, ero_n, ero_r = _proposer_e_p_n_r(
        "erosion",
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
    )
    return {
        "raycasting_emitted": ray_e,
        "raycasting_pool": ray_p,
        "raycasting_nest": ray_n,
        "raycasting_refine": ray_r,
        "voronoi_emitted": vor_e,
        "voronoi_pool": vor_p,
        "voronoi_nest": vor_n,
        "voronoi_refine": vor_r,
        "erosion_emitted": ero_e,
        "erosion_pool": ero_p,
        "erosion_nest": ero_n,
        "erosion_refine": ero_r,
        "inward_emitted": ray_e + vor_e + ero_e,
        "inward_pool": ray_p + vor_p + ero_p,
        "inward_kept": ray_r + vor_r + ero_r,
    }


def assemble_void_leak(p: VoidLeakPayload) -> tuple[str, dict]:
    """One void_leak line + dict (funnel/corners attached). Niche credit stays outside."""
    free_kind = p.free_kind
    max_void_ratio = p.max_void_ratio
    n_void_props = p.n_void_props
    n_props_pole = p.n_props_pole
    hijack = p.hijack
    n_void_graph = p.n_void_graph
    n_void_nest = p.n_void_nest
    n_void_refine = p.n_void_refine
    nest_refine_delta = p.nest_refine_delta
    outline_cov = p.outline_cov
    sat_override = p.sat_override
    rim_progress = p.rim_progress
    plateau = p.plateau
    pin_all_blocked_streak = p.pin_all_blocked_streak
    propose_stats = p.propose_stats
    zones = p.zones
    pf_em = p.pf_em
    pf_att = p.pf_att
    pf_sel = p.pf_sel
    pin_stats = p.pin_stats
    pf_surv = p.pf_surv
    pocket_key_hits = p.pocket_key_hits
    motif_key_hits = p.motif_key_hits
    island_hits = p.island_hits
    small_hits = p.small_hits
    densify_f = p.densify_f
    densify_a = p.densify_a
    densify_reason = p.densify_reason
    pocket_skip = p.pocket_skip
    emitted_bp = p.emitted_bp
    pool_bp = p.pool_bp
    nest_bp = p.nest_bp
    refine_bp = p.refine_bp
    pocket_by_tag = p.pocket_by_tag
    prop_accept = p.prop_accept
    densify = p.densify
    elite_seeded = p.elite_seeded
    elite_next = p.elite_next
    cc_e = p.cc_e
    cc_p = p.cc_p
    sp_e = p.sp_e
    sp_p = p.sp_p
    fsc_e = p.fsc_e
    fsc_p = p.fsc_p
    n_patterns = p.n_patterns
    attract_edges = p.attract_edges
    attract_pairs_selected = p.attract_pairs_selected
    attract_bonus = p.attract_bonus
    zone_snip = p.zone_snip
    skip_snip = p.skip_snip
    line = format_void_leak_line(p)
    leak = build_void_leak_dict(p)
    void_cap_raw = propose_stats.get("void_cap")
    void_cap_n: int | None = None
    if void_cap_raw is not None:
        try:
            void_cap_n = int(void_cap_raw)
        except (TypeError, ValueError):
            void_cap_n = None
    funnel = classify_void_funnel(
        n_void_props=n_void_props,
        n_void_graph=n_void_graph,
        n_void_nest=n_void_nest,
        n_void_refine=n_void_refine,
        densify_a=densify_a,
        densify_f=densify_f,
        pin_added=int(pin_stats.get("pin_added", 0)),
        pin_cands=int(pin_stats.get("pin_candidates", 0)),
        void_cap=void_cap_n,
    )
    corners = classify_board_edge_corners(
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
    )
    inward = classify_inward_explorers(
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
    )
    leak["funnel"] = funnel
    leak["corners"] = corners
    leak["inward"] = inward
    return line, leak


def merge_phase_gate_telem(
    leak: dict,
    mcts_telem: dict | None,
    propose_stats: dict,
) -> None:
    """Q307: phase-gate keys in void_leak for benchmark print (one assembly gate)."""
    mt = mcts_telem or propose_stats.get("mcts") or {}
    if isinstance(mt, dict):
        leak["mcts_rule_id"] = int(mt.get("mcts_rule_id", leak.get("mcts_rule_id", 0)) or 0)
        leak["mcts_preset_id"] = int(
            mt.get("mcts_preset_id", leak.get("mcts_preset_id", 0)) or 0
        )
        leak["pack_preset_id"] = int(
            mt.get("pack_preset_id", leak.get("pack_preset_id", 0)) or 0
        )
        leak["carve_preset_pack_only"] = int(
            mt.get(
                "carve_preset_pack_only",
                leak.get("carve_preset_pack_only", 0),
            )
            or 0
        )
        leak["cache_invalidate_preset"] = int(
            mt.get(
                "cache_invalidate_preset",
                leak.get("cache_invalidate_preset", 0),
            )
            or 0
        )
        leak["void_hijack_over_mcts"] = int(
            mt.get(
                "void_hijack_over_mcts",
                propose_stats.get(
                    "void_hijack_over_mcts", leak.get("void_hijack_over_mcts", 0)
                ),
            )
            or 0
        )
        leak["amaf_hijack_void_credit"] = int(
            mt.get(
                "amaf_hijack_void_credit",
                mt.get(
                    "amaf_credit_void",
                    leak.get(
                        "amaf_hijack_void_credit",
                        leak.get("amaf_credit_void", 0),
                    ),
                ),
            )
            or 0
        )
        leak["amaf_credit_void"] = int(
            mt.get(
                "amaf_credit_void",
                leak.get(
                    "amaf_credit_void",
                    leak.get("amaf_hijack_void_credit", 0),
                ),
            )
            or 0
        )
        densify_ps = propose_stats.get("densify_stats") or {}
        if not isinstance(densify_ps, dict):
            densify_ps = {}
        leak["densify_on_primary_void"] = int(
            densify_ps.get(
                "densify_on_primary_void",
                leak.get("densify_on_primary_void", 0),
            )
            or 0
        )
        if int(leak.get("void_hijack_over_mcts", 0) or 0) <= 0:
            leak["void_hijack_over_mcts"] = int(
                densify_ps.get("void_hijack_over_mcts", 0) or 0
            )
        # Always present for R0 jsonl / letter telem (zeros OK).
        leak.setdefault("path_nest_adopt", int(mt.get("path_nest_adopt", 0) or 0))
        leak.setdefault("pack_preset_id", int(mt.get("pack_preset_id", 0) or 0))
        # V0: population / variance diversity keys (zeros OK).
        leak["pw_expand"] = int(mt.get("pw_expand", leak.get("pw_expand", 0)) or 0)
        leak["multi_sim"] = int(mt.get("multi_sim", leak.get("multi_sim", 0)) or 0)
        ebp_div = leak.get("emitted_by_proposer") or {}
        if not isinstance(ebp_div, dict):
            ebp_div = {}
        leak["selection_expand_emitted"] = int(
            ebp_div.get(
                "selection_expand",
                leak.get("selection_expand_emitted", 0),
            )
            or 0
        )
        leak["history_expand_emitted"] = int(
            ebp_div.get(
                "history_expand",
                leak.get("history_expand_emitted", 0),
            )
            or 0
        )
        leak["dg_force_zone"] = str(
            mt.get(
                "dg_force_zone",
                propose_stats.get(
                    "dg_force_zone",
                    propose_stats.get("mcts_zone", leak.get("dg_force_zone", "")),
                ),
            )
            or ""
        )
        leak["mcts_region"] = mt.get(
            "mcts_region",
            propose_stats.get("mcts_region", leak.get("mcts_region")),
        )
        leak["amaf_hits"] = int(mt.get("amaf_hits", leak.get("amaf_hits", 0)) or 0)
        leak["amaf_miss"] = int(mt.get("amaf_miss", leak.get("amaf_miss", 0)) or 0)
        leak["repair_bp_delta"] = float(
            mt.get("repair_bp_delta", leak.get("repair_bp_delta", 0.0)) or 0.0
        )
        leak["amaf_free_kind_decay"] = int(
            mt.get(
                "amaf_free_kind_decay",
                propose_stats.get(
                    "amaf_free_kind_decay", leak.get("amaf_free_kind_decay", 0)
                ),
            )
            or 0
        )
        leak["amaf_pole_floor"] = int(
            mt.get(
                "amaf_pole_floor",
                propose_stats.get(
                    "amaf_pole_floor", leak.get("amaf_pole_floor", 0)
                ),
            )
            or 0
        )
        leak["pb_decay_n"] = int(
            mt.get(
                "pb_decay_n",
                propose_stats.get("pb_decay_n", leak.get("pb_decay_n", 0)),
            )
            or 0
        )
        leak["survive_tie_n"] = int(
            mt.get(
                "survive_tie_n",
                propose_stats.get("survive_tie_n", leak.get("survive_tie_n", 0)),
            )
            or 0
        )
        leak["amaf_cohort_fallback"] = int(
            mt.get(
                "amaf_cohort_fallback",
                propose_stats.get(
                    "amaf_cohort_fallback", leak.get("amaf_cohort_fallback", 0)
                ),
            )
            or 0
        )
        leak["amaf_age_apply"] = int(
            mt.get(
                "amaf_age_apply",
                propose_stats.get("amaf_age_apply", leak.get("amaf_age_apply", 0)),
            )
            or 0
        )
        leak["amaf_age_max"] = int(
            mt.get(
                "amaf_age_max",
                propose_stats.get("amaf_age_max", leak.get("amaf_age_max", 0)),
            )
            or 0
        )
        leak["extend_scaled_n"] = int(
            mt.get(
                "extend_scaled_n",
                propose_stats.get("extend_scaled_n", leak.get("extend_scaled_n", 0)),
            )
            or 0
        )
        leak["extend_dropped_n"] = int(
            mt.get(
                "extend_dropped_n",
                propose_stats.get("extend_dropped_n", leak.get("extend_dropped_n", 0)),
            )
            or 0
        )
        leak["conflict_p_soft_n"] = int(
            mt.get(
                "conflict_p_soft_n",
                propose_stats.get("conflict_p_soft_n", leak.get("conflict_p_soft_n", 0)),
            )
            or 0
        )
        leak["conflict_p_mean"] = float(
            mt.get(
                "conflict_p_mean",
                propose_stats.get("conflict_p_mean", leak.get("conflict_p_mean", 0.0)),
            )
            or 0.0
        )
        leak["void_fit_ratio"] = float(
            propose_stats.get("void_fit_ratio", leak.get("void_fit_ratio", 0.0)) or 0.0
        )
        leak["void_fill"] = float(
            propose_stats.get("void_fill", leak.get("void_fill", 0.0)) or 0.0
        )
        leak["void_pole_conflict_scale"] = float(
            propose_stats.get(
                "void_pole_conflict_scale", leak.get("void_pole_conflict_scale", 1.0)
            )
            or 1.0
        )
        leak["cheap_outer_reward_delta"] = float(
            mt.get("cheap_outer_reward_delta", leak.get("cheap_outer_reward_delta", 0.0)) or 0.0
        )
        leak["ucb_beta_mean"] = float(
            mt.get("ucb_beta_mean", leak.get("ucb_beta_mean", 0.0)) or 0.0
        )
        leak["ucb_beta_min"] = float(
            mt.get("ucb_beta_min", leak.get("ucb_beta_min", 1.0)) or 1.0
        )
        leak["ucb_beta_n"] = int(
            mt.get("ucb_beta_n", leak.get("ucb_beta_n", 0)) or 0
        )
        leak["ir_rank"] = float(
            mt.get("ir_rank", propose_stats.get("ir_rank", leak.get("ir_rank", 0.5)))
            or 0.5
        )
        leak["ir_rank_n"] = int(
            mt.get("ir_rank_n", propose_stats.get("ir_rank_n", leak.get("ir_rank_n", 0)))
            or 0
        )
        # K: live bank dpos drift + mid aliases for letter SCORECARD.
        leak["working_dpos"] = float(
            mt.get(
                "working_dpos",
                propose_stats.get("working_dpos", leak.get("working_dpos", 0.0)),
            )
            or 0.0
        )
        leak["working_dw"] = float(
            mt.get(
                "working_dw",
                propose_stats.get("working_dw", leak.get("working_dw", 0.0)),
            )
            or 0.0
        )
        leak["working_mut_updates"] = int(
            mt.get(
                "working_mut_updates",
                propose_stats.get(
                    "working_mut_updates", leak.get("working_mut_updates", 0)
                ),
            )
            or 0
        )
        for _i in range(3):
            key = f"mut_dpos_{_i}"
            leak[key] = float(
                mt.get(key, propose_stats.get(key, leak.get(key, 0.0))) or 0.0
            )
            wkey = f"mut_w_{_i}"
            leak[wkey] = float(
                mt.get(wkey, propose_stats.get(wkey, leak.get(wkey, 0.0))) or 0.0
            )
        leak["macro_path_accept"] = int(
            mt.get("macro_path_accept", leak.get("macro_path_accept", 0)) or 0
        )
        leak["macro_swap_depth"] = int(
            mt.get("macro_swap_depth", leak.get("macro_swap_depth", 0)) or 0
        )
        leak["macro_swap_attempts"] = int(
            mt.get("macro_swap_attempts", leak.get("macro_swap_attempts", 0)) or 0
        )
        leak["macro_path_beam_n"] = int(
            mt.get("macro_path_beam_n", leak.get("macro_path_beam_n", 0)) or 0
        )
        leak["path_extend_n"] = int(
            mt.get("path_extend_n", leak.get("path_extend_n", 0)) or 0
        )
        leak["path_step_macro"] = int(
            mt.get("path_step_macro", leak.get("path_step_macro", 0)) or 0
        )
        leak["path_step_join"] = int(
            mt.get("path_step_join", leak.get("path_step_join", 0)) or 0
        )
        leak["macro_chain_accept"] = int(
            mt.get("macro_chain_accept", leak.get("macro_chain_accept", 0)) or 0
        )
        leak["path_contact_upserts"] = int(
            mt.get("path_contact_upserts", leak.get("path_contact_upserts", 0)) or 0
        )
        leak["survive_motif_n"] = int(
            mt.get("survive_motif_n", leak.get("survive_motif_n", 0))
            or propose_stats.get("survive_motif_n", 0)
            or 0
        )
        if isinstance(mt.get("path_type_hist"), (list, tuple)):
            leak["path_type_hist"] = [int(x) for x in mt["path_type_hist"][:4]]
        leak["path_credit_n"] = int(
            mt.get("path_credit_n", leak.get("path_credit_n", 0)) or 0
        )
        leak["path_tip_apply"] = int(
            mt.get("path_tip_apply", leak.get("path_tip_apply", 0)) or 0
        )
        leak["path_join_signal"] = int(
            mt.get("path_join_signal", leak.get("path_join_signal", 0)) or 0
        )
        leak["path_step_attach"] = int(
            mt.get("path_step_attach", leak.get("path_step_attach", 0)) or 0
        )
        leak["path_wang_scale"] = float(
            mt.get("path_wang_scale", leak.get("path_wang_scale", 0.0)) or 0.0
        )
        leak["path_nbr_macro"] = max(
            int(mt.get("path_nbr_macro", leak.get("path_nbr_macro", 0)) or 0),
            int(mt.get("path_step_macro", leak.get("path_step_macro", 0)) or 0),
        )
        leak["path_nbr_join"] = max(
            int(mt.get("path_nbr_join", leak.get("path_nbr_join", 0)) or 0),
            int(mt.get("path_step_join", leak.get("path_step_join", 0)) or 0),
        )
        leak["path_nbr_attach"] = max(
            int(mt.get("path_nbr_attach", leak.get("path_nbr_attach", 0)) or 0),
            int(mt.get("path_step_attach", leak.get("path_step_attach", 0)) or 0),
        )
        leak["path_nbr_pose"] = int(
            mt.get("path_nbr_pose", leak.get("path_nbr_pose", 0)) or 0
        )
        leak["path_conflicts_cut"] = int(
            mt.get("path_conflicts_cut", leak.get("path_conflicts_cut", 0)) or 0
        )
        leak["path_lock_join_overlap"] = int(
            mt.get("path_lock_join_overlap", leak.get("path_lock_join_overlap", 0))
            or 0
        )
        leak["path_lock_join_soft"] = int(
            mt.get("path_lock_join_soft", leak.get("path_lock_join_soft", 0)) or 0
        )
        leak["motif_join_from_base"] = max(
            int(mt.get("motif_join_from_base", leak.get("motif_join_from_base", 0)) or 0),
            int(propose_stats.get("motif_join_from_base", 0) or 0),
        )
        leak["motif_join_spoke_n"] = max(
            int(mt.get("motif_join_spoke_n", leak.get("motif_join_spoke_n", 0)) or 0),
            int(propose_stats.get("motif_join_spoke_n", 0) or 0),
        )
        # L0 MotifJoin identity census (+ M0 path_join_priority / cache_hit_inject).
        for _k in (
            "path_join_labeled_n",
            "path_join_mid_unique_n",
            "path_join_priority_n",
            "join_stack_n",
            "stale_join_mid_n",
            "path_upsert_prefer_gap",
            "wang_rank_tie_n",
            "wang_rank_flip_n",
            "star_spoke_n",
            "star_mid_unique_n",
            "prefer_from_path_n",
            "cache_hit_inject",
        ):
            leak[_k] = max(
                int(mt.get(_k, leak.get(_k, 0)) or 0),
                int(propose_stats.get(_k, 0) or 0),
            )
        _pup = mt.get("path_upsert_prefer_mid", propose_stats.get("path_upsert_prefer_mid", -1))
        leak["path_upsert_prefer_mid"] = -1 if _pup is None else int(_pup)
        # T: path idle interpretable — probe ran vs cache miss vs soft tip only.
        leak["path_ran"] = int(mt.get("path_ran", leak.get("path_ran", 0)) or 0)
        leak["path_cache_miss"] = int(
            mt.get("path_cache_miss", leak.get("path_cache_miss", 0)) or 0
        )
        leak["path_carved"] = int(mt.get("path_carved", leak.get("path_carved", 0)) or 0)
        leak["path_carved_streak"] = int(
            mt.get("path_carved_streak", leak.get("path_carved_streak", 0)) or 0
        )
        leak["path_geom_dropped"] = int(
            mt.get("path_geom_dropped", leak.get("path_geom_dropped", 0)) or 0
        )
        leak["path_compose_retained"] = int(
            mt.get("path_compose_retained", leak.get("path_compose_retained", 0))
            or 0
        )
        leak["path_nest_adopt"] = int(
            mt.get("path_nest_adopt", leak.get("path_nest_adopt", 0)) or 0
        )
        leak["path_root_advance"] = int(
            mt.get("path_root_advance", leak.get("path_root_advance", 0)) or 0
        )
        leak["browse_tf_mismatch"] = int(
            mt.get("browse_tf_mismatch", leak.get("browse_tf_mismatch", 0)) or 0
        )
        leak["path_adopt_eligible"] = int(
            mt.get("path_adopt_eligible", leak.get("path_adopt_eligible", 0)) or 0
        )
        leak["path_alt_none"] = int(
            mt.get("path_alt_none", leak.get("path_alt_none", 0)) or 0
        )
        leak["path_motif_tracked"] = int(
            mt.get("path_motif_tracked", leak.get("path_motif_tracked", 0)) or 0
        )
        leak["path_motif_discarded"] = int(
            mt.get("path_motif_discarded", leak.get("path_motif_discarded", 0)) or 0
        )
        leak["macro_path_cov_skip"] = int(
            mt.get("macro_path_cov_skip", leak.get("macro_path_cov_skip", 0)) or 0
        )
        leak["path_fits_lag"] = int(
            mt.get("path_fits_lag", leak.get("path_fits_lag", 0)) or 0
        )
        leak["last_fits_part"] = int(
            mt.get("last_fits_part", leak.get("last_fits_part", 0)) or 0
        )
        leak["leaf_fit_r"] = float(
            mt.get("leaf_fit_r", leak.get("leaf_fit_r", 0.0)) or 0.0
        )
        leak["mcts_phantom_n"] = int(
            mt.get("mcts_phantom_n", leak.get("mcts_phantom_n", 0)) or 0
        )
        leak["motif_hold_tip"] = int(
            mt.get("motif_hold_tip", leak.get("motif_hold_tip", 0)) or 0
        )
        leak["motif_hold_rim"] = int(
            mt.get("motif_hold_rim", leak.get("motif_hold_rim", 0)) or 0
        )
        leak["motif_hold_fuel"] = int(
            mt.get("motif_hold_fuel", leak.get("motif_hold_fuel", 0)) or 0
        )
        leak["path_motif_force_tip"] = int(
            mt.get("path_motif_force_tip", leak.get("path_motif_force_tip", 0)) or 0
        )
        leak["motif_hit"] = int(mt.get("motif_hit", leak.get("motif_hit", 0)) or 0)
        leak["kiss_pairs"] = int(
            propose_stats.get("kiss_pairs", leak.get("kiss_pairs", 0)) or 0
        )
        leak["mean_compactness"] = float(
            propose_stats.get("mean_compactness", leak.get("mean_compactness", 0.0))
            or 0.0
        )
        leak["inject_n"] = int(
            propose_stats.get("inject_n", leak.get("inject_n", 0)) or 0
        )
        leak["inject_pair_n"] = int(
            propose_stats.get("inject_pair_n", leak.get("inject_pair_n", 0)) or 0
        )
        leak["pair_contact_n"] = int(
            propose_stats.get("pair_contact_n", leak.get("pair_contact_n", 0)) or 0
        )
        leak["edge_parallel_n"] = int(
            propose_stats.get("edge_parallel_n", leak.get("edge_parallel_n", 0)) or 0
        )
        leak["largest_slot_area"] = float(
            propose_stats.get(
                "largest_slot_area", leak.get("largest_slot_area", 0.0)
            )
            or 0.0
        )
        leak["motif_base_seed_n"] = int(
            propose_stats.get("motif_base_seed_n", leak.get("motif_base_seed_n", 0))
            or 0
        )
        leak["motif_library_n"] = int(
            propose_stats.get("motif_library_n", leak.get("motif_library_n", 0))
            or 0
        )
        leak["gls_attempted"] = int(
            propose_stats.get("gls_attempted", leak.get("gls_attempted", 0)) or 0
        )
        leak["gls_insert_moved"] = int(
            propose_stats.get("gls_insert_moved", leak.get("gls_insert_moved", 0))
            or 0
        )
        leak["gls_separate_moved"] = int(
            propose_stats.get("gls_separate_moved", leak.get("gls_separate_moved", 0))
            or 0
        )
        leak["macro_path_motif_soft"] = int(
            mt.get("macro_path_motif_soft", leak.get("macro_path_motif_soft", 0)) or 0
        )
        leak["macro_path_overlap_skip"] = int(
            mt.get("macro_path_overlap_skip", leak.get("macro_path_overlap_skip", 0))
            or 0
        )
        # G0: current-iter overwrite (C++ clears; do not max-accumulate).
        leak["mcts_cohort_macro_n"] = int(mt.get("mcts_cohort_macro_n", 0) or 0)
        leak["replay_from_ancestor_ms"] = float(
            mt.get("replay_from_ancestor_ms", leak.get("replay_from_ancestor_ms", 0.0)) or 0.0
        )
        leak["path_compose_ms"] = float(
            mt.get(
                "path_compose_ms",
                propose_stats.get(
                    "path_compose_ms", leak.get("path_compose_ms", 0.0)
                ),
            )
            or 0.0
        )
        leak["path_refine_ms"] = float(
            mt.get(
                "path_refine_ms",
                propose_stats.get(
                    "path_refine_ms", leak.get("path_refine_ms", 0.0)
                ),
            )
            or 0.0
        )
        leak["path_probe_skip"] = int(
            mt.get("path_probe_skip", leak.get("path_probe_skip", 0)) or 0
        )
        visits = []
        for rid in range(8):
            v = int(
                mt.get(f"rule_id_amaf_{rid}")
                or propose_stats.get(f"rule_id_amaf_{rid}")
                or 0
            )
            if v > 0:
                visits.append(rid)
        if not visits and isinstance(mt, dict):
            for k, v in mt.items():
                if str(k).startswith("amaf_rid_") and int(v or 0) > 0:
                    try:
                        visits.append(int(str(k).split("_")[-1]))
                    except ValueError:
                        pass
        leak["rule_id_amaf_visits"] = int(len(set(visits)))
        preset_visits = []
        for pid in range(8):
            v = int(
                mt.get(f"preset_amaf_{pid}")
                or propose_stats.get(f"preset_amaf_{pid}")
                or 0
            )
            if v > 0:
                preset_visits.append(pid)
        leak["preset_amaf_visits"] = int(len(set(preset_visits)))
        leak["cache_invalidate_preset"] = int(
            mt.get("cache_invalidate_preset", leak.get("cache_invalidate_preset", 0))
            or 0
        )
    leak["archive_mix_floor_hits"] = max(
        int(leak.get("archive_mix_floor_hits", 0) or 0),
        int(propose_stats.get("archive_mix_floor_hits", 0) or 0),
    )
    leak["cluster_copy_mix_floor_hits"] = max(
        int(leak.get("cluster_copy_mix_floor_hits", 0) or 0),
        int(propose_stats.get("cluster_copy_mix_floor_hits", 0) or 0),
    )
    leak["archive_mix_skip_reason"] = str(
        propose_stats.get("archive_mix_skip_reason", leak.get("archive_mix_skip_reason", ""))
        or ""
    )
    leak["motif_floor_active"] = int(
        propose_stats.get("motif_floor_active", leak.get("motif_floor_active", 0)) or 0
    )
    leak["archive_mix_attempt_n"] = max(
        int(leak.get("archive_mix_attempt_n", 0) or 0),
        int(propose_stats.get("archive_mix_attempt_n", 0) or 0),
    )
    leak["motif_clique_full_hits"] = max(
        int(leak.get("motif_clique_full_hits", 0) or 0),
        int(propose_stats.get("motif_clique_full_hits", 0) or 0),
    )
    leak["motif_graph_leader_hit_n"] = max(
        int(leak.get("motif_graph_leader_hit_n", 0) or 0),
        int(propose_stats.get("motif_graph_leader_hit_n", 0) or 0),
    )
    leak["motif_graph_follower_miss_n"] = max(
        int(leak.get("motif_graph_follower_miss_n", 0) or 0),
        int(propose_stats.get("motif_graph_follower_miss_n", 0) or 0),
    )
    leak["motif_compose_accepted_size"] = max(
        int(leak.get("motif_compose_accepted_size", 0) or 0),
        int(propose_stats.get("motif_compose_accepted_size", 0) or 0),
    )
    for hk in (
        "lock_n_compose",
        "lock_n_refine",
        "lock_n_final",
        "lock_n_materialize",
        "refine_lock_hold",
        "refine_lock_escape",
        "refine_lock_n",
        "trial_packed_anchored_n",
        "trial_packed_float_skip_n",
        "hybrid_pick_trials",
        "hybrid_pick_wins",
        "hybrid_pick_reject_indep",
        "hybrid_pick_reject_area",
        "hybrid_pick_join_soft",
        "hybrid_pick_survive_soft",
        "hybrid_pick_sticky_soft",
        "hybrid_pick_adj_soft",
        "motif_adj_hits",
        "wang_nearest_n",
        "wang_edge_agree",
        "wang_corner_hits",
        "motif_cross_join_n",
        "lock_new_n",
        "lock_inc_n",
        "lock_n_realize",
        "motif_beam_wins",
        "motif_beam_trials",
        "compose_motif_hold",
        "foreign_clear_fail_sheet",
        "foreign_clear_fail_obs",
        "foreign_clear_fail_empty",
        "motif_scene_max_sz_pre",
        "motif_scene_max_sz_post",
        "hollow_pattern_locks",
        "pre_refine_lock_reject",
        "hollow_join_lock_sets",
        "hollow_lock_board_retry",
        "hollow_lock_board_hit",
        "hollow_lock_void_retry",
        "hollow_lock_void_hit",
        "hollow_void_core_locks",
        "hollow_void_core_pick",
        "join_in_nest_pin",
        "void_scene_in_nest_pin",
        "void_scene_lock_accept",
        "star_stitch_n",
        "star_stitch_members",
        "star_spoke_n",
        "star_mid_unique_n",
        "path_join_labeled_n",
        "path_join_mid_unique_n",
        "path_join_priority_n",
        "join_stack_n",
        "stale_join_mid_n",
        "path_upsert_prefer_gap",
        "wang_rank_tie_n",
        "wang_rank_flip_n",
        "cohort_void_rank_n",
        "motif_cohort_sig",
        "cache_invalidate_cohort",
        "cache_key_cohort_sig",
        "cache_hit_inject",
        "motif_beam_sets",
        "motif_join_n",
        "motif_graph_hit_n",
        "motif_union_lock_n",
        "motif_union_beam_prepend",
        "motif_union_beam_win",
        "motif_union_hollow_tried",
        "motif_union_hollow_win",
        "motif_union_hollow_skip_beamed",
        "motif_union_hollow_after_beam_loss",
        "place_cohort_ready",
        "place_cohort_ready_hard",
        "place_cohort_specs_n",
        "path_credit_n",
        "macro_path_motif_soft",
        "macro_path_overlap_skip",
        "packing_clear_native_n",
        "packing_clear_from_shapely_n",
        "ray_anchor_native_n",
        "ray_anchor_from_shapely_n",
        "region_from_shapely_n",
        "propose_geom_reuse",
        "densify_obs_reuse",
        "best_pack_overlap_reject",
        "cache_key_compose_sz",
        "cache_key_cohort_sig",
        "cache_key_lock_fp",
        "cache_invalidate_compose",
        "cohort_sig_amaf_visits",
        "mcts_cohort_macro_n",
        "lock_same_iter_cr",
        "lock_same_iter_crm",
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
        "grow_classify_seed_n",
        "grow_classify_mapped_n",
        "grow_classify_unmapped_n",
        "soft_incumbent_n",
        "grow_order_tier_n",
        "grow_adj_order",
        "w1_packed_penetrating",
        "w1_obstacle_sot",
        "w1_packed_rebuilt_n",
        "beamed_won_n",
        "hollow_lock_retry_n",
        "motif_union_hollow_after_beam_loss",
        "motif_lock_bonded_max",
        "full_motif_clear",
        "fallback_leader",
        "leader_fail",
        "collide_at_pole",
        "collide_topo",
        "same_gid_dual_rel_fail",
        "lattice_anchors_added",
        "lattice_anchors_kept",
        "motif_coemit_followers",
        "foreign_clear_fail_sheet",
        "foreign_clear_fail_obs",
        "foreign_clear_fail_empty",
        "soft_foreign_incumbent_n",
        "foreign_clear_soft_ok",
        "cohort_sig_amaf_visits",
    ):
        if hk in propose_stats:
            if hk.startswith("lock_survive"):
                leak[hk] = float(propose_stats.get(hk, leak.get(hk, 1.0)) or 1.0)
            elif hk.startswith("hybrid_pick_") or hk.startswith("refine_lock"):
                leak[hk] = int(leak.get(hk, 0) or 0) + int(propose_stats.get(hk, 0) or 0)
            else:
                leak[hk] = max(
                    int(leak.get(hk, 0) or 0),
                    int(propose_stats.get(hk, 0) or 0),
                )
    if "lock_survive_refine" in propose_stats:
        leak["lock_survive_refine"] = max(
            float(leak.get("lock_survive_refine", 0.0) or 0.0),
            float(propose_stats.get("lock_survive_refine", 0.0) or 0.0),
        )
    # M0: same-iter co-occurrence (this propose_stats snapshot, not cross-iter max).
    _iter_c = int(propose_stats.get("motif_compose_accepted_size", 0) or 0)
    if _iter_c <= 0:
        _iter_c = int(propose_stats.get("lock_n_compose", 0) or 0)
    _iter_r = int(propose_stats.get("lock_n_refine", 0) or 0)
    _iter_m = int(propose_stats.get("lock_n_materialize", 0) or 0)
    leak["lock_iter_c"] = int(_iter_c)
    leak["lock_iter_r"] = int(_iter_r)
    leak["lock_iter_m"] = int(_iter_m)
    _same_cr = 1 if (_iter_c >= 2 and _iter_r >= 2) else 0
    _same_crm = 1 if (_iter_c >= 2 and _iter_r >= 2 and _iter_m >= 2) else 0
    leak["lock_same_iter_cr"] = max(
        int(leak.get("lock_same_iter_cr", 0) or 0), int(_same_cr)
    )
    leak["lock_same_iter_crm"] = max(
        int(leak.get("lock_same_iter_crm", 0) or 0), int(_same_crm)
    )
    # Plan alias: seq_clear → sequential clear-fail count.
    leak["seq_clear"] = max(
        int(leak.get("seq_clear", 0) or 0),
        int(leak.get("motif_sequential_clear_fail", 0) or 0),
        int(propose_stats.get("motif_sequential_clear_fail", 0) or 0),
    )
    leak["archive_mix_pin_survive_n"] = max(
        int(leak.get("archive_mix_pin_survive_n", 0) or 0),
        int(propose_stats.get("archive_mix_pin_survive_n", 0) or 0),
    )
    leak["motif_sequential_full"] = max(
        int(leak.get("motif_sequential_full", 0) or 0),
        int(propose_stats.get("motif_sequential_full", 0) or 0),
    )
    leak["motif_sequential_skipped_missing"] = max(
        int(leak.get("motif_sequential_skipped_missing", 0) or 0),
        int(propose_stats.get("motif_sequential_skipped_missing", 0) or 0),
    )
    leak["motif_sequential_clear_fail"] = max(
        int(leak.get("motif_sequential_clear_fail", 0) or 0),
        int(propose_stats.get("motif_sequential_clear_fail", 0) or 0),
    )
    leak["motif_sequential_packing_clear"] = max(
        int(leak.get("motif_sequential_packing_clear", 0) or 0),
        int(propose_stats.get("motif_sequential_packing_clear", 0) or 0),
    )
    leak["motif_sequential_partial"] = max(
        int(leak.get("motif_sequential_partial", 0) or 0),
        int(propose_stats.get("motif_sequential_partial", 0) or 0),
    )
    leak["motif_sequential_rcl"] = max(
        int(leak.get("motif_sequential_rcl", 0) or 0),
        int(propose_stats.get("motif_sequential_rcl", 0) or 0),
    )
    hist = (
        propose_stats.get("kind_survive_hist")
        or (propose_stats.get("mcts") or {}).get("kind_survive_hist")
        or leak.get("kind_survive_hist")
        or [0, 0, 0, 0]
    )
    if isinstance(hist, (list, tuple)):
        leak["kind_survive_hist"] = [int(x) for x in list(hist)[:4]]
        while len(leak["kind_survive_hist"]) < 4:
            leak["kind_survive_hist"].append(0)
    reloc = propose_stats.get("relocate") or leak.get("relocate") or {}
    if isinstance(reloc, dict):
        leak["relocate_attempted"] = max(
            int(leak.get("relocate_attempted", 0) or 0),
            int(reloc.get("attempted", 0) or 0),
        )
        leak["relocate_accepted"] = max(
            int(leak.get("relocate_accepted", 0) or 0),
            int(reloc.get("accepted", 0) or 0),
        )
        leak["relocate_moved"] = max(
            int(leak.get("relocate_moved", 0) or 0),
            int(reloc.get("moved", 0) or 0),
        )
    se2 = propose_stats.get("local_se2") or leak.get("local_se2") or {}
    if isinstance(se2, dict):
        leak["local_se2_attempted"] = max(
            int(leak.get("local_se2_attempted", 0) or 0),
            int(se2.get("attempted", 0) or 0),
        )
        leak["local_se2_moved"] = max(
            int(leak.get("local_se2_moved", 0) or 0),
            int(se2.get("moved", 0) or 0),
        )
        leak["pole_distance_delta"] = float(
            se2.get("pole_distance_delta", leak.get("pole_distance_delta", 0.0))
            or 0.0
        )
        leak["hole_open_away"] = max(
            int(leak.get("hole_open_away", 0) or 0),
            int(se2.get("hole_open_away", 0) or 0),
        )
        leak["se2_final_overlap_fail"] = max(
            int(leak.get("se2_final_overlap_fail", 0) or 0),
            int(se2.get("se2_final_overlap_fail", 0) or 0),
        )
        leak["se2_overlap_restored"] = max(
            int(leak.get("se2_overlap_restored", 0) or 0),
            int(se2.get("se2_overlap_restored", 0) or 0),
        )
        leak["scene_vs_penetrating_mismatch"] = max(
            int(leak.get("scene_vs_penetrating_mismatch", 0) or 0),
            int(se2.get("scene_vs_penetrating_mismatch", 0) or 0),
        )
    leak["arch_pref_n"] = max(
        int(leak.get("arch_pref_n", 0) or 0),
        int(propose_stats.get("arch_pref_n", 0) or 0),
    )
    leak["niche_feed_placed"] = max(
        int(leak.get("niche_feed_placed", 0) or 0),
        int(propose_stats.get("niche_feed_placed", 0) or 0),
    )
    densify = propose_stats.get("densify_stats") or {}
    if isinstance(densify, dict):
        leak["part_hole_raw_n"] = max(
            int(leak.get("part_hole_raw_n", 0) or 0),
            int(densify.get("part_hole_raw_n", 0) or 0),
        )
        leak["part_hole_free_survived"] = max(
            int(leak.get("part_hole_free_survived", 0) or 0),
            int(densify.get("part_hole_free_survived", 0) or 0),
        )
        leak["part_hole_pocket_kept"] = max(
            int(leak.get("part_hole_pocket_kept", 0) or 0),
            int(densify.get("part_hole_pocket_kept", 0) or 0),
        )
        leak["free_comp_n"] = max(
            int(leak.get("free_comp_n", 0) or 0),
            int(densify.get("free_comp_n", 0) or 0),
        )
    leak["post_pack_indep_fail"] = max(
        int(leak.get("post_pack_indep_fail", 0) or 0),
        int(propose_stats.get("post_pack_indep_fail", 0) or 0),
    )
    leak["multi_pole_count"] = max(
        int(leak.get("multi_pole_count", 0) or 0),
        int(
            (propose_stats.get("densify_stats") or {}).get("multi_pole_count", 0)
            or propose_stats.get("multi_pole_count", 0)
            or 0
        ),
    )
    leak["archive_pin_pair_restore_n"] = max(
        int(leak.get("archive_pin_pair_restore_n", 0) or 0),
        int(propose_stats.get("archive_pin_pair_restore_n", 0) or 0),
    )
    leak["compose_motif_hold"] = max(
        int(leak.get("compose_motif_hold", 0) or 0),
        int(propose_stats.get("compose_motif_hold", 0) or 0),
    )
    leak["cluster_copy_pair_lock"] = max(
        int(leak.get("cluster_copy_pair_lock", 0) or 0),
        int(propose_stats.get("cluster_copy_pair_lock", 0) or 0),
    )
    leak["cluster_copy_nest_retry"] = max(
        int(leak.get("cluster_copy_nest_retry", 0) or 0),
        int(propose_stats.get("cluster_copy_nest_retry", 0) or 0),
    )
    leak["cluster_copy_graph_n"] = max(
        int(leak.get("cluster_copy_graph_n", 0) or 0),
        int(propose_stats.get("cluster_copy_graph_n", 0) or 0),
    )
    leak["cluster_copy_nest_n"] = max(
        int(leak.get("cluster_copy_nest_n", 0) or 0),
        int(propose_stats.get("cluster_copy_nest_n", 0) or 0),
    )
    leak["hollow_cc_gap"] = max(
        int(leak.get("hollow_cc_gap", 0) or 0),
        int(propose_stats.get("hollow_cc_gap", 0) or 0),
    )
    leak["hollow_pattern_locks"] = max(
        int(leak.get("hollow_pattern_locks", 0) or 0),
        int(propose_stats.get("hollow_pattern_locks", 0) or 0),
    )
    leak["motif_packing_score_boost_n"] = max(
        int(leak.get("motif_packing_score_boost_n", 0) or 0),
        int(propose_stats.get("motif_packing_score_boost_n", 0) or 0),
    )
    leak["void_scale_applied"] = float(
        propose_stats.get("void_scale_applied", leak.get("void_scale_applied", 0.0)) or 0.0
    )
    leak["colonize_skipped"] = int(
        propose_stats.get("colonize_skipped", leak.get("colonize_skipped", 0)) or 0
    )
    leak["macro_path_candidate"] = int(
        mt.get("macro_path_candidate", leak.get("macro_path_candidate", 0)) or 0
    ) if isinstance(mt, dict) else int(leak.get("macro_path_candidate", 0) or 0)
    leak["archive_ref_origin_n"] = int(
        propose_stats.get("archive_ref_origin_n", leak.get("archive_ref_origin_n", 0)) or 0
    )
    leak["archive_mix_reject_n"] = int(
        leak.get("archive_mix_reject_n", 0) or 0
    ) + int(propose_stats.get("archive_mix_reject_n", 0) or 0)
    leak["refine_score_accept"] = int(
        propose_stats.get("refine_score_accept", leak.get("refine_score_accept", 0)) or 0
    )
    leak["propose_ms"] = float(
        propose_stats.get("propose_ms", leak.get("propose_ms", 0.0)) or 0.0
    )
    leak["compose_ms"] = float(
        propose_stats.get("compose_ms", leak.get("compose_ms", 0.0)) or 0.0
    )
    leak["mpg_ms"] = float(
        propose_stats.get("mpg_ms", leak.get("mpg_ms", 0.0)) or 0.0
    )
    leak["mpg_xform_ms"] = float(
        propose_stats.get("mpg_xform_ms", leak.get("mpg_xform_ms", 0.0)) or 0.0
    )
    leak["mpg_valid_ms"] = float(
        propose_stats.get("mpg_valid_ms", leak.get("mpg_valid_ms", 0.0)) or 0.0
    )
    leak["mpg_edge_ms"] = float(
        propose_stats.get("mpg_edge_ms", leak.get("mpg_edge_ms", 0.0)) or 0.0
    )
    leak["mpg_poly_ms"] = float(
        propose_stats.get("mpg_poly_ms", leak.get("mpg_poly_ms", 0.0)) or 0.0
    )
    leak["mpg_attract_ms"] = float(
        propose_stats.get("mpg_attract_ms", leak.get("mpg_attract_ms", 0.0)) or 0.0
    )
    leak["mpg_apply_ms"] = float(
        propose_stats.get("mpg_apply_ms", leak.get("mpg_apply_ms", 0.0)) or 0.0
    )
    leak["mpg_ctx_ms"] = float(
        propose_stats.get("mpg_ctx_ms", leak.get("mpg_ctx_ms", 0.0)) or 0.0
    )
    leak["mpg_edges_count_ms"] = float(
        propose_stats.get("mpg_edges_count_ms", leak.get("mpg_edges_count_ms", 0.0))
        or 0.0
    )
    leak["mpg_sweep_pairs"] = int(
        propose_stats.get("mpg_sweep_pairs", leak.get("mpg_sweep_pairs", 0)) or 0
    )
    leak["mpg_gjk_evals"] = int(
        propose_stats.get("mpg_gjk_evals", leak.get("mpg_gjk_evals", 0)) or 0
    )
    leak["post_ms"] = float(
        propose_stats.get("post_ms", leak.get("post_ms", 0.0)) or 0.0
    )
    leak["se2_ms"] = float(
        propose_stats.get("se2_ms", leak.get("se2_ms", 0.0)) or 0.0
    )
    leak["qp_ms"] = float(
        propose_stats.get("qp_ms", leak.get("qp_ms", 0.0)) or 0.0
    )
    if isinstance(mt, dict) and "cheap_cache_hit" in mt:
        leak["cheap_cache_hit"] = int(mt.get("cheap_cache_hit", 0) or 0)
    else:
        leak["cheap_cache_hit"] = int(
            propose_stats.get("cheap_cache_hit", leak.get("cheap_cache_hit", 0)) or 0
        )
    if isinstance(mt, dict) and "cheap_cache_lookup" in mt:
        leak["cheap_cache_lookup"] = int(mt.get("cheap_cache_lookup", 0) or 0)
    else:
        leak["cheap_cache_lookup"] = int(
            propose_stats.get(
                "cheap_cache_lookup", leak.get("cheap_cache_lookup", 0)
            )
            or 0
        )
    leak["fit_in_r"] = float(
        propose_stats.get("fit_in_r", leak.get("fit_in_r", 0.0)) or 0.0
    )
    leak["fit_need_r"] = float(
        propose_stats.get("fit_need_r", leak.get("fit_need_r", 0.0)) or 0.0
    )
    leak["fit_need_w"] = float(
        propose_stats.get("fit_need_w", leak.get("fit_need_w", 0.0)) or 0.0
    )
    leak["fit_slack"] = float(leak["fit_in_r"]) - float(leak["fit_need_r"])
    # R1: compose→compose slack Δ (prev stored on propose_stats across iters).
    prev_slack = propose_stats.get("fit_slack_prev")
    if prev_slack is None:
        leak["fit_slack_d"] = 0.0
    else:
        leak["fit_slack_d"] = float(leak["fit_slack"]) - float(prev_slack)
    propose_stats["fit_slack_prev"] = float(leak["fit_slack"])
    leak["hole_open_dfit"] = float(
        propose_stats.get("hole_open_dfit", leak.get("hole_open_dfit", 0.0)) or 0.0
    )
    leak["hole_open_slack_would_restore"] = int(
        propose_stats.get(
            "hole_open_slack_would_restore",
            leak.get("hole_open_slack_would_restore", 0),
        )
        or 0
    )
    dens_for_skip = propose_stats.get("densify_stats") or {}
    skip_cloud = propose_stats.get("free_space_cloud_skip")
    if not skip_cloud and isinstance(dens_for_skip, dict):
        skip_cloud = dens_for_skip.get("free_space_cloud_skip")
    leak["free_space_cloud_skip"] = str(
        skip_cloud or leak.get("free_space_cloud_skip", "") or ""
    )
    leak["void_core_fat_free"] = int(
        propose_stats.get("void_core_fat_free", leak.get("void_core_fat_free", 0)) or 0
    )
    leak["fits_part"] = int(
        propose_stats.get("fits_part", leak.get("fits_part", 1)) or 0
    )
    dens = propose_stats.get("densify_stats") or {}
    if isinstance(dens, dict):
        skip = dens.get("motif_skip") or propose_stats.get("motif_skip") or {}
    else:
        skip = propose_stats.get("motif_skip") or {}
    if isinstance(skip, dict):
        for fk in (
            "fit_void_inradius",
            "fit_obs_inradius",
            "fit_part_max_extent",
            "fit_bound_inradius",
            "fit_bound_need",
            "fit_bound_ok",
        ):
            leak[fk] = int(skip.get(fk, leak.get(fk, 0)) or 0)
    leak["graph_edges_n"] = int(
        propose_stats.get("graph_edges_n", leak.get("graph_edges_n", 0)) or 0
    )
    leak["graph_valid_n"] = int(
        propose_stats.get("graph_valid_n", leak.get("graph_valid_n", 0)) or 0
    )
    leak["dfs_loose_ms"] = float(
        propose_stats.get("dfs_loose_ms", leak.get("dfs_loose_ms", 0.0)) or 0.0
    )
    leak["finalize_ms"] = float(
        propose_stats.get("finalize_ms", leak.get("finalize_ms", 0.0)) or 0.0
    )
    leak["ray_ms"] = float(
        propose_stats.get("ray_ms", leak.get("ray_ms", 0.0)) or 0.0
    )
    leak["valid_flags_ms"] = float(
        propose_stats.get("valid_flags_ms", leak.get("valid_flags_ms", 0.0)) or 0.0
    )
    leak["colonize_ms"] = float(
        propose_stats.get("colonize_ms", leak.get("colonize_ms", 0.0)) or 0.0
    )
    leak["erosion_ms"] = float(
        propose_stats.get("erosion_ms", leak.get("erosion_ms", 0.0)) or 0.0
    )
    leak["pocket_ms"] = float(
        propose_stats.get("pocket_ms", leak.get("pocket_ms", 0.0)) or 0.0
    )
    dens_pf = propose_stats.get("densify_stats") or {}
    if not isinstance(dens_pf, dict):
        dens_pf = {}
    leak["prefilter_batch_n"] = int(
        dens_pf.get(
            "prefilter_batch_n",
            propose_stats.get("prefilter_batch_n", leak.get("prefilter_batch_n", 0)),
        )
        or 0
    )


@dataclass
class VoidLeakGatherCtx:
    """Inputs for void-leak assembly (build_graph + evaluator)."""

    graph: Any
    polys: list
    group_id: list
    transform: list
    free_info: Any
    free_poly: Any
    selected_nest: Sequence
    selected_polys: Sequence
    refine_scores: Sequence[float]
    propose_stats: dict
    plateau: Any
    pin_stats: Mapping[str, Any]
    pin_all_blocked_streak: int
    n_void_nest: int
    boost_hits: Mapping[str, int]
    void_pole_near_diag_ratio: float = 0.25
    proposer_counts: Mapping[str, int] | None = None
    sheet_diag: float = 0.0
    void_elite_by_group: dict | None = None
    void_elite_count_fn: Any = None
    mcts_telem: dict | None = None
    mcts_runner: Any = None
    sheet: Any = None


def gather_void_leak_inputs(ctx: VoidLeakGatherCtx) -> tuple[str, dict]:
    """Compute void-leak inputs and call assemble_void_leak (R1)."""
    propose_stats = ctx.propose_stats
    proposer_counts = ctx.proposer_counts or {}
    proposed_map = propose_stats.get("proposed_by_group") or {}
    proposed_list = (
        [proposed_map[g] for g in sorted(proposed_map)]
        if proposed_map else None
    )
    pole_radius = void_pole_near_radius(
        float(ctx.sheet_diag), float(ctx.void_pole_near_diag_ratio),
    )
    target_pt = getattr(ctx.free_info, "target_pt", None)
    n_props_pole = count_props_near_pole(proposed_list, target_pt, pole_radius)
    n_void_refine = count_selected_in_free(
        ctx.polys, ctx.selected_polys, ctx.free_poly,
    )
    n_void_props = count_props_in_free(proposed_list, ctx.free_poly)
    n_void_graph = int(propose_stats.get("graph_void_n", -1) or -1)
    if n_void_graph < 0:
        n_void_graph = count_graph_in_free(ctx.polys, ctx.free_poly)
    zones = propose_stats.get("zones_used") or []
    hijack = int(zones_have_void_hijack(zones))
    outline_cov = float(propose_stats.get("outline_cov", 0.0))
    sat_override = int(bool(propose_stats.get("sat_override", False)))
    rim_progress = float(propose_stats.get("rim_progress", 0.0))
    zone_snip = ",".join(str(z) for z in zones[:4])
    pf_em = int(
        proposer_counts.get("_pocket_fit_emitted", 0)
        or proposer_counts.get("pocket_fit", 0)
    )
    pf_att = int(proposer_counts.get("_pocket_fit_attempted", 0))
    pf_sel = int(proposer_counts.get("_pocket_fit_selected", 0))
    pf_surv = int(proposer_counts.get("_pocket_fit_survival_pct", -1))
    densify = propose_stats.get("densify_stats") or {}
    for _rk in (
        "ray_anchor_native_n",
        "ray_anchor_from_shapely_n",
        "region_from_shapely_n",
        "propose_geom_reuse",
        "densify_obs_reuse",
        "packing_clear_native_n",
        "packing_clear_from_shapely_n",
        "motif_coemit_followers",
        "foreign_clear_fail_sheet",
        "foreign_clear_fail_obs",
        "foreign_clear_fail_empty",
        "soft_foreign_incumbent_n",
    ):
        if _rk in densify and _rk not in propose_stats:
            propose_stats[_rk] = densify[_rk]
    densify_f = int(densify.get("fired", proposer_counts.get("_densify_fired", 0)))
    densify_a = int(
        densify.get("accepted", proposer_counts.get("_densify_accepted", 0))
    )
    densify_reason = densify.get("densify_reason")
    hijack_over = int(densify.get("void_hijack_over_mcts", 0) or 0)
    if hijack_over and ctx.mcts_telem is not None:
        ctx.mcts_telem["void_hijack_over_mcts"] = int(
            ctx.mcts_telem.get("void_hijack_over_mcts", 0)
        ) + hijack_over
    pocket_skip = densify.get("pocket_skip") or propose_stats.get("pocket_skip") or []
    if isinstance(pocket_skip, str):
        pocket_skip = [pocket_skip]
    skip_snip = ",".join(str(s) for s in list(pocket_skip)[:4])
    boost_hits = ctx.boost_hits or {}
    pocket_key_hits = int(boost_hits.get("pocket_keys", 0))
    motif_key_hits = int(boost_hits.get("motif_keys", 0))
    small_hits = int(boost_hits.get("small_part", 0))
    island_hits = int(boost_hits.get("void_island", 0))
    nest_refine_delta = int(ctx.n_void_nest) - int(n_void_refine)
    proposer_keys = propose_stats.get("proposer_keys") or densify.get("proposer_keys") or {}
    emitted_bp = dict(propose_stats.get("emitted_by_proposer") or {})
    for name, n in (densify.get("emitted_by_proposer") or {}).items():
        emitted_bp[name] = max(int(emitted_bp.get(name, 0)), int(n))
    if not emitted_bp and densify.get("emitted_by_proposer"):
        emitted_bp = dict(densify.get("emitted_by_proposer") or {})
    pool_bp = dict(propose_stats.get("pool_by_proposer") or {})
    for name, n in (densify.get("pool_by_proposer") or {}).items():
        pool_bp[name] = max(int(pool_bp.get(name, 0)), int(n))
    if not pool_bp and densify.get("pool_by_proposer"):
        pool_bp = dict(densify.get("pool_by_proposer") or {})
    nest_bp = count_selected_by_proposer(
        ctx.transform, ctx.selected_nest, proposer_keys,
    )
    refine_bp = count_selected_by_proposer(
        ctx.transform, ctx.selected_polys, proposer_keys,
    )
    prop_accept = format_prop_accept(emitted_bp, pool_bp, nest_bp, refine_bp)
    pocket_by_tag = dict(
        propose_stats.get("pocket_by_tag") or densify.get("pocket_by_tag") or {}
    )
    elite_seeded = int(propose_stats.get("void_elite_seeded", 0))
    elite_next = 0
    if ctx.void_elite_by_group is not None and ctx.void_elite_count_fn is not None:
        elite_next = int(ctx.void_elite_count_fn(ctx.void_elite_by_group))
    cc_e = int(emitted_bp.get("cluster_copy", 0))
    cc_p = int(pool_bp.get("cluster_copy", 0))
    if (cc_e > 0 or cc_p > 0) and ctx.mcts_telem is not None:
        ctx.mcts_telem["place_motif_ok"] = int(
            ctx.mcts_telem.get("place_motif_ok", 0)
        ) + 1
    sp_e = int(emitted_bp.get("side_pack", 0))
    sp_p = int(pool_bp.get("side_pack", 0))
    fsc_e = int(emitted_bp.get("free_space_cloud", 0))
    fsc_p = int(pool_bp.get("free_space_cloud", 0))
    n_patterns = int(densify.get("cluster_patterns", 0))
    attract_edges = int(propose_stats.get("attract_edges", 0) or 0)
    if attract_edges <= 0:
        if hasattr(ctx.graph, "attract_edge_count"):
            attract_edges = int(ctx.graph.attract_edge_count())
        else:
            attract_edges = sum(len(row) for row in ctx.graph.attract) // 2
    sel_set = set(int(i) for i in ctx.selected_polys)
    attract_pairs_selected = 0
    attract_bonus = 0.0
    n_attract = int(ctx.graph.size()) if hasattr(ctx.graph, "size") else 0
    for i in sel_set:
        if i < 0 or i >= n_attract:
            continue
        row = (
            ctx.graph.attract_row(i)
            if hasattr(ctx.graph, "attract_row")
            else ctx.graph.attract[i]
        )
        for e in row:
            j = int(e.target)
            if j > i and j in sel_set:
                attract_pairs_selected += 1
                attract_bonus += float(e.w)
    if ctx.mcts_runner is not None and getattr(ctx.mcts_runner, "agent", None) is not None:
        agent = ctx.mcts_runner.agent
        if ctx.mcts_telem is not None:
            ctx.mcts_telem["amaf_hits"] = int(agent.telem.get("amaf_hits", 0) or 0)
            ctx.mcts_telem["amaf_miss"] = int(agent.telem.get("amaf_miss", 0) or 0)
            ctx.mcts_telem["amaf_free_kind_decay"] = int(
                agent.telem.get("amaf_free_kind_decay", 0) or 0
            )
            ctx.mcts_telem["amaf_pole_floor"] = int(
                agent.telem.get("amaf_pole_floor", 0) or 0
            )
            ctx.mcts_telem["amaf_cohort_fallback"] = int(
                agent.telem.get("amaf_cohort_fallback", 0) or 0
            )
            ctx.mcts_telem["amaf_age_apply"] = int(
                agent.telem.get("amaf_age_apply", 0) or 0
            )
            ctx.mcts_telem["amaf_age_max"] = int(
                agent.telem.get("amaf_age_max", 0) or 0
            )
            # G0: current-iter overwrite (match C++ / propose_stats).
            ctx.mcts_telem["mcts_cohort_macro_n"] = int(
                agent.telem.get("mcts_cohort_macro_n", 0) or 0
            )
        propose_stats["amaf_hits"] = int(agent.telem.get("amaf_hits", 0) or 0)
        propose_stats["amaf_miss"] = int(agent.telem.get("amaf_miss", 0) or 0)
        propose_stats["amaf_free_kind_decay"] = int(
            agent.telem.get("amaf_free_kind_decay", 0) or 0
        )
        propose_stats["amaf_pole_floor"] = int(
            agent.telem.get("amaf_pole_floor", 0) or 0
        )
        propose_stats["amaf_cohort_fallback"] = int(
            agent.telem.get("amaf_cohort_fallback", 0) or 0
        )
        propose_stats["amaf_age_apply"] = int(
            agent.telem.get("amaf_age_apply", 0) or 0
        )
        propose_stats["amaf_age_max"] = int(
            agent.telem.get("amaf_age_max", 0) or 0
        )
        propose_stats["mcts_cohort_macro_n"] = int(
            agent.telem.get("mcts_cohort_macro_n", 0) or 0
        )
        propose_stats["survive_tie_n"] = int(
            agent.telem.get("survive_tie_n", 0) or 0
        )
        propose_stats["extend_scaled_n"] = int(
            agent.telem.get("extend_scaled_n", 0) or 0
        )
        propose_stats["extend_dropped_n"] = int(
            agent.telem.get("extend_dropped_n", 0) or 0
        )
        propose_stats["conflict_p_soft_n"] = int(
            agent.telem.get("conflict_p_soft_n", 0) or 0
        )
        propose_stats["conflict_p_mean"] = float(
            agent.telem.get("conflict_p_mean", 0.0) or 0.0
        )
        if ctx.mcts_telem is not None:
            ctx.mcts_telem["extend_scaled_n"] = int(
                propose_stats["extend_scaled_n"]
            )
            ctx.mcts_telem["conflict_p_soft_n"] = int(
                propose_stats["conflict_p_soft_n"]
            )
            ctx.mcts_telem["conflict_p_mean"] = float(
                propose_stats["conflict_p_mean"]
            )
    if ctx.mcts_telem is not None:
        propose_stats["browse_jump"] = int(ctx.mcts_telem.get("browse_jump", 0) or 0)
        propose_stats["motif_nest_credit"] = int(
            ctx.mcts_telem.get("motif_nest_credit", 0) or 0
        )
    if ctx.mcts_runner is not None:
        propose_stats["niche_hits"] = int(ctx.mcts_runner.niche_archive.total_hits())
    apply_pairing_edge_slot_census(
        propose_stats,
        free_info=ctx.free_info,
        transforms=ctx.transform,
        selected=ctx.selected_polys or ctx.selected_nest,
        sheet=ctx.sheet,
    )
    payload = VoidLeakPayload(
        free_kind=ctx.free_info.kind,
        max_void_ratio=float(ctx.free_info.max_void_ratio),
        n_void_props=n_void_props,
        n_props_pole=n_props_pole,
        hijack=hijack,
        n_void_graph=n_void_graph,
        n_void_nest=int(ctx.n_void_nest),
        n_void_refine=n_void_refine,
        nest_refine_delta=nest_refine_delta,
        outline_cov=outline_cov,
        sat_override=sat_override,
        rim_progress=rim_progress,
        plateau=ctx.plateau,
        pin_all_blocked_streak=int(ctx.pin_all_blocked_streak),
        propose_stats=propose_stats,
        zones=zones,
        pf_em=pf_em,
        pf_att=pf_att,
        pf_sel=pf_sel,
        pin_stats=ctx.pin_stats,
        pf_surv=pf_surv,
        pocket_key_hits=pocket_key_hits,
        motif_key_hits=motif_key_hits,
        island_hits=island_hits,
        small_hits=small_hits,
        densify_f=densify_f,
        densify_a=densify_a,
        densify_reason=densify_reason,
        pocket_skip=pocket_skip,
        emitted_bp=emitted_bp,
        pool_bp=pool_bp,
        nest_bp=nest_bp,
        refine_bp=refine_bp,
        pocket_by_tag=pocket_by_tag,
        prop_accept=prop_accept,
        densify=densify,
        elite_seeded=elite_seeded,
        elite_next=elite_next,
        cc_e=cc_e,
        cc_p=cc_p,
        sp_e=sp_e,
        sp_p=sp_p,
        fsc_e=fsc_e,
        fsc_p=fsc_p,
        n_patterns=n_patterns,
        attract_edges=attract_edges,
        attract_pairs_selected=attract_pairs_selected,
        attract_bonus=attract_bonus,
        zone_snip=zone_snip,
        skip_snip=skip_snip,
    )
    return assemble_void_leak(payload)


def archive_void_elite_transforms(
    *,
    selected_nest: Sequence[int],
    selected_refine: Sequence[int],
    polys: Sequence,
    transforms: Sequence,
    group_ids: Sequence[int],
    free_poly,
    scores: Sequence[float] | None,
    max_keep: int = 32,
    enabled: bool = True,
) -> dict[int, list[np.ndarray]]:
    """Top-scoring nest-void losers (missing from refine) → next-iter elite seeds."""
    if not enabled or free_poly is None or getattr(free_poly, "is_empty", True):
        return {}
    refine_set = set(int(i) for i in selected_refine)
    scored: list[tuple[float, int]] = []
    for v in selected_nest:
        vi = int(v)
        if vi in refine_set:
            continue
        if not centroid_in_free(polys[vi], free_poly):
            continue
        sc_v = float(scores[vi]) if scores is not None and vi < len(scores) else 0.0
        scored.append((sc_v, vi))
    scored.sort(key=lambda x: x[0], reverse=True)
    next_elite: dict[int, list[np.ndarray]] = {}
    for _sc, v in scored[: max(int(max_keep), 0)]:
        gid = int(group_ids[v]) if v < len(group_ids) else 0
        row = np.asarray(transforms[v], dtype=np.float64).reshape(3)
        next_elite.setdefault(gid, []).append(row)
    return next_elite


def void_elite_count(archive: dict[int, list[np.ndarray]] | None) -> int:
    if not archive:
        return 0
    return sum(len(v) for v in archive.values())


def void_elite_tuple_from_archive(
    archive: dict[int, list[np.ndarray]] | None,
    ngroups: int,
) -> tuple[np.ndarray, ...]:
    """Build per-group void-elite arrays for ``build_transform_batch``."""
    out: list[np.ndarray] = []
    for g in range(max(int(ngroups), 0)):
        rows = (archive or {}).get(g) or []
        if rows:
            out.append(np.asarray(rows, dtype=np.float64).reshape(-1, 3))
        else:
            out.append(np.zeros((0, 3), dtype=np.float64))
    return tuple(out)


@dataclass
class BestPackSnapshot:
    selected_polys: list[int]
    cov: float
    geom_sig: float = 0.0
    transforms: list | None = None
    seed_count: int = 0


def record_overlap_reject(telem: dict | None, *, stage: str) -> None:
    """One overlap-reject telem writer (best_pack / path / packing_clear)."""
    if telem is None:
        return
    key = f"{stage}_overlap_reject"
    telem[key] = int(telem.get(key, 0) or 0) + 1
    if stage == "best_pack":
        telem["best_pack_reject"] = int(telem.get("best_pack_reject", 0) or 0) + 1


def best_pack_geom_sig(polys: Sequence, selected: Sequence[int]) -> float:
    """Stable sig: round-4 sum of selected poly bbox areas."""
    total = 0.0
    for raw in selected:
        i = int(raw)
        if i < 0 or i >= len(polys):
            continue
        p = polys[i]
        if p is None or getattr(p, "is_empty", True):
            continue
        minx, miny, maxx, maxy = p.bounds
        total += (maxx - minx) * (maxy - miny)
    return round(float(total), 4)


def _best_pack_overlap_ok(
    graph,
    selected: Sequence[int],
    polys: Sequence,
    sheet,
    holes: Sequence | None,
    *,
    geoms: Sequence | None = None,
    telem: dict | None = None,
) -> bool:
    if graph is not None:
        from nest_graph.graph import selection_is_independent

        if not selection_is_independent(graph, [int(i) for i in selected]):
            return False
    from nest_graph.placement.common import selection_packing_clear

    if not selection_packing_clear(polys, selected, geoms=geoms, telem=telem):
        return False
    shapes = [polys[i] for i in selected if 0 <= int(i) < len(polys)]
    for pa in shapes:
        if pa is None or getattr(pa, "is_empty", True):
            continue
        if sheet is not None and not sheet.buffer(1e-5).covers(pa):
            return False
        for hole in holes or ():
            inter = pa.intersection(hole)
            if not inter.is_empty and inter.area > 1e-6:
                return False
    return True


def maybe_restore_best_pack(
    *,
    best: BestPackSnapshot | None,
    current_selected: list[int],
    graph,
    polys: Sequence,
    group_id: Sequence[int],
    part_areas: Sequence[float],
    sheet,
    holes: Sequence | None,
    usable_area: float,
    geoms: Sequence | None = None,
) -> tuple[list[int], bool, dict, list | None]:
    """Q371/Q373: restore graph-index peak pack when cov regresses ≥0.5pp.

    Returns ``(selected, restored, telem, transforms_or_None)``.
    """
    telem: dict = {}
    if best is None or best.cov <= 0.0 or usable_area <= 0.0:
        return list(current_selected), False, telem, None
    final_cov = 0.0
    if current_selected:
        final_cov = sum(
            float(part_areas[int(group_id[i])])
            if 0 <= int(i) < len(group_id) and int(group_id[i]) < len(part_areas)
            else 0.0
            for i in current_selected
        ) / float(usable_area)
    telem["best_pack_peak_cov"] = float(best.cov)
    telem["best_pack_final_cov"] = float(final_cov)
    if best.cov <= final_cov + 0.005:
        return list(current_selected), False, telem, None
    if float(best.geom_sig) > 0.0:
        cur_sig = best_pack_geom_sig(polys, best.selected_polys)
        if abs(cur_sig - float(best.geom_sig)) > 1e-3:
            telem["best_pack_sig_miss"] = 1
            record_overlap_reject(telem, stage="best_pack")
            return list(current_selected), False, telem, None
    if not _best_pack_overlap_ok(
        graph, best.selected_polys, polys, sheet, holes, geoms=geoms, telem=telem,
    ):
        record_overlap_reject(telem, stage="best_pack")
        return list(current_selected), False, telem, None
    telem["best_pack_restore"] = 1
    tf_out = None
    if best.transforms is not None:
        tf_out = list(best.transforms)
    return list(best.selected_polys), True, telem, tf_out


def hybrid_diag_suffix(leak: Mapping[str, Any]) -> str:
    """Compact hybrid compose funnel for bench diag line."""
    compose = int(leak.get("lock_n_compose", 0) or 0)
    refine = int(leak.get("lock_n_refine", 0) or 0)
    mat = int(leak.get("lock_n_materialize", 0) or 0)
    esc = int(leak.get("refine_lock_escape", 0) or 0)
    anc = int(leak.get("trial_packed_anchored_n", 0) or 0)
    skip = int(leak.get("trial_packed_float_skip_n", 0) or 0)
    pick_w = int(leak.get("hybrid_pick_wins", 0) or 0)
    pick_t = int(leak.get("hybrid_pick_trials", 0) or 0)
    return (
        f"hybrid=lock:{compose}/{refine}/{mat} "
        f"esc={esc} anc={anc}/{skip} pick={pick_w}/{pick_t}"
    )


def format_dg_expand_funnel(leak: Mapping[str, Any]) -> str:
    """D0/G0: Decision-Graph expand funnel (path / Motif / PoseGraph wall-clock)."""
    return (
        f"dg_funnel "
        f"path_ms={float(leak.get('replay_from_ancestor_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('path_compose_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('path_refine_ms', 0.0) or 0.0):.1f} "
        f"path_ran={int(leak.get('path_ran', 0) or 0)}/"
        f"{int(leak.get('path_cache_miss', 0) or 0)} "
        f"cheap_d={float(leak.get('cheap_outer_reward_delta', 0.0) or 0.0):.3f} "
        f"repair_bp={float(leak.get('repair_bp_delta', 0.0) or 0.0):.4f} "
        f"void_fill={float(leak.get('void_fill', 0.0) or 0.0):.3f} "
        f"fit_ratio={float(leak.get('void_fit_ratio', 0.0) or 0.0):.2f} "
        f"ucb_b={float(leak.get('ucb_beta_mean', 0.0) or 0.0):.2f}/"
        f"{float(leak.get('ucb_beta_min', 1.0) or 1.0):.2f} "
        f"ir_rank={float(leak.get('ir_rank', 0.5) or 0.5):.2f}/"
        f"{int(leak.get('ir_rank_n', 0) or 0)} "
        f"pb_decay={int(leak.get('pb_decay_n', 0) or 0)} "
        f"surv_tie={int(leak.get('survive_tie_n', 0) or 0)} "
        f"place_coh={int(leak.get('place_cohort_ready', 0) or 0)}/"
        f"{int(leak.get('place_cohort_specs_n', 0) or 0)}/"
        f"{int(leak.get('mcts_cohort_macro_n', 0) or 0)} "
        f"pick={int(leak.get('hybrid_pick_trials', 0) or 0)}/"
        f"{int(leak.get('hybrid_pick_wins', 0) or 0)}/"
        f"{int(leak.get('hybrid_pick_reject_indep', 0) or 0)}/"
        f"{int(leak.get('hybrid_pick_reject_area', 0) or 0)}/"
        f"{int(leak.get('hybrid_pick_join_soft', 0) or 0)} "
        f"compose_sz={int(leak.get('motif_compose_accepted_size', 0) or 0)} "
        f"seq_miss={int(leak.get('motif_sequential_skipped_missing', 0) or 0)} "
        f"lock_new={int(leak.get('lock_new_n', 0) or 0)}/"
        f"{int(leak.get('lock_inc_n', 0) or 0)} "
        f"lock_rz={int(leak.get('lock_n_realize', 0) or 0)} "
        f"beam_won={int(leak.get('motif_beam_wins', 0) or 0)}/"
        f"{int(leak.get('motif_beam_trials', 0) or 0)} "
        f"compose_hold={int(leak.get('compose_motif_hold', 0) or 0)} "
        f"rlh={int(leak.get('refine_lock_hold', 0) or 0)}/"
        f"{int(bool(leak.get('refine_rejected', False)))} "
        f"refine_ms={float(leak.get('refine_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('dfs_loose_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('finalize_ms', 0.0) or 0.0):.1f} "
        f"mpg={float(leak.get('mpg_ms', 0.0) or 0.0):.1f}/"
        f"{int(leak.get('graph_valid_n', 0) or 0)} "
        f"prop={float(leak.get('propose_ms', 0.0) or 0.0):.1f} "
        f"compose={float(leak.get('compose_ms', 0.0) or 0.0):.1f} "
        f"mpg_x={float(leak.get('mpg_xform_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_valid_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_edge_ms', 0.0) or 0.0):.1f} "
        f"mpg_a={float(leak.get('mpg_attract_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_poly_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_apply_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_ctx_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('mpg_edges_count_ms', 0.0) or 0.0):.1f} "
        f"mpg_n={int(leak.get('mpg_sweep_pairs', 0) or 0)}/"
        f"{int(leak.get('mpg_gjk_evals', 0) or 0)} "
        f"post_ms={float(leak.get('post_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('se2_ms', 0.0) or 0.0):.1f}/"
        f"{float(leak.get('qp_ms', 0.0) or 0.0):.1f} "
        f"cch={int(leak.get('cheap_cache_hit', 0) or 0)}/"
        f"{int(leak.get('cheap_cache_lookup', 0) or 0)} "
        f"fat={int(leak.get('void_core_fat_free', 0) or 0)} "
        f"fits={int(leak.get('fits_part', 1) or 0)}/"
        f"{int(leak.get('path_fits_lag', 0) or 0)} "
        f"fit_r={float(leak.get('leaf_fit_r', 0.0) or 0.0):.0f}/"
        f"{int(leak.get('mcts_phantom_n', 0) or 0)} "
        f"fit_ir={float(leak.get('fit_in_r', 0.0) or 0.0):.3f}/"
        f"{float(leak.get('fit_need_r', 0.0) or 0.0):.3f}/"
        f"w={float(leak.get('fit_need_w', 0.0) or 0.0):.3f} "
        f"fit_slack={float(leak.get('fit_slack', 0.0) or 0.0):.3f}/"
        f"d={float(leak.get('fit_slack_d', 0.0) or 0.0):.3f} "
        f"ray={float(leak.get('ray_ms', 0.0) or 0.0):.1f} "
        f"pfb={int(leak.get('prefilter_batch_n', 0) or 0)} "
        f"vf={float(leak.get('valid_flags_ms', 0.0) or 0.0):.1f} "
        f"col={float(leak.get('colonize_ms', 0.0) or 0.0):.1f} "
        f"hold={int(leak.get('incumbent_hold', 0) or 0)}/"
        f"{int(leak.get('void_override', 0) or 0)} "
        f"path_skip={int(leak.get('path_probe_skip', 0) or 0)} "
        f"carved={int(leak.get('path_carved', 0) or 0)}/"
        f"{int(leak.get('path_carved_streak', 0) or 0)} "
        f"geom_drop={int(leak.get('path_geom_dropped', 0) or 0)}/"
        f"{int(leak.get('path_compose_retained', 0) or 0)} "
        f"adopt={int(leak.get('path_nest_adopt', 0) or 0)}/"
        f"{int(leak.get('path_root_advance', 0) or 0)} "
        f"alt0={int(leak.get('path_alt_none', 0) or 0)} "
        f"motif_disc={int(leak.get('path_motif_discarded', 0) or 0)}/"
        f"{int(leak.get('path_motif_tracked', 0) or 0)} "
        f"cov_skip={int(leak.get('macro_path_cov_skip', 0) or 0)} "
        f"hold_tip={int(leak.get('motif_hold_tip', 0) or 0)}/"
        f"{int(leak.get('motif_hold_rim', 0) or 0)}/"
        f"{int(leak.get('motif_hold_fuel', 0) or 0)}/"
        f"{int(leak.get('path_motif_force_tip', 0) or 0)} "
        f"attach={int(leak.get('path_step_attach', 0) or 0)} "
        f"wang={float(leak.get('path_wang_scale', 0.0) or 0.0):.2f} "
        f"agree={int(leak.get('wang_edge_agree', 0) or 0)}/"
        f"{int(leak.get('wang_nearest_n', 0) or 0)} "
        f"corner={int(leak.get('wang_corner_hits', 0) or 0)} "
        f"nbr={int(leak.get('path_nbr_macro', 0) or 0)}/"
        f"{int(leak.get('path_nbr_join', 0) or 0)}/"
        f"{int(leak.get('path_nbr_attach', 0) or 0)}/"
        f"{int(leak.get('path_nbr_pose', 0) or 0)} "
        f"cut={int(leak.get('path_conflicts_cut', 0) or 0)} "
        f"lock_ov={int(leak.get('path_lock_join_overlap', 0) or 0)} "
        f"lock_soft={int(leak.get('path_lock_join_soft', 0) or 0)} "
        f"base_j={int(leak.get('motif_join_from_base', 0) or 0)} "
        f"spoke={int(leak.get('star_spoke_n', 0) or 0)}/"
        f"{int(leak.get('star_mid_unique_n', 0) or 0)} "
        f"jlbl={int(leak.get('path_join_labeled_n', 0) or 0)}/"
        f"{int(leak.get('path_join_mid_unique_n', 0) or 0)} "
        f"jstack={int(leak.get('join_stack_n', 0) or 0)} "
        f"jstale={int(leak.get('stale_join_mid_n', 0) or 0)} "
        f"upref={int(leak.get('path_upsert_prefer_gap', 0) or 0)} "
        f"wtie={int(leak.get('wang_rank_tie_n', 0) or 0)} "
        f"densify_xy={int(leak.get('densify_xy_in', 0) or 0)}/"
        f"{str(leak.get('void_yield_tag', '') or '-')}"
    )


def build_run_diagnostics(
    *,
    leak: Mapping[str, Any],
    trajectory: Sequence[tuple[float, float, int]] | None,
    area_coverage: float,
    area_coverage_seed: float,
) -> dict[str, Any]:
    """End-of-run research snapshot: funnel ratios, cov trajectory, proposer survival."""
    funnel = leak.get("funnel") or {}
    stages = funnel.get("funnel_stages") or {}
    n_props = int(stages.get("props", leak.get("props", 0)) or 0)
    n_graph = int(stages.get("graph", leak.get("graph", 0)) or 0)
    n_nest = int(stages.get("nest", leak.get("nest", 0)) or 0)
    n_refine = int(stages.get("refine", leak.get("refine", 0)) or 0)

    def _ratio(num: int, den: int) -> float:
        return float(num) / float(den) if den > 0 else 0.0

    cov_peak = float(area_coverage)
    cov_iters_gain = 0
    if trajectory:
        cov_peak = max(float(t[1]) for t in trajectory)
        for i in range(1, len(trajectory)):
            if trajectory[i][1] > trajectory[i - 1][1] + 1e-9:
                cov_iters_gain += 1

    ebp = leak.get("emitted_by_proposer") or {}
    pbp = leak.get("pool_by_proposer") or {}
    nbp = leak.get("nest_by_proposer") or {}
    rbp = leak.get("refine_by_proposer") or {}
    prop_line = format_prop_accept(ebp, pbp, nbp, rbp, limit=4)

    leader_hit = int(leak.get("motif_graph_leader_hit_n", 0) or 0)
    follower_miss = int(leak.get("motif_graph_follower_miss_n", 0) or 0)
    miss_denom = leader_hit + follower_miss

    return {
        "cov_peak": cov_peak,
        "cov_final": float(area_coverage),
        "cov_seed": float(area_coverage_seed),
        "cov_delta": float(area_coverage - area_coverage_seed),
        "cov_iters_gain": int(cov_iters_gain),
        "bottleneck": str(funnel.get("bottleneck", "-")),
        "void_cap": int(funnel.get("void_cap", stages.get("cap", -1)) or -1),
        "nest_graph_ratio": _ratio(n_nest, n_graph),
        "refine_nest_ratio": _ratio(n_refine, n_nest),
        "void_props": n_props,
        "void_graph": n_graph,
        "void_nest": n_nest,
        "void_refine": n_refine,
        "follower_miss_pct": 100.0 * _ratio(follower_miss, miss_denom),
        "prop_survival": prop_line,
        "incumbent_hold": int(leak.get("incumbent_hold", 0) or 0),
        "void_override": int(leak.get("void_override", 0) or 0),
        "graph_to_nest_hollow_iters": int(
            leak.get("graph_to_nest_hollow_iters", 0) or 0
        ),
        "nest_void_ratio_min": float(leak.get("nest_void_ratio_min", 1.0) or 1.0),
        "motif_beam_wins": int(leak.get("motif_beam_wins", 0) or 0),
        "motif_beam_trials": int(leak.get("motif_beam_trials", 0) or 0),
        "motif_scene_max_sz": int(leak.get("motif_scene_max_sz", 0) or 0),
        "motif_pack_max_sz": int(leak.get("motif_pack_max_sz", 0) or 0),
        "void_core_accepted": int(leak.get("void_core_accepted", 0) or 0),
        "colonize_pinned": int(leak.get("colonize_pinned", 0) or 0),
        "hollow_renest": int(leak.get("hollow_renest", 0) or 0),
        "cov_regress": float(max(0.0, cov_peak - float(area_coverage))),
        "best_pack_restore": int(leak.get("best_pack_restore", 0) or 0),
        "best_pack_reject": int(leak.get("best_pack_reject", 0) or 0),
        "best_pack_peak_cov": float(leak.get("best_pack_peak_cov", 0.0) or 0.0),
        "best_pack_final_cov": float(leak.get("best_pack_final_cov", 0.0) or 0.0),
        "cluster_copy_graph_n": int(leak.get("cluster_copy_graph_n", 0) or 0),
        "cluster_copy_nest_n": int(leak.get("cluster_copy_nest_n", 0) or 0),
        "nest_weighted_lex": int(leak.get("nest_weighted_lex", 0) or 0),
        "hollow_void_pole_pair_try": int(
            leak.get("hollow_void_pole_pair_try", 0) or 0
        ),
        "hollow_void_pole_pair_win": int(
            leak.get("hollow_void_pole_pair_win", 0) or 0
        ),
        "block_hole_least_contact_try": int(
            leak.get("block_hole_least_contact_try", 0) or 0
        ),
        "block_hole_least_contact_win": int(
            leak.get("block_hole_least_contact_win", 0) or 0
        ),
        "lock_n_compose": int(leak.get("lock_n_compose", 0) or 0),
        "lock_n_refine": int(leak.get("lock_n_refine", 0) or 0),
        "lock_n_materialize": int(leak.get("lock_n_materialize", 0) or 0),
        "refine_lock_escape": int(leak.get("refine_lock_escape", 0) or 0),
        "lock_survive_refine": float(leak.get("lock_survive_refine", 1.0) or 1.0),
        "hybrid_diag": hybrid_diag_suffix(leak),
    }
