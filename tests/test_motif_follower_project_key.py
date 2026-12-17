"""Letter C: motif follower lookup hits wrapped/snapped graph θ via project_row_key."""

import math

from nest_graph.placement.pattern import ClusterPattern
from nest_graph.propose.pattern_archive import (
    _cohort_member_keys_for_leader,
    motif_graph_hits,
)
from nest_graph.propose.transform_batch import project_row_key
from nest_graph.propose.void_selection import transform_row_key
from nest_graph.utils import compose_transforms


def test_follower_key_hits_after_wrap_via_project_row_key():
    # Leader at θ=π; mate rel=π → composed θ=2π which wraps to 0 on graph.
    world_a = (1.0, 2.0, math.pi)
    rel = (0.5, 0.0, math.pi)
    world_m = compose_transforms(world_a, rel)
    raw_key = transform_row_key(world_m)
    # Graph stores wrapped/snapped θ in [0, 2π).
    allowed = (0.0, math.pi / 2, math.pi, 3.0 * math.pi / 2)
    proj_key = project_row_key(world_m, allowed)
    wrap_key = transform_row_key((world_m[0], world_m[1], world_m[2] % (2.0 * math.pi)))
    assert proj_key != raw_key or raw_key[2] >= 2.0 * math.pi - 1e-6 or raw_key[2] < 0.0
    key_map = {
        (0, transform_row_key(world_a)): 0,
        (1, wrap_key): 1,
    }
    members = ((0, (0.0, 0.0, 0.0)), (1, rel))
    # Wrap fallback hits even when N2 grain is absent (cheap-pack inject).
    hit_wrap = _cohort_member_keys_for_leader(members, world_a, key_map)
    assert len(hit_wrap) >= 2
    assert hit_wrap[1][1] == wrap_key
    # Grain project also hits when graph stores snapped θ.
    key_map_proj = {
        (0, transform_row_key(world_a)): 0,
        (1, proj_key): 1,
    }
    hit = _cohort_member_keys_for_leader(
        members,
        world_a,
        key_map_proj,
        group_allowed_angles=(None, allowed),
    )
    assert len(hit) >= 2
    assert hit[1][0] == 1
    assert hit[1][1] == proj_key


def test_follower_miss_counts_ref_anchor_not_decoy_leaders():
    """f_miss telem uses MotifBase ref_transform, not every gid_a graph vert."""
    world_a = (1.0, 2.0, math.pi)
    rel = (0.5, 0.0, math.pi)
    world_m = compose_transforms(world_a, rel)
    wrap_m = (world_m[0], world_m[1], world_m[2] % (2.0 * math.pi))
    decoy = (9.0, 9.0, 0.0)
    group_id = [0, 0, 1]
    transform = [decoy, world_a, wrap_m]
    pat = ClusterPattern(
        members=((0, (0.0, 0.0, 0.0)), (1, rel)),
        part_count=2,
        ref_transform=world_a,
        motif_id=0,
    )
    telem: dict = {}
    keys, cohorts, n_hits = motif_graph_hits(
        [pat], group_id, transform, telem=telem,
    )
    assert n_hits >= 1
    assert len(cohorts) >= 1
    assert int(telem.get("motif_graph_leader_hit_n", 0)) == 1
    # Mate present via wrap → no follower_miss on the sole ref anchor.
    assert int(telem.get("motif_graph_follower_miss_n", 0)) == 0
    assert 0 in keys and 1 in keys
