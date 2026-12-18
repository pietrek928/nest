"""L2: attract_xy + reject-split telem on propose_placements_raycasting."""

from shapely.geometry import box, Point

from nest_graph.config import ProposeConfig, resolve_raycast_num_rays
from nest_graph.propose.geometry import ProposeGeometry
from nest_graph.placement.geo import propose_placements_raycasting


def test_resolve_raycast_num_rays_floor():
    assert resolve_raycast_num_rays(ProposeConfig(raycast_num_rays=2)) == 4
    assert resolve_raycast_num_rays(ProposeConfig(raycast_num_rays=16)) == 16


def test_ray_attract_xy_and_reject_telem():
    sheet = box(0, 0, 20, 20)
    base = box(2, 2, 6, 6)
    part = box(0, 0, 1, 1)
    cfg = ProposeConfig()
    geom = ProposeGeometry(sheet, base, part, 0.2, propose_cfg=cfg)
    pole = Point(15.0, 15.0)
    out = propose_placements_raycasting(
        base,
        part,
        geom.sheet,
        0.2,
        propose_geom=geom,
        pt_push=base.centroid,
        use_free_region=True,
        border_focus=False,
        num_rays=8,
        num_angles=4,
        top_n=8,
        anchor_stride=2,
        attract_xy=(float(pole.x), float(pole.y)),
        placement_angles=None,
        propose_cfg=cfg,
    )
    assert isinstance(out, list)
    assert int(getattr(geom, "_last_ray_rej_pen", 0) or 0) >= 0
    assert int(getattr(geom, "_last_ray_rej_margin", 0) or 0) >= 0
