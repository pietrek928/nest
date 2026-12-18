"""Letter A: phantom forced void_seek demotes to cluster_edge."""

from types import SimpleNamespace

from nest_graph.graph import FreeKind
from nest_graph.propose.pipeline import demote_phantom_void_seek_zone


def test_demote_phantom_void_seek_to_cluster_edge():
    phantom = SimpleNamespace(fits_part=False, free_kind=FreeKind.LargeVoid)
    zone, demoted = demote_phantom_void_seek_zone("void_seek", phantom)
    assert demoted is True
    assert zone == "cluster_edge"


def test_placeable_large_void_stays_on_void_seek():
    placeable = SimpleNamespace(fits_part=True, free_kind=FreeKind.LargeVoid)
    zone, demoted = demote_phantom_void_seek_zone("void_seek", placeable)
    assert demoted is False
    assert zone == "void_seek"


def test_swiss_unfit_is_not_phantom_demote():
    # void_phantom is LargeVoid-only; Swiss !fit stays on void_seek here.
    swiss = SimpleNamespace(fits_part=False, free_kind=FreeKind.SwissCheese)
    zone, demoted = demote_phantom_void_seek_zone("void_seek", swiss)
    assert demoted is False
    assert zone == "void_seek"


def test_non_void_zone_unchanged():
    phantom = SimpleNamespace(fits_part=False, free_kind=FreeKind.LargeVoid)
    zone, demoted = demote_phantom_void_seek_zone("cluster_edge", phantom)
    assert demoted is False
    assert zone == "cluster_edge"
