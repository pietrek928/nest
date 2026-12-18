"""Letter L1: props_empty first; graph_to_nest vs void_cap; shared hollow helper."""

from nest_graph.propose.telem import classify_void_funnel, void_graph_to_nest_hollow


def test_props_empty_wins_even_when_nest_and_densify():
    out = classify_void_funnel(
        n_void_props=0,
        n_void_graph=400,
        n_void_nest=32,
        n_void_refine=32,
        densify_a=1,
        densify_f=1,
        pin_added=0,
        pin_cands=0,
        void_cap=80,
    )
    assert out["bottleneck"] == "props_empty"
    assert out["void_cap"] == 80


def test_graph_to_nest_uses_void_cap_not_raw_graph():
    # nest=40 is >25% of graph=200 so classic would NOT be hollow; cap=80 → 0.75*80=60
    # nest=40 < 60 → graph_to_nest.
    out = classify_void_funnel(
        n_void_props=50,
        n_void_graph=200,
        n_void_nest=40,
        n_void_refine=40,
        densify_a=0,
        densify_f=0,
        pin_added=0,
        pin_cands=0,
        void_cap=80,
    )
    assert out["bottleneck"] == "graph_to_nest"


def test_void_graph_to_nest_hollow_shared():
    assert void_graph_to_nest_hollow(
        n_void_graph=100, n_void_nest=10, void_cap=None, graph_min=20,
    )
    assert not void_graph_to_nest_hollow(
        n_void_graph=100, n_void_nest=40, void_cap=None, graph_min=20,
    )
    assert void_graph_to_nest_hollow(
        n_void_graph=100, n_void_nest=40, void_cap=80, graph_min=20,
    )
    assert not void_graph_to_nest_hollow(
        n_void_graph=100, n_void_nest=70, void_cap=80, graph_min=20,
    )


def test_compose_hollow_classic_or_cap():
    """Compose arms hollow if classic OR capacity-starved (not cap-only)."""
    classic = void_graph_to_nest_hollow(
        n_void_graph=1200, n_void_nest=39, void_cap=None, graph_min=20,
    )
    cap_only = void_graph_to_nest_hollow(
        n_void_graph=1200, n_void_nest=39, void_cap=39, graph_min=0,
    )
    assert classic is True
    assert cap_only is False
    assert bool(classic or cap_only) is True


def test_void_funnel_credit_hollow_props_empty_starved():
    from nest_graph.propose.telem import void_funnel_credit_hollow

    # props_empty + capacity-starved → still credit-hollow
    assert void_funnel_credit_hollow(
        bottleneck="props_empty",
        n_void_graph=745,
        n_void_nest=26,
        void_cap=37,
    )
    # props_empty + nest≈cap (even if classic nest≪graph) → exempt
    assert not void_funnel_credit_hollow(
        bottleneck="props_empty",
        n_void_graph=1004,
        n_void_nest=40,
        void_cap=42,
    )
    assert not void_funnel_credit_hollow(
        bottleneck="props_empty",
        n_void_graph=40,
        n_void_nest=35,
        void_cap=39,
    )
    assert void_funnel_credit_hollow(
        bottleneck="graph_to_nest",
        n_void_graph=100,
        n_void_nest=10,
        void_cap=None,
    )
