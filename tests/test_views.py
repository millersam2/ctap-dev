"""The View seam: every registered view renders every state along a pancake plan (a plug-in contract test)."""

import pytest

from ctap.core.context import EpisodeContext
from ctap.core.dynamics import request, run
from ctap.core.state import SysState, Task
from ctap.domains.pancakes import build
from ctap.views import VIEWS, make_view
from ctap.views.scene_graph import SceneGraph
from ctap.views.text import TextView

D = build()
CTX = EpisodeContext.of(D)
PLAN = ["mix r1 o1", "start-oven r1", "fill-water r1 p1", "move r1 counter seat-p1", "give-water-1 r1 p1 seat-p1"]


def states():
    order = Task(0, frozenset({"served o1"}), 0.0, 30.0, "routine", "pancakes for p1")
    sh = request(SysState(D.initial, (order,)), "water", 0, 1, D).after
    out = [sh]
    for name in PLAN:
        r = run(sh, next(a for a in D.actions if a.name == name), dict(D.busy))
        out += [p.state for p in r.pieces] + [r.after]
        sh = r.after
    return out


@pytest.mark.parametrize("name", sorted(VIEWS))
def test_every_view_renders_every_state(name):
    view = make_view(name)
    assert view.name == name
    for sh in states():
        assert view.render(sh, CTX) is not None


def test_text_view_says_what_matters():
    text = TextView().render(states()[0], CTX)
    assert "Time: 0.00 min." in text and "The robot is free." in text
    assert "pancakes for p1 (due at 30.00 min)" in text and "3.6 per hour" in text
    assert "mix r1 o1" in text and "not-" not in text


def test_text_view_shows_the_commitment():
    mid = [s for s in states() if "free r1" not in s.fluents][0]
    assert "busy until" in TextView().render(mid, CTX)


def test_scene_graph_places_the_robot():
    g = make_view("scene_graph").render(states()[-1], CTX)
    assert isinstance(g, SceneGraph)
    robot = next(n for n in g.nodes if n.kind == "robot")
    assert D.layout is not None and robot.position == D.layout.places["seat-p1"][1]
    assert ("r1", "at", "seat-p1") in g.edges and ("seat-p1", "in", "living") in g.edges
    assert g.open_tasks[0].label == "pancakes for p1"
