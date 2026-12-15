"""Def 8.3: preparation recipes expand into actions from the current state."""

from ctap.core.prep import expand, robot_at
from ctap.core.state import SysState
from ctap.domains.pancakes import build

D = build()


def recipe(name):
    return next(r for r in D.recipes if r.name == name)


def test_a_glass_at_the_seat_and_back():
    out = expand(recipe("glass at seat-p1"), SysState(D.initial, ()), D)
    assert out is not None
    acts, sh = out
    assert [a.name for a in acts] == [
        "fill-glass r1",
        "move r1 counter seat-p1",
        "set-glass r1 seat-p1 p1",
        "move r1 seat-p1 counter",
    ]
    assert sh.time == 2.75 and "glass-at seat-p1" in sh.fluents and robot_at(sh.state, "r1") == "counter"
    assert expand(recipe("glass at seat-p1"), sh, D) is None  # one glass per seat


def test_a_recipe_that_does_nothing_is_not_a_candidate():
    assert expand(recipe("wait at counter"), SysState(D.initial, ()), D) is None
    out = expand(recipe("wait at table"), SysState(D.initial, ()), D)
    assert out is not None
    acts, sh = out
    assert [a.name for a in acts] == ["move r1 counter table"] and sh.time == 0.5
