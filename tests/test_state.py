"""Def 4.4 and fluents_of."""

from railroad.core import Fluent as F
from railroad.core import State

from ctap.core.state import fluents_of, holds


def test_fluents_of_is_converted_once_per_state():
    s = State(0.0, {F("at r1 a"), F("free r1")})
    assert fluents_of(s) == {"at r1 a", "free r1"}
    assert fluents_of(s) is fluents_of(s)


def test_fluents_of_does_not_leak_across_states():
    for i in range(50):  # new states may reuse ids of dead ones
        assert fluents_of(State(0.0, {F(f"x{i}")})) == {f"x{i}"}


def test_goal_holds_when_all_its_fluents_do():
    s = State(0.0, {F("a"), F("b")})
    assert holds(frozenset({"a"}), s) and holds(frozenset({"a", "b"}), s)
    assert not holds(frozenset({"a", "c"}), s)
