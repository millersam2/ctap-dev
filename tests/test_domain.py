"""Def 4.5: the domain format's checks and the negation compilation."""

import pytest
from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ctap.core.arrivals import ArrivalModel, Piecewise
from ctap.core.domain import DomainError, build_domain

ARR = ArrivalModel(Piecewise.constant(0.1), {"k": Piecewise.constant(1.0)}, 10.0)


FREE = F("free ?r")


def op(effects, pre=(FREE,), name="act"):
    return Operator(name, [("?r", "robot")], list(pre), effects)


def domain(ops, routines=(), initial=("free r1",)):
    return build_domain(
        "t", "r1", ops, {"robot": ["r1"]}, initial, routines, [("k", [("", 1.0, [(["k-done"], [])])])], ARR
    )


START = Effect(0, resulting_fluents={F("not free ?r")})


def test_busy_time_is_read_off_the_free_effect():
    d = domain([op([START, Effect(3, resulting_fluents={F("free ?r")}), Effect(9, resulting_fluents={F("x")})])])
    assert d.busy == {"act r1": 3.0}


@pytest.mark.parametrize(
    "effects, pre",
    [
        ([START], (F("free ?r"),)),  # never free again
        (
            [START, Effect(2, resulting_fluents={F("free ?r")}), Effect(3, resulting_fluents={F("free ?r")})],
            (F("free ?r"),),
        ),
        ([Effect(2, resulting_fluents={F("free ?r")})], (F("free ?r"),)),  # never removes free
        ([START, Effect(2, resulting_fluents={F("free ?r")})], ()),  # free is not a precondition
        (
            [
                START,
                Effect(
                    2, resulting_fluents={F("free ?r")}, prob_effects=[(0.5, [Effect(0, resulting_fluents={F("x")})])]
                ),
            ],
            (F("free ?r"),),
        ),
    ],
)
def test_malformed_actions_are_rejected(effects, pre):
    with pytest.raises(DomainError):
        domain([op(effects, pre)])


def test_reserved_names_are_rejected():
    with pytest.raises(DomainError, match="reserved"):
        domain([op([START, Effect(1, resulting_fluents={F("free ?r"), F("found x")})])])


def test_negations_compile_once_over_preconditions_and_goals():
    """A negated precondition and a negated goal both become `not-` fluents, kept up to date by the effects."""
    dirty = op([START, Effect(1, resulting_fluents={F("free ?r"), F("dirty")})], pre=(F("free ?r"), ~F("dirty")))
    d = domain([dirty], routines=[(["not clean"], 0.0, 5.0, "")], initial=("free r1", "clean"))
    (a,) = d.actions
    assert F("not-dirty") in a.preconditions and ~F("dirty") not in a.preconditions
    assert "not-dirty" in d.initial.fluent_names and "not-clean" not in d.initial.fluent_names
    assert d.routines[0].goal == {"not-clean"}
    assert any(~F("not-dirty") in e.resulting_fluents for e in a.effects)


def test_a_request_goal_must_be_false_on_arrival():
    """Def 4.5 item 4: otherwise it could be served before it is made."""
    ok = op([START, Effect(1, resulting_fluents={F("free ?r")})])
    with pytest.raises(DomainError, match="holds on arrival"):
        build_domain(
            "t", "r1", [ok], {"robot": ["r1"]}, ["free r1", "k-done"], [], [("k", [("", 1.0, [(["k-done"], [])])])], ARR
        )
    d = build_domain(
        "t",
        "r1",
        [ok],
        {"robot": ["r1"]},
        ["free r1"],
        [],
        [("k", [("", 1.0, [(["not wants-1"], ["wants-1"]), (["not wants-2"], ["wants-2"])])])],
        ARR,
    )
    (r,) = d.request_types[0].specific
    assert [(lv.goal, lv.arrival) for lv in r.levels] == [
        (frozenset({"not-wants-1"}), frozenset({"wants-1"})),
        (frozenset({"not-wants-2"}), frozenset({"wants-2"})),
    ]


def test_prepared_items_must_be_positive():
    ok = op([START, Effect(1, resulting_fluents={F("free ?r")})])
    with pytest.raises(DomainError, match="positive"):
        build_domain(
            "t",
            "r1",
            [ok],
            {"robot": ["r1"]},
            ["free r1"],
            [],
            [("k", [("", 1.0, [(["not w"], ["w"])], ["not ready"])])],
            ARR,
        )
