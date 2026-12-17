"""E2 (docs/worked_examples.md): the marginal cost of one request (Eq 6.1).

At t = 0 the robot is free. The pancake order is due at 4 and `finish` (busy 2) completes it. A water request
(arrival fluent `thirsty`, goal `not thirsty`; the doc's has-water) is served by `serve-water` (busy 3).
"""

from __future__ import annotations

from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.domain import Domain, build_domain

R = "r1"


def _op(name: str, busy: float, result: str) -> Operator:
    return Operator(
        name,
        [("?r", "robot")],
        [F("free ?r")],
        [Effect(0, resulting_fluents={F("not free ?r")}), Effect(busy, resulting_fluents={F("free ?r"), F(result)})],
    )


def build() -> Domain:
    return build_domain(
        name="e2",
        robot=R,
        operators=[_op("finish", 2, "plated"), _op("serve-water", 3, "not thirsty")],
        objects={"robot": [R]},
        initial=[f"free {R}"],
        routines=[(["plated"], 0.0, 4.0, "the order")],
        request_types=[("water", [("water", 1.0, [(["not thirsty"], ["thirsty"])])])],
        arrivals=ArrivalModel(Piecewise.constant(0.06), {"water": Piecewise.constant(1.0)}, end=90.0),
    )
