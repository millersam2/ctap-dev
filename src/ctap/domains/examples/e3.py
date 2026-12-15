"""E3 (docs/worked_examples.md): the admissible heuristic (§8.4).

At t = 0 the robot is free and one order is due at 3. `griddle` (busy 5) cooks it when it ends; `start-oven` (busy 1)
cooks it 25 minutes later, at 26. Requests arrive at a constant 0.06 per minute.
"""

from __future__ import annotations

from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.domain import Domain, build_domain

R = "r1"


def build() -> Domain:
    griddle = Operator(
        "griddle",
        [("?r", "robot")],
        [F("free ?r")],
        [Effect(0, resulting_fluents={F("not free ?r")}), Effect(5, resulting_fluents={F("free ?r"), F("cooked")})],
    )
    oven = Operator(
        "start-oven",
        [("?r", "robot")],
        [F("free ?r")],
        [
            Effect(0, resulting_fluents={F("not free ?r")}),
            Effect(1, resulting_fluents={F("free ?r")}),
            Effect(26, resulting_fluents={F("cooked")}),
        ],
    )
    return build_domain(
        name="e3",
        robot=R,
        operators=[griddle, oven],
        objects={"robot": [R]},
        initial=[f"free {R}"],
        routines=[(["cooked"], 0.0, 3.0, "the order")],
        request_types=[("any", [("a request", 1.0, [(["helped"], [])])])],
        arrivals=ArrivalModel(Piecewise.constant(0.06), {"any": Piecewise.constant(1.0)}, end=100.0),
    )
