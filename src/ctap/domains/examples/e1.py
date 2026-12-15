"""E1 (docs/worked_examples.md): one action's step cost (Eqs 5.6, 5.7).

The robot starts `work` (busy 7) at t = 0 while one routine, due at 3, is open and not completed by it. Requests
arrive at a constant 0.06 per minute, or at 0.06 on [0, 4) and 0.12 after.
"""

from __future__ import annotations

from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.domain import Domain, build_domain

R = "r1"
RATES = {"constant": Piecewise.constant(0.06), "piecewise": Piecewise((0.0, 4.0), (0.06, 0.12))}


def build(rate: str = "constant") -> Domain:
    work = Operator(
        "work",
        [("?r", "robot")],
        [F("free ?r")],
        [Effect(0, resulting_fluents={F("not free ?r")}), Effect(7, resulting_fluents={F("free ?r"), F("worked")})],
    )
    return build_domain(
        name=f"e1-{rate}",
        robot=R,
        operators=[work],
        objects={"robot": [R]},
        initial=[f"free {R}"],
        routines=[(["chore-done"], 0.0, 3.0, "the chore")],
        request_types=[("any", [("a request", 1.0, [(["helped"], [])])])],
        arrivals=ArrivalModel(RATES[rate], {"any": Piecewise.constant(1.0)}, end=100.0),
    )
