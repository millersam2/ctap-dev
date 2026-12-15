"""E1 (docs/worked_examples.md): one action's step cost (Eqs 5.6, 5.7).

The robot starts `work` (busy 7) at t = 0 while one routine, due at 3, is open and not completed by it. Requests
arrive at a constant 0.06 per minute, or at 0.06 on [0, 4) and 0.12 after.
"""

from __future__ import annotations

from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.domain import Domain, build_domain
from ...core.dynamics import run
from ...core.lateness import step_cost
from ...core.state import SysState, Task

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


def explain() -> list[tuple[str, float]]:
    """The quantities of E1's table, computed by the code."""
    rows = []
    for rate in RATES:
        d = build(rate)
        r = d.routines[0]
        sh = SysState(d.initial, (Task(0, r.goal, r.release, r.due, "routine", r.label),))
        out = run(sh, d.actions[0], dict(d.busy))
        cost = step_cost(out, d.arrivals, committed=True)
        if rate == "constant":
            rows.append(("c(s, a): open tasks", cost.open_tasks))
        rows.append((f"waits, {rate} rate", cost.waits))
        rows.append((f"expected step cost, {rate} rate", cost.total))
    return rows
