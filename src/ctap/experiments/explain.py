"""The worked examples' tables (docs/worked_examples.md) as the code computes them: `uv run ctap explain <example>`
prints these rows, to compare line by line with the hand derivation, and tests/test_worked_examples.py pins them."""

from __future__ import annotations

from collections.abc import Callable

from ..core.domain import Domain
from ..core.dynamics import run
from ..core.lateness import step_cost
from ..core.state import SysState, Task
from ..domains.examples import e1, e2, e3
from ..planning.estimators import ExactEstimator
from ..planning.estimators.base import service_floor, with_request
from ..planning.heuristic import AdmissibleHeuristic
from ..planning.heuristic.rtg import earliest_completion, earliest_times
from ..planning.solver import Solver

Rows = list[tuple[str, float | str]]


def _first_routine(d: Domain) -> SysState:
    r = d.routines[0]
    return SysState(d.initial, (Task(0, r.goal, r.release, r.due, "routine", r.label),))


def explain_e1() -> Rows:
    """E1: one action's step cost (Eqs 5.6, 5.7)."""
    rows = []
    for rate in e1.RATES:
        d = e1.build(rate)
        out = run(_first_routine(d), d.actions[0], dict(d.busy))
        cost = step_cost(out, d.arrivals, committed=True)
        if rate == "constant":
            rows.append(("c(s, a): open tasks", cost.open_tasks))
        rows.append((f"waits, {rate} rate", cost.waits))
        rows.append((f"expected step cost, {rate} rate", cost.total))
    return rows


def explain_e2() -> Rows:
    """E2: the marginal cost of one request (Eq 6.1), with the exact estimator."""
    d = e2.build()
    sh = _first_routine(d)
    solver = Solver(d)
    est = ExactEstimator(d, solver)
    base, plus = with_request(sh, "water", 0, d)
    best = solver.solve(plus)
    return [
        ("V0*(s)", solver.value(base)),
        ("V0*(s + tau_k)", best.lateness),
        ("dV_k(s)", est.dV(sh, "water")),
        ("first move with the request", best.plan[0].name),
        ("floor_k", service_floor(d, "water")),
        ("lower bound", est.lower_bound(sh, "water")),
    ]


def explain_e3() -> Rows:
    """E3: the admissible heuristic (§8.4)."""
    d = e3.build()
    sh = _first_routine(d)
    h = AdmissibleHeuristic.of(d, d.arrivals)
    parts = h.parts(sh)
    c1 = earliest_completion(sh.open[0].goal, earliest_times(sh.state, h.graph), sh.time)
    return [("C_1", c1), ("unavoidable lateness", parts.lateness), ("LM-cut", parts.waiting), ("h", parts.total)]


EXAMPLES: dict[str, Callable[[], Rows]] = {"e1": explain_e1, "e2": explain_e2, "e3": explain_e3}
