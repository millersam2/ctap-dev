"""Eqs 3.1, 3.4, 5.4 and 5.7."""

import random

import pytest

from ctap.core.arrivals import ArrivalModel, Piecewise
from ctap.core.dynamics import Wait, run
from ctap.core.lateness import lateness, open_task_cost, open_time, overdue, step_cost, waits_during
from ctap.core.state import SysState, Task
from ctap.domains.pancakes import build

D = build()
BUSY = dict(D.busy)


def act(name):
    return next(a for a in D.actions if a.name == name)


def test_eq_3_4_sum_form_equals_integral_form():
    """Total lateness of random tasks equals the integral of l(O_u, u), each task open until its C_j."""
    rng = random.Random(0)
    for _ in range(200):
        tasks = [(Task(i, frozenset(), 0.0, rng.uniform(0, 10), "routine"), rng.uniform(0, 15)) for i in range(4)]
        total = sum(lateness(j, c) for j, c in tasks)
        grid = 20_000
        integral = sum(overdue([j for j, c in tasks if u < c], u) for u in ((i + 0.5) * 15 / grid for i in range(grid)))
        assert integral * 15 / grid == pytest.approx(total, abs=0.01)


def test_eq_5_7_matches_a_numeric_integral_for_piecewise_rates():
    m = ArrivalModel(Piecewise((0.0, 3.0, 5.5), (0.2, 0.05, 0.4)), {"k": Piecewise.constant(1.0)}, 8.0)
    for t, t_end in [(0, 7), (2, 6), (4, 10), (9, 12)]:
        n = 100_000
        h = (t_end - t) / n
        numeric = sum(m.lam0(t + (i + 0.5) * h) * (t_end - t - (i + 0.5) * h) for i in range(n)) * h
        assert waits_during(m, t, t_end) == pytest.approx(
            numeric, rel=1e-4
        )  # the midpoint rule is O(h) at the rate's jumps


def test_constant_rate_waits_grow_with_the_square_of_busy_time():
    m = ArrivalModel(Piecewise.constant(0.06), {"k": Piecewise.constant(1.0)}, 100.0)
    assert waits_during(m, 0, 7) == pytest.approx(0.06 * 49 / 2)
    assert waits_during(m, 0, 14) == pytest.approx(4 * waits_during(m, 0, 7))


def test_open_tasks_stop_costing_when_done():
    """o1 due at 10.5 is served at 11.5 by the griddle plan: 1 minute late, accrued in the last two steps."""
    sh = SysState(D.initial, (Task(1, frozenset({"served o1"}), 0.0, 10.5, "routine"),))
    costs = []
    for name in ["mix r1 o1", "griddle r1 o1", "plate r1 o1", "move r1 counter table", "serve r1 o1"]:
        out = run(sh, act(name), BUSY)
        costs.append(open_task_cost(out))
        sh = out.after
    assert costs == pytest.approx([0, 0, 0, 0.5, 0.5]) and sum(costs) == pytest.approx(1.0)


def test_a_wait_has_no_request_waits():
    out = run(SysState(D.initial, ()), Wait(5.0), BUSY)
    assert step_cost(out, D.arrivals, committed=False).waits == 0.0
    assert step_cost(out, D.arrivals, committed=True).waits > 0.0


def test_open_time_counts_open_tasks_until_done():
    """Eq 8.0's integral: o1 is open for the whole griddle plan (11.5 minutes), whether or not it is late."""
    sh = SysState(D.initial, (Task(1, frozenset({"served o1"}), 0.0, 30.0, "routine"),))
    total = 0.0
    for name in ["mix r1 o1", "griddle r1 o1", "plate r1 o1", "move r1 counter table", "serve r1 o1"]:
        out = run(sh, act(name), BUSY)
        total += open_time(out)
        sh = out.after
    assert total == pytest.approx(11.5) and sh.open == ()
