"""Lateness and the step cost (Eqs 3.1, 3.4, 5.4, 5.6, 5.7). All quantities are minutes of lateness.

The step cost splits into the open tasks' lateness, which is deterministic once the move is chosen (Eq 5.4, the first
term of Eq 5.6), and the expected waits of the requests that arrive while the robot is committed (Eq 5.7).
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

from .arrivals import ArrivalModel
from .dynamics import Outcome
from .state import Task


def lateness(task: Task, completed: float) -> float:
    """Eq 3.1: L_j = max(0, C_j - d_j)."""
    return max(0.0, completed - task.due)


def overdue(open_: Iterable[Task], u: float) -> int:
    """Eq 3.4: l(O, u), the number of open tasks past their due time at u."""
    return sum(1 for j in open_ if u > j.due)


def late_minutes(task: Task, t0: float, t1: float) -> float:
    """The lateness task accrues over [t0, t1] while open: the integral of 1[u > d] du."""
    return max(0.0, t1 - max(t0, task.due))


def open_task_cost(outcome: Outcome) -> float:
    """Eq 5.4 with no arrivals: the integral of l(O_u, u) over the move, piece by piece (O_u shrinks as tasks
    finish)."""
    return sum(late_minutes(j, p.t0, p.t1) for p in outcome.pieces for j in p.state.open)


def open_time(outcome: Outcome) -> float:
    """Eq 8.0 without the epsilon: the integral of |O_u| over the move, the tie-break every objective adds (never
    part of the score)."""
    return sum((p.t1 - p.t0) * len(p.state.open) for p in outcome.pieces)


def waits_during(arrivals: ArrivalModel, t: float, t_end: float) -> float:
    """Eq 5.7: the expected minutes that requests arriving in (t, t_end) wait for the robot to be free at t_end.

    The integral of lambda_0(u) (t_end - u) du, summed over the rate's constant pieces: on [lo, hi] at rate lam it is
    lam ((t_end - lo)^2 - (t_end - hi)^2) / 2.
    """
    return sum(lam * ((t_end - lo) ** 2 - (t_end - hi) ** 2) / 2 for lo, hi, lam in arrivals.pieces(t, t_end))


@dataclass(frozen=True)
class StepCost:
    """Eq 5.6: the expected step cost of an action, in its two parts."""

    open_tasks: float  # c(s_hat, a): deterministic
    waits: float  # Eq 5.7: requests arriving during the action

    @property
    def total(self) -> float:
        return self.open_tasks + self.waits


def step_cost(outcome: Outcome, arrivals: ArrivalModel, committed: bool) -> StepCost:
    """Eq 5.6 for one move. `committed` is False for a wait: the robot stays free, so an arrival ends it at once and
    waits for nothing (Def 4.3)."""
    waits = waits_during(arrivals, outcome.start, outcome.after.time) if committed else 0.0
    return StepCost(open_task_cost(outcome), waits)
