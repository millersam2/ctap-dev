"""An episode's releases: its routines and its sampled requests, in time order, and how one joins the system state.

Shared by the execution loop (Def 8.1) and the hindsight oracle (Eq 5.1), so both apply a release the same way: a
release during an action joins O when the action ends (Def 8.1 item 1), and the task is late from its release time.
"""

from __future__ import annotations

from dataclasses import dataclass

from .arrivals import Arrival
from .domain import Domain, Routine
from .dynamics import add_task, request
from .state import SysState, Task


@dataclass(frozen=True)
class Release:
    """A task released at `time`: a routine of the domain's list, or a sampled request (Def 4.5 items 4, 6)."""

    time: float
    task_id: int
    routine: Routine | None = None
    arrival: Arrival | None = None


def schedule(domain: Domain, arrivals: tuple[Arrival, ...]) -> tuple[Release, ...]:
    """Every release of an episode, by time (routines first at a tie). Ids: routines 0.., then requests."""
    rs = [Release(r.release, i, routine=r) for i, r in enumerate(domain.routines)]
    n = len(rs)
    rs += [Release(a.time, n + i, arrival=a) for i, a in enumerate(arrivals)]
    return tuple(sorted(rs, key=lambda e: (e.time, e.arrival is not None, e.task_id)))


@dataclass(frozen=True)
class Joined:
    """The result of a release joining s_hat."""

    after: SysState
    task: Task
    served_on_arrival: bool  # a prepared item served it at once: lateness 0, it never joins O
    overflow: bool  # every level was taken: it merged with the top one (Def 4.5 item 4)


def join(sh: SysState, e: Release, domain: Domain) -> Joined:
    """The release joins O in s_hat (at sh.time, which may be after e.time), with its arrival fluents (Eq 5.2)."""
    if e.routine is not None:
        r = e.routine
        task = Task(e.task_id, r.goal, e.time, r.due, "routine", r.label)
        return Joined(add_task(sh, task, domain), task, False, False)
    assert e.arrival is not None
    a = e.arrival
    req = request(sh, a.kind, a.goal_index, e.task_id, domain, released=e.time)
    return Joined(req.after, req.task, req.served_on_arrival, req.overflow)


def late_before_joining(task: Task, now: float) -> float:
    """The lateness a task accrued between its release and joining O at `now` (a release during an action)."""
    return max(0.0, now - max(task.release, task.due))
