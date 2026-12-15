"""Tasks and system states (Defs 3.1, 4.1, 4.4).

A world state is a railroad `State` (clock, fluents, pending effects; Def 4.1). A system state adds the open tasks
(Def 4.4). Goals are sets of fluent names, already compiled to positive fluents (Def 4.5 item 3), so a goal holds
when it is a subset of the state's fluents.
"""

from __future__ import annotations

import weakref
from dataclasses import dataclass

from railroad.core import State

Goal = frozenset[str]  # a conjunction of positive fluent names, e.g. {"served o1"}

# id(state) -> (a weak reference to it, its fluent names). The weak reference drops the entry when the State dies, so
# a reused id never returns another state's fluents.
_FLUENTS: dict[int, tuple[weakref.ref[State], frozenset[str]]] = {}


def fluents_of(s: State) -> frozenset[str]:
    """s's fluents as strings ("at r1 counter"), converted once per State object.

    Reading `s.fluent_names` builds a new set each time, and a search reads the same state's fluents many times (step
    cost, key, goal test, estimator, heuristic). Planning code reads fluents only through this function.
    """
    k = id(s)
    entry = _FLUENTS.get(k)
    if entry is None or entry[0]() is not s:
        entry = (weakref.ref(s, lambda _: _FLUENTS.pop(k, None)), frozenset(s.fluent_names))
        _FLUENTS[k] = entry
    return entry[1]


def holds(goal: Goal, s: State) -> bool:
    return goal <= fluents_of(s)


@dataclass(frozen=True)
class Task:
    """Def 3.1: tau_j = (g_j, r_j, d_j). Routines have due > release; requests have due == release.

    `id` is unique within an episode: the search key identifies open tasks by it (Eq 8.12).
    """

    id: int
    goal: Goal
    release: float
    due: float
    kind: str  # "routine", or the request type's name
    label: str = ""  # for people: "pancakes for p1"
    arrival: frozenset[str] = frozenset()  # a request's arrival fluents A_k (Def 4.5 item 4)

    @property
    def is_request(self) -> bool:
        return self.kind != "routine"


@dataclass(frozen=True, eq=False)
class SysState:
    """Def 4.4: s_hat = (s, O). `open` is sorted by (due, id)."""

    state: State
    open: tuple[Task, ...]

    @property
    def time(self) -> float:
        return self.state.time

    @property
    def fluents(self) -> frozenset[str]:
        return fluents_of(self.state)


def sort_tasks(tasks: tuple[Task, ...] | list[Task]) -> tuple[Task, ...]:
    return tuple(sorted(tasks, key=lambda j: (j.due, j.id)))


def robot_free(s: State, robot: str) -> bool:
    return f"free {robot}" in fluents_of(s)
