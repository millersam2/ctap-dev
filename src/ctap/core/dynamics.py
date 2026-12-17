"""World and system dynamics: adv, step, waits, mid-action states (Eqs 4.1-4.4) and the system transition with no
arrivals (Eqs 5.2 and 8.1a).

A move is an action or a wait `Wait(until)` (Def 4.3). Running a move returns its *pieces*: the intervals between
effect times, each with the system state that holds during it (Eq 4.4). Costs integrate over the pieces, which is
exact because nothing changes inside one.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from railroad._bindings import advance_to, advance_trace
from railroad.core import Action, State

from .domain import Domain
from .state import SysState, Task, fluents_of, sort_tasks


@dataclass(frozen=True)
class Wait:
    """omega_u (Def 4.3): stay free until `until`."""

    until: float

    @property
    def name(self) -> str:
        return f"wait until {self.until:g}"


Move = Action | Wait


def adv(s: State, u: float) -> State:
    """adv(s, u): fire every pending effect due by u, in time order; the clock becomes u."""
    return advance_to(s, u)


def start(s: State, a: Action) -> State:
    """(t, F+, Q+) of Eq 4.1: a's effects queued at t + delay (railroad queues relative to the clock), nothing fired."""
    s2 = s.copy()
    for e in a.effects:
        s2.queue_effect(e)
    return s2


def end_time(s: State, move: Move, busy: Mapping[str, float] | None = None) -> float:
    if isinstance(move, Wait):
        return move.until
    assert busy is not None
    return s.time + busy[move.name]


@dataclass(frozen=True, eq=False)
class Piece:
    """The interval [t0, t1) of a move, and the system state during it (Eq 4.4)."""

    t0: float
    t1: float
    state: SysState


@dataclass(frozen=True, eq=False)
class Outcome:
    """What a move does with no arrivals: its pieces, the state after it, and when each task finished."""

    start: float  # t, when the move starts
    pieces: tuple[Piece, ...]
    after: SysState
    completed: dict[int, float]  # task id -> C_j, for the tasks the move finished
    move: Move | None = None


def run(sh: SysState, move: Move, busy: Mapping[str, float]) -> Outcome:
    """Take `move` in s_hat with no arrivals.

    The world follows Eq 4.2 (an action) or Eq 4.3 (a wait). A task leaves O at the first effect time at which its
    goal holds (C_j, Def 3.2), which may be before the move ends (Eq 4.4: O_u is O less the tasks completed by u).
    """
    t_end = end_time(sh.state, move, busy)
    s0 = sh.state if isinstance(move, Wait) else start(sh.state, move)
    final, trace = advance_trace(s0, t_end)
    states = [*trace[:-1], final] if trace else [final]

    open_ = list(sh.open)
    completed: dict[int, float] = {}
    pieces = []
    for i, s in enumerate(states):
        done = [j for j in open_ if j.goal <= fluents_of(s)]
        for j in done:
            completed[j.id] = s.time
        open_ = [j for j in open_ if j not in done]
        t1 = states[i + 1].time if i + 1 < len(states) else t_end
        if t1 > s.time:
            pieces.append(Piece(s.time, t1, SysState(s, tuple(open_))))
    return Outcome(sh.time, tuple(pieces), SysState(final, tuple(open_)), completed, move)


def at_time(sh: SysState, u: float) -> SysState:
    """s_hat_u within a piece (Eq 4.4): the same fluents, pending effects and open tasks, with the clock at u. At the
    piece's end this is the left limit: an effect due at u has not fired yet."""
    s = sh.state
    return sh if u == s.time else SysState(State(u, s.fluents, s.upcoming_effects), sh.open)


def done_now(sh: SysState) -> tuple[Task, ...]:
    """Open tasks whose goal already holds (for example, a request that arrives already satisfied)."""
    return tuple(j for j in sh.open if j.goal <= sh.fluents)


def free_at(s: State, robot: str) -> float:
    """When the robot is free again: now if it is free, else the time of the pending effect restoring `free` (the rest
    of the commitment, Def 6.1)."""
    if f"free {robot}" in fluents_of(s):
        return s.time
    return min(
        t
        for t, e in s.upcoming_effects
        if any(f.name == "free" and not f.negated and f.args == [robot] for f in e.resulting_fluents)
    )


def pending(s: State) -> list[tuple[float, list[str]]]:
    """The scheduled effects as (time, [fluent changes]), "not P" for a delete; for views and explanations."""
    out = []
    for t, e in sorted(s.upcoming_effects, key=lambda te: te[0]):
        out.append((t, sorted(str(f)[1:-1] for f in e.resulting_fluents)))
    return out


def add_task(sh: SysState, task: Task, domain: Domain) -> SysState:
    """The task joins O and its arrival fluents enter the world state (Def 4.5 item 4)."""
    return SysState(domain.apply(sh.state, task.arrival), sort_tasks((*sh.open, task)))


@dataclass(frozen=True, eq=False)
class Requested:
    """The result of one request made in s_hat (Def 6.2)."""

    after: SysState  # s_hat + tau_k
    task: Task
    served_on_arrival: bool  # a prepared item served it: lateness 0, it never joins O
    overflow: bool  # every level was taken: it merged with the top one


def request(
    sh: SysState, kind: str, index: int, task_id: int, domain: Domain, released: float | None = None
) -> Requested:
    """s_hat + tau_k (Def 6.2): a type-`kind` request (its `index`-th specific request) made in s_hat.

    Its arrival effect A_k(s) (Def 4.5 item 4) uses up a prepared item, which serves it at once, or adds the lowest
    free level's fluents, and the task joins O. Used for an arrival (Eq 5.2) and a hypothetical request (Eq 6.1).
    `released` is when it was made, if before now: a request made during an action joins O when the action ends
    (Def 8.1 item 1), and is late from when it was made."""
    r = sh.time if released is None else released
    specific = domain.request_type(kind).specific[index]
    eff = domain.arrival(sh.state, specific)
    if eff.goal is None:
        task = Task(task_id, frozenset(), r, r, kind, specific.label)
        return Requested(SysState(domain.apply(sh.state, eff.add, eff.remove), sh.open), task, True, False)
    task = Task(task_id, eff.goal, r, r, kind, specific.label, eff.add)
    return Requested(add_task(sh, task, domain), task, False, eff.overflow)
