"""The relaxed temporal planning graph and the lateness that cannot be avoided (§8.4).

The graph ignores delete effects, and with them every resource conflict: an action can start as soon as each of its
preconditions has been true once, and its add effects become true at the start plus their delays. It starts from the
state's fluents at its clock and from its pending effects at their scheduled times, so a robot that is busy enters the
graph only when its pending `free` effect fires. Pending effects fire without any action, which plays the role of the
waits omega_u (Def 4.3).

Negations are already compiled to positive `not-P` fluents (Def 4.5 item 3), so a delete of P is the add of `not-P`
and nothing else needs care.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass

from railroad.core import Action, State

from ...core.domain import fluent_name
from ...core.state import SysState, fluents_of


@dataclass(frozen=True)
class RelaxedAction:
    """An action without its deletes: positive preconditions, and each add effect with its delay from the start."""

    name: str
    pre: frozenset[str]
    adds: tuple[tuple[float, str], ...]
    busy: float  # b_a


def relax(actions: Iterable[Action], busy: Mapping[str, float]) -> tuple[RelaxedAction, ...]:
    return tuple(
        RelaxedAction(
            name=a.name,
            pre=frozenset(fluent_name(f) for f in a.preconditions),
            adds=tuple((e.time, fluent_name(f)) for e in a.effects for f in e.resulting_fluents if not f.negated),
            busy=busy[a.name],
        )
        for a in actions
    )


def pending_adds(s: State) -> list[tuple[float, str]]:
    """The fluents s's pending effects will add, with their absolute times."""
    return [(t, fluent_name(f)) for t, e in s.upcoming_effects for f in e.resulting_fluents if not f.negated]


@dataclass(frozen=True, eq=False)
class Graph:
    """The relaxed actions indexed once: which actions need each fluent."""

    actions: tuple[RelaxedAction, ...]
    needs: Mapping[str, tuple[int, ...]]
    sizes: tuple[int, ...]  # each action's number of preconditions

    @staticmethod
    def of(actions: Sequence[RelaxedAction]) -> Graph:
        needs: dict[str, list[int]] = {}
        for i, a in enumerate(actions):
            for f in a.pre:
                needs.setdefault(f, []).append(i)
        return Graph(tuple(actions), {f: tuple(ix) for f, ix in needs.items()}, tuple(len(a.pre) for a in actions))


def earliest_times(s: State, graph: Graph) -> dict[str, float]:
    """The earliest time each fluent can be true in the relaxed graph from s (fluents never reached are absent).

    Fluents are settled in time order (Dijkstra), so when an action's last precondition is settled, that time is the
    action's earliest start."""
    t0 = s.time
    actions, needs = graph.actions, graph.needs
    heap = [(t0, f) for f in fluents_of(s)] + pending_adds(s)
    heap += [(t0 + d, g) for a in actions if not a.pre for d, g in a.adds]
    heapq.heapify(heap)
    waiting = list(graph.sizes)

    times: dict[str, float] = {}
    while heap:
        t, f = heapq.heappop(heap)
        if f in times:
            continue
        times[f] = t
        for i in needs.get(f, ()):
            waiting[i] -= 1
            if waiting[i] == 0:
                for d, g in actions[i].adds:
                    if g not in times:
                        heapq.heappush(heap, (t + d, g))
    return times


def earliest_completion(goal: frozenset[str], times: Mapping[str, float], t: float) -> float:
    """C_j underbar: when every fluent of the goal has been true (inf if one never is)."""
    return max((times.get(f, math.inf) for f in goal), default=t)


def unavoidable_lateness(sh: SysState, times: Mapping[str, float]) -> float:
    """sum_j max(0, C_j underbar - max(d_j, t)) over the open tasks (§8.4): lateness no plan can avoid."""
    t = sh.time
    total = 0.0
    for j in sh.open:
        c = earliest_completion(j.goal, times, t)
        total += max(0.0, c - max(j.due, t))
    return total
