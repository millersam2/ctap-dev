"""The LM-cut heuristic (Helmert and Domshlak, ICAPS 2009) on a delete-relaxed task with non-negative action costs.

Each round computes h^max with the current costs, finds a cut in the justification graph (a set of operators every
relaxed plan must use one of: a disjunctive action landmark), charges its cheapest cost, and lowers every operator in
the cut by that amount. The charges add up to an admissible estimate of the cheapest relaxed plan, and the cost
partitioning counts work that several goals share once.

Plain strings for facts and a fresh h^max per round: written to be read; speed it up only if profiling asks.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

_INIT = "<init>"  # precondition of the operators that have none
_GOAL = "<goal>"  # added by the goal operator, whose preconditions are the goal facts
_ZERO = 1e-12


@dataclass(frozen=True)
class Op:
    pre: frozenset[str]
    add: frozenset[str]
    cost: float


def lmcut(init: Iterable[str], goal: Iterable[str], ops: Sequence[Op]) -> float:
    """h^LM-cut from `init` to `goal` (inf if the goal is unreachable even without deletes)."""
    init = frozenset(init) | {_INIT}
    goal = frozenset(goal)
    if goal <= init:
        return 0.0
    pre = [o.pre or frozenset({_INIT}) for o in ops] + [goal]
    add = [o.add for o in ops] + [frozenset({_GOAL})]
    cost = [max(o.cost, 0.0) for o in ops] + [0.0]
    needs: dict[str, list[int]] = {}
    adders: dict[str, list[int]] = {}
    for i in range(len(pre)):
        for f in pre[i]:
            needs.setdefault(f, []).append(i)
        for g in add[i]:
            adders.setdefault(g, []).append(i)

    total = 0.0
    while True:
        h, pcf = _hmax(init, pre, add, cost, needs)
        if _GOAL not in h:
            return math.inf
        if h[_GOAL] <= _ZERO:
            return total
        cut = _cut(init, add, cost, adders, pcf)
        m = min(cost[i] for i in cut)
        total += m
        for i in cut:
            cost[i] = 0.0 if cost[i] - m <= _ZERO else cost[i] - m


def _hmax(
    init: frozenset[str],
    pre: list[frozenset[str]],
    add: list[frozenset[str]],
    cost: list[float],
    needs: dict[str, list[int]],
) -> tuple[dict[str, float], dict[int, str]]:
    """h^max of every reachable fact, and each reachable operator's precondition choice: the precondition with the
    largest h^max (the last one settled)."""
    waiting = [len(p) for p in pre]
    heap = [(0.0, f) for f in init]
    heapq.heapify(heap)
    h: dict[str, float] = {}
    pcf: dict[int, str] = {}
    while heap:
        v, f = heapq.heappop(heap)
        if f in h:
            continue
        h[f] = v
        for i in needs.get(f, ()):
            waiting[i] -= 1
            if waiting[i] == 0:
                pcf[i] = f
                for g in add[i]:
                    if g not in h:
                        heapq.heappush(heap, (v + cost[i], g))
    return h, pcf


def _cut(
    init: frozenset[str],
    add: list[frozenset[str]],
    cost: list[float],
    adders: dict[str, list[int]],
    pcf: dict[int, str],
) -> list[int]:
    """The operators leading from the part of the justification graph reachable from the initial facts into the goal
    zone (the facts that reach the goal by zero-cost operators)."""
    zone = {_GOAL}
    stack = [_GOAL]
    while stack:
        g = stack.pop()
        for i in adders.get(g, ()):
            if i in pcf and cost[i] <= _ZERO and pcf[i] not in zone:
                zone.add(pcf[i])
                stack.append(pcf[i])

    by_pcf: dict[str, list[int]] = {}
    for i, f in pcf.items():
        by_pcf.setdefault(f, []).append(i)
    seen = set(init) - zone
    stack = list(seen)
    cut: set[int] = set()
    while stack:
        f = stack.pop()
        for i in by_pcf.get(f, ()):
            for g in add[i]:
                if g in zone:
                    cut.add(i)
                elif g not in seen:
                    seen.add(g)
                    stack.append(g)
    return sorted(cut)
