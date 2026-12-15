"""Expanding a preparation recipe into actions (Def 8.3). Choosing among recipes (Def 8.4) is planning's job."""

from __future__ import annotations

from railroad.core import Action, State

from .domain import Domain, Recipe
from .dynamics import run
from .state import SysState, fluents_of


def robot_at(s: State, robot: str) -> str | None:
    prefix = f"at {robot} "
    return next((f[len(prefix) :] for f in fluents_of(s) if f.startswith(prefix)), None)


def expand(recipe: Recipe, sh: SysState, domain: Domain) -> tuple[list[Action], SysState] | None:
    """The recipe's actions from sh and the system state after them, run with no arrivals; None if a step can't be
    done or the recipe does nothing."""
    start = robot_at(sh.state, domain.robot)
    acts: list[Action] = []
    for step in recipe.steps:
        here = robot_at(sh.state, domain.robot)
        if step.startswith("goto ") or step == "return":
            there = start if step == "return" else step.removeprefix("goto ")
            if here == there:
                continue
            name = f"move {domain.robot} {here} {there}"
        else:
            name = step
        a = domain.action(name)
        if a is None or not sh.state.satisfies_precondition(a):
            return None
        sh = run(sh, a, domain.busy).after
        acts.append(a)
    return (acts, sh) if acts else None
