"""The preparation policy (§8.7, Def 8.4): greedy over the domain's recipes (Def 8.3), by the gain of Eq 8.16.

A recipe's gain is what staying free for the same time costs (Eq 8.6a, then the end term at its end) less what running
it costs (Eq 8.6 and W_a per action, then the end term where it ends). The policy adds the recipe with the largest
gain while that gain is positive (a tie goes to the recipe listed first), from the state the last one reached, at
most `n_prep` times per decision; every time the cap is reached is counted.

With nothing open (case 1) it adds recipes greedily. With tasks open (case 2) it adds at most one recipe that sets
something out, before the plan's next step, if its gain beats the lateness its delay adds to the open tasks (Eq 8.17).
It is shared by every planner that prepares, scored with End-AP's end term (§8.7, Shared by default).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from railroad.core import Action

from ..core.arrivals import ArrivalModel
from ..core.config import doc
from ..core.domain import Domain, Recipe
from ..core.dynamics import Move, Wait, run
from ..core.lateness import open_task_cost
from ..core.prep import expand
from ..core.state import SysState
from .estimators import make_estimator
from .objectives.end_term import EndTerm
from .objectives.interruption import Interruption
from .solver import SolveError, Solver, SolverConfig


@dataclass(frozen=True, kw_only=True)
class PrepConfig:
    n_prep: int = doc(10, "at most this many recipes per decision (a reported safety cap, §8.7)")
    estimator: str = doc("exact", "the Delta V estimator that prices requests in Eq 8.16")
    solver: SolverConfig = doc(SolverConfig(), "the nested V0* solves")


@dataclass(frozen=True)
class Choice:
    """What the policy chose: the recipes' names and gains, their actions in order, and whether the cap was hit."""

    names: tuple[str, ...] = ()
    gains: tuple[float, ...] = ()
    actions: tuple[Action, ...] = ()
    capped: bool = False


@dataclass(eq=False)
class PrepPolicy:
    domain: Domain
    believed: ArrivalModel
    cfg: PrepConfig = field(default_factory=PrepConfig)

    def __post_init__(self) -> None:
        d = self.domain
        self.solver = Solver(d, self.cfg.solver)
        self.estimator = make_estimator(self.cfg.estimator, d, self.solver)
        self.end_term = EndTerm(d, self.estimator, self.solver, self.believed)
        self.interruption = Interruption(d, self.estimator, self.believed)

    def choose(self, sh: SysState, plan: tuple[Move, ...] = ()) -> Choice:
        """Recipes to run from sh (Def 8.4): greedily with nothing open; with tasks open, at most one, before `plan`."""
        if sh.open:
            return self._before(sh, tuple(m for m in plan if isinstance(m, Action)))
        names: list[str] = []
        gains: list[float] = []
        actions: list[Action] = []
        for _ in range(self.cfg.n_prep):
            best: tuple[float, str, list[Action], SysState] | None = None
            for recipe in self.domain.recipes:
                expanded = expand(recipe, sh, self.domain)
                if expanded is None:
                    continue
                g = self.gain(sh, expanded[0])
                if best is None or g > best[0]:
                    best = (g, recipe.name, *expanded)
            if best is None or best[0] <= 0:
                return Choice(tuple(names), tuple(gains), tuple(actions))
            g, name, acts, sh = best
            names.append(name)
            gains.append(g)
            actions += acts
        return Choice(tuple(names), tuple(gains), tuple(actions), capped=True)

    def _before(self, sh: SysState, plan: tuple[Action, ...]) -> Choice:
        """Case 2: the recipe with the largest G_O (Eq 8.17), if positive; recipes that only move the robot are left
        to the plan."""
        now = self._replayed(sh, plan)
        best: tuple[float, str, list[Action]] | None = None
        for recipe in self.domain.recipes:
            expanded = None if _moves_only(recipe) else expand(recipe, sh, self.domain)
            if expanded is None:
                continue
            acts, after = expanded
            later = self._replayed(after, plan)
            if later is None or now is None:
                continue
            g = self.gain(sh, acts) - (self._lateness_during(sh, acts) + later - now)
            if best is None or g > best[0]:
                best = (g, recipe.name, acts)
        if best is None or best[0] <= 0:
            return Choice()
        return Choice((best[1],), (best[0],), tuple(best[2]))

    def _replayed(self, sh: SysState, plan: tuple[Action, ...]) -> float | None:
        """L(pi | sh): the open tasks' lateness from sh when the plan's actions are replayed; None if they can't be."""
        try:
            return self.solver.replay_asap(sh, plan)
        except SolveError:
            return None

    def _lateness_during(self, sh: SysState, actions: list[Action]) -> float:
        """L(m): the open tasks' lateness while the recipe runs."""
        total = 0.0
        for a in actions:
            out = run(sh, a, self.domain.busy)
            total, sh = total + open_task_cost(out), out.after
        return total

    def gain(self, sh: SysState, actions: list[Action]) -> float:
        """Eq 8.16: staying free until the recipe would end, then stopping; less running it, then stopping."""
        running, s = 0.0, sh
        for a in actions:
            out = run(s, a, self.domain.busy)
            running += self.interruption.integral(out) + self.interruption.W(out)
            s = out.after
        t_end = s.time
        running += self.end_term(s, t_end)
        stay = run(sh, Wait(t_end), self.domain.busy)
        staying = self.interruption.integral(stay) + self.end_term(stay.after, t_end)
        return staying - running


def _moves_only(recipe: Recipe) -> bool:
    return all(step.startswith("goto ") or step == "return" for step in recipe.steps)
