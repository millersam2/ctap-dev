"""What the three objectives share (§8.1): the step-cost interface, the tie-break, and how a search runs one.

An objective scores a move by its `Outcome` (the pieces of Eq 4.4) and the goal by its end term. The tie-break of
Eq 8.0 is added by `Bound`, not by the objectives, so their scores stay pure lateness.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from ...core.dynamics import Outcome
from ...core.lateness import open_time
from ...core.state import SysState
from ..heuristic import AdmissibleHeuristic
from ..search import is_done
from ..solver import TIE_BREAK


class Objective(Protocol):
    @property
    def name(self) -> str: ...

    @property
    def prices_waiting(self) -> bool:
        """It charges requests during the plan, so h may include the waiting term (§8.4)."""
        ...

    def step_cost(self, outcome: Outcome) -> float:
        """Eq 8.6 (an action) or Eq 8.6a (a wait), without the tie-break."""
        ...

    def terminal_cost(self, sh: SysState) -> float:
        """Eq 8.6b: the end term at the goal."""
        ...


@dataclass(frozen=True, eq=False)
class Bound:
    """An objective, its heuristic and the goal as one search problem (`planning.search.Problem`)."""

    objective: Objective
    h: AdmissibleHeuristic
    robot: str
    tie_break: float = TIE_BREAK

    def step_cost(self, outcome: Outcome) -> float:
        return self.objective.step_cost(outcome) + self.tie_break * open_time(outcome)

    def is_goal(self, sh: SysState) -> bool:
        return is_done(sh, self.robot)

    def terminal_cost(self, sh: SysState) -> float:
        return self.objective.terminal_cost(sh)

    def heuristic(self, sh: SysState) -> float:
        parts = self.h.parts(sh)
        return parts.total + self.tie_break * parts.open_time
