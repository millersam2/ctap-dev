"""End-state anticipatory planning (§8.1, Eq 8.2): the plan's own lateness, plus every request from the decision time
t to E priced at the plan's end state. Requests during the plan are not priced where they happen, so h has no waiting
term."""

from __future__ import annotations

from dataclasses import dataclass

from ...core.dynamics import Outcome
from ...core.lateness import open_task_cost
from ...core.state import SysState
from .end_term import EndTerm


@dataclass(frozen=True, eq=False)
class EndAP:
    end_term: EndTerm
    t: float  # the decision time: the window of Eq 8.2 starts here
    name: str = "end_ap"
    prices_waiting: bool = False

    def step_cost(self, outcome: Outcome) -> float:
        return open_task_cost(outcome)

    def terminal_cost(self, sh: SysState) -> float:
        return self.end_term(sh, self.t)
