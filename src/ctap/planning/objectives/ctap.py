"""Continuous-time anticipatory planning (§8.1, Eqs 8.3-8.6b): requests during the plan are priced at the state they
arrive in (the interruption integral, plus W_a for each action), and requests after it at the end state (the end term
from the plan's end). `first_order=True` drops W_a (CTAP-1)."""

from __future__ import annotations

from dataclasses import dataclass

from ...core.dynamics import Outcome
from ...core.lateness import open_task_cost
from ...core.state import SysState
from .end_term import EndTerm
from .interruption import Interruption


@dataclass(frozen=True, eq=False)
class CTAP:
    interruption: Interruption
    end_term: EndTerm
    first_order: bool = False
    prices_waiting: bool = True

    @property
    def name(self) -> str:
        return "ctap1" if self.first_order else "ctap"

    def step_cost(self, outcome: Outcome) -> float:
        w = 0.0 if self.first_order else self.interruption.W(outcome)
        return open_task_cost(outcome) + self.interruption.integral(outcome) + w

    def terminal_cost(self, sh: SysState) -> float:
        return self.end_term(sh, sh.time)
