"""Myopic (§8.1): the open tasks' lateness only, V_0^pi (Eq 8.1a). Future requests are ignored."""

from __future__ import annotations

from dataclasses import dataclass

from ...core.dynamics import Outcome
from ...core.lateness import open_task_cost
from ...core.state import SysState


@dataclass(frozen=True)
class Myopic:
    name: str = "myopic"
    prices_waiting: bool = False

    def step_cost(self, outcome: Outcome) -> float:
        return open_task_cost(outcome)

    def terminal_cost(self, sh: SysState) -> float:
        return 0.0
