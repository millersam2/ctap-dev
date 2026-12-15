"""The text view: a plain-language description of the system state, for LLM planners."""

from __future__ import annotations

from railroad.core import get_next_actions

from ..core.context import EpisodeContext
from ..core.dynamics import free_at, pending
from ..core.state import SysState


def visible(fluents: frozenset[str]) -> list[str]:
    """The fluents worth showing: without the `not-` bookkeeping of the negation compilation (Def 4.5 item 3)."""
    return sorted(f for f in fluents if not f.startswith("not-"))


class TextView:
    name = "text"

    def render(self, s: SysState, ctx: EpisodeContext) -> str:
        d, t = ctx.domain, s.time
        robot = d.robot
        busy_until = free_at(s.state, robot)
        lines = [f"Time: {t:.2f} min."]
        if busy_until > t:
            lines.append(f"The robot is busy until {busy_until:.2f} min.")
        else:
            lines.append("The robot is free.")
        lines.append("True now: " + "; ".join(visible(s.fluents)) + ".")
        changes = [(u, [c for c in cs if "not-" not in c]) for u, cs in pending(s.state)]
        if changes:
            lines.append("Scheduled: " + "; ".join(f"at {u:.2f} min: {', '.join(cs)}" for u, cs in changes if cs) + ".")
        if s.open:
            lines.append("Open tasks:")
            for j in s.open:
                what = j.label or " and ".join(sorted(j.goal))
                late = f", {t - j.due:.2f} min late" if t > j.due else ""
                lines.append(f"  - [{j.id}] {what} (due at {j.due:.2f} min{late})")
        else:
            lines.append("No open tasks.")
        lam = ctx.believed.lam0(t)
        mix = ", ".join(f"{k} {p:.0%}" for k, p in ctx.believed.P(t).items() if p > 0)
        lines.append(f"Requests arrive at about {lam * 60:.1f} per hour now ({mix}).")
        if busy_until <= t:
            names = sorted(a.name for a in get_next_actions(s.state, list(d.actions)))
            lines.append("Available actions: " + "; ".join(names) + "; or wait until a later time.")
        return "\n".join(lines)
