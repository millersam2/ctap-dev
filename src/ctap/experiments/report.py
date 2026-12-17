"""Reading results: paired differences in lateness per world, with standard errors (§9, Evaluation protocol), and
what the approximations did (budget failures, the caps, preparation)."""

from __future__ import annotations

import json
import statistics as st
from collections import defaultdict
from pathlib import Path

ORDER = ("oracle", "myopic", "end_ap", "ctap1", "ctap")


def load(paths: list[Path]) -> list[dict]:
    rows = []
    for p in paths:
        rows += [json.loads(line) for line in Path(p).read_text().splitlines() if line.strip()]
    return rows


def mean_se(v: list[float]) -> tuple[float, float]:
    if not v:
        return 0.0, 0.0
    return (st.mean(v), st.stdev(v) / len(v) ** 0.5) if len(v) > 1 else (v[0], 0.0)


def report(paths: list[Path], baseline: str = "end_ap") -> str:
    """One block per setting (domain and overrides): each planner's mean lateness, and its saving against the
    baseline in the same worlds (paired mean +/- SE)."""
    lines: list[str] = []
    groups: dict[str, list[dict]] = defaultdict(list)
    for r in load(paths):
        groups[f"{r['domain']} {json.dumps(r['set'], sort_keys=True)}"].append(r)
    for setting, rows in sorted(groups.items()):
        lines += _block(setting, rows, baseline) + [""]
    return "\n".join(lines).rstrip()


def _block(setting: str, rows: list[dict], baseline: str) -> list[str]:
    by_world: dict[int, dict[str, dict]] = defaultdict(dict)
    for r in rows:
        by_world[r["world"]][r["planner"]] = r
    planners = sorted({r["planner"] for r in rows}, key=lambda p: (ORDER.index(p) if p in ORDER else 99, p))
    notes = []
    unfinished = [r for r in rows if r["planner"] == "oracle" and (r["budget_failures"] or r["capped"])]
    if unfinished:  # a budget-limited oracle is neither optimal nor a bound (Eq 5.1): leave it out of this setting
        planners.remove("oracle")
        n = len({r["world"] for r in rows if r["planner"] == "oracle"})
        notes.append(
            f"  NOTE: oracle omitted: its search did not finish within its budget in {len(unfinished)} of {n} worlds "
            "(too much computation), so it is not a lower bound here"
        )
    worlds = sorted(w for w, d in by_world.items() if all(p in d for p in planners))
    out = [f"{setting}: {len(worlds)} worlds with every planner ({', '.join(planners)})", *notes]
    mismatched = [w for w in worlds if len({by_world[w][p]["arrivals"] for p in planners}) > 1]
    if mismatched:
        out.append(f"  WARNING: worlds {mismatched} differ in arrivals between planners (not paired)")
    if not worlds:
        return out
    w = max(10, *(len(p) for p in planners))
    late = lambda world, p: by_world[world][p]["lateness"]
    has_base = baseline in planners
    out.append(f"  {'planner':{w}s} {'lateness':>9s}" + (f" {'saved vs ' + baseline:>22s}" if has_base else ""))
    for p in planners:
        mean = st.mean(late(x, p) for x in worlds)
        line = f"  {p:{w}s} {mean:9.2f}"
        if has_base and p != baseline:
            m, se = mean_se([late(x, baseline) - late(x, p) for x in worlds])
            line += f" {m:+13.2f} +/- {se:5.2f}"
        out.append(line)
    out.append(f"  {'planner':{w}s} {'s/episode':>9s} {'decisions':>9s} {'budget':>6s} {'capped':>6s} {'prep':>5s}")
    for p in planners:
        rs = [by_world[x][p] for x in worlds]
        out.append(
            f"  {p:{w}s} {st.mean(r['planning_seconds'] for r in rs):9.2f} {st.mean(r['decisions'] for r in rs):9.1f}"
            f" {sum(r['budget_failures'] for r in rs):6d} {sum(r['capped'] for r in rs):6d}"
            f" {st.mean(len(r['prepared']) for r in rs):5.1f}"
        )
    return out
