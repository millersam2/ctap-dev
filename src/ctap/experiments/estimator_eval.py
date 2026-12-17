"""Offline evaluation of a learned Delta V model (§8.5(c)) on labelled datasets (`experiments/dataset.py`).

Errors are in minutes of Delta V. Since rem and floor_j are given exactly, the error of Delta V_theta equals the error
of softplus(r_theta) against the residual label, so only rows whose solves were optimal are scored. Rows are grouped
by request type and by the kind of state: the robot busy (a request during an action), tasks open, or nothing open
(the End-AP case). Closed-loop performance is measured separately, by paired runs (`ctap run` with a planner spec).
"""

from __future__ import annotations

import json
import math
import statistics as st
import time
from collections import defaultdict
from pathlib import Path
from typing import Any

from ..planning.estimators.learned import ResidualModel, from_json, load_model, softplus


def state_kind(row: dict[str, Any]) -> str:
    if row["label"]["rem"] > 0:
        return "busy"
    return "open" if row["input"]["open_tasks"] else "empty"


def evaluate(paths: list[Path], model: ResidualModel, batch: int = 256) -> dict[str, Any]:
    """Error statistics of the model's Delta V on the datasets' optimal rows, and what was not scored."""
    rows = [json.loads(line) for p in paths for line in Path(p).read_text().splitlines() if line.strip()]
    ok = [r for r in rows if r["label"]["status"] == "optimal"]
    inputs = [from_json(r["input"]) for r in ok]
    t0 = time.perf_counter()
    raw: list[float] = []
    for i in range(0, len(inputs), batch):
        raw += [float(v) for v in model.predict(inputs[i : i + batch])]
    seconds = time.perf_counter() - t0
    groups: dict[str, list[float]] = defaultdict(list)
    for r, x in zip(ok, raw, strict=True):
        err = softplus(x) - r["label"]["residual"]
        for g in ("all", f"type {r['input']['kind']}", f"state {state_kind(r)}"):
            groups[g].append(err)
    return {
        "rows": len(rows),
        "scored": len(ok),
        "failed_labels": len(rows) - len(ok),
        "negative_residuals": sum(r["label"]["residual"] < -1e-9 for r in ok),
        "ms_per_query": 1000 * seconds / max(1, len(ok)),
        "groups": {g: _stats(e) for g, e in sorted(groups.items())},
    }


def _stats(errors: list[float]) -> dict[str, float]:
    return {
        "n": len(errors),
        "mae": st.mean(abs(e) for e in errors),
        "rmse": math.sqrt(st.mean(e * e for e in errors)),
        "bias": st.mean(errors),
        "max": max(abs(e) for e in errors),
    }


def report(paths: list[Path], model: str, weights: str | None = None) -> str:
    res = evaluate(paths, load_model(model, weights))
    lines = [
        f"{res['scored']} of {res['rows']} rows scored ({res['failed_labels']} with failed solves; "
        f"{res['negative_residuals']} negative residual labels); {res['ms_per_query']:.3f} ms per query",
        f"  {'group':20s} {'n':>7s} {'MAE':>8s} {'RMSE':>8s} {'bias':>8s} {'max':>8s}",
    ]
    for g, s in res["groups"].items():
        lines.append(f"  {g:20s} {s['n']:7d} {s['mae']:8.3f} {s['rmse']:8.3f} {s['bias']:+8.3f} {s['max']:8.3f}")
    return "\n".join(lines)
