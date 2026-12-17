"""Command line: `ctap <command>`. Commands are added as milestones land."""

from __future__ import annotations

import argparse
from pathlib import Path

from .experiments.explain import EXAMPLES


def explain(name: str) -> None:
    """Print a worked example's quantities, to compare line by line with docs/worked_examples.md."""
    rows = EXAMPLES[name]()
    width = max(len(q) for q, _ in rows)
    print(f"{name.upper()} (docs/worked_examples.md)")
    for q, v in rows:
        print(f"  {q:<{width}}  {v if isinstance(v, str) else f'{v:.6g}'}")


def worlds(spec: str) -> range:
    """ "0:20" -> worlds 0..19; "5" -> world 5."""
    lo, _, hi = spec.partition(":")
    return range(int(lo), int(hi)) if hi else range(int(lo), int(lo) + 1)


def split_specs(text: str) -> list[str]:
    """'end_ap,ctap(estimator=learned(model=m:f,weights=w))' -> ['end_ap', 'ctap(...)']: commas inside parentheses
    belong to a spec."""
    out, depth, item = [], 0, ""
    for ch in text + ",":
        if ch == "," and depth == 0:
            if item.strip():
                out.append(item.strip())
            item = ""
            continue
        depth += (ch == "(") - (ch == ")")
        item += ch
    return out


def dataset(args: argparse.Namespace) -> None:
    """Collect and label states for a learned Delta V (experiments/dataset.py)."""
    from .core.config import typed
    from .experiments.dataset import DatasetConfig, DatasetJob
    from .experiments.dataset import run as run_dataset

    settings = dict(kv.split("=", 1) for kv in args.config)
    cfg = DatasetConfig(**typed(DatasetConfig, settings))
    overrides = dict(kv.split("=", 1) for kv in args.set)
    jobs = [DatasetJob(args.domain, overrides, w, cfg) for w in worlds(args.worlds)]
    for world, n in run_dataset(jobs, Path(args.out), args.jobs):
        print(f"world {world:3d}: {n} rows", flush=True)


def run(args: argparse.Namespace) -> None:
    """Paired runs of the planners on the worlds, one JSON line per (world, planner)."""
    from .experiments.run import Job
    from .experiments.run import run as run_jobs

    overrides = dict(kv.split("=", 1) for kv in args.set)
    from .experiments.run import default_planners

    planners = tuple(split_specs(args.planners)) if args.planners else default_planners(args.domain)
    jobs = [Job(args.domain, overrides, w, planners) for w in worlds(args.worlds)]
    for row in run_jobs(jobs, Path(args.out), args.jobs):
        print(f"world {row['world']:3d} {row['planner']:8s} lateness {row['lateness']:8.2f}", flush=True)


def main(argv: list[str] | None = None) -> None:
    from .experiments.run import DOMAINS

    parser = argparse.ArgumentParser(prog="ctap", description=__doc__)
    sub = parser.add_subparsers(dest="command")
    p = sub.add_parser("explain", help="print a worked example's quantities")
    p.add_argument("example", choices=sorted(EXAMPLES))
    p = sub.add_parser("run", help="paired runs of planners on a domain's worlds")
    p.add_argument("domain", choices=sorted(DOMAINS))
    p.add_argument("--worlds", default="0:20", help="seeds, e.g. 0:20")
    p.add_argument(
        "--planners", default="", help="specs, comma-separated (default: every planner, plus the oracle on prototypes)"
    )
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a domain config override")
    p.add_argument("--out", default="results/results.jsonl")
    p.add_argument("--jobs", type=int, default=1, help="worlds run in parallel")
    p = sub.add_parser("dataset", help="states labelled by exact solves, for a learned Delta V")
    p.add_argument("domain", choices=sorted(DOMAINS))
    p.add_argument("--worlds", default="0:20", help="seeds, e.g. 0:20 (split train and test by world)")
    p.add_argument("--config", action="append", default=[], metavar="KEY=VALUE", help="a DatasetConfig setting")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a domain config override")
    p.add_argument("--out", default="data/dataset.jsonl")
    p.add_argument("--jobs", type=int, default=1, help="worlds run in parallel")
    p = sub.add_parser("estimator-eval", help="a learned Delta V model's error on labelled datasets")
    p.add_argument("paths", nargs="+")
    p.add_argument("--model", required=True, help="module:factory")
    p.add_argument("--weights", default=None, help="passed to the factory")
    p = sub.add_parser("report", help="paired comparison from results files")
    p.add_argument("paths", nargs="+")
    p.add_argument("--baseline", default="end_ap")
    args = parser.parse_args(argv)
    if args.command == "explain":
        explain(args.example)
    elif args.command == "run":
        run(args)
    elif args.command == "dataset":
        dataset(args)
    elif args.command == "estimator-eval":
        from .experiments.estimator_eval import report as eval_report

        print(eval_report([Path(p) for p in args.paths], args.model, args.weights))
    elif args.command == "report":
        from .experiments.report import report

        print(report([Path(p) for p in args.paths], args.baseline))
    else:
        parser.print_help()
