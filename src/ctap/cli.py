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


def run(args: argparse.Namespace) -> None:
    """Paired runs of the planners on the worlds, one JSON line per (world, planner)."""
    from .experiments.run import Job
    from .experiments.run import run as run_jobs

    overrides = dict(kv.split("=", 1) for kv in args.set)
    planners = tuple(args.planners.split(","))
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
    p.add_argument("--planners", default="myopic,end_ap,ctap1,ctap,oracle")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a domain config override")
    p.add_argument("--out", default="results/results.jsonl")
    p.add_argument("--jobs", type=int, default=1, help="worlds run in parallel")
    p = sub.add_parser("report", help="paired comparison from results files")
    p.add_argument("paths", nargs="+")
    p.add_argument("--baseline", default="end_ap")
    args = parser.parse_args(argv)
    if args.command == "explain":
        explain(args.example)
    elif args.command == "run":
        run(args)
    elif args.command == "report":
        from .experiments.report import report

        print(report([Path(p) for p in args.paths], args.baseline))
    else:
        parser.print_help()
