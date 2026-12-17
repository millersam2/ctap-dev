"""Command line: `ctap <command>`. Commands are added as milestones land."""

from __future__ import annotations

import argparse

from .experiments.explain import EXAMPLES


def explain(name: str) -> None:
    """Print a worked example's quantities, to compare line by line with docs/worked_examples.md."""
    rows = EXAMPLES[name]()
    width = max(len(q) for q, _ in rows)
    print(f"{name.upper()} (docs/worked_examples.md)")
    for q, v in rows:
        print(f"  {q:<{width}}  {v if isinstance(v, str) else f'{v:.6g}'}")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="ctap", description=__doc__)
    sub = parser.add_subparsers(dest="command")
    p = sub.add_parser("explain", help="print a worked example's quantities")
    p.add_argument("example", choices=sorted(EXAMPLES))
    args = parser.parse_args(argv)
    if args.command == "explain":
        explain(args.example)
    else:
        parser.print_help()
