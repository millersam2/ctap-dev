"""The one-location kitchen (docs/worked_examples.md, used by E4 and E6): pancakes with everything at the counter.

There are no moves and nothing to prepare, so a request's cost depends only on how long the robot is busy and on the
order: small enough to derive by hand, and to run exact CTAP on. Busy times are the pancake domain's, with plating,
carrying and serving folded into one `serve`. One request type, "help": the i-th request open at once adds
`calling-i` (Def 4.5 item 4) and `help-i` serves the highest open level.
"""

from __future__ import annotations

from dataclasses import dataclass

from railroad.core import Effect, Operator
from railroad.core import Fluent as F

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.config import doc
from ...core.domain import Domain, build_domain

R = "r1"


@dataclass(frozen=True, kw_only=True)
class KitchenConfig:
    rate_per_h: float = doc(3.6, "help requests per hour")
    due: float = doc(26.0, "the order's due time (released at 0)")
    end_min: float = doc(90.0, "E: requests arrive during the first this many minutes")
    max_open: int = doc(2, "L: requests open at once; more merge (an overflow)")
    t_mix: float = doc(2.0, "mix the batter")
    t_griddle: float = doc(8.0, "griddle (the robot is committed throughout)")
    t_start_oven: float = doc(0.25, "switch the oven on")
    t_preheat: float = doc(10.0, "the oven heats up on its own")
    t_load_oven: float = doc(0.5, "put the batter in the oven")
    t_bake: float = doc(15.0, "it bakes on its own")
    t_serve: float = doc(1.5, "plate, carry and serve")
    t_help: float = doc(1.75, "serve one help request")


def _act(name: str, pre: list[F], busy: float, end: set[F], later: tuple[tuple[float, set[F]], ...] = ()) -> Operator:
    """Requires and removes `free`, restores it after `busy` (Def 4.5 item 2)."""
    effects = [
        Effect(0, resulting_fluents={F("not free ?r")}),
        Effect(busy, resulting_fluents={F("free ?r"), *end}),
        *(Effect(t, resulting_fluents=fs) for t, fs in later),
    ]
    return Operator(name, [("?r", "robot")], [F("free ?r"), *pre], effects)


def operators(c: KitchenConfig) -> list[Operator]:
    helps = [
        _act(
            f"help-{i}",
            [F(f"calling-{i}")] + ([~F(f"calling-{i + 1}")] if i < c.max_open else []),
            c.t_help,
            {F(f"not calling-{i}")},
        )
        for i in range(1, c.max_open + 1)
    ]
    return [
        _act("mix", [F("raw")], c.t_mix, {F("not raw"), F("batter")}),
        _act("griddle", [F("batter")], c.t_griddle, {F("not batter"), F("cooked")}),
        _act(
            "start-oven",
            [F("oven-off")],
            c.t_start_oven,
            {F("not oven-off")},
            later=((c.t_start_oven + c.t_preheat, {F("oven-hot")}),),
        ),
        _act(
            "load-oven",
            [F("batter"), F("oven-hot"), ~F("in-oven")],
            c.t_load_oven,
            {F("not batter"), F("in-oven")},
            later=((c.t_load_oven + c.t_bake, {F("cooked")}),),
        ),
        _act("serve", [F("cooked")], c.t_serve, {F("not cooked"), F("served")}),
        *helps,
    ]


def build(c: KitchenConfig | None = None) -> Domain:
    c = c or KitchenConfig()
    levels = [([f"not calling-{i}"], [f"calling-{i}"]) for i in range(1, c.max_open + 1)]
    return build_domain(
        name="kitchen",
        robot=R,
        operators=operators(c),
        objects={"robot": [R]},
        initial=[f"free {R}", "raw", "oven-off"],
        routines=[(["served"], 0.0, c.due, "the order")],
        request_types=[("help", [("help", 1.0, levels)])],
        arrivals=ArrivalModel(Piecewise.constant(c.rate_per_h / 60.0), {"help": Piecewise.constant(1.0)}, c.end_min),
    )
