"""The multi-order kitchen: the one-location kitchen (`kitchen.py`) with several orders and an oven that holds them all.

It isolates the mechanism behind iaap-dev's largest gains: each order can be griddled (the robot is committed for 8
minutes, so requests wait) or baked (the robot is free while it bakes, and one preheat serves every order in the
oven). With several orders, End-AP griddles order after order while a request-aware planner can bake them together.
Like the kitchen, there are no moves and nothing to prepare, so exact CTAP stays affordable.

Orders are routines: order i is released at `orders[i][0]` (when the robot learns of it) and due at `orders[i][1]`.
The oven, once on, stays hot; it holds any number of orders, each baking for `t_bake` from when it is loaded.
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
class KitchenBatchConfig:
    orders: tuple[tuple[float, float], ...] = doc(
        ((0.0, 35.0), (10.0, 45.0), (20.0, 55.0)), "per order: (release, due), in minutes"
    )
    rate_per_h: float = doc(6.0, "help requests per hour")
    end_min: float = doc(90.0, "E: requests arrive during the first this many minutes")
    max_open: int = doc(3, "L: requests open at once; more merge (an overflow)")
    t_mix: float = doc(2.0, "mix one order's batter")
    t_griddle: float = doc(8.0, "griddle one order (the robot is committed throughout)")
    t_start_oven: float = doc(0.25, "switch the oven on")
    t_preheat: float = doc(10.0, "the oven heats up on its own")
    t_load_oven: float = doc(0.5, "put one order's batter in the oven")
    t_bake: float = doc(15.0, "it bakes on its own")
    t_serve: float = doc(1.5, "plate, carry and serve one order")
    t_help: float = doc(1.75, "serve one help request")


def _act(
    name: str,
    params: list[tuple[str, str]],
    pre: list[F],
    busy: float,
    end: set[F],
    later: tuple[tuple[float, set[F]], ...] = (),
) -> Operator:
    """Requires and removes `free`, restores it after `busy` (Def 4.5 item 2)."""
    effects = [
        Effect(0, resulting_fluents={F("not free ?r")}),
        Effect(busy, resulting_fluents={F("free ?r"), *end}),
        *(Effect(t, resulting_fluents=fs) for t, fs in later),
    ]
    return Operator(name, [("?r", "robot"), *params], [F("free ?r"), *pre], effects)


def operators(c: KitchenBatchConfig) -> list[Operator]:
    o = ("?o", "order")
    helps = [
        _act(
            f"help-{i}",
            [],
            [F(f"calling-{i}")] + ([~F(f"calling-{i + 1}")] if i < c.max_open else []),
            c.t_help,
            {F(f"not calling-{i}")},
        )
        for i in range(1, c.max_open + 1)
    ]
    return [
        _act("mix", [o], [F("raw ?o")], c.t_mix, {F("not raw ?o"), F("batter ?o")}),
        _act("griddle", [o], [F("batter ?o")], c.t_griddle, {F("not batter ?o"), F("cooked ?o")}),
        _act(
            "start-oven",
            [],
            [F("oven-off")],
            c.t_start_oven,
            {F("not oven-off")},
            later=((c.t_start_oven + c.t_preheat, {F("oven-hot")}),),
        ),
        _act(
            "load-oven",
            [o],
            [F("batter ?o"), F("oven-hot")],
            c.t_load_oven,
            {F("not batter ?o"), F("in-oven ?o")},
            later=((c.t_load_oven + c.t_bake, {F("cooked ?o"), F("not in-oven ?o")}),),
        ),
        _act("serve", [o], [F("cooked ?o")], c.t_serve, {F("not cooked ?o"), F("served ?o")}),
        *helps,
    ]


def build(c: KitchenBatchConfig | None = None) -> Domain:
    c = c or KitchenBatchConfig()
    orders = [f"o{i}" for i in range(1, len(c.orders) + 1)]
    levels = [([f"not calling-{i}"], [f"calling-{i}"]) for i in range(1, c.max_open + 1)]
    return build_domain(
        name="kitchen_batch",
        robot=R,
        operators=operators(c),
        objects={"robot": [R], "order": orders},
        initial=[f"free {R}", "oven-off", *(f"raw {o}" for o in orders)],
        routines=[([f"served {o}"], r, d, f"order {o}") for o, (r, d) in zip(orders, c.orders, strict=True)],
        request_types=[("help", [("help", 1.0, levels)])],
        arrivals=ArrivalModel(Piecewise.constant(c.rate_per_h / 60.0), {"help": Piecewise.constant(1.0)}, c.end_min),
    )
