"""The pancake breakfast (§1): pancake orders are routines, water requests arrive at random.

Places: the counter (kitchen; the stove and the oven are there), the table (dining room; orders are served there) and
one seat per person (living room; water is handed over there). The robot holds one thing at a time, and every action
that uses its hands (mixing, the griddle, the oven, plating, filling a glass) needs them empty.

Pancakes: `mix` the batter, then either `griddle` it (fast, but the robot is committed throughout) or `start-oven`,
wait for the preheat, and `load-oven` (the robot is free while it bakes, but it is slower). Then `plate` and `serve`.
Water: each request from p wants its own glass. The i-th request open at once from p adds `thirsty-i p` (its level,
Def 4.5 item 4) and is done when `thirsty-i p` is gone. `fill-water` at the counter (only for someone who has asked),
then `give-water-i` at p's seat, which serves p's highest open level; `pour-out` at the counter empties the robot's
hands. Preparation is outside the search (§8.7): the preparation-only `fill-glass` and `set-glass` let a recipe set a
filled glass out at p's seat, a prepared item (Def 4.5 item 4) that p's next request uses at once. Glasses are set
down only at seats, so the only other stock of water is the glass in hand (§9 assumption 8).
"""

from __future__ import annotations

from railroad.core import Effect, Operator
from railroad.core import Fluent as F
from railroad.operators import construct_move_operator

from ...core.arrivals import ArrivalModel, Piecewise
from ...core.domain import Domain, Layout, Recipe, build_domain
from .config import PancakesConfig

R = "r1"


def people(c: PancakesConfig) -> list[str]:
    return [f"p{i}" for i in range(1, c.n_people + 1)]


def seat(p: str) -> str:
    return f"seat-{p}"


def act(
    name: str,
    params: list[tuple[str, str]],
    pre: list[F],
    busy: float,
    start: set[F],
    end: set[F],
    later: tuple[tuple[float, set[F]], ...] = (),
) -> Operator:
    """An operator in railroad's style (Def 4.5 item 2): requires and removes `free`, restores it after `busy`."""
    effects = [
        Effect(0, resulting_fluents={F("not free ?r"), *start}),
        Effect(busy, resulting_fluents={F("free ?r"), *end}),
        *(Effect(t, resulting_fluents=fs) for t, fs in later),
    ]
    return Operator(name, [("?r", "robot"), *params], [F("free ?r"), *pre], effects)


def operators(c: PancakesConfig) -> list[Operator]:
    o, p, l = ("?o", "order"), ("?p", "person"), ("?l", "location")
    at = lambda place: F(f"at ?r {place}")
    give = [
        act(
            f"give-water-{i}",
            [p, l],
            [F("at ?r ?l"), F("sits ?p ?l"), F("holding-water ?r"), F(f"thirsty-{i} ?p")]
            + ([~F(f"thirsty-{i + 1} ?p")] if i < c.max_open_per_person else []),
            c.t_give,
            {F("not holding-water ?r")},
            {F("empty ?r"), F(f"not thirsty-{i} ?p")},
        )
        for i in range(1, c.max_open_per_person + 1)
    ]
    return [
        construct_move_operator(lambda r, a, b: travel(c, a, b)),
        act("mix", [o], [at("counter"), F("empty ?r"), F("raw ?o")], c.t_mix, {F("not raw ?o")}, {F("batter ?o")}),
        act(
            "griddle",
            [o],
            [at("counter"), F("empty ?r"), F("batter ?o")],
            c.t_griddle,
            {F("not batter ?o")},
            {F("cooked ?o")},
        ),
        act(
            "start-oven",
            [],
            [at("counter"), F("empty ?r"), F("oven-off")],
            c.t_start_oven,
            {F("not oven-off")},
            set(),
            later=((c.t_start_oven + c.t_preheat, {F("oven-hot")}),),
        ),
        act(
            "load-oven",
            [o],
            [at("counter"), F("empty ?r"), F("batter ?o"), F("oven-hot"), F("avail oven")],
            c.t_load_oven,
            {F("not batter ?o"), F("not avail oven"), F("in-oven ?o")},
            set(),
            later=((c.t_load_oven + c.t_bake, {F("cooked ?o"), F("not in-oven ?o"), F("avail oven")}),),
        ),
        act(
            "plate",
            [o],
            [at("counter"), F("cooked ?o"), F("empty ?r")],
            c.t_plate,
            {F("not cooked ?o"), F("not empty ?r")},
            {F("holding ?r ?o")},
        ),
        act(
            "serve",
            [o],
            [at("table"), F("holding ?r ?o")],
            c.t_serve,
            {F("not holding ?r ?o")},
            {F("empty ?r"), F("served ?o")},
        ),
        act(
            "fill-water",
            [p],
            [at("counter"), F("empty ?r"), F("thirsty-1 ?p")],
            c.t_fill,
            {F("not empty ?r")},
            {F("holding-water ?r")},
        ),
        act(
            "pour-out",
            [],
            [at("counter"), F("holding-water ?r")],
            c.t_pour_out,
            {F("not holding-water ?r")},
            {F("empty ?r")},
        ),
        *give,
    ]


def prep_operators(c: PancakesConfig) -> list[Operator]:
    """Preparation-only operators (Def 8.3): a glass nobody has asked for yet, set out at a seat."""
    p, l = ("?p", "person"), ("?l", "location")
    return [
        act(
            "fill-glass",
            [],
            [F("at ?r counter"), F("empty ?r")],
            c.t_fill,
            {F("not empty ?r")},
            {F("holding-water ?r")},
        ),
        act(
            "set-glass",
            [l, p],
            [F("at ?r ?l"), F("sits ?p ?l"), F("holding-water ?r"), ~F("glass-at ?l")],
            c.t_set_glass,
            {F("not holding-water ?r")},
            {F("empty ?r"), F("glass-at ?l")},
        ),
    ]


def recipes(c: PancakesConfig) -> list[Recipe]:
    """Candidate preparation (Def 8.3): a glass at each person's seat, and going to wait at each place."""
    glass = [
        Recipe(
            f"glass at {seat(p)}",
            ("goto counter", f"fill-glass {R}", f"goto {seat(p)}", f"set-glass {R} {seat(p)} {p}", "return"),
        )
        for p in people(c)
    ]
    return glass + [Recipe(f"wait at {l}", (f"goto {l}",)) for l in ["counter", "table", *map(seat, people(c))]]


def water_levels(c: PancakesConfig, p: str) -> list[tuple[list[str], list[str]]]:
    """Level i of water for p: the goal `not thirsty-i p`, the arrival fluent `thirsty-i p` (Def 4.5 item 4)."""
    return [([f"not thirsty-{i} {p}"], [f"thirsty-{i} {p}"]) for i in range(1, c.max_open_per_person + 1)]


def travel(c: PancakesConfig, a: str, b: str) -> float:
    x, y = sorted("seat" if p.startswith("seat-") else p for p in (a, b))
    return {
        ("counter", "table"): c.t_counter_table,
        ("counter", "seat"): c.t_counter_seat,
        ("seat", "table"): c.t_table_seat,
        ("seat", "seat"): c.t_seat_seat,
    }[(x, y)]


def layout(c: PancakesConfig) -> Layout:
    seats = {seat(p): ("living", (8.0, 1.5 * i - 0.75 * (c.n_people - 1), 0.45)) for i, p in enumerate(people(c))}
    return Layout(
        rooms={"kitchen": (0.0, 0.0, 0.0), "dining": (4.0, 0.0, 0.0), "living": (8.0, 0.0, 0.0)},
        places={"counter": ("kitchen", (0.5, 0.0, 0.9)), "table": ("dining", (4.0, 0.0, 0.75)), **seats},
        relations={"at": "at", "holding": "holding", "sits": "sits at"},
    )


def build(c: PancakesConfig | None = None) -> Domain:
    c = c or PancakesConfig()
    ps = people(c)
    assert len(c.orders) == c.n_people, "one (release, due) per person"
    orders = [f"o{i}" for i in range(1, c.n_people + 1)]
    initial = [f"free {R}", f"at {R} counter", f"empty {R}", "oven-off", "avail oven"]
    initial += [f"raw {o}" for o in orders] + [f"sits {p} {seat(p)}" for p in ps]
    return build_domain(
        name="pancakes",
        robot=R,
        operators=operators(c),
        objects={"robot": [R], "order": orders, "person": ps, "location": ["counter", "table", *map(seat, ps)]},
        initial=initial,
        routines=[
            ([f"served {o}"], r, d, f"pancakes for {p}") for o, p, (r, d) in zip(orders, ps, c.orders, strict=True)
        ],
        request_types=[
            ("water", [(f"water for {p}", 1 / len(ps), water_levels(c, p), [f"glass-at {seat(p)}"]) for p in ps])
        ],
        arrivals=ArrivalModel(Piecewise.constant(c.rate_per_min), {"water": Piecewise.constant(1.0)}, c.end_min),
        layout=layout(c),
        prep_operators=prep_operators(c),
        recipes=recipes(c),
    )
