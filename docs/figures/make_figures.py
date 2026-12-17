"""Figures for docs/domains.md, drawn from the domains' default configs (so they follow any change to them).

uv run --with matplotlib python docs/figures/make_figures.py
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("svg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.axes import Axes  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402

from ctap.domains.examples.kitchen import KitchenConfig  # noqa: E402
from ctap.domains.pancakes.config import PancakesConfig  # noqa: E402

OUT = Path(__file__).parent
INK, INK2, GRID, ROOM = "#191919", "#666666", "#e6e6e6", "#f4f4f4"
ROBOT, APPLIANCE, WAITING = "#257de0", "#f47230", "#c4c4c4"  # slots 1 and 2; a neutral for waiting
plt.rcParams.update({"font.size": 9, "font.family": "sans-serif", "svg.fonttype": "none", "text.color": INK})


def _clean(ax: Axes) -> None:
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(INK2)
    ax.tick_params(colors=INK2, length=3)
    ax.xaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def _bar(ax: Axes, y: float, t0: float, t1: float, color: str, label: str = "", h: float = 0.5) -> None:
    """A segment from t0 to t1, with a 2px surface gap and its label inside (or above, if it does not fit). Set the
    axes' x limits first: the fit is measured in inches."""
    ax.barh(y, t1 - t0, left=t0, height=h, color=color, edgecolor="white", linewidth=1.5)
    if not label:
        return
    x0, x1 = ax.get_xlim()
    inches = (t1 - t0) / (x1 - x0) * ax.get_position().width * ax.figure.get_figwidth()
    if inches >= 0.055 * len(label) + 0.06:
        ax.text((t0 + t1) / 2, y, label, ha="center", va="center", color="white" if color == ROBOT else INK, size=8)
    else:
        ax.text((t0 + t1) / 2, y + h / 2 + 0.06, label, ha="center", va="bottom", color=INK2, size=7.5)


FURNITURE, PERSON, FLOOR = "#d9d9d9", "#00b894", "#f4f4f4"  # neutral blocks; slot 3 for people


def _grid(ax: Axes, w: int, h: int) -> None:
    """A w x h floor of unit tiles with light grid lines."""
    ax.add_patch(Rectangle((0, 0), w, h, fc=FLOOR, ec="none", zorder=0))
    for x in range(w + 1):
        ax.plot([x, x], [0, h], color="white", linewidth=1.2, zorder=1)
    for y in range(h + 1):
        ax.plot([0, w], [y, y], color="white", linewidth=1.2, zorder=1)
    ax.set_xlim(-0.2, w + 0.2)
    ax.set_ylim(-0.9, h + 0.5)
    ax.set_aspect("equal")
    ax.axis("off")


def _block(ax: Axes, x: float, y: float, w: float, h: float, color: str, label: str, size: float = 8) -> None:
    """A block on the floor (inset 0.08 so neighbouring blocks keep a gap), labelled inside."""
    ax.add_patch(
        FancyBboxPatch(
            (x + 0.08, y + 0.08),
            w - 0.16,
            h - 0.16,
            boxstyle="round,pad=0,rounding_size=0.08",
            fc=color,
            ec="none",
            zorder=2,
        )
    )
    ink = "white" if color == ROBOT else INK
    ax.text(x + w / 2, y + h / 2, label, ha="center", va="center", size=size, color=ink, zorder=3)


def _boundary(ax: Axes, x: float, y0: float, y1: float) -> None:
    """A dashed line at x from y0 to y1 marking where one room ends and the next begins (nothing blocks the way)."""
    ax.plot([x, x], [y0, y1], color=INK2, linewidth=1.6, linestyle=(0, (5, 3)), zorder=4)


def _route(ax: Axes, a: tuple[float, float], b: tuple[float, float], label: str, rad: float = 0.0) -> None:
    ax.annotate(
        "",
        xy=b,
        xytext=a,
        arrowprops={"arrowstyle": "<->", "color": INK, "linewidth": 1.1, "connectionstyle": f"arc3,rad={rad}"},
        zorder=5,
    )
    # the label sits on the curve: an arc3 Bezier's midpoint is the chord's midpoint moved by rad/2 x (dy, -dx)
    # (the axes have equal aspect, so data and display directions agree)
    dx, dy = b[0] - a[0], b[1] - a[1]
    mx, my = (a[0] + b[0]) / 2 + rad * dy / 2, (a[1] + b[1]) / 2 - rad * dx / 2
    ax.text(mx, my, label, ha="center", va="center", size=7.5, zorder=6, bbox={"fc": "white", "ec": "none", "pad": 1})


def floor_plan(c: PancakesConfig) -> None:
    """The pancake domain as a block world (two people): rooms of tiles, furniture and appliances as blocks, the robot
    at its start, and the travel times between the places the robot can be."""
    fig, ax = plt.subplots(figsize=(7.2, 4.1))
    _grid(ax, 15, 6)
    _boundary(ax, 5, 0, 6)
    _boundary(ax, 10, 0, 6)
    for x, name in ((2.5, "kitchen"), (7.5, "dining room"), (12.5, "living room")):
        ax.text(x, 6.25, name, ha="center", va="bottom", size=9, color=INK2)
    # kitchen: the counter, with the stove (griddle) and the oven against the wall
    _block(ax, 0, 5, 2, 1, APPLIANCE, "stove\n(griddle)")
    _block(ax, 2, 5, 2, 1, APPLIANCE, "oven")
    _block(ax, 0, 3, 4, 1, FURNITURE, "counter\nmix · plate · fill water")
    _block(ax, 2, 2, 1, 1, ROBOT, "r1")
    # dining room: the table, where orders are served
    _block(ax, 6, 2, 3, 2, FURNITURE, "table\nserve pancakes")
    # living room: a seat per person
    _block(ax, 12, 4, 1, 1, FURNITURE, "seat\np1", 7.5)
    _block(ax, 13, 4, 1, 1, PERSON, "p1")
    _block(ax, 12, 1, 1, 1, FURNITURE, "seat\np2", 7.5)
    _block(ax, 13, 1, 1, 1, PERSON, "p2")
    # where the robot stands to act, and the travel times between those places (minutes)
    _route(ax, (3.0, 2.5), (6.0, 2.5), f"{c.t_counter_table:g} min")
    _route(ax, (9.0, 3.5), (12.0, 4.5), f"{c.t_table_seat:g} min")
    _route(ax, (9.0, 2.5), (12.0, 1.5), f"{c.t_table_seat:g} min")
    _route(ax, (12.5, 4.0), (12.5, 2.0), f"{c.t_seat_seat:g} min")
    _route(ax, (4.0, 3.75), (12.0, 4.75), f"{c.t_counter_seat:g} min", rad=-0.12)  # direct, past the table
    _route(ax, (3.0, 2.2), (12.0, 1.25), f"{c.t_counter_seat:g} min", rad=0.12)
    ax.text(
        7.5,
        -0.35,
        f"Travel times (minutes) between the places the robot acts at. The counter-seat edges are direct moves, "
        f"faster than going via the table ({c.t_counter_table + c.t_table_seat:g}).",
        ha="center",
        va="top",
        size=7.5,
        color=INK2,
    )
    handles = [Rectangle((0, 0), 1, 1, color=k) for k in (ROBOT, APPLIANCE, FURNITURE, PERSON)]
    ax.legend(
        handles,
        ["robot (starts at the counter)", "appliance", "furniture", "person"],
        loc="upper left",
        bbox_to_anchor=(0.0, -0.02),
        ncols=4,
        frameon=False,
        fontsize=8,
    )
    fig.tight_layout()
    fig.savefig(OUT / "pancakes_floor_plan.svg")


def kitchen_world(c: KitchenConfig) -> None:
    """The one-location kitchen (kitchen and kitchen_batch) as a block world: everything is within reach of the robot,
    so there is no travel; orders and help requests come to it there."""
    fig, ax = plt.subplots(figsize=(4.6, 3.8))
    _grid(ax, 6, 4)
    ax.text(3, 4.25, "kitchen (one location: no moves)", ha="center", va="bottom", size=9, color=INK2)
    _block(ax, 0, 3, 2, 1, APPLIANCE, f"stove\ngriddle {c.t_griddle:g} min")
    _block(ax, 2, 3, 2, 1, APPLIANCE, f"oven\n{c.t_preheat:g} + {c.t_bake:g} min")
    _block(ax, 4, 3, 2, 1, FURNITURE, "counter\nmix · serve")
    _block(ax, 2, 1, 2, 1, ROBOT, "r1")
    _block(ax, 5, 0, 1, 1, PERSON, "caller")
    _block(ax, 0, 0, 1, 1, FURNITURE, "o1", 8)
    _block(ax, 1, 0, 1, 1, FURNITURE, "o2", 8)
    _block(ax, 2, 0, 1, 1, FURNITURE, "o3", 8)
    ax.text(1.5, -0.25, "orders (kitchen: o1 only)", ha="center", va="top", size=7.5, color=INK2)
    ax.text(5.5, -0.25, f"help: {c.t_help:g} min", ha="center", va="top", size=7.5, color=INK2)
    handles = [Rectangle((0, 0), 1, 1, color=k) for k in (ROBOT, APPLIANCE, FURNITURE, PERSON)]
    ax.legend(
        handles,
        ["robot", "appliance", "counter, orders", "person"],
        loc="upper center",
        bbox_to_anchor=(0.5, 0.0),
        ncols=2,
        frameon=False,
        fontsize=8,
    )
    fig.tight_layout()
    fig.savefig(OUT / "kitchen_world.svg")


def cooking_routes(c: KitchenConfig) -> None:
    """One order by the griddle and by the oven: when the robot is committed and when an appliance runs."""
    fig, ax = plt.subplots(figsize=(7.2, 2.8))
    ax.set_xlim(0, 29)
    ax.set_ylim(0.6, 3.6)
    g1 = c.t_mix + c.t_griddle
    _bar(ax, 3, 0, c.t_mix, ROBOT, "mix")
    _bar(ax, 3, c.t_mix, g1, ROBOT, "griddle (robot committed)")
    _bar(ax, 3, g1, g1 + c.t_serve, ROBOT, "serve")
    hot = c.t_start_oven + c.t_preheat
    load = max(hot, c.t_start_oven + c.t_mix)
    done = load + c.t_load_oven + c.t_bake
    _bar(ax, 1.6, 0, c.t_start_oven, ROBOT)
    _bar(ax, 1.6, c.t_start_oven, c.t_start_oven + c.t_mix, ROBOT, "mix")
    _bar(ax, 1.6, load, load + c.t_load_oven, ROBOT)
    _bar(ax, 1.6, done, done + c.t_serve, ROBOT, "serve")
    _bar(ax, 1.0, c.t_start_oven, hot, APPLIANCE, "preheat (robot free)", h=0.4)
    _bar(ax, 1.0, load + c.t_load_oven, done, APPLIANCE, "bake (robot free)", h=0.4)
    ax.text(c.t_start_oven / 2, 1.6 + 0.33, "start oven", ha="left", va="bottom", size=7.5, color=INK2)
    ax.text(load, 1.6 + 0.33, "load", ha="left", va="bottom", size=7.5, color=INK2)
    ax.axvline(c.due, color=INK, linewidth=1, linestyle=(0, (3, 2)))
    ax.text(c.due + 0.2, 3.35, f"due {c.due:g}", va="center", size=8)
    ax.set_yticks([3, 1.3], ["griddle route", "oven route"], color=INK)
    ax.set_xlabel("minutes from the order's release", color=INK2)
    _clean(ax)
    ax.tick_params(axis="y", length=0)
    handles = [Rectangle((0, 0), 1, 1, color=ROBOT), Rectangle((0, 0), 1, 1, color=APPLIANCE)]
    ax.legend(
        handles,
        ["robot busy", "appliance running"],
        loc="lower left",
        bbox_to_anchor=(0, 1.0),
        ncols=2,
        frameon=False,
        fontsize=8,
    )
    fig.tight_layout()
    fig.savefig(OUT / "cooking_routes.svg")


def water_service(c: PancakesConfig) -> None:
    """How long one water request takes to serve, by where the robot is and what it is doing when it arrives."""
    fill, move, give = c.t_fill, c.t_counter_seat, c.t_give
    rows = [
        ("glass already set out at the seat", []),
        ("robot free at the counter", [("fill", fill, ROBOT), ("to seat", move, ROBOT), ("give", give, ROBOT)]),
        (
            "robot free at the table",
            [
                ("to counter", c.t_counter_table, ROBOT),
                ("fill", fill, ROBOT),
                ("to seat", move, ROBOT),
                ("give", give, ROBOT),
            ],
        ),
        (
            "robot 5 min into the griddle",
            [
                ("rest of the griddle", c.t_griddle - 5, WAITING),
                ("fill", fill, ROBOT),
                ("to seat", move, ROBOT),
                ("give", give, ROBOT),
            ],
        ),
    ]
    fig, ax = plt.subplots(figsize=(7.2, 2.7))
    ax.set_xlim(0, 7.6)
    ax.set_ylim(-0.5, len(rows) - 0.3)
    for y, (_, steps) in enumerate(reversed(rows)):
        t = 0.0
        for label, d, color in steps:
            _bar(ax, y, t, t + d, color, label)
            t += d
        ax.text(t + 0.12, y, f"{t:g} min" if steps else "0 min: served on arrival", va="center", size=8)
    ax.set_yticks(range(len(rows)), [name for name, _ in reversed(rows)], color=INK)
    ax.set_xlabel("minutes after the request (with nothing else open)", color=INK2)
    _clean(ax)
    ax.tick_params(axis="y", length=0)
    handles = [Rectangle((0, 0), 1, 1, color=ROBOT), Rectangle((0, 0), 1, 1, color=WAITING)]
    ax.legend(
        handles,
        ["serving", "waiting for the robot (rem)"],
        loc="lower left",
        bbox_to_anchor=(0, 1.0),
        ncols=2,
        frameon=False,
        fontsize=8,
    )
    fig.tight_layout()
    fig.savefig(OUT / "water_service.svg")


if __name__ == "__main__":
    floor_plan(PancakesConfig())
    kitchen_world(KitchenConfig())
    cooking_routes(KitchenConfig())
    water_service(PancakesConfig())
