"""The scene-graph view: rooms, places, the robot and objects with 3-D positions and relations, built from the
fluents and the domain's `Layout`, plus the open tasks and the clock."""

from __future__ import annotations

from dataclasses import dataclass

from ..core.context import EpisodeContext
from ..core.domain import Layout, Point
from ..core.dynamics import free_at
from ..core.state import SysState, Task
from .text import visible


@dataclass(frozen=True)
class Node:
    id: str
    kind: str  # "room", "place", "robot" or "object"
    position: Point | None
    attributes: tuple[str, ...] = ()  # unary fluents: ("hot",), ("dirty",)


@dataclass(frozen=True)
class SceneGraph:
    time: float
    robot_busy_until: float
    nodes: tuple[Node, ...]
    edges: tuple[tuple[str, str, str], ...]  # (subject, relation, object): ("p1", "in", "living")
    facts: tuple[str, ...]  # fluents that are neither attributes nor relations ("oven-hot")
    open_tasks: tuple[Task, ...]


class SceneGraphView:
    name = "scene_graph"

    def render(self, s: SysState, ctx: EpisodeContext) -> SceneGraph:
        layout = ctx.domain.layout or Layout({}, {})
        robot = ctx.domain.robot
        edges = [(p, "in", room) for p, (room, _) in layout.places.items()]
        attrs: dict[str, list[str]] = {}
        facts = []
        for f in visible(s.fluents):
            name, *args = f.split()
            if len(args) == 2 and name in layout.relations:
                edges.append((args[0], layout.relations[name], args[1]))
            elif len(args) == 1:
                attrs.setdefault(args[0], []).append(name)
            else:
                facts.append(f)
        where = {a: b for a, rel, b in edges if rel == layout.relations.get("at", "at") and b in layout.places}
        nodes = [Node(r, "room", pos) for r, pos in layout.rooms.items()]
        nodes += [Node(p, "place", pos, tuple(sorted(attrs.get(p, [])))) for p, (_, pos) in layout.places.items()]
        things = ({x for a, _, b in edges for x in (a, b)} | set(attrs)) - set(layout.rooms) - set(layout.places)
        for x in sorted(things):
            pos = layout.places[where[x]][1] if x in where else None
            nodes.append(Node(x, "robot" if x == robot else "object", pos, tuple(sorted(attrs.get(x, [])))))
        return SceneGraph(
            time=s.time,
            robot_busy_until=free_at(s.state, robot),
            nodes=tuple(nodes),
            edges=tuple(edges),
            facts=tuple(facts),
            open_tasks=s.open,
        )
