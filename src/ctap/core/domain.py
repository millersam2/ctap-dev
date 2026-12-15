"""The domain format (Def 4.5): railroad operators plus routines, request types, an arrival model and a layout.

`build_domain` grounds the operators, checks the format, and compiles every negated fluent (in preconditions, routine
goals and request-type goals) to a positive `not-P` fluent once, with railroad's own compilation, so that the search
never meets a negation and hypothetical request goals never trigger a recompilation.

What a request does when it arrives (Def 4.5 item 4) is `Domain.arrival`: it uses up a prepared item if one is there,
else takes the lowest free level. `Domain.apply` changes the fluents and keeps the `not-` bookkeeping in step.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field

from railroad.core import (
    Action,
    GroundedEffect,
    Operator,
    State,
    convert_action_effects,
    convert_action_to_positive_preconditions,
    convert_state_to_positive_preconditions,
    create_positive_fluent_mapping,
    extract_negative_preconditions,
)
from railroad.core import Fluent as F

from .arrivals import ArrivalModel
from .state import Goal

RESERVED = frozenset({"waiting", "found"})  # railroad's; `free` and `at` are allowed for their railroad meaning
Point = tuple[float, float, float]
# (label, prob, [(goal, arrival fluents), ...one per level]) or the same with prepared items appended
RequestSpec = (
    tuple[str, float, Sequence[tuple[Iterable[str], Iterable[str]]]]
    | tuple[str, float, Sequence[tuple[Iterable[str], Iterable[str]]], Iterable[str]]
)


@dataclass(frozen=True)
class Level:
    """One open request of a specific kind: its goal, and the arrival fluents that make the goal false."""

    goal: Goal
    arrival: frozenset[str]


@dataclass(frozen=True)
class Recipe:
    """A candidate preparation recipe (Def 8.3): fixed steps, each an action name, `goto <place>` (a move unless the
    robot is there) or `return` (back to where the recipe started). Expanded by `ctap.core.prep.expand`."""

    name: str
    steps: tuple[str, ...]


@dataclass(frozen=True)
class SpecificRequest:
    """Water for p1: its probability within the type, one level per request of it that can be open at once, and the
    prepared items that serve it on the spot (a glass set out at p1's seat)."""

    label: str
    prob: float
    levels: tuple[Level, ...]
    prepared: tuple[str, ...] = ()


@dataclass(frozen=True)
class ArrivalEffect:
    """What one request does to the world when it arrives (A_k(s), Def 4.5 item 4)."""

    add: frozenset[str]
    remove: frozenset[str]
    goal: Goal | None  # None: served on arrival by a prepared item, never joins O
    overflow: bool = False


@dataclass(frozen=True)
class RequestType:
    """Def 4.5 item 4: a type k, a distribution over specific requests (water for p1 or for p2)."""

    name: str
    specific: tuple[SpecificRequest, ...]

    @property
    def probs(self) -> tuple[float, ...]:
        return tuple(r.prob for r in self.specific)


@dataclass(frozen=True)
class Routine:
    """Def 4.5 item 6: a routine (g_j, r_j, d_j) of the episode's fixed list."""

    goal: Goal
    release: float
    due: float
    label: str = ""


@dataclass(frozen=True)
class Layout:
    """Where things are, for the scene-graph view: rooms and places with 3-D positions (metres), and which binary
    fluents are spatial relations ("at" -> "at", "holding" -> "holding")."""

    rooms: Mapping[str, Point]
    places: Mapping[str, tuple[str, Point]]  # place -> (room, position)
    relations: Mapping[str, str] = field(default_factory=dict)  # fluent name -> edge label


@dataclass(frozen=True, eq=False)
class Domain:
    name: str
    robot: str
    actions: tuple[Action, ...]  # grounded and compiled (no negated preconditions)
    initial: State  # s_0, compiled
    busy: Mapping[str, float]  # action name -> b_a
    routines: tuple[Routine, ...]
    request_types: tuple[RequestType, ...]
    arrivals: ArrivalModel
    negation: Mapping[str, str]  # P -> not-P, for every compiled negation (Def 4.5 item 3)
    layout: Layout | None = None
    prep_actions: tuple[Action, ...] = ()  # preparation-only (Def 8.3): recipes use them, the search never does
    recipes: tuple[Recipe, ...] = ()  # candidate preparation recipes (Def 8.3)

    def action(self, name: str) -> Action | None:
        """The grounded action with this name, a search action or a preparation-only one."""
        return next((a for a in (*self.actions, *self.prep_actions) if a.name == name), None)

    def request_type(self, name: str) -> RequestType:
        return next(k for k in self.request_types if k.name == name)

    def arrival(self, s: State, request: SpecificRequest) -> ArrivalEffect:
        """A_k(s) (Def 4.5 item 4): a prepared item that holds is used up and serves the request at once; otherwise
        the request takes the lowest level whose arrival fluents do not all hold. With every level taken it merges
        with the top one (an overflow)."""
        fluents = s.fluent_names
        for item in request.prepared:
            if item in fluents:
                return ArrivalEffect(frozenset(), frozenset({item}), None)
        for lv in request.levels:
            if not lv.arrival <= fluents:
                return ArrivalEffect(lv.arrival, frozenset(), lv.goal)
        top = request.levels[-1]
        return ArrivalEffect(top.arrival, frozenset(), top.goal, overflow=True)

    def apply(self, s: State, add: frozenset[str], remove: frozenset[str] = frozenset()) -> State:
        """s (+) A: fluents added and removed outside an action, with their `not-` fluents kept in step."""
        if not add and not remove:
            return s
        names = (set(s.fluent_names) - remove) | add
        names -= {self.negation[f] for f in add if f in self.negation}
        names |= {self.negation[f] for f in remove if f in self.negation}
        return State(s.time, {F(n) for n in names}, s.upcoming_effects)


class DomainError(ValueError):
    pass


def fluent_name(f: F) -> str:
    """'at r1 counter' for F("at r1 counter"), the form `State.fluent_names` uses."""
    return " ".join((f.name, *f.args))


def _literals(spec: Iterable[str]) -> list[F]:
    return [F(s) for s in spec]


def build_domain(
    name: str,
    robot: str,
    operators: Sequence[Operator],
    objects: Mapping[str, Sequence[str]],
    initial: Iterable[str],
    routines: Iterable[tuple[Iterable[str], float, float, str]],
    request_types: Iterable[tuple[str, Sequence[RequestSpec]]],
    arrivals: ArrivalModel,
    layout: Layout | None = None,
    prep_operators: Sequence[Operator] = (),
    recipes: Iterable[Recipe] = (),
) -> Domain:
    """Ground, check and compile a domain.

    Goals are written as fluent strings, a leading "not " negating one: ["served o1"], ["not thirsty p1"].
    routines: (goal, release, due, label).
    request_types: (name, [(label, prob, [(goal, arrival fluents), ...one per level], prepared items), ...]);
    arrival fluents and prepared items are positive fluents; the prepared items may be left out.
    prep_operators: preparation-only operators (Def 8.3), used by `recipes` and never offered to the search.
    """
    prep_names = {op.name for op in prep_operators}
    actions = [a for op in (*operators, *prep_operators) for a in op.instantiate(objects)]
    routines = list(routines)
    request_types = [(k, list(rs)) for k, rs in request_types]
    levels = [lv for _, rs in request_types for r in rs for lv in r[2]]
    prepared = [_literals(r[3]) for _, rs in request_types for r in rs if len(r) > 3]
    goal_literals = [_literals(g) for g, *_ in routines] + [_literals(g) for g, _ in levels]
    arrival_literals = [_literals(a) for _, a in levels]
    if any(f.negated for a in arrival_literals + prepared for f in a):
        raise DomainError("arrival fluents and prepared items must be positive")

    init = State(0.0, set(_literals(initial)))
    _check_names(actions, init, goal_literals + arrival_literals + prepared)
    actions = _drop_impossible(actions, init, {f.name for a in arrival_literals + prepared for f in a})
    busy = {a.name: _busy_time(a, robot) for a in actions}

    negated = extract_negative_preconditions(actions) | {~f for g in goal_literals for f in g if f.negated}
    mapping = create_positive_fluent_mapping(negated)
    compiled = tuple(
        convert_action_effects(convert_action_to_positive_preconditions(a, mapping), mapping) for a in actions
    )

    def goal(spec: Iterable[str]) -> Goal:
        return frozenset(fluent_name(mapping[~f] if f.negated else f) for f in _literals(spec))

    negation = {fluent_name(f): fluent_name(nf) for f, nf in mapping.items()}
    s0 = convert_state_to_positive_preconditions(init, mapping)
    types = []
    for k, rs in request_types:
        total = sum(r[1] for r in rs)
        if abs(total - 1.0) > 1e-9:
            raise DomainError(f"request type {k}: probabilities sum to {total}, not 1")
        if any(not r[2] for r in rs):
            raise DomainError(f"request type {k}: every specific request needs at least one level")
        specific = tuple(
            SpecificRequest(
                label=r[0],
                prob=r[1],
                levels=tuple(Level(goal(g), frozenset(fluent_name(f) for f in _literals(a))) for g, a in r[2]),
                prepared=tuple(fluent_name(f) for f in _literals(r[3])) if len(r) > 3 else (),
            )
            for r in rs
        )
        types.append(RequestType(k, specific))
    is_prep = lambda a: a.name.split()[0] in prep_names
    domain = Domain(
        name=name,
        robot=robot,
        actions=tuple(a for a in compiled if not is_prep(a)),
        prep_actions=tuple(a for a in compiled if is_prep(a)),
        recipes=tuple(recipes),
        initial=s0,
        busy=busy,
        routines=tuple(Routine(goal(g), r, d, label) for g, r, d, label in routines),
        request_types=tuple(types),
        arrivals=arrivals,
        negation=negation,
        layout=layout,
    )
    for t in types:
        for lv in (lv for r in t.specific for lv in r.levels):
            if lv.goal <= domain.apply(s0, lv.arrival).fluent_names:
                raise DomainError(f"request type {t.name}: goal {sorted(lv.goal)} holds on arrival (Def 4.5 item 4)")
    if set(arrivals.mix) != {k.name for k in types}:
        raise DomainError(
            f"the arrival mix covers {sorted(arrivals.mix)}, the request types are {[k.name for k in types]}"
        )
    return domain


def _effects(a: Action) -> list[GroundedEffect]:
    return list(a.effects)


def _busy_time(a: Action, robot: str) -> float:
    """b_a: the time of the one effect that restores `free robot` (Def 4.5 item 2), after checking the action's form."""
    free = F(f"free {robot}")
    if free not in a.preconditions:
        raise DomainError(f"{a.name}: every action needs `free {robot}` as a precondition (Def 4.2)")
    restores = []
    for e in _effects(a):
        if e.is_probabilistic or e.is_conditional:
            raise DomainError(f"{a.name}: effects must be deterministic and unconditional (Def 4.5 item 2)")
        if free in e.resulting_fluents:
            restores.append(e.time)
        if ~free in e.resulting_fluents and e.time != 0.0:
            raise DomainError(f"{a.name}: `free {robot}` must be removed when the action starts")
    if not any(~free in e.resulting_fluents and e.time == 0.0 for e in _effects(a)):
        raise DomainError(f"{a.name}: the action must remove `free {robot}` when it starts (Def 4.2)")
    if len(restores) != 1:
        raise DomainError(f"{a.name}: needs exactly one effect restoring `free {robot}`, has {len(restores)}")
    if restores[0] <= 0:
        raise DomainError(f"{a.name}: busy time must be positive")
    return restores[0]


def _drop_impossible(actions: list[Action], init: State, arriving: set[str]) -> list[Action]:
    """Drop the groundings whose static preconditions (fluents no effect or arrival changes) are false in s_0: they
    can never apply (give-water to p1 at p2's seat)."""
    changed = {f.name for a in actions for e in _effects(a) for f in e.resulting_fluents} | arriving
    return [
        a for a in actions if all(f in init.fluents for f in a.preconditions if not f.negated and f.name not in changed)
    ]


def _check_names(actions: list[Action], init: State, goals: list[list[F]]) -> None:
    """Reserved names (Def 4.5): railroad's `waiting`/`found`, and the `not-` prefix of the compilation."""
    seen = {f.name for f in init.fluents} | {f.name for g in goals for f in g}
    for a in actions:
        seen |= {f.name for f in a.preconditions}
        seen |= {f.name for e in _effects(a) for f in e.resulting_fluents}
    bad = sorted(n for n in seen if n in RESERVED or n.startswith("not-"))
    if bad:
        raise DomainError(f"reserved fluent names used: {bad}")
