# ctap: continuous-time anticipatory planning

A robot does chores with deadlines while people make requests at random. Planners differ in how they price the
requests that may arrive while a plan runs. CTAP prices them at the states the plan passes through.

The specification is [docs/theoretical_framework.md](docs/theoretical_framework.md); code cites its Defs and Eqs.
Worked examples with hand-derived solutions are in [docs/worked_examples.md](docs/worked_examples.md).

```
uv sync          # builds railroad's C++ core
uv run pytest    # fast tests; `-m slow` for the long ones
```

## Package layout

```
src/ctap/
  core/            the model: tasks and system states, domain format, dynamics, arrivals, lateness cost
  views/           what a planner sees: symbolic state, 3-D scene graph, or text
  planning/
    estimators/    ΔV_k estimators (exact; closed form and learned later)
    heuristic/     admissible heuristic: unavoidable lateness + LM-cut
    objectives/    myopic, End-AP, CTAP
    planners/      search planners and LLM planners, behind one Planner interface
    search.py      adapter to railroad's C++ ctap_search
  sim/             execution loop and hindsight oracle
  domains/         domains (pancakes/) and the worked-example scenarios (examples/)
  experiments/     paired runs and reports
  cli.py           the `ctap` command
docs/              the framework specification and the worked examples
tests/
```

Imports point one way: `views` and `planning` use `core`, `sim` uses both, and `experiments` uses `sim`. Domains use only
`core`.

Three plug-in points keep components swappable:

- `planning/estimators/base.py`: `Estimator`, which computes ΔV_k. Objectives take an estimator and never import a
  specific one.
- `planning/planners/base.py`: `Planner.decide(observation) -> Decision`. Search and LLM planners are peers.
- `views/base.py`: `View.render(state, context) -> observation`.

Each has a registry, so experiments pick components by name.
