# ctap: notes for coding agents

Continuous-time anticipatory planning on railroad. The specification is `docs/theoretical_framework.md`: cite its
Defs and Eqs in docstrings, and change the document first when the model changes.

## Commands

- `uv sync` once (compiles railroad's C++ core).
- `uv run pytest` (fast, under a minute; run it after every change), `uv run pytest -m slow` (long checks).
- `uv run ruff check`, `uv run ruff format`, `uv run ty check`: keep all three clean. pytest runs ty too, and fails on
  an unannotated function in `src/`.

## Layout (`src/ctap/`)

| package | contents |
|---|---|
| `core/` | the model: tasks and system states, domain format, dynamics, arrivals, lateness cost (Defs 3–5) |
| `views/` | observation forms for planners: symbolic, scene graph, text |
| `planning/` | `estimators/` (ΔV_k), `heuristic/`, `objectives/` (myopic, End-AP, CTAP), `planners/` (search, LLM), `search.py` (focal-search adapter) |
| `sim/` | execution loop (Defs 8.1–8.2) and hindsight oracle |
| `domains/` | domain builders (`pancakes/`) and the worked-example scenarios (`examples/`) |
| `experiments/` | paired runs and reports; `cli.py` is the entry point |

Dependencies point downward: `core` ← `views`, `planning` ← `sim` ← `experiments`. `core` imports nothing else from
`ctap`; domains depend only on `core`.

## Rules

- **Simple and readable first.** Small modules, plain frozen dataclasses, `Protocol`s and name registries. No large
  closures; optimize only where profiling shows a need.
- **Three plug-in seams; keep them narrow:**
  - `planning/estimators/base.py` `Estimator` (ΔV_k): objectives receive an estimator and never import a specific one.
  - `planning/planners/base.py` `Planner.decide(observation) -> Decision`: search and LLM planners are peers.
  - `views/base.py` `View.render(state, context) -> observation`: symbolic, scene graph, text.
- No module-level mutable settings: every quantity is a field of a frozen config dataclass.
- Read a state's fluents with `fluents_of(s)` (converted once per state), never `s.fluents` in planning code.
- Experiments are paired (same world, same requests for every planner); report per-world differences with SE.
- Worked examples (`docs/worked_examples.md`) are hand-derived and signed off by the user before their test pins the
  numbers. Never change a pinned number to make a test pass: find out which side is wrong.
- The cost is task lateness in minutes, all tasks weighted equally.
