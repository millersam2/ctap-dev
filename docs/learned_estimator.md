# Plugging in a learned ΔV

This guide is for whoever trains the learned estimator of the framework's §8.5(c). ctap supplies everything around
the network: datasets, the estimator, offline evaluation and closed-loop runs. You write a model with one method.

## What the model computes

CTAP needs $\Delta V_k(\hat s)$, the extra lateness one more request of type $k$ would cause if it arrived in state
$\hat s$ (Eq 6.1). The learned estimator is Eq 8.14:

$$
\Delta V_\theta(\hat s, \tau_j) = \text{rem}(\hat s) + \text{floor}_j + \text{softplus}\big(r_\theta(\hat s \text{ at } t_{\text{free}}, \tau_j)\big)
$$

- **rem** is the rest of the robot's current action. A request made during an action waits for it to end
  (Def 6.2, "During an action"), so rem is exact and ctap adds it.
- **floor_j** is the shortest possible service time of the specific request j, which ctap computes from the action model.
- **softplus(r_θ)** is your part: the extra service time plus the knock-on delay to the open tasks. It is never
  negative, so the estimate never drops below the lower bound (Eq 8.13).

ctap averages over a type's specific requests (water for p1, water for p2) by their probabilities. The request rates
are not inputs: retraining is not needed when the rates change.

## The model interface

```python
class MyModel:
    uses_graph = False            # True: inputs carry `scene_graph`

    def predict(self, inputs: Sequence[EstimatorInput]) -> Sequence[float]:
        """Raw r_theta, one per input (ctap applies the softplus)."""

def load(weights: str | None) -> MyModel:   # the factory ctap calls
    ...
```

ctap loads the model by import path, so it never imports your ML library:

```bash
uv run ctap run kitchen --worlds 0:200 \
  --planners "ctap,ctap(estimator=learned(model=my_pkg.models:load,weights=runs/best.pt))"
```

Your package only needs to be importable in ctap's environment, for example with `uv pip install -e ../my_pkg`.
`EstimatorInput`, `from_json`, `to_json` and `softplus` are in `ctap.planning.estimators.learned`.

## The input (`EstimatorInput`)

Each input is the state at $t_{\text{free}}$: the robot is free, and the prepared items that would serve the request
have been removed. Def 6.2 prices a request as if those items were absent; their value is credited elsewhere.

| field | meaning |
|---|---|
| `domain`, `kind`, `specific` | the domain, the request type, and the specific request ("water for p1") |
| `goal` | the hypothetical request's goal fluents |
| `fluents` | the true fluents, sorted (without the `not-` bookkeeping) |
| `pending` | effects still to fire: `due_in` minutes from now, with `adds` and `removes` (timers such as the oven) |
| `open_tasks` | each open task's `goal`, `kind` ("routine" or a request type), `due_in` (negative if already late) and `released_ago` |
| `scene_graph` | the same state as a graph (rooms, places, objects, relations), present when requested |

All times are relative to the clock. `vocab_<domain>.json`, written next to each dataset, lists every fluent,
predicate, object, action, request type and task kind of the domain, for fixed-size encodings.

## Datasets

```bash
# states exact CTAP asks about (on-policy; kitchen and one-person pancakes)
uv run ctap dataset kitchen   --worlds 0:400   --out data/kitchen_train.jsonl --jobs 12
uv run ctap dataset kitchen   --worlds 400:500 --out data/kitchen_test.jsonl  --jobs 12
uv run ctap dataset pancakes1 --worlds 0:200   --out data/p1_train.jsonl      --jobs 12

# states along executed episodes, from any planner (full pancakes, where exact CTAP is too slow)
uv run ctap dataset pancakes --worlds 0:500 --config source=trajectory --config planner=end_ap \
  --config per_minute=2 --out data/full_train.jsonl --jobs 12
```

`--config` sets the fields of `DatasetConfig`: `planner`, `source` (`queries` or `trajectory`), `per_minute`,
`max_per_world` and `graph`. `--set` overrides the domain, for example `--set rate_scale=2`. Rows are written with
the world seed, so **split train and test by world** (as above), never by row.

Each row has the following parts:

- `input`: an `EstimatorInput` as JSON.
- `label`:
  - `status`: `"optimal"`, or `"failed"` with an `error`.
  - `rem` and `floor`.
  - `v_base`: $V_0^*$ of the input state.
  - `v_plus`: the same with the request added.
  - `dV` = `rem` + `v_plus` − `v_base`.
  - `residual` = `v_plus` − `v_base` − `floor`.
  - `expanded`: the search effort.
- `meta`: domain, settings, world, planner, source, the clock `t`, and whether the robot was `busy`.

**Train on `residual`, the target of softplus(r_θ).** Use only `optimal` rows. Failed solves are kept so they can be
counted, never used as labels. `v_base` is also the label for a learned heuristic $h_\theta$ (§8.4).

Rows are deduplicated within a world by their input. rem is not an input, so of a busy and a free state that reach
the same state at $t_{\text{free}}$, only the first is kept.

## Evaluation

**Offline,** on a held-out split:

```bash
uv run ctap estimator-eval data/kitchen_test.jsonl --model my_pkg.models:load --weights runs/best.pt
```

This reports the MAE, RMSE, bias and max error of ΔV in minutes, by request type and by state: `busy` (the request
came during an action), `open` (tasks open) and `empty` (nothing open, the End-AP case). It also gives the time per
query. Two reference models need no ML library:

- `ctap.planning.estimators.learned:constant`, with `weights` set to a raw value, is a baseline.
- `ctap.planning.estimators.learned:table`, with `weights` set to dataset files separated by `;`, looks up the exact
  labels. It scores 0 on its own files and checks the plumbing.

**In closed loop,** paired runs compare planners on the same requests. Each spec gets its own row, and the report
gives savings against `--baseline`:

```bash
uv run ctap run pancakes1 --worlds 500:700 --jobs 12 \
  --planners "end_ap,ctap,ctap(estimator=learned(model=my_pkg.models:load,weights=runs/best.pt))" \
  --out results/learned.jsonl
uv run ctap report results/learned.jsonl
```

## Pitfalls

- **Speed.** CTAP calls the estimator many times per decision. On waits, ctap samples ΔV along the wait adaptively
  (§8.5), one input at a time, so a model that is slow per call slows planning. ctap caches predictions by input.
- **Bumps.** The adaptive sampler is exact for convex or concave ΔV along a wait, but it can miss a bump between its
  samples (§8.5). The exact estimator avoids this by replaying plans.
- **Labels are exact only if the solves are optimal.** A negative `residual` on an `optimal` row would mean a
  modelling error. `estimator-eval` counts them; please report any.
- **The clamp is a safety net.** With Eq 8.14 it never binds. If you change the parameterization, keep the
  estimate ≥ rem + floor, or the heuristic's admissibility and the search's dominance pruning no longer hold.
