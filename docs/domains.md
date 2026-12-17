# Evaluation domains

The planners are compared on four domains:

- **kitchen**: one location; small enough to derive by hand and to run exact CTAP.
- **kitchen_batch**: the same kitchen with three orders and an oven that bakes them together.
- **pancakes1**: one person in a three-room house; adds travel and preparation.
- **pancakes**: two people; the full breakfast scenario of the framework's §1.

All four share the domain format of the framework's §4 (Def 4.5). Their code is in `src/ctap/domains/`, and they are
named for the CLI in `src/ctap/experiments/run.py` (`DOMAINS`).

| | kitchen | kitchen_batch | pancakes1 | pancakes |
|---|---|---|---|---|
| places | one (everything at the counter) | one | counter, table, one seat | counter, table, two seats |
| routines (orders) | 1, due at 26 | 3: released at 0, 10, 20; due at 35, 45, 55 | 1, released at 0, due at 30 | 2: due at 30, and released at 10, due at 45 |
| request type | "help" | "help" | water for p1 | water for p1 or p2 (½ each) |
| default request rate | 3.6 / h | 6 / h | 1.8 / h | 3.6 / h (1.8 per person) |
| preparation | none | none | a glass at the seat; wait at a place | a glass at either seat; wait at a place |
| the planners' key choice | griddle or oven | griddle or oven, for each order; when to preheat | griddle or oven, where to wait, when to prepare | the same, for two orders and two people |
| exact CTAP per episode | ~0.2 s | 90–160 s | 13–32 s | impractical (~215 s per decision) |
| oracle run | yes | no (too much computation) | yes | yes |

Common to all four:

- **Time** is in minutes.
- **Requests arrive** from a Poisson stream during the first $E = 90$ minutes (`end_min`). The episode ends once
  nothing is open after $E$, or at the safety cap $H = E + 120$ (Def 8.2).
- **Lateness** is counted from each task's due time. A request is due when it is made, so it is late for every
  minute it waits.
- **Busy actions.** Every action needs the robot `free` and keeps it busy for the action's busy time. Appliances
  (the oven) run on their own after the robot starts them.

The defaults are the fields of each domain's frozen config. Any of them can be changed from the CLI, e.g.
`--set rate_per_h=6` (kitchen) or `--set rate_scale=2` (pancakes).

---

## kitchen: the one-location kitchen

`src/ctap/domains/examples/kitchen.py`, `KitchenConfig`. Worked examples E4 and E6 use it.

One order must be cooked and served while "help" requests arrive. Everything happens in one place, so there is no
travel and nothing to prepare. A request's cost depends only on how long the robot stays busy, and on the order it
might delay. This makes the domain small enough to derive by hand and to run exact CTAP on every decision.

![The one-location kitchen](figures/kitchen_world.svg)

*Figure 1. The one-location kitchen as a block world. The stove, the oven and the counter are all within the robot's
reach, so there are no moves. Orders and help requests come to the robot there: one order in `kitchen`, three in the
multi-order variant (`kitchen_batch`).*

**Actions** (each keeps the robot busy for the time shown):

| action | busy (min) | needs | does |
|---|---|---|---|
| `mix` | 2 | raw batter | batter ready |
| `griddle` | 8 | batter | cooked; **the robot is committed throughout** |
| `start-oven` | 0.25 | oven off | the oven is hot 10 min later (preheat; the robot is free) |
| `load-oven` | 0.5 | batter, hot oven | cooked 15 min later (bake; the robot is free) |
| `serve` | 1.5 | cooked | served (plating, carrying and serving in one step) |
| `help-i` | 1.75 | request level i open | serves the highest open request |

![The two routes for one order](figures/cooking_routes.svg)

*Figure 2. One order by the griddle and by the oven, with the kitchen's default times. The griddle route serves at
11.5 but keeps the robot busy for 8 straight minutes, so a request then waits up to 8 minutes. The oven route serves
at 27.25, 1.25 minutes after the due time, but leaves the robot free for almost 25 of those minutes.*

**What the planners decide.** Figure 2 shows the choice that separates the planners:
- **Myopic and End-AP** see only the order, so they always take the griddle.
- **CTAP** prices requests arriving during the plan. It takes the oven once requests are frequent enough that the
  wait they would face during the griddle costs more than the oven's 1.25 minutes of lateness. With the default
  times that happens above **2.34 requests per hour**, or 2.50 for CTAP-1 (worked example E4).

**Requests.** "Help" has levels. The i-th request open at once adds `calling-i`, and `help-i` serves the highest open
level. At most `max_open = 2` can be open; a third merges into an open one and is counted as an overflow (Def 4.5
item 4).

**Defaults.** `rate_per_h = 3.6`, `due = 26`, `end_min = 90`, `max_open = 2`. The action times above are fields too.

---

## kitchen_batch: several orders, one oven

The one-location kitchen of Figure 1 with three orders, released at 0, 10 and 20 and due at 35, 45 and 55
(`orders`), and help requests as in the kitchen. It is the closest of the four to iaap-dev's setting, where several
orders share an oven. Code: `src/ctap/domains/examples/kitchen_batch.py`.

The actions are the kitchen's, with the same busy times, taking the order `o` as a parameter where they touch one:

| action | busy (min) | needs | does |
|---|---|---|---|
| `mix o` | 2 | o raw (true once o is released) | batter for o |
| `griddle o` | 8 | batter for o | o cooked; **the robot is committed throughout** |
| `start-oven` | 0.25 | oven off | hot 10 min later; it stays hot |
| `load-oven o` | 0.5 | batter for o, hot oven | o cooked 15 min later (bake; the robot is free) |
| `serve o` | 1.5 | o cooked | o served |
| `help-i` | 1.75 | request level i open | serves the highest open request |

**What changes.** The oven has no capacity limit, and once hot it stays hot, so one preheat serves every order: the
oven's 10 minutes are paid once and its route leaves the robot free for most of the episode. The griddle still costs
8 committed minutes per order. With three orders the choice is made three times, and the robot's free time is worth
more as the requests pile up.

**Defaults.** `rate_per_h = 6`, `end_min = 90`, `max_open = 3`; the times are config fields.

---

## pancakes and pancakes1: the pancake breakfast

`src/ctap/domains/pancakes/`, `PancakesConfig`. This is the scenario of the framework's §1.

The robot makes each person's pancake order (a routine with a release and due time), while each person asks for
water at random from their seat. `pancakes1` is the same domain with one person and one order
(`n_people = 1`, `orders = ((0, 30),)`). It keeps travel and preparation but is small enough for exact CTAP.

![The pancake floor plan](figures/pancakes_floor_plan.svg)

*Figure 3. The pancake house as a block world (the default config, two people). The robot cooks and fills glasses at
the counter, serves pancakes at the table, and hands water over at each person's seat. Arrows give the travel times
between those places; the robot starts at the counter with empty hands. pancakes1 has only p1 and their seat.*

**Actions:**

| action | where | busy (min) | needs | does |
|---|---|---|---|---|
| `move` | between places | 0.25–1 (Figure 3) | | changes the robot's place |
| `mix` | counter | 2 | empty hands, raw | batter |
| `griddle` | counter | 8 | empty hands, batter | cooked; **the robot is committed throughout** |
| `start-oven` | counter | 0.25 | empty hands, oven off | hot 10 min later |
| `load-oven` | counter | 0.5 | empty hands, batter, hot oven, oven not in use | cooked 15 min later; one order at a time |
| `plate` | counter | 0.5 | empty hands, cooked | holding the plate |
| `serve` | table | 0.5 | holding the plate | served; hands empty |
| `fill-water` | counter | 0.5 | empty hands, someone has asked | holding water |
| `give-water-i` | the person's seat | 0.25 | holding water, request level i open | serves the person's highest open request |
| `pour-out` | counter | 0.25 | holding water | hands empty |

The robot holds one thing at a time: every cooking step and filling a glass need empty hands. Plating, carrying and
serving take 1.5 minutes in all, as `serve` does in the kitchen, so Figure 2's timing holds here too, plus travel.

**Water requests.** Each request wants its own glass. The i-th request open from person p adds `thirsty-i p`, and
`give-water-i` at p's seat serves the highest open level. Up to 3 can be open per person (`max_open_per_person`).
The search only fills water once someone has asked.

**Preparation** (framework §8.7). Preparation is not part of the search. A shared policy chooses from fixed recipes,
for every planner except myopic and the oracle:
- **glass at seat-p:** go to the counter, fill a glass (`fill-glass`), carry it to p's seat, set it down
  (`set-glass`), and go back. p's next request is then served the moment it is made.
- **wait at a place:** move there. This is only considered when nothing is open.

`fill-glass` and `set-glass` are preparation-only: recipes use them, the search never does. A recipe is chosen
greedily by its expected gain (Eq 8.16). While tasks are open, it must also pay for the lateness its delay adds to
them (Eq 8.17).

![How long one water request takes](figures/water_service.svg)

*Figure 4. Time to serve one water request with nothing else open, by the state it arrives in. ΔV, the request's
cost to the plan, has these parts:*
- *the rest of the robot's current action (rem, grey);*
- *the trip to the counter, the fill, the trip to the seat and the hand-over (blue);*
- *the knock-on delay to any open orders (none here).*

*A glass already at the seat makes the request free, which is what preparation buys. A request made 5 minutes into
the griddle waits the remaining 3 minutes first.*

**What the planners decide.**
- **Cooking:** griddle or oven, as in the kitchen. The griddle's 8 committed minutes are what make requests during
  it expensive.
- **Movement:** where to end up. The end term values ending near the seats.
- **Preparation:** when to set glasses out. While an order is open this competes with it (Eq 8.17).
- **pancakes** also adds the order of two orders, and which person to serve first when both are waiting.

**Defaults:**
- people: `n_people = 2`, `orders = ((0, 30), (10, 45))`;
- requests: `rate_water_per_h = 1.8` per person, scaled by `rate_scale = 1`;
- `end_min = 90`, `max_open_per_person = 3`;
- action and travel times as above (all config fields).

---

## The planners being compared

Every planner runs on the same worlds (the same request times and goals, seeded by world index) through the same
execution loop (§8.6). The report gives per-world differences in total lateness against End-AP, as mean ± SE.

| planner | plans with | prepares |
|---|---|---|
| `myopic` | the open tasks only | no |
| `end_ap` | the open tasks, plus the expected cost of requests after the plan (end term) | yes (shared policy) |
| `ctap1` | End-AP, plus each request that may arrive during the plan, priced by ΔV | yes |
| `ctap` | CTAP-1, plus the extra wait when one request queues behind another ($W_a$) | yes |
| `oracle` | full knowledge of the episode's requests (one search) | in its own plan |

The oracle is a perfect-information lower bound when its search finishes. It shows how much any online planner could
still gain.

```bash
uv run ctap run kitchen   --worlds 0:200 --jobs 12 --set rate_per_h=4 --out results/kitchen.jsonl
uv run ctap run pancakes1 --worlds 0:200 --jobs 12 --set rate_scale=2 --out results/p1.jsonl
uv run ctap report results/kitchen.jsonl results/p1.jsonl
```

The oracle is run only on the prototype domains (kitchen, pancakes1, pancakes). On kitchen_batch its one search over
the whole episode needed too much computation: even at 4–6 requests per hour it ran out of its budget in 1–3 of 60
worlds, and an oracle stopped short of optimal is not a lower bound (framework §5.1). There the online planners are
compared with each other only. If an oracle search ever fails on a prototype domain, the report drops the oracle
from that setting and says why.

## Results (2026-12-17)

Total lateness per episode in minutes; "saved" is the paired difference against End-AP, mean ± SE over worlds (a
positive number means fewer minutes late than End-AP). No run hit its search budget or the overtime cap.

**kitchen** (200 worlds per load):

| requests / h | End-AP | CTAP saved | % of End-AP | oracle saved | CTAP's share of the oracle's saving |
|---|---|---|---|---|---|
| 1 | 3.45 | 0.00 | 0% | +0.70 ± 0.13 | 0% |
| 2 | 6.63 | 0.00 | 0% | +1.33 ± 0.18 | 0% |
| 3 | 9.91 | +0.15 ± 0.21 | 2% | +1.68 ± 0.20 | 9% |
| 4 | 13.67 | +0.75 ± 0.24 | 5% | +2.39 ± 0.24 | 31% |
| 6 | 20.68 | +1.88 ± 0.30 | 9% | +3.64 ± 0.29 | 52% |
| 9 | 32.84 | +3.76 ± 0.38 | 11% | +5.95 ± 0.37 | 63% |
| 12 | 47.21 | +5.89 ± 0.47 | 12% | +8.81 ± 0.44 | 67% |
| 18 | 78.00 | +8.75 ± 0.56 | 11% | +13.85 ± 0.61 | 63% |

CTAP matches End-AP below the 2.34 per hour threshold of E4 and gains from there, about two-thirds of what the oracle
gains from 9 per hour. CTAP-1 gives the same numbers to within 0.06. Myopic equals End-AP here (no preparation).

**kitchen_batch** (60 worlds per load; no oracle):

| requests / h | End-AP | CTAP | CTAP saved | % of End-AP |
|---|---|---|---|---|
| 2 | 9.94 | 5.78 | +4.16 ± 0.54 | 42% |
| 4 | 19.90 | 12.64 | +7.26 ± 0.91 | 36% |
| 6 | 30.38 | 19.06 | +11.32 ± 1.32 | 37% |
| 9 | 48.25 | 29.30 | +18.95 ± 1.48 | 39% |
| 12 | 69.54 | 41.31 | +28.22 ± 1.75 | 41% |

CTAP saves 36–42% of End-AP's lateness at every load, 8–16 SE, in the range iaap-dev reported (32–46% above
3 per hour). Myopic equals End-AP. Exact CTAP takes 90–160 s per episode here, against 1–2 s for End-AP.

**pancakes1** (200 worlds per load; `rate_scale` 1, 2, 4 is 1.8, 3.6, 7.2 requests per hour):

| requests / h | End-AP | myopic | CTAP saved | oracle saved |
|---|---|---|---|---|
| 1.8 | 0.25 | 7.79 | +0.02 ± 0.07 | +0.22 ± 0.06 |
| 3.6 | 1.50 | 17.00 | +0.01 ± 0.13 | +1.31 ± 0.19 |
| 7.2 | 9.40 | 38.17 | +1.77 ± 0.53 | +7.75 ± 0.69 |

The shared preparation does most of the work: myopic, which doesn't prepare, is 7–29 minutes worse than End-AP.
CTAP gains over End-AP only at the highest load.

**Why the single-order gains are smaller than kitchen_batch's.** With one order, CTAP can avoid at most one 8-minute
griddle per episode, while every help request costs at least its 1.75 minutes of service, which no planner can avoid
(at 18 per hour that floor is about 47 of End-AP's 78 minutes). In the kitchen the oven also costs 1.25 minutes of
lateness on the order. kitchen_batch removes the first and third limits: one preheat serves three orders.

## Regenerating the figures

The figures are drawn from the configs' default values, so they follow any change to the times:

```bash
uv run --with matplotlib python docs/figures/make_figures.py
```
