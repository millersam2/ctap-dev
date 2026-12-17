# Decision log

These are the design decisions behind CTAP. Each entry gives what was chosen, what was rejected and why, and where
it lives in [the framework](theoretical_framework.md). The framework is the authority: if an entry and the framework
disagree, the framework wins, and this log should be fixed. Entries are grouped by topic, oldest first within each
group. Dates are when the decision was taken.

## The problem

**One Poisson stream of requests.**
- *Chosen:* requests arrive as one Poisson stream with a known total rate λ₀(t). Each request's type is drawn from
  a mix P_k(t), and its specific goal from the type's distribution.
- *Rejected:* a separate stream per type.
- *Why:* it separates *how often* (λ₀) from *what kind* (P_k). The rates stay outside every ΔV, so changing the load
  needs no re-solving or retraining.
- *Where:* §3.2, §9 assumption 1.

**Cost is task lateness, all tasks weighted equally.**
- *Chosen:* each task costs max(0, C_j − d_j) minutes. A request is due when it is made, so its lateness is its whole
  wait, including service.
- *Rejected:* per-kind weights (iaap-dev weighted orders 2×).
- *Why:* one unit, no tuning, and every planner is scored the same way.
- *Where:* §3.3, Def 3.2.

**A tie-break: the time tasks spend open** (2026-12-12).
- *Chosen:* every objective adds ε = 10⁻³ per minute that each task is open.
- *Rejected:* lateness alone.
- *Why:* lateness leaves many plans at exactly the same cost (for example, any order of tasks that are not yet late).
  The tie-break prefers finishing sooner without changing which plans are cheapest.
- *Where:* Eq 8.0.

## The world model

**Domains in a fixed railroad format** (2026-12-11).
- *Chosen:* a domain provides exactly: deterministic actions that each restore `free` once; requests with levels
  (the i-th open request adds its level's fluents); routines; arrival rates; optional prepared items and recipes.
- *Rejected:* per-domain hooks for costs or stages, as iaap-dev had.
- *Why:* every quantity, including ΔV, the heuristic and the floor, is then computed from the action model alone.
- *Where:* Def 4.5.

**Waits end at events** (2026-12-12).
- *Chosen:* a wait in the search ends only when a pending effect fires or an open task's deadline passes.
- *Rejected:* waits to arbitrary times, such as E.
- *Why:* it keeps each wait within the gap between events, where first-order pricing is accurate. It also stops a
  long wait in a prepared state from recreating the end term's over-credit.
- *Where:* Def 4.3.

**A wait of length zero** (2026-12-16).
- *Chosen:* when an effect is due now but has not fired (the end of a piece), the search may let it fire with a wait
  of length zero.
- *Rejected:* nothing, before this; it fixed a failure.
- *Why:* without it, a V₀* solve from such a state found no plan (the kitchen's oven wait).
- *Where:* Def 4.3; railroad `ctap_search.hpp`.

## What a request costs (ΔV)

**A prepared item is priced as if absent** (2026-12-12).
- *Chosen:* ΔV_k is computed with the items that would serve the request removed. The item's value is credited
  once, by the end term.
- *Rejected:* pricing a request that an item serves at 0.
- *Why:* at 0, every minute with a glass set out looked cheaper than stopping, and plans were padded with pointless
  moves until E.
- *Where:* Def 6.2.

**A request during an action joins when the action ends** (2026-12-17).
- *Chosen:* a hypothetical request at u, while the robot is committed, is late from u. Its arrival effect (its level,
  or the item it uses) is applied at t_free, as in execution.
- *Rejected:* applying it at u.
- *Why:* applied at u, a request from p during `give-water-1` for p took level 2, and the action then removed level
  1. No plan could finish that state, and CTAP crashed in 3 of 4 one-person pancake worlds. It also made pricing
  disagree with execution.
- *Where:* Def 6.2, "During an action".

## The objectives

**Preparation is chosen outside the search** (2026-12-12).
- *Chosen:* the search plans only the open tasks and stops at the goal. Preparation for future requests is chosen by
  a greedy policy over fixed recipes, as in iaap-dev.
- *Rejected:* preparation inside the search, with a stop transition.
- *Why:* first-order pricing of used-up preparation is exploitable, and each patch exposed the next exploit:
  - stocks of glasses;
  - padding with glasses out;
  - pacing with a glass in hand, where one glass was priced as serving every request during the plan.
- *Where:* §8.7, §10.

**The end term prices one service, then returns** (2026-12-12).
- *Chosen:* requests after the plan are priced from the state one service later, after returning to where the plan
  ended.
- *Rejected:* pricing every later request at the frozen end state, as iaap-dev did.
- *Why:* used-up preparation (a glass at the seat) serves only the first request. At the frozen state it was
  credited to all of them.
- *Where:* Eqs 8.2a, 8.2b, 8.4.

**The goal, and the end term at it** (2026-12-12, following iaap-dev).
- *Chosen:* the goal is nothing open with the robot free. The end term is added there.
- *Rejected:* a stop transition that lets a plan continue past its tasks.
- *Why:* see "Preparation is chosen outside the search".
- *Where:* §8.2, Eq 8.6b.

## Search

**Focal search, defaulting to A\*** (2026-12-11).
- *Chosen:* the search keeps the nodes with f ≤ (1 + ε) min f and expands the best of them by a pluggable secondary
  ordering. With ε = 0 it is A\*.
- *Why:* a learned h_θ can later order expansions without breaking the cost bound.
- *Where:* §8.4.

**Time dominance prunes ties, except after a wait** (2026-12-15).
- *Chosen:* a copy reached by an action is pruned on a tie. A copy reached by a wait is pruned only by a strictly
  cheaper one.
- *Why:* under myopic and End-AP a round trip costs exactly what waiting costs. Keeping such copies made End-AP use
  20,000 expansions on one order, against 1,203 with ties pruned.
- *Where:* Eq 8.12.

**The heuristic includes the tie-break's bound** (2026-12-15).
- *Chosen:* h adds ε Σ(C̲_j − t), the least time each open task must stay open.
- *Why:* without it, when no lateness is unavoidable, h = 0, and the search becomes uniform-cost over the tie-break.
  That took 9,713 expansions for one order, against 12 with the bound.
- *Where:* §8.4.

**The heuristic assumes plans end before E** (2026-12-15).
- *Chosen:* the waiting term charges ½ λ₀ᵐⁱⁿ b² per action, with λ₀ᵐⁱⁿ taken over [t, E).
- *Rejected:* h = unavoidable lateness alone, which is always admissible but weaker.
- *Why:* it is admissible for every plan whose actions start before E. After E it may overestimate slightly.
- *Where:* §9 assumption 10. To revisit: compare h with and without the waiting term.

## Estimating ΔV

**The exact estimator first** (2026-12-11).
- *Chosen:* build the exact estimator first, then a domain-independent closed form, then a learned one.
- *Why:* exact is the reference that validates the others and labels their training data.
- *Where:* §8.5, Decision.

**One evaluation on busy pieces** (2026-12-15, revised 2026-12-16).
- *Chosen:* while the robot is busy, ΔV − rem is constant on a piece, so one solve is exact there. On waits, ΔV can
  bend between events, so it needs more than one evaluation.
- *Rejected:* one evaluation per piece everywhere.
- *Why:* that missed bends near deadlines (the figure in §8.5).
- *Where:* §8.5, "Evaluating along a step".

**Eisner–Severance with plan replay on waits** (2026-12-16).
- *Chosen:* solve at both ends of a wait, replay each optimal plan along the wait, take the lower envelope, and solve
  again at each switch point until no cheaper plan appears.
- *Rejected:*
  - an adaptive sampler only, which can miss a bump between samples;
  - one solve per wait.
- *Why:* each plan's replayed cost is convex in the arrival time, so the envelope is exact on the plans found. The
  remaining gap is a plan that is best only strictly between the checked points.
- *Where:* §8.5.

**The learned model sees the state at t_free** (2026-12-17).
- *Chosen:* r_θ in Eq 8.14 is given the state when the robot is next free, with the serving items removed. ctap adds
  rem exactly.
- *Why:* it follows from "A request during an action joins when the action ends": ΔV(ŝ_u) = rem + ΔV(ŝ at t_free)
  exactly.
- *Where:* §8.5(c).

## Execution

**Every planner is run by the same loop.**
- *Chosen:* one execution loop runs every planner:
  - plans are reused while nothing new arrives;
  - a search that runs out of budget falls back to its best partial plan, and this is recorded;
  - the clock is frozen while planning;
  - tasks still open at the cap H are charged R = V₀*.
- *Why:* the planners then differ only in their objectives. Charging R removes the bias of charging lateness only up
  to the cap, which iaap-dev did.
- *Where:* Defs 8.1–8.2, Eq 8.15.

**The oracle follows the loop's rules** (2026-12-17).
- *Chosen:* the oracle's releases join as in execution: at once if the robot is free, otherwise when its action
  ends. The oracle may use preparation-only operators, and its timed plan is run by the same loop.
- *Why:* the online planners face the same join rule, so the oracle remains a lower bound, provided its search
  finishes.
- *Where:* §5.1, Eq 5.1.

**The oracle runs only on the prototype domains** (2026-12-17).
- *Chosen:* the oracle runs on `kitchen`, `pancakes1` and `pancakes`. Other domains, such as `kitchen_batch`, compare
  the online planners only.
- *Rejected:* running it everywhere and dropping the worlds where its search fails.
- *Why:* it is one search over the whole episode with every request known. On `kitchen_batch` it ran out of budget
  in 1 to 3 of 60 worlds even at 4 to 6 requests per hour. A budget-limited oracle is neither optimal nor a lower
  bound, so it says nothing there.
- *Where:* §5.1; `DomainEntry.oracle` in `experiments/run.py`.

## Preparation

**No minimum gain** (2026-12-12).
- *Chosen:* prepare whenever the gain is positive. n_prep (default 10) is only a safety cap, and every time it is
  reached is reported.
- *Rejected:* gain and wait thresholds.
- *Why:* gains are deterministic expected lateness, with no noise to filter. Thresholds only make the robot less
  eager without removing bias.
- *Where:* §8.7.

**Preparation is shared by every planner** (2026-12-12, revised 2026-12-17).
- *Chosen:* every planner except myopic scores recipes the same way, with End-AP's end term. The oracle prepares
  within its own plan.
- *Why:* differences between planners then come from how they plan the open tasks, not from how they prepare.
- *Where:* §8.7, "Shared by default".

**With tasks open: one recipe, charged for its delay** (2026-12-17; replaces "before a wait" and "before the next
step").
- *Chosen:* before the plan's next step, at most one recipe that sets something out, if G − (the lateness its delay
  adds to the open tasks) > 0. The open tasks' lateness is measured by replaying the plan after the recipe.
- *Rejected:* CTAP pricing preparation itself, as iaap-dev's in-task preparation before a hold did.
- *Why:* Def 6.2 prices requests as if prepared items were absent, so CTAP's own objective cannot see what a glass is
  worth. The old "before a wait" case is the special case where the delay costs nothing.
- *Where:* Eq 8.17.

**A chosen recipe runs to its end** (2026-12-17).
- *Chosen:* the robot finishes a chosen recipe before the planner is asked again, unless something is released.
- *Why:* cut short at every epoch, a recipe left a filled glass in hand and was chosen again and again.
- *Where:* §8.7, "Running the chosen recipes".

## Deferred (decided to revisit)

**Preparation's end term with tasks open** (deferred 2026-12-17).
- *The issue:* G takes the end term right after the recipe, with the tasks still open. G for a glass rises from
  1.63 to 4.44 to 6.36 as the open order's due time tightens from 30 to 14 to 12.
- *Candidate fix:* take the end term after replaying the plan.
- *Where:* §10.

**Used-up preparation inside the search.** Open research.
- *Candidate approaches:*
  - declare what gets used up and credit each unit once;
  - value requests with End-AP values in Eq 6.1.
- *Where:* §10.
