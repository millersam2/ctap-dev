# Theoretical framework: continuous-time anticipatory planning (draft)

---

## <a id="sec-1"></a>1. The problem in one paragraph

A long-lived robot works in a home that stays put between tasks. It has two kinds of work. **Routines** (chores) have
flexible deadlines. **Requests** ("bring me water") are due the moment someone makes them. Requests arrive at random
while the robot is in the middle of other work. The robot does not know when the next request will come, but it knows
how often each kind tends to come at each time of day. The goal is to finish everything while keeping **total
lateness** as small as possible.

When a request arrives, the robot simply replans, and ordinary replanning handles that. The real question is **which
plan to pick before any request arrives**, knowing that some will.

**Motivating scenario (pancakes).** At a weekend breakfast the robot cooks a pancake order (a routine) for each member
of the household and also serves their water requests. Each order can be cooked on the **griddle**, which is faster
but ties the robot to the stove, or in the **oven**, which is slower but leaves the robot free.

**Behaviors we want to emerge** (none of them written as a rule):

1. Under medium and high request loads, prefer plans that leave the robot and the environment free to serve requests
   (bake rather than griddle when the deadline allows).
2. With several chores, do the one with the earliest deadline first, which leaves a buffer for requests.

**Key insight.** A planner gets both behaviors if it uses the request arrival rates to **price the intermediate states
of a plan** as part of its objective, not only the state where the plan ends.

---

## <a id="sec-2"></a>2. Notation

We use **plan** and **policy** interchangeably and write both as $\pi$.

| symbol | meaning |
|---|---|
| $t \ge 0$ | clock time (minutes) |
| $E$ | end of the arrival window: tasks are released only in $[0, E)$ |
| $T_{\text{end}}$ | end of the episode: the first time $t \ge E$ when nothing is open |
| $s = (t, F, Q)$ | world state: clock, fluents true now, effects already scheduled at absolute times ([Def 4.1](#def-4-1)) |
| $\hat s = (s, O)$ | system state: world state plus the open tasks $O$ ([Def 4.4](#def-4-4)) |
| $\tau_j = (g_j, r_j, d_j)$ | task $j$: goal, release time, due time ([Def 3.1](#def-3-1)) |
| $C_j$ | time task $j$ is first satisfied after release |
| $L_j$, $L_j(t)$ | lateness of task $j$, $\max(0, C_j - d_j)$ ([Def 3.2](#def-3-2)); the part of it accrued after $t$ ([Def 6.1](#def-6-1)) |
| $a$, $b_a$, $d_a(e)$ | an action, its busy time (how long it commits the robot), and the delay of its effect $e$ |
| $\omega_u$ | the idle wait until time $u$, ending early if a request arrives; $\omega$ when $u$ does not matter ([Def 4.3](#def-4-3)) |
| $\mathcal{A}(s)$ | the actions applicable in $s$ (preconditions hold, including $\text{free} \in F$), plus the waits $\omega_u$, $u > t$ |
| $\text{free}$ | fluent: the robot is not committed to an action; removed when an action starts and restored by the effect $(t + b_a, \text{free})$ ([Def 4.2](#def-4-2)) |
| $k \in \mathcal{K}$ | request (task) types |
| $\lambda_0(t)$ | total request rate: one Poisson stream of all requests ([Def 3.3](#def-3-3)) |
| $P_k(t)$ | type mix: the probability that a request arriving at $t$ is of type $k$ ([Def 3.3](#def-3-3)) |
| $\lambda_k(t) = \lambda_0(t) P_k(t)$ | the rate of type $k$ alone (derived, [Eq 3.3](#eq-3-3)) |
| $\Lambda_0(a, b)$ | expected number of requests in $[a, b]$: $\int_a^b \lambda_0$ ([Eq 3.2](#eq-3-2)) |
| $N$ | the full set of tasks in an episode (routines and requests, with their release times) |
| $\mathcal{N}$ | the sequence of requests that arrive during one step (while one action runs) |
| $\ell(O, u)$ | number of open tasks past their deadline at time $u$ ([Eq 3.4](#eq-3-4)) |
| $\pi$ | a plan or policy (used interchangeably); as a plan, $\pi = (a_1, \dots, a_n)$ |
| $V^\pi(\hat s)$, $J(\pi)$ | expected lateness of $\pi$ from $\hat s$; its value at the start ([Def 5.2](#def-5-2)) |
| $V_0^*(\hat s)$, $V_0^\pi(\hat s)$ | remaining lateness from system state $\hat s = (s, O)$ if **no further** task arrives: under the best plan, and under plan $\pi$ ([Def 6.1](#def-6-1)) |
| $A_k(s)$, $s \oplus A_k(s)$ | a request's arrival effect in $s$: its level's fluents added, or a prepared item removed; the world state after it ([Def 4.5](#def-4-5)) |
| $\hat s + \tau_k$ | $\hat s$ with one more type-$k$ request open: $(s \oplus A_k(s),\ O \cup \{\tau_k\})$ ([Def 6.2](#def-6-2)) |
| $\Delta V_k(\hat s)$, $\overline{\Delta V}(\hat s)$ | marginal cost of one type-$k$ request; its average over types ([§6](#sec-6)) |
| $T_\pi$ | the end time of plan $\pi$ |
| $s_g$, $\hat s_g$ | the world state and system state where the plan ends (at $T_\pi$) |
| $s_g^u$ | the end state $s_g = (T_\pi, F_g, Q_g)$ moved to clock $u$, pending effects keeping their remaining times: $(u, F_g, Q_g + (u - T_\pi))$ ([Eq 8.2](#eq-8-2)) |
| $s_g^{(1),k}$ | the world state after serving one type-$k$ request from $s_g$ and returning to the robot's location in $s_g$; later requests after the plan are priced there ([Eq 8.2a](#eq-8-2a)) |
| $H$, $R(\hat s)$ | the simulator's safety cap on the clock; the cost to finish charged to tasks open then ([Def 8.2](#def-8-2)) |
| $\text{floor}_k$ | best-case service time of a type-$k$ request, $\min_{s''} V_0^*((s'', \varnothing) + \tau_k)$ ([Eq 8.9](#eq-8-9)) |

---

## <a id="sec-3"></a>3. Tasks, arrivals and cost

### <a id="sec-3-1"></a>3.1 Tasks

**In words.** Chores and requests are the same kind of object, a task. The only difference is how much slack they
have.

<a id="def-3-1"></a>**Def 3.1 (Task).** A task is $\tau_j = (g_j, r_j, d_j)$: a symbolic goal $g_j$, a release time
$r_j$ (when the robot learns of it), and a due time $d_j \ge r_j$.

- **Routines** have $d_j > r_j$. Both times come from the setting.
- **Requests** have $d_j = r_j$. A type-$k$ request made at time $t$ is $(g_k, t, t)$.

<a id="def-3-2"></a>**Def 3.2 (Lateness).** Task $j$ is completed at $C_j$, the first time its goal holds after
release. Its lateness (tardiness) is <a id="eq-3-1"></a>

$$
L_j = \max(0,\, C_j - d_j). \tag{3.1}
$$

For a request this is how long the person waits. Unlike in classical scheduling, how long a task takes is not fixed:
it depends on the state of the environment and on the actions chosen. An action's physical duration is a different
thing from a task's lateness. When $C_j$ depends on a plan $\pi$, we write $C_j^\pi$ and $L_j^\pi$.

### <a id="sec-3-2"></a>3.2 Request arrivals

**In words.** The robot does not know *when* requests come, only *how often* they come and *what kind* they tend to
be, and both can change over the day ("coffee is popular in the morning"). We describe this as a **single stream** of
requests: requests arrive at random at a total rate, and each one, when it arrives, turns out to be of some type.

<a id="def-3-3"></a>**Def 3.3 (Arrival model: one Poisson stream).** Requests arrive as a single nonhomogeneous
Poisson process with total rate $\lambda_0(t)$ (requests per minute), which is zero outside $[0, E)$. Each arrival at
time $t$ independently draws its type $k \in \mathcal{K}$ with probability $P_k(t)$, where $\sum_k P_k(t) = 1$. Write
$N \sim \text{PPP}(\lambda_0, P)$ for the requests of an episode. Then:

- the number of requests in $[a, b]$ is Poisson with mean <a id="eq-3-2"></a>
  $$
  \Lambda_0(a, b) = \int_a^b \lambda_0(u)\, du; \tag{3.2}
  $$
- counts in separate intervals are independent, and the types of different requests are independent of each other
  and of the arrival times.

Two quantities, two questions: $\lambda_0$ is **how often** requests come, $P_k$ is **what kind** they are.

**The per-type view (derived).** Splitting a Poisson stream by independent type draws gives independent Poisson
streams, one per type (the thinning property), with rates <a id="eq-3-3"></a>

$$
\lambda_k(t) = \lambda_0(t)\, P_k(t), \qquad \Lambda_k(a, b) = \int_a^b \lambda_k(u)\, du. \tag{3.3}
$$

The single stream and the per-type streams describe exactly the same arrivals. This framework works in the single
stream because it lets the rate factor out of the objective ([§6.3](#sec-6-3)), and because the rate and the mix can
then be estimated, or misspecified, separately. The per-type form appears only where it makes a step clearer.

*Pancakes:* two people, each asking for water about 1.8 times an hour from wherever they are, so
$\lambda_0 = 3.6$ requests per hour and every request is a water request.

**Why Poisson.** This framework adopts the Poisson assumption (A-PPP, [§9](#sec-9)) because the first-order
argument in [§7](#sec-7) needs it: counts in separate intervals are independent, and the chance of no arrival during an action
is $e^{-\Lambda_0}$. The pairwise waiting term $W_a$ in [§8.3](#sec-8-3) ($\Lambda_0^2/2$ expected pairs) relies on it as
well. Expected *sums* over arrivals, such as the waits within an action ([Eq 5.7](#eq-5-7)), do not: they need only
the rate.

### <a id="sec-3-3"></a>3.3 Cost

**In words.** Every minute a task is past due costs one unit. A minute of a chore's lateness costs the same as a
minute of a person's wait. Robot effort is not part of the cost.

<a id="def-3-4"></a>**Def 3.4 (Episode cost).** The cost of an episode is the total lateness, which can be written as
a sum over tasks or as an integral over time: <a id="eq-3-4"></a>

$$
\text{cost} = \sum_j L_j = \int_0^{T_{\text{end}}} \ell(O_u, u)\, du,
\qquad \ell(O, u) = \sum_{\tau_j \in O} \mathbb{1}[u > d_j], \tag{3.4}
$$

where $O_u$ is the set of tasks open at time $u$ and $\ell$ counts those already past their deadline. The integral
form is what makes the step cost of [§5](#sec-5) possible: lateness builds up minute by minute, so it can be split
between the actions running at the time.

---

## <a id="sec-4"></a>4. World model

**In words.** The robot is a symbolic temporal planner. The state records what is true now and what is already set to
happen later (the oven will be hot at 8:10). Actions cannot be interrupted once started; tasks can be interrupted
between actions. Waiting and preparing ahead of time are both allowed. The environment persists, so what the robot
does for one task can make another task cheaper or more expensive.

<a id="def-4-1"></a>**Def 4.1 (World state).** $s = (t, F, Q)$, where

- $t$ is the clock, which is **part of the state**;
- $F$ is the set of fluents true now (robot at the counter, oven on, cup 2 clean);
- $Q$ is the set of effects already scheduled, each at an absolute time ("oven hot at 8:10").

<a id="def-4-2"></a>**Def 4.2 (Action and transition).** An action $a$ has preconditions, a busy time $b_a$ (how long
it commits the robot), and effects $e \in \text{eff}(a)$, each due after a delay $d_a(e)$. It can start only when the
robot is free: $\text{free} \in F$ is a precondition of every action, following railroad's convention. Executing $a$
in $s = (t, F, Q)$ removes $\text{free}$ and queues its effects, together with the effect that restores
$\text{free}$: <a id="eq-4-1"></a>

$$
F^+ = F \setminus \{\text{free}\}, \qquad
Q^+ = Q \cup \{(t + d_a(e),\, e) : e \in \text{eff}(a)\} \cup \{(t + b_a,\, \text{free})\}. \tag{4.1}
$$

The clock then jumps to the moment the robot is free, and every effect due by then fires, including
$\text{free}$: <a id="eq-4-2"></a>

$$
s' = \text{step}(s, a) = \text{adv}\big((t, F^+, Q^+),\; t + b_a\big). \tag{4.2}
$$

Recording the commitment as a fluent and a pending effect keeps the world state a triple $(t, F, Q)$ while making the
rest of the commitment part of the state: at any time $u$ during $a$, it is the time until $\text{free}$ is restored.

**Resources.** Resources are modeled the same way as the robot's commitment, with fluents and pending effects; the
world model needs nothing more.

- **Held for a time** (an appliance): an action that uses resource $x$ requires $\text{avail}\ x$, removes it when it
  starts, and queues the effect that restores it when the use ends, which may be after the robot is free (the oven
  stays occupied while it bakes). The robot's $\text{free}$ above is the same pattern; it keeps railroad's name, which
  railroad reserves for robots, so other resources use $\text{avail}$.
- **Capacity above 1** (an oven with two racks): one object per unit, each with its own $\text{avail}$ fluent.
- **Consumables** (clean cups): one object per item, such as $\text{clean}\ \text{cup}_1$, deleted when used and
  added back by the action that restores it (washing).
- **Regions** (a wet floor): a fluent that blocks the actions which need the region, removed by a pending effect when
  the region is usable again.

A resource conflict is then an unsatisfied precondition, and ignoring delete effects ignores it.

Here $\text{adv}(s, u)$ moves the clock to $u$ and fires every effect in $Q$ due by $u$, in time order, adding and
deleting fluents in $F$. Effects can fire after the robot is free, which is what lets an appliance run on its own: the
oven bakes while the robot does something else.

<a id="def-4-3"></a>**Def 4.3 (Idle wait).** Every other action runs to completion: the robot is committed until
$t + b_a$, so a request that arrives in the meantime has to wait. The wait $\omega_u$ instead keeps the robot **free**
($\text{free}$ stays in $F$) until a chosen time $u > t$. Scheduled effects fire during it as usual. In the
deterministic planning model nothing arrives, so the wait runs to $u$: <a id="eq-4-3"></a>

$$
\text{step}(s, \omega_u) = \text{adv}(s, u). \tag{4.3}
$$

In execution the wait ends early, at time $u' < u$, if a request arrives or a routine is released; the robot is then
in $\text{adv}(s, u')$ and decides again. A wait of chosen length lets the planner prepare ahead of time and is what
time dominance ([Eq 8.12](#eq-8-12)) needs.

**Waits end at events** (decided 2026-12-12). In the search, a wait can end only at a time when something changes:
when a pending effect fires (the oven is hot) or an open task's deadline passes. It never ends at an arbitrary time
such as $E$; once nothing is open, the plan ends and the end term ([Eq 8.4](#eq-8-4)) prices the rest. Two
reasons. Each wait then spans at most the gap between events, such as a 15-minute bake with about one expected
request, which keeps the in-plan pricing in the rare-arrival range where first order is accurate ([§7](#sec-7)). And
a long wait in a prepared state (holding a glass at the seat) cannot recreate the over-credit that
[Eq 8.2a](#eq-8-2a) removes from the end term. Routine releases are not wait times: the planner does not know them in
advance ([§9](#sec-9), assumption 6).

**A wait of length zero** (decided 2026-12-16). At the end of a piece, an effect can be due now without having fired
yet (the left limit of [Eq 4.4](#eq-4-4)): the state at the end of an oven wait, say, just before the oven is hot.
From such a state the search may act first, or let the effect fire with a wait of length zero, $\omega_t$. Without
it, a $V_0^*$ solve from that state could find no plan at all, since nothing could advance the clock to the effect.

<a id="def-4-4"></a>**Def 4.4 (System state).** The planner decides from the **system state** $\hat s = (s, O)$: the
world state plus the open tasks $O$ (released and not yet finished, including overdue ones).

**Mid-action states.** The planner decides only when the robot is free, but the objective also evaluates states while
an action runs. For $a$ started in $\hat s = (s, O)$ at time $t$ and any $u \in [t, t + b_a]$, the system state at
$u$ is <a id="eq-4-4"></a>

$$
\hat s_u = \big(\text{adv}((t, F^+, Q^+),\, u),\; O_u\big), \tag{4.4}
$$

where $O_u$ is $O$ less the tasks completed by $u$. In $\hat s_u$, $\text{free} \notin F_u$, and the pending
$\text{free}$ effect records the rest of the commitment, $t + b_a - u$. This is the state at which
Eqs 6.3, 8.3 and 8.6 evaluate $\overline{\Delta V}$.

<a id="def-4-5"></a>**Def 4.5 (Domain).** A domain is written in railroad and provides exactly the following
(decided 2026-12-11):

1. **World.** Objects, fluents and the initial state $s_0 = (0, F_0, Q_0)$, including $\text{free}$ for the robot and
   $\text{avail}\ x$ for each resource. The robot's location is railroad's `at robot` fluent, which
   $\text{back}(s')$ in [§8.5](#sec-8-5) uses as its goal.
2. **Actions.** Preconditions and effects with delays, in railroad's style: each action removes $\text{free}$ and
   writes the effect that restores it explicitly. The busy time $b_a$ is read off that effect, and the framework
   checks that every action has exactly one. Actions must be:
   - *deterministic*: no probabilistic outcomes;
   - *without conditional effects*: every effect fires as written;
   - *time-homogeneous*: preconditions, effects and delays do not depend on the clock, so the same action from two
     states that differ only by a shift in time gives results shifted by the same amount. Deadlines and rates are
     the only things that read the clock. The cache key of [§8.5](#sec-8-5) relies on this.
3. **Goals.** Conjunctions of fluents and negated fluents. Before search, every negated fluent $\neg P$ that appears
   in a precondition, a routine goal or a request-type goal is compiled to a positive bookkeeping fluent
   $\text{not-}P$, which every effect that deletes $P$ adds and every effect that adds $P$ deletes (railroad's
   standard compilation). The mapping is built once, over all of these, because `dV_bar` adds hypothetical request
   goals during search and must not trigger a recompilation. Disjunctive goals are not used.
4. **Request types** $k \in \mathcal{K}$: a distribution over specific requests (water for person A or for person B,
   [§6.1](#sec-6-1)). Each specific request has **levels** $(g^1, A^1), \dots, (g^L, A^L)$: a goal and a set of
   **arrival fluents** per level, one level for each request of that kind that can be open at once. A request that
   joins $O$ in world state $s$ takes the lowest level whose arrival fluents do not all hold in $s$: its arrival
   fluents $A_k(s)$ are added to the world state, written $s \oplus A_k(s)$ (with the `not-` bookkeeping of item 3
   kept in step), and its goal $g_k(s)$ is that level's goal, fixed from then on. Water for person $p$ with $L = 3$:
   level $i$ adds $\text{thirsty-}i\ p$ and has the goal $\neg\,\text{thirsty-}i\ p$, so a second request while the
   first is open needs a second glass.
   - A request is written so that its arrival makes its goal false, and serving it requires its arrival fluents.
     Otherwise the robot could satisfy a request before anyone makes it, and the end term ([Eq 8.4](#eq-8-4)), which
     holds the end state fixed, would credit that for every later request. The framework checks that $g^i$ is false
     in $s_0 \oplus A^i$ for every level.
   - The levels of one person are interchangeable, so a state records how many requests are open, not which is
     which: no relabelling is needed for caching or dominance. The domain's actions may serve them in any order
     (the pancake domain serves the highest level first); total lateness does not depend on which of two identical
     open requests is credited first, since both are due when made.
   - With all $L$ levels taken, a further request takes level $L$ and merges with the request there. Execution
     records this as an **overflow**; $L$ is chosen so that overflow happens only under overload.
   - **Prepared items** (decided 2026-12-12). A specific request may also name prepared items: fluents that serve
     it on the spot, such as $\text{glass-at}\ \text{seat-}p$ (a filled glass set out at $p$'s seat). If one holds
     when the request is made, the person uses it: the arrival **removes** that fluent, takes no level, and the
     request is done at once, with no lateness. Otherwise the request takes a level as above. So $A_k(s)$ is an
     arrival effect that may add fluents (a level) or remove one (a prepared item), and a request served by a
     prepared item never joins $O$. Prepared items are set out only by preparation recipes
     ([§8.7](#sec-8-7)), never by the search. Preparation then costs the robot only the trip to set the item out, and the end
     term credits the item once, since it is gone in $s_g^{(1),k}$ ([Eq 8.2a](#eq-8-2a)).
5. **Arrival model.** $\lambda_0(t)$ and $P_k(t)$ on $[0, E)$, **piecewise constant** over the day. Then
   $\Lambda_0$, $\lambda_0^{\min}$ and the piecewise integration of [§8.5](#sec-8-5) are exact sums.
6. **Routines.** A fixed list $(g_j, r_j, d_j)$ per episode; the randomness of an episode comes from the requests
   only. Evaluation may vary the list across episodes.
7. **Episode.** The end of the arrival window $E$.

**What a domain does not provide.** Everything the planner needs beyond this is derived from it: service times and
$\text{floor}_k$ (single-goal solves, Eq 8.9), $\underline{C}_j$ and $\sigma_j$ (the relaxed temporal planning graph),
and the heuristic (LM-cut on $\tfrac12 \lambda_0^{\min} b_a^2$, [§8.4](#sec-8-4)). The `iaap-dev` settings wrote these
by hand (`service`, `stages`, `ideal`, `fastest`, `min_work`, and the `attended`, `holds` and `lock_left` hooks); the
new format has no place for them.

**Reserved names.** railroad gives `free`, `at`, `waiting` and `found` special meaning, and the compilation of
negations uses the prefix `not-`. Domain fluents must avoid them, and so must the names generated by an optional
resource declaration layer, in which a domain lists its resources and how long each action holds them (as in
`formal_model.md` Def 3.6) and which compiles to the fluents and pending effects of [Def 4.2](#def-4-2).

---

## <a id="sec-5"></a>5. The exact problem

### <a id="sec-5-1"></a>5.1 A reference point: perfect knowledge

**In words.** If the robot knew every future task in advance, this would be one large deterministic planning
problem. That is impossible in practice, but it gives a lower bound on cost to compare against.

Let $N$ be every task released in $[0, E)$. With $N$ known, the best plan is <a id="eq-5-1"></a>

$$
\pi^*_{\text{oracle}} \in \arg\min_{\pi} \sum_{j \in N} L_j^\pi, \tag{5.1}
$$

where $\pi$ ranges over the feasible timed plans from $s_0$ that finish every task in $N$ (even after $E$), satisfy every
action's preconditions (including the resources of [Def 4.2](#def-4-2)), and do not count a task as done before its release. Each request joins as it would during execution (decided
2026-12-17): at its release time if the robot is free, otherwise when the robot's current action ends, with its
arrival fluents ([Def 4.5](#def-4-5)) applied then ([Def 8.1](#def-8-1) item 1, [Def 6.2](#def-6-2) "During an
action"). Since the online planners face the same rule, the oracle still optimizes over a superset of their policies.
Preparing before a release is allowed, including with preparation-only operators ([Def 8.3](#def-8-3)), and the
oracle's timed plan is executed by the same loop as every planner ([§8.6](#sec-8-6)). It is run only on the small prototype
domains (decided 2026-12-17): elsewhere its search over the whole episode does not finish within any practical
budget, and the online planners are compared with each other.
The optimal oracle cost is a lower bound on what any online method can achieve. An oracle that runs with a time limit
and may stop short of optimal is only a perfect-information baseline, not a bound.

### <a id="sec-5-2"></a>5.2 Online: a semi-MDP

**In words.** The robot actually learns of tasks only when they are released. It decides only when it is free, and
the time between decisions varies, so the problem is a semi-Markov decision process.

**Decision epochs** are the moments the robot is free: when an action ends, or when an event ends a wait. If the
robot starts action $a \ne \omega$ at epoch $t$, the next decision epoch is $t + b_a$.

<a id="def-5-1"></a>**Def 5.1 (System transition).** Taking $a$ in $\hat s = (s, O)$ moves the world by
[Eq 4.2](#eq-4-2) and updates the open tasks: <a id="eq-5-2"></a>

$$
\hat s' = \big(\text{step}(s, a) \oplus A_{\mathcal{N}},\; (O \cup \mathcal{N} \cup \text{released}) \setminus \text{done}\big), \tag{5.2}
$$

where $\mathcal{N}$ is the requests that arrive during the action, $A_{\mathcal{N}}$ their arrival fluents
(each chosen in arrival order, [Def 4.5](#def-4-5)), *released* the routines released then, and *done*
the tasks completed by the time the action ends.

<a id="def-5-2"></a>**Def 5.2 (Value and objective).** A policy $\pi$ sees only the arrivals so far, never future
ones. Its value is its expected lateness from the clock of $\hat s$ onward, over request arrivals: <a id="eq-5-3"></a>

$$
V^\pi(\hat s) = \mathbb{E}_{N \sim \text{PPP}(\lambda_0, P)}\!\left[\int_t^{T_{\text{end}}} \ell(O_u, u)\, du\right],
\qquad
J(\pi) = V^\pi(\hat s_0), \qquad \pi^* \in \arg\min_\pi J(\pi). \tag{5.3}
$$

### <a id="sec-5-3"></a>5.3 Bellman equation

The **step cost** is the lateness that builds up while $a$ runs, given the arrivals $\mathcal{N}$ during it:
<a id="eq-5-4"></a>

$$
c(\hat s, a \mid \mathcal{N}) = \int_t^{t + b_a} \ell(O_u, u)\, du. \tag{5.4}
$$

Splitting the value where the first action ends gives <a id="eq-5-5"></a>

$$
V^\pi(\hat s) = \mathbb{E}_{\mathcal{N}}\big[c(\hat s, \pi(\hat s) \mid \mathcal{N}) + V^\pi(\hat s')\big], \tag{5.5}
$$

and both values are $0$ once the episode ends.

### <a id="sec-5-4"></a>5.4 What within one action is exact

**In words.** While the robot is busy, a request that arrives just waits, and it does not change how the robot's
current work progresses. So one step's expected cost splits cleanly in two: a **deterministic** part, the lateness
of the tasks already open, which is fixed once the action is chosen; and a **random** part, the waits of the requests
that happen to arrive during the action, whose expectation can be computed exactly.

**Deterministic vs. random.** Lateness adds up task by task, and the robot is committed to $a$ until $t + b_a$, the
next decision epoch.
Requests that arrive in the meantime therefore do not change how the open tasks progress, and the step cost splits:
<a id="eq-5-6"></a>

$$
\mathbb{E}_{\mathcal{N}}\big[c(\hat s, a \mid \mathcal{N})\big]
= \underbrace{c\big((s, O), a\big)}_{\text{open tasks: deterministic}}
+ \underbrace{\mathbb{E}_{\mathcal{N}}\big[c\big((s, \mathcal{N}), a\big)\big]}_{\text{requests arriving in } (t,\, t + b_a)\text{: random}}. \tag{5.6}
$$

**The waits.** A request that arrives at $u$ waits $c((s, \{\tau\}), a) = t + b_a - u$ minutes, whatever its type.
Averaging over the arrivals is exact by linearity of expectation ([note](#note-linearity)), for any arrival process with rate
$\lambda_0$ (Poisson or not), and the type mix drops out: <a id="eq-5-7"></a>

$$
\mathbb{E}_{\mathcal{N}}\big[c\big((s, \mathcal{N}), a\big)\big] = \int_t^{t + b_a} \lambda_0(u)\,(t + b_a - u)\, du. \tag{5.7}
$$

*Units.* $\lambda_0(u)$ is the total request rate at time $u$ (requests per minute, all types together), so
$\lambda_0(u)\, du$ is the **expected** number of requests in $[u, u + du]$. Each accrues $(t + b_a - u)$ minutes, so
the integral is expected minutes of waiting. *Example:* the robot starts cooking at $t = 0$ and is busy until $t + b_a = 7$; a request that
arrives at $u = 5$ waits 2 minutes. With a constant total rate $\lambda_0$, an action that ties the robot up for $b$
minutes costs $\lambda_0 b^2 / 2$ expected minutes of waiting, which grows with the **square** of the busy time. This
is why the griddle is costly when requests are likely.

Eq 5.7 covers only the wait *during* $a$. What each request costs after $a$ ends (serving it, and the delay that
serving causes to the other tasks) depends on what the robot does next. That is the part [§6](#sec-6) prices.

> <a id="note-linearity"></a>**Note: why linearity suffices.** Let $f(u) = t + b_a - u$ for $u \in (t, t + b_a)$,
> and $0$ otherwise, be the lateness that a request arriving at $u$ accrues within the step. It is a fixed function,
> the same for every request. The total wait is a sum over the requests that actually arrive during the step,
> $\sum_{u_i \in \mathcal{N}} f(u_i)$, where $u_i$ is the (random) arrival time of the $i$-th request, and how many
> arrive is random. So first write it
> as an integral against the random arrival count, $\sum_{u_i \in \mathcal{N}} f(u_i) = \int f(u)\, \mathcal{N}(du)$,
> where $\mathcal{N}(du)$ is the number of arrivals of $\mathcal{N}$ in $[u, u + du]$. Then
> $$
> \mathbb{E}\Big[\int f(u)\, \mathcal{N}(du)\Big] = \int f(u)\, \mathbb{E}\big[\mathcal{N}(du)\big]
> = \int f(u)\, d\Lambda_0(u) = \int f(u)\, \lambda_0(u)\, du.
> $$
> The first step moves the expectation inside the integral, which is linearity extended to integrals (Tonelli's
> theorem, valid because $f \ge 0$). The second says the random count averages to the expected count of
> [Eq 3.2](#eq-3-2): $\mathbb{E}[\mathcal{N}(du)] = d\Lambda_0(u) = \lambda_0(u)\, du$. This is exact as long as each
> arrival's cost $f(u)$ depends only on its own arrival time, not on the other arrivals. Eq 5.7 meets that: within the
> step, a request accrues $f(u)$ whatever else arrives. Nothing here uses the Poisson assumption. (This
> result is known as Campbell's formula.)

---

## <a id="sec-6"></a>6. Interruption cost

### <a id="sec-6-1"></a>6.1 What one request adds

**In words.** Ask "how much worse off am I if one more request shows up *right now*?" Compare the best you can do with
the request against the best you can do without it.

<a id="def-6-1"></a>**Def 6.1 (Values with no arrivals).** Assume **no further task arrives**. Then
$V_0^\pi(\hat s)$ is the remaining lateness of following plan $\pi$ from system state $\hat s = (s, O)$ until every task in $O$
is done, and

$$
V_0^*(\hat s) = \min_\pi V_0^\pi(\hat s)
$$

is the best such lateness: the optimal cost of a deterministic planning problem that starts from $\hat s$ and keeps the
robot's current (non-preemptible) commitment: if $\hat s$ is a mid-action state, no action can start until
$\text{free}$ is restored ([Def 4.2](#def-4-2)). Lateness already accrued is excluded, so the remaining lateness from $t$
is $\sum_{j \in O} L_j(t)$, where $L_j(t) = \max\big(0,\, C_j - \max(d_j, t)\big)$ is the part of $L_j$ that builds up
after $t$. With no open tasks and the robot free, $V_0^* = 0$.

<a id="def-6-2"></a>**Def 6.2 (Marginal request cost).** For a type-$k$ request arriving in state
$\hat s = (s, O)$ at time $t$, the request is the task $\tau_k = (g_k(s), t, t)$ ([Def 3.1](#def-3-1)) with arrival
fluents $A_k(s)$, its lowest free level in $s$ ([Def 4.5](#def-4-5)), and
<a id="eq-6-1"></a>

$$
\Delta V_k(\hat s) = V_0^*(\hat s + \tau_k) - V_0^*(\hat s)
= V_0^*\big((s \oplus A_k(s),\; O \cup \{\tau_k\})\big) - V_0^*\big((s,\; O)\big). \tag{6.1}
$$

The world state is the same in both terms (clock, fluents, pending effects and the robot's current commitment),
except for the request's own arrival fluents; the open tasks differ by the one request. We write $\hat s + \tau_k$
for $(s \oplus A_k(s),\ O \cup \{\tau_k\})$ and use this shorthand from here on, including with nothing else open,
$(s, \varnothing) + \tau_k$. If a prepared item serves the request on arrival ([Def 4.5](#def-4-5)), it never
joins $O$: $\hat s + \tau_k = (s \oplus A_k(s),\ O)$, with the item removed. Its $\Delta V_k$ is still the cost of
serving it **as if the item were not there** (Eq 6.1 with the item removed from $s$): the item's value is credited
once, by the end term ([Eq 8.2b](#eq-8-2b)), and a request that uses it up during the plan costs what it saves
(decided 2026-12-12). Pricing it at 0 instead would make every minute with items set out cheaper than stopping, and
plans would be padded with moves until $E$.

**During an action** (decided 2026-12-17). A request made at $u$ while the robot is committed joins $O$ when the
action ends ([Def 8.1](#def-8-1) item 1), and so does the hypothetical one of Eq 6.1: in $\hat s_u + \tau_k$ the
request is $(g_k, u, u)$, late from $u$, but its arrival effect $A_k$ (its level, or the prepared item it uses) is
applied to the world state at $t_{\text{free}}$, after the action's effects up to then. Applied at $u$ instead, it
could take a level that the action's own effects then leave alone (a request from $p$ during `give-water-1` for $p$
took level 2, and `give-water-1` then removed level 1, a state no plan could finish), and it would differ from how
the execution loop treats the same request. With the robot free, $t_{\text{free}} = u$ and nothing changes.

**What a type is.** A type $k \in \mathcal{K}$ is a kind of request, such as "water" or "coffee" ([§3.2](#sec-3-2)).
A type fixes *what* is asked for but not always every detail: in the pancake scenario there is one type, water, but
the goal depends on who asks (water at person A's seat or at person B's). When a type covers several possible goals,
$\Delta V_k$ is the average of Eq 6.1 over them, weighted by how likely each is.

**What $\Delta V_k$ counts.** Since $V_0^*$ is total lateness over all open tasks, the difference in Eq 6.1 splits into
two parts:

1. **The request's own lateness.** A request is due the moment it is made, so its lateness is the whole time until it
   is served: the time until the robot is free (it must first finish the action it is committed to), plus any other
   work the best plan does first, plus the time to serve the request itself (walk, fetch, deliver).
2. **The knock-on delay.** Serving the request pushes the robot's other work later, so tasks already in $O$ may finish
   later and accrue more lateness. *Example:* a pancake order needs 2 more minutes of work and is due in 4. If the
   robot stops to bring water for 3 minutes, the order is done in 5 minutes, 1 minute late; the knock-on delay is
   that 1 minute. If the order had slack to spare, the knock-on delay would be 0. It is never negative: the best plan for the larger task
   set also finishes every task in $O$, so it cannot do better on them than the best plan for $O$ alone.

The best plan trades the two parts off. In the example, serving the water first costs 3 minutes of wait plus 1
minute of knock-on delay, 4 in total; finishing the order first costs 2 + 3 = 5 minutes of wait and no knock-on delay.
So $\Delta V_k = 4$ minutes, and the best plan serves the water first.

$\Delta V_k$ is **small** when the robot is free, nearby, and has what the request needs. It is **large** when the
robot is tied up in work it cannot leave, is far away, or has used up what the request needs (the last clean cup).

### <a id="sec-6-2"></a>6.2 The next request, averaged over its type

**In words.** In the single stream, the robot does not know what the next request will be, only the odds of each
type. So the price of "one more request now" is the marginal cost averaged over the type mix.

<a id="def-6-3"></a>**Def 6.3 (Expected marginal cost of the next request).** For a request arriving at time $u$ in
state $\hat s$, <a id="eq-6-2"></a>

$$
\mathbb{E}_{k \sim P(u)}\big[\Delta V_k(\hat s)\big] = \sum_k P_k(u)\, \big[V_0^*(\hat s + \tau_k) - V_0^*(\hat s)\big]. \tag{6.2}
$$

Later sections abbreviate this expectation as $\overline{\Delta V}(\hat s)$.

### <a id="sec-6-3"></a>6.3 Expected cost of requests along a plan: how often × how much

Requests arrive at rate $\lambda_0(u)$, and each adds $\overline{\Delta V}$ in expectation. Along a plan whose state
at time $u$ is $\hat s_u$:

<a id="def-6-4"></a>**Def 6.4 (Interruption cost).** <a id="eq-6-3"></a>

$$
\int \underbrace{\lambda_0(u)}_{\text{how often}} \cdot \underbrace{\overline{\Delta V}(\hat s_u)}_{\text{how much each}}\, du
\;=\; \lambda_0 \int \overline{\Delta V}(\hat s_u)\, du \quad (\text{constant } \lambda_0). \tag{6.3}
$$

$D(\hat s) = \lambda_0\, \overline{\Delta V}(\hat s)$ is the **interruption cost rate**: the expected lateness that
requests add per minute while the system is in $\hat s$. Eq 6.3 is CTAP's main addition to a plan's own cost;
[§8.1](#sec-8-1) adds the pairwise waiting term and the end term.

**Same thing, per type.** Substituting $\lambda_0 P_k = \lambda_k$ ([Eq 3.3](#eq-3-3)) turns Eq 6.3 back into one
term per type stream:

$$
\int \lambda_0(u) \sum_k P_k(u)\, \Delta V_k(\hat s_u)\, du = \int \sum_k \lambda_k(u)\, \big[V_0^*(\hat s_u + \tau_k) - V_0^*(\hat s_u)\big]\, du.
$$

The single-stream form is preferred because $\lambda_0$ does not depend on the type, so it sits outside the sum,
and, when constant, outside the integral too.

| $\lambda_0$ | $\times$ | $\overline{\Delta V}$ | $=$ | $\lambda_0 \cdot \overline{\Delta V}$ |
|---|---|---|---|---|
| requests per minute (1/min) | | minutes per request (min) | | minutes of lateness per minute (no units) |
| how often | | how much each | | interruption cost rate |

- **Units match.** The rate $\lambda_0 \cdot \overline{\Delta V}$ has no units, and $du$ is in minutes, so integrating
  the rate over a plan gives minutes, the same unit as the plan's own lateness.
- **Over one action** (with the mix constant during $a$): $\Lambda_0 \cdot \overline{\Delta V}$, where
  $\Lambda_0 = \int_t^{t + b_a} \lambda_0(u)\, du$ is the expected number of requests during $a$.
- **Two separate questions.** How often requests come ($\lambda_0$) and what they cost when they do
  ($\overline{\Delta V}$). A wrong rate scales the whole term; a wrong mix changes only $\overline{\Delta V}$. This is
  also why a cost estimator can be trained without the rates: they stay outside it ([§8.5](#sec-8-5)).
- **Caveat.** $\lambda_0$ comes out of the integral only if the total rate is constant. Otherwise it stays
  inside, $\int \lambda_0(u)\, \overline{\Delta V}(\hat s_u)\, du$, and a mix that changes over the day makes $P_k$
  depend on $u$.

---

## <a id="sec-7"></a>7. Why $\Delta V$ is the right price: first order in the rates (sketch)

**In words.** The exact expectation sums over every possible sequence of arrivals. If requests are rare compared with
how long actions take, almost all of that probability sits on "no arrival" or "one arrival" per action. Keeping just
those two cases gives the objective above.

1. **During one action, a request just waits** ([§5.4](#sec-5-4)). The world and the robot's work are unchanged until
   $a$ ends.
2. **Keep at most one arrival per action.** With $\Lambda_a = \Lambda_0(t, t + b_a)$ the expected number of requests
   during $a$, the stream being Poisson means "no arrival" has probability
   $e^{-\Lambda_a} = 1 - \Lambda_a + \mathcal{O}(\Lambda_a^2)$. This is accurate when $\Lambda_a \ll 1$.
3. **Write the one-arrival cost as the no-arrival cost plus the extra.** The extra is the marginal cost
   $\Delta V_k$ of whichever type arrived; averaged over the mix it is $\overline{\Delta V}$. Summed over the plan's
   actions, it gives the integral of [Eq 6.3](#eq-6-3).

**What is dropped**, both second order in the rates: two or more requests during the same action (they wait for each
other), and the effect of later requests on the value after an arrival (the robot replans then). [§8.3](#sec-8-3)
adds back the most important of these.

**Two approximations to keep in view:**

- **State-based vs. plan-specific.** Replanning on arrival makes the cost *with* the request optimal,
  $V_0^*(\hat s + \tau_k)$. Without an arrival, though, the robot keeps following $\pi$, so the exact baseline is
  $\pi$'s own remainder, $V_0^\pi(\hat s)$, not the optimal $V_0^*(\hat s)$. The two agree when $\pi$'s remainder is
  optimal for the no-arrival problem. Otherwise $V_0^\pi \ge V_0^*$, so the state-based form charges more than the
  exact marginal cost for arrivals during plans that deviate from the no-arrival optimum (such as baking): the replan
  an arrival triggers can recover some of $\pi$'s inefficiency, which the state-based form ignores. This biases CTAP
  slightly toward myopic choices. We accept this because the state-based form makes a step's cost depend only on its start state, which A\*
  duplicate detection needs ([§8.4](#sec-8-4)).
- **Summing marginal costs ignores interactions among arrivals.** How accurate the sum is has to be tested across
  workload levels. Known rates are not enough on their own to justify the first-order reading; rare arrivals are also
  needed.

---

## <a id="sec-8"></a>8. The planners as one objective

**In words.** Every online planner here works the same way: it picks a deterministic plan that finishes all currently
open tasks, assuming nothing new arrives, and executes it one action at a time, replanning at a decision epoch when
something new has arrived (a wait may end early when something arrives; [Def 8.1](#def-8-1)). The planners differ **only in how they score a candidate plan**. Candidate
plans finish the open tasks and may wait; a plan ends when nothing is open ([Eq 8.6b](#eq-8-6b)). Preparing for
requests that have not come yet (a glass set out at a seat, an oven preheated while nothing is open) is chosen
outside the search, by a short greedy policy over recipes the domain lists ([§8.7](#sec-8-7)).

A candidate plan $\pi$, chosen at time $t$, passes through a system state at each time $u$ and ends at $T_\pi$ in state $s_g$ with
the robot free. All three planners share the current-task cost <a id="eq-8-1"></a>

$$
J_O(\pi) = \sum_{j \in O_t} L_j^\pi. \tag{8.1}
$$

$J_O(\pi)$ is the remaining lateness $V_0^\pi(\hat s)$ of [Def 6.1](#def-6-1) plus the lateness already accrued, and
the accrued part is the same for every candidate plan. So the objectives below are written with $V_0^\pi(\hat s)$,
which picks the same plans.

<a id="def-8-0"></a>**Ties** (decided 2026-12-12). Lateness alone often leaves many plans at the same cost: with no
request rate, or whenever every task has slack, a griddle plan and an oven plan that both finish on time both cost 0.
Every objective therefore adds a tie-break, the time tasks spend open: <a id="eq-8-0"></a>

$$
\varepsilon \int_t^{T_\pi} |O_u|\, du, \qquad \varepsilon = 10^{-3}, \tag{8.0}
$$

charged per step alongside $c(\hat s, a)$, so that among plans of equal cost the one that finishes the open tasks
sooner wins. It is the usual secondary goal of a classical planner, and it does not favour any way of serving a task:
a preference for less robot effort would favour the oven and make the myopic planner look anticipatory for the wrong
reason. The tie-break is reported separately and is never part of the score. The deterministic solves inside the
objectives ($V_0^*$ in $\Delta V_k$, the end term's $s_g^{(1),k}$) use it to choose among optimal plans, but their
values are lateness only. Time dominance ([Eq 8.12](#eq-8-12)) includes it in the cost of waiting.

### <a id="sec-8-1"></a>8.1 Three objectives

**Myopic.** $\pi^*_M \in \arg\min_\pi V_0^\pi(\hat s)$. It can interleave tasks and use the routines' slack, but it
ignores future arrivals. Its optimal value $V_0^*$ satisfies a deterministic Bellman equation: <a id="eq-8-1a"></a>

$$
V_0^*(\hat s) = \min_{a \in \mathcal{A}(s)} \Big[\, c(\hat s, a) + V_0^*(\hat s') \Big],
\qquad \hat s' = \big(\text{step}(s, a),\; O \setminus \text{done}\big), \qquad V_0^*(\hat s) = 0 \text{ if } O = \varnothing, \tag{8.1a}
$$

where $c(\hat s, a) = \int_t^{t + b_a} \ell(O_u, u)\, du$ is the lateness of the open tasks while $a$ runs
([Eq 5.6](#eq-5-6)) and *done* is the tasks that $a$ completes. This is the Bellman equation of [Eq 5.5](#eq-5-5) with
no arrivals ($\lambda_0 \equiv 0$) and no routine releases, so the expectation drops out: nothing about the next state
is random.

**End-state anticipatory planning (End-AP).** End-AP prices every future request as if it arrived after the plan
ends, in the end state $s_g = (T_\pi, F_g, Q_g)$. For a request arriving at time $u$, the end state is held fixed and
moved to that time, $s_g^u = (u, F_g, Q_g + (u - T_\pi))$, so pending effects keep their remaining times. The request
is served from there with nothing else open, so it costs $V_0^*\big((s_g^u, \varnothing) + \tau_k\big)$, with
$\tau_k = (g_k, u, u)$.

**Only the first request finds the end state.** Serving a request changes the state, and the next request is served
from what the first left behind. Let $s_g^{(1),k}$ be the world state after serving one type-$k$ request from $s_g$
and **returning to the robot's location in $s_g$**: the optimal plan for $(s_g, \varnothing) + \tau_k$, followed by
the shortest way back to that location (the single-goal solve $\text{back}$ of [Eq 8.8](#eq-8-8)), moved to clock $u$
the same way (decided 2026-12-12). The cost of
a request at $u$ is then <a id="eq-8-2a"></a>

$$
c_1(u) = \sum_k P_k(u)\, V_0^*\big((s_g^u, \varnothing) + \tau_k\big)
\quad \text{if it is the first after the plan,} \qquad
c_2(u) = \sum_{k} P_k(T_\pi) \sum_{k'} P_{k'}(u)\, V_0^*\big((s_g^{(1),k,u}, \varnothing) + \tau_{k'}\big)
\quad \text{otherwise.} \tag{8.2a}
$$

$c_2$ uses the state after **one** service for every later request: a one-step correction, exact when serving a
request from $s_g^{(1),k}$ and returning leaves the state as it was (in pancakes: back in the same place with empty
hands). The first request's type is weighted by the mix at $T_\pi$.

**Prepared items are priced apart** (decided 2026-12-12). A prepared item ([Def 4.5](#def-4-5)) that survives the
first service would stay in $s_g^{(1),k}$, and $c_2$ would credit it to every later request; whether it survives can
even turn on a tie between equally good ways to serve. So $c_1$ and $c_2$ are computed with every prepared item
removed from $s_g$ (write $\tilde s_g$), and each item $i$ that holds in $s_g$ earns one credit: what it saves the
request it serves, times the chance such a request comes after the plan, <a id="eq-8-2b"></a>

$$
\kappa_i = \sigma_i \big(1 - e^{-\Lambda_i(T_\pi, E)}\big), \qquad
\sigma_i = V_0^*\big((\tilde s_g, \varnothing) + \tau_i\big), \tag{8.2b}
$$

where $\tau_i$ is the specific request the item serves and $\Lambda_i$ its expected count (the rate times the type's
and the specific request's probabilities). The first such request is served at once; the item is credited once. The
credits are subtracted from the end term (Eq 8.4). The item could also be carried to someone else; that use is not
credited.

The return matters. Priced where the service ends (a person's seat), later requests would cost more than at a
sensible waiting place, and padding a plan with moves until $E$ would look cheaper than stopping. With the return, a
plan that used nothing up has $s_g^{(1),k} = s_g$ and $c_2 = c_1$, so stopping costs the same as staying put. Under the Poisson stream, a request at $u$ is the first
after $t$ with probability $e^{-\Lambda_0(t, u)}$. For a plan $\pi$ and a system state $\hat s$ with clock $t$,
End-AP's value charges every request from $t$ to $E$ this way: <a id="eq-8-2"></a>

$$
V_{\text{AP}}^\pi(\hat s) = \int_t^{\max(t, E)} \lambda_0(u) \Big[e^{-\Lambda_0(t, u)}\, c_1(u) + \big(1 - e^{-\Lambda_0(t, u)}\big)\, c_2(u)\Big]\, du,
\qquad
\pi^*_{\text{End}} \in \arg\min_\pi \big[V_0^\pi(\hat s) + V_{\text{AP}}^\pi(\hat s)\big]. \tag{8.2}
$$

Since $V_0^*\big((s_g^u, \varnothing)\big) = 0$, $c_1(u) = \overline{\Delta V}\big((s_g^u, \varnothing)\big)$: End-AP
prices the first request by the same marginal cost as CTAP ([§6](#sec-6)), but at the empty end state, and $c_2$ is
the same at the states one service later.

*Why not price every request at $s_g$* (decided 2026-12-12). Pricing them all at $s_g$, as `iaap-dev` did, is first
order: each request is priced on its own at the same frozen state. Preparation that **lasts** (a preheated oven) is
still there after a request, so it rightly lowers every later request's cost, and it is still in $s_g^{(1),k}$.
Preparation that is **used up** (a filled glass carried to the seat) serves only the first request, but the frozen
state would credit it to all $\Lambda_0$ of them: in pancakes about $4.6 \times 1.5$ minutes instead of $1.5$, enough
to make every plan end with a glass at the seat. With Eq 8.2a it is credited once, and the domain does not have to
say which preparation is which.

*Relation to anticipatory planning* (Dhakal, Talukder and Stein, ICRA 2023, and its follow-ups). There the plan is
chosen to minimize its own cost plus $\sum_{\tau'} P(\tau')\, V^*_{\tau'}(s'_g)$, the expected cost of a **single**
follow-up task from the end state. Tasks come one after another with no clock, so every plan is followed by exactly
one next task and this prices the whole future fairly. Here requests arrive by the clock, and how many arrive after
the plan, $\Lambda_0(T_\pi, E)$, depends on when it ends; charging all of them keeps the arrival window $[t, E)$
covered for plans of every length (see CTAP below). The first-request term of Eq 8.4 below is their single-task term
weighted by the probability that a request comes at all, $1 - e^{-\Lambda_0}$; the second term is the step their
objective leaves out, the state after the next task.

End-AP ignores when the robot is busy along the way. A griddle plan and an oven plan that end in the same state score
the same, even though requests that arrive during the griddle wait far longer.

**Continuous-time anticipatory planning (CTAP).** CTAP splits the arrival window at the plan's end $T_\pi$.
Requests that arrive **during** the plan are priced at the state the system is in when they arrive ([§6](#sec-6));
requests **after** the plan are priced as End-AP prices them, at the end state. For a plan $\pi$ from the current
system state $\hat s$, with clock $t$: <a id="eq-8-3"></a>

$$
V_{\text{CT}}^\pi(\hat s) = \int_t^{T_\pi} \lambda_0(u)\, \overline{\Delta V}(\hat s_u)\, du \;+\; \sum_{a \in \pi} W_a,
\qquad \hat s_u = \big((u, F_u, Q_u),\, O_u\big), \tag{8.3}
$$

where $\hat s_u$ is the system state reached by following $\pi$ from $\hat s$ up to time $u$, including mid-action
states ([Eq 4.4](#eq-4-4)): the clock is $u$, $F_u$ and $Q_u$ are the fluents and pending effects then, and $O_u$ the
tasks still open. The integral prices each request on
its own (first order); $W_a$ adds, for each action $a$ of the plan (zero for waits, [Eq 8.6a](#eq-8-6a)), the requests that arrive during it waiting for each
other ([Eq 8.7](#eq-8-7)). Leaving out the $W_a$ gives **first-order CTAP**.

Requests after the plan are charged by End-AP's value ([Eq 8.2](#eq-8-2)), evaluated at the plan's end state
$\hat s_g$ ($\hat s_u$ at $u = T_\pi$) instead of the current state. Its clock is $T_\pi$, so it charges only the
requests after the plan (none if $T_\pi \ge E$). With a constant mix after $T_\pi$ (the costs from the fixed states
do not depend on when a request comes), and $\Lambda = \Lambda_0(T_\pi, E)$: <a id="eq-8-4"></a>

$$
V_{\text{AP}}^\pi(\hat s_g) = \underbrace{\big(1 - e^{-\Lambda}\big)\, c_1}_{\text{the first request, at } s_g}
\;+\; \underbrace{\big(\Lambda - 1 + e^{-\Lambda}\big)\, c_2}_{\text{the rest, one service later}}, \tag{8.4}
$$

with $c_1$ and $c_2$ from [Eq 8.2a](#eq-8-2a), less the prepared items' credits $\sum_i \kappa_i$
([Eq 8.2b](#eq-8-2b)). The two weights are the expected number of first requests and of
later ones; they add up to $\Lambda$, so every request after the plan is charged once. When serving a request leaves
the state as it was ($s_g^{(1),k} = s_g$, nothing used up), $c_2 = c_1$ and Eq 8.4 is $\Lambda\, c_1$. Computing it
takes, per type, one single-request solve from $s_g$ and one solve back to the robot's location (together giving
$s_g^{(1),k}$), and one single-request solve per pair of types from the $s_g^{(1),k}$, all cached.

The CTAP objective is <a id="eq-8-5"></a>

$$
\boxed{\;\pi^*_{\text{CT}} \in \arg\min_\pi \big[\, V_0^\pi(\hat s) + V_{\text{CT}}^\pi(\hat s) + V_{\text{AP}}^\pi(\hat s_g)\,\big]\;} \tag{8.5}
$$

The two arrival terms, $V_{\text{CT}}^\pi(\hat s)$ and $V_{\text{AP}}^\pi(\hat s_g)$, cover $[t, T_\pi]$ and
$[T_\pi, E)$, so together they price the same window as End-AP, with no interval counted twice. The integral includes arrivals in the middle of an action, not only at action boundaries. Both terms
price requests by $\overline{\Delta V}$; they differ only in the state it is evaluated at: the actual state $\hat s_u$
during the plan, the empty end state after it.

In words: **a plan pays its own lateness, plus, at every moment, how often requests come times what one would cost
right then, plus the requests expected after it ends.**

| planner | open tasks | requests during the plan | requests after the plan |
|---|---|---|---|
| myopic | lateness | ignored | ignored |
| End-AP | lateness | end state | end state |
| CTAP | lateness | **intermediate states** | end state |

CTAP keeps End-AP's end term on purpose, so the two planners differ in one place only: requests during the plan.

### <a id="sec-8-2"></a>8.2 Pricing each step

During search, a step from $\hat s$ by action $a$ is charged its own cost plus the interruption cost over its
duration: <a id="eq-8-6"></a>

$$
g_{\text{new}} = g + \underbrace{c(\hat s, a)}_{\text{action's own cost}} + \underbrace{\int_t^{t + b_a} \lambda_0(u)\, \overline{\Delta V}(\hat s_u)\, du \;+\; W_a}_{\text{requests during } a}. \tag{8.6}
$$

A wait $\omega_u$ from $\hat s$ at time $t$ is priced differently, because the robot is free throughout and a request
that arrives is served at once: <a id="eq-8-6a"></a>

$$
g_{\text{new}} = g + c(\hat s, \omega_u) + \int_t^{u} \lambda_0(u')\, \overline{\Delta V}(\hat s_{u'})\, du',
\qquad \hat s_{u'} = \big(\text{adv}(s, u'),\, O_{u'}\big). \tag{8.6a}
$$

Compared with Eq 8.6: $\overline{\Delta V}$ is evaluated at the state during the wait, with the robot free, so it has
no wait term (nothing to finish first), and there is no pairwise waiting term ($W_{\omega_u} = 0$), since the first
request ends the wait and the robot replans. This matches the `iaap-dev` code.

**The goal and the end term** (decided 2026-12-12, following `iaap-dev`). The search's goal is a state $\hat s_g$
with the robot free and nothing open. A step that reaches it is charged the end term as well, <a id="eq-8-6b"></a>

$$
g_{\text{final}} = g + V_{\text{AP}}^\pi(\hat s_g) \quad (\text{Eq 8.4}), \tag{8.6b}
$$

and the search ends when it pops a goal state; it does not expand it. So a plan never continues after its tasks are
done, and when nothing is open the plan is empty. The end term still shapes how a plan finishes (where the robot
ends, whether the oven is left hot), but preparation after the last task is chosen by the policy of
[§8.7](#sec-8-7).

*Why not let the search continue past the goal* (a stop transition that a plan may take from any goal state). It
would make preparation part of the search, but it prices preparation that is **used up** wrongly: requests during
the plan are priced first order, each on its own, so a robot holding one glass near the seats is priced as if that
glass served every request during the plan, while the end term charges the full cost. An exact search on the
pancake domain then paced between the seats with a glass until the horizon. Each fix to how spare glasses are priced
opened another such path. `iaap-dev` met the same problem ("optional actions … make every search with slack wander
through them") and kept preparation out of the search; this framework does the same. Pricing used-up preparation
inside the search soundly is left open ([§10](#sec-10)).

Eq 8.6 needs $\overline{\Delta V}$ at every step the search tries, and each $\Delta V_k$ is the difference of two
optimal deterministic plan costs. How to estimate it is a design choice separate from the objective;
[§8.5](#sec-8-5) gives the options.

### <a id="sec-8-3"></a>8.3 Beyond first order

First order prices each request on its own ([§7](#sec-7)). The most important effect it drops is requests waiting for
each other. CTAP adds it back as one more per-step term (Eqs 8.3 and 8.6), whatever estimator supplies
$\overline{\Delta V}$.

**$W_a$: requests wait for each other.** Of the requests arriving during $a$, about $\Lambda_0^2 / 2$ pairs are expected,
and in each pair one request waits for the other to be served: <a id="eq-8-7"></a>

$$
W_a = \tfrac{1}{2}\Lambda_0(t, t + b_a)^2\, \bar s, \qquad \bar s = \sum_k P_k\, \text{floor}_k, \tag{8.7}
$$

where $\bar s$ is the mean best-case service time over the type mix ($\text{floor}_k$, [Eq 8.9](#eq-8-9)). The count of
pairs uses the Poisson assumption ([§3.2](#sec-3-2)).

| in the derivation | in CTAP's objective |
|---|---|
| $\lambda_0 \cdot \overline{\Delta V}$, first order | the interruption integral of Eq 8.6, with $\overline{\Delta V}$ from an estimator ([§8.5](#sec-8-5)) |
| two requests interacting ($\Lambda_0^2$) | pairwise waiting term $W_a$ per action (Eqs 8.3, 8.6) |
| requests after the plan | end term $V_{\text{AP}}^\pi(\hat s_g)$ at the goal ([Eq 8.6b](#eq-8-6b)) |
| arrival rate and mix | the setting's $\lambda_0$ and $P_k$ (known to the planner, A-PPP) |

### <a id="sec-8-4"></a>8.4 What makes it searchable

- **A step's cost depends only on the state it starts from.** $\overline{\Delta V}(\hat s)$ is defined from the
  state alone, not from the rest of the plan. So two partial plans that reach the same state can be compared by their
  cost so far. (This is what the state-based approximation of [§7](#sec-7) buys.)
- **Time dominance replaces exact duplicate detection.** The clock is part of the state, so two partial plans rarely
  reach exactly the same state: they usually reach the same fluents and tasks at different times. Let partial plans
  reach $\hat s_1$ at time $t_1$ with cost $g_1$ and $\hat s_2$ at $t_2 \ge t_1$ with cost $g_2$, both with the robot
  free. If waiting from $\hat s_1$ until $t_2$ leads to $\hat s_2$, that is, $\text{adv}(s_1, t_2) = s_2$ with the same
  open tasks, and <a id="eq-8-12"></a>
  $$
  g_1 + \underbrace{\int_{t_1}^{t_2} \Big(\ell(O_u, u) + \lambda_0(u)\, \overline{\Delta V}(\hat s_u)\Big)\, du}_{\text{cost of waiting from } t_1 \text{ to } t_2} \;\le\; g_2, \tag{8.12}
  $$
  then $\hat s_1$ **dominates** $\hat s_2$: any continuation from $\hat s_2$ can be matched from $\hat s_1$ by
  waiting first, at no greater cost, so $\hat s_2$ can be pruned. Ties prune too, except for a copy reached by a wait,
  which must not be pruned by the copy it waited from (decided 2026-12-15). Ties matter for objectives that do not
  price requests during the plan: under myopic and End-AP a round trip costs exactly what waiting costs, and keeping
  such copies made End-AP exhaust 20,000 expansions on one pancake order (1,203 with ties pruned). Here $\hat s_u = (\text{adv}(s_1, u), O_u)$ is
  the state during the wait, with the robot free. The rule uses waits of a chosen length, $\omega_{t_2}$ ([Def 4.3](#def-4-3)).
- **Costs depend on time.** Rates and deadlines depend on the clock, so the clock is part of the state. Nothing
  branches on arrivals: the result is a deterministic temporal planning problem with a **state-dependent cost rate**.
- **Admissible heuristic.** A\* needs a guess $h(\hat s)$ at the remaining cost that never overestimates it. CTAP
  derives one from the action model of [Def 4.2](#def-4-2) (preconditions, effects, busy times $b_a$, effect delays),
  with no hand-designed costs:
  $$
  h(\hat s) = \underbrace{\sum_{j \in O} \max\big(0,\, \underline{C}_j - \max(d_j, t)\big)}_{\text{lateness that cannot be avoided}}
  \;+\; \underbrace{h^{\text{LM-cut}}_{c}(\hat s), \quad c(a) = \tfrac{1}{2}\lambda_0^{\min} b_a^2}_{\text{waiting that cannot be avoided}},
  $$
  where:
  - $\underline{C}_j$ is the earliest time goal $g_j$ can become true in a **relaxed temporal planning graph** from
    $\hat s$, which ignores delete effects, and with them resource conflicts ([Def 4.2](#def-4-2)). The graph starts from $\hat s$'s pending effects
    at their scheduled times, so it respects the current commitment: if $\text{free} \notin F$, no action enters the
    graph before the pending $\text{free}$ effect fires. (Because deletes are ignored, $\text{free}$ is never removed
    again once it holds, so later actions may overlap in the graph; this only loosens the bound.) Pending effects
    fire in the graph at their times without any action, which plays the role of the waits $\omega_u$;
  - $h^{\text{LM-cut}}_{c}$ is the LM-cut heuristic with action costs $c(a)$. It finds sets of actions every plan must
    use one of ("griddle *or* bake") and charges the cheapest, and its cost partitioning counts shared work once;
  - $\lambda_0^{\min} = \min_{u \in [t, E)} \lambda_0(u)$ is the smallest total request rate over the rest of the
    arrival window (0 if $t \ge E$).

  **Why it never overestimates:**
  - The relaxation can only make goals reachable sooner.
  - $c(a)$ is the expected wait of requests arriving during $a$ at the lowest rate ([Eq 5.7](#eq-5-7)), and it leaves
    out service, the walk back and the pairwise waiting term $W_a$ ([§8.3](#sec-8-3)), which are never negative.
    This relies on $\overline{\Delta V}(\hat s_u) \ge t + b_a - u$, which every estimator satisfies by the safety
    clamp of [§8.5](#sec-8-5) ([Eq 8.13](#eq-8-13)).
  - LM-cut is admissible for any non-negative action costs. Waits $\omega_u$ have no busy time, so they cost nothing
    in $c$, which is correct: the robot is free during a wait, so no request waits for it.
  - The two terms bound separate parts of the cost, so their sum is admissible.

  *Example:* pancakes are due in 3 minutes. The griddle needs 5 attended minutes; the oven needs 1 attended minute to
  start, then 25 unattended. The rate is at least 0.06 per minute.
  - Lateness: the fastest route is the griddle, finishing at 5, so the order is at least 2 minutes late.
  - Waiting: every plan must use the griddle or the oven, so LM-cut charges the cheaper,
    $\min(0.06 \cdot 25/2,\; 0.06 \cdot 1/2) = 0.03$.
  - So $h = 2.03$.

  Each part takes its own best case (lateness from the griddle, waiting from the oven), which is why $h$ is a lower
  bound and not an estimate.

  *The tie-break* (decided 2026-12-15). The search's step costs include the tie-break of [Eq 8.0](#eq-8-0), so $h$
  adds its bound, $\varepsilon \sum_{j \in O} (\underline{C}_j - t)$: each open task stays open at least until its
  earliest relaxed completion. Without it, when no lateness is unavoidable, $h = 0$ while every step pays the
  tie-break, and the search degenerates into uniform-cost search over it (9,713 expansions for one pancake order,
  against 12 with it). It also treats each action as its own block, so back-to-back attended actions cost
  $b_1^2 + b_2^2$, not $(b_1 + b_2)^2$.
- **Stronger heuristics.**
  - *$V_0^*(\hat s)$ as $h$.* The cost to go is at least the no-arrival lateness, since interruption costs are never
    negative. So $h = V_0^*(\hat s)$ is admissible and strong, but it is a full planning solve per node.
  - *A learned $h_\theta(\hat s) \approx V_0^*(\hat s)$,* trained on the same solves that label $\Delta V_\theta$
    ([§8.5](#sec-8-5)). It is fast but can overestimate, so use it inside focal search: the admissible $h$ above
    guarantees a cost within $(1 + \epsilon)$ of optimal, and $h_\theta$ only decides which node to expand first.
- **Search design (2026-12-11).** The search is written as focal search with a pluggable secondary ordering: it keeps
  the nodes with $f \le (1 + \epsilon) \min f$, where $f = g + h$ uses the admissible $h$ above, and expands the best
  of them by the secondary ordering. With $\epsilon = 0$ and no secondary ordering it is exactly A\*, which is the
  default. A learned $h_\theta$ can be plugged in later as the secondary ordering without changing the search.
  Waits are offered only to event times ([Def 4.3](#def-4-3)).

### <a id="sec-8-5"></a>8.5 Estimating $\overline{\Delta V}$

The objective needs $\overline{\Delta V}(\hat s) = \sum_k P_k\, \Delta V_k(\hat s)$ (Eq 6.2), with
$\Delta V_k(\hat s) = V_0^*(\hat s + \tau_k) - V_0^*(\hat s)$ (Eq 6.1). There are three ways to supply it. They plug
into the same objective, so the choice between them is an implementation decision.

**Decision (2026-12-11).**

1. Build the **exact** estimator (a) first. It is the reference that validates the others, the source of training
   labels for (c), and on small domains it can run inside the search ("exact CTAP").
2. Make the **closed form** (b) domain-independent: every piece is computed by the planner itself from the action
   model, not hand-written per domain (see (b) below). It is the default on domains too large for (a).
3. The **learned** estimator (c) is later work, once (a) has produced a dataset of solves.

**Interface.** All three sit behind one interface, so the planner does not know which is in use:

| call | returns |
|---|---|
| `dV_bar(ŝ_u)` | $\overline{\Delta V}(\hat s_u)$, [Eq 6.2](#eq-6-2), at a possibly mid-action state ([Eq 4.4](#eq-4-4)) |
| `dV_along(ŝ, k, t_1)` | $\Delta V_k(\hat s_u)$ for $u \in [t, t_1]$ on a wait, as a piecewise-linear function of $u$ (see Evaluating along a step) |
| `W(ŝ, a)` | the pairwise waiting term $W_a$, [Eq 8.7](#eq-8-7); $0$ for waits |
| `end_term(ŝ_g)` | $V_{\text{AP}}^\pi(\hat s_g)$, [Eq 8.4](#eq-8-4) |
| `includes_knock_on` | whether `dV_bar` already includes the knock-on delay; if not, the planner adds $K_a$ ([Eq 8.10](#eq-8-10)) |
| `lower_bound(ŝ_u, k)` | a value the estimator's $\Delta V_k$ is guaranteed not to fall below ([Eq 8.13](#eq-8-13)) |

**Safety clamp.** The admissible heuristic ([§8.4](#sec-8-4)) and time dominance ([Eq 8.12](#eq-8-12)) both need the
interruption charge to be at least the wait for the robot, $\overline{\Delta V}(\hat s_u) \ge \text{rem}(\hat s_u)$,
where <a id="eq-8-13"></a>

$$
\text{rem}(\hat s_u) = \begin{cases} t + b_a - u & \text{if } \text{free} \notin F_u, \\ 0 & \text{if the robot is free,} \end{cases}
\qquad
\Delta V_k(\hat s_u) \;\ge\; \text{rem}(\hat s_u) + \text{floor}_k. \tag{8.13}
$$

$\text{rem}$ is read from the pending $\text{free}$ effect ([Eq 4.4](#eq-4-4)). The inequality holds for the exact
$\Delta V_k$: the request cannot be served until the robot is free, serving takes at least $\text{floor}_k$, and the
knock-on delay is never negative ([§6.1](#sec-6-1)). As a safety net against any estimator that breaks it, `dV_bar`
clamps each type's estimate from below **before** averaging over the mix:

$$
\overline{\Delta V}(\hat s_u) = \sum_k P_k(u)\, \max\big(\widehat{\Delta V}_k(\hat s_u),\; \text{lower\_bound}(\hat s_u, k)\big),
$$

where $\widehat{\Delta V}_k$ is the estimator's raw value. `lower_bound` is $\text{rem} + \text{floor}_k$ for the exact
and learned estimators, and $\text{rem}$ for the closed form, whose Eq 8.8 subtracts $\text{floor}_k$ as a constant
shift. Since the true value satisfies the bound, the clamp only moves an estimate toward it. It never binds for the
exact estimator, and it never binds for the learned one built as in (c); it is there for estimators that do not have
the guarantee built in. `end_term` uses the same clamp with $\text{rem} = 0$.

**Evaluating along a step** (decided 2026-12-15, revised 2026-12-16). Within an action the fluents change only when
a pending effect fires, so the integral in Eqs 8.6 and 8.6a is split at those times into **pieces**. On each piece:

- the wait for the robot, $\text{rem} = t + b_a - u$, is integrated exactly;
- $\lambda_0$ and $P_k$ are piecewise constant ([§3.2](#sec-3-2)) and are integrated exactly over their own pieces;
- **while the robot is busy** (a piece that ends by the time it is free), the rest of $\Delta V_k$ is constant, so one
  evaluation, at the start, is exact. Before the robot is free no plan can act, so $\hat s_u$ and $\hat s_{u'}$ in the
  same piece have the same plans, and every open task finishes after the piece. Both solves of Eq 6.1 then fall by
  the same plan-independent amount, the lateness that accrues between $u$ and $u'$, and the request itself waits
  $u' - u$ less, which is $\text{rem}$'s share. Every piece of an action is of this kind;
- **on a wait** (the robot free), $\Delta V_k$ bends where an open task's slack runs out or the best plan changes
  (below). The estimator returns $\Delta V_k$ along the piece as a piecewise-linear function of $u$ (`dV_along`),
  which is clamped and integrated exactly. The exact estimator computes it by Eisner–Severance with plan replay;
  an estimator without plans samples it adaptively (both below).

*Why not evaluate it once per piece.* The fluents are fixed within a piece, but the clock is not: open tasks come
closer to their due times, and an exact $\Delta V$ includes the knock-on delay ([§6.1](#sec-6-1)), which grows as
slack runs out. So $\Delta V$ can change within a piece in which nothing fires. In E4's oven plan
(`docs/worked_examples.md`) the robot waits 15 minutes for the bake with the order due at 26. A request before 24 is
helped before the bake ends and costs 1.75; after 24, helping delays the serve of an order that is already late, and
the cost rises until, at 25.625, it is better to serve first:

![Delta V along E4's oven wait: flat at 1.75 until 24, then rising to 3.375 at 25.625 and falling to 3.25 at 25.75; evaluated once per piece it stays at 1.75](figures/dv_within_a_piece.svg)

Evaluated once at the start of the piece, $\Delta V$ is 1.75 throughout and the plan is under-priced by
$1.52\,\lambda$: exactly the requests that would collide with the late serve. `iaap-dev` evaluated its per-request
cost once per step (Simpson's rule in time only for the rates): its analytic cost did not depend on the clock, and the
knock-on delay was a separate per-step term, as $K_a$ is for the closed form here ([Eq 8.10](#eq-8-10)). The closed
form may likewise use one evaluation per piece.

**The exact estimator on a wait: Eisner–Severance with plan replay** (decided 2026-12-16). Each $V_0^*$ in Eq 6.1 is
the least, over plans, of a plan's cost, and along a wait a plan's cost needs no search:

- **Replay.** A plan's actions are replayed from $\hat s_u$ in order, each started as soon as the robot is free and
  its preconditions hold (otherwise the robot waits for the next pending effect). Without arrivals a wait helps only
  by letting an effect fire, so at the point where a plan was found its replay costs exactly $V_0^*$; elsewhere it
  costs at least $V_0^*$. Its actions are valid throughout the piece, since the fluents are the same and every
  pending effect is still to come. A replay takes about 45 µs against about 3 ms for a solve (pancakes).
- **Shape.** Count each open task's lateness from its due time rather than from $u$: the part before $u$ is the same
  for every plan, and the request adds none, so it cancels in Eq 6.1. Every completion time is then a maximum of
  terms $u + c$ and $e + c'$ for fixed event times $e$, so a plan's cost is **convex** and piecewise linear in $u$. A
  convex function that equals its chord at an inner point is the chord, so the adaptive rule below is exact on it,
  using replays only.

For each of the two values in Eq 6.1 on a piece $[t_0, t_1)$:

1. Solve at both ends ($t_1$ as the left limit, with the effect due then still pending) and replay the plans found.
2. The envelope is the least of the replayed costs. Wherever the best plan in it changes, solve once: if that finds a
   cheaper plan, add it and repeat; otherwise the change stands.
3. Subtract the two envelopes, average over the type's specific requests, clamp, and integrate exactly.

This is the Eisner–Severance method of parametric optimization (Eisner and Severance 1976; surveyed by Nemesch et al.
2025, arXiv:2501.11544), with the solver as its oracle and the replay giving each plan's own bends exactly; its number
of solves grows with the number of breakpoints only. Eisner–Severance is exact when the optimal value is concave in the
parameter, as it is when every solution's cost is linear in it. Here a plan's cost can itself bend (the rise at 24 in
E4 is a bend of one plan), so one gap remains: a plan that is best only strictly between two points the method
checked, and that none of its solves finds. On E4's oven wait it takes 3 solves with the request (both ends and the
change at 25.625) and 2 without; the adaptive rule took 65 evaluations, each one solve per value.

**Adaptive sampling** (estimators without plans, and replayed costs). A function is evaluated at the ends of an
interval, its middle and its quarter points; if the three inner values lie on the line through the ends (to
$10^{-6}$), that line is accepted, otherwise the interval is halved and each half is treated the same way. (The
quarter points catch a bend that happens to leave the middle on the line.) When the line through the left end and
the first quarter point meets the line through the third quarter point and the right end between the quarter points,
the half holding that meeting point is also cut at its middle and at that point, so a single kink is found at once
rather than by halving towards it to $10^{-6}$; every part still passes the same line test, and no part is wider than
plain halving would make it. The rule is exact on convex and concave functions, and on others can miss only a bump
that rises and falls between its samples.

**Caching.** $V_0^*$ depends on the clock only through due times and pending effects. Results can therefore be cached
on the fluents, the pending effects relative to $t$, and the open tasks with due times relative to $t$. The baseline
$V_0^*(\hat s)$ is shared across request types.

**(a) Exact.** Solve both deterministic problems for each request type wherever Eq 6.2 is needed (the baseline solve
$V_0^*(\hat s)$ is shared across types). This is correct by definition but too expensive inside a search except on
small domains. Its main use is to validate the other two, and to produce training labels for (c).

**(b) Closed form (analytic).** Add up the pieces of a request's cost, assuming the request is served as soon as $a$
ends, and average over the type mix: <a id="eq-8-8"></a>

$$
\overline{\Delta V}(\hat s_u) \approx \sum_k P_k \Big[
\underbrace{(t + b_a - u)}_{\text{wait: rest of } a}
+ \underbrace{V_0^*\big((s', \varnothing) + \tau_k\big) - \text{floor}_k}_{\text{extra service from where } a \text{ ends}}
+ \underbrace{\text{back}(s')}_{\text{walk back to the work}}
\Big], \tag{8.8}
$$

where $s' = \text{step}(s, a)$ is the world state when $a$ ends and $\tau_k = (g_k, u, u)$. $V_0^*((s', \varnothing) + \tau_k)$ is
the time to serve the request alone from where $a$ ends, the same quantity End-AP charges at its end state
([Eq 8.2](#eq-8-2)). The floor <a id="eq-8-9"></a>

$$
\text{floor}_k = \min_{s''} V_0^*\big((s'', \varnothing) + \tau_k\big), \tag{8.9}
$$

minimized over world states $s''$ with the robot free, is the best-case service time: a constant per type, so
subtracting it changes no plan's ranking. It is computed from the action model: the goal cannot hold before an
action that adds each of its fluents has run up to that effect, so $\text{floor}_k$ is, over the goal's fluents, the
largest of the smallest such delays (averaged over the type's specific requests). This is Eq 8.9 whenever some state
lets an achieving action start at once (water in hand at the seat), and a lower bound otherwise, which keeps
Eq 8.13 valid. The first two terms approximate the request's own lateness
([§6.1](#sec-6-1)) and $\text{back}(s')$ the knock-on delay. The integral in Eq 8.6 is evaluated piecewise as above,
with one evaluation of the rest per piece (its knock-on delay is $K_a$, not part of the per-request cost).

*Domain-independent pieces.* The `iaap-dev` code computed these pieces with hand-written routes per request type.
Here the planner computes them from the action model instead:

- $V_0^*((s', \varnothing) + \tau_k)$ is a single-goal solve from $s' \oplus A_k(s')$ with nothing else open: a small problem, cached on the
  fluents goal $g_k$ depends on;
- $\text{floor}_k$ is computed once per type (Eq 8.9);
- $\text{back}(s')$ is the time to return, after serving, to the robot's location in $s'$ (where it was when $a$
  ended): a single-goal solve, from the state where serving ends, with goal the robot's location fluent in $s'$
  (such as `at robot counter`);
- $\underline{C}_j$ and $\sigma_j$ ([Eq 8.11](#eq-8-11)) come from the relaxed temporal planning graph the heuristic
  already builds ([§8.4](#sec-8-4)).

The closed form's knock-on term is crude, so it comes with a correction.

**$K_a$: serving requests delays the plan.** Each request that arrives during $a$ is served when $a$ ends, which takes
the robot away from the open tasks for, on average,

$$
\bar\delta = \sum_k P_k\, V_0^*\big((s', \varnothing) + \tau_k\big) + \text{back}(s')
$$

minutes: the mean service time from $s' = \text{step}(s, a)$ plus the walk back (both as in [Eq 8.8](#eq-8-8)). With $m$
requests the open tasks are pushed back by $m\bar\delta$, and the expected extra lateness is <a id="eq-8-10"></a>

$$
K_a = \mathbb{E}_{m \sim \text{Pois}(\Lambda_0(t,\, t + b_a))}\Big[\sum_{j \in O'} \Delta L_j(m \bar\delta)\Big], \tag{8.10}
$$

where $O' = O \setminus \text{done}$ is the set of tasks still open when $a$ ends and $\Delta L_j(D)$ is how much task
$j$'s lateness $L_j$ ([Def 3.2](#def-3-2)) grows if work on it is pushed back by $D$ minutes: <a id="eq-8-11"></a>

$$
\Delta L_j(D) = \max\big(0,\; \underline{C}_j + \max(0,\, D - \sigma_j) - d_j\big) - \max\big(0,\; \underline{C}_j - d_j\big). \tag{8.11}
$$

Here $\underline{C}_j$ is the earliest task $j$ could finish from $\hat s' = (s', O')$ (as in [§8.4](#sec-8-4)), and
$\sigma_j$ is the idle time already on $j$'s fastest path: time the robot would spend waiting for a pending effect in
$Q'$, such as the oven preheating. A delay shorter than $\sigma_j$ costs nothing, since the robot serves requests while
it would have waited anyway. The first term is $L_j$ with the delay, the second $L_j$ without it. *Example:* one
request takes $\bar\delta = 3$ minutes and an order's earliest finish is 2 minutes from now. If it is due in 10
minutes, $\Delta L_j(3) = 0$; due in 4, it is 1; already 1 minute late, it is 3; due in 4 but with 2 minutes of preheat
on its path ($\sigma_j = 2$), it is 0. Both come from the relaxed temporal planning graph (the `iaap-dev` code took them from
the hand-written `fastest`).

$K_a$ belongs to the closed form only. An exact or learned $\overline{\Delta V}$ already includes the knock-on delay, so
adding $K_a$ to it would count the delay twice.

Where the closed form errs:

| approximation | effect |
|---|---|
| the request is served right after $a$ | overestimates when the best plan would finish urgent work first |
| knock-on delay is the walk back only | underestimates when serving pushes a chore past its deadline ($K_a$ corrects this) |
| service and walk back are single-goal solves | exact for the request alone; ignores how serving and the open tasks could share work |
| $\underline{C}_j$ and $\sigma_j$ from the relaxed graph | optimistic finish times, so $K_a$ underestimates the knock-on delay |
| one evaluation per piece | accurate unless the cost bends within a piece (near a deadline, which $K_a$ covers) |

**(c) Learned.** Train a model $\Delta V_\theta(\hat s, \tau_j) \approx V_0^*(\hat s + \tau_j) - V_0^*(\hat s)$, the
marginal cost of a hypothetical task $\tau_j$ (Eq 6.1 for one specific goal), on labels from (a). The model builds the
lower bound of Eq 8.13 in, and learns only what lies above it: <a id="eq-8-14"></a>

$$
\Delta V_\theta(\hat s, \tau_j) = \text{rem}(\hat s) + \text{floor}_j + \text{softplus}\big(r_\theta(\hat s, \tau_j)\big), \tag{8.14}
$$

where $\text{floor}_j$ is the floor of Eq 8.9 for goal $g_j$ and $r_\theta$ is the network's output. The softplus,
$\log(1 + e^{x})$, is never negative, so $\Delta V_\theta$ never falls below the bound and the clamp above never binds.
The network has an easier job, too: the wait for the robot is given exactly, and it learns only the extra service time
and the knock-on delay. Labels for $r_\theta$ are the exact $\Delta V$ minus $\text{rem} + \text{floor}_j$, which are
never negative when the solves are optimal. The input is the
symbolic environment, the current commitment, the open tasks' goals and relative due times, and the hypothetical
task. Since a request made during an action joins when it ends ([Def 6.2](#def-6-2), During an action),
$\Delta V_k(\hat s_u) = \text{rem}(\hat s_u) + \Delta V_k(\hat s \text{ at } t_{\text{free}})$ exactly, so $r_\theta$
is given the state at $t_{\text{free}}$, with the robot free and the items that would serve the request removed
(decided 2026-12-17): the commitment reaches it only through the pending effects that remain. End-AP's per-request cost is the same difference at an empty state ($V_0^*((s, \varnothing)) = 0$), so one
estimator serves both End-AP and CTAP. The rates stay outside the estimator, so changing how often requests come does
not require retraining. A label is exact only when both solves are optimal; infeasible or budget-limited solves must
be tracked, not silently treated as ground truth.

### <a id="sec-8-6"></a>8.6 Execution and simulation

**In words.** The robot plans, executes one step, and decides again when it is free, replanning only when something
new has happened. The same loop runs every planner, so they differ only in their objectives.

<a id="def-8-1"></a>**Def 8.1 (Execution loop).** At each decision epoch $t$, with system state $\hat s$:

1. **What the robot knows.** A request that arrives or a routine that is released during an action joins $O$ when
   the action ends, and a request's arrival fluents are added to the world state then ([Def 4.5](#def-4-5)); the robot cannot preempt, so seeing it earlier would change nothing. During a wait it joins at
   once and ends the wait ([Def 4.3](#def-4-3)). An arrival exactly at an epoch counts as before the decision.
2. **Replan or reuse.** If nothing arrived and no routine was released since the last epoch, the robot follows the
   rest of its current plan. Otherwise it searches again from $\hat s$, for **every** open task (no cap on the number
   of goals). Reuse is sound: the model is deterministic, the step costs depend only on the state a step starts from
   ([§8.4](#sec-8-4)), and the end term only on the end state, so the rest of an optimal plan is optimal from the
   state it reaches. With a bounded-suboptimal or budget-limited search, reuse keeps the earlier plan instead of
   searching again; it saves time but gives up whatever a fresh search would have found.
3. **Budget and fallback.** If a search exhausts its budget, the robot executes the first step of the best partial
   plan found (the open node with the lowest $f$). Every such case is recorded and reported with the results as an
   approximation failure.
4. **Planning time.** In simulation the clock is frozen while the planner searches; CPU time is recorded per
   decision.
5. **Preparation and idling.** Before the next step, the robot may first run preparation recipes
   ([§8.7](#sec-8-7)): any number when nothing is open, one when the plan has tasks that can absorb the delay. With nothing open and nothing left to prepare, it waits until a request
   arrives, a routine is released or a pending effect fires.

<a id="def-8-2"></a>**Def 8.2 (Episode end and safety cap).** An episode ends at $T_{\text{end}}$ ([§2](#sec-2)).
The simulator also stops at a safety cap $H = E + \text{overtime}$ (a bug, a planner that never finishes, a task that
cannot be done). Tasks open at $H$ are charged the **cost to finish**, <a id="eq-8-15"></a>

$$
R(\hat s_H) = V_0^*(\hat s_H), \tag{8.15}
$$

the lateness they would still accrue under the best plan that completes them. Since nothing arrives after $E$, an
exact planner would incur exactly this, so $R$ stands in for the rest of the episode. The overtime is long enough
that the cap is rarely reached; runs that reach it are counted and reported, with the share of $R$ in their cost.
(The `iaap-dev` code instead charged lateness only up to the cap.)

**Sampling arrivals.** Each episode's requests are drawn from its seed before any planner runs and shared by all
planners (common random numbers): draw the arrival times from the total stream $\lambda_0$, then each request's type
from $P_k$ at its time, and its specific goal from the type's distribution ([Def 4.5](#def-4-5)).

### <a id="sec-8-7"></a>8.7 Preparation

**In words.** Preparing for requests that have not come yet is chosen outside the search, as in `iaap-dev`: the
domain lists a few short recipes, and a greedy policy adds the one that helps most, until none helps. The
search plans only the open tasks ([Eq 8.6b](#eq-8-6b)).

<a id="def-8-3"></a>**Def 8.3 (Preparation recipes).** The domain lists **candidate recipes**, each a short fixed
recipe of actions that is either applicable in a state or not: "set a glass out at $p$'s seat" (go to the counter,
fill a glass, carry it to the seat, set it down, return), "preheat the oven", "go and wait at place $\ell$". Some
operators are **preparation-only** (filling a glass that nobody has asked for, setting it out): the recipes use
them and the search never offers them, so the search serves a request only once it is made.

<a id="def-8-4"></a>**Def 8.4 (Preparation policy).** From a state $\hat s$ at time $t$, a recipe $m$ takes the robot
to $\hat s'_m$ at $t'_m$. Its **gain** is what the end term saves, less what the requests that arrive while it runs
cost: <a id="eq-8-16"></a>

$$
G(m) = \Big[\int_t^{t'_m} \lambda_0(u)\, \overline{\Delta V}(\hat s_u)\, du + V_{\text{AP}}(\hat s \text{ at } t'_m)\Big]
- \Big[\sum_{a \in m} \Big(\int_a \lambda_0\, \overline{\Delta V} + W_a\Big) + V_{\text{AP}}(\hat s'_m)\Big]. \tag{8.16}
$$

The first bracket is the robot staying free (Eq 8.6a) for the same time, then stopping; the second is running the
recipe (Eq 8.6), then stopping. The policy adds the recipe with the largest gain, if that gain is positive, and
repeats from $\hat s'_m$; on a tie at 0 the robot does nothing. There is no minimum gain (decided 2026-12-12): gains
are deterministic expected lateness, with no sampling noise to filter, and a threshold would only make the robot less
eager to prepare without removing the approximations' bias. It runs at every decision epoch, in one of two cases:

1. **Nothing open** (the plan is empty): recipes are added greedily by $G(m)$, as above.
2. **Tasks open** (revised 2026-12-17): before the plan's next step, at most one recipe that sets something out (not
   one that only moves the robot: where the robot goes while tasks are open is the plan's choice), if its gain still
   beats the lateness its delay adds to the open tasks, <a id="eq-8-17"></a>

$$
G_O(m) = G(m) - \Big[L(m) + L(\pi \mid \hat s'_m) - L(\pi \mid \hat s)\Big] > 0, 	ag{8.17}
$$

   where $L(m)$ is the open tasks' lateness while the recipe runs and $L(\pi \mid \hat s)$ their lateness when the
   plan's actions are replayed from $\hat s$, each as soon as the robot is free and its preconditions hold (§8.5).
   Every recipe ends where it started, so the plan can be replayed after it. The plan is then searched again. When
   the plan's next step is a wait (the bake) and the recipe ends before the wait would, the delay costs nothing and
   $G_O = G$; a recipe that outlasts the wait pays for the delay instead of being ruled out.

**Running the chosen recipes** (decided 2026-12-17). The robot runs a chosen recipe to its end before the planner is
asked again, unless a request arrives or a routine is released, which interrupts it: the planner then sees the new
state. A recipe cut short at every epoch would leave, for example, a filled glass in hand, and the same recipe would
be chosen again and again.

This is deliberately not left to CTAP's own pricing. Inside a plan, a request that a prepared item would serve is
priced as if the item were absent ([Def 6.2](#def-6-2)), so a glass set out before the griddle lowers no
$\overline{\Delta V}$ during the plan: CTAP's objective cannot see what preparation is worth, by design. Its value is
counted once, by the end term in $G(m)$, for every planner alike.

**Safety cap.** The policy stops after $n_{\text{prep}}$ recipes per decision (default 10). Recipes that set out
items run out by themselves (one glass per seat), but recipes that only move the robot could in principle cycle:
to first order a cycle would need the end term to drop below itself, but the one-service end term and the item
credits do not rule it out exactly. Like the safety cap $H$ ([Def 8.2](#def-8-2)), every time the cap is reached is
counted and reported; if it never is, it changes nothing.

**Shared by default.** Both cases score recipes with the same objective for every planner except myopic, which
does not prepare: End-AP's end term with Eqs 8.16 and 8.17, so differences between planners come from how they plan
the open tasks (and so how much delay their plans can absorb), not from how they prepare. A planner may be run with
its own objective instead, and the choice is reported.

**Why it is safe.** The recipes are few and short, and each is priced once by its gain, so the errors of first-order
pricing and of the one-service end term ([§9](#sec-9), assumption 8) can bias which recipe is picked but cannot grow
into a plan that wanders. The price is that preparation is greedy over a fixed list, not optimized with the task plan
(a glass now or in a later wait is decided one epoch at a time), and Eq 8.17 is first order: requests during the
recipe are priced by Eq 8.16 as if they did not also queue behind the open tasks.

---

## <a id="sec-9"></a>9. Assumptions to state in a paper

1. **A-PPP (one Poisson stream).** Requests arrive as a single Poisson process with a known, possibly time-varying,
   total rate $\lambda_0(t)$, and each request's type is drawn independently from a known mix $P_k(t)$
   ([Def 3.3](#def-3-3)). Equivalently, one independent Poisson stream per type. Misspecification, where the
   planner's rate or mix differs from the true one, can be studied by substituting believed values in the planner's
   objective (Eqs 8.2–8.11) while arrivals and evaluation keep the true ones.
2. **No preemption.** The robot finishes its current action before serving a request.
3. **Unconditional effects.** Effects scheduled by an action fire regardless of what the robot does next (the oven
   finishes baking).
4. **Equal weights.** A minute of a chore's lateness costs the same as a minute of a person's wait. (The `iaap-dev`
   experiments did weight tasks, a request and a food or care chore at 2 per second and housework at 1, so results
   from that code are a weighted variant of this framework.)
5. **Rare arrivals.** $\Lambda_a \ll 1$ per action, so first order is accurate ([§7](#sec-7)).
6. **Unanticipated routines.** The planner does not anticipate routine releases. Rates describe requests only.
7. **Deterministic, time-homogeneous actions.** Action durations and effects are known, deterministic, unconditional
   and independent of the clock ([Def 4.5](#def-4-5)).
8. **One service after the plan.** Requests after the plan are priced at the end state (the first) and at the state
   one service and a return later (the rest), not along the whole sequence of services that would follow
   ([Eq 8.2a](#eq-8-2a)). Waits end only at events ([Def 4.3](#def-4-3)), so no single wait spans many arrivals.
   This is exact only if at most one unit of used-up preparation is left outside prepared items (in pancakes: the
   glass in hand); a stock of them would be credited to every later request. Domains are written so: in pancakes a
   glass can be set down only at a seat, where it is a prepared item ([Eq 8.2b](#eq-8-2b)).
9. **Greedy preparation.** Preparation for requests not yet made is chosen greedily from recipes the domain lists
   ([§8.7](#sec-8-7)), not optimized jointly with the task plan; the search plans only the open tasks and serves a
   request only once it is made.
10. **Plans end before the arrival window closes** (decided 2026-12-15). The heuristic's waiting term
   ([§8.4](#sec-8-4)) charges every action $\tfrac12\lambda_0^{\min} b_a^2$ with $\lambda_0^{\min}$ taken over
   $[t, E)$, but an action that starts at or after $E$ meets no requests. So $h$ is admissible only for plans whose
   actions start before $E$. A plan that runs past $E$ may be over-estimated by up to
   $\tfrac12\lambda_0^{\min} b_a^2$ per action after $E$, so near the end of an episode the search may return a
   slightly worse plan. The alternative, $h$ = unavoidable lateness alone, is always admissible but weaker; the two
   are to be compared once the planners run ([§10](#sec-10)).

**Evaluation protocol.** Every method runs on the same realized task sequences (common random numbers,
[§8.6](#sec-8-6)) under the same execution loop ([Def 8.1](#def-8-1)) and is scored by total lateness. Ties
are broken by the same tie-break for every method, the time tasks spend open ([Eq 8.0](#eq-8-0)). Objectives are validated first with exact
planning on small domains, and only then with learned approximations on larger ones.

---

## <a id="sec-10"></a>10. Open implementation tasks

- **Estimator validation.** The choice is made ([§8.5](#sec-8-5): exact first, domain-independent closed form as
  the scalable default, learned later). Still to do: measure the closed form against exact $\overline{\Delta V}$ on
  small domains, and decide what "too large for exact" means (a per-step time budget).
- **Learned estimator** ([§8.5](#sec-8-5)(c), Eq 8.14). The plumbing exists (2026-12-17): datasets of states labelled
  by exact solves, the estimator around a model loaded by import path, offline and closed-loop evaluation
  (`docs/learned_estimator.md`). The model itself is being built by a collaborator. Evaluating $\Delta V$ along a wait
  samples one point at a time, which may be too slow for a network; batching along a wait is the likely next step.
- **Preparation's end term with tasks open** (deferred 2026-12-17). Eq 8.17's $G(m)$ takes the end term right after
  the recipe, with the open tasks still open, so a request is credited as if it would queue behind them. Measured in
  one-person pancakes, $G$ for a glass grows from 1.63 to 4.44 to 6.36 as the open order's due time tightens from 30
  to 14 to 12 minutes, which likely overstates preparation under deadline pressure. A candidate fix: take the end
  term where the plan ends, after replaying it.
- **Heuristic.** [§8.4](#sec-8-4) uses a domain-independent heuristic (relaxed temporal reachability for lateness
  plus LM-cut with costs $\lambda_0^{\min} b_a^2 / 2$ for waiting), inside focal search that defaults to A\*. Deferred:
  train a learned $h_\theta$ as the secondary ordering once the exact estimator has produced a dataset, and choose
  $\epsilon$.
  Also compare the heuristic with and without its waiting term once the planners run (assumption 10 of [§9](#sec-9)):
  expansions, search time, and how often a plan's cost differs near the end of the window.
- **Cost of $\overline{\Delta V}$.** Measured (2026-12-16), with the busy-piece rule and Eisner–Severance with plan
  replay on waits ([§8.5](#sec-8-5)): exact CTAP decides in 0.11 s in the one-location kitchen (135 solves) and in
  4.6 s in pancakes with one person (1,280 solves, 485 generated nodes). Full pancakes (two people, one order open)
  takes about 215 s (21,700 solves, 6,910 generated nodes, about 3 solves and 31 ms per node; End-AP takes 0.3 s).
  The search now spends its time in nested solves on its many nodes rather than in sampling, so the first comparison
  runs exact CTAP on the kitchen and one-person pancakes; full pancakes needs faster solves or the closed form (b).
- **Used-up preparation inside the search.** Preparation is chosen outside the search ([§8.7](#sec-8-7)) because
  first-order pricing of requests during a plan credits one spare glass to all of them. Pricing it soundly inside the
  search (declaring what gets used up and crediting each unit once, or valuing requests with End-AP values in
  Eq 6.1) is left for later, with an exact search on small domains as its test.
