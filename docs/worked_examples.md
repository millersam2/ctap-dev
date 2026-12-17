# Worked examples: hand-derived solutions

Each example is small enough to solve by hand. It gives the setting, a derivation of every cost term from the
framework (`docs/theoretical_framework.md`), and the exact numbers the code must reproduce.

**Procedure.**
1. The derivation is written before the code it checks.
2. You review it by hand.
3. `uv run ctap explain <example>` prints the code's breakdown, which you compare line by line.
4. Once you have signed off, `tests/test_worked_examples.py` pins the numbers.

Never change a pinned number to make a test pass: find out which side is wrong.

All times are in minutes.

| example | checks | gates | status |
|---|---|---|---|
| E1 | waits within one action (Eq 5.7), the step cost of open tasks (Eq 5.6) | M3 | signed off 2026-12-12; pinned |
| E2 | the marginal cost of one request, $\Delta V_k$ (Eq 6.1) | M5 | signed off 2026-12-12; pinned |
| E3 | the admissible heuristic (§8.4) | M4 | signed off 2026-12-12; pinned |
| E4 | griddle vs oven: CTAP's switch rate; End-AP and myopic keep the griddle | M6 | awaiting review |
| E5 | the preparation policy (§8.7), pancakes: nothing open, which recipes it adds | M6 | awaiting review |
| E6 | one scripted episode through the execution loop (Def 8.1) | M6 | awaiting review |

---

## E1. One action's step cost

**Setting.**
- The robot starts an action $a$ at $t = 0$ with busy time $b_a = 7$.
- One routine $\tau_1 = (g_1, r_1 = 0, d_1 = 3)$ is open. $a$ does not complete it.
- Requests arrive at rate $\lambda_0$.

**(a) Open tasks: the deterministic part (Eq 5.6).** $\ell(O, u) = \mathbb{1}[u > 3]$ for the one open task, so

$$
c(\hat s, a) = \int_0^7 \mathbb{1}[u > 3]\, du = 4.
$$

**(b) Requests arriving during $a$, constant rate $\lambda_0 = 0.06$ (Eq 5.7).**

$$
\int_0^7 0.06\,(7 - u)\, du = 0.06 \cdot \frac{7^2}{2} = 1.47.
$$

Check against the units paragraph under Eq 5.7: a request arriving at $u = 5$ waits $7 - 5 = 2$ minutes.

**(c) The same, with a piecewise-constant rate.** $\lambda_0 = 0.06$ on $[0, 4)$ and $0.12$ on $[4, \infty)$:

$$
\int_0^4 0.06\,(7 - u)\, du + \int_4^7 0.12\,(7 - u)\, du
= 0.06\Big[7u - \tfrac{u^2}{2}\Big]_0^4 + 0.12 \cdot \tfrac{(7-4)^2}{2}
= 0.06 \cdot 20 + 0.12 \cdot 4.5 = 1.20 + 0.54 = 1.74.
$$

**(d) Expected step cost (Eq 5.6) = (a) + (b).** With the constant rate: $4 + 1.47 = 5.47$. With the piecewise
rate: $4 + 1.74 = 5.74$.

| quantity | value |
|---|---|
| $c(\hat s, a)$ | 4 |
| waits, constant rate | 1.47 |
| waits, piecewise rate | 1.74 |
| expected step cost, constant / piecewise | 5.47 / 5.74 |

---

## E2. The marginal cost of one request (§6.1)

**Setting.**
- The robot is free at $t = 0$ at the counter.
- One open routine, the pancake order $\tau_1 = (\text{plated}, 0, d_1 = 4)$. The action `finish` (busy 2) completes
  it.
- A type-$k$ (water) request arrives now: $\tau_k = (\text{has-water}, 0, 0)$. The action `serve-water` (busy 3)
  completes it and leaves the robot back at the counter.
- No other actions matter. Waiting only delays both tasks, so it never helps.

**Without the request.** $V_0^*(\hat s)$: do `finish`; the order is done at 2, before its due time 4.

$$
V_0^*(\hat s) = 0.
$$

**With the request.** $V_0^*(\hat s + \tau_k)$ is the better of two orders:

| plan | order done | order lateness | water done | water lateness | total |
|---|---|---|---|---|---|
| water, then finish | 5 | $5 - 4 = 1$ | 3 | $3 - 0 = 3$ | **4** |
| finish, then water | 2 | 0 | 5 | $5 - 0 = 5$ | 5 |

$$
V_0^*(\hat s + \tau_k) = 4, \qquad \Delta V_k(\hat s) = 4 - 0 = 4 \quad (\text{Eq 6.1}).
$$

The best plan serves the water first. Split by §6.1: the request's own lateness is 3, and the knock-on delay is 1 (the
order finishes 1 minute late).

**Lower bound (Eq 8.13).**
- The robot is free, so $\text{rem} = 0$.
- $\text{floor}_k = 3$: `serve-water` is the only way to serve, from any state.
- So $\Delta V_k = 4 \ge 0 + 3$, and the clamp does not bind.

| quantity | value |
|---|---|
| $V_0^*(\hat s)$ | 0 |
| $V_0^*(\hat s + \tau_k)$ | 4 |
| $\Delta V_k(\hat s)$ | 4 |
| first move of the best plan with the request | `serve-water` |
| $\text{floor}_k$, lower bound | 3, 3 |

---

## E3. The admissible heuristic (§8.4)

**Setting.**
- At $t = 0$ the robot is free. One open order is due at $d_1 = 3$.
- It can be cooked two ways:
  - `griddle`: busy 5, and the order is cooked when it ends, at 5;
  - `start-oven`: busy 1, and the order is cooked 25 minutes later, at 26.
- The rate is constant, $\lambda_0 = 0.06$, so $\lambda_0^{\min} = 0.06$.

**Unavoidable lateness.** In the relaxed temporal planning graph the order is first cooked at
$\underline{C}_1 = \min(5, 26) = 5$, so

$$
\max\big(0,\ \underline{C}_1 - \max(d_1, t)\big) = \max(0,\ 5 - 3) = 2.
$$

**Unavoidable waiting (LM-cut).** Action costs are $c(a) = \tfrac12 \lambda_0^{\min} b_a^2$:

| action | $b_a$ | $c(a)$ |
|---|---|---|
| `griddle` | 5 | $0.06 \cdot 25 / 2 = 0.75$ |
| `start-oven` | 1 | $0.06 \cdot 1 / 2 = 0.03$ |

The only landmark is {`griddle`, `start-oven`}: every plan uses one of them. LM-cut charges the cheaper one, 0.03.

$$
h(\hat s) = 2 + 0.03 = 2.03.
$$

**Why it's a lower bound here.**
- The griddle plan costs at least $2 + 0.75 = 2.75$.
- The oven plan costs at least $(26 - 3) + 0.03 = 23.03$.
- Both are $\ge 2.03$. Each term of $h$ takes its own best case: lateness from the griddle, waiting from the oven.

| quantity | value |
|---|---|
| $\underline{C}_1$ | 5 |
| unavoidable lateness | 2 |
| LM-cut | 0.03 |
| $h(\hat s)$ | 2.03 |

---

## The one-location kitchen (used by E4 and E6)

Everything happens at the counter, so there are no moves and nothing to prepare: a request's cost depends only on
how long the robot is busy and on the order. Busy times are the pancake domain's, with plating, carrying and serving
folded into one `serve`.

| action | busy | effect |
|---|---|---|
| `mix` | 2 | batter |
| `griddle` | 8 | cooked when it ends |
| `start-oven` | 0.25 | oven hot 10.25 after it starts |
| `load-oven` (needs the oven hot) | 0.5 | cooked 15.5 after it starts; the robot is free while it bakes |
| `serve` (needs cooked) | 1.5 | the order is done |
| `help-i` | 1.75 | serves request level $i$ (Def 4.5 item 4) |

- **Requests.** One type, "help". The $i$-th request open at once adds `calling-i` ($L = 2$) and is done when it is
  gone; `help-i` needs `calling-i` and not `calling-(i+1)` (the highest open level first). No prepared items.
- **Order.** One routine $o = (\text{served}, r = 0, d = 26)$. Arrival window $E = 90$, constant rate $\lambda$.
- **Floor** (Eq 8.9): $\text{floor} = 1.75$ from every state, so $\bar s = 1.75$ in $W_a$ (Eq 8.7).
- **End term** (Eq 8.4): the robot ends at the counter, free, with nothing to prepare, so $c_1 = c_2 = 1.75$ and
  $V_{\text{AP}} = 1.75\,\Lambda_0(T_\pi, E)$.

---

## E4. Griddle vs oven: where CTAP switches (one-location kitchen)

**The two plans.** Waits end at events (Def 4.3): the oven getting hot (10.25) and the bake finishing (25.75).

| plan | steps | order done | lateness ($d = 26$) | open time (Eq 8.0) |
|---|---|---|---|---|
| griddle G | `mix` [0, 2], `griddle` [2, 10], `serve` [10, 11.5] | 11.5 | 0 | 11.5 |
| oven O | `start-oven` [0, 0.25], `mix` [0.25, 2.25], wait to 10.25, `load-oven` [10.25, 10.75], wait to 25.75, `serve` [25.75, 27.25] | 27.25 | 1.25 | 27.25 |

**$\Delta V(u)$ along G** (Eq 6.1, one request at $u$). The best plan with the request helps first, as soon as the
robot is free, then finishes the order: one help delays it to 13.25, still on time, so there is no knock-on delay.

| piece | $\Delta V(u)$ | $\int \Delta V\, du$ |
|---|---|---|
| `mix` [0, 2) | $(2 - u) + 1.75$ | $2 + 3.5 = 5.5$ |
| `griddle` [2, 10) | $(10 - u) + 1.75$ | $32 + 14 = 46$ |
| `serve` [10, 11.5) | $(11.5 - u) + 1.75$ | $1.125 + 2.625 = 3.75$ |
| **total** | | **55.25** |

**$\Delta V(u)$ along O.** $V_0^*$ is state-based (§7): until the batter goes into the oven, the best no-arrival
plan from the state is still the griddle (on time), so $V_0^* = 0$; after `load-oven` the order is committed to the
oven and $V_0^* = 1.25$.

| piece | $\Delta V(u)$ | why | $\int \Delta V\, du$ |
|---|---|---|---|
| `start-oven` [0, 0.25) | $(0.25 - u) + 1.75$ | help, then griddle (done 13.5) | $0.03125 + 0.4375 = 0.46875$ |
| `mix` [0.25, 2.25) | $(2.25 - u) + 1.75$ | same | $5.5$ |
| wait [2.25, 10.25) | $1.75$ | help, then griddle (done $u + 11.25 \le 26$) | $14$ |
| `load-oven` [10.25, 10.75) | $(10.75 - u) + 1.75$ | help ends by 12.5, before the bake | $0.125 + 0.875 = 1.0$ |
| wait [10.75, 24) | $1.75$ | help ends before 25.75 | $23.1875$ |
| wait [24, 25.625) | $1.75 + (u - 24)$ | help first delays the serve by $u - 24$, and the order is already late | $2.84375 + 1.3203125 = 4.1640625$ |
| wait [25.625, 25.75) | $29 - u$ | now better to serve first (done 27.25), then help (done 29) | $0.4140625$ |
| `serve` [25.75, 27.25) | $(27.25 - u) + 1.75$ | help after the serve | $3.75$ |
| **total** | | | **52.484375** |

(At $u = 25.625$ the two orders tie: $1.75 + 1.625 = 29 - 25.625 = 3.375$.)

**Pairwise waiting** (Eq 8.7), $W_a = \tfrac12 (\lambda b_a)^2 \cdot 1.75$ per action (0 for waits):
- G: $\sum b_a^2 = 4 + 64 + 2.25 = 70.25$, so $W_G = 61.46875\,\lambda^2$;
- O: $\sum b_a^2 = 0.0625 + 4 + 0.25 + 2.25 = 6.5625$, so $W_O = 5.7421875\,\lambda^2$.

**CTAP objective** (Eq 8.5 plus the tie-break of Eq 8.0, $\varepsilon = 10^{-3}$), with $E = 90$:

$$
J_G = 55.25\lambda + 61.46875\lambda^2 + 1.75\lambda(90 - 11.5) + 0.0115
= 192.625\lambda + 61.46875\lambda^2 + 0.0115,
$$
$$
J_O = 1.25 + 52.484375\lambda + 5.7421875\lambda^2 + 1.75\lambda(90 - 27.25) + 0.02725
= 1.27725 + 162.296875\lambda + 5.7421875\lambda^2,
$$
$$
J_G - J_O = 55.7265625\lambda^2 + 30.328125\lambda - 1.26575.
$$

The griddle's extra cost is the requests that wait while it runs; the oven's is its lateness. They are equal at

$$
\lambda^* = \frac{-30.328125 + \sqrt{30.328125^2 + 4 \cdot 55.7265625 \cdot 1.26575}}{2 \cdot 55.7265625}
\approx 0.038948 \text{ per minute} \approx 2.34 \text{ per hour}.
$$

Without $W_a$ (first-order CTAP): $30.328125\,\lambda^* = 1.26575$, so $\lambda^* \approx 0.041735$ per minute
($\approx 2.50$ per hour).

**End-AP and myopic.** End-AP prices every request at the end state, which is the same for both plans:
$V_{\text{AP}} = 1.75 \cdot 90\lambda = 157.5\lambda$ (with $c_1 = c_2$, Eq 8.2 reduces to this). So End-AP compares
$0 + 0.0115$ with $1.25 + 0.02725$ and keeps the griddle at every rate; myopic too. With $d \ge 27.25$ both plans are
on time and the tie-break alone keeps the griddle.

| quantity | value |
|---|---|
| $\int \Delta V$ along G / O | 55.25 / 52.484375 |
| $W_G$ / $W_O$ | $61.46875\lambda^2$ / $5.7421875\lambda^2$ |
| $J_G$, $J_O$ at 2.0 per hour | 6.500632, 6.693526: **griddle** (first move `mix`) |
| $J_G$, $J_O$ at 3.0 per hour | 9.796422, 9.406449: **oven** (first move `start-oven`) |
| $J_G$, $J_O$ at 3.6 per hour (default) | 11.790288, 11.035734: **oven** |
| switch rate, CTAP / first-order CTAP | 2.337 / 2.504 per hour |
| End-AP and myopic | griddle at every rate |

---

## E5. The preparation policy with nothing open (pancakes)

**Setting.** Default pancakes (two people, $\lambda_0 = 3.6$ per hour $= 0.06$ per minute, half from each person,
$E = 90$). Both orders are served and nothing is open; the robot is at the counter, free, with empty hands, at
$t = 0$. The search's plan is empty ([Eq 8.6b](theoretical_framework.md#eq-8-6b)), so the policy of
[Def 8.4](theoretical_framework.md#def-8-4) runs (case 1), scored by End-AP's end term with Eq 8.16.

**Service times** (search actions only: water is fetched once asked, Def 8.3). From the counter, empty: fill 0.5,
walk 1.0, give 0.25, so **1.75**. Holding a glass at the counter: 1.25. Holding at $p$'s seat: 0.25 ($p$) or 0.5 (the
other person). Empty at a seat: 2.75. Empty at the table: $0.5 + 0.5 + 1.0 + 0.25 = 2.25$. A request that a glass at
the seat serves on arrival is priced as if the glass were not there (Def 6.2). $\bar s = 0.25$ (the best case,
holding a glass at the seat).

**Candidates** (Def 8.3): "glass at seat-$p$" (fill-glass, walk to the seat, set-glass, walk back: 2.75 minutes) for
each person, and "wait at $\ell$" for the table and each seat ("wait at counter" does nothing, so it is not a
candidate).

**Round 1: "glass at seat-p1".** Requests while it runs (Eq 8.6, $\Delta V(u)$ averaged over the two people):

| step | $\Delta V(u)$ | $\int \Delta V\,du$ |
|---|---|---|
| fill-glass [0, 0.5) | $(0.5 - u) + 1.25$ | $0.125 + 0.625 = 0.75$ |
| walk to seat-p1 [0.5, 1.5) | p1: $(1.5 - u) + 0.25$; p2: $(1.5 - u) + 0.5$ | $0.5 + 0.375 = 0.875$ |
| set-glass [1.5, 1.75) | $(1.75 - u) + 2.75$ (the glass is down only when it ends) | $0.03125 + 0.6875 = 0.71875$ |
| walk back [1.75, 2.75) | $(2.75 - u) + 1.75$ | $0.5 + 1.75 = 2.25$ |
| **total** | | **4.59375** |

- Running it: $0.06 \times 4.59375 = 0.275625$, plus $W = \tfrac12 (0.06)^2 \times 0.25 \times (0.25 + 1 + 0.0625 + 1) = 0.001041$, so **0.276666**.
- Staying free instead for 2.75 minutes (Eq 8.6a): $0.06 \times 1.75 \times 2.75 = $ **0.28875**.
- End term at $t' = 2.75$: $\Lambda = 0.06 \times 87.25 = 5.235$; $c_1 = c_2 = 1.75$ (items removed, Eq 8.2a), so
  both sides pay $1.75 \times 5.235 = 9.16125$; the glass earns $\kappa = 1.75\,(1 - e^{-0.03 \times 87.25}) =
  1.75\,(1 - e^{-2.6175}) = $ **1.622276** (Eq 8.2b).
- **Gain** (Eq 8.16): $(0.28875 + 9.16125) - (0.276666 + 9.16125 - 1.622276) = $ **+1.634360**.

"Glass at seat-p2" has the same gain (the two people are symmetric); the tie goes to the recipe listed first, p1.
The waits lose: walking to the table or a seat makes every later request start farther away.

| round 1 candidate | gain |
|---|---|
| glass at seat-p1 | **+1.634360** (added) |
| glass at seat-p2 | +1.634360 |
| wait at table | −2.707612 |
| wait at seat-p1 / seat-p2 | −5.430450 |

**Round 2: "glass at seat-p2"**, from $t = 2.75$ with p1's glass out. The requests while it runs cost the same as in
round 1 (p1's glass is priced as absent), so running is 0.276666 against 0.28875 for staying. At $t' = 5.5$,
$\Lambda = 5.07$, and the new glass earns $\kappa = 1.75\,(1 - e^{-2.535}) = 1.611292$; p1's credit is on both
sides. **Gain $= 0.012084 + 1.611292 = +1.623376$** (added). The waits: table −2.162157, seats −4.340658.

**Round 3.** No glass recipe applies (one glass per seat); the waits lose (table −1.623072, seats −3.263801), so the
policy stops.

**Result.** The robot sets out a glass at seat-p1, then at seat-p2, and is back at the counter at 5.5:
fill-glass, move to seat-p1, set-glass, move back, fill-glass, move to seat-p2, set-glass, move back.

At 0.6 per hour the choice is the same, with smaller gains: +0.620860 (p1), then +0.605198 (p2); the waits stay
negative (round 3: table −0.080800).

**What this shows.**
- The gain is almost exactly the glass's credit $\kappa$: with lateness the only cost, setting a glass out costs the
  robot nothing but time, so the policy does it at **every** rate, however unlikely a request.
- Running the recipe is slightly cheaper than staying (0.276666 against 0.28875), because a request while the robot
  carries the glass is priced as served by it (1.25 or 0.25 instead of 1.75), and that glass is also credited at
  the end. This is the first-order over-credit of [§8.7](theoretical_framework.md#sec-8-7), here 0.012.
- A request made during `set-glass` pays 2.75: the glass lands only when the action ends, and the search can't pick
  it back up. It is a 0.25-minute window.

| quantity | value |
|---|---|
| round 1: running / staying / credit / gain | 0.276666 / 0.28875 / 1.622276 / +1.634360 |
| round 2: credit / gain | 1.611292 / +1.623376 |
| round 3: best gain (wait at table) | −1.623072: stop |
| recipes added | glass at seat-p1, glass at seat-p2; back at the counter at 5.5 |

---

## E6. One scripted episode through the execution loop (one-location kitchen, myopic)

The loop (Def 8.1) is the same for every planner, so this example uses the myopic planner, whose decisions are easy
to derive by hand. Arrivals are scripted: request $r_1$ at 3.0 and $r_2$ at 4.0. Arrival window $E = 12$.

| epoch | what is known | decision | why |
|---|---|---|---|
| 0 | $O = \{o\}$ (due 26) | search: plan `mix`, `griddle`, `serve`; do `mix` [0, 2] | the griddle is on time; the oven is 1.25 late |
| 2 | nothing arrived | **reuse**: `griddle` [2, 10] | Def 8.1 item 2 |
| — | $r_1$ at 3.0 and $r_2$ at 4.0 arrive during `griddle` | they join $O$ at 10, when it ends (Def 8.1 item 1): $r_1$ takes level 1 (`calling-1`), $r_2$ level 2 (`calling-2`) | the robot can't preempt |
| 10 | $O = \{r_1, r_2, o\}$ | search: plan `help-2`, `help-1`, `serve`; do `help-2` [10, 11.75], $r_2$ done | each request accrues lateness every minute; the order has slack until 26 |
| 11.75 | nothing arrived | **reuse**: `help-1` [11.75, 13.5], $r_1$ done | |
| 13.5 | nothing arrived | **reuse**: `serve` [13.5, 15], $o$ done | |
| 15 | $O = \varnothing$, $t \ge E$ | episode ends: $T_{\text{end}} = 15$ | §2 |

**Lateness.** $r_2$: $11.75 - 4 = 7.75$; $r_1$: $13.5 - 3 = 10.5$; $o$: $\max(0, 15 - 26) = 0$. **Total 18.25.**
The highest level is served first, so $r_2$ finishes before $r_1$; serving them in arrival order would give
$11.75 - 3 + 13.5 - 4 = 18.25$ as well (Def 4.5 item 4).

**Checks against the runner's trace:** decision epochs $\{0, 2, 10, 11.75, 13.5, 15\}$; searches at 0 and 10 only
(3 reuses); both requests join at 10 with levels 1 and 2; total lateness 18.25; $T_{\text{end}} = 15$; no overflow.

