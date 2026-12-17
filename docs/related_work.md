# Related work

## Sapa

M. B. Do and S. Kambhampati. "Sapa: A Multi-objective Metric Temporal Planner." *Journal of Artificial Intelligence
Research* 20 (2003): 155–194. [arXiv:1106.5260](https://arxiv.org/abs/1106.5260)

Our state $s = (t, F, Q)$ follows Sapa's time-stamped state, which keeps future effects in an event queue stored at
absolute times. Sapa's delayed effects at any offset within an action are also the precedent for effects at arbitrary
offsets ([`theoretical_framework.md`, §4](theoretical_framework.md#sec-4)).

## Temporal Fast Downward (TFD)

P. Eyerich, R. Mattmüller, and G. Röger. "Using the Context-enhanced Additive Heuristic for Temporal and Numeric
Planning." *ICAPS* 2009: 130–137. [AAAI](https://ojs.aaai.org/index.php/ICAPS/article/view/13373)

TFD also searches over time-stamped states with scheduled effects, but stores each effect's time remaining instead of
an absolute time. Like our model, its effects never schedule further effects; unlike our model, they can be
conditional, checked when they fire (Def 4.5 rules this out;
[`theoretical_framework.md`, §4](theoretical_framework.md#sec-4)).

## Anticipatory on-line planning

E. Burns, J. Benton, W. Ruml, S. Yoon, and M. B. Do. "Anticipatory On-Line Planning." *ICAPS* 2012: 333–337.
[AAAI](https://ojs.aaai.org/index.php/ICAPS/article/view/13533)

The closest problem to ours: continual on-line planning, where new goals arrive while the plans for earlier goals are
still executing, and a plan's quality depends on how soon its goals are achieved. They plan with an estimate of the
goal-arrival distribution through hindsight optimization: at each step they sample possible futures, solve each with
a deterministic planner, and take the action with the best average value. Their reactive baseline, which plans only
for the goals already known, is our myopic planner, and the per-sample solve is our hindsight oracle (Eq 5.1) applied
to a sampled future. CTAP instead prices future requests analytically within one search: a Poisson arrival rate and
$\Delta V_k$ for requests during the plan (Eq 6.3), and End-AP's end term for those after it (Eqs 8.2a, 8.4). One
search per decision replaces many sampled solves, at the cost of first-order pricing
([`theoretical_framework.md`, §8](theoretical_framework.md#sec-8)).

The problem setting comes from S. Lemons, J. Benton, W. Ruml, M. B. Do, and S. Yoon, "Continual On-line Planning
as Decision-Theoretic Incremental Heuristic Search," *AAAI Spring Symposium* 2010
([PDF](https://www.cs.unh.edu/~ruml/papers/dtocs-aaai10ss.pdf)), which defines continual on-line planning with goal
rewards that decay linearly from arrival, $R(g,t) = v(g) - (t - a(g))\,d(g)$ (our lateness, capped), and proposes
DTOCS, a conceptual algorithm with no experiments. Like CTAP it treats waiting as an explicit choice and uses a temporal
relaxed planning graph heuristic ([§8.4](theoretical_framework.md#sec-8-4)); unlike CTAP it trades search time against
acting, and may abandon goals no longer worth their cost. The method first appeared in B. Hubbe, W. Ruml, S. Yoon,
J. Benton, and M. B. Do, "On-line Anticipatory Planning," *ICAPS Workshop* 2008
([PDF](https://www.cs.unh.edu/~ruml/papers/anticipatory-icaps-08-ws-revised.pdf)).

## Choosing the initial state for online replanning

M. Fickert, I. Gavran, I. Fedotov, J. Hoffmann, R. Majumdar, and W. Ruml. "Choosing the Initial State for Online
Replanning." *AAAI* 2021. [AAAI](https://ojs.aaai.org/index.php/AAAI/article/view/17461)
(workshop precursor: Gavran et al., "Simultaneous Re-Planning and Plan Execution for Online Job Arrival," *HSDIP*
2019, [PDF](https://fai.cs.uni-saarland.de/fickert/papers/hsdip19.pdf))

Goals arrive while the current plan executes, and the planner prefers plans that minimize total goal-achievement
time, close to our total lateness. Since replanning takes time, it searches from several candidate initial states
(where execution might be by the time the new plan is ready) and chooses among them with a time-aware evaluation.

It plays two roles for us.
- **The current reactive approach.** It shows that online planning with goal arrivals is still studied a decade
  after Burns et al., and that the answer there is better replanning once a goal arrives, not anticipating the next
  one. It is the careful form of our myopic planner; CTAP's claim is that pricing requests before they arrive helps
  on top of reactive replanning.
- **Planning time, which we leave out.** We freeze the clock while the planner thinks (Def 8.1), and exact CTAP is
  slow (90–160 s per episode on `kitchen_batch`, about 215 s per decision on full pancakes). Their work addresses
  that cost directly and is complementary to CTAP: our rule that a request arriving mid-action joins when the action
  ends ([Def 6.2](theoretical_framework.md#def-6-2), "During an action") fixes the starting state, where they choose
  it. (This parallel is drawn from their abstract; check how they define the candidate states before relying on
  it.)

## Anticipatory planning for long-lived robots

R. Dhakal, M. T. Talukder, and G. J. Stein. "Anticipatory Planning: Improving Long-Lived Planning by Estimating
Expected Cost of Future Tasks." *ICRA* 2023. [arXiv:2305.04692](https://arxiv.org/abs/2305.04692)

M. T. Talukder, S. A. Arnob, and G. J. Stein. "Anticipatory Planning for Performant Long-Lived Robot in Large-Scale
Home-Like Environments." *ICRA* 2025. [arXiv:2411.12837](https://arxiv.org/abs/2411.12837)

R. Dhakal, D. Nguyen, T. Silver, X. Xiao, and G. J. Stein. "Anticipatory Task and Motion Planning." *IEEE RA-L* 11
(2026). [PDF](https://people.cs.gmu.edu/~xiao/papers/anticipatory_tamp.pdf)

A plan for the current task is chosen to minimize its own cost plus the expected cost of the single next task from
its end state, $\sum_{\tau'} P(\tau') V^*_{\tau'}(s'_g)$, with that expectation learned by a graph neural network.
The 2025 paper scales this to homes and restaurants with a 3D-scene-graph representation; ATAMP extends it to task
and motion planning in continuous space. Tasks come one after another with no clock, so there are no requests during
a plan. End-AP's first-request term is their single-task term weighted by the probability that a request comes at
all, and our learned $\Delta V$ estimator takes the same scene-graph view (Eq 8.14,
[`theoretical_framework.md`, §8](theoretical_framework.md#sec-8)).

## Where CTAP sits

The two lines above meet in CTAP. As in the continual on-line planning line, requests arrive by the clock during
execution and cost grows with the time they wait; as in the anticipatory planning line, the expected cost of future
requests is priced inside a single deterministic search rather than by sampling. Neither prices the requests that
arrive while a plan is running, which is the interruption term (Eq 6.3).
