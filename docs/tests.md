# Tests: which test checks which part of the framework

| framework | test |
|---|---|
| Def 3.3, Eq 3.2 (piecewise rates, Λ0, sampling) | `tests/test_arrivals.py` |
| Eq 3.1, Eq 3.4 (sum form = integral form) | `test_lateness.py::test_eq_3_4_sum_form_equals_integral_form` |
| Def 4.1, Eq 4.2 (`run` agrees with railroad's `transition`) | `test_dynamics.py::test_run_agrees_with_railroad_transition` |
| Def 4.3, Eq 4.3 (a wait is `adv` and keeps the robot free) | `test_dynamics.py::test_a_wait_is_adv_and_keeps_the_robot_free` |
| Eq 4.4 (mid-action states carry the rest of the commitment) | `test_dynamics.py::test_mid_action_states_carry_the_rest_of_the_commitment` |
| Def 3.2 (a task leaves O when its goal first holds) | `test_dynamics.py::test_a_task_leaves_O_when_its_goal_first_holds` |
| Def 4.5 (time homogeneity) | `test_dynamics.py::test_time_homogeneity_shifts_results` |
| Def 4.5 (format checks, reserved names, negation compilation, request goal false on arrival) | `tests/test_domain.py` |
| Def 4.5 item 4, Def 6.2 (request levels and arrival fluents; overflow; water can't be served before it is asked; one glass per request) | `test_dynamics.py::test_a_request_takes_*`, `test_beyond_the_cap_*`, `test_water_cannot_be_given_*`, `test_two_requests_need_two_glasses` |
| Def 4.4 (system state, `fluents_of`) | `tests/test_state.py` |
| Eq 5.4 (open tasks' lateness within a step) | `test_lateness.py::test_open_tasks_stop_costing_when_done` |
| Eq 5.7 (waits during an action, piecewise rates) | `test_lateness.py::test_eq_5_7_*`, `test_constant_rate_*` |
| Eq 5.6 (step cost), E1 | `test_worked_examples.py::test_e1_one_actions_step_cost` |
| View seam (every view renders every state) | `tests/test_views.py` |
| Eq 8.0 (tie-break: time tasks spend open) | `test_lateness.py::test_open_time_counts_open_tasks_until_done` |
| Def 4.5 item 4 (prepared items: a glass set out at the seat serves the next request at once) | `test_dynamics.py::test_a_glass_set_out_at_the_seat_*` |
| pancakes: a carried glass is never a trap; hands needed for cooking | `test_dynamics.py::test_a_carried_glass_is_never_a_trap`, `test_glasses_are_set_down_only_at_seats`, `test_cooking_needs_empty_hands` |
| Def 8.3 (recipes expand from the current state; preparation-only operators stay out of the search) | `test_prep.py`, `test_dynamics.py::test_preparation_is_outside_the_search` |
| §8.4 relaxed temporal planning graph (waits for a busy robot and pending effects) | `test_heuristic.py::test_the_graph_waits_for_a_busy_robot_and_pending_effects` |
| §8.4 LM-cut (landmarks charged once, disjunctions, shared work, unreachable goals) | `test_heuristic.py::test_lmcut_*` |
| §8.4 lambda_0^min over the rest of the window; no waiting term for objectives that do not price it | `test_heuristic.py::test_lam0_min_*`, `test_no_waiting_charged_*` |
| §8.4 h is a lower bound along random pancake plans (the exhaustive check waits for the search, M5) | `test_heuristic.py::test_h_never_exceeds_the_cost_of_a_random_pancake_plan` |
| §8.4, E3 (h = 2.03) | `test_worked_examples.py::test_e3_the_admissible_heuristic` |
| Def 6.1, Eq 6.1 (V0* by search; Delta V at a mid-action state includes the rest of the action), E2 | `test_planning.py::test_dV_at_a_mid_action_state_*`, `test_worked_examples.py::test_e2_*` |
| Eq 8.13 (every estimator respects its lower bound; the floor of Eq 8.9 from the action model) | `test_planning.py::test_every_estimator_respects_its_lower_bound`, `test_floor_*` |
| §8.5 adaptive sampling (exact for lines and for convex or concave piecewise-linear functions; finds bends, including one the midpoint misses; splits at a single kink in 17 evaluations) | `test_planning.py::test_integrate_*` |
| §8.5 Eisner–Severance with plan replay: dV_along on a wait agrees with Eq 6.1 solved at each clock time (the kitchen's oven wait, a pancake wait); 5 solves on the oven wait; the replay waits for an effect the plan relied on | `test_planning.py::test_dV_along_a_wait_matches_point_solves`, `test_eisner_severance_needs_five_solves_on_the_oven_wait`, `test_replay_waits_for_an_effect_the_plan_relied_on` |
| §8.5 piecewise-linear functions: the lower envelope and where the best changes (ties are not switches); the clamp on a wait | `test_planning.py::test_lower_envelope_*`, `test_a_tie_over_a_stretch_is_not_a_switch`, `test_the_clamp_on_a_wait_is_exact` |
| §8.5 while the robot is busy, Delta V less rem is constant on a piece (one evaluation is exact), with an order that becomes late | `test_planning.py::test_dV_less_rem_is_constant_while_the_robot_is_busy` |
| Eqs 8.2a, 8.4 (end term with nothing used up is Lambda c1); Eq 8.2b (one credit per prepared item) | `test_planning.py::test_end_term_*`, `test_a_prepared_item_earns_exactly_one_credit` |
| Eq 8.6b (nothing open: empty plan) | `test_planning.py::test_a_state_with_nothing_open_needs_no_plan` |
| §8.4 h is admissible against the search's optimal cost (every objective) | `test_planning.py::test_h_never_exceeds_the_optimal_cost` |
| Def 8.1 item 2 (plan reuse is sound: the rest of an optimal plan is optimal) | `test_planning.py::test_plan_reuse_is_sound` |
| Planner seam (every planner returns a legal first move: E2, the one-location kitchen; E3 for myopic) | `test_planning.py::test_every_planner_returns_a_legal_first_move` |
| Def 8.1 items 1, 2, 5 (a request during an action joins when it ends and is late from its arrival; the plan is reused while nothing arrives; an arrival ends an idle wait) | `test_sim.py::test_a_request_during_an_action_*`, `test_the_plan_is_reused_while_nothing_arrives`, `test_an_arrival_ends_an_idle_wait` |
| Defs 3.2, 8.1 (every task finishes; the episode's lateness is the sum of its tasks') | `test_sim.py::test_every_task_finishes_and_the_lateness_adds_up` |
| Def 8.2, Eq 8.15 (at the cap H the open tasks are charged the cost to finish) | `test_sim.py::test_the_cap_charges_the_cost_to_finish` |
| Eq 5.1 (the hindsight oracle is a lower bound on every planner, small worlds) | `test_sim.py::test_the_oracle_is_a_lower_bound_on_small_worlds` |
| Def 8.4, Eq 8.17 (with tasks open, one recipe that sets something out, charged the delay it adds; the n_prep cap is counted) | `test_sim.py::test_with_tasks_open_a_recipe_pays_for_the_delay_it_adds`, `test_the_preparation_cap_is_counted` |
| §8.6 common random numbers (every planner in a world sees the same requests); domain overrides | `test_sim.py::test_every_planner_in_a_world_sees_the_same_requests`, `test_domain_overrides_take_the_fields_type` |
| Def 6.2, During an action (a hypothetical request during an action joins when it ends; was a failed V0* solve); a chosen recipe runs to its end | `test_sim.py::test_a_request_during_an_action_is_priced_*`, `test_a_chosen_recipe_runs_to_its_end` |
| §8.5(c), Eq 8.14 (the learned estimator adds rem, floor and the softplus; never below the bound) | `test_learned.py::test_eq_8_14_adds_rem_floor_and_the_softplus`, `test_planning.py::test_every_estimator_respects_its_lower_bound[learned]` |
| §8.5(c) plumbing (a table of exact labels reproduces the exact estimator; labels are Eq 6.1; failed solves are kept) | `test_learned.py::test_a_table_of_exact_labels_*`, `test_labels_are_eq_6_1_and_failed_solves_are_kept` |
| §8.5(c) inputs, datasets, specs (JSON round trip; trajectory datasets from any planner; the vocabulary covers inputs; nested specs; closed loop with a learned estimator) | `test_learned.py::test_the_input_round_trips_*`, `test_trajectory_datasets_*`, `test_specs_nest`, `test_a_learned_estimator_plans_in_closed_loop`, `test_the_estimator_registry_takes_settings` |
