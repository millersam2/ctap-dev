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
