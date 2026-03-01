# Parametres

## `path_planning`

- `planner_type`: `astar` | `rrt_star`
- `free_threshold`

RRT*:
- `rrt_step_size`
- `rrt_goal_tolerance`
- `rrt_max_iterations`
- `rrt_neighbor_radius`
- `rrt_goal_sample_rate`
- `rrt_rng_seed`

## `path_following`

Controle:
- `v_max`, `w_max`, `control_frequency`
- `lookahead_distance`, `goal_tolerance`, `angle_tolerance`
- `forward_angle_threshold`, `kp_v`, `kp_w`

Evitement:
- `obstacle_stop_distance`, `obstacle_slow_distance`, `obstacle_turn_gain`
- `obstacle_emergency_distance`, `reverse_speed`
- `front_sector_half_angle`
- `escape_turn_hold_steps`, `escape_clearance_hysteresis`, `escape_side_balance_tolerance`

Lissage:
- `max_linear_accel`, `max_angular_accel`

ROS:
- `scan_topic`

## `task_planning`

VI / MDP:
- `gamma`, `epsilon`, `max_iterations`
- `invalid_action_penalty`
- `completion_bonus`

Durees:
- `duration_pick`
- `duration_place`
- `duration_transform`
- `duration_wait`
- `goto_speed_mps`
- `goto_overhead_s`
