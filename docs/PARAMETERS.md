# Paramètres

## `path_planning`

Paramètres communs :
- `planner_type` (défaut `astar`) : `astar` ou `rrt_star`
- `free_threshold` (défaut `50`) : seuil d'occupation pour considérer une cellule libre

Paramètres RRT* :
- `rrt_step_size` (`0.7`)
- `rrt_goal_tolerance` (`0.6`)
- `rrt_max_iterations` (`4000`)
- `rrt_neighbor_radius` (`1.5`)
- `rrt_goal_sample_rate` (`0.10`)
- `rrt_rng_seed` (`-1`)

## `path_following`

Contrôle :
- `v_max` (`0.5`)
- `w_max` (`1.0`)
- `control_frequency` (`10.0`)
- `lookahead_distance` (`0.6`)
- `goal_tolerance` (`0.15`)
- `angle_tolerance` (`0.15`)
- `forward_angle_threshold` (`0.5`)
- `kp_v` (`0.8`)
- `kp_w` (`1.8`)

Évitement / déblocage :
- `obstacle_stop_distance` (`0.55`)
- `obstacle_slow_distance` (`1.1`)
- `obstacle_turn_gain` (`2.0`)
- `obstacle_emergency_distance` (`0.35`)
- `reverse_speed` (`0.18`)
- `front_sector_half_angle` (`0.40`)
- `escape_turn_hold_steps` (`12`)
- `escape_clearance_hysteresis` (`0.06`)
- `escape_side_balance_tolerance` (`0.12`)
- `deadlock_cycle_threshold` (`6`)
- `deadlock_speed_epsilon` (`0.03`)
- `deadlock_reverse_steps` (`16`)

Lissage dynamique :
- `max_linear_accel` (`0.8`)
- `max_angular_accel` (`2.5`)

ROS :
- `scan_topic` (défaut `/controlled_robot/scan`)

## `task_planning`

Paramètres MDP / Value Iteration :
- `service_name` (`get_action`)
- `gamma` (`0.98`)
- `epsilon` (`1e-6`)
- `max_iterations` (`1000`)
- `invalid_action_penalty` (`100.0`)
- `completion_bonus` (`220.0`)

Durées des actions :
- `duration_pick` (`5.0`)
- `duration_place` (`5.0`)
- `duration_transform` (`10.0`)
- `duration_wait` (`1.0`)
- `goto_speed_mps` (`0.8`)
- `goto_overhead_s` (`1.0`)
