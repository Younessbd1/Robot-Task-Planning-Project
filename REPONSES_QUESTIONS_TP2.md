# Suivi de chemin - Questions et reponses

## Q1. Quels topics/services pour le noeud ?
Pour `path_following`:
- souscription: `/controlled_robot/scan` (`sensor_msgs/msg/LaserScan`)
- publication: aucune publication directe
- service fourni: `get_cmd` (`pacr_interfaces/srv/GetCmd`)

Le noeud `executive` consomme la reponse de `get_cmd` et applique la commande de vitesse.

## Q2. De quels parametres a-t-on besoin ?
Parametres implementes:
- controle: `v_max`, `w_max`, `lookahead_distance`, `goal_tolerance`, `angle_tolerance`, `forward_angle_threshold`, `kp_v`, `kp_w`
- evitement: `obstacle_stop_distance`, `obstacle_slow_distance`, `obstacle_turn_gain`, `obstacle_emergency_distance`, `front_sector_half_angle`, `stuck_cycle_threshold`, `stuck_move_epsilon`, `recovery_steps`, `reverse_speed`, `min_turn_speed_ratio`
- ROS: `scan_topic`

## Q3. Classe separee pour le controle ?
Oui.
- [path_following.py](pacr_solutions/pacr_solutions/path_following.py) contient l'interface ROS
- [controller.py](pacr_solutions/pacr_solutions/controller.py) contient la logique de suivi/evitement

Ce decoupage rend le code plus lisible et plus testable.

## Q4. Champs internes necessaires ?
Dans `PathFollowingNode`:
- `last_scan`
- `front_sector_half_angle`
- `controller`

Dans `PathFollowingController`:
- `_path_signature`, `_progress_idx`
- `_stuck_cycles`, `_last_stuck_pose`
- `_recovery_remaining`, `_recovery_turn_sign`

## Conclusion
La couche de suivi est bien en place:
- `get_cmd` est conforme a l'interface
- le robot suit le chemin et gere l'evitement reactif
- les cas difficiles restent principalement une question de tuning des parametres
