# Nœuds, topics et services

## Nœuds du package `pacr_solutions`

### `path_planning`
- service fourni : `get_path` (`pacr_interfaces/srv/GetPath`)
- souscription : `costmap` (`nav_msgs/msg/OccupancyGrid`)
- publication : aucune

### `path_following`
- service fourni : `get_cmd` (`pacr_interfaces/srv/GetCmd`)
- souscription : `/controlled_robot/scan` (`sensor_msgs/msg/LaserScan`)
- publication : aucune

### `task_planning`
- service fourni : `get_action` (`pacr_interfaces/srv/GetAction`)
- souscription : aucune
- publication : aucune

## Nœuds externes importants (`pacr_simulation`)

- `executive` : orchestre les appels `get_action`, `get_path`, `get_cmd`
- `task_simulation` : gère l'état logique et le service `start_activity`
- `grid_map_pub` : publie `map` et `costmap`
- `touring_controller` : pilote le robot concurrent

## Topics utiles pour le diagnostic

- `/costmap`
- `/controlled_robot/scan`
- `/controlled_robot/cmd_vel`
- `/tf`, `/tf_static`
- `/robot_activity`
- `/robot_location`
- `/object_state`
