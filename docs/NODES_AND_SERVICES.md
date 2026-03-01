# Noeuds, Topics, Services

## Noeuds `pacr_solutions`

### `path_planning`
- Service: `get_path` (`pacr_interfaces/srv/GetPath`)
- Souscription: `costmap` (`nav_msgs/msg/OccupancyGrid`)
- Publication: aucune

### `path_following`
- Service: `get_cmd` (`pacr_interfaces/srv/GetCmd`)
- Souscription: `/controlled_robot/scan` (`sensor_msgs/msg/LaserScan`)
- Publication: aucune

### `task_planning`
- Service: `get_action` (`pacr_interfaces/srv/GetAction`)
- Souscription: aucune
- Publication: aucune

## Noeuds externes importants (`pacr_simulation`)

- `executive`: appelle les 3 services
- `task_simulation`: simule les activites metier
- `grid_map_pub`: publie `map` et `costmap`
- `touring_controller`: comportement du robot concurrent

## Topics utiles pour debug

- `/costmap`
- `/controlled_robot/scan`
- `/controlled_robot/cmd_vel`
- `/tf`, `/tf_static`
- `/robot_activity`
- `/robot_location`
- `/object_state`
