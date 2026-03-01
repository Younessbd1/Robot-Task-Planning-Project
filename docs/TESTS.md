# Tests

## 1) Tests unitaires Python

Depuis le package `pacr_solutions` dans votre workspace:

```bash
python3 -m pytest -q test/test_task_planner.py
```

## 2) Test d'integration `get_path`

```bash
ros2 launch pacr_solutions test_path_planning.launch.xml planner_type:=astar gazebo_gui:=false rviz:=true
```

Attendu:
- le service `get_path` repond
- un chemin non vide est renvoye pour des poses valides

## 3) Test d'integration `get_cmd`

```bash
ros2 launch pacr_solutions test_goto.launch.xml planner_type:=astar gazebo_gui:=false rviz:=true
```

Attendu:
- le robot suit le chemin
- ralentit/evite quand obstacle frontal

## 4) Test d'integration de la chaine complete

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  task_planning.completion_bonus:=120.0
```

Attendu:
- logs `task_planning` indiquent convergence VI
- cycle metier observe: `PICKING` -> deplacement -> `TRANSFORMING` -> deplacement -> `PLACING`
