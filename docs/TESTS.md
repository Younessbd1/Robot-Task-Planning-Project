# Tests

Avant les tests d'intégration :

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

## 1) Tests unitaires Python

Depuis le dépôt :

```bash
pytest -q pacr_solutions/test/test_path_planning_algorithms.py \
  pacr_solutions/test/test_task_planner.py
```

## 2) Test d'intégration TP1 (`get_path`)

```bash
ros2 launch pacr_solutions test_path_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true
```

Critère attendu :
- le service `get_path` répond,
- un chemin non vide est renvoyé pour des poses valides.

## 3) Test d'intégration TP2 (`get_cmd`)

```bash
ros2 launch pacr_solutions test_goto.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

Critère attendu :
- le robot suit le chemin,
- l'évitement local réduit la vitesse ou réoriente le robot en cas d'obstacle frontal.

## 4) Test d'intégration TP3 (chaîne complète)

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

Critère attendu :
- `task_planning` annonce la convergence de la Value Iteration au démarrage,
- la boucle métier est observée en simulation : `PICKING` → déplacement → `TRANSFORMING` → déplacement → `PLACING`.
