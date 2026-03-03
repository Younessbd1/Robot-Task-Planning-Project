# Exécution

Avant chaque lancement :

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

## 1) TP1 : service `get_path` uniquement

```bash
ros2 launch pacr_solutions test_path_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true
```

## 2) TP2 : `get_path` + `get_cmd`

```bash
ros2 launch pacr_solutions test_goto.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

## 3) TP3 : chaîne complète (`get_action` + `get_path` + `get_cmd`)

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

## 4) Variante avec RRT*

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=rrt_star gazebo_gui:=false rviz:=true
```

## 5) Exécution plus rapide (debug non visuel)

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=false \
  control_frequency:=20.0 v_max:=0.8 w_max:=1.8
```
