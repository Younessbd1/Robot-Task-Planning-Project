# Execution

## 1) Service `get_path` uniquement

```bash
ros2 launch pacr_solutions test_path_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true
```

Tester en RViz avec:
- `2D Pose Estimate` (start)
- `2D Goal Pose` (goal)

## 2) Navigation locale (`get_path` + `get_cmd`)

```bash
ros2 launch pacr_solutions test_goto.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

## 3) Chaine complete (`get_action` + `get_path` + `get_cmd`)

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=astar gazebo_gui:=false rviz:=true \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0 \
  task_planning.completion_bonus:=120.0
```

## 4) Lancer avec RRT*

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  planner_type:=rrt_star gazebo_gui:=false rviz:=true
```

## 5) Acceleration des experiments

Pour gagner du temps en pratique:
- `gazebo_gui:=false`
- `rviz:=false`
- augmenter `v_max`, `w_max`
- augmenter `control_frequency`

Exemple:

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  gazebo_gui:=false rviz:=false control_frequency:=20.0 \
  v_max:=0.8 w_max:=1.8 planner_type:=astar
```
