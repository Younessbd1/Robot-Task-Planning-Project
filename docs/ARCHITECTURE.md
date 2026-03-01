# Architecture

## Vue generale

L'architecture du projet est organisee en couches:

1. **Task Planning** (`get_action`)
2. **Path Planning** (`get_path`)
3. **Path Following / Obstacle Avoidance** (`get_cmd`)
4. **Executive** (dans `pacr_simulation`) qui orchestre les appels

## Flux fonctionnel

1. `executive` appelle `get_action`
2. si action = `GOTO_*`, `executive` appelle `get_path`
3. `executive` boucle sur `get_cmd` jusqu'a `finished=True`
4. si action metier (`PICK`, `TRANSFORM`, `PLACE`, `WAIT`), `executive` appelle `task_simulation`

## Separation du code

- Interface ROS dans les noeuds:
  - `path_planning.py`
  - `path_following.py`
  - `task_planning.py`
- Logique metier isolee:
  - planification globale: `astar.py`, `rrt_star.py`, `planner.py`
  - controle local: `controller.py`
  - MDP: `task_planner.py`

Cette separation rend le code plus lisible et plus simple a faire evoluer.
