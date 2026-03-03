# Architecture

## Vue d'ensemble

L'architecture suit la décomposition demandée dans le projet PACR :

1. planification de tâches : service `get_action`,
2. planification de chemin : service `get_path`,
3. suivi de chemin et évitement local : service `get_cmd`,
4. orchestration : nœud `executive` (package `pacr_simulation`).

## Enchaînement d'exécution

1. `executive` appelle `get_action`.
2. Si l'action retournée est un `GOTO_*`, `executive` appelle `get_path`.
3. Tant que le déplacement n'est pas terminé, `executive` appelle `get_cmd`.
4. Pour les actions métier (`PICK`, `TRANSFORM`, `PLACE`, `WAIT`), `executive` appelle `start_activity` côté simulation.

## Répartition du code

Couche ROS :
- `path_planning.py`
- `path_following.py`
- `task_planning.py`

Couche algorithmique :
- planification globale : `astar.py`, `rrt_star.py`, `planner.py`
- contrôle local : `controller.py`
- décision MDP : `task_planner.py`

Cette séparation limite le couplage entre ROS et les algorithmes et facilite les tests unitaires.
