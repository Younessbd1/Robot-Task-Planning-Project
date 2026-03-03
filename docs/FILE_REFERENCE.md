# Référence des fichiers

## Planification globale (`get_path`)

- `pacr_solutions/pacr_solutions/path_planning.py` : nœud ROS du service `get_path`
- `pacr_solutions/pacr_solutions/astar.py` : implémentation A*
- `pacr_solutions/pacr_solutions/rrt_star.py` : implémentation RRT*
- `pacr_solutions/pacr_solutions/planner.py` : sélection du planificateur (`astar` / `rrt_star`)
- `pacr_solutions/launch/test_path_planning.launch.xml` : lancement de test TP1

## Suivi local (`get_cmd`)

- `pacr_solutions/pacr_solutions/path_following.py` : nœud ROS du service `get_cmd`
- `pacr_solutions/pacr_solutions/controller.py` : loi de contrôle locale et évitement
- `pacr_solutions/launch/test_goto.launch.xml` : lancement de test TP2

## Planification de tâches (`get_action`)

- `pacr_solutions/pacr_solutions/task_planning.py` : nœud ROS du service `get_action`
- `pacr_solutions/pacr_solutions/task_planner.py` : modèle MDP et Value Iteration
- `pacr_solutions/test/test_task_planner.py` : tests unitaires TP3
- `pacr_solutions/launch/test_task_planning.launch.xml` : lancement de la chaîne complète

## Packaging ROS

- `pacr_solutions/package.xml` : dépendances ROS
- `pacr_solutions/setup.py` : entrées exécutables Python
- `pacr_solutions/setup.cfg` : configuration d'installation

## Réponses aux questions

- `REPONSES_QUESTIONS_TP1.md`
- `REPONSES_QUESTIONS_TP2.md`
- `REPONSES_QUESTIONS_TP3.md`
