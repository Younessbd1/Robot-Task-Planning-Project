# Reference des fichiers

## Planification globale (`get_path`)

- `pacr_solutions/pacr_solutions/path_planning.py` : noeud ROS `get_path`
- `pacr_solutions/pacr_solutions/astar.py` : planificateur A*
- `pacr_solutions/pacr_solutions/rrt_star.py` : planificateur RRT*
- `pacr_solutions/pacr_solutions/planner.py` : fabrique de planificateur
- `pacr_solutions/launch/test_path_planning.launch.xml` : scenario de test get_path

## Suivi local (`get_cmd`)

- `pacr_solutions/pacr_solutions/path_following.py` : noeud ROS `get_cmd`
- `pacr_solutions/pacr_solutions/controller.py` : controle local + evitement
- `pacr_solutions/launch/test_goto.launch.xml` : scenario de navigation locale

## Decision de taches (`get_action`)

- `pacr_solutions/pacr_solutions/task_planning.py` : noeud ROS `get_action`
- `pacr_solutions/pacr_solutions/task_planner.py` : MDP + VI
- `pacr_solutions/test/test_task_planner.py` : tests unitaires du planificateur de taches
- `pacr_solutions/launch/test_task_planning.launch.xml` : scenario complet de la chaine decision/navigation

## Packaging

- `pacr_solutions/package.xml` : dependances ROS
- `pacr_solutions/setup.py` : entry points Python
- `pacr_solutions/setup.cfg` : config outillage

## Fichiers de reponses aux questions

- `REPONSES_QUESTIONS_TP1.md`
- `REPONSES_QUESTIONS_TP2.md`
- `REPONSES_QUESTIONS_TP3.md`
