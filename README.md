# Projet PACR - Implémentation `pacr_solutions`

Ce dépôt contient l'implémentation des trois couches de décision demandées dans les TPs PACR :
- planification de chemin (`get_path`, TP1),
- suivi de chemin et évitement local (`get_cmd`, TP2),
- planification de tâches par MDP (`get_action`, TP3).

## Démarrage rapide

Depuis votre workspace ROS 2 :

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pacr_solutions --symlink-install
source install/local_setup.bash
```

Lancer la chaîne complète :

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  gazebo_gui:=false rviz:=true planner_type:=astar \
  control_frequency:=10.0 v_max:=0.5 w_max:=1.0
```

## Documentation

- [docs/INSTALL.md](docs/INSTALL.md) : prérequis et installation
- [docs/RUN.md](docs/RUN.md) : commandes de lancement
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) : architecture d'ensemble
- [docs/NODES_AND_SERVICES.md](docs/NODES_AND_SERVICES.md) : nœuds, topics et services
- [docs/PARAMETERS.md](docs/PARAMETERS.md) : paramètres configurables
- [docs/TESTS.md](docs/TESTS.md) : stratégie de test
- [docs/FILE_REFERENCE.md](docs/FILE_REFERENCE.md) : rôle des fichiers principaux

## Réponses aux questions des TPs

- [REPONSES_QUESTIONS_TP1.md](REPONSES_QUESTIONS_TP1.md)
- [REPONSES_QUESTIONS_TP2.md](REPONSES_QUESTIONS_TP2.md)
- [REPONSES_QUESTIONS_TP3.md](REPONSES_QUESTIONS_TP3.md)

## Fichiers principaux

- [path_planning.py](pacr_solutions/pacr_solutions/path_planning.py) : nœud ROS du service `get_path`
- [path_following.py](pacr_solutions/pacr_solutions/path_following.py) : nœud ROS du service `get_cmd`
- [task_planning.py](pacr_solutions/pacr_solutions/task_planning.py) : nœud ROS du service `get_action`
- [planner.py](pacr_solutions/pacr_solutions/planner.py) : sélection du planificateur global
- [astar.py](pacr_solutions/pacr_solutions/astar.py) : A* sur grille
- [rrt_star.py](pacr_solutions/pacr_solutions/rrt_star.py) : RRT* sur grille continue
- [controller.py](pacr_solutions/pacr_solutions/controller.py) : contrôle local et évitement
- [task_planner.py](pacr_solutions/pacr_solutions/task_planner.py) : modèle MDP et Value Iteration
