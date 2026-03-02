# Projet PACR - Documentation du code

Ce README sert de point d'entree pour documenter le projet complet (installation, architecture, execution, tests).

## Fichiers de reponses aux questions

Les fichiers suivants sont dedies aux reponses aux questions demandees:
- [REPONSES_QUESTIONS_TP1.md](REPONSES_QUESTIONS_TP1.md)
- [REPONSES_QUESTIONS_TP2.md](REPONSES_QUESTIONS_TP2.md)
- [REPONSES_QUESTIONS_TP3.md](REPONSES_QUESTIONS_TP3.md)

## Demarrage rapide

```bash
cd path/to/your/workspace
colcon build --packages-select pacr_solutions --symlink-install
source install/setup.bash
```

Lancer la chaine complete:

```bash
ros2 launch pacr_solutions test_task_planning.launch.xml \
  gazebo_gui:=false rviz:=true control_frequency:=10.0 \
  v_max:=0.5 w_max:=1.0 planner_type:=astar
```

## Organisation des docs

- [docs/INSTALL.md](docs/INSTALL.md) : prerequis et installation
- [docs/RUN.md](docs/RUN.md) : commandes de lancement par scenario
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) : vue globale des couches
- [docs/NODES_AND_SERVICES.md](docs/NODES_AND_SERVICES.md) : noeuds, topics, services
- [docs/PARAMETERS.md](docs/PARAMETERS.md) : parametres configurables
- [docs/TESTS.md](docs/TESTS.md) : procedure de test
- [docs/FILE_REFERENCE.md](docs/FILE_REFERENCE.md) : role des fichiers principaux

## Structure code (resume)

- [pacr_solutions/pacr_solutions/path_planning.py](pacr_solutions/pacr_solutions/path_planning.py) : service `get_path`
- [pacr_solutions/pacr_solutions/path_following.py](pacr_solutions/pacr_solutions/path_following.py) : service `get_cmd`
- [pacr_solutions/pacr_solutions/task_planning.py](pacr_solutions/pacr_solutions/task_planning.py) : service `get_action`
- [pacr_solutions/pacr_solutions/astar.py](pacr_solutions/pacr_solutions/astar.py) : algo A*
- [pacr_solutions/pacr_solutions/rrt_star.py](pacr_solutions/pacr_solutions/rrt_star.py) : algo RRT*
- [pacr_solutions/pacr_solutions/controller.py](pacr_solutions/pacr_solutions/controller.py) : controle local + evitement
- [pacr_solutions/pacr_solutions/task_planner.py](pacr_solutions/pacr_solutions/task_planner.py) : MDP + Value Iteration
