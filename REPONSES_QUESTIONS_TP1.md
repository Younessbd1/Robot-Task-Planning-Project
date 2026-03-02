# Planification de chemin - Questions et reponses

## Q1. Quelle source de donnees est utilisee pour construire l'espace de recherche ?
La source principale est la costmap publiee par la simulation sur le topic `costmap`.
Le noeud convertit `OccupancyGrid` en `GridMap` via `GridMap.from_msg(...)`.

## Q2. Quel type de representation est employe ?
La representation principale est une grille d'occupation avec seuil `free_threshold`.
La recherche se fait:
- en A*: graphe implicite sur cellules libres, connectivite 8, cout axial/diagonal
- en RRT* (extension): arbre de points continus, collisions verifiees avec `coll_free`

## Q3. Quels topics/services pour le noeud ?
Pour `path_planning`:
- souscription: `costmap`
- publication: aucune
- service fourni: `get_path` (`pacr_interfaces/srv/GetPath`)

## Q4. Quels parametres utiles ?
Parametres implementes:
- communs: `planner_type`, `free_threshold`
- RRT*: `rrt_step_size`, `rrt_goal_tolerance`, `rrt_max_iterations`, `rrt_neighbor_radius`, `rrt_goal_sample_rate`, `rrt_rng_seed`

## Q5. Le noeud doit-il avoir un etat interne ?
Oui.
Etat minimal:
- `self.costmap`: derniere carte recue
- `self.planner`: instance du planificateur choisi

## Q6. Faut-il separer l'algorithme du noeud ROS ?
Oui.
Separation retenue:
- interface ROS: [path_planning.py](pacr_solutions/pacr_solutions/path_planning.py)
- algorithmes: [astar.py](pacr_solutions/pacr_solutions/astar.py), [rrt_star.py](pacr_solutions/pacr_solutions/rrt_star.py)
- fabrique: [planner.py](pacr_solutions/pacr_solutions/planner.py)

## Conclusion
La solution est propre et coherente:
- service `get_path` fonctionnel
- architecture claire (ROS separe de l'algorithmique)
- support de deux planificateurs via le meme contrat de service
