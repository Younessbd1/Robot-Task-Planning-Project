# Planification de chemin (TP1) - Réponses aux questions

## 1. Objet du document
Ce document présente les choix de conception et d'implémentation retenus pour le TP1, dont l'objectif est de fournir un service ROS2 `get_path` capable de calculer un chemin global sur une carte d'occupation.

Le rendu s'appuie sur les fichiers suivants :
- Nœud ROS2 : `pacr_solutions/pacr_solutions/path_planning.py`
- Couche de sélection du planificateur : `pacr_solutions/pacr_solutions/planner.py`
- Couche algorithmique : `pacr_solutions/pacr_solutions/astar.py` et `pacr_solutions/pacr_solutions/rrt_star.py`
- Fichier launch de test TP1 : `pacr_solutions/launch/test_path_planning.launch.xml`

## 2. Résumé exécutif
Le service `get_path` reçoit une pose de départ et une pose d'arrivée, puis renvoie une liste ordonnée de points 2D.

La stratégie adoptée repose sur :
- la `costmap` ROS comme source de vérité de l'environnement,
- une représentation par grille d'occupation,
- une séparation stricte entre interface ROS et algorithmes de planification,
- un planificateur principal déterministe (A*) et un planificateur alternatif stochastique (RRT*) sélectionnable par paramètre.

## 3. Architecture technique

```text
/costmap (OccupancyGrid) ---> PathPlanningNode ---> GridMap interne
                                     |
                                     v
                         create_planner(planner_type)
                         /                         \
                        v                           v
                GridAStarPlanner               GridRRTStarPlanner
                        \                           /
                         v                         v
                   réponse service get_path : Point2D[]
```

Rôles des composants :
- `PathPlanningNode` : gère la souscription `costmap`, le service `get_path`, les paramètres et les conversions ROS.
- `GridAStarPlanner` : planification sur graphe implicite 8-connexe.
- `GridRRTStarPlanner` : planification stochastique continue avec vérification de collision.
- `planner.py` : fabrique qui instancie le bon planificateur selon `planner_type`.

## 4. Réponses aux questions du TP1

### Q1. Quelle source de données allez-vous utiliser pour construire votre espace de recherche ?
La source de données est le topic `/costmap` de type `nav_msgs/msg/OccupancyGrid`.

Justification :
- C'est la carte la plus pertinente pour la navigation globale (information d'occupation par cellule).
- Elle contient déjà les informations géométriques nécessaires (origine, résolution, dimensions, occupation).
- Elle est convertie en `GridMap` (`GridMap.from_msg`) pour exploiter les opérations utiles à la planification (`get`, `coll_free`, `sample_free`).

### Q2. Quel type de représentation allez-vous employer ?
Nous employons une représentation par grille d'occupation, puis une structure de recherche adaptée au planificateur.

Justification :
- La grille est la représentation naturelle de `OccupancyGrid`.
- En A*, le graphe est implicite, les nœuds sont les cellules libres et les transitions utilisent une connectivité 8.
- En RRT*, l'espace est exploré en continu par échantillonnage, avec validation de collision sur les segments.
- Cette approche reste cohérente avec le cours (planification déterministe et stochastique) tout en restant exploitable dans ROS.

### Q3. Quels sont les topics auxquels votre nœud doit souscrire, les topics sur lesquels publier, et les services qu'il doit fournir ?
Le nœud `path_planning` :
- souscrit à `/costmap`,
- ne publie pas de topic,
- fournit le service `get_path`.

Détails :
- Souscription :
  - topic : `/costmap`
  - type : `nav_msgs/msg/OccupancyGrid`
  - QoS : `TRANSIENT_LOCAL` + `RELIABLE`, afin de récupérer le dernier message de carte même si le nœud démarre après l'éditeur (`grid_map_pub`).
- Service :
  - nom : `get_path`
  - type : `pacr_interfaces/srv/GetPath`
  - entrée : `start`, `goal` (Pose2D)
  - sortie : `path` (liste de Point2D), vide si aucun chemin n'est trouvé.
- Publication :
  - aucune dans ce nœud (la visualisation de trajectoire est gérée par le nœud de test).

### Q4. Quels sont les paramètres utiles ?
Les paramètres utiles sont ceux qui pilotent le choix de l'algorithme et la définition de l'espace libre.

Paramètres implémentés :

| Paramètre | Valeur par défaut | Rôle |
|---|---:|---|
| `planner_type` | `astar` | sélectionne l'algorithme (`astar` ou `rrt_star`) |
| `free_threshold` | `50` | seuil d'occupation pour considérer une cellule comme libre |
| `rrt_step_size` | `0.7` | longueur max d'une extension RRT* |
| `rrt_goal_tolerance` | `0.6` | distance d'acceptation vers le but |
| `rrt_max_iterations` | `4000` | budget d'itérations (critère d'arrêt anytime) |
| `rrt_neighbor_radius` | `1.5` | rayon de voisinage pour choix parent/rewiring |
| `rrt_goal_sample_rate` | `0.10` | probabilité d'échantillonner le but |
| `rrt_rng_seed` | `-1` | graine aléatoire (reproductibilité si >= 0) |

Justification :
- Ces paramètres permettent d'ajuster robustesse, qualité de chemin et temps de calcul sans modifier le code.
- Ils couvrent les besoins des deux approches (déterministe et stochastique).

### Q5. Votre nœud doit-il avoir un état interne ? Si oui, que doit-il contenir ?
Oui, un état interne minimal est nécessaire.

État retenu :
- `self.costmap` : dernière carte reçue, utilisée par les appels `get_path`.
- `self.planner` : instance du planificateur créée au démarrage selon les paramètres.

Justification :
- Sans carte mémorisée, le nœud ne peut pas calculer de chemin.
- Garder le planificateur en mémoire évite de le recréer à chaque requête.
- Cet état est suffisant pour un service synchrone de planification globale.

### Q6. Voulez-vous créer un module séparé contenant une classe de planification ainsi que les fonctions dont elle aurait besoin ?
Oui, nous avons choisi de créer un module séparé de planification.

Justification :
- Le nœud ROS gère l'I/O (topics, service, conversion des messages), pas l'algorithme lui-même.
- Les algorithmes sont testables unitairement sans dépendance ROS.
- Le code est plus maintenable et plus évolutif (ajout d'un nouveau planificateur plus simple).

Organisation choisie :
- `path_planning.py` : couche ROS (service, callback, QoS, paramètres).
- `planner.py` : fabrique et contrat commun des planificateurs.
- `astar.py` : algorithme A* sur grille.
- `rrt_star.py` : algorithme RRT* continu avec collision checking.

## 5. Conclusion, limites et perspectives

### Conclusion
Le travail réalisé pour le TP1 répond aux objectifs fixés :
- le nœud `path_planning` répond au service `get_path`,
- la carte `costmap` est bien prise en compte,
- un chemin est retourné quand il existe, sinon la liste est vide.

### Limites de la solution actuelle
- Le chemin retourné est une suite de points (pas de lissage avancé).
- Le planificateur global ne gère pas directement les obstacles dynamiques.
- Les performances peuvent varier selon le planificateur choisi (`astar` ou `rrt_star`).

### Perspectives d'amélioration
- Ajouter un lissage simple du chemin.
- Fixer une configuration par défaut claire pour `astar` et `rrt_star`.
- Ajouter quelques tests de scénarios supplémentaires (cartes simples et cas limites).
