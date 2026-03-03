# Planification de tâches (TP3) - Réponses aux questions

## 1. Objet du document
Ce document présente les choix de conception et d'implémentation retenus pour le TP3, dont l'objectif est de fournir un service ROS2 `get_action` capable de retourner l'action discrète optimale en fonction de l'état logique courant.

Le rendu s'appuie sur les fichiers suivants :
- Nœud ROS2 : `pacr_solutions/pacr_solutions/task_planning.py`
- Couche algorithmique : `pacr_solutions/pacr_solutions/task_planner.py`
- Fichier launch de test TP3 : `pacr_solutions/launch/test_task_planning.launch.xml`

## 2. Réponses aux questions du TP3

### Q1. Comment représenter l'état du système ?
L'état est représenté par un tuple `TaskState = (robot_location, object_state)`.

Justification :
- `robot_location` est la position logique du robot (`R_START1`, `R_INTERMEDIARY2`, etc.).
- `object_state` décrit l'état de la commande (`O_START1`, `O_CARRIED_UNTRANSFORMED`, etc.).
- Cette représentation respecte la limitation demandée dans le TP3 de base : utiliser principalement la position logique et l'état de l'objet.

### Q2. Quelles sont les actions disponibles en fonction de l'état du système ?
Les actions considérées sont :
- `PICK`, `PLACE`, `TRANSFORM`, `WAIT`
- `GOTO_START1`, `GOTO_START2`, `GOTO_WORKSHOP1`, `GOTO_WORKSHOP2`, `GOTO_INTERMEDIARY1`, `GOTO_INTERMEDIARY2`, `GOTO_INTERMEDIARY3`

Les préconditions sont vérifiées par `est_action_valide` :
- `PICK` uniquement si le robot est sur le bon dépôt de départ du nouvel objet.
- `TRANSFORM` uniquement si l'objet porté n'est pas transformé et que le robot est sur un atelier.
- `PLACE` uniquement si l'objet porté est transformé et que le robot est sur un dépôt de départ.
- `GOTO_*` uniquement sur les arcs logiques autorisés par le graphe de déplacement.

### Q3. Quelle est la fonction de transition du système ?
La fonction `transition(s, a)` retourne une distribution `P(s'|s,a)` :
- action invalide : boucle sur le même état (`self-loop`),
- `WAIT` : `self-loop`,
- `PICK` : passage à `O_CARRIED_UNTRANSFORMED`,
- `TRANSFORM` : passage à `O_CARRIED_TRANSFORMED`,
- `PLACE` : génération stochastique uniforme de la commande suivante (`O_START1` ou `O_START2` avec probabilité 0.5),
- `GOTO_*` : transition déterministe vers le lieu cible.

Cette modélisation est conforme au cycle de vie de la commande décrit dans le sujet.

### Q4. Quelle est la fonction de récompense à utiliser ?
La récompense est basée sur un coût en temps :
- `R(s,a) = -duree(s,a)`,
- pénalité additionnelle pour action invalide : `invalid_action_penalty`,
- bonus sur `PLACE` valide : `completion_bonus`.

Interprétation :
- minimiser le temps moyen des cycles de commande,
- éviter les actions invalides,
- encourager la complétion d'une commande.

### Q5. Comment estimer les durées manquantes ?
Les durées fixes sont paramétrées :
- `pick=5s`, `place=5s`, `transform=10s`, `wait=1s`.

Pour les déplacements `GOTO_*`, la durée est estimée par :
- une distance euclidienne entre centroïdes logiques,
- puis `duree = distance / goto_speed_mps + goto_overhead_s`.

Cette estimation donne un coût de déplacement continu tout en gardant un MDP discret.

### Q6. Comment calculer la stratégie optimale ?
La stratégie est calculée par itération sur la valeur (Value Iteration) :
- initialisation de `V(s)=0`,
- mise à jour de Bellman sur toutes les actions valides par état,
- extraction de la meilleure action (politique),
- arrêt à convergence (`delta < epsilon`) ou à `max_iterations`.

Sorties stockées :
- `values` : valeur de chaque état,
- `policy` : meilleure action pour chaque état.

### Q7. Quelles classes sont définies/réutilisées ?
Classes implémentées :
- `TaskAction` : énumération des actions `GetAction`,
- `ParametresDuree` : regroupement des coûts temporels,
- `ModeleMDPTaskPlanning` : définition du MDP (`etats`, `actions`, `transition`, `recompense`),
- `ValueIterationSolver` : résolution du MDP,
- `TaskPlannerMDP` : façade de décision,
- `TaskPlanningNode` : intégration ROS2 du service `get_action`.

Ce découpage sépare proprement la couche ROS et la couche algorithmique.

### Q8. Quels services/méthodes le nœud ROS propose-t-il ?
Le nœud `task_planning` fournit le service :
- `get_action` (`pacr_interfaces/srv/GetAction`).

Fonctionnement :
- la politique MDP est calculée une fois au démarrage,
- à chaque requête, le nœud lit l'état logique reçu et renvoie l'action optimale,
- en cas d'état hors modèle ou incohérent, repli vers `WAIT`.

### Q9. À quel moment les classes Python sont-elles utilisées dans le nœud ROS ?
Utilisation dans le cycle de vie du nœud :
- au démarrage (`__init__`) : création du planificateur MDP et calcul de la politique,
- à chaque callback `get_action` : interrogation de la politique via `compute_action`,
- aucun recalcul de politique par requête, pour garder un temps de réponse faible.

## 3. Conclusion, limites et perspectives

### Conclusion
La solution TP3 est fonctionnelle et intégrée dans la chaîne complète :
- le service `get_action` est correctement fourni,
- la décision est basée sur un MDP explicite,
- la politique optimale est calculée automatiquement par Value Iteration.

### Limites de la version actuelle
- la version nominale se limite volontairement à `(robot_location, object_state)`,
- `controlled_robot_pose`, `concurrent_robot_pose` et `workshop_state` ne sont pas encore exploités dans la décision,
- l'action `GOTO_OTHER` n'est pas prise en charge dans le modèle de base.

### Perspectives d'amélioration
- étendre l'état pour tenir compte du robot concurrent et des ateliers occupés,
- comparer plusieurs modèles de coût de déplacement (distance, temps observé en simulation),
- ajouter des tests unitaires supplémentaires sur les politiques attendues pour des états critiques.
