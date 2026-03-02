# Suivi de chemin (TP2) - Réponses aux questions

## 1. Objet du document
Ce document présente les choix de conception et d'implémentation retenus pour le TP2, dont l'objectif est de fournir un service ROS2 `get_cmd` capable de calculer une commande de vitesse pour suivre un chemin tout en évitant les obstacles proches.

Le rendu s'appuie sur les fichiers suivants :
- Nœud ROS2 : `pacr_solutions/pacr_solutions/path_following.py`
- Couche algorithmique : `pacr_solutions/pacr_solutions/controller.py`
- Fichier launch de test TP2 : `pacr_solutions/launch/test_goto.launch.xml`

## 2. Réponses aux questions du TP2

## Q1. Quels sont les canaux (topics) auxquels votre nœud doit souscrire, ceux sur lesquels il doit publier, et les services qu'il doit fournir ?
Le nœud `path_following` :
- souscrit au topic `/controlled_robot/scan` de type `sensor_msgs/msg/LaserScan` ;
- ne publie pas de topic ;
- fournit le service `get_cmd` de type `pacr_interfaces/srv/GetCmd`.

Le choix de ne pas publier de commande directement est volontaire : le nœud répond au service, puis le nœud d'exécution/test applique la commande sur `/controlled_robot/cmd_vel`.

## Q2. De quels paramètres allez-vous avoir besoin ?
Les paramètres nécessaires sont ceux qui pilotent le suivi de trajectoire, l'évitement local et la robustesse en cas de blocage.

Paramètres implémentés :

| Paramètre | Valeur par défaut | Rôle |
|---|---:|---|
| `v_max` | `0.5` | vitesse linéaire maximale |
| `w_max` | `1.0` | vitesse angulaire maximale |
| `lookahead_distance` | `0.6` | distance du point de visée sur le chemin |
| `goal_tolerance` | `0.15` | seuil de validation de la position finale |
| `angle_tolerance` | `0.15` | seuil de validation de l'orientation finale |
| `forward_angle_threshold` | `0.5` | au-delà de cet angle, le robot tourne d'abord |
| `kp_v` | `0.8` | gain proportionnel sur la vitesse linéaire |
| `kp_w` | `1.8` | gain proportionnel sur la vitesse angulaire |
| `obstacle_stop_distance` | `0.55` | distance frontale de stop |
| `obstacle_slow_distance` | `1.1` | distance frontale de ralentissement |
| `obstacle_emergency_distance` | `0.35` | distance frontale de recul d'urgence |
| `obstacle_turn_gain` | `2.0` | intensité de rotation en évitement |
| `reverse_speed` | `0.18` | vitesse de recul |
| `escape_turn_hold_steps` | `12` | nombre de cycles de maintien du sens de rotation |
| `escape_clearance_hysteresis` | `0.06` | hystérésis de sortie d'évitement |
| `escape_side_balance_tolerance` | `0.12` | tolérance avant de choisir gauche/droite |
| `deadlock_cycle_threshold` | `6` | cycles bloqués avant mode anti-blocage |
| `deadlock_speed_epsilon` | `0.03` | seuil de vitesse pour détecter un blocage |
| `deadlock_reverse_steps` | `16` | durée du recul forcé anti-blocage |
| `max_linear_accel` | `0.8` | limite d'accélération linéaire |
| `max_angular_accel` | `2.5` | limite d'accélération angulaire |
| `control_frequency` | `10.0` | fréquence de contrôle utilisée pour les limites dynamiques |
| `front_sector_half_angle` | `0.40` | demi-angle du secteur frontal analysé |
| `scan_topic` | `/controlled_robot/scan` | topic laser configurable |

Ces paramètres sont utiles car ils permettent d'ajuster la sécurité, la fluidité de mouvement et la robustesse sans modifier le code.

## Q3. Voulez-vous créer une classe séparée contenant une classe de contrôle ainsi que les fonctions dont elle aurait besoin ?
Oui.

La séparation retenue est :
- `path_following.py` pour la couche ROS (service, souscription, paramètres, conversions) ;
- `controller.py` pour la logique de commande (suivi, évitement, anti-blocage).

Cette séparation rend le code plus lisible, plus testable et plus facile à faire évoluer.

## Q4. Votre nœud (et votre contrôleur) doit-il avoir des champs ? Si oui, lesquels ?
Oui, un état interne est nécessaire.

Dans `PathFollowingNode` :
- `last_scan` : dernier scan laser reçu ;
- `front_sector_half_angle` : largeur du secteur frontal ;
- `controller` : instance du contrôleur local.

Dans `PathFollowingController` :
- `_path_signature` : détecte un nouveau chemin ;
- `_progress_idx` : suit l'avancement sur le chemin ;
- `_escape_turn_sign` : mémorise le sens de rotation en évitement ;
- `_escape_steps_remaining` : maintien de ce sens pendant plusieurs cycles ;
- `_blocked_cycles` : compte les cycles bloqués en zone de stop ;
- `_forced_reverse_steps_remaining` : force un recul prolongé pour casser un face-à-face.

Ces champs évitent les oscillations, stabilisent les décisions locales et améliorent le déblocage en situation contrainte.

## 3. Conclusion, limites et perspectives

### Conclusion
Le nœud répond correctement au service `get_cmd`, suit le chemin fourni dans la requête et applique un évitement réactif des obstacles proches.  
Le mécanisme anti-blocage améliore le comportement en face-à-face.

### Limites
- Le contrôle reste réactif (pas de planification locale complète) ;
- En environnement très contraint, des contacts et glissements restent possibles ;
- Le comportement dépend du réglage des paramètres.

### Perspectives
- Ajouter des tests unitaires dédiés au contrôleur TP2 ;
- Améliorer le traitement des situations très symétriques (couloirs étroits, face-à-face prolongés) ;
- Affiner encore le tuning pour un compromis stabilité/réactivité plus robuste.
