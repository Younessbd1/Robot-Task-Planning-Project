# TP1 PACR - Note de conception

## 1. Objet du document
Ce document présente les choix d'architecture et d'implémentation retenus pour le TP1, dont l'objectif est de fournir un service de planification globale de trajectoire sur carte d'occupation.

Le rendu s'appuie sur l'implémentation existante du projet :
- noeud ROS2 : `pacr_solutions/pacr_solutions/path_planning.py`
- module algorithmique : `pacr_solutions/pacr_solutions/astar.py`

---

## 2. Résumé exécutif
Le TP1 est conçu autour d'un service `get_path` qui reçoit une pose de départ et une pose d'arrivée, puis renvoie une liste de points 2D.

La stratégie adoptée repose sur :
- l'utilisation de la costmap ROS (`OccupancyGrid`) comme unique source de vérité pour l'environnement,
- une représentation en grille avec graphe implicite,
- l'algorithme A* (heuristique euclidienne) pour garantir un bon compromis qualité/temps de calcul,
- une séparation stricte entre couche ROS (I/O) et couche algorithme (planification pure).

---

## 3. Architecture technique

```text
costmap (OccupancyGrid) ---> PathPlanningNode ---> GridMap interne
                                     |
                                     v
                            GridAStarPlanner (A*)
                                     |
                                     v
                   réponse GetPath : sequence<Point2D>
```

Rôle des composants :
- `PathPlanningNode` : gestion ROS2 (topics, service, paramètres, conversions).
- `GridAStarPlanner` : logique de planification (voisinage, coût, heuristique, reconstruction).

---

## 4. Réponses argumentées aux questions du TP1

### Q1. Quelle source de données utiliser pour construire l'espace de recherche ?
La source retenue est le topic `costmap` de type `nav_msgs/msg/OccupancyGrid`.

Justification :
- c'est la donnée la plus pertinente pour un planificateur global sur grille,
- elle intègre déjà la géométrie exploitable (obstacles, cellules libres, résolution, origine),
- elle est synchronisée avec la simulation et partagée par les autres composants de navigation,
- avec QoS `TRANSIENT_LOCAL`, le noeud récupère immédiatement la dernière carte disponible au démarrage.

Données complémentaires :
- `start` et `goal` proviennent de la requête `pacr_interfaces/srv/GetPath`,
- origine + résolution permettent la conversion monde <-> grille.

### Q2. Quel type de représentation employer ?
Représentation adoptée : graphe implicite en grille.

Définition :
- état : cellule discrète `(x, y)`,
- transitions : 8-connexité (voisins orthogonaux + diagonaux),
- coût : `1.0` en axial, `sqrt(2)` en diagonal.

Justification :
- alignement naturel avec `OccupancyGrid`,
- simplicité de mise en oeuvre et lisibilité de la solution,
- trajectoires plus réalistes qu'une 4-connexité,
- règle anti-corner-cutting pour éviter les diagonales passant entre obstacles.

### Q3. Quels topics, publications et services pour le noeud ?
Interface ROS2 du noeud `path_planning` :

| Type | Nom | Message/Service | Rôle |
|---|---|---|---|
| Souscription | `costmap` | `nav_msgs/msg/OccupancyGrid` | mise à jour de la carte interne |
| Service fourni | `get_path` | `pacr_interfaces/srv/GetPath` | calcul d'un chemin global |
| Publication | aucune | - | non nécessaire dans la version de base |

Justification :
- le besoin fonctionnel est requête/réponse, donc service plutôt que publication continue,
- architecture déterministe : un calcul par demande explicite,
- faible couplage avec l'affichage (visualisation gérée ailleurs).

### Q4. Quels sont les paramètres utiles ?
Paramètre implémenté :

| Paramètre | Défaut | Effet |
|---|---:|---|
| `free_threshold` | `50` | définit à partir de quelle valeur une cellule est considérée occupée |

Pourquoi ce paramètre est essentiel :
- il permet d'ajuster la robustesse face au bruit ou à l'inflation de carte,
- il évite de modifier le code pour des réglages de sécurité.

Paramètres d'extension recommandés:
- `allow_diagonal`,
- `unknown_is_occupied`,
- `heuristic_weight`.

### Q5. Le noeud doit-il avoir un état interne ?
Oui. Un état interne minimal est indispensable.

État retenu :
- la dernière costmap convertie en `GridMap`,
- l'instance `GridAStarPlanner` configurée.

Justification :
- sans carte mémorisée, le service ne peut pas répondre rapidement,
- ce cache réduit la latence de traitement des requêtes,
- il n'est pas nécessaire de persister l'historique des chemins.

### Q6. Créer un module séparé de planification ?
Oui, c'est une bonne pratique et elle est appliquée dans ce projet.

Découpage :
- `path_planning.py` : couche ROS2,
- `astar.py` : couche algorithmique pure.

Bénéfices :
- test unitaire plus simple de l'algorithme,
- maintenance facilitée (faible couplage),
- réutilisation possible du planificateur hors ROS,
- lisibilité améliorée pour le correcteur.

---

## 5. Scénario nominal de traitement
1. Le noeud reçoit une `costmap` et la convertit en `GridMap`.
2. Un client appelle `get_path(start, goal)`.
3. Le noeud convertit `start/goal` en coordonnées de grille.
4. A* calcule une route discrète.
5. Le chemin est reconverti en points du monde et renvoyé.

Cas d'échec gérés :
- carte indisponible,
- départ ou objectif occupé,
- absence de chemin atteignable.

---

## 6. Limites connues et perspectives
Limites actuelles :
- pas de lissage géométrique du chemin,
- pas de coût orienté dynamique robot (courbure, vitesse),
- décision locale d'évitement d'obstacle laissée au TP2.

Améliorations possibles :
- post-traitement de lissage,
- coût traversée dépendant de la costmap,
- replanification incrémentale en cas d'obstacle dynamique.

---
