# Planification de taches - Questions et reponses

## Q1. Comment representer l'etat du systeme ?
Etat retenu: `TaskState = (robot_location, object_state)`.
C'est une representation compacte et suffisante pour la version nominale.

## Q2. Quelles actions sont disponibles selon l'etat ?
Actions disponibles:
- `WAIT`
- `PICK`
- `PLACE`
- `TRANSFORM`
- `GOTO_START1`, `GOTO_START2`, `GOTO_WORKSHOP1`, `GOTO_WORKSHOP2`, `GOTO_INTERMEDIARY1`, `GOTO_INTERMEDIARY2`, `GOTO_INTERMEDIARY3`

Les preconditions sont verifiees dans `est_action_valide(...)`.

## Q3. Quelle fonction de transition est utilisee ?
Transitions:
- action invalide: self-loop
- `WAIT`: self-loop
- `PICK`: objet porte non transforme
- `TRANSFORM`: objet porte transforme
- `PLACE`: transition stochastique 50/50 vers une nouvelle commande
- `GOTO_*`: transition deterministe vers la location cible

## Q4. Quelle fonction de recompense est utilisee ?
La recompense est basee sur le cout temporel:
- `R(s,a) = -duree(action)`
- penalite supplementaire si action invalide (`invalid_action_penalty`)
- bonus sur `PLACE` valide (`completion_bonus`) pour favoriser la completion des cycles

## Q5. Comment estimer la duree des deplacements ?
Pour `GOTO_*`:
- distance euclidienne entre centrodes logiques
- duree = `distance / goto_speed_mps + goto_overhead_s`

## Q6. Comment calculer la strategie optimale ?
Strategie calculee par Value Iteration:
- parametres: `gamma`, `epsilon`, `max_iterations`
- resultat: `values` et `policy`

## Q7. Quelles classes ont ete implementees ?
Classes reparties dans:
- [task_planner.py](pacr_solutions/pacr_solutions/task_planner.py)
- [task_planning.py](pacr_solutions/pacr_solutions/task_planning.py)

Classes principales:
- `TaskAction`
- `ParametresDuree`
- `ModeleMDPTaskPlanning`
- `ValueIterationSolver`
- `TaskPlannerMDP`
- `TaskPlanningNode`

## Q8. Quel service est fourni et comment il est utilise ?
Service fourni: `get_action`.
Le noeud construit la politique au demarrage puis renvoie l'action optimale pour l'etat courant a chaque requete.

## Q9. Quelles limites de la version actuelle ?
La version nominale utilise surtout `controlled_robot_location` et `object_state`.
Les entrees continues (`controlled_robot_pose`, `concurrent_robot_pose`, `workshop_state`) ne sont pas encore exploitees dans la decision MDP.

## Conclusion
La planification de taches est solide et integree:
- MDP coherent
- politique calculee automatiquement par Value Iteration
- service `get_action` fonctionnel dans la chaine complete
