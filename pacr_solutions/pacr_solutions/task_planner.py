"""Planification de taches via MDP et iteration sur la valeur."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

from pacr_interfaces.srv import GetAction


TaskState = tuple[int, int]


class TaskAction(IntEnum):
    """Actions possibles pour le service ``get_action``."""

    PICK = GetAction.Response.PICK
    PLACE = GetAction.Response.PLACE
    TRANSFORM = GetAction.Response.TRANSFORM
    WAIT = GetAction.Response.WAIT
    GOTO_START1 = GetAction.Response.GOTO_START1
    GOTO_START2 = GetAction.Response.GOTO_START2
    GOTO_WORKSHOP1 = GetAction.Response.GOTO_WORKSHOP1
    GOTO_WORKSHOP2 = GetAction.Response.GOTO_WORKSHOP2
    GOTO_INTERMEDIARY1 = GetAction.Response.GOTO_INTERMEDIARY1
    GOTO_INTERMEDIARY2 = GetAction.Response.GOTO_INTERMEDIARY2
    GOTO_INTERMEDIARY3 = GetAction.Response.GOTO_INTERMEDIARY3


@dataclass(frozen=True)
class ParametresDuree:
    """Durees des actions metier."""

    pick: float
    place: float
    transform: float
    wait: float
    goto_speed_mps: float
    goto_overhead_s: float


class ModeleMDPTaskPlanning:
    """Modele MDP de planification de taches."""

    LOCATIONS: tuple[int, ...] = (
        GetAction.Request.R_START1,
        GetAction.Request.R_START2,
        GetAction.Request.R_WORKSHOP1,
        GetAction.Request.R_WORKSHOP2,
        GetAction.Request.R_INTERMEDIARY1,
        GetAction.Request.R_INTERMEDIARY2,
        GetAction.Request.R_INTERMEDIARY3,
        GetAction.Request.R_OTHER,
    )

    OBJECT_STATES: tuple[int, ...] = (
        GetAction.Request.O_START1,
        GetAction.Request.O_START2,
        GetAction.Request.O_CARRIED_UNTRANSFORMED,
        GetAction.Request.O_CARRIED_TRANSFORMED,
    )

    ACTIONS: tuple[TaskAction, ...] = tuple(TaskAction)

    GOTO_ACTION_TO_LOCATION: dict[TaskAction, int] = {
        TaskAction.GOTO_START1: GetAction.Request.R_START1,
        TaskAction.GOTO_START2: GetAction.Request.R_START2,
        TaskAction.GOTO_WORKSHOP1: GetAction.Request.R_WORKSHOP1,
        TaskAction.GOTO_WORKSHOP2: GetAction.Request.R_WORKSHOP2,
        TaskAction.GOTO_INTERMEDIARY1: GetAction.Request.R_INTERMEDIARY1,
        TaskAction.GOTO_INTERMEDIARY2: GetAction.Request.R_INTERMEDIARY2,
        TaskAction.GOTO_INTERMEDIARY3: GetAction.Request.R_INTERMEDIARY3,
    }

    LOCATION_CENTROIDS: dict[int, tuple[float, float]] = {
        GetAction.Request.R_START1: (4.1, -16.35),
        GetAction.Request.R_START2: (-4.1, -16.35),
        GetAction.Request.R_WORKSHOP1: (5.0, 13.25),
        GetAction.Request.R_WORKSHOP2: (-5.0, 13.25),
        GetAction.Request.R_INTERMEDIARY1: (6.5, 5.0),
        GetAction.Request.R_INTERMEDIARY2: (0.0, 5.0),
        GetAction.Request.R_INTERMEDIARY3: (-10.0, 5.0),
        GetAction.Request.R_OTHER: (0.0, 0.0),
    }

    def __init__(
        self,
        *,
        invalid_action_penalty: float,
        durees: ParametresDuree,
    ):
        if invalid_action_penalty < 0.0:
            raise ValueError('invalid_action_penalty doit etre >= 0.')
        if durees.pick <= 0.0 or durees.place <= 0.0:
            raise ValueError('Les durees pick/place doivent etre > 0.')
        if durees.transform <= 0.0 or durees.wait <= 0.0:
            raise ValueError('Les durees transform/wait doivent etre > 0.')
        if durees.goto_speed_mps <= 0.0:
            raise ValueError('goto_speed_mps doit etre > 0.')
        if durees.goto_overhead_s < 0.0:
            raise ValueError('goto_overhead_s doit etre >= 0.')

        self.invalid_action_penalty = invalid_action_penalty
        self.durees = durees

        self._starts = {
            GetAction.Request.R_START1,
            GetAction.Request.R_START2,
        }
        self._workshops = {
            GetAction.Request.R_WORKSHOP1,
            GetAction.Request.R_WORKSHOP2,
        }

        self._adjacence = self._construire_graphe_goto()

        self.etats: list[TaskState] = [
            (location, objet)
            for location in self.LOCATIONS
            for objet in self.OBJECT_STATES
        ]
        self._etats_set = set(self.etats)

    def etat_est_supporte(self, etat: TaskState) -> bool:
        """Indique si un etat appartient a l'espace d'etats MDP."""
        return etat in self._etats_set

    def actions_disponibles(self, etat: TaskState) -> list[TaskAction]:
        """Retourne les actions valides dans un etat."""
        return [
            action for action in self.ACTIONS
            if self.est_action_valide(etat, action)
        ]

    def est_action_valide(self, etat: TaskState, action: TaskAction) -> bool:
        """Verifie les preconditions de l'action."""
        location, object_state = etat

        if action == TaskAction.WAIT:
            return True

        if action == TaskAction.PICK:
            return (
                (
                    location == GetAction.Request.R_START1
                    and object_state == GetAction.Request.O_START1
                )
                or
                (
                    location == GetAction.Request.R_START2
                    and object_state == GetAction.Request.O_START2
                )
            )

        if action == TaskAction.TRANSFORM:
            return (
                object_state == GetAction.Request.O_CARRIED_UNTRANSFORMED
                and location in self._workshops
            )

        if action == TaskAction.PLACE:
            return (
                object_state == GetAction.Request.O_CARRIED_TRANSFORMED
                and location in self._starts
            )

        if action in self.GOTO_ACTION_TO_LOCATION:
            target = self.GOTO_ACTION_TO_LOCATION[action]
            if location == GetAction.Request.R_OTHER:
                return target == GetAction.Request.R_INTERMEDIARY2
            return target in self._adjacence.get(location, set())

        return False

    def transition(
        self,
        etat: TaskState,
        action: TaskAction,
    ) -> dict[TaskState, float]:
        """Retourne la distribution de transition ``P(s' | s, a)``."""
        if not self.est_action_valide(etat, action):
            return {etat: 1.0}

        location, object_state = etat

        if action == TaskAction.WAIT:
            return {etat: 1.0}

        if action == TaskAction.PICK:
            return {
                (location, GetAction.Request.O_CARRIED_UNTRANSFORMED): 1.0,
            }

        if action == TaskAction.TRANSFORM:
            return {
                (location, GetAction.Request.O_CARRIED_TRANSFORMED): 1.0,
            }

        if action == TaskAction.PLACE:
            return {
                (location, GetAction.Request.O_START1): 0.5,
                (location, GetAction.Request.O_START2): 0.5,
            }

        target = self.GOTO_ACTION_TO_LOCATION[action]
        return {(target, object_state): 1.0}

    def recompense(self, etat: TaskState, action: TaskAction) -> float:
        """Retourne la recompense immediate ``R(s, a)``."""
        score = -self._duree_action(etat, action)
        if not self.est_action_valide(etat, action):
            score -= self.invalid_action_penalty
        return score

    def _duree_action(self, etat: TaskState, action: TaskAction) -> float:
        """Calcule la duree attendue associee a une action."""
        if action == TaskAction.PICK:
            return self.durees.pick
        if action == TaskAction.PLACE:
            return self.durees.place
        if action == TaskAction.TRANSFORM:
            return self.durees.transform
        if action == TaskAction.WAIT:
            return self.durees.wait

        location, _ = etat
        target = self.GOTO_ACTION_TO_LOCATION[action]
        distance = self._distance_locations(location, target)
        return (
            distance / self.durees.goto_speed_mps
            + self.durees.goto_overhead_s
        )

    def _distance_locations(self, source: int, target: int) -> float:
        """Distance euclidienne entre deux centroïdes logiques."""
        sx, sy = self.LOCATION_CENTROIDS[source]
        tx, ty = self.LOCATION_CENTROIDS[target]
        return math.hypot(tx - sx, ty - sy)

    def _construire_graphe_goto(self) -> dict[int, set[int]]:
        """Construit l'adjacence des deplacements GOTO autorises."""
        edges = (
            (GetAction.Request.R_START1, GetAction.Request.R_INTERMEDIARY1),
            (GetAction.Request.R_START2, GetAction.Request.R_INTERMEDIARY3),
            (GetAction.Request.R_WORKSHOP1, GetAction.Request.R_INTERMEDIARY1),
            (GetAction.Request.R_WORKSHOP2, GetAction.Request.R_INTERMEDIARY3),
            (
                GetAction.Request.R_INTERMEDIARY1,
                GetAction.Request.R_INTERMEDIARY2,
            ),
            (
                GetAction.Request.R_INTERMEDIARY2,
                GetAction.Request.R_INTERMEDIARY3,
            ),
        )

        adjacence: dict[int, set[int]] = {loc: set() for loc in self.LOCATIONS}
        for src, dst in edges:
            adjacence[src].add(dst)
            adjacence[dst].add(src)
        return adjacence


class ValueIterationSolver:
    """Resolution d'un MDP par iteration sur la valeur."""

    def __init__(
        self,
        *,
        modele: ModeleMDPTaskPlanning,
        gamma: float,
        epsilon: float,
        max_iterations: int,
    ):
        if not (0.0 < gamma < 1.0):
            raise ValueError('gamma doit etre strictement dans ]0, 1[.')
        if epsilon <= 0.0:
            raise ValueError('epsilon doit etre > 0.')
        if max_iterations <= 0:
            raise ValueError('max_iterations doit etre > 0.')

        self.modele = modele
        self.gamma = gamma
        self.epsilon = epsilon
        self.max_iterations = max_iterations

    def solve(
        self,
    ) -> tuple[dict[TaskState, float], dict[TaskState, TaskAction], int, float]:
        """Calcule ``V`` et ``pi`` et retourne des infos de convergence."""
        values: dict[TaskState, float] = {
            etat: 0.0 for etat in self.modele.etats
        }
        policy: dict[TaskState, TaskAction] = {
            etat: TaskAction.WAIT for etat in self.modele.etats
        }

        delta = 0.0
        for iteration in range(1, self.max_iterations + 1):
            delta = 0.0
            new_values: dict[TaskState, float] = {}

            for etat in self.modele.etats:
                actions = self.modele.actions_disponibles(etat)
                if not actions:
                    actions = [TaskAction.WAIT]

                meilleure_action = TaskAction.WAIT
                meilleure_valeur = -math.inf

                for action in actions:
                    q_value = self.modele.recompense(etat, action)
                    transitions = self.modele.transition(etat, action)
                    q_value += self.gamma * sum(
                        probabilite * values[etat_suivant]
                        for etat_suivant, probabilite in transitions.items()
                    )

                    if q_value > meilleure_valeur:
                        meilleure_valeur = q_value
                        meilleure_action = action

                new_values[etat] = meilleure_valeur
                policy[etat] = meilleure_action
                delta = max(delta, abs(meilleure_valeur - values[etat]))

            values = new_values
            if delta < self.epsilon:
                return values, policy, iteration, delta

        return values, policy, self.max_iterations, delta




class TaskPlannerMDP:
    """Facade de haut niveau pour obtenir l'action optimale."""

    def __init__(
        self,
        *,
        gamma: float,
        epsilon: float,
        max_iterations: int,
        invalid_action_penalty: float,
        durees: ParametresDuree,
    ):
        self.gamma = gamma
        self.modele = ModeleMDPTaskPlanning(
            invalid_action_penalty=invalid_action_penalty,
            durees=durees,
        )
        solver = ValueIterationSolver(
            modele=self.modele,
            gamma=gamma,
            epsilon=epsilon,
            max_iterations=max_iterations,
        )
        self.values, self.policy, self.iterations, self.delta = solver.solve()

    def etat_est_supporte(
        self,
        robot_location: int,
        object_state: int,
    ) -> bool:
        """Indique si l'etat appartient au modele nominal."""
        etat = (robot_location, object_state)
        return self.modele.etat_est_supporte(etat)

    def action_est_supportee(self, action: int) -> bool:
        """Indique si l'entier correspond a une action valide."""
        try:
            TaskAction(action)
            return True
        except ValueError:
            return False

    def compute_action(self, robot_location: int, object_state: int) -> int:
        """Retourne l'action optimale pour l'etat fourni."""
        if object_state == GetAction.Request.O_NO_OBJECT:
            return int(TaskAction.WAIT)

        etat = (robot_location, object_state)
        if not self.modele.etat_est_supporte(etat):
            return int(TaskAction.WAIT)

        action = self.policy.get(etat, TaskAction.WAIT)
        if action != TaskAction.WAIT:
            return int(action)

        # Evite la politique triviale "attendre" quand une action metier
        # valide existe (cas classique d'un cout pur negatif en horizon infini).
        meilleure = self._meilleure_action_non_wait(etat)
        if meilleure is None:
            return int(TaskAction.WAIT)
        return int(meilleure)

    def _meilleure_action_non_wait(self, etat: TaskState) -> TaskAction | None:
        actions = [
            action
            for action in self.modele.actions_disponibles(etat)
            if action != TaskAction.WAIT
        ]
        if not actions:
            return None

        meilleure_action = actions[0]
        meilleure_q = self._q_value(etat, meilleure_action)
        for action in actions[1:]:
            q_value = self._q_value(etat, action)
            if q_value > meilleure_q:
                meilleure_q = q_value
                meilleure_action = action

        return meilleure_action

    def _q_value(self, etat: TaskState, action: TaskAction) -> float:
        recompense = self.modele.recompense(etat, action)
        transitions = self.modele.transition(etat, action)
        return recompense + self.gamma * sum(
            probabilite * self.values[etat_suivant]
            for etat_suivant, probabilite in transitions.items()
        )
