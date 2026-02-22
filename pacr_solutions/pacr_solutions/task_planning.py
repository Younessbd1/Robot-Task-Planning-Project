"""
Nous avons implémenté un noeud de planification de tâches TP3
avec un MDP et l'algorithme d'itération sur la valeur.

On a implémenté la version simplifiée du TP3 :
- l'entrée utilise seulement `controlled_robot_location`
  et `object_state`,
- la sortie renvoie une action discrète (sans `GOTO_OTHER`),
- les informations du robot concurrent ne sont pas utilisées
  dans la décision.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Mapping, Optional, Set, Tuple

import rclpy
from pacr_interfaces.srv import GetAction
from rclpy.node import Node


@dataclass(frozen=True)
class TaskState:
    """Nous avons modélisé un état MDP avec lieu logique et état objet."""

    robot_location: int
    object_state: int


@dataclass(frozen=True)
class LogicalLocation:
    """On a implémenté ces coordonnées 2D pour estimer les durées de trajet."""

    x: float
    y: float


class TaskPlanningMDP:
    """Nous avons implémenté un modèle MDP fini pour TP3."""

    def __init__(
        self,
        *,
        locations: Mapping[int, LogicalLocation],
        neighbors: Mapping[int, List[int]],
        goto_action_by_target: Mapping[int, int],
        wait_action: int,
        pick_action: int,
        place_action: int,
        transform_action: int,
        r_start1: int,
        r_start2: int,
        r_workshop1: int,
        r_workshop2: int,
        o_no_object: int,
        o_start1: int,
        o_start2: int,
        o_carried_untransformed: int,
        o_carried_transformed: int,
        wait_duration: float,
        pick_duration: float,
        place_duration: float,
        transform_duration: float,
        navigation_speed: float,
        navigation_overhead: float,
        completion_reward: float,
    ):
        """Nous avons initialisé les constantes du modèle et des actions."""
        self.locations = dict(locations)
        self.neighbors = {
            location: sorted(set(targets))
            for location, targets in neighbors.items()
        }
        self.goto_action_by_target = dict(goto_action_by_target)
        self.goto_target_by_action = {
            action: target
            for target, action in self.goto_action_by_target.items()
        }

        self.wait_action = int(wait_action)
        self.pick_action = int(pick_action)
        self.place_action = int(place_action)
        self.transform_action = int(transform_action)

        self.r_start1 = int(r_start1)
        self.r_start2 = int(r_start2)
        self.r_workshop1 = int(r_workshop1)
        self.r_workshop2 = int(r_workshop2)

        self.o_no_object = int(o_no_object)
        self.o_start1 = int(o_start1)
        self.o_start2 = int(o_start2)
        self.o_carried_untransformed = int(o_carried_untransformed)
        self.o_carried_transformed = int(o_carried_transformed)

        self.wait_duration = float(wait_duration)
        self.pick_duration = float(pick_duration)
        self.place_duration = float(place_duration)
        self.transform_duration = float(transform_duration)
        self.navigation_speed = max(1e-3, float(navigation_speed))
        self.navigation_overhead = float(navigation_overhead)
        self.completion_reward = float(completion_reward)

        self._object_states = [
            self.o_no_object,
            self.o_start1,
            self.o_start2,
            self.o_carried_untransformed,
            self.o_carried_transformed,
        ]

        self._action_rank = self._build_action_rank()

    def all_states(self) -> List[TaskState]:
        """Nous avons généré tous les états finis du modèle."""
        return [
            TaskState(location, object_state)
            for location in self.locations
            for object_state in self._object_states
        ]

    def available_actions(self, state: TaskState) -> List[int]:
        """On a retourné toutes les actions faisables depuis un état."""
        actions: List[int] = [self.wait_action]

        if self._can_pick(state):
            actions.append(self.pick_action)
        if self._can_transform(state):
            actions.append(self.transform_action)
        if self._can_place(state):
            actions.append(self.place_action)

        for target in self.neighbors.get(state.robot_location, []):
            goto_action = self.goto_action_by_target.get(target)
            if goto_action is not None:
                actions.append(goto_action)

        # On a gardé l'ordre d'insertion en supprimant les doublons.
        return list(dict.fromkeys(actions))

    def transitions(self, state: TaskState, action: int) -> List[Tuple[TaskState, float]]:
        """Nous avons défini les transitions probabilistes état-action."""
        if action == self.wait_action:
            return [(state, 1.0)]

        if action == self.pick_action:
            if self._can_pick(state):
                return [
                    (
                        TaskState(
                            state.robot_location, self.o_carried_untransformed
                        ),
                        1.0,
                    )
                ]
            return [(state, 1.0)]

        if action == self.transform_action:
            if self._can_transform(state):
                return [
                    (
                        TaskState(state.robot_location, self.o_carried_transformed),
                        1.0,
                    )
                ]
            return [(state, 1.0)]

        if action == self.place_action:
            if self._can_place(state):
                return [
                    (TaskState(state.robot_location, self.o_start1), 0.5),
                    (TaskState(state.robot_location, self.o_start2), 0.5),
                ]
            return [(state, 1.0)]

        goto_target = self.goto_target_by_action.get(action)
        if goto_target is None:
            return [(state, 1.0)]

        if goto_target in self.neighbors.get(state.robot_location, []):
            return [(TaskState(goto_target, state.object_state), 1.0)]

        return [(state, 1.0)]

    def reward(self, state: TaskState, action: int) -> float:
        """Nous avons défini la récompense immédiate d'une action."""
        reward = -self.action_duration(state, action)
        if action == self.place_action and self._can_place(state):
            reward += self.completion_reward
        return reward

    def action_rank(self, action: int) -> int:
        """On a ajouté un rang pour trancher les égalités de Q-valeurs."""
        return self._action_rank.get(action, 10_000)

    def action_duration(self, state: TaskState, action: int) -> float:
        """Nous avons estimé la durée d'action en secondes."""
        if action == self.wait_action:
            return self.wait_duration
        if action == self.pick_action:
            return self.pick_duration
        if action == self.place_action:
            return self.place_duration
        if action == self.transform_action:
            return self.transform_duration

        goto_target = self.goto_target_by_action.get(action)
        if goto_target is None:
            return self.wait_duration
        return self._travel_duration(state.robot_location, goto_target)

    def _travel_duration(self, source: int, target: int) -> float:
        source_pos = self.locations.get(source)
        target_pos = self.locations.get(target)
        if source_pos is None or target_pos is None:
            return self.wait_duration

        dx = target_pos.x - source_pos.x
        dy = target_pos.y - source_pos.y
        distance = math.hypot(dx, dy)
        return self.navigation_overhead + distance / self.navigation_speed

    def _can_pick(self, state: TaskState) -> bool:
        return (
            (state.object_state == self.o_start1 and state.robot_location == self.r_start1)
            or (state.object_state == self.o_start2 and state.robot_location == self.r_start2)
        )

    def _can_transform(self, state: TaskState) -> bool:
        return (
            state.object_state == self.o_carried_untransformed
            and state.robot_location in (self.r_workshop1, self.r_workshop2)
        )

    def _can_place(self, state: TaskState) -> bool:
        return (
            state.object_state == self.o_carried_transformed
            and state.robot_location in (self.r_start1, self.r_start2)
        )

    def _build_action_rank(self) -> Dict[int, int]:
        rank = {
            self.place_action: 0,
            self.transform_action: 1,
            self.pick_action: 2,
            self.wait_action: 1_000,
        }
        goto_actions = sorted(self.goto_target_by_action.keys())
        for index, action in enumerate(goto_actions):
            rank[action] = 100 + index
        return rank


class ValueIterationSolver:
    """Nous avons implémenté l'itération sur la valeur pour un MDP fini."""

    def __init__(
        self,
        mdp: TaskPlanningMDP,
        *,
        discount_factor: float,
        epsilon: float,
        max_iterations: int,
    ):
        """Nous avons initialisé les hyperparamètres de résolution."""
        self.mdp = mdp
        self.discount_factor = float(discount_factor)
        self.epsilon = float(epsilon)
        self.max_iterations = int(max_iterations)

    def solve(self) -> Tuple[Dict[TaskState, float], Dict[TaskState, int], int]:
        """On a calculé les valeurs d'état et la politique gloutonne."""
        states = self.mdp.all_states()
        values: Dict[TaskState, float] = {state: 0.0 for state in states}
        policy: Dict[TaskState, int] = {
            state: self.mdp.wait_action for state in states
        }

        for iteration in range(1, self.max_iterations + 1):
            delta = 0.0
            updated_values = dict(values)

            for state in states:
                actions = self.mdp.available_actions(state)
                best_action = actions[0]
                best_q = self._q_value(state, best_action, values)

                for action in actions[1:]:
                    q_val = self._q_value(state, action, values)
                    if q_val > best_q + 1e-12:
                        best_q = q_val
                        best_action = action
                        continue

                    if abs(q_val - best_q) <= 1e-12:
                        if self.mdp.action_rank(action) < self.mdp.action_rank(best_action):
                            best_q = q_val
                            best_action = action

                updated_values[state] = best_q
                policy[state] = best_action
                delta = max(delta, abs(updated_values[state] - values[state]))

            values = updated_values
            if delta < self.epsilon:
                return values, policy, iteration

        return values, policy, self.max_iterations

    def _q_value(
        self,
        state: TaskState,
        action: int,
        values: Mapping[TaskState, float],
    ) -> float:
        reward = self.mdp.reward(state, action)
        expected_next = 0.0
        for next_state, probability in self.mdp.transitions(state, action):
            expected_next += probability * values[next_state]
        return reward + self.discount_factor * expected_next


class TaskPlanningNode(Node):
    """Nous avons implémenté le service ROS2 `get_action` via un MDP."""

    def __init__(self):
        """Nous avons chargé les paramètres et créé le service."""
        super().__init__("task_planning")

        self.declare_parameter("discount_factor", 0.99)
        self.declare_parameter("value_iteration_epsilon", 1e-6)
        self.declare_parameter("value_iteration_max_iterations", 500)
        self.declare_parameter("completion_reward", 120.0)
        self.declare_parameter("navigation_speed", 0.45)
        self.declare_parameter("navigation_overhead", 0.0)
        self.declare_parameter("restrict_to_reference_graph", True)

        discount_factor = float(self.get_parameter("discount_factor").value)
        epsilon = float(self.get_parameter("value_iteration_epsilon").value)
        max_iterations = int(
            self.get_parameter("value_iteration_max_iterations").value
        )
        completion_reward = float(self.get_parameter("completion_reward").value)
        navigation_speed = float(self.get_parameter("navigation_speed").value)
        navigation_overhead = float(self.get_parameter("navigation_overhead").value)
        restrict_graph = bool(
            self.get_parameter("restrict_to_reference_graph").value
        )

        req = GetAction.Request
        res = GetAction.Response
        self._req = req
        self._res = res

        locations = {
            req.R_OTHER: LogicalLocation(0.0, 0.0),
            req.R_START1: LogicalLocation(4.1, -16.35),
            req.R_START2: LogicalLocation(-4.1, -16.35),
            req.R_WORKSHOP1: LogicalLocation(5.0, 13.25),
            req.R_WORKSHOP2: LogicalLocation(-5.0, 13.25),
            req.R_INTERMEDIARY1: LogicalLocation(6.5, 5.0),
            req.R_INTERMEDIARY2: LogicalLocation(0.0, 5.0),
            req.R_INTERMEDIARY3: LogicalLocation(-10.0, 5.0),
        }

        neighbors = self._build_neighbors(req, restrict_graph)

        goto_action_by_target = {
            req.R_START1: res.GOTO_START1,
            req.R_START2: res.GOTO_START2,
            req.R_WORKSHOP1: res.GOTO_WORKSHOP1,
            req.R_WORKSHOP2: res.GOTO_WORKSHOP2,
            req.R_INTERMEDIARY1: res.GOTO_INTERMEDIARY1,
            req.R_INTERMEDIARY2: res.GOTO_INTERMEDIARY2,
            req.R_INTERMEDIARY3: res.GOTO_INTERMEDIARY3,
        }

        self.mdp = TaskPlanningMDP(
            locations=locations,
            neighbors=neighbors,
            goto_action_by_target=goto_action_by_target,
            wait_action=res.WAIT,
            pick_action=res.PICK,
            place_action=res.PLACE,
            transform_action=res.TRANSFORM,
            r_start1=req.R_START1,
            r_start2=req.R_START2,
            r_workshop1=req.R_WORKSHOP1,
            r_workshop2=req.R_WORKSHOP2,
            o_no_object=req.O_NO_OBJECT,
            o_start1=req.O_START1,
            o_start2=req.O_START2,
            o_carried_untransformed=req.O_CARRIED_UNTRANSFORMED,
            o_carried_transformed=req.O_CARRIED_TRANSFORMED,
            wait_duration=1.0,
            pick_duration=5.0,
            place_duration=5.0,
            transform_duration=10.0,
            navigation_speed=navigation_speed,
            navigation_overhead=navigation_overhead,
            completion_reward=completion_reward,
        )

        solver = ValueIterationSolver(
            self.mdp,
            discount_factor=discount_factor,
            epsilon=epsilon,
            max_iterations=max_iterations,
        )
        self.values, self.policy, iterations = solver.solve()
        self.get_logger().info(
            "[TaskPlanning] policy ready for "
            f"{len(self.policy)} states in {iterations} iterations"
        )

        self.get_action_srv = self.create_service(
            GetAction, "get_action", self.get_action_cb
        )
        self.get_logger().info("[TaskPlanning] service get_action ready")

    def get_action_cb(
        self,
        request: GetAction.Request,
        response: GetAction.Response,
    ) -> GetAction.Response:
        """On a retourné la prochaine action depuis l'état logique courant."""
        state = TaskState(
            robot_location=int(request.controlled_robot_location),
            object_state=int(request.object_state),
        )

        action = self.policy.get(state)
        progress_action = self._choose_progress_action(state)
        if action == self._res.WAIT and progress_action is not None:
            action = progress_action

        if action is None:
            action = self._fallback_action(state, GetAction.Response)
            self.get_logger().warning(
                "[TaskPlanning] unknown state "
                f"({state.robot_location}, {state.object_state}), "
                f"fallback action={action}"
            )

        if action == GetAction.Response.GOTO_OTHER:
            action = GetAction.Response.WAIT

        response.action = int(action)
        return response

    def _fallback_action(self, state: TaskState, response_cls) -> int:
        """Nous avons défini un repli simple pour les états non supportés."""
        req = GetAction.Request
        if state.robot_location == req.R_OTHER:
            return response_cls.GOTO_INTERMEDIARY2
        return response_cls.WAIT

    def _choose_progress_action(self, state: TaskState) -> Optional[int]:
        """On a choisi une action de progression pour éviter un WAIT inutile."""
        req = self._req
        res = self._res

        if state.object_state == req.O_START1:
            if state.robot_location == req.R_START1:
                return res.PICK
            return self._next_goto_action(
                state.robot_location, {req.R_START1}
            )

        if state.object_state == req.O_START2:
            if state.robot_location == req.R_START2:
                return res.PICK
            return self._next_goto_action(
                state.robot_location, {req.R_START2}
            )

        if state.object_state == req.O_CARRIED_UNTRANSFORMED:
            if state.robot_location in (req.R_WORKSHOP1, req.R_WORKSHOP2):
                return res.TRANSFORM
            return self._next_goto_action(
                state.robot_location, {req.R_WORKSHOP1, req.R_WORKSHOP2}
            )

        if state.object_state == req.O_CARRIED_TRANSFORMED:
            if state.robot_location in (req.R_START1, req.R_START2):
                return res.PLACE
            return self._next_goto_action(
                state.robot_location, {req.R_START1, req.R_START2}
            )

        if state.robot_location == req.R_OTHER:
            return res.GOTO_INTERMEDIARY2

        return None

    def _next_goto_action(
        self, current: int, targets: Set[int]
    ) -> Optional[int]:
        """Nous avons calculé le prochain saut vers les cibles demandées."""
        if current in targets:
            return None

        next_hop = self._next_hop(current, targets)
        if next_hop is None:
            return None
        return self.mdp.goto_action_by_target.get(next_hop)

    def _next_hop(
        self, source: int, targets: Set[int]
    ) -> Optional[int]:
        """On a calculé le prochain noeud via un Dijkstra logique."""
        if source in targets:
            return None

        costs: Dict[int, float] = {source: 0.0}
        parents: Dict[int, int] = {}
        heap: List[Tuple[float, int]] = [(0.0, source)]
        reached_target: Optional[int] = None

        while heap:
            current_cost, node = heapq.heappop(heap)
            if current_cost > costs.get(node, float("inf")):
                continue
            if node in targets:
                reached_target = node
                break

            for neighbor in self.mdp.neighbors.get(node, []):
                step_cost = self._travel_distance(node, neighbor)
                candidate = current_cost + step_cost
                if candidate >= costs.get(neighbor, float("inf")):
                    continue
                costs[neighbor] = candidate
                parents[neighbor] = node
                heapq.heappush(heap, (candidate, neighbor))

        if reached_target is None:
            return None

        node = reached_target
        while parents.get(node) is not None and parents[node] != source:
            node = parents[node]

        if parents.get(node) is None:
            return None
        return node

    def _travel_distance(self, source: int, target: int) -> float:
        """Nous avons estimé le coût métrique entre deux lieux logiques."""
        source_pos = self.mdp.locations.get(source)
        target_pos = self.mdp.locations.get(target)
        if source_pos is None or target_pos is None:
            return 1e6
        return math.hypot(
            target_pos.x - source_pos.x,
            target_pos.y - source_pos.y,
        )

    @staticmethod
    def _build_neighbors(request_cls, restrict_graph: bool) -> Dict[int, List[int]]:
        """On a construit le graphe d'adjacence des lieux logiques."""
        nodes = [
            request_cls.R_START1,
            request_cls.R_START2,
            request_cls.R_WORKSHOP1,
            request_cls.R_WORKSHOP2,
            request_cls.R_INTERMEDIARY1,
            request_cls.R_INTERMEDIARY2,
            request_cls.R_INTERMEDIARY3,
            request_cls.R_OTHER,
        ]

        neighbors: Dict[int, set[int]] = {node: set() for node in nodes}

        def add_edge(a: int, b: int) -> None:
            neighbors[a].add(b)
            neighbors[b].add(a)

        if restrict_graph:
            # Nous avons défini les liens logiques de l'abstraction TP3.
            edges = [
                (request_cls.R_START1, request_cls.R_INTERMEDIARY1),
                (request_cls.R_START1, request_cls.R_INTERMEDIARY2),
                (request_cls.R_START2, request_cls.R_INTERMEDIARY2),
                (request_cls.R_START2, request_cls.R_INTERMEDIARY3),
                (request_cls.R_WORKSHOP1, request_cls.R_INTERMEDIARY1),
                (request_cls.R_WORKSHOP1, request_cls.R_INTERMEDIARY2),
                (request_cls.R_WORKSHOP2, request_cls.R_INTERMEDIARY2),
                (request_cls.R_WORKSHOP2, request_cls.R_INTERMEDIARY3),
                (request_cls.R_INTERMEDIARY1, request_cls.R_INTERMEDIARY2),
                (request_cls.R_INTERMEDIARY2, request_cls.R_INTERMEDIARY3),
                (request_cls.R_OTHER, request_cls.R_INTERMEDIARY2),
            ]
            for source, target in edges:
                add_edge(source, target)
        else:
            # On a ajouté ce graphe dense optionnel pour expérimenter.
            task_nodes = [node for node in nodes if node != request_cls.R_OTHER]
            for i, source in enumerate(task_nodes):
                for target in task_nodes[i + 1 :]:
                    add_edge(source, target)
            add_edge(request_cls.R_OTHER, request_cls.R_INTERMEDIARY2)

        return {node: sorted(targets) for node, targets in neighbors.items()}


def main(args=None):
    """Nous avons défini le point d'entrée du noeud de planification."""
    rclpy.init(args=args)
    node = TaskPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
