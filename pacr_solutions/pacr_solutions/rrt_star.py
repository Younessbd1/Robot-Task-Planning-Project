"""Implémentation RRT* pour la planification de chemin sur grille d'occupation."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import List, Optional

from pacr_simulation.geometry2d import Point
from pacr_simulation.map_utils import GridMap


@dataclass
class _TreeNode:
    """Noeud d'arbre RRT*."""

    point: Point
    parent_idx: Optional[int]
    cost: float


class GridRRTStarPlanner:
    """Planificateur global RRT* sur la costmap."""

    def __init__(
        self,
        *,
        free_threshold: int = 50,
        step_size: float = 0.7,
        goal_tolerance: float = 0.6,
        max_iterations: int = 4000,
        neighbor_radius: float = 1.5,
        goal_sample_rate: float = 0.10,
        rng_seed: Optional[int] = None,
    ):
        """Initialise les hyperparamètres de planification."""
        self.free_threshold = free_threshold
        self.step_size = max(1e-3, float(step_size))
        self.goal_tolerance = max(1e-3, float(goal_tolerance))
        self.max_iterations = max(1, int(max_iterations))
        self.neighbor_radius = max(self.step_size, float(neighbor_radius))
        self.goal_sample_rate = min(1.0, max(0.0, float(goal_sample_rate)))
        self._rng = random.Random(rng_seed)

    def plan(self, grid_map: GridMap, start: Point, goal: Point) -> List[Point]:
        """Calcule un chemin entre `start` et `goal` ou renvoie une liste vide."""
        if not self._is_free_point(grid_map, start):
            return []
        if not self._is_free_point(grid_map, goal):
            return []

        if self._edge_free(grid_map, start, goal):
            return [Point(start.x, start.y), Point(goal.x, goal.y)]

        nodes: List[_TreeNode] = [
            _TreeNode(point=Point(start.x, start.y), parent_idx=None, cost=0.0)
        ]
        best_goal_parent: Optional[int] = None
        best_goal_cost = float('inf')

        for _ in range(self.max_iterations):
            sample = self._sample_point(grid_map, goal)
            nearest_idx = self._nearest_index(nodes, sample)
            nearest_node = nodes[nearest_idx]
            new_point = self._steer(nearest_node.point, sample)

            if nearest_node.point.dist(new_point) <= 1e-6:
                continue
            if not self._edge_free(grid_map, nearest_node.point, new_point):
                continue

            nearby_indices = self._nearby_indices(nodes, new_point)
            parent_idx = nearest_idx
            best_cost = nearest_node.cost + nearest_node.point.dist(new_point)

            for idx in nearby_indices:
                parent_candidate = nodes[idx]
                if not self._edge_free(grid_map, parent_candidate.point, new_point):
                    continue
                candidate_cost = parent_candidate.cost + parent_candidate.point.dist(
                    new_point
                )
                if candidate_cost < best_cost:
                    best_cost = candidate_cost
                    parent_idx = idx

            new_idx = len(nodes)
            nodes.append(
                _TreeNode(
                    point=Point(new_point.x, new_point.y),
                    parent_idx=parent_idx,
                    cost=best_cost,
                )
            )

            self._rewire(grid_map, nodes, new_idx, nearby_indices)

            if (
                nodes[new_idx].point.dist(goal) <= self.goal_tolerance
                and self._edge_free(grid_map, nodes[new_idx].point, goal)
            ):
                candidate_goal_cost = nodes[new_idx].cost + nodes[new_idx].point.dist(
                    goal
                )
                if candidate_goal_cost < best_goal_cost:
                    best_goal_cost = candidate_goal_cost
                    best_goal_parent = new_idx

        if best_goal_parent is None:
            best_goal_parent = self._best_goal_connection(grid_map, nodes, goal)
            if best_goal_parent is None:
                return []

        path = self._reconstruct_path(nodes, best_goal_parent, goal)
        if not path:
            return []
        path[0] = Point(start.x, start.y)
        path[-1] = Point(goal.x, goal.y)
        return path

    def _sample_point(self, grid_map: GridMap, goal: Point) -> Point:
        """Échantillonne un point libre, avec biais possible vers l'objectif."""
        if self._rng.random() < self.goal_sample_rate:
            return goal
        sampled = grid_map.sample_free(rng=self._rng, free_threshold=self.free_threshold)
        return Point(sampled.x, sampled.y)

    @staticmethod
    def _nearest_index(nodes: List[_TreeNode], query: Point) -> int:
        """Renvoie l'indice du noeud le plus proche de `query`."""
        return min(range(len(nodes)), key=lambda idx: nodes[idx].point.dist(query))

    def _nearby_indices(self, nodes: List[_TreeNode], query: Point) -> List[int]:
        """Renvoie les indices des noeuds dans le rayon de voisinage."""
        # Rayon fixe pour garder un comportement stable.
        return [
            idx
            for idx, node in enumerate(nodes)
            if node.point.dist(query) <= self.neighbor_radius
        ]

    def _steer(self, from_point: Point, to_point: Point) -> Point:
        """Calcule un nouveau point à distance bornée vers `to_point`."""
        direction = to_point - from_point
        dist = direction.norm()
        if dist <= 1e-9:
            return Point(from_point.x, from_point.y)
        step = min(self.step_size, dist)
        return from_point + (direction / dist) * step

    def _rewire(
        self,
        grid_map: GridMap,
        nodes: List[_TreeNode],
        new_idx: int,
        nearby_indices: List[int],
    ) -> None:
        """Tente un recâblage local pour diminuer les coûts de chemin."""
        new_node = nodes[new_idx]
        for idx in nearby_indices:
            if idx == new_node.parent_idx:
                continue
            node = nodes[idx]
            if not self._edge_free(grid_map, new_node.point, node.point):
                continue
            candidate_cost = new_node.cost + new_node.point.dist(node.point)
            if candidate_cost + 1e-9 >= node.cost:
                continue
            nodes[idx].parent_idx = new_idx
            nodes[idx].cost = candidate_cost
            self._propagate_costs(nodes, idx)

    @staticmethod
    def _propagate_costs(nodes: List[_TreeNode], root_idx: int) -> None:
        """Propage les coûts après changement de parent d'un noeud."""
        stack = [root_idx]
        while stack:
            parent_idx = stack.pop()
            parent = nodes[parent_idx]
            for child_idx, child in enumerate(nodes):
                if child.parent_idx != parent_idx:
                    continue
                nodes[child_idx].cost = parent.cost + parent.point.dist(child.point)
                stack.append(child_idx)

    def _best_goal_connection(
        self, grid_map: GridMap, nodes: List[_TreeNode], goal: Point
    ) -> Optional[int]:
        """Cherche le meilleur noeud relié au but par un segment sans collision.

        Ce fallback est utilisé quand aucun noeud n'est entré explicitement dans
        la zone `goal_tolerance`. On autorise alors toute connexion directe au
        but, sans contrainte de distance arbitraire.
        """
        best_idx: Optional[int] = None
        best_cost = float('inf')

        for idx, node in enumerate(nodes):
            dist = node.point.dist(goal)
            if not self._edge_free(grid_map, node.point, goal):
                continue
            total_cost = node.cost + dist
            if total_cost < best_cost:
                best_cost = total_cost
                best_idx = idx
        return best_idx

    @staticmethod
    def _reconstruct_path(
        nodes: List[_TreeNode], goal_parent_idx: int, goal: Point
    ) -> List[Point]:
        """Reconstruit le chemin depuis le parent du but jusqu'à la racine."""
        points = [Point(goal.x, goal.y)]
        current: Optional[int] = goal_parent_idx

        while current is not None:
            node = nodes[current]
            points.append(Point(node.point.x, node.point.y))
            current = node.parent_idx

        points.reverse()
        return points

    def _is_free_point(self, grid_map: GridMap, point: Point) -> bool:
        """Vérifie qu'un point est dans la carte et sous le seuil d'occupation."""
        try:
            return int(grid_map.get(point)) < self.free_threshold
        except Exception:
            return False

    def _edge_free(self, grid_map: GridMap, p1: Point, p2: Point) -> bool:
        """Teste la collision le long du segment `p1 -> p2`."""
        return grid_map.coll_free(p1, p2, free_threshold=self.free_threshold)
