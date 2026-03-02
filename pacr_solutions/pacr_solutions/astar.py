"""Planificateur A* sur grille d'occupation.

Ce module contient la logique de recherche uniquement.
L'interface ROS est exposee par `path_planning.py`.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from pacr_simulation.geometry2d import Point
from pacr_simulation.map_utils import GridMap


Cell = Tuple[int, int]


@dataclass(frozen=True)
class _Neighbor:
    """Décrit un voisin atteignable et le coût de transition associé."""

    cell: Cell
    cost: float


class GridAStarPlanner:
    """Planificateur global A* sur grille.

    Graphe implicite 8-connexe:
    - cout 1.0 en axial
    - cout sqrt(2) en diagonal
    """

    def __init__(self, free_threshold: int = 50):
        """Initialise le seuil d'occupation au-delà duquel la cellule est bloquée."""
        self.free_threshold = free_threshold

    def plan(self, grid_map: GridMap, start: Point, goal: Point) -> List[Point]:
        """Calcule un chemin entre `start` et `goal` ou renvoie une liste vide."""
        start_cell = self._world_to_cell(grid_map, start)
        goal_cell = self._world_to_cell(grid_map, goal)

        if not self._is_free(grid_map, start_cell):
            return []
        if not self._is_free(grid_map, goal_cell):
            return []

        came_from = self._a_star(grid_map, start_cell, goal_cell)
        if came_from is None:
            return []

        cells = self._reconstruct_path(came_from, start_cell, goal_cell)
        if not cells:
            return []

        path = [self._cell_to_world(grid_map, cell) for cell in cells]
        # On conserve les extremites exactes de la requete.
        path[0] = Point(start.x, start.y)
        path[-1] = Point(goal.x, goal.y)
        return path

    def _a_star(
        self, grid_map: GridMap, start_cell: Cell, goal_cell: Cell
    ) -> Optional[Dict[Cell, Cell]]:
        """Exécute A* et renvoie la table `came_from` si un chemin existe."""
        start_h = self._heuristic(start_cell, goal_cell)
        open_heap: List[Tuple[float, float, Cell]] = [
            (start_h, 0.0, start_cell)
        ]
        came_from: Dict[Cell, Cell] = {}
        g_score: Dict[Cell, float] = {start_cell: 0.0}

        while open_heap:
            _, g_current, current = heapq.heappop(open_heap)
            if g_current > g_score.get(current, math.inf):
                # Ignore les entrées périmées générées avant une meilleure
                # mise à jour de coût de ce même noeud.
                continue

            if current == goal_cell:
                return came_from

            for neighbor in self._neighbors(grid_map, current):
                tentative_g = g_current + neighbor.cost
                old_g = g_score.get(neighbor.cell)
                if old_g is not None and tentative_g >= old_g:
                    continue

                came_from[neighbor.cell] = current
                g_score[neighbor.cell] = tentative_g
                f_score = tentative_g + self._heuristic(neighbor.cell, goal_cell)
                heapq.heappush(open_heap, (f_score, tentative_g, neighbor.cell))

        return None

    def _neighbors(self, grid_map: GridMap, cell: Cell) -> List[_Neighbor]:
        """Retourne les voisins libres de `cell` avec leur coût de déplacement."""
        x, y = cell
        candidates = [
            (x - 1, y, 1.0),
            (x + 1, y, 1.0),
            (x, y - 1, 1.0),
            (x, y + 1, 1.0),
            (x - 1, y - 1, math.sqrt(2.0)),
            (x - 1, y + 1, math.sqrt(2.0)),
            (x + 1, y - 1, math.sqrt(2.0)),
            (x + 1, y + 1, math.sqrt(2.0)),
        ]

        neighbors = []
        for nx, ny, step_cost in candidates:
            neighbor_cell = (nx, ny)
            if not self._is_free(grid_map, neighbor_cell):
                continue

            # Evite les diagonales qui coupent un coin d'obstacle.
            if nx != x and ny != y:
                if not self._is_free(grid_map, (nx, y)):
                    continue
                if not self._is_free(grid_map, (x, ny)):
                    continue

            neighbors.append(_Neighbor(neighbor_cell, step_cost))
        return neighbors

    @staticmethod
    def _heuristic(cell: Cell, goal_cell: Cell) -> float:
        """Calcule l'heuristique euclidienne entre une cellule et l'objectif."""
        return math.hypot(goal_cell[0] - cell[0], goal_cell[1] - cell[1])

    def _is_free(self, grid_map: GridMap, cell: Cell) -> bool:
        """Vérifie si une cellule est dans la carte et en dessous du seuil d'occupation."""
        x, y = cell
        width, height = grid_map.shape
        if x < 0 or y < 0 or x >= width or y >= height:
            return False
        return int(grid_map.data[x, y]) < self.free_threshold

    @staticmethod
    def _world_to_cell(grid_map: GridMap, point: Point) -> Cell:
        """Convertit un point du repère monde en coordonnées de cellule."""
        dx = (point.x - grid_map.origin.x) / grid_map.resolution
        dy = (point.y - grid_map.origin.y) / grid_map.resolution
        return (int(round(dx)), int(round(dy)))

    @staticmethod
    def _cell_to_world(grid_map: GridMap, cell: Cell) -> Point:
        """Convertit des coordonnées de cellule en point du repère monde."""
        x, y = cell
        return Point(
            grid_map.origin.x + x * grid_map.resolution,
            grid_map.origin.y + y * grid_map.resolution,
        )

    @staticmethod
    def _reconstruct_path(
        came_from: Dict[Cell, Cell], start_cell: Cell, goal_cell: Cell
    ) -> List[Cell]:
        """Reconstruit le chemin final depuis `came_from`."""
        if start_cell == goal_cell:
            return [start_cell]

        if goal_cell not in came_from:
            return []

        cells = [goal_cell]
        current = goal_cell
        while current != start_cell:
            current = came_from[current]
            cells.append(current)

        cells.reverse()
        return cells
