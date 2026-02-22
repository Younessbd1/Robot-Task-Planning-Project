"""Implémentation A* pour la planification de chemin sur grille d'occupation.

Nous utilisons ce module pour séparer l'algorithme de planification de
l'interface ROS2. Le nœud `path_planning` appelle simplement la classe
`GridAStarPlanner` et récupère une liste de points 2D.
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
    """Planificateur global A* basé sur une costmap ROS2.

    Nous utilisons un graphe implicite sur grille:
    - chaque cellule libre représente un état,
    - les transitions se font vers les 8 voisins,
    - le coût dépend de la direction (1.0 en axial, sqrt(2) en diagonal).
    """

    def __init__(self, free_threshold: int = 50):
        """Initialise le seuil d'occupation au-delà duquel la cellule est bloquée."""
        self.free_threshold = free_threshold

    def plan(self, grid_map: GridMap, start: Point, goal: Point) -> List[Point]:
        """Calcule un chemin entre `start` et `goal` ou renvoie une liste vide.

        Nous utilisons la conversion monde->grille pour lancer A* sur des
        cellules, puis nous reconvertissons la solution en points continus.
        """
        # Nous utilisons des indices de grille pour la recherche A*.
        start_cell = self._world_to_cell(grid_map, start)
        goal_cell = self._world_to_cell(grid_map, goal)

        # Nous utilisons une validation stricte des extrémités: si départ ou but
        # est occupé, nous retournons immédiatement un chemin vide.
        if not self._is_free(grid_map, start_cell):
            return []
        if not self._is_free(grid_map, goal_cell):
            return []

        # Nous utilisons A* pour construire la relation de parentage.
        came_from = self._a_star(grid_map, start_cell, goal_cell)
        if came_from is None:
            return []

        # Nous utilisons ensuite un backtracking pour reconstruire le chemin.
        cells = self._reconstruct_path(came_from, start_cell, goal_cell)
        if not cells:
            return []

        # Nous utilisons la conversion grille->monde pour renvoyer un chemin ROS.
        path = [self._cell_to_world(grid_map, cell) for cell in cells]
        # Nous conservons exactement les extrémités demandées par GetPath.
        path[0] = Point(start.x, start.y)
        path[-1] = Point(goal.x, goal.y)
        return path

    def _a_star(
        self, grid_map: GridMap, start_cell: Cell, goal_cell: Cell
    ) -> Optional[Dict[Cell, Cell]]:
        """Exécute A* et renvoie la table `came_from` si un chemin existe."""
        # Nous utilisons un tas binaire pour extraire la meilleure cellule ouverte.
        open_heap: List[Tuple[float, Cell]] = [(0.0, start_cell)]
        # Nous utilisons `came_from` pour mémoriser le parent de chaque cellule.
        came_from: Dict[Cell, Cell] = {}
        # Nous utilisons `g_score` pour conserver le coût réel le plus faible connu.
        g_score: Dict[Cell, float] = {start_cell: 0.0}

        while open_heap:
            _, current = heapq.heappop(open_heap)

            if current == goal_cell:
                return came_from

            for neighbor in self._neighbors(grid_map, current):
                tentative_g = g_score[current] + neighbor.cost
                old_g = g_score.get(neighbor.cell)
                if old_g is not None and tentative_g >= old_g:
                    continue

                came_from[neighbor.cell] = current
                g_score[neighbor.cell] = tentative_g
                f_score = tentative_g + self._heuristic(neighbor.cell, goal_cell)
                heapq.heappush(open_heap, (f_score, neighbor.cell))

        return None

    def _neighbors(self, grid_map: GridMap, cell: Cell) -> List[_Neighbor]:
        """Retourne les voisins libres de `cell` avec leur coût de déplacement."""
        x, y = cell
        # Nous utilisons une connectivité 8 pour autoriser les diagonales.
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

            # Nous utilisons une règle anti-corner-cutting pour éviter qu'une
            # diagonale traverse un angle d'obstacle.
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
