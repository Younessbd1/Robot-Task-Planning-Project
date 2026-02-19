"""Module de planification de chemin sur grille."""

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
    """Voisin de cellule avec le cout de transition associe."""

    cell: Cell
    cost: float


class GridAStarPlanner:
    """Planificateur global A* sur grille d'occupation."""

    def __init__(self, free_threshold: int = 50):
        self.free_threshold = free_threshold

    def plan(self, grid_map: GridMap, start: Point, goal: Point) -> List[Point]:
        """Retourne une liste de points entre start et goal."""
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

        # On force les extremites exactes de la requete pour rester fidele
        # a l'API du service.
        path = [self._cell_to_world(grid_map, cell) for cell in cells]
        path[0] = Point(start.x, start.y)
        path[-1] = Point(goal.x, goal.y)
        return path

    def _a_star(
        self, grid_map: GridMap, start_cell: Cell, goal_cell: Cell
    ) -> Optional[Dict[Cell, Cell]]:
        open_heap: List[Tuple[float, Cell]] = []
        heapq.heappush(open_heap, (0.0, start_cell))

        came_from: Dict[Cell, Cell] = {}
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
            if self._is_free(grid_map, neighbor_cell):
                neighbors.append(_Neighbor(neighbor_cell, step_cost))
        return neighbors

    @staticmethod
    def _heuristic(cell: Cell, goal_cell: Cell) -> float:
        return math.hypot(goal_cell[0] - cell[0], goal_cell[1] - cell[1])

    def _is_free(self, grid_map: GridMap, cell: Cell) -> bool:
        x, y = cell
        width, height = grid_map.shape
        if x < 0 or y < 0 or x >= width or y >= height:
            return False
        return int(grid_map.data[x, y]) < self.free_threshold

    @staticmethod
    def _world_to_cell(grid_map: GridMap, point: Point) -> Cell:
        dx = (point.x - grid_map.origin.x) / grid_map.resolution
        dy = (point.y - grid_map.origin.y) / grid_map.resolution
        return (int(round(dx)), int(round(dy)))

    @staticmethod
    def _cell_to_world(grid_map: GridMap, cell: Cell) -> Point:
        x, y = cell
        return Point(
            grid_map.origin.x + x * grid_map.resolution,
            grid_map.origin.y + y * grid_map.resolution,
        )

    @staticmethod
    def _reconstruct_path(
        came_from: Dict[Cell, Cell], start_cell: Cell, goal_cell: Cell
    ) -> List[Cell]:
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
