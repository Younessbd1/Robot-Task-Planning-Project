"""Tests unitaires pour les algorithmes de planification de chemin."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from pacr_simulation.geometry2d import Point
from pacr_simulation.map_utils import GridMap

# Force l'import du package local, même si une autre version est installée
# dans un overlay ROS.
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))
for module_name in list(sys.modules):
    if module_name == 'pacr_solutions' or module_name.startswith('pacr_solutions.'):
        del sys.modules[module_name]

from pacr_solutions.astar import GridAStarPlanner
from pacr_solutions.rrt_star import GridRRTStarPlanner, _TreeNode


def _grid_from_data(data: np.ndarray) -> GridMap:
    """Construit une carte d'occupation simple à partir d'un tableau numpy."""
    return GridMap(
        origin=Point(0.0, 0.0),
        resolution=1.0,
        shape=data.shape,
        data=data.astype('int8', copy=False),
    )


def _cell_of(point: Point) -> tuple[int, int]:
    """Projette un point continu vers sa cellule la plus proche."""
    return int(round(point.x)), int(round(point.y))


def test_astar_retourne_vide_si_depart_ou_arrivee_occupe():
    planner = GridAStarPlanner(free_threshold=50)
    data = np.zeros((10, 10), dtype='int8')

    data[1, 1] = 100
    grid = _grid_from_data(data)
    assert planner.plan(grid, Point(1.0, 1.0), Point(8.0, 8.0)) == []

    data[1, 1] = 0
    data[8, 8] = 100
    grid = _grid_from_data(data)
    assert planner.plan(grid, Point(1.0, 1.0), Point(8.0, 8.0)) == []


def test_astar_trouve_un_chemin_libre_sans_cellule_occupee():
    planner = GridAStarPlanner(free_threshold=50)
    data = np.zeros((12, 12), dtype='int8')
    data[:, 6] = 100
    data[5, 6] = 0
    data[6, 6] = 0
    grid = _grid_from_data(data)

    start = Point(1.0, 1.0)
    goal = Point(10.0, 10.0)
    path = planner.plan(grid, start, goal)

    assert path
    assert path[0] == start
    assert path[-1] == goal

    for point in path:
        x, y = _cell_of(point)
        assert int(grid.data[x, y]) < 50


def test_rrt_star_connexion_finale_sans_seuil_de_distance_arbitraire():
    planner = GridRRTStarPlanner(
        free_threshold=50,
        step_size=0.5,
        goal_tolerance=0.1,
        max_iterations=10,
        neighbor_radius=1.0,
        goal_sample_rate=0.0,
        rng_seed=0,
    )
    grid = _grid_from_data(np.zeros((40, 40), dtype='int8'))
    goal = Point(30.0, 30.0)

    nodes = [
        _TreeNode(point=Point(1.0, 1.0), parent_idx=None, cost=0.0),
        _TreeNode(point=Point(5.0, 5.0), parent_idx=0, cost=40.0),
        _TreeNode(point=Point(10.0, 10.0), parent_idx=0, cost=5.0),
    ]

    idx = planner._best_goal_connection(grid, nodes, goal)
    expected = min(
        range(len(nodes)),
        key=lambda i: nodes[i].cost + nodes[i].point.dist(goal),
    )
    assert idx == expected
