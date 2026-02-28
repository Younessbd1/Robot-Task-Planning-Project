"""Fabrique des planificateurs de chemin."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from pacr_simulation.geometry2d import Point
from pacr_simulation.map_utils import GridMap

from pacr_solutions.astar import GridAStarPlanner
from pacr_solutions.rrt_star import GridRRTStarPlanner


class PlannerProtocol(Protocol):
    """Protocole minimal partage par les planificateurs."""

    def plan(self, grid_map: GridMap, start: Point, goal: Point) -> list[Point]:
        """Calcule un chemin ou renvoie une liste vide."""


@dataclass(frozen=True)
class PlannerFactoryResult:
    """Resultat de creation de planificateur."""

    planner_name: str
    planner: PlannerProtocol
    fallback_from: str | None = None


def create_planner(
    *,
    planner_type: str,
    free_threshold: int = 50,
    rrt_step_size: float = 0.7,
    rrt_goal_tolerance: float = 0.6,
    rrt_max_iterations: int = 4000,
    rrt_neighbor_radius: float = 1.5,
    rrt_goal_sample_rate: float = 0.10,
    rrt_rng_seed: int = -1,
) -> PlannerFactoryResult:
    """Cree le planificateur selon le type demande."""
    normalized = planner_type.strip().lower()

    if normalized == 'astar':
        return PlannerFactoryResult(
            planner_name='astar',
            planner=GridAStarPlanner(free_threshold=free_threshold),
        )

    if normalized == 'rrt_star':
        seed = None if rrt_rng_seed < 0 else rrt_rng_seed
        return PlannerFactoryResult(
            planner_name='rrt_star',
            planner=GridRRTStarPlanner(
                free_threshold=free_threshold,
                step_size=rrt_step_size,
                goal_tolerance=rrt_goal_tolerance,
                max_iterations=rrt_max_iterations,
                neighbor_radius=rrt_neighbor_radius,
                goal_sample_rate=rrt_goal_sample_rate,
                rng_seed=seed,
            ),
        )

    return PlannerFactoryResult(
        planner_name='astar',
        planner=GridAStarPlanner(free_threshold=free_threshold),
        fallback_from=normalized,
    )


__all__ = [
    'PlannerProtocol',
    'PlannerFactoryResult',
    'create_planner',
    'GridAStarPlanner',
    'GridRRTStarPlanner',
]
