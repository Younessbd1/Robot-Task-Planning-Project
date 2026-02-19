"""Controleur local pour le service get_cmd."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

from pacr_interfaces.msg import Velocity2D
from pacr_simulation.geometry2d import Point, Pose, normalize_angle


@dataclass(frozen=True)
class ObstacleInfo:
    """Mesures simplifiees du laser pour l'evitement."""

    front_min: float
    left_min: float
    right_min: float


class PathFollowingController:
    """Controleur de suivi de chemin avec evitement reactif simple."""

    def __init__(
        self,
        *,
        v_max: float,
        w_max: float,
        lookahead_distance: float,
        goal_tolerance: float,
        angle_tolerance: float,
        forward_angle_threshold: float,
        kp_v: float,
        kp_w: float,
        obstacle_stop_distance: float,
        obstacle_slow_distance: float,
        obstacle_turn_gain: float,
    ):
        self.v_max = v_max
        self.w_max = w_max
        self.lookahead_distance = lookahead_distance
        self.goal_tolerance = goal_tolerance
        self.angle_tolerance = angle_tolerance
        self.forward_angle_threshold = forward_angle_threshold
        self.kp_v = kp_v
        self.kp_w = kp_w
        self.obstacle_stop_distance = obstacle_stop_distance
        self.obstacle_slow_distance = obstacle_slow_distance
        self.obstacle_turn_gain = obstacle_turn_gain

    def compute_command(
        self,
        *,
        pose: Pose,
        path: List[Point],
        goal: Pose,
        obstacle_info: Optional[ObstacleInfo],
    ) -> tuple[bool, Velocity2D]:
        """Calcule la commande et indique si le chemin est termine."""
        if not path:
            return True, Velocity2D(linear=0.0, angular=0.0)

        dist_goal = pose.position.dist(goal.position)
        ang_goal = normalize_angle(goal.theta - pose.theta)
        if dist_goal <= self.goal_tolerance and abs(ang_goal) <= self.angle_tolerance:
            return True, Velocity2D(linear=0.0, angular=0.0)

        target = self._target_point(pose.position, path)
        direction = target - pose.position
        heading_error = normalize_angle(direction.orientation - pose.theta)
        distance_error = direction.norm()

        v_cmd = self.kp_v * distance_error
        w_cmd = self.kp_w * heading_error

        # Si l'orientation est trop differente, on privilegie d'abord la rotation.
        if abs(heading_error) > self.forward_angle_threshold:
            v_cmd = 0.0

        if obstacle_info is not None:
            v_cmd, w_cmd = self._avoid_obstacles(v_cmd, w_cmd, obstacle_info)

        v_cmd = self._clamp(v_cmd, -self.v_max, self.v_max)
        w_cmd = self._clamp(w_cmd, -self.w_max, self.w_max)
        return False, Velocity2D(linear=v_cmd, angular=w_cmd)

    def _target_point(self, robot: Point, path: List[Point]) -> Point:
        nearest_idx = min(range(len(path)), key=lambda idx: robot.dist(path[idx]))
        target_idx = nearest_idx
        while target_idx < len(path) - 1:
            if robot.dist(path[target_idx]) >= self.lookahead_distance:
                break
            target_idx += 1
        return path[target_idx]

    def _avoid_obstacles(
        self, v_cmd: float, w_cmd: float, obstacle_info: ObstacleInfo
    ) -> tuple[float, float]:
        front = obstacle_info.front_min
        left = obstacle_info.left_min
        right = obstacle_info.right_min

        if front <= self.obstacle_stop_distance:
            v_cmd = 0.0
            # En blocage frontal, on garde prioritairement la rotation du
            # suivi de chemin. Si elle est quasi nulle, on choisit le cote
            # le plus degage pour se debloquer.
            if abs(w_cmd) < 0.2:
                turn_sign = 1.0 if left >= right else -1.0
                w_cmd = turn_sign * 0.6 * self.w_max
            return v_cmd, w_cmd

        if front <= self.obstacle_slow_distance:
            ratio = (front - self.obstacle_stop_distance) / max(
                1e-6, self.obstacle_slow_distance - self.obstacle_stop_distance
            )
            ratio = self._clamp(ratio, 0.0, 1.0)
            v_cmd *= ratio

        # On n'ajoute pas de biais lateral permanent ici, car cela peut
        # empecher l'alignement et maintenir le robot en rotation.
        return v_cmd, w_cmd

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))
