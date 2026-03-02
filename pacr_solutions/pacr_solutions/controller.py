"""Controleur local pour le service get_cmd."""

from __future__ import annotations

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
        control_dt: float,
        max_linear_accel: float,
        max_angular_accel: float,
        obstacle_emergency_distance: float,
        escape_turn_hold_steps: int,
        escape_clearance_hysteresis: float,
        escape_side_balance_tolerance: float,
        reverse_speed: float,
        deadlock_cycle_threshold: int,
        deadlock_speed_epsilon: float,
        deadlock_reverse_steps: int,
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
        self.control_dt = max(1e-3, control_dt)
        self.max_linear_accel = max(1e-3, max_linear_accel)
        self.max_angular_accel = max(1e-3, max_angular_accel)
        self.obstacle_emergency_distance = min(
            obstacle_stop_distance, obstacle_emergency_distance
        )
        self.escape_turn_hold_steps = max(1, int(escape_turn_hold_steps))
        self.escape_clearance_hysteresis = max(0.0, escape_clearance_hysteresis)
        self.escape_side_balance_tolerance = max(0.0, escape_side_balance_tolerance)
        self.reverse_speed = max(0.0, reverse_speed)
        self.deadlock_cycle_threshold = max(1, int(deadlock_cycle_threshold))
        self.deadlock_speed_epsilon = max(1e-4, deadlock_speed_epsilon)
        self.deadlock_reverse_steps = max(1, int(deadlock_reverse_steps))
        self._path_signature: Optional[tuple] = None
        self._progress_idx = 0
        self._escape_turn_sign = 0.0
        self._escape_steps_remaining = 0
        self._blocked_cycles = 0
        self._forced_reverse_steps_remaining = 0

    def compute_command(
        self,
        *,
        pose: Pose,
        path: List[Point],
        goal: Pose,
        current_velocity: Optional[Velocity2D],
        obstacle_info: Optional[ObstacleInfo],
    ) -> tuple[bool, Velocity2D]:
        """Calcule la commande et indique si le chemin est termine."""
        if not path:
            self._path_signature = None
            self._progress_idx = 0
            self._reset_escape_state()
            return True, Velocity2D(linear=0.0, angular=0.0)

        self._sync_path_state(path)

        dist_goal = pose.position.dist(goal.position)
        ang_goal = normalize_angle(goal.theta - pose.theta)
        if dist_goal <= self.goal_tolerance and abs(ang_goal) <= self.angle_tolerance:
            self._reset_escape_state()
            return True, Velocity2D(linear=0.0, angular=0.0)

        self._progress_idx = self._update_progress_index(pose.position, path)
        target, target_idx = self._target_point(
            pose.position, path, self._progress_idx
        )
        self._progress_idx = max(self._progress_idx, target_idx)
        direction = target - pose.position
        heading_error = normalize_angle(direction.orientation - pose.theta)
        distance_error = direction.norm()

        v_cmd = self.kp_v * distance_error
        w_cmd = self.kp_w * heading_error

        # Si l'orientation est trop differente, on privilegie d'abord la rotation.
        if abs(heading_error) > self.forward_angle_threshold:
            v_cmd = 0.0

        if obstacle_info is not None:
            v_cmd, w_cmd = self._avoid_obstacles(
                v_cmd, w_cmd, obstacle_info, current_velocity
            )

        v_cmd = self._clamp(v_cmd, -self.v_max, self.v_max)
        w_cmd = self._clamp(w_cmd, -self.w_max, self.w_max)
        if current_velocity is not None:
            v_cmd, w_cmd = self._apply_rate_limits(v_cmd, w_cmd, current_velocity)
        return False, Velocity2D(linear=v_cmd, angular=w_cmd)

    @staticmethod
    def _path_key(path: List[Point]) -> tuple:
        """Construit une signature compacte pour detecter un nouveau chemin."""
        n = len(path)
        first = path[0]
        last = path[-1]
        mid = path[n // 2]
        return (
            n,
            round(first.x, 3),
            round(first.y, 3),
            round(mid.x, 3),
            round(mid.y, 3),
            round(last.x, 3),
            round(last.y, 3),
        )

    def _sync_path_state(self, path: List[Point]) -> None:
        signature = self._path_key(path)
        if signature != self._path_signature:
            self._path_signature = signature
            self._progress_idx = 0
            self._reset_escape_state()

    def _update_progress_index(self, robot: Point, path: List[Point]) -> int:
        start_idx = min(self._progress_idx, len(path) - 1)
        forward_range = range(start_idx, len(path))
        nearest_forward = min(forward_range, key=lambda idx: robot.dist(path[idx]))
        return max(self._progress_idx, nearest_forward)

    def _target_point(
        self, robot: Point, path: List[Point], start_idx: int
    ) -> tuple[Point, int]:
        target_idx = min(start_idx, len(path) - 1)
        while target_idx < len(path) - 1:
            if robot.dist(path[target_idx]) >= self.lookahead_distance:
                break
            target_idx += 1
        return path[target_idx], target_idx

    def _avoid_obstacles(
        self,
        v_cmd: float,
        w_cmd: float,
        obstacle_info: ObstacleInfo,
        current_velocity: Optional[Velocity2D],
    ) -> tuple[float, float]:
        front = obstacle_info.front_min
        left = obstacle_info.left_min
        right = obstacle_info.right_min

        if front > self.obstacle_stop_distance + self.escape_clearance_hysteresis:
            self._reset_escape_state()

        self._update_deadlock_state(front, current_velocity)

        if self._forced_reverse_steps_remaining > 0:
            turn_sign = self._choose_escape_turn_sign(left, right, w_cmd)
            self._escape_turn_sign = turn_sign
            self._forced_reverse_steps_remaining -= 1
            turn_scale = self._clamp(0.9 * self.obstacle_turn_gain, 0.5, 1.0)
            return -self.reverse_speed, turn_sign * turn_scale * self.w_max

        if front <= self.obstacle_emergency_distance:
            turn_sign = self._choose_escape_turn_sign(left, right, w_cmd)
            self._escape_turn_sign = turn_sign
            self._escape_steps_remaining = self.escape_turn_hold_steps
            turn_scale = self._clamp(0.8 * self.obstacle_turn_gain, 0.4, 1.0)
            return -self.reverse_speed, turn_sign * turn_scale * self.w_max

        if front <= self.obstacle_stop_distance:
            v_cmd = 0.0
            if self._escape_steps_remaining > 0 and abs(self._escape_turn_sign) > 0.5:
                turn_sign = self._escape_turn_sign
                self._escape_steps_remaining -= 1
            else:
                turn_sign = self._choose_escape_turn_sign(left, right, w_cmd)
                self._escape_turn_sign = turn_sign
                self._escape_steps_remaining = self.escape_turn_hold_steps
            turn_scale = self._clamp(0.6 * self.obstacle_turn_gain, 0.3, 1.0)
            w_cmd = turn_sign * turn_scale * self.w_max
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

    def _choose_escape_turn_sign(self, left: float, right: float, w_cmd: float) -> float:
        side_delta = left - right
        if abs(side_delta) > self.escape_side_balance_tolerance:
            return 1.0 if side_delta >= 0.0 else -1.0
        if abs(w_cmd) >= 0.15:
            return 1.0 if w_cmd >= 0.0 else -1.0
        if abs(self._escape_turn_sign) > 0.5:
            return self._escape_turn_sign
        return 1.0

    def _apply_rate_limits(
        self,
        v_cmd: float,
        w_cmd: float,
        current_velocity: Velocity2D,
    ) -> tuple[float, float]:
        max_dv = self.max_linear_accel * self.control_dt
        max_dw = self.max_angular_accel * self.control_dt
        v_limited = self._rate_limit(v_cmd, float(current_velocity.linear), max_dv)
        w_limited = self._rate_limit(w_cmd, float(current_velocity.angular), max_dw)
        return v_limited, w_limited

    @staticmethod
    def _rate_limit(target: float, current: float, max_delta: float) -> float:
        low = current - max_delta
        high = current + max_delta
        return max(low, min(high, target))

    def _reset_escape_state(self) -> None:
        self._escape_turn_sign = 0.0
        self._escape_steps_remaining = 0
        self._blocked_cycles = 0
        self._forced_reverse_steps_remaining = 0

    def _update_deadlock_state(
        self, front: float, current_velocity: Optional[Velocity2D]
    ) -> None:
        if front > self.obstacle_stop_distance:
            self._blocked_cycles = 0
            return
        if current_velocity is None:
            return
        low_speed = abs(float(current_velocity.linear)) <= self.deadlock_speed_epsilon
        if low_speed:
            self._blocked_cycles += 1
        else:
            self._blocked_cycles = 0
        if self._blocked_cycles >= self.deadlock_cycle_threshold:
            self._forced_reverse_steps_remaining = self.deadlock_reverse_steps
            self._blocked_cycles = 0

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))
