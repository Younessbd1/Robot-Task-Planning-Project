"""Noeud ROS de suivi de chemin pour le service get_cmd.

Ce noeud implemente l'interface `pacr_interfaces/srv/GetCmd`.
Il calcule une commande lineaire/angulaire pour suivre un chemin
et utilise le laser frontal pour un evitement reactif simple.
"""

from __future__ import annotations

import math
from typing import List, Optional

import rclpy
from pacr_interfaces.msg import Velocity2D
from pacr_interfaces.srv import GetCmd
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from pacr_simulation.geometry2d import Point, Pose

from pacr_solutions.controller import ObstacleInfo, PathFollowingController


class PathFollowingNode(Node):
    """Noeud principal qui expose le service get_cmd."""

    def __init__(self):
        super().__init__('path_following')

        # Parametres du controle.
        self.declare_parameter('v_max', 0.5)
        self.declare_parameter('w_max', 1.0)
        self.declare_parameter('lookahead_distance', 0.6)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('angle_tolerance', 0.15)
        self.declare_parameter('forward_angle_threshold', 0.5)
        self.declare_parameter('kp_v', 0.8)
        self.declare_parameter('kp_w', 1.8)
        self.declare_parameter('obstacle_stop_distance', 0.55)
        self.declare_parameter('obstacle_slow_distance', 1.1)
        self.declare_parameter('obstacle_turn_gain', 2.0)
        self.declare_parameter('obstacle_emergency_distance', 0.35)
        self.declare_parameter('reverse_speed', 0.18)
        self.declare_parameter('escape_turn_hold_steps', 12)
        self.declare_parameter('escape_clearance_hysteresis', 0.06)
        self.declare_parameter('escape_side_balance_tolerance', 0.12)
        self.declare_parameter('deadlock_cycle_threshold', 6)
        self.declare_parameter('deadlock_speed_epsilon', 0.03)
        self.declare_parameter('deadlock_reverse_steps', 16)
        self.declare_parameter('max_linear_accel', 0.8)
        self.declare_parameter('max_angular_accel', 2.5)
        self.declare_parameter('control_frequency', 10.0)
        self.declare_parameter('front_sector_half_angle', 0.40)
        self.declare_parameter('scan_topic', '/controlled_robot/scan')

        # La logique de controle est isolee dans une classe dediee
        # pour separer l'interface ROS de l'algorithmique.
        self.controller = PathFollowingController(
            v_max=float(self.get_parameter('v_max').value),
            w_max=float(self.get_parameter('w_max').value),
            lookahead_distance=float(self.get_parameter('lookahead_distance').value),
            goal_tolerance=float(self.get_parameter('goal_tolerance').value),
            angle_tolerance=float(self.get_parameter('angle_tolerance').value),
            forward_angle_threshold=float(
                self.get_parameter('forward_angle_threshold').value
            ),
            kp_v=float(self.get_parameter('kp_v').value),
            kp_w=float(self.get_parameter('kp_w').value),
            obstacle_stop_distance=float(
                self.get_parameter('obstacle_stop_distance').value
            ),
            obstacle_slow_distance=float(
                self.get_parameter('obstacle_slow_distance').value
            ),
            obstacle_turn_gain=float(self.get_parameter('obstacle_turn_gain').value),
            control_dt=1.0
            / max(1e-3, float(self.get_parameter('control_frequency').value)),
            max_linear_accel=float(self.get_parameter('max_linear_accel').value),
            max_angular_accel=float(self.get_parameter('max_angular_accel').value),
            obstacle_emergency_distance=float(
                self.get_parameter('obstacle_emergency_distance').value
            ),
            escape_turn_hold_steps=int(
                self.get_parameter('escape_turn_hold_steps').value
            ),
            escape_clearance_hysteresis=float(
                self.get_parameter('escape_clearance_hysteresis').value
            ),
            escape_side_balance_tolerance=float(
                self.get_parameter('escape_side_balance_tolerance').value
            ),
            reverse_speed=float(self.get_parameter('reverse_speed').value),
            deadlock_cycle_threshold=int(
                self.get_parameter('deadlock_cycle_threshold').value
            ),
            deadlock_speed_epsilon=float(
                self.get_parameter('deadlock_speed_epsilon').value
            ),
            deadlock_reverse_steps=int(
                self.get_parameter('deadlock_reverse_steps').value
            ),
        )

        self.last_scan: Optional[LaserScan] = None
        self.front_sector_half_angle = float(
            self.get_parameter('front_sector_half_angle').value
        )
        scan_topic = str(self.get_parameter('scan_topic').value)
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_cb, 10
        )
        self.get_cmd_srv = self.create_service(GetCmd, 'get_cmd', self.get_cmd_cb)
        self.get_logger().info('[PathFollowing] service get_cmd pret')

    def scan_cb(self, msg: LaserScan) -> None:
        """Met a jour le dernier scan laser disponible."""
        self.last_scan = msg

    def get_cmd_cb(
        self, request: GetCmd.Request, response: GetCmd.Response
    ) -> GetCmd.Response:
        """Traite une requete GetCmd et remplit la reponse."""
        pose = Pose.from_msg(request.pose)
        goal = Pose.from_msg(request.goal)
        path = [Point.from_msg(p) for p in request.path]
        obstacle_info = self._extract_obstacles(self.last_scan)

        finished, command = self.controller.compute_command(
            pose=pose,
            path=path,
            goal=goal,
            current_velocity=request.velocity,
            obstacle_info=obstacle_info,
        )

        response.finished = finished
        response.command = command
        return response

    def _extract_obstacles(self, scan: Optional[LaserScan]) -> Optional[ObstacleInfo]:
        """Extrait des distances minimales frontales/gauche/droite."""
        if scan is None or not scan.ranges:
            return None

        finite_ranges = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r > scan.range_max:
                continue
            # Mesure sous range_min = obstacle tres proche.
            # On la garde au lieu de l'ignorer pour eviter les contacts
            # ou glissements non detectes en face-a-face.
            if r < scan.range_min:
                r = max(0.0, float(scan.range_min))
            angle = scan.angle_min + i * scan.angle_increment
            finite_ranges.append((angle, r))

        if not finite_ranges:
            return None

        front_half = max(0.1, min(0.7, self.front_sector_half_angle))
        front = self._min_in_sector(finite_ranges, -front_half, front_half)
        left = self._min_in_sector(finite_ranges, 0.35, 1.57)
        right = self._min_in_sector(finite_ranges, -1.57, -0.35)
        return ObstacleInfo(front_min=front, left_min=left, right_min=right)

    @staticmethod
    def _min_in_sector(samples: List[tuple[float, float]], a_min: float, a_max: float) -> float:
        values = [dist for angle, dist in samples if a_min <= angle <= a_max]
        if not values:
            return float('inf')
        return min(values)


def main(args=None):
    """Point d'entree du noeud."""
    rclpy.init(args=args)
    node = PathFollowingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
