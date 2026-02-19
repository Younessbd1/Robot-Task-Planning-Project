"""Noeud ROS de planification de chemin pour le service get_path.

Ce noeud implemente l'interface `pacr_interfaces/srv/GetPath`.
Il souscrit au topic `costmap` publie par la simulation, puis calcule
un chemin global entre une pose de depart et une pose d'arrivee.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from nav_msgs.msg import OccupancyGrid
from pacr_interfaces.srv import GetPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from pacr_simulation.geometry2d import Point
from pacr_simulation.map_utils import GridMap

from pacr_solutions.planner import GridAStarPlanner


class PathPlanningNode(Node):
    """Noeud principal qui expose le service get_path."""

    def __init__(self):
        super().__init__('path_planning')

        # Parametre simple pour regler le seuil de cellules considerees libres.
        self.declare_parameter('free_threshold', 50)
        free_threshold = int(self.get_parameter('free_threshold').value)
        self.planner = GridAStarPlanner(free_threshold=free_threshold)

        self.costmap: Optional[GridMap] = None

        # QoS "latching" pour recuperer la derniere costmap publiee.
        latching_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.costmap_sub = self.create_subscription(
            OccupancyGrid,
            'costmap',
            self.costmap_cb,
            qos_profile=latching_qos,
        )

        self.get_path_srv = self.create_service(
            GetPath, 'get_path', self.get_path_cb
        )
        self.get_logger().info('[PathPlanning] service get_path pret')

    def costmap_cb(self, msg: OccupancyGrid) -> None:
        """Met a jour la costmap interne a partir du message ROS."""
        self.costmap = GridMap.from_msg(msg)
        self.get_logger().debug('[PathPlanning] costmap recue')

    def get_path_cb(
        self, request: GetPath.Request, response: GetPath.Response
    ) -> GetPath.Response:
        """Traite une requete GetPath et remplit la reponse."""
        if self.costmap is None:
            self.get_logger().warning(
                '[PathPlanning] costmap indisponible: retour d un chemin vide'
            )
            response.path = []
            return response

        start = Point.from_msg(request.start)
        goal = Point.from_msg(request.goal)

        path = self.planner.plan(self.costmap, start, goal)
        response.path = [pt.to_msg() for pt in path]

        self.get_logger().info(
            f'[PathPlanning] requete traitee: {len(response.path)} points'
        )
        return response


def main(args=None):
    """Point d'entree du noeud."""
    rclpy.init(args=args)
    node = PathPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
