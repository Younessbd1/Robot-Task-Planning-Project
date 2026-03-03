"""Noeud ROS de planification de taches (service get_action)."""

from __future__ import annotations

from pacr_interfaces.msg import Pose2D
from pacr_interfaces.srv import GetAction
import rclpy
from rclpy.node import Node

from pacr_solutions.task_planner import (
    TaskAction,
    ParametresDuree,
    TaskPlannerMDP,
)


class TaskPlanningNode(Node):
    """Noeud ROS exposant le service ``get_action``."""

    def __init__(self):
        """Initialiser le noeud et exposer le service get_action."""
        super().__init__('task_planning')

        self.declare_parameter('service_name', 'get_action')
        self.declare_parameter('gamma', 0.98)
        self.declare_parameter('epsilon', 1e-6)
        self.declare_parameter('max_iterations', 1000)
        self.declare_parameter('invalid_action_penalty', 100.0)
        self.declare_parameter('completion_bonus', 220.0)

        self.declare_parameter('duration_pick', 5.0)
        self.declare_parameter('duration_place', 5.0)
        self.declare_parameter('duration_transform', 10.0)
        self.declare_parameter('duration_wait', 1.0)

        self.declare_parameter('goto_speed_mps', 0.8)
        self.declare_parameter('goto_overhead_s', 1.0)

        self.planner = self._create_planner()

        service_name = str(self.get_parameter('service_name').value)
        self.service = self.create_service(
            GetAction,
            service_name,
            self.get_action_cb,
        )
        self.get_logger().info(
            "[TaskPlanning] service '%s' pret (VI: %d iterations, delta=%.3e)."
            % (service_name, self.planner.iterations, self.planner.delta)
        )

    def _create_planner(self) -> TaskPlannerMDP:
        """Construire le planificateur MDP depuis les parametres ROS."""
        gamma = float(self.get_parameter('gamma').value)
        epsilon = float(self.get_parameter('epsilon').value)
        max_iterations = int(self.get_parameter('max_iterations').value)
        invalid_action_penalty = float(
            self.get_parameter('invalid_action_penalty').value
        )
        completion_bonus = float(
            self.get_parameter('completion_bonus').value
        )

        durees = ParametresDuree(
            pick=float(self.get_parameter('duration_pick').value),
            place=float(self.get_parameter('duration_place').value),
            transform=float(self.get_parameter('duration_transform').value),
            wait=float(self.get_parameter('duration_wait').value),
            goto_speed_mps=float(self.get_parameter('goto_speed_mps').value),
            goto_overhead_s=float(self.get_parameter('goto_overhead_s').value),
        )

        return TaskPlannerMDP(
            gamma=gamma,
            epsilon=epsilon,
            max_iterations=max_iterations,
            invalid_action_penalty=invalid_action_penalty,
            durees=durees,
            completion_bonus=completion_bonus,
        )

    def get_action_cb(
        self,
        request: GetAction.Request,
        response: GetAction.Response,
    ) -> GetAction.Response:
        """Calculer l'action optimale pour l'etat logique courant."""
        robot_location = int(request.controlled_robot_location)
        object_state = int(request.object_state)

        # Champs conserves pour compatibilite d'interface.
        _ = request.controlled_robot_pose
        _ = request.concurrent_robot_pose
        _ = request.workshop_state

        action = self.planner.compute_action(robot_location, object_state)

        self.get_logger().info(
            f'[TaskPlanning] get_action(location={robot_location}, '
            f'object={object_state}) -> action={action}'
        )

        if object_state == GetAction.Request.O_NO_OBJECT:
            self.get_logger().warning(
                '[TaskPlanning] object_state=O_NO_OBJECT recu: repli WAIT.'
            )
        elif not self.planner.etat_est_supporte(robot_location, object_state):
            self.get_logger().warning(
                '[TaskPlanning] etat hors modele '
                f'(location={robot_location}, object={object_state}): WAIT.'
            )
            action = int(TaskAction.WAIT)

        if not self.planner.action_est_supportee(action):
            self.get_logger().warning(
                f'[TaskPlanning] action inconnue ({action}): repli WAIT.'
            )
            action = int(TaskAction.WAIT)

        response.action = action
        response.target_pose = Pose2D(x=0.0, y=0.0, theta=0.0)
        return response


def main(args=None):
    """Lancer le noeud."""
    rclpy.init(args=args)
    node = TaskPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()