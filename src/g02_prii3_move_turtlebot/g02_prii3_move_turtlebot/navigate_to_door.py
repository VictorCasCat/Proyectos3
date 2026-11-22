"""Send a single Nav2 goal from the current AMCL pose to the door."""

from math import cos, isfinite, sin
from time import monotonic
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Int32

class NavigateToDoor(Node):
    """Wait for localization and run one navigation goal."""

    def __init__(self):
        super().__init__('navigate_to_door')
        # Estimated from the RViz view. Adjust against the map before the first run.
        self.declare_parameter('goal_x', 3.20)
        self.declare_parameter('goal_y', 1.10)
        self.declare_parameter('goal_yaw', 1.57)
        self.declare_parameter('final_x', 3.11)
        self.declare_parameter('final_y', 13.0)
        self.declare_parameter('final_yaw', 0.0)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_response = None
        self.aruco_id = None
        self.aruco_detected = False
        self.aruco_subscription = self.create_subscription(
            Int32,
            '/aruco_id',
            self.aruco_callback,
            10
        )

    def aruco_callback(self, msg):
        self.aruco_id = msg.data

        if msg.data == 5 and not self.aruco_detected:
            self.aruco_detected = True
            self.get_logger().info('ArUco de la puerta detectado: ID 5')

    def send_goal(self, x, y, yaw, nombre):

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y

        goal.pose.pose.orientation.z = sin(yaw / 2.0)
        goal.pose.pose.orientation.w = cos(yaw / 2.0)

        self.get_logger().info(
            f'Enviando objetivo {nombre}: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
        )

        self.goal_response = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, self.goal_response)

        handle = self.goal_response.result()

        if not handle.accepted:
            self.get_logger().error(f'Nav2 rechazó el objetivo {nombre}.')
            return False

        self.get_logger().info(f'Objetivo {nombre} aceptado.')

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)

        status = result.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Nav2 confirma llegada a {nombre}.')
            return True

        self.get_logger().error(
            f'No se pudo llegar a {nombre}. Estado: {status}'
        )
        return False

    def navigate(self):

        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value
        goal_yaw = self.get_parameter('goal_yaw').value

        final_x = self.get_parameter('final_x').value
        final_y = self.get_parameter('final_y').value
        final_yaw = self.get_parameter('final_yaw').value

        self.get_logger().info(
            'Esperando la localización de AMCL y la acción de Nav2...'
        )

        deadline = monotonic() + 120.0

        while monotonic() < deadline:

            localized = self.tf_buffer.can_transform(
                'map',
                'base_footprint',
                Time()
            )

            if localized and self.client.server_is_ready():
                break

            rclpy.spin_once(self, timeout_sec=0.2)

        else:
            self.get_logger().error(
                'Tiempo de espera agotado.'
            )
            return 1

        # PRIMER OBJETIVO: PUERTA
        if not self.send_goal(
            goal_x,
            goal_y,
            goal_yaw,
            'PUERTA'
        ):
            return 1

        self.get_logger().info(
            'Robot en la puerta. Esperando ArUco ID 5...'
        )

        # Esperar hasta detectar el ArUco
        while not self.aruco_detected:
            rclpy.spin_once(self, timeout_sec=0.2)

        self.get_logger().info(
            'ArUco ID 5 confirmado. Navegando al destino final.'
        )

        # SEGUNDO OBJETIVO
        if not self.send_goal(
            final_x,
            final_y,
            final_yaw,
            'DESTINO FINAL'
        ):
            return 1

        self.get_logger().info(
            'Destino final alcanzado. Programa terminado.'
        )

        return 0
    
    def cancel_navigation(self):
        """Request cancellation if an interrupted goal was accepted."""
        if self.goal_response is None:
            return
        rclpy.spin_until_future_complete(self, self.goal_response, timeout_sec=2.0)
        if not self.goal_response.done():
            self.get_logger().warning('No se pudo confirmar la aceptación del objetivo.')
            return
        handle = self.goal_response.result()
        if handle.accepted:
            cancellation = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancellation, timeout_sec=2.0)
            if cancellation.done() and cancellation.result().goals_canceling:
                self.get_logger().info('Nav2 aceptó la cancelación.')
            else:
                self.get_logger().warning('Nav2 no confirmó la cancelación.')


def main():
    """Run the navigation node and cancel its goal on Ctrl+C."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NavigateToDoor()
    try:
        return node.navigate()
    except KeyboardInterrupt:
        node.cancel_navigation()
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
