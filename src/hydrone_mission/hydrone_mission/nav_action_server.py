"""Servidor da Action NavigateToWaypoint (Camada 2). Navegacao SEMPRE em
GUIDED comandada por este servidor via /hydrone/setpoint -- nunca modo AUTO
com missao pre-carregada no ArduPilot. Consome /hydrone/odom de verdade
(sem posicao estatica) e nunca bloqueia o executor: o laco de espera usa
rclpy.Rate sob MultiThreadedExecutor + ReentrantCallbackGroup, nunca
time.sleep dentro do callback."""
import math

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from hydrone_core.fsm_base import Freshness
from hydrone_interfaces.action import NavigateToWaypoint


class HydroneNavigationServer(Node):
    def __init__(self) -> None:
        super().__init__('hydrone_nav_server')

        self.declare_parameter('margem_erro', 0.5)
        self.declare_parameter('nav_timeout_s', 60.0)
        self.declare_parameter('tele_timeout', 1.0)
        self.declare_parameter('loop_hz', 20.0)
        self.declare_parameter('feedback_hz', 5.0)

        self.margem_erro = float(self.get_parameter('margem_erro').value)
        self.nav_timeout_s = float(self.get_parameter('nav_timeout_s').value)
        self.loop_hz = float(self.get_parameter('loop_hz').value)
        self.feedback_hz = float(self.get_parameter('feedback_hz').value)
        self.fresh_odom = Freshness(float(self.get_parameter('tele_timeout').value))

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        cbg = ReentrantCallbackGroup()
        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20,
                                  callback_group=cbg)
        self.pub_mode = self.create_publisher(String, '/hydrone/cmd/mode', 10)
        self.pub_setpoint = self.create_publisher(PoseStamped, '/hydrone/setpoint', 10)

        self._action_server = ActionServer(
            self, NavigateToWaypoint, 'hydrone/path_to_nearest_point',
            execute_callback=self.execute_callback,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=cbg)
        self.get_logger().info('Servidor de Navegacao do Hydrone Ativo.')

    def _odom_cb(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z
        self.fresh_odom.touch(self.get_clock().now().nanoseconds * 1e-9)

    def _goal_cb(self, goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_setpoint(self, x: float, y: float, z: float) -> None:
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x = x
        sp.pose.position.y = y
        sp.pose.position.z = z
        self.pub_setpoint.publish(sp)

    def execute_callback(self, goal_handle):
        meta_x = goal_handle.request.target_x
        meta_y = goal_handle.request.target_y
        meta_z = goal_handle.request.target_z
        self.get_logger().info(
            f'Recebido novo Goal de navegacao: ({meta_x}, {meta_y}, {meta_z})')

        self.pub_mode.publish(String(data='GUIDED'))

        goal_timeout = goal_handle.request.timeout_s
        timeout_s = goal_timeout if goal_timeout > 0.0 else self.nav_timeout_s

        rate = self.create_rate(self.loop_hz)
        t_start = self._now()
        deadline = t_start + timeout_s
        t_last_feedback = 0.0
        feedback_period = 1.0 / self.feedback_hz if self.feedback_hz > 0 else 0.2

        while rclpy.ok():
            now = self._now()

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return self._result(False, 'CANCELED')

            if self.fresh_odom.stale(now):
                goal_handle.abort()
                return self._result(False, 'TELEMETRY_STALE')

            if now >= deadline:
                goal_handle.abort()
                return self._result(False, 'TIMEOUT_NAV')

            self._publish_setpoint(meta_x, meta_y, meta_z)
            distancia = math.dist((self.x, self.y, self.z), (meta_x, meta_y, meta_z))

            if (now - t_last_feedback) >= feedback_period:
                feedback_msg = NavigateToWaypoint.Feedback()
                feedback_msg.distance_remaining = distancia
                goal_handle.publish_feedback(feedback_msg)
                t_last_feedback = now

            if distancia <= self.margem_erro:
                goal_handle.succeed()
                return self._result(True, '')

            rate.sleep()

        goal_handle.abort()
        return self._result(False, 'SHUTDOWN')

    def _result(self, path_is_done: bool, abort_reason: str) -> NavigateToWaypoint.Result:
        result = NavigateToWaypoint.Result()
        result.path_is_done = path_is_done
        result.final_x = self.x
        result.final_y = self.y
        result.final_z = self.z
        result.abort_reason = abort_reason
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    server = HydroneNavigationServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        server.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
