"""Ponte ArduPilot <-> supervisão (Camada 1). Backend padrão: MAVROS.
Expõe o contrato normalizado + /hydrone/imu e /hydrone/motor_out (p/ detector).
Trocar MAVROS<->AP_DDS altera só este arquivo."""

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String, Float32, Float32MultiArray

try:
    from mavros_msgs.msg import State, RCOut
    from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
    _MAVROS_OK = True
except ImportError:  # pragma: no cover
    _MAVROS_OK = False


class ArduPilotBridge(Node):
    def __init__(self) -> None:
        super().__init__('ardupilot_bridge')
        if not _MAVROS_OK:
            self.get_logger().error(
                'mavros_msgs não encontrado. Instale MAVROS ou troque este '
                'backend por AP_DDS. Ver TODOs no arquivo.')
            raise RuntimeError('mavros_msgs ausente')

        self.declare_parameter('pwm_min', 1000.0)
        self.declare_parameter('pwm_span', 1000.0)
        self.pwm_min = float(self.get_parameter('pwm_min').value)
        self.pwm_span = float(self.get_parameter('pwm_span').value)

        self.pub_odom = self.create_publisher(Odometry, '/hydrone/odom', 20)
        self.pub_imu = self.create_publisher(Imu, '/hydrone/imu', 50)
        self.pub_motor = self.create_publisher(Float32MultiArray, '/hydrone/motor_out', 20)
        self.pub_armed = self.create_publisher(Bool, '/hydrone/armed', 10)
        self.pub_mode = self.create_publisher(String, '/hydrone/mode', 10)

        # TODO(AP_DDS): trocar /mavros/* pelos tópicos ap/... do agente XRCE-DDS.
        self.create_subscription(Odometry, '/mavros/local_position/odom',
                                 lambda m: self.pub_odom.publish(m), 20)
        self.create_subscription(Imu, '/mavros/imu/data',
                                 lambda m: self.pub_imu.publish(m), 50)
        self.create_subscription(RCOut, '/mavros/rc/out', self._rcout_cb, 20)
        self.create_subscription(State, '/mavros/state', self._state_cb, 10)

        self.pub_sp_mavros = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.create_subscription(PoseStamped, '/hydrone/setpoint',
                                 lambda m: self.pub_sp_mavros.publish(m), 10)

        self.create_subscription(Bool, '/hydrone/cmd/arm', self._arm_cb, 10)
        self.create_subscription(String, '/hydrone/cmd/mode', self._mode_cb, 10)
        self.create_subscription(Float32, '/hydrone/cmd/takeoff', self._takeoff_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/land', self._land_cb, 10)

        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_takeoff = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.cli_land = self.create_client(CommandTOL, '/mavros/cmd/land')

        self.get_logger().info('ArduPilotBridge (MAVROS) ativa.')

    def _rcout_cb(self, msg) -> None:
        out = Float32MultiArray()
        out.data = [max(0.0, (float(p) - self.pwm_min) / self.pwm_span)
                    for p in msg.channels]
        self.pub_motor.publish(out)

    def _state_cb(self, msg) -> None:
        self.pub_armed.publish(Bool(data=bool(msg.armed)))
        self.pub_mode.publish(String(data=str(msg.mode)))

    def _arm_cb(self, msg: Bool) -> None:
        if not self.cli_arm.service_is_ready():
            self.get_logger().warn('serviço arming indisponível')
            return
        req = CommandBool.Request()
        req.value = bool(msg.data)
        self.cli_arm.call_async(req)

    def _mode_cb(self, msg: String) -> None:
        if not self.cli_mode.service_is_ready():
            self.get_logger().warn('serviço set_mode indisponível')
            return
        req = SetMode.Request()
        req.custom_mode = msg.data
        self.cli_mode.call_async(req)

    def _takeoff_cb(self, msg: Float32) -> None:
        if not self.cli_takeoff.service_is_ready():
            self.get_logger().warn('serviço takeoff indisponível')
            return
        req = CommandTOL.Request()
        req.altitude = float(msg.data)
        self.cli_takeoff.call_async(req)

    def _land_cb(self, msg: Bool) -> None:
        if not msg.data or not self.cli_land.service_is_ready():
            return
        self.cli_land.call_async(CommandTOL.Request())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArduPilotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()