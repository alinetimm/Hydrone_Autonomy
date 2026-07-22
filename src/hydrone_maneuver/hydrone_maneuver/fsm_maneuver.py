"""FSM de manobra do MVP Hydrone (Forma B): takeoff->hover->land->disarm em
GUIDED via ponte. Fala o contrato normalizado; não depende do backend.
Estados: DISARMED->PREFLIGHT->ARMED->TAKEOFF->HOVER->LAND->DISARMED, +FAILSAFE."""

import rclpy
from rclpy.node import Node
from enum import Enum, auto

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String, Float32

from hydrone_core.fsm_base import SustainedGuard, Freshness


class Estado(Enum):
    DISARMED = auto()
    PREFLIGHT = auto()
    ARMED = auto()
    TAKEOFF = auto()
    HOVER = auto()
    LAND = auto()
    FAILSAFE = auto()


class FSMManeuver(Node):
    def __init__(self) -> None:
        super().__init__('fsm_maneuver')

        self.declare_parameter('target_alt', 2.0)
        self.declare_parameter('eps_alt', 0.15)
        self.declare_parameter('delta_vz', 0.10)
        self.declare_parameter('t_settle', 1.0)
        self.declare_parameter('hover_s', 5.0)
        self.declare_parameter('tele_timeout', 1.0)
        self.declare_parameter('auto_start', True)

        self.target_alt = float(self.get_parameter('target_alt').value)
        self.eps = float(self.get_parameter('eps_alt').value)
        self.delta = float(self.get_parameter('delta_vz').value)
        self.hover_s = float(self.get_parameter('hover_s').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        t_settle = float(self.get_parameter('t_settle').value)

        self.g_takeoff = SustainedGuard(t_settle)
        self.fresh_odom = Freshness(float(self.get_parameter('tele_timeout').value))

        self.z = 0.0
        self.vz = 0.0
        self.x = 0.0
        self.y = 0.0
        self.armed = False
        self.mode = ''
        self.land_detected = False
        self._t_hover_ini = None
        self._start_cycle_requested = False
        self._land_cmd_received = False

        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20)
        self.create_subscription(Bool, '/hydrone/armed', self._armed_cb, 10)
        self.create_subscription(String, '/hydrone/mode', self._mode_cb, 10)
        self.create_subscription(Bool, '/hydrone/land_detected', self._land_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/start_cycle', self._start_cycle_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/land', self._cmd_land_signal_cb, 10)

        self.pub_setpoint = self.create_publisher(PoseStamped, '/hydrone/setpoint', 10)
        self.pub_arm = self.create_publisher(Bool, '/hydrone/cmd/arm', 10)
        self.pub_mode = self.create_publisher(String, '/hydrone/cmd/mode', 10)
        self.pub_takeoff = self.create_publisher(Float32, '/hydrone/cmd/takeoff', 10)
        self.pub_land = self.create_publisher(Bool, '/hydrone/cmd/land', 10)
        self.pub_state = self.create_publisher(String, '/hydrone/fsm_state', 10)

        self.estado = Estado.DISARMED
        self._cmd_enviado = False
        self.pub_state.publish(String(data=self.estado.name))
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('FSM de manobra iniciada em DISARMED.')

    def _odom_cb(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z
        self.vz = msg.twist.twist.linear.z
        self.fresh_odom.touch(self.get_clock().now().nanoseconds * 1e-9)

    def _armed_cb(self, msg: Bool) -> None:
        self.armed = msg.data

    def _mode_cb(self, msg: String) -> None:
        self.mode = msg.data

    def _land_cb(self, msg: Bool) -> None:
        self.land_detected = msg.data

    def _start_cycle_cb(self, msg: Bool) -> None:
        if msg.data:
            self._start_cycle_requested = True

    def _cmd_land_signal_cb(self, msg: Bool) -> None:
        if msg.data and self.estado == Estado.HOVER:
            self._land_cmd_received = True

    def _transicao(self, novo: Estado) -> None:
        self.get_logger().info(f'{self.estado.name} -> {novo.name}')
        self.estado = novo
        self._cmd_enviado = False
        self.g_takeoff.reset()
        self.pub_state.publish(String(data=novo.name))

    def _hold_setpoint(self, z: float) -> None:
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x = self.x
        sp.pose.position.y = self.y
        sp.pose.position.z = z
        self.pub_setpoint.publish(sp)

    def tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9

        if self.estado not in (Estado.DISARMED, Estado.FAILSAFE):
            if self.fresh_odom.stale(now):
                self.get_logger().warn('Telemetria obsoleta -> FAILSAFE')
                self._transicao(Estado.FAILSAFE)
                return

        if self.estado == Estado.DISARMED:
            if self.auto_start:
                self._transicao(Estado.PREFLIGHT)
            elif self._start_cycle_requested:
                self._start_cycle_requested = False
                self._transicao(Estado.PREFLIGHT)

        elif self.estado == Estado.PREFLIGHT:
            if not self._cmd_enviado:
                self.pub_mode.publish(String(data='GUIDED'))
                self._cmd_enviado = True
            if self.mode == 'GUIDED' and not self.fresh_odom.stale(now):
                self._transicao(Estado.ARMED)

        elif self.estado == Estado.ARMED:
            if not self._cmd_enviado:
                self.pub_arm.publish(Bool(data=True))
                self._cmd_enviado = True
            if self.armed:
                self._transicao(Estado.TAKEOFF)

        elif self.estado == Estado.TAKEOFF:
            if not self._cmd_enviado:
                self.pub_takeoff.publish(Float32(data=self.target_alt))
                self._cmd_enviado = True
            cond = (abs(self.z - self.target_alt) < self.eps
                    and abs(self.vz) < self.delta)
            if self.g_takeoff.update(cond, now):
                self._transicao(Estado.HOVER)
                self._t_hover_ini = now

        elif self.estado == Estado.HOVER:
            self._hold_setpoint(self.target_alt)
            if self.hover_s < 0:
                if self._land_cmd_received:
                    self._land_cmd_received = False
                    self._transicao(Estado.LAND)
            elif self._t_hover_ini is not None and (now - self._t_hover_ini) >= self.hover_s:
                self._transicao(Estado.LAND)

        elif self.estado == Estado.LAND:
            if not self._cmd_enviado:
                self.pub_land.publish(Bool(data=True))
                self._cmd_enviado = True
            if self.land_detected:
                self.pub_arm.publish(Bool(data=False))
                self._transicao(Estado.DISARMED)

        elif self.estado == Estado.FAILSAFE:
            if not self._cmd_enviado:
                self.pub_mode.publish(String(data='LAND'))
                self.pub_land.publish(Bool(data=True))
                self._cmd_enviado = True
            if self.land_detected:
                self.pub_arm.publish(Bool(data=False))
                self._transicao(Estado.DISARMED)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FSMManeuver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()