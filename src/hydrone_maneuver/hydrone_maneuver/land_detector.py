"""Detector de pouso em superfície aquática (variância de az + gate de motor).

Condição de assentamento (inversa ao pico da transição): var(az) < tau_sigma
E saída média de motor < tau_u, sustentado por t_settle.
Contrato: entra /hydrone/imu (Imu), /hydrone/motor_out (Float32MultiArray);
sai /hydrone/land_detected (Bool). Variância é invariante ao offset de gravidade."""

import rclpy
from rclpy.node import Node
from collections import deque

from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray


class LandDetector(Node):
    def __init__(self) -> None:
        super().__init__('land_detector')

        # Calibrado em ~/hydrone_ws/tuning/ (13 ciclos de hover + 3 pousos
        # reais completos em 2026-07-07; revalidado com 10 pousos reais
        # independentes em 2026-07-08 -- mesmos valores, latencia
        # ~1.35-1.43s apos o toque, zero falso positivo nos 10 runs).
        # tau_u=0.10 (default antigo) media ~2.5-2.75s de latencia (so
        # disparava apos o auto-disarm do ArduPilot).
        self.declare_parameter('window_n', 40)
        self.declare_parameter('tau_sigma', 0.20)
        self.declare_parameter('tau_u', 0.30)
        self.declare_parameter('t_settle', 1.0)
        self.declare_parameter('n_motors', 4)

        self.N = int(self.get_parameter('window_n').value)
        self.tau_sigma = float(self.get_parameter('tau_sigma').value)
        self.tau_u = float(self.get_parameter('tau_u').value)
        self.t_settle = float(self.get_parameter('t_settle').value)
        self.n_motors = int(self.get_parameter('n_motors').value)

        self._az = deque(maxlen=self.N)
        self._motor_mean = 1.0
        self._t_assentado = None
        self._detectado = False
        self._armed = False

        self.sub_imu = self.create_subscription(Imu, '/hydrone/imu', self._imu_cb, 50)
        self.sub_motor = self.create_subscription(
            Float32MultiArray, '/hydrone/motor_out', self._motor_cb, 20)
        self.sub_armed = self.create_subscription(Bool, '/hydrone/armed', self._armed_cb, 10)
        self.pub_land = self.create_publisher(Bool, '/hydrone/land_detected', 10)

        self.timer = self.create_timer(0.05, self._avaliar)
        self.get_logger().info(
            f'LandDetector ativo | N={self.N} tau_sigma={self.tau_sigma} '
            f'tau_u={self.tau_u} T_d={self.t_settle}s')

    def _imu_cb(self, msg: Imu) -> None:
        self._az.append(msg.linear_acceleration.z)

    def _motor_cb(self, msg: Float32MultiArray) -> None:
        if msg.data:
            active = list(msg.data[:self.n_motors])
            self._motor_mean = float(sum(active) / len(active)) if active else 1.0

    def _armed_cb(self, msg: Bool) -> None:
        if msg.data and not self._armed:
            # novo ciclo de voo: rearma a detecção de pouso
            self._detectado = False
            self._t_assentado = None
        self._armed = msg.data

    def _variancia_az(self) -> float | None:
        n = len(self._az)
        if n < self.N:
            return None
        media = sum(self._az) / n
        return sum((a - media) ** 2 for a in self._az) / n

    def _avaliar(self) -> None:
        var = self._variancia_az()
        if var is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        assentado = (var < self.tau_sigma) and (self._motor_mean < self.tau_u)

        if assentado:
            if self._t_assentado is None:
                self._t_assentado = now
            elif (now - self._t_assentado) >= self.t_settle and not self._detectado:
                self._detectado = True
                self.get_logger().info(
                    f'POUSO DETECTADO | var(az)={var:.4f} u_med={self._motor_mean:.3f}')
        else:
            self._t_assentado = None
            self._detectado = False

        self.pub_land.publish(Bool(data=self._detectado))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LandDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()