#!/usr/bin/env python3
"""Fusao toque + assentamento (Etapa A + Etapa B).

Motivo de existir, medido em SITL (2026-08-05): ligando o sensor de contato
direto na FSM, o desarme e comandado no instante do toque e o ArduPilot
RECUSA -- ele so aceita ~2s depois, quando o proprio criterio de pousado dele
fecha. A FSM congelada nao verifica se o desarme foi aceito, entao ela segue
para o ciclo seguinte e trava (`armed=1` em 1196/1196 amostras, contra 8
desarmes reais no launch original). Detectar o toque nao basta para desarmar.

Este no separa os dois eventos, como o Relatorio.md ja previa:

    FLOATING_APPROACH --(contato com agua)--> TOUCHED --(assentou)--> SETTLED

Etapa A (toque): `/hydrone/water_contact`, com latch -- uma vez tocado, nao
volta atras dentro do ciclo. Presenca de agua, nao amplitude de impacto.

Etapa B (assentamento): motor cortado E atitude dentro de banda segura,
SUSTENTADOS por T_settle. Nao exige estacionaridade total, que e o que o
detector nativo do ArduPilot exige e que a onda impede num casco que boia
(Relatorio.md, secao "Confirmacao de assentamento").

O desarme e disparado por `/hydrone/settled`, nunca por `/hydrone/touchdown`.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray


def roll_pitch_graus(q) -> tuple[float, float]:
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    pitch = math.asin(sinp)
    return math.degrees(roll), math.degrees(pitch)


class FusionDetector(Node):

    def __init__(self) -> None:
        super().__init__('fusion_detector')

        # tau_u=0.30 e banda=15deg vem do Teste Inicial (B1/B3 em
        # settle_criteria.py). A banda tem margem fina medida (oscilacao de
        # 13.6deg em log_37_c2, a 1.4deg de encostar) -- ver F6.
        self.declare_parameter('tau_u', 0.30)
        self.declare_parameter('banda_graus', 15.0)
        self.declare_parameter('t_settle', 1.0)
        self.declare_parameter('rate_hz', 20.0)

        self.tau_u = float(self.get_parameter('tau_u').value)
        self.banda = float(self.get_parameter('banda_graus').value)
        self.t_settle = float(self.get_parameter('t_settle').value)

        self._contato = False
        self._motor = None
        self._att = None
        self._tocou = False
        self._assentou = False
        self._t_ok_desde = None
        self._saiu_da_agua = False

        self.pub_touch = self.create_publisher(Bool, '/hydrone/touchdown', 10)
        self.pub_settled = self.create_publisher(Bool, '/hydrone/settled', 10)
        self.create_subscription(Bool, '/hydrone/water_contact', self._contato_cb, 10)
        self.create_subscription(Float32MultiArray, '/hydrone/motor_out', self._motor_cb, 20)
        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)

        self.get_logger().info(
            f'FusionDetector | tau_u={self.tau_u} banda={self.banda}deg '
            f'T_settle={self.t_settle}s')

    def _contato_cb(self, msg: Bool) -> None:
        self._contato = msg.data

    def _motor_cb(self, msg: Float32MultiArray) -> None:
        if msg.data:
            self._motor = sum(msg.data) / len(msg.data)

    def _odom_cb(self, msg: Odometry) -> None:
        self._att = roll_pitch_graus(msg.pose.pose.orientation)

    def _tick(self) -> None:
        t = self.get_clock().now().nanoseconds * 1e-9

        # Toque e uma BORDA seco->molhado, nao um nivel: parado na agua o
        # sensor le "molhado" o tempo todo, entao so conta como toque depois
        # de o veiculo ter saido da agua. Medido 2026-08-05: sem esta guarda a
        # Etapa A trava antes da decolagem e a FSM desarma no ar.
        if not self._contato:
            # saiu da agua: e AQUI que o ciclo rearma, nao no desarme. Parado
            # na agua o sensor le "molhado" para sempre, entao rearmar por
            # desarme deixa a FSM presa em LAND esperando um toque que nao
            # pode mais acontecer (medido 2026-08-05, ciclo 2).
            if self._tocou:
                self.get_logger().info('saiu da agua -> ciclo rearmado')
            self._saiu_da_agua = True
            self._tocou = False
            self._assentou = False
            self._t_ok_desde = None
        elif self._saiu_da_agua and not self._tocou:
            self._tocou = True
            self.get_logger().info('ETAPA A: TOUCHED (contato com agua)')

        if self._tocou and not self._assentou and self._motor is not None and self._att:
            roll, pitch = self._att
            ok = (self._motor < self.tau_u
                  and abs(roll) < self.banda and abs(pitch) < self.banda)
            if ok:
                if self._t_ok_desde is None:
                    self._t_ok_desde = t
                elif t - self._t_ok_desde >= self.t_settle:
                    self._assentou = True
                    self.get_logger().info(
                        f'ETAPA B: SETTLED | motor={self._motor:.3f} '
                        f'roll={roll:.1f} pitch={pitch:.1f}')
            else:
                self._t_ok_desde = None

        self.pub_touch.publish(Bool(data=self._tocou))
        self.pub_settled.publish(Bool(data=self._assentou))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
