#!/usr/bin/env python3
"""Sensor de contato com a agua, EMULADO em simulacao.

Stub do hardware: publica o mesmo topico (`/hydrone/water_contact`) que o no de
driver do sensor fisico vai publicar quando o hardware chegar. Quem consome nao
distingue os dois -- e isso que torna a emulacao util.

ESCOPO E LIMITE (leia antes de citar qualquer resultado obtido com este no):
o ArduPilot SITL nao tem agua. Nao ha superficie, nem empuxo, nem onda. O plano
d'agua aqui e uma ALTURA QUE ESTE NO DEFINE (parametro `z_agua`), e o veiculo
pousa em solo rigido por baixo. Portanto este no NAO valida "o sensor detecta
agua" -- ele acerta por construcao. O que ele valida e o encanamento e a logica
a jusante: contrato de topicos, no de fusao, transicao da FSM, desarme.
Detecao fisica fica para a bancada e para a fase de agua controlada
(ver PLANO_TESTES_DETECTOR_HW.md).

Modelo. Ideal por geometria, com os defeitos do sensor real por cima:

    z_sensor  = odom.pose.position.z + z_offset_sensor
    molhado   = z_sensor < z_agua                          (ideal)

Os defeitos sao opcionais e TODOS tem default que reproduz o sensor ideal
(latencia 0, debounce 0, filme 0), no mesmo padrao de parametro
default-preserving da regra 2 do FROZEN.md. Ligue um de cada vez para medir
a robustez da logica a jusante:

    latencia_s   atraso entre a condicao fisica e a publicacao
    debounce_s   tempo minimo no estado novo antes de aceitar a troca
    filme_s      apos sair da agua, continua "molhado" por N segundos
                 (assimetria real do eletrodo: molha em ms, seca em segundos)

Enquanto a bancada nao medir esses valores no sensor real (balde + video a
240fps, ver discussao no historico do projeto), eles sao VARRIDOS em faixa, nao
fixados em valor pontual -- o resultado util e "a logica aguenta ate X", que
vira requisito de compra, nao um numero unico sem proveniencia.
"""
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool


class WaterContactSim(Node):

    def __init__(self) -> None:
        super().__init__('water_contact_sim')

        # z_agua=0.0 e a origem do EKF (altura de casa), que no SITL e o proprio
        # solo -- ou seja, o toque emulado coincide com o pouso real do SITL.
        self.declare_parameter('odom_topic', '/hydrone/odom')
        self.declare_parameter('z_agua', 0.0)
        self.declare_parameter('z_offset_sensor', 0.0)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('latencia_s', 0.0)
        self.declare_parameter('debounce_s', 0.0)
        self.declare_parameter('filme_s', 0.0)

        self.z_agua = float(self.get_parameter('z_agua').value)
        self.z_offset = float(self.get_parameter('z_offset_sensor').value)
        self.latencia = float(self.get_parameter('latencia_s').value)
        self.debounce = float(self.get_parameter('debounce_s').value)
        self.filme = float(self.get_parameter('filme_s').value)
        rate = float(self.get_parameter('rate_hz').value)

        self._z = None
        self._pendente = deque()      # (t_publicacao, valor) -- fila de latencia
        self._cand = None             # (valor, t_inicio) -- candidato em debounce
        self._bruto = False           # estado ja aceito pelo debounce
        self._saida = False           # estado publicado
        self._t_molhou_fim = None     # instante em que o filme residual expira

        self.pub = self.create_publisher(Bool, '/hydrone/water_contact', 10)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._odom_cb, 20)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'WaterContactSim (EMULADO, sem fisica de agua) | z_agua={self.z_agua} '
            f'offset={self.z_offset} latencia={self.latencia}s '
            f'debounce={self.debounce}s filme={self.filme}s')

    def _odom_cb(self, msg: Odometry) -> None:
        self._z = msg.pose.pose.position.z

    def _agora(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self) -> None:
        if self._z is None:
            return
        t = self._agora()

        ideal = (self._z + self.z_offset) < self.z_agua

        # debounce: so aceita a troca se o estado novo se sustentar
        if ideal != self._bruto:
            if self._cand is None or self._cand[0] != ideal:
                self._cand = (ideal, t)
            elif t - self._cand[1] >= self.debounce:
                self._bruto = ideal
                self._cand = None
                self._pendente.append((t + self.latencia, ideal))
        else:
            self._cand = None

        # latencia: entrega o que ja venceu
        while self._pendente and self._pendente[0][0] <= t:
            _, valor = self._pendente.popleft()
            if valor:
                self._t_molhou_fim = None
            else:
                # filme residual: continua molhado por mais um tempo
                self._t_molhou_fim = t + self.filme
            self._saida = valor

        publicado = self._saida
        if not publicado and self._t_molhou_fim is not None:
            if t < self._t_molhou_fim:
                publicado = True
            else:
                self._t_molhou_fim = None

        self.pub.publish(Bool(data=publicado))

def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaterContactSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
