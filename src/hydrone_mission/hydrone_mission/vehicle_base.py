"""Interface de veiculo agnostica a backend (Camada 2, fleet skeleton).

Correcao de arquitetura: esta classe NAO simula mais dinamica (nada de
integrar forcas/torques aqui dentro). O supervisor decide (publica
comando); quem simula a fisica e o backend/simulador, que publica de volta
o estado real via topico de odometria -- exatamente o mesmo papel que
ardupilot_bridge.py cumpre para a Camada 1. VeiculoBase e so a interface:
publica comando, consome estado."""
from abc import ABC

import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class VeiculoBase(Node, ABC):
    def __init__(self, id_veiculo: str) -> None:
        super().__init__(id_veiculo)
        self.id = id_veiculo

        self._x = 0.0
        self._y = 0.0
        self._z = 0.0

        self.grupo_sensores = ReentrantCallbackGroup()
        self.grupo_controle = MutuallyExclusiveCallbackGroup()

        self.sub_telemetria = self.create_subscription(
            Odometry,
            f'/{self.id}/odometria',
            self._atualizar_estado_cb,
            10,
            callback_group=self.grupo_sensores,
        )
        self.pub_comando = self.create_publisher(
            Twist, f'/{self.id}/cmd_vel', 10)

        self.get_logger().info(f'[{self.id}] No iniciado e aguardando telemetria...')

    @property
    def posicao(self):
        return (self._x, self._y, self._z)

    def _atualizar_estado_cb(self, msg: Odometry) -> None:
        """Consome o estado publicado pelo backend/simulador."""
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        self._z = msg.pose.pose.position.z

    def publicar_comando(self, twist: Twist) -> None:
        """Publica o comando de velocidade para o backend/simulador executar."""
        self.pub_comando.publish(twist)


class Drone(VeiculoBase):
    def __init__(self, id_veiculo: str, massa: float, matriz_inercia) -> None:
        super().__init__(id_veiculo)
        self.massa = massa
        self.matriz_inercia = matriz_inercia


class Barco(VeiculoBase):
    def __init__(self, id_veiculo: str, massa: float, matriz_amortecimento_hidro) -> None:
        super().__init__(id_veiculo)
        self.massa = massa
        self.amortecimento = matriz_amortecimento_hidro


def main(args=None) -> None:
    rclpy.init(args=args)

    matriz_inercia_drone = np.diag([0.1, 0.1, 0.2])
    matriz_arrasto_barco = np.diag([10.0, 15.0, 5.0])
    uav = Drone(id_veiculo='UAV_01', massa=1.5, matriz_inercia=matriz_inercia_drone)
    usv = Barco(id_veiculo='USV_01', massa=15.0, matriz_amortecimento_hidro=matriz_arrasto_barco)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(uav)
    executor.add_node(usv)

    print('Iniciando controle da frota...')
    try:
        executor.spin()
    except KeyboardInterrupt:
        print('Desligando sistema...')
    finally:
        uav.destroy_node()
        usv.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
