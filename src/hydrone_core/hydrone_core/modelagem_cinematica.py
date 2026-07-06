import numpy as np
from abc import ABC, abstractmethod
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from nav_msgs.msg import Odometry  # Mensagem padrão do ROS para posição/velocidade

# 1. A CLASSE BASE (Agora é um Nó do ROS 2)
class VeiculoBase(Node, ABC):
    def __init__(self, id_veiculo):
        # Inicializa o Nó ROS com o nome do veículo
        super().__init__(id_veiculo)
        self.id = id_veiculo
        
        # Estado (6-DOF)
        self._eta = np.zeros(6) 
        self._nu = np.zeros(6)

        # Grupos de Concorrência do ROS 2
        self.grupo_sensores = ReentrantCallbackGroup()
        self.grupo_controle = MutuallyExclusiveCallbackGroup()

        self.sub_telemetria = self.create_subscription(
            Odometry,
            f'/{self.id}/odometria',
            self._atualizar_estado_cb,
            10,
            callback_group=self.grupo_sensores
        )

        self.dt = 0.02
        self.timer_controle = self.create_timer(
            self.dt,
            self._loop_de_controle_cb,
            callback_group=self.grupo_controle
        )
        self.get_logger().info(f"[{self.id}] Nó iniciado e aguardando telemetria...")

    @property
    def posicao(self):
        return self._eta[0:3]

    def _atualizar_estado_cb(self, msg):
        """Callback acionado automaticamente quando chega dado do sensor"""
        self._eta[0] = msg.pose.pose.position.x
        self._eta[1] = msg.pose.pose.position.y
        self._eta[2] = msg.pose.pose.position.z

    def _loop_de_controle_cb(self):
        """Callback acionado a 50Hz para calcular a física e controle"""
        # Em um caso real, forcas_torques viria do algoritmo de controle (PID, MPC, etc)
        forcas_torques_calculados = np.array([10, 0, 0, 0, 0, 5]) 
        

        self.calcular_cinematica(self.dt, forcas_torques_calculados)
        self.get_logger().info(f"[{self.id}] Posição atualizada: {self.posicao}")

    @abstractmethod
    def calcular_cinematica(self, dt, forcas_torques):
        pass



class Drone(VeiculoBase):
    def __init__(self, id_veiculo, massa, matriz_inercia):
        super().__init__(id_veiculo) # Chama o __init__ do VeiculoBase/Node
        self.massa = massa
        self.matriz_inercia = matriz_inercia

    def calcular_cinematica(self, dt, forcas_torques):
        # Aqui entra a  modelagem matemática de voo (UAV/HUAUV)
        # self._eta += ... 
        pass

class Barco(VeiculoBase):
    def __init__(self, id_veiculo, massa, matriz_amortecimento_hidro):
        super().__init__(id_veiculo)
        self.massa = massa
        self.amortecimento = matriz_amortecimento_hidro

    def calcular_cinematica(self, dt, forcas_torques):
        # Aqui entra a modelagem hidrodinâmica focada em Surge, Sway e Yaw
        pass



def main(args=None):
    rclpy.init(args=args)


    matriz_inercia_drone = np.diag([0.1, 0.1, 0.2])
    matriz_arrasto_barco = np.diag([10.0, 15.0, 5.0])
    uav = Drone(id_veiculo="UAV_01", massa=1.5, matriz_inercia=matriz_inercia_drone)
    usv = Barco(id_veiculo="USV_01", massa=15.0, matriz_amortecimento_hidro=matriz_arrasto_barco)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(uav)
    executor.add_node(usv)

    print("Iniciando controle da frota...")
    try:

        executor.spin()
    except KeyboardInterrupt:
        print("Desligando sistema...")
    finally:
        uav.destroy_node()
        usv.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()