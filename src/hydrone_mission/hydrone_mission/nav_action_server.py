import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from hydrone_interfaces.action import NavigateToWaypoint
import numpy as np
import time

class HydroneNavigationServer(Node):
    def __init__(self):
        super().__init__('hydrone_nav_server')
        
        # Cria o servidor de ação que a FSM vai chamar
        self._action_server = ActionServer(
            self,
            NavigateToWaypoint,
            'hydrone/path_to_nearest_point',
            self.execute_callback
        )
        self.get_logger().info("Servidor de Navegação do Hydrone Ativo.")
        
        # Posição atual simulada (na prática, viria da odometria)
        self.posicao_atual = np.array([0.0, 0.0, 0.0])

    def execute_callback(self, goal_handle):
        self.get_logger().info('Recebido novo Goal de navegação...')
        
        meta = np.array([
            goal_handle.request.target_x,
            goal_handle.request.target_y,
            goal_handle.request.target_z
        ])
        
        feedback_msg = NavigateToWaypoint.Feedback()
        
        # Tolerância para considerar que o "Path is done" (ex: 0.5 metros)
        margem_erro = 0.5
        
        # O Loop de Execução (O Controlador atua aqui)
        while True:
            # 1. Calcula a distância matemática até o alvo
            erro_vetor = meta - self.posicao_atual
            distancia = np.linalg.norm(erro_vetor)
            
            # 2. Publica o feedback para a FSM saber que não travou
            feedback_msg.distance_remaining = distancia
            goal_handle.publish_feedback(feedback_msg)
            
            # Condição T11: Chegou no objetivo?
            if distancia <= margem_erro:
                break
                
            # Aqui entraria a chamada para as matrizes de cinemática/controle 
            # para mover self.posicao_atual em direção à meta
            
            time.sleep(0.1) # Simulando o processamento do loop de controle

        # 3. Finaliza a Action com Sucesso
        goal_handle.succeed()
        
        # Retorna o resultado para a FSM
        result = NavigateToWaypoint.Result()
        result.path_is_done = True
        result.final_x = self.posicao_atual[0]
        result.final_y = self.posicao_atual[1]
        result.final_z = self.posicao_atual[2]
        
        self.get_logger().info('Objetivo alcançado. Path is done = True.')
        return result
def main(args=None):
    rclpy.init(args=args)
    server = HydroneNavigationServer()
    try:
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        server.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
