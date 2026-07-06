import rpy
from rclpy.node import Node
from rclpy.action import ActionClient
from enum import Enum, auto
from hydrone_interfaces.action import NavigateToWaypoint

class FaseMissao(Enum):
    COMMUTE = auto()
    ON_TARGET_ROI = auto()
    IN_TARGET_POSITION = auto()
    RETURN_HOME = auto()

class HydroneMissionPlanner(Node):
    def __init__(self):
        super().__init__('fsm_mission_planner')
        
        self.estado_atual = FaseMissao.COMMUTE
        # O timer é o coração da FSM: roda 10 vezes por segundo para tomar decisões
        self.timer_fsm = self.create_timer(0.1, self.tick_fsm) 
        self.nav_client = ActionClient(self, NavigateToWaypoint, 'hydrone/path_to_nearest_point')
        self.flag_path_is_done = False

   
    def tick_fsm(self):
        """Este laço roda o tempo todo avaliando o que fazer."""
        if self.estado_atual == FaseMissao.COMMUTE:
            # Fica esperando a YOLO achar a boia
            if self.boia_detectada_pela_yolo():
                self.get_logger().info("Boia achada! Mudando para Fase 2.")
                self.estado_atual = FaseMissao.ON_TARGET_ROI
                
                # Assim que muda de fase, já manda o drone voar para o alvo
                self.iniciar_navegacao_roi(x=10.0, y=5.0, z=2.0)

        elif self.estado_atual == FaseMissao.ON_TARGET_ROI:
            # Aqui ele fica esperando a variável "flag_path_is_done" virar True
            if self.flag_path_is_done == True:
                self.get_logger().info("Drone chegou! Mudando para Fase 3 (Descida).")
                self.estado_atual = FaseMissao.IN_TARGET_POSITION
                # Reseta a flag para usar na próxima viagem
                self.flag_path_is_done = False 

        elif self.estado_atual == FaseMissao.IN_TARGET_POSITION:
            # Lógica subaquática entra aqui
            pass

    def boia_detectada_pela_yolo(self):
        # Aqui o tópico da câmera. Retornando True para teste.
        return True

    def iniciar_navegacao_roi(self, x, y, z):
        self.nav_client.wait_for_server()
        goal_msg = NavigateToWaypoint.Goal()
        goal_msg.target_x = x
        goal_msg.target_y = y
        goal_msg.target_z = z
        

        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return
        # Começa a esperar a resposta final
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        """O controlador de voo avisou que chegou!"""
        result = future.result().result
        if result.path_is_done:
            # Essa flag altera a decisão lá em cima no tick_fsm()
            self.flag_path_is_done = True

def main(args=None):
    rclpy.init(args=args)
    mission_planner = HydroneMissionPlanner()
    try:
        rclpy.spin(mission_planner)
    except KeyboardInterrupt:
        pass
    finally:
        mission_planner.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
