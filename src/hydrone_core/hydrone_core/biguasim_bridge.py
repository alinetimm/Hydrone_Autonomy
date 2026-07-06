import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import numpy as np
import biguasim  # Importa o simulador do projeto 

class BiguaSimBridge(Node):
    def __init__(self):
        super().__init__('biguasim_bridge')
        
        # 1. Configuração do Cenário Multi-Agente do BiguaSim 
        self.cfg = {
            "package_name": "SkyDive",               
            "world": "Pier-Harbor",                            
            "main_agent": "uav0",                               
            "ticks_per_sec": 20,
            "frames_per_sec": True,
            "octree_min": 0.02,
            "octree_max": 5.0,                              
            "agents": [                                          
                {                                               
                    "agent_name": "uav0",                       
                    "agent_type": "DjiMatrice",                
                    "sensors": [{"sensor_type": "DynamicsSensor", "socket": "IMUSocket", "configuration": {"UseCOM": True, "UseRPY": False}}],
                    "dynamics": {"batch_size": 1},  
                    "control_abstraction": 'cmd_motor_speeds',
                    "location": [0, 0, 40],
                    "rotation": [0, 0, -90],    
                },
                {                                               
                    "agent_name": "auv0",                       
                    "agent_type": "TorpedoAUV", # Adaptável para o modelo de barco do projeto 
                    "sensors": [{"sensor_type": "DynamicsSensor", "socket": "IMUSocket", "configuration": {"UseCOM": True, "UseRPY": False}}],
                    "dynamics": {"batch_size": 1},  
                    "control_abstraction": 'cmd_depth_heading_rpm_surge',
                    "location": [0, 0, -3],
                    "rotation": [0, 0, -90],    
                }
            ]
        }

        # 2. Inicializa o ambiente do BiguaSim 
        self.get_logger().info("Inicializando ambiente BiguaSim...")
        self.env = biguasim.make(scenario_cfg=self.cfg)
        self.env.reset() # Inicialização obrigatória 

        # 3. ROS 2 Publishers (Envia dados do simulador para seus controladores)
        self.pub_uav_odom = self.create_publisher(Odometry, '/UAV_01/odometria', 10)
        self.pub_usv_odom = self.create_publisher(Odometry, '/USV_01/odometria', 10)

        # 4. ROS 2 Subscribers (Escuta comandos enviados pelos seus controladores)
        self.cmd_uav = [300.0, 300.0, 300.0, 300.0] # Comandos iniciais/fictícios de motores 
        self.cmd_usv = [3.0, 0.0, 1000.0, 1.0]      # Profundidade, Rumo, RPM, Surge 

        self.sub_uav_cmd = self.create_subscription(Twist, '/UAV_01/cmd_vel', self.uav_cmd_cb, 10)
        self.sub_usv_cmd = self.create_subscription(Twist, '/USV_01/cmd_vel', self.usv_cmd_cb, 10)

        # 5. Timer do Simulador (Roda a 20Hz, casado com o ticks_per_sec do simulador) 
        self.timer_sim = self.create_timer(0.05, self.loop_simulacao)
        self.get_logger().info("Ponte BiguaSim-ROS 2 Ativa!")

    def uav_cmd_cb(self, msg):
        """Traduz comandos Twist do ROS para velocidade de motores do BiguaSim """
        # Exemplo simples: mapeia a entrada linear Z para os motores
        throttle = 300.0 + (msg.linear.z * 10.0)
        self.cmd_uav = [throttle, throttle, throttle, throttle]

    def usv_cmd_cb(self, msg):
        """Traduz comandos do ROS para a abstração do veículo marítimo """
        # Mapeia Twist para 'cmd_depth_heading_rpm_surge' 
        self.cmd_usv = [
            abs(msg.linear.z),    # Profundidade desejada (se for Hydrone) 
            msg.angular.z,        # Heading (rumo/direção) 
            1000.0,               # RPM fixo para o teste 
            msg.linear.x          # Velocidade de avanço (Surge) 
        ]

    def loop_simulacao(self):
        """Executa um passo físico na Unreal Engine 5 e publica os sensores no ROS """
        comandos_biguasim = {
            'uav0': self.cmd_uav,
            'auv0': self.cmd_usv
        }

        # Avança a física do simulador 
        state = self.env.step(comandos_biguasim) # state contém os dados dos sensores 

        # Extração de dados (Exemplo usando os dados de Dynamics/IMU/Depth) 
        # Nota: Ajuste as chaves de dicionário conforme os nomes exatos retornados pelo DynamicsSensor do BiguaSim 
        try:
            uav_pos = state['uav0'][0]["DynamicsSensor"] # Exemplo genérico de acesso ao vetor 
            usv_pos = state['auv0'][0]["DynamicsSensor"] [cite: 1]

            # Monta e publica a Odometria do Drone para a FSM/Controlador lerem
            msg_uav = Odometry()
            msg_uav.pose.pose.position.x = float(uav_pos[0]) # Assume x, y, z nas primeiras posições
            msg_uav.pose.pose.position.y = float(uav_pos[1])
            msg_uav.pose.pose.position.z = float(uav_pos[2])
            self.pub_uav_odom.publish(msg_uav)

            # Monta e publica a Odometria do Barco
            msg_usv = Odometry()
            msg_usv.pose.pose.position.x = float(usv_pos[0])
            msg_usv.pose.pose.position.y = float(usv_pos[1])
            msg_usv.pose.pose.position.z = float(usv_pos[2])
            self.pub_usv_odom.publish(msg_usv)

        except KeyError as e:
            # Captura caso o nome do sensor no dicionário do BiguaSim mude nas Docs 
            pass

    def fechar_conexao(self):
        self.env.close()

def main(args=None):
    rclpy.init(args=args)
    bridge = BiguaSimBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.fechar_conexao()
        bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
