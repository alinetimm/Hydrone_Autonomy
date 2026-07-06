import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import biguasim

class BiguaSimBridge(Node):
    def __init__(self):
        super().__init__('biguasim_bridge')
        self.get_logger().info("Iniciando a Ponte BiguaSim-ROS2...")

        # 1. Configuração que acabamos de testar e sabemos que funciona perfeitamente
        cfg = {
            "package_name": "SkyDive",               
            "world": "Pier-Harbor",                            
            "main_agent": "uav0",                               
            "agents": [                                          
                {                                               
                    "agent_name": "uav0",                       
                    "agent_type": "DjiMatrice",
                    "sensors": [
                        {
                            "sensor_type": "DynamicsSensor",
                            "socket": "IMUSocket",
                            "configuration": {
                                "UseCOM": True,
                                "UseRPY": False  
                            }
                        }           
                    ],
                    "dynamics": {
                        "batch_size": 1
                    },  
                    "control_abstraction": "cmd_motor_speeds",
                    "location": [0, 0, 40],
                    "rotation": [0, 0, -90]
                }
            ]
        }

        # Inicializa o Mundo
        self.env = biguasim.make(scenario_cfg=cfg)
        self.env.reset()
        self.get_logger().info("Simulador carregado com sucesso!")

        # 2. O Tradutor: Ouve as mensagens do ROS 2 no tópico '/cmd_motores'
        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/cmd_motores',
            self.motor_callback,
            10
        )

        # Começa com força neutra (drone caindo devagar ou planando)
        self.comando_atual = [400.0, 400.0, 400.0, 400.0] 

        # 3. O Relógio: Roda a física do simulador 100 vezes por segundo (0.01s)
        self.timer = self.create_timer(0.01, self.sim_loop)

    def motor_callback(self, msg):
        # Quando o Controlador do ROS 2 envia novos valores, a ponte atualiza a variável
        self.comando_atual = list(msg.data)

    def sim_loop(self):
        # Envia a força atual para as hélices e avança 1 frame no BiguaSim
        try:
            state = self.env.step(self.comando_atual)
        except Exception as e:
            self.get_logger().error(f"Erro na simulação: {e}")

def main(args=None):
    rclpy.init(args=args)
    ponte = BiguaSimBridge()
    
    try:
        rclpy.spin(ponte) # Mantém a ponte rodando para sempre
    except KeyboardInterrupt:
        pass
    finally:
        ponte.env.close()
        ponte.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
