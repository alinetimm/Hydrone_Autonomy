import biguasim
import time

print("Inicializando o BiguaSim...")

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

env = biguasim.make(scenario_cfg=cfg)
env.reset()

print("Simulador aberto com sucesso! Pressione Ctrl+C no terminal para fechar.")

# Como só temos um drone no mapa, enviamos a lista de motores diretamente
comando = [450, 450, 450, 450]

try:
    while True:
        # Avança 1 frame no tempo aplicando a força nos rotores
        state = env.step(comando)
        
except KeyboardInterrupt:
    print("Fechando o simulador...")
    env.close()