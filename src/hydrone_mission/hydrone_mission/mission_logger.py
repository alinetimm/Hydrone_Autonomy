"""Logger de dados da Camada 2, mesmo padrao de persistencia do
data_logger.py da Camada 1: um CSV por fluxo de evento, timestamp do
relogio do no (mesma base -- ambos usam get_clock().now() do sistema) como
primeira coluna, para que os CSVs de missao e de manobra sejam alinhaveis.

Nao gera seu proprio diretorio de run: procura o run_YYYYMMDD_HHMMSS mais
recente criado pelo data_logger.py em output_dir (o launch sobe data_logger
antes de mission_logger com uma folga de tempo -- ver mission_sitl.launch.py)
para que os CSVs de ambas as camadas fiquem na mesma pasta.

fsm_mission.py e nav_action_server.py nao publicam eventos crus repetidos
(um por tick); eles publicam UM evento JSON (via std_msgs/String) por goal
concluido ou por transicao, ja com todos os campos do CSV, incluindo os
timestamps de envio/resultado tirados do proprio relogio de quem enviou o
goal. Este no so decodifica e grava as linhas."""
import csv
import glob
import json
import os
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool, String

_JSON_TOPICS = (
    ('/hydrone/mission/transitions', 'mission_transitions.csv',
     ('t_wall', 't_rel', 'from_state', 'to_state', 'guard', 'detail')),
    ('/hydrone/mission/maneuver_goals', 'maneuver_goals.csv',
     ('t_send', 'maneuver', 'target_alt', 'hover_s', 'timeout_s', 't_result',
      'success', 'terminal_state', 'elapsed_s', 'abort_reason')),
    ('/hydrone/mission/nav_goals', 'nav_goals.csv',
     ('t_send', 'target_x', 'target_y', 'target_z', 't_result', 'success',
      'final_x', 'final_y', 'final_z', 'err_norm', 'abort_reason')),
    ('/hydrone/mission/aborts', 'aborts.csv',
     ('t_wall', 't_rel', 'state', 'reason', 'detail')),
)


class MissionLogger(Node):
    def __init__(self) -> None:
        super().__init__('mission_logger')

        self.declare_parameter('output_dir', os.path.expanduser('~/hydrone_ws/data'))
        self.declare_parameter('run_dir_wait_s', 5.0)
        output_dir = os.path.expanduser(str(self.get_parameter('output_dir').value))
        wait_s = float(self.get_parameter('run_dir_wait_s').value)

        run_dir = self._find_run_dir(output_dir, wait_s)
        os.makedirs(run_dir, exist_ok=True)
        self._t0 = self._now()

        self._files = []
        self._writers = {}
        for topic, filename, header in _JSON_TOPICS:
            f = open(os.path.join(run_dir, filename), 'w', newline='')
            writer = csv.writer(f)
            writer.writerow(header)
            self._files.append(f)
            self._writers[topic] = (writer, header)
            self.create_subscription(
                String, topic, self._make_json_callback(topic), 50)

        target_header = ('t_wall', 't_rel', 'detected', 'confidence', 'source')
        self._target_file = open(os.path.join(run_dir, 'target_events.csv'), 'w', newline='')
        self._target_writer = csv.writer(self._target_file)
        self._target_writer.writerow(target_header)
        self._files.append(self._target_file)
        self.create_subscription(Bool, '/hydrone/target/detected', self._target_cb, 10)

        self.get_logger().info(f'MissionLogger gravando em {run_dir}')

    def _find_run_dir(self, output_dir: str, wait_s: float) -> str:
        """Reusa a pasta run_* mais recente criada pelo data_logger.py (mesma
        base de tempo). Espera ate wait_s por uma pasta nova o suficiente
        (criada nos ultimos 30s) antes de desistir e criar a sua propria,
        para o caso de subir sem o data_logger (ex.: teste isolado)."""
        deadline = time.time() + wait_s
        while time.time() < deadline:
            candidates = sorted(glob.glob(os.path.join(output_dir, 'run_*')))
            candidates = [c for c in candidates if os.path.isdir(c)]
            if candidates:
                newest = candidates[-1]
                if (time.time() - os.path.getmtime(newest)) < 30.0:
                    return newest
            time.sleep(0.2)
        self.get_logger().warn(
            'Nenhuma pasta run_* recente de data_logger encontrada -- '
            'criando pasta propria (CSVs de missao e manobra NAO ficarao alinhados).')
        return os.path.join(output_dir, time.strftime('run_%Y%m%d_%H%M%S') + '_mission_only')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _make_json_callback(self, topic: str):
        writer, header = self._writers[topic]

        def _callback(msg: String) -> None:
            data = json.loads(msg.data)
            if 't_wall' in header and 't_rel' in header:
                data['t_rel'] = data['t_wall'] - self._t0
            row = tuple(data.get(col, '') for col in header)
            writer.writerow(row)

        return _callback

    def _target_cb(self, msg: Bool) -> None:
        t_wall = self._now()
        detected = bool(msg.data)
        self._target_writer.writerow(
            (t_wall, t_wall - self._t0, int(detected), 1.0 if detected else 0.0, 'target_stub'))

    def destroy_node(self) -> bool:
        for f in self._files:
            f.flush()
            f.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
