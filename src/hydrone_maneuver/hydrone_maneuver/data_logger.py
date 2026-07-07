"""Logger de dados da Camada 1 para persistência em CSV (uso no artigo).
Assina o contrato normalizado e grava um CSV por tópico em
output_dir/run_YYYYMMDD_HHMMSS/, com o timestamp do relógio do nó (s) como
primeira coluna."""

import csv
import os
from datetime import datetime

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String, Float32MultiArray


def _odom_row(msg: Odometry):
    p = msg.pose.pose.position
    v = msg.twist.twist.linear
    return (p.x, p.y, p.z, v.x, v.y, v.z)


def _imu_row(msg: Imu):
    a = msg.linear_acceleration
    g = msg.angular_velocity
    return (a.x, a.y, a.z, g.x, g.y, g.z)


def _motor_row(msg: Float32MultiArray):
    data = list(msg.data)
    return tuple(data[i] if i < len(data) else 0.0 for i in range(4))


def _bool_row(msg: Bool):
    return (int(msg.data),)


def _string_row(msg: String):
    return (msg.data,)


# (tópico, tipo, arquivo, cabeçalho sem 't', extrator de colunas)
_TOPICS = (
    ('/hydrone/odom', Odometry, 'odom.csv',
     ('x', 'y', 'z', 'vx', 'vy', 'vz'), _odom_row),
    ('/hydrone/imu', Imu, 'imu.csv',
     ('ax', 'ay', 'az', 'gx', 'gy', 'gz'), _imu_row),
    ('/hydrone/motor_out', Float32MultiArray, 'motor_out.csv',
     ('m1', 'm2', 'm3', 'm4'), _motor_row),
    ('/hydrone/land_detected', Bool, 'land_det.csv',
     ('detected',), _bool_row),
    ('/hydrone/armed', Bool, 'armed.csv',
     ('armed',), _bool_row),
    ('/hydrone/mode', String, 'mode.csv',
     ('mode',), _string_row),
    ('/hydrone/fsm_state', String, 'fsm_transitions.csv',
     ('state',), _string_row),
)


class DataLogger(Node):
    def __init__(self) -> None:
        super().__init__('data_logger')

        self.declare_parameter('output_dir', os.path.expanduser('~/hydrone_ws/data'))
        output_dir = os.path.expanduser(str(self.get_parameter('output_dir').value))
        run_dir = os.path.join(output_dir, datetime.now().strftime('run_%Y%m%d_%H%M%S'))
        os.makedirs(run_dir, exist_ok=True)

        self._files = []
        for topic, msg_type, filename, header, extractor in _TOPICS:
            f = open(os.path.join(run_dir, filename), 'w', newline='')
            writer = csv.writer(f)
            writer.writerow(('t',) + header)
            self._files.append(f)
            self.create_subscription(
                msg_type, topic, self._make_callback(writer, extractor), 50)

        self.get_logger().info(f'DataLogger gravando em {run_dir}')

    def _make_callback(self, writer, extractor):
        def _callback(msg) -> None:
            t = self.get_clock().now().nanoseconds * 1e-9
            writer.writerow((t,) + extractor(msg))
        return _callback

    def destroy_node(self) -> bool:
        for f in self._files:
            f.flush()
            f.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DataLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
