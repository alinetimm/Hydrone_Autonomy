"""Stub de deteccao de alvo (bóia) para tornar fsm_mission.py testavel sem
percepcao real. Publica exatamente no contrato que a YOLO real vai assumir
depois: /hydrone/target/detected (Bool) e /hydrone/target/pose (PoseStamped).
Nao chama nenhum modelo de visao -- a FSM de missao so conhece esses dois
topicos, nunca este stub nem uma YOLO diretamente."""
import random

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool


class TargetStub(Node):
    def __init__(self) -> None:
        super().__init__('target_stub')

        self.declare_parameter('detect_after_s', 10.0)
        self.declare_parameter('latency_s', 0.5)
        self.declare_parameter('detect_prob', 0.95)
        self.declare_parameter('false_positive_rate', 0.0)
        self.declare_parameter('target_x', 10.0)
        self.declare_parameter('target_y', 5.0)
        self.declare_parameter('target_z', 0.0)
        self.declare_parameter('publish_hz', 10.0)

        self.detect_after_s = float(self.get_parameter('detect_after_s').value)
        self.latency_s = float(self.get_parameter('latency_s').value)
        self.detect_prob = float(self.get_parameter('detect_prob').value)
        self.false_positive_rate = float(self.get_parameter('false_positive_rate').value)
        self.target_x = float(self.get_parameter('target_x').value)
        self.target_y = float(self.get_parameter('target_y').value)
        self.target_z = float(self.get_parameter('target_z').value)
        publish_hz = float(self.get_parameter('publish_hz').value)

        self.pub_detected = self.create_publisher(Bool, '/hydrone/target/detected', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/hydrone/target/pose', 10)

        self._t0 = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(1.0 / publish_hz, self._tick)
        self.get_logger().info(
            f'target_stub ativo | detect_after_s={self.detect_after_s} '
            f'latency_s={self.latency_s} detect_prob={self.detect_prob} '
            f'false_positive_rate={self.false_positive_rate}')

    def _tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        t = now - self._t0
        visible = t >= (self.detect_after_s + self.latency_s)

        if visible:
            detected = random.random() < self.detect_prob
        else:
            detected = random.random() < self.false_positive_rate

        self.pub_detected.publish(Bool(data=detected))
        if detected:
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = self.target_x
            pose.pose.position.y = self.target_y
            pose.pose.position.z = self.target_z
            self.pub_pose.publish(pose)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TargetStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
