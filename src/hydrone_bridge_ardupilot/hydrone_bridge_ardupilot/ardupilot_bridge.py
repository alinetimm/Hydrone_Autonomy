"""Ponte ArduPilot <-> supervisão (Camada 1). Backend: pymavlink direto (sem MAVROS).
Expõe o contrato normalizado + /hydrone/imu e /hydrone/motor_out (p/ detector).
MAVROS Jazzy (2.14.0) crasha intermitentemente (std::future_error); esta ponte
fala MAVLink diretamente via UDP para eliminar essa dependência."""

import math
import threading

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped, Quaternion
from std_msgs.msg import Bool, String, Float32, Float32MultiArray

from pymavlink import mavutil

_MODE_MAP = {'STABILIZE': 0, 'GUIDED': 4, 'LOITER': 5, 'LAND': 9}

_MG_TO_MS2 = 9.80665 / 1000.0   # SCALED_IMU acc vem em mili-g
_MRAD_TO_RAD = 1.0 / 1000.0     # SCALED_IMU gyro vem em mrad/s

_STREAM_RATES_HZ = (
    (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50.0),
    (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50.0),
    (mavutil.mavlink.MAVLINK_MSG_ID_SCALED_IMU, 50.0),
    (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 20.0),
    # HEARTBEAT no default (~1Hz) é grosso demais para capturar ciclos rápidos
    # de arm/disarm; sem isso /hydrone/armed pode perder janelas de desarme.
    (mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 10.0),
)


def _quat_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class ArduPilotBridge(Node):
    def __init__(self) -> None:
        super().__init__('ardupilot_bridge')

        self.declare_parameter('fcu_url', 'udpin:0.0.0.0:14550')
        self.declare_parameter('pwm_min', 1000.0)
        self.declare_parameter('pwm_span', 1000.0)
        self.pwm_min = float(self.get_parameter('pwm_min').value)
        self.pwm_span = float(self.get_parameter('pwm_span').value)
        fcu_url = str(self.get_parameter('fcu_url').value)

        self.pub_odom = self.create_publisher(Odometry, '/hydrone/odom', 20)
        self.pub_imu = self.create_publisher(Imu, '/hydrone/imu', 50)
        self.pub_motor = self.create_publisher(Float32MultiArray, '/hydrone/motor_out', 20)
        self.pub_armed = self.create_publisher(Bool, '/hydrone/armed', 10)
        self.pub_mode = self.create_publisher(String, '/hydrone/mode', 10)

        self.create_subscription(PoseStamped, '/hydrone/setpoint', self._setpoint_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/arm', self._arm_cb, 10)
        self.create_subscription(String, '/hydrone/cmd/mode', self._mode_cb, 10)
        self.create_subscription(Float32, '/hydrone/cmd/takeoff', self._takeoff_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/land', self._land_cb, 10)
        self.create_subscription(Bool, '/hydrone/cmd/force_disarm', self._force_disarm_cb, 10)

        self._last_quat = Quaternion(w=1.0)

        self.get_logger().info(f'Conectando ao FCU via pymavlink em {fcu_url}...')
        self.conn = mavutil.mavlink_connection(fcu_url)
        self.conn.wait_heartbeat()
        self.get_logger().info(
            f'Heartbeat recebido: sysid={self.conn.target_system} '
            f'compid={self.conn.target_component}')
        self._request_data_streams()

        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

        self.get_logger().info('ArduPilotBridge (pymavlink) ativa.')

    # ---------------- setup ----------------

    def _request_message_interval(self, message_id: int, rate_hz: float) -> None:
        interval_us = int(1e6 / rate_hz)
        self.conn.mav.command_long_send(
            self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            message_id, interval_us, 0, 0, 0, 0, 0)

    def _request_data_streams(self) -> None:
        for _ in range(2):
            for message_id, rate_hz in _STREAM_RATES_HZ:
                self._request_message_interval(message_id, rate_hz)

    # ---------------- rx: thread dedicada ao loop pymavlink ----------------

    def _rx_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            msg = self.conn.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            handler = getattr(self, f'_on_{msg.get_type().lower()}', None)
            if handler is not None:
                handler(msg)

    def _on_heartbeat(self, msg) -> None:
        self.conn.target_system = msg.get_srcSystem()
        self.conn.target_component = msg.get_srcComponent()
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self.pub_armed.publish(Bool(data=armed))
        self.pub_mode.publish(String(data=mavutil.mode_string_v10(msg)))

    def _on_attitude(self, msg) -> None:
        self._last_quat = _quat_from_euler(msg.roll, msg.pitch, msg.yaw)

    def _on_local_position_ned(self, msg) -> None:
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(msg.x)
        odom.pose.pose.position.y = float(msg.y)
        odom.pose.pose.position.z = -float(msg.z)  # NED (down+) -> ROS (up+)
        odom.pose.pose.orientation = self._last_quat
        odom.twist.twist.linear.x = float(msg.vx)
        odom.twist.twist.linear.y = float(msg.vy)
        odom.twist.twist.linear.z = -float(msg.vz)
        self.pub_odom.publish(odom)

    def _on_scaled_imu(self, msg) -> None:
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = 'base_link'
        imu.orientation = self._last_quat
        imu.linear_acceleration.x = float(msg.xacc) * _MG_TO_MS2
        imu.linear_acceleration.y = float(msg.yacc) * _MG_TO_MS2
        imu.linear_acceleration.z = float(msg.zacc) * _MG_TO_MS2
        imu.angular_velocity.x = float(msg.xgyro) * _MRAD_TO_RAD
        imu.angular_velocity.y = float(msg.ygyro) * _MRAD_TO_RAD
        imu.angular_velocity.z = float(msg.zgyro) * _MRAD_TO_RAD
        self.pub_imu.publish(imu)

    def _on_servo_output_raw(self, msg) -> None:
        channels = []
        i = 1
        while hasattr(msg, f'servo{i}_raw'):
            channels.append(float(getattr(msg, f'servo{i}_raw')))
            i += 1
        out = Float32MultiArray()
        out.data = [min(1.0, max(0.0, (pwm - self.pwm_min) / self.pwm_span))
                    for pwm in channels]
        self.pub_motor.publish(out)

    # ---------------- tx: subscriptions ROS 2 -> comandos pymavlink ----------------

    def _arm_cb(self, msg: Bool) -> None:
        self.conn.mav.command_long_send(
            self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0 if msg.data else 0.0, 0, 0, 0, 0, 0, 0)

    def _mode_cb(self, msg: String) -> None:
        mode_num = _MODE_MAP.get(msg.data.upper())
        if mode_num is None:
            self.get_logger().warn(f'Modo desconhecido: {msg.data}')
            return
        self.conn.set_mode_apm(mode_num)

    def _takeoff_cb(self, msg: Float32) -> None:
        self.conn.mav.command_long_send(
            self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, float(msg.data))

    def _land_cb(self, msg: Bool) -> None:
        if not msg.data:
            return
        self.conn.mav.command_long_send(
            self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 0,
            0, 0, 0, 0, 0, 0, 0)

    def _setpoint_cb(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.conn.mav.set_position_target_local_ned_send(
            0, self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000111111111000,
            float(p.x), float(p.y), -float(p.z),  # ROS (up+) -> NED (down+)
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def destroy_node(self) -> bool:
        self._stop.set()
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        self.conn.close()
        return super().destroy_node()

def _force_disarm_cb(self, msg: Bool) -> None:
        if not msg.data:
            return
        self.get_logger().warn('RECEBIDO COMANDO DE FORCE DISARM!')
        self.conn.mav.command_long_send(
            self.conn.target_system, self.conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0.0,      # param1: 0 = desarmar
            21196.0,  # param2: force disarm magic number
            0, 0, 0, 0, 0)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArduPilotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
