"""Adaptador de manobra (Camada 2). Servidor da Action ExecuteManeuver.

NAO importa nada de hydrone_maneuver. fsm_maneuver.py (Camada 1, congelada)
roda com auto_start=False e fica inerte: sua unica condicao de saida do
estado DISARMED e o parametro auto_start, lido uma unica vez no __init__,
sem nenhum topico externo capaz de dispara-la -- com auto_start=False ela
nunca publica em /hydrone/fsm_state. Por isso este adaptador NAO usa
fsm_state como criterio de sucesso (ele nunca mudaria); em vez disso
reimplementa, sobre os mesmos topicos /hydrone/cmd/* que a FSM congelada
usaria, os mesmos criterios fisicos que ela usa internamente (convergencia
de altitude/velocidade vertical via SustainedGuard de hydrone_core) para
decidir quando cada manobra terminou. Isso da controle por-goal real
(target_alt/hover_s/timeout_s escolhidos pelo chamador), que a FSM congelada
- um laco unico de parametros fixos definidos no launch - nao permite.

DISARM e o unico ponto onde a FSM congelada tem uma lacuna conhecida (LAND
transiciona para DISARMED ao publicar o comando, sem checar o ACK do
ArduPilot). Esse adaptador resolve isso por fora com escalada: espera
t_confirm, reenvia arm=False ate 3x com 1.0s de intervalo, e por fim publica
force_disarm; se nada disso funcionar ate timeout_s, retorna
abort_reason=DISARM_REFUSED.
"""

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String

from hydrone_core.fsm_base import Freshness, SustainedGuard
from hydrone_interfaces.action import ExecuteManeuver

_VALID_MANEUVERS = ('TAKEOFF', 'HOVER', 'LAND', 'DISARM')


class ManeuverActionServer(Node):
    def __init__(self) -> None:
        super().__init__('maneuver_action_server')

        self.declare_parameter('eps_alt', 0.15)
        self.declare_parameter('delta_vz', 0.10)
        self.declare_parameter('t_hover_confirm', 0.5)
        self.declare_parameter('t_land_confirm', 0.5)
        self.declare_parameter('t_confirm', 1.0)
        self.declare_parameter('disarm_retry_interval_s', 1.0)
        self.declare_parameter('disarm_max_retries', 3)
        self.declare_parameter('tele_timeout', 1.0)
        self.declare_parameter('loop_hz', 20.0)
        self.declare_parameter('feedback_hz', 5.0)

        self.eps_alt = float(self.get_parameter('eps_alt').value)
        self.delta_vz = float(self.get_parameter('delta_vz').value)
        self.t_hover_confirm = float(self.get_parameter('t_hover_confirm').value)
        self.t_land_confirm = float(self.get_parameter('t_land_confirm').value)
        self.t_confirm = float(self.get_parameter('t_confirm').value)
        self.disarm_retry_interval_s = float(self.get_parameter('disarm_retry_interval_s').value)
        self.disarm_max_retries = int(self.get_parameter('disarm_max_retries').value)
        self.loop_hz = float(self.get_parameter('loop_hz').value)
        self.feedback_hz = float(self.get_parameter('feedback_hz').value)

        self.fresh_odom = Freshness(float(self.get_parameter('tele_timeout').value))

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.vz = 0.0
        self.armed = False
        self.land_detected = False
        self.fsm_state = ''

        cbg = ReentrantCallbackGroup()

        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20,
                                  callback_group=cbg)
        self.create_subscription(Bool, '/hydrone/armed', self._armed_cb, 10,
                                  callback_group=cbg)
        self.create_subscription(Bool, '/hydrone/land_detected', self._land_cb, 10,
                                  callback_group=cbg)
        self.create_subscription(String, '/hydrone/fsm_state', self._fsm_state_cb, 10,
                                  callback_group=cbg)

        self.pub_setpoint = self.create_publisher(PoseStamped, '/hydrone/setpoint', 10)
        self.pub_mode = self.create_publisher(String, '/hydrone/cmd/mode', 10)
        self.pub_arm = self.create_publisher(Bool, '/hydrone/cmd/arm', 10)
        self.pub_takeoff = self.create_publisher(Float32, '/hydrone/cmd/takeoff', 10)
        self.pub_land = self.create_publisher(Bool, '/hydrone/cmd/land', 10)
        self.pub_force_disarm = self.create_publisher(Bool, '/hydrone/cmd/force_disarm', 10)

        self._server = ActionServer(
            self, ExecuteManeuver, 'execute_maneuver',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=cbg)

        self.get_logger().info('maneuver_action_server ativo (execute_maneuver).')

    # ---------------- subscriptions ----------------

    def _odom_cb(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z
        self.vz = msg.twist.twist.linear.z
        self.fresh_odom.touch(self._now())

    def _armed_cb(self, msg: Bool) -> None:
        self.armed = msg.data

    def _land_cb(self, msg: Bool) -> None:
        self.land_detected = msg.data

    def _fsm_state_cb(self, msg: String) -> None:
        # Somente informativo/diagnostico -- fsm_maneuver roda com
        # auto_start=False e nunca publica aqui; nao e usado como criterio
        # de sucesso (ver docstring do modulo).
        self.fsm_state = msg.data

    # ---------------- helpers ----------------

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _status_label(self) -> str:
        if self.land_detected:
            return 'LANDED'
        if not self.armed:
            return 'DISARMED'
        if self.z > self.eps_alt:
            return 'AIRBORNE'
        return 'ARMED'

    def _publish_mode(self, mode: str) -> None:
        self.pub_mode.publish(String(data=mode))

    def _publish_arm(self, value: bool) -> None:
        self.pub_arm.publish(Bool(data=value))

    def _publish_takeoff(self, target_alt: float) -> None:
        self.pub_takeoff.publish(Float32(data=float(target_alt)))

    def _publish_land(self) -> None:
        self.pub_land.publish(Bool(data=True))

    def _publish_force_disarm(self) -> None:
        self.pub_force_disarm.publish(Bool(data=True))

    def _hold_setpoint(self, target_alt: float) -> None:
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'map'
        sp.pose.position.x = self.x
        sp.pose.position.y = self.y
        sp.pose.position.z = target_alt
        self.pub_setpoint.publish(sp)

    def _feedback(self, elapsed_s: float) -> ExecuteManeuver.Feedback:
        fb = ExecuteManeuver.Feedback()
        fb.current_state = self._status_label()
        fb.altitude = self.z
        fb.elapsed_s = elapsed_s
        return fb

    def _result(self, success: bool, terminal_state: str, elapsed_s: float,
                abort_reason: str) -> ExecuteManeuver.Result:
        result = ExecuteManeuver.Result()
        result.success = success
        result.terminal_state = terminal_state
        result.elapsed_s = elapsed_s
        result.abort_reason = abort_reason
        return result

    # ---------------- action server callbacks ----------------

    def _goal_cb(self, goal_request: ExecuteManeuver.Goal) -> GoalResponse:
        maneuver = goal_request.maneuver.upper()
        if maneuver not in _VALID_MANEUVERS:
            self.get_logger().warn(f'Goal rejeitado: manobra desconhecida "{maneuver}"')
            return GoalResponse.REJECT
        if goal_request.timeout_s <= 0.0:
            self.get_logger().warn('Goal rejeitado: timeout_s e obrigatorio (> 0)')
            return GoalResponse.REJECT
        if maneuver == 'TAKEOFF' and goal_request.target_alt <= 0.0:
            self.get_logger().warn('Goal rejeitado: TAKEOFF exige target_alt > 0')
            return GoalResponse.REJECT
        if maneuver == 'HOVER' and goal_request.hover_s <= 0.0:
            self.get_logger().warn('Goal rejeitado: HOVER exige hover_s > 0')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        goal = goal_handle.request
        maneuver = goal.maneuver.upper()
        if maneuver == 'TAKEOFF':
            return self._do_takeoff(goal_handle, goal)
        if maneuver == 'HOVER':
            return self._do_hover(goal_handle, goal)
        if maneuver == 'LAND':
            return self._do_land(goal_handle, goal)
        return self._do_disarm(goal_handle, goal)

    # ---------------- loop generico ----------------

    def _run_loop(self, goal_handle, goal, timeout_reason, on_tick):
        """Roda a 'loop_hz' ate on_tick() devolver um Result (fim) ou None
        (continuar). Trata cancelamento, timeout_s e frescor de telemetria de
        forma uniforme para as 4 manobras."""
        rate = self.create_rate(self.loop_hz)
        t_start = self._now()
        deadline = t_start + float(goal.timeout_s)
        t_last_feedback = 0.0
        feedback_period = 1.0 / self.feedback_hz if self.feedback_hz > 0 else 0.2

        while rclpy.ok():
            now = self._now()
            elapsed = now - t_start

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return self._result(False, self._status_label(), elapsed, 'CANCELED')

            if self.fresh_odom.stale(now):
                goal_handle.abort()
                return self._result(False, self._status_label(), elapsed, 'TELEMETRY_STALE')

            if now >= deadline:
                goal_handle.abort()
                return self._result(False, self._status_label(), elapsed, timeout_reason)

            outcome = on_tick(now, elapsed)
            if outcome is not None:
                return outcome

            if (now - t_last_feedback) >= feedback_period:
                goal_handle.publish_feedback(self._feedback(elapsed))
                t_last_feedback = now

            rate.sleep()

        goal_handle.abort()
        return self._result(False, self._status_label(), self._now() - t_start, 'SHUTDOWN')

    # ---------------- manobras ----------------

    def _do_takeoff(self, goal_handle, goal):
        target_alt = float(goal.target_alt)
        guard = SustainedGuard(self.t_hover_confirm)
        sent_mode = sent_arm = sent_takeoff = False
        self.get_logger().info(f'TAKEOFF goal recebido: target_alt={target_alt}')

        def on_tick(now, elapsed):
            nonlocal sent_mode, sent_arm, sent_takeoff
            if not sent_mode:
                self._publish_mode('GUIDED')
                sent_mode = True
                self.get_logger().info('TAKEOFF: publicado cmd/mode=GUIDED')
                return None
            if not self.armed:
                if not sent_arm:
                    self._publish_arm(True)
                    sent_arm = True
                    self.get_logger().info('TAKEOFF: publicado cmd/arm=True')
                return None
            if not sent_takeoff:
                self._publish_takeoff(target_alt)
                sent_takeoff = True
                self.get_logger().info(
                    f'TAKEOFF: publicado cmd/takeoff={target_alt} (armed={self.armed})')
                return None

            # Nao publica setpoint aqui -- igual a fsm_maneuver.py congelada,
            # que so comeca a segurar setpoint (hold) depois de convergir em
            # HOVER. Um SET_POSITION_TARGET_LOCAL_NED concorrente logo apos
            # o NAV_TAKEOFF (ainda no chao) atrapalha a subida no ArduCopter.
            cond = (abs(self.z - target_alt) < self.eps_alt
                    and abs(self.vz) < self.delta_vz)
            if guard.update(cond, now):
                goal_handle.succeed()
                return self._result(True, self._status_label(), elapsed, '')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_TAKEOFF', on_tick)

    def _do_hover(self, goal_handle, goal):
        target_alt = float(goal.target_alt) if goal.target_alt > 0.0 else self.z
        hover_s = float(goal.hover_s)
        guard = SustainedGuard(hover_s)

        def on_tick(now, elapsed):
            self._hold_setpoint(target_alt)
            cond = (self.armed
                    and abs(self.z - target_alt) < self.eps_alt
                    and abs(self.vz) < self.delta_vz)
            if guard.update(cond, now):
                goal_handle.succeed()
                return self._result(True, self._status_label(), elapsed, '')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_HOVER', on_tick)

    def _do_land(self, goal_handle, goal):
        guard = SustainedGuard(self.t_land_confirm)
        sent_land = False

        def on_tick(now, elapsed):
            nonlocal sent_land
            if not sent_land:
                self._publish_land()
                sent_land = True
                return None
            if guard.update(self.land_detected, now):
                goal_handle.succeed()
                return self._result(True, self._status_label(), elapsed, '')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_LAND', on_tick)

    def _do_disarm(self, goal_handle, goal):
        guard = SustainedGuard(self.t_confirm)
        state = {'attempts': 1, 't_last_cmd': self._now(), 'force_sent': False}
        self._publish_arm(False)

        def on_tick(now, elapsed):
            if guard.update(not self.armed, now):
                goal_handle.succeed()
                return self._result(True, self._status_label(), elapsed, '')

            if self.armed:
                since_last = now - state['t_last_cmd']
                if (not state['force_sent']
                        and state['attempts'] <= self.disarm_max_retries
                        and since_last >= self.disarm_retry_interval_s):
                    self._publish_arm(False)
                    state['t_last_cmd'] = now
                    state['attempts'] += 1
                elif (not state['force_sent']
                        and state['attempts'] > self.disarm_max_retries):
                    self._publish_force_disarm()
                    state['force_sent'] = True
                    state['t_last_cmd'] = now
            return None

        return self._run_loop(goal_handle, goal, 'DISARM_REFUSED', on_tick)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ManeuverActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
