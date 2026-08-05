"""Adaptador de manobra (Camada 2). Servidor da Action ExecuteManeuver.

NAO importa nada de hydrone_maneuver e NAO reimplementa o sequenciamento de
manobra (guardas de convergencia de takeoff, temporizacao de hover,
confirmacao de pouso) -- isso ja existe em fsm_maneuver.py (congelada) e
duas implementacoes do mesmo automato divergiriam. Este adaptador e um
orquestrador fino sobre dois pontos de entrada adicionados a FSM congelada
na Tarefa A (default-preserving, ver FROZEN.md):

  - /hydrone/cmd/start_cycle (Bool): com auto_start=False (usado no launch
    de missao), dispara DISARMED -> PREFLIGHT. A FSM congelada faz sozinha
    todo o resto ate HOVER (modo GUIDED, arme, NAV_TAKEOFF, convergencia).
  - hover_s < 0 (usado no launch de missao): a FSM para de sair de HOVER
    por temporizador e passa a esperar /hydrone/cmd/land == True.

Os criterios de sucesso de TAKEOFF/HOVER/LAND sao lidos diretamente de
/hydrone/fsm_state -- publicado pela propria FSM congelada -- nunca
recalculados aqui. O que o adaptador ainda decide por conta propria:

  - timeout_s por goal, cancelamento (goal_handle.is_cancel_requested) e
    guarda de frescor de telemetria (hydrone_core.Freshness) -- nenhum
    disso existe na FSM congelada, que so aborta para FAILSAFE por conta
    propria quando ja esta voando.
  - a escalada de desarme: a FSM congelada, ao ver land_detected em LAND,
    publica arm=False e ja transiciona para DISARMED sem checar o ACK do
    ArduPilot. O adaptador espera t_confirm, reenvia arm=False ate 3x com
    1.0s de intervalo, e por fim publica force_disarm; se nada disso
    confirmar ate timeout_s, retorna abort_reason=DISARM_REFUSED. Isso
    continua sendo responsabilidade do adaptador porque a FSM congelada
    simplesmente nao verifica esse desfecho.
"""

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

from hydrone_core.fsm_base import Freshness, SustainedGuard
from hydrone_interfaces.action import ExecuteManeuver

_VALID_MANEUVERS = ('TAKEOFF', 'HOVER', 'LAND', 'DISARM')


class ManeuverActionServer(Node):
    def __init__(self) -> None:
        super().__init__('maneuver_action_server')

        self.declare_parameter('t_confirm', 1.0)
        self.declare_parameter('disarm_retry_interval_s', 1.0)
        self.declare_parameter('disarm_max_retries', 3)
        self.declare_parameter('tele_timeout', 1.0)
        self.declare_parameter('loop_hz', 20.0)
        self.declare_parameter('feedback_hz', 5.0)

        self.t_confirm = float(self.get_parameter('t_confirm').value)
        self.disarm_retry_interval_s = float(self.get_parameter('disarm_retry_interval_s').value)
        self.disarm_max_retries = int(self.get_parameter('disarm_max_retries').value)
        self.loop_hz = float(self.get_parameter('loop_hz').value)
        self.feedback_hz = float(self.get_parameter('feedback_hz').value)

        self.fresh_odom = Freshness(float(self.get_parameter('tele_timeout').value))

        self.z = 0.0
        self.armed = False
        self.fsm_state = ''

        cbg = ReentrantCallbackGroup()

        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20,
                                  callback_group=cbg)
        self.create_subscription(Bool, '/hydrone/armed', self._armed_cb, 10,
                                  callback_group=cbg)
        self.create_subscription(String, '/hydrone/fsm_state', self._fsm_state_cb, 10,
                                  callback_group=cbg)

        self.pub_start_cycle = self.create_publisher(Bool, '/hydrone/cmd/start_cycle', 10)
        self.pub_land = self.create_publisher(Bool, '/hydrone/cmd/land', 10)
        self.pub_arm = self.create_publisher(Bool, '/hydrone/cmd/arm', 10)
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
        self.z = msg.pose.pose.position.z
        self.fresh_odom.touch(self._now())

    def _armed_cb(self, msg: Bool) -> None:
        self.armed = msg.data

    def _fsm_state_cb(self, msg: String) -> None:
        self.fsm_state = msg.data

    # ---------------- helpers ----------------

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_start_cycle(self) -> None:
        self.pub_start_cycle.publish(Bool(data=True))

    def _publish_land(self) -> None:
        self.pub_land.publish(Bool(data=True))

    def _publish_arm(self, value: bool) -> None:
        self.pub_arm.publish(Bool(data=value))

    def _publish_force_disarm(self) -> None:
        self.pub_force_disarm.publish(Bool(data=True))

    def _feedback(self, elapsed_s: float) -> ExecuteManeuver.Feedback:
        fb = ExecuteManeuver.Feedback()
        fb.current_state = self.fsm_state
        fb.altitude = self.z
        fb.elapsed_s = elapsed_s
        return fb

    def _result(self, success: bool, elapsed_s: float, abort_reason: str) -> ExecuteManeuver.Result:
        result = ExecuteManeuver.Result()
        result.success = success
        result.terminal_state = self.fsm_state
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
        forma uniforme para as 4 manobras -- responsabilidade do adaptador,
        nao existe na FSM congelada."""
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
                return self._result(False, elapsed, 'CANCELED')

            if self.fresh_odom.stale(now):
                goal_handle.abort()
                return self._result(False, elapsed, 'TELEMETRY_STALE')

            if now >= deadline:
                goal_handle.abort()
                return self._result(False, elapsed, timeout_reason)

            outcome = on_tick(now, elapsed)
            if outcome is not None:
                return outcome

            if (now - t_last_feedback) >= feedback_period:
                goal_handle.publish_feedback(self._feedback(elapsed))
                t_last_feedback = now

            rate.sleep()

        goal_handle.abort()
        return self._result(False, self._now() - t_start, 'SHUTDOWN')

    # ---------------- manobras ----------------
    # TAKEOFF e HOVER nao publicam mode/arm/takeoff/setpoint: isso e' tudo
    # feito pela FSM congelada por conta propria uma vez disparada. O
    # adaptador so dispara e le fsm_state.

    def _do_takeoff(self, goal_handle, goal):
        sent_start = False
        self.get_logger().info(
            f'TAKEOFF goal recebido (target_alt={goal.target_alt} e '
            'fixo no launch da FSM congelada, nao comandado por goal)')

        def on_tick(now, elapsed):
            nonlocal sent_start
            if self.fsm_state == 'HOVER':
                goal_handle.succeed()
                return self._result(True, elapsed, '')
            if not sent_start:
                self._publish_start_cycle()
                sent_start = True
                self.get_logger().info('TAKEOFF: publicado cmd/start_cycle=True')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_TAKEOFF', on_tick)

    def _do_hover(self, goal_handle, goal):
        hover_s = float(goal.hover_s)
        guard = SustainedGuard(hover_s)

        def on_tick(now, elapsed):
            if guard.update(self.fsm_state == 'HOVER', now):
                goal_handle.succeed()
                return self._result(True, elapsed, '')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_HOVER', on_tick)

    def _do_land(self, goal_handle, goal):
        sent_land = False
        seen_land_state = False

        def on_tick(now, elapsed):
            nonlocal sent_land, seen_land_state
            if not sent_land:
                self._publish_land()
                sent_land = True
                return None
            if self.fsm_state == 'LAND':
                seen_land_state = True
            if seen_land_state and self.fsm_state == 'DISARMED':
                goal_handle.succeed()
                return self._result(True, elapsed, '')
            return None

        return self._run_loop(goal_handle, goal, 'TIMEOUT_LAND', on_tick)

    def _do_disarm(self, goal_handle, goal):
        """A FSM congelada ja publicou arm=False de forma otimista ao sair
        de LAND (sem checar ACK). Essa escalada e' responsabilidade do
        adaptador, nao da FSM congelada, e permanece igual."""
        guard = SustainedGuard(self.t_confirm)
        state = {'attempts': 1, 't_last_cmd': self._now(), 'force_sent': False}
        self._publish_arm(False)

        def on_tick(now, elapsed):
            if guard.update(not self.armed, now):
                goal_handle.succeed()
                return self._result(True, elapsed, '')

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
