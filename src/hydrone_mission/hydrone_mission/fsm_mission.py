"""FSM de missao (Camada 2, Marco A -- fase aerea). Substitui
fsm_mission_planner.py (removido: import rpy quebrado, sem main(),
deteccao de alvo com retorno fixo True).

IDLE -> PREFLIGHT -> TAKEOFF -> COMMUTE -> SEARCH -> APPROACH_ROI
     -> ON_STATION -> DESCEND_TO_WATER -> TOUCHDOWN -> DISARM -> IDLE
                          |
                     ABORT <- de qualquer estado

Regras seguidas por construcao:
  - navegacao sempre em GUIDED via NavigateToWaypoint (nunca AUTO/missao
    pre-carregada no ArduPilot -- quem decide e este supervisor);
  - TAKEOFF/DESCEND_TO_WATER/TOUCHDOWN/DISARM sao delegados via Action
    ExecuteManeuver (hydrone_maneuver_adapter). Esta FSM nao reimplementa
    manobra;
  - COMMUTE/APPROACH_ROI sao delegados via Action NavigateToWaypoint;
  - toda guarda usa SustainedGuard de hydrone_core;
  - todo estado tem timeout parametrizado que leva a ABORT;
  - deteccao de alvo so entra via /hydrone/target/detected e
    /hydrone/target/pose -- nunca chamada direta a YOLO ou a target_stub.
"""
import json
from enum import Enum, auto

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

from hydrone_core.fsm_base import Freshness, SustainedGuard
from hydrone_interfaces.action import ExecuteManeuver, NavigateToWaypoint


class EstadoMissao(Enum):
    IDLE = auto()
    PREFLIGHT = auto()
    TAKEOFF = auto()
    COMMUTE = auto()
    SEARCH = auto()
    APPROACH_ROI = auto()
    ON_STATION = auto()
    DESCEND_TO_WATER = auto()
    TOUCHDOWN = auto()
    DISARM = auto()
    ABORT = auto()


class _ActionCall:
    """Rastreia o ciclo de vida de um goal de Action de forma assincrona
    (send_goal_async -> goal_handle -> get_result_async), sem bloquear o
    tick() da FSM. A mesma instancia e reusada para goals sucessivos no
    mesmo cliente (ex.: HOVER cancelado em SEARCH, depois um novo HOVER em
    ON_STATION); o contador _gen garante que um callback tardio de um goal
    ja cancelado/substituido nao sobrescreva o estado do goal atual."""

    def __init__(self, client) -> None:
        self._client = client
        self._gen = 0
        self.goal_handle = None
        self.result = None
        self.rejected = False
        self.done = False
        self.active = False

    def send(self, goal_msg) -> None:
        self._gen += 1
        gen = self._gen
        self.goal_handle = None
        self.result = None
        self.rejected = False
        self.done = False
        self.active = True
        future = self._client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self._on_goal_response(f, gen))

    def _on_goal_response(self, future, gen: int) -> None:
        if gen != self._gen:
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.rejected = True
            self.done = True
            return
        self.goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: self._on_result(f, gen))

    def _on_result(self, future, gen: int) -> None:
        if gen != self._gen:
            return
        self.result = future.result().result
        self.done = True

    def cancel(self) -> None:
        if self.goal_handle is not None and not self.done:
            self.goal_handle.cancel_goal_async()
        self.active = False


class FSMMission(Node):
    def __init__(self) -> None:
        super().__init__('fsm_mission')

        self.declare_parameter('auto_start', True)
        self.declare_parameter('tele_timeout', 1.0)

        self.declare_parameter('preflight_ready_s', 1.0)
        self.declare_parameter('preflight_timeout_s', 15.0)

        self.declare_parameter('takeoff_alt_m', 2.0)
        self.declare_parameter('takeoff_timeout_s', 30.0)

        self.declare_parameter('commute_x', 10.0)
        self.declare_parameter('commute_y', 0.0)
        self.declare_parameter('commute_z', 2.0)
        self.declare_parameter('commute_timeout_s', 60.0)

        self.declare_parameter('search_timeout_s', 60.0)
        self.declare_parameter('target_confirm_s', 1.0)

        self.declare_parameter('approach_z', 2.0)
        self.declare_parameter('approach_timeout_s', 60.0)

        self.declare_parameter('on_station_hold_s', 2.0)
        self.declare_parameter('on_station_timeout_s', 30.0)

        self.declare_parameter('descend_timeout_s', 60.0)

        self.declare_parameter('touchdown_settle_s', 0.2)
        self.declare_parameter('touchdown_timeout_s', 10.0)

        self.declare_parameter('disarm_timeout_s', 15.0)

        self.declare_parameter('abort_land_timeout_s', 60.0)
        self.declare_parameter('abort_disarm_timeout_s', 15.0)

        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.fresh_odom = Freshness(float(self.get_parameter('tele_timeout').value))

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.target_detected = False
        self.target_pose = (0.0, 0.0, 0.0)

        cbg = ReentrantCallbackGroup()
        self.create_subscription(Odometry, '/hydrone/odom', self._odom_cb, 20,
                                  callback_group=cbg)
        self.create_subscription(Bool, '/hydrone/target/detected', self._target_detected_cb, 10,
                                  callback_group=cbg)
        self.create_subscription(PoseStamped, '/hydrone/target/pose', self._target_pose_cb, 10,
                                  callback_group=cbg)

        self.pub_mission_state = self.create_publisher(String, '/hydrone/mission_state', 10)
        self.pub_transitions = self.create_publisher(String, '/hydrone/mission/transitions', 10)
        self.pub_maneuver_goals = self.create_publisher(
            String, '/hydrone/mission/maneuver_goals', 10)
        self.pub_nav_goals = self.create_publisher(String, '/hydrone/mission/nav_goals', 10)
        self.pub_aborts = self.create_publisher(String, '/hydrone/mission/aborts', 10)

        self._maneuver_client = ActionClient(
            self, ExecuteManeuver, 'execute_maneuver', callback_group=cbg)
        self._nav_client = ActionClient(
            self, NavigateToWaypoint, 'hydrone/path_to_nearest_point', callback_group=cbg)

        self._maneuver_call = _ActionCall(self._maneuver_client)
        self._nav_call = _ActionCall(self._nav_client)

        self.estado = EstadoMissao.IDLE
        self._entered = False
        self._t_state_ini = self._now()
        self._preflight_guard = SustainedGuard(float(self.get_parameter('preflight_ready_s').value))
        self._target_guard = SustainedGuard(float(self.get_parameter('target_confirm_s').value))
        self._touchdown_guard = SustainedGuard(float(self.get_parameter('touchdown_settle_s').value))
        self._abort_reason = ''
        self._abort_phase = ''

        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('FSM de missao iniciada em IDLE.')

    # ---------------- subscriptions ----------------

    def _odom_cb(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z
        self.fresh_odom.touch(self._now())

    def _target_detected_cb(self, msg: Bool) -> None:
        self.target_detected = msg.data

    def _target_pose_cb(self, msg: PoseStamped) -> None:
        self.target_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    # ---------------- helpers ----------------

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _param(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _transicao(self, novo: EstadoMissao, guard: str = '', detail: str = '') -> None:
        anterior = self.estado
        self.get_logger().info(f'{anterior.name} -> {novo.name} ({detail})')
        self.estado = novo
        self._entered = False
        self._t_state_ini = self._now()
        self.pub_mission_state.publish(String(data=novo.name))
        self.pub_transitions.publish(String(data=json.dumps({
            't_wall': self._now(), 'from_state': anterior.name,
            'to_state': novo.name, 'guard': guard, 'detail': detail,
        })))

    def _go_abort(self, reason: str, detail: str = '') -> None:
        self._maneuver_call.cancel()
        self._nav_call.cancel()
        self._abort_reason = reason
        self._abort_phase = ''
        self.pub_aborts.publish(String(data=json.dumps({
            't_wall': self._now(), 'state': self.estado.name,
            'reason': reason, 'detail': detail,
        })))
        self._transicao(EstadoMissao.ABORT, guard=reason, detail=detail)

    def _elapsed_in_state(self, now: float) -> float:
        return now - self._t_state_ini

    def _state_timeout(self, now: float, timeout_s: float, reason: str) -> bool:
        if self._elapsed_in_state(now) >= timeout_s:
            self._go_abort(reason)
            return True
        return False

    def _send_maneuver(self, maneuver: str, target_alt: float = 0.0,
                        hover_s: float = 0.0, timeout_s: float = 10.0) -> None:
        goal = ExecuteManeuver.Goal()
        goal.maneuver = maneuver
        goal.target_alt = target_alt
        goal.hover_s = hover_s
        goal.timeout_s = timeout_s
        self._maneuver_t_send = self._now()
        self._maneuver_goal_meta = {
            'maneuver': maneuver, 'target_alt': target_alt,
            'hover_s': hover_s, 'timeout_s': timeout_s,
        }
        self._maneuver_call.send(goal)

    def _publish_maneuver_result(self) -> None:
        result = self._maneuver_call.result
        meta = self._maneuver_goal_meta
        self.pub_maneuver_goals.publish(String(data=json.dumps({
            't_send': self._maneuver_t_send, **meta,
            't_result': self._now(),
            'success': bool(result.success),
            'terminal_state': result.terminal_state,
            'elapsed_s': result.elapsed_s,
            'abort_reason': result.abort_reason,
        })))

    def _send_nav(self, target_x: float, target_y: float, target_z: float,
                  timeout_s: float) -> None:
        goal = NavigateToWaypoint.Goal()
        goal.target_x = target_x
        goal.target_y = target_y
        goal.target_z = target_z
        goal.timeout_s = timeout_s
        self._nav_t_send = self._now()
        self._nav_goal_meta = {'target_x': target_x, 'target_y': target_y, 'target_z': target_z}
        self._nav_call.send(goal)

    def _publish_nav_result(self) -> None:
        result = self._nav_call.result
        meta = self._nav_goal_meta
        err_norm = ((result.final_x - meta['target_x']) ** 2
                    + (result.final_y - meta['target_y']) ** 2
                    + (result.final_z - meta['target_z']) ** 2) ** 0.5
        self.pub_nav_goals.publish(String(data=json.dumps({
            't_send': self._nav_t_send, **meta,
            't_result': self._now(),
            'success': bool(result.path_is_done),
            'final_x': result.final_x, 'final_y': result.final_y, 'final_z': result.final_z,
            'err_norm': err_norm,
            'abort_reason': result.abort_reason,
        })))

    # ---------------- tick ----------------

    def tick(self) -> None:
        now = self._now()

        # PREFLIGHT existe justamente para esperar a telemetria comecar a
        # fluir (a ponte pode levar um instante para conectar); so exigimos
        # frescor ja estabelecido a partir dos estados seguintes.
        if self.estado not in (EstadoMissao.IDLE, EstadoMissao.PREFLIGHT, EstadoMissao.ABORT):
            if self.fresh_odom.stale(now):
                self._go_abort('TELEMETRY_STALE')
                return

        handler = getattr(self, f'_tick_{self.estado.name.lower()}')
        handler(now)

    def _tick_idle(self, now: float) -> None:
        if self.auto_start:
            self._transicao(EstadoMissao.PREFLIGHT)

    def _tick_preflight(self, now: float) -> None:
        if self._state_timeout(now, self._param('preflight_timeout_s'), 'TIMEOUT_PREFLIGHT'):
            return
        cond = not self.fresh_odom.stale(now)
        if self._preflight_guard.update(cond, now):
            self._transicao(EstadoMissao.TAKEOFF)

    def _tick_takeoff(self, now: float) -> None:
        timeout_s = self._param('takeoff_timeout_s')
        if not self._entered:
            self._entered = True
            self._send_maneuver('TAKEOFF', target_alt=self._param('takeoff_alt_m'),
                                timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_TAKEOFF'):
            return
        if self._maneuver_call.done:
            if self._maneuver_call.rejected:
                self._go_abort('TAKEOFF_GOAL_REJECTED')
                return
            self._publish_maneuver_result()
            if self._maneuver_call.result.success:
                self._transicao(EstadoMissao.COMMUTE)
            else:
                self._go_abort(f'TAKEOFF_FAILED:{self._maneuver_call.result.abort_reason}')

    def _tick_commute(self, now: float) -> None:
        timeout_s = self._param('commute_timeout_s')
        if not self._entered:
            self._entered = True
            self._send_nav(self._param('commute_x'), self._param('commute_y'),
                            self._param('commute_z'), timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_COMMUTE'):
            return
        if self._nav_call.done:
            if self._nav_call.rejected:
                self._go_abort('COMMUTE_GOAL_REJECTED')
                return
            self._publish_nav_result()
            if self._nav_call.result.path_is_done:
                self._transicao(EstadoMissao.SEARCH)
            else:
                self._go_abort(f'COMMUTE_FAILED:{self._nav_call.result.abort_reason}')

    def _tick_search(self, now: float) -> None:
        timeout_s = self._param('search_timeout_s')
        if not self._entered:
            self._entered = True
            self._target_guard.reset()
            self._send_maneuver('HOVER', target_alt=0.0, hover_s=timeout_s,
                                 timeout_s=timeout_s + 5.0)
        if self._state_timeout(now, timeout_s + 5.0, 'TIMEOUT_SEARCH'):
            return

        if self._target_guard.update(self.target_detected, now):
            self._maneuver_call.cancel()
            self._transicao(EstadoMissao.APPROACH_ROI, guard='target_confirm_s')
            return

        if self._maneuver_call.done:
            if not self._maneuver_call.rejected:
                self._publish_maneuver_result()
            self._go_abort('SEARCH_TIMEOUT')

    def _tick_approach_roi(self, now: float) -> None:
        timeout_s = self._param('approach_timeout_s')
        if not self._entered:
            self._entered = True
            tx, ty, _ = self.target_pose
            self._send_nav(tx, ty, self._param('approach_z'), timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_APPROACH_ROI'):
            return
        if self._nav_call.done:
            if self._nav_call.rejected:
                self._go_abort('APPROACH_ROI_GOAL_REJECTED')
                return
            self._publish_nav_result()
            if self._nav_call.result.path_is_done:
                self._transicao(EstadoMissao.ON_STATION)
            else:
                self._go_abort(f'APPROACH_ROI_FAILED:{self._nav_call.result.abort_reason}')

    def _tick_on_station(self, now: float) -> None:
        hold_s = self._param('on_station_hold_s')
        timeout_s = self._param('on_station_timeout_s')
        if not self._entered:
            self._entered = True
            self._send_maneuver('HOVER', target_alt=0.0, hover_s=hold_s,
                                 timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_ON_STATION'):
            return
        if self._maneuver_call.done:
            if self._maneuver_call.rejected:
                self._go_abort('ON_STATION_GOAL_REJECTED')
                return
            self._publish_maneuver_result()
            if self._maneuver_call.result.success:
                self._transicao(EstadoMissao.DESCEND_TO_WATER)
            else:
                self._go_abort(f'ON_STATION_FAILED:{self._maneuver_call.result.abort_reason}')

    def _tick_descend_to_water(self, now: float) -> None:
        timeout_s = self._param('descend_timeout_s')
        if not self._entered:
            self._entered = True
            self._send_maneuver('LAND', timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_DESCEND_TO_WATER'):
            return
        if self._maneuver_call.done:
            if self._maneuver_call.rejected:
                self._go_abort('DESCEND_GOAL_REJECTED')
                return
            self._publish_maneuver_result()
            if self._maneuver_call.result.success:
                self._transicao(EstadoMissao.TOUCHDOWN)
            else:
                self._go_abort(f'DESCEND_FAILED:{self._maneuver_call.result.abort_reason}')

    def _tick_touchdown(self, now: float) -> None:
        timeout_s = self._param('touchdown_timeout_s')
        if not self._entered:
            self._entered = True
            self._touchdown_guard.reset()
        if self._state_timeout(now, timeout_s, 'TIMEOUT_TOUCHDOWN'):
            return
        # LAND ja confirmou land_detected sustentado; aqui so uma folga
        # curta de estabilizacao antes de comandar o desarme.
        if self._touchdown_guard.update(True, now):
            self._transicao(EstadoMissao.DISARM)

    def _tick_disarm(self, now: float) -> None:
        timeout_s = self._param('disarm_timeout_s')
        if not self._entered:
            self._entered = True
            self._send_maneuver('DISARM', timeout_s=timeout_s)
        if self._state_timeout(now, timeout_s + 1.0, 'TIMEOUT_DISARM'):
            return
        if self._maneuver_call.done:
            if self._maneuver_call.rejected:
                self._go_abort('DISARM_GOAL_REJECTED')
                return
            self._publish_maneuver_result()
            if self._maneuver_call.result.success:
                self._transicao(EstadoMissao.IDLE)
            else:
                self._go_abort(f'DISARM_FAILED:{self._maneuver_call.result.abort_reason}')

    def _tick_abort(self, now: float) -> None:
        """Sequencia de seguranca: LAND (idempotente se ja pousado) depois
        DISARM via adaptador, terminando em IDLE independente do resultado
        (o pior caso -- desarme recusado no ABORT -- ja fica registrado em
        aborts.csv/maneuver_goals.csv para investigacao)."""
        if self._abort_phase == '':
            self._abort_phase = 'LAND'
            self._entered = False

        if self._abort_phase == 'LAND':
            if not self._entered:
                self._entered = True
                self._send_maneuver('LAND', timeout_s=self._param('abort_land_timeout_s'))
            if self._maneuver_call.done:
                if not self._maneuver_call.rejected:
                    self._publish_maneuver_result()
                self._abort_phase = 'DISARM'
                self._entered = False
            return

        if self._abort_phase == 'DISARM':
            if not self._entered:
                self._entered = True
                self._send_maneuver('DISARM', timeout_s=self._param('abort_disarm_timeout_s'))
            if self._maneuver_call.done:
                if not self._maneuver_call.rejected:
                    self._publish_maneuver_result()
                    if not self._maneuver_call.result.success:
                        self.get_logger().error(
                            f'ABORT: desarme falhou apos {self._abort_reason} -- '
                            f'{self._maneuver_call.result.abort_reason}')
                self._transicao(EstadoMissao.IDLE, guard='abort_complete',
                                 detail=self._abort_reason)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FSMMission()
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
