"""Orquestra N sessoes independentes de SITL + ROS 2 para o conjunto de
validacao (Camada 1, detector nativo do ArduPilot HABILITADO -- sem
nenhum patch). Cada sessao:
  1. sobe um ArduCopter SITL do zero (estado limpo: desarmado, home reset)
  2. sobe mavproxy --daemon fazendo ponte para udp 14550/14551
  3. roda `ros2 launch hydrone_bringup maneuver_sitl.launch.py` por uma
     janela fixa de tempo (a FSM cicla sozinha via auto_start=True; o
     numero de ciclos completos por sessao varia com a fisica do SITL)
  4. derruba tudo e passa para a proxima sessao

Cada sessao gera sua propria pasta run_YYYYMMDD_HHMMSS/ (nome automatico
do data_logger.py) em ~/hydrone_ws/data/. Nao le nem escreve nada no
NATIVE_LAND_DETECTOR_DISABLED_TEST.md -- esse teste era outro cenario
(detector nativo desligado). Aqui o objetivo e o conjunto de validacao
normal citado no README (detector nativo padrao, sem patch).
"""
import glob
import os
import shutil
import signal
import subprocess
import sys
import time

ARDUPILOT_DIR = os.path.expanduser('~/ardupilot/ArduCopter')
# mavproxy.py historicamente vinha de uma venv dedicada (~/venv-ardupilot);
# nesta maquina foi instalado globalmente via pip (~/.local/bin), entao
# resolve pelo PATH e cai pro caminho da venv so se ela existir de fato.
MAVPROXY_BIN = shutil.which('mavproxy.py') or os.path.expanduser('~/venv-ardupilot/bin/mavproxy.py')
HYDRONE_WS = os.path.expanduser('~/hydrone_ws')
LOG_DIR = os.path.expanduser('~/hydrone_ws/scripts/validation_batch_logs')
N_RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 30
SESSION_DURATION_S = int(sys.argv[2]) if len(sys.argv) > 2 else 100
# 2 smoke tests: 10s de espera -> ~30s de loop PREFLIGHT->FAILSAFE->DISARMED
# (telemetria obsoleta, EKF/GPS ainda convergindo); 25s de espera -> ~15s
# de loop ainda. Subido para 30s (+3s antes do mavproxy = 33s) com folga,
# e a janela de sessao alongada para 100s para garantir 3+ ciclos reais
# completos mesmo com essa instabilidade inicial residual.
SITL_STARTUP_WAIT_S = 30
os.makedirs(LOG_DIR, exist_ok=True)


def _data_dirs():
    return set(glob.glob(os.path.join(HYDRONE_WS, 'data', 'run_*')))


def _start_sitl(run_idx):
    ac_log = open(os.path.join(LOG_DIR, f'arducopter_{run_idx:02d}.log'), 'w')
    ac = subprocess.Popen(
        ['/home/aline/ardupilot/build/sitl/bin/arducopter', '-S', '--model', '+',
         '--speedup', '1', '--slave', '0', '--defaults',
         '../Tools/autotest/default_params/copter.parm',
         '--sim-address=127.0.0.1', '-I0'],
        cwd=ARDUPILOT_DIR, stdin=subprocess.DEVNULL, stdout=ac_log, stderr=subprocess.STDOUT)
    time.sleep(3)
    mp_log = open(os.path.join(LOG_DIR, f'mavproxy_{run_idx:02d}.log'), 'w')
    mp = subprocess.Popen(
        [MAVPROXY_BIN, '--daemon',
         '--master', 'tcp:127.0.0.1:5760', '--sitl', '127.0.0.1:5501',
         '--out', 'udp:127.0.0.1:14550'],
        stdin=subprocess.DEVNULL, stdout=mp_log, stderr=subprocess.STDOUT,
        env={**os.environ, 'PATH': os.path.dirname(MAVPROXY_BIN) + os.pathsep + os.environ['PATH']})
    return ac, mp


def _stop(proc, name, timeout=5):
    if proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


def main():
    summary_path = os.path.join(LOG_DIR, 'batch_summary.log')
    with open(summary_path, 'a') as summary:
        summary.write(f'\n=== batch start {time.strftime("%Y-%m-%d %H:%M:%S")} '
                       f'N_RUNS={N_RUNS} SESSION_DURATION_S={SESSION_DURATION_S} ===\n')
        summary.flush()

        for i in range(1, N_RUNS + 1):
            before = _data_dirs()
            t0 = time.time()
            ac = mp = launch = None
            try:
                ac, mp = _start_sitl(i)
                time.sleep(SITL_STARTUP_WAIT_S)

                env = {**os.environ, 'ROS_DOMAIN_ID': str(100 + i)}
                launch_log = open(os.path.join(LOG_DIR, f'ros2launch_{i:02d}.log'), 'w')
                launch = subprocess.Popen(
                    ['bash', '-lc',
                     'source /opt/ros/humble/setup.bash && '
                     'source ~/hydrone_ws/install/setup.bash && '
                     'exec ros2 launch hydrone_bringup maneuver_sitl.launch.py'],
                    stdin=subprocess.DEVNULL, stdout=launch_log, stderr=subprocess.STDOUT,
                    env=env, preexec_fn=os.setsid)

                time.sleep(SESSION_DURATION_S)

                # SIGINT no grupo de processos (bash -lc + ros2 launch + nos filhos)
                try:
                    os.killpg(os.getpgid(launch.pid), signal.SIGINT)
                    launch.wait(timeout=8)
                except (subprocess.TimeoutExpired, ProcessLookupError):
                    try:
                        os.killpg(os.getpgid(launch.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                launch = None

            finally:
                if launch is not None:
                    try:
                        os.killpg(os.getpgid(launch.pid), signal.SIGKILL)
                    except (ProcessLookupError, Exception):
                        pass
                if mp is not None:
                    _stop(mp, 'mavproxy')
                if ac is not None:
                    _stop(ac, 'arducopter')
                time.sleep(2)

            after = _data_dirs()
            new_dirs = sorted(after - before)
            dt = time.time() - t0
            line = (f'run {i:02d}/{N_RUNS}  dt={dt:.1f}s  '
                    f'new_dir={new_dirs[0] if new_dirs else "NENHUM (falhou)"}\n')
            summary.write(line)
            summary.flush()
            print(line, end='')

        summary.write(f'=== batch end {time.strftime("%Y-%m-%d %H:%M:%S")} ===\n')

    print('done')


if __name__ == '__main__':
    main()
