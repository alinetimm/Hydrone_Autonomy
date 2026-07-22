import glob
import os
import shutil
import signal
import subprocess
import sys
import time

ARDUPILOT_DIR = os.path.expanduser('~/ardupilot/ArduCopter')
MAVPROXY_BIN = shutil.which('mavproxy.py') or os.path.expanduser('~/venv-ardupilot/bin/mavproxy.py')
HYDRONE_WS = os.path.expanduser('~/hydrone_ws')
LOG_DIR = os.path.expanduser('~/hydrone_ws/scripts/validation_batch_logs')
N_RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 30
SESSION_DURATION_S = int(sys.argv[2]) if len(sys.argv) > 2 else 100
SITL_STARTUP_WAIT_S = 30
os.makedirs(LOG_DIR, exist_ok=True)


def _data_dirs():
    return set(glob.glob(os.path.join(HYDRONE_WS, 'data', 'run_*')))


def _start_sitl(run_idx, log_dir=LOG_DIR):
    ac_log = open(os.path.join(log_dir, f'arducopter_{run_idx:02d}.log'), 'w')
    ac = subprocess.Popen(
        ['/home/aline/ardupilot/build/sitl/bin/arducopter', '-S', '--model', '+',
         '--speedup', '1', '--slave', '0', '--defaults',
         '../Tools/autotest/default_params/copter.parm',
         '--sim-address=127.0.0.1', '-I0'],
        cwd=ARDUPILOT_DIR, stdin=subprocess.DEVNULL, stdout=ac_log, stderr=subprocess.STDOUT)
    time.sleep(3)
    mp_log = open(os.path.join(log_dir, f'mavproxy_{run_idx:02d}.log'), 'w')
    mp = subprocess.Popen(
        [MAVPROXY_BIN, '--daemon',
         '--master', 'tcp:127.0.0.1:5760', '--sitl', '127.0.0.1:5501',
         '--out', 'udp:127.0.0.1:14550'],
        cwd=log_dir, stdin=subprocess.DEVNULL, stdout=mp_log, stderr=subprocess.STDOUT,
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


def _run_one_session(run_idx, session_duration_s, log_dir, launch_file='maneuver_sitl.launch.py'):
    """Sobe uma sessao SITL+ROS2, espera a janela de duracao, derruba tudo.
    Retorna (new_dirs, dt): pastas de dados novas criadas em ~/hydrone_ws/data/
    (normalmente 0 ou 1) e o tempo total gasto na sessao."""
    before = _data_dirs()
    t0 = time.time()
    ac = mp = launch = None
    try:
        ac, mp = _start_sitl(run_idx, log_dir)
        time.sleep(SITL_STARTUP_WAIT_S)

        env = {**os.environ, 'ROS_DOMAIN_ID': str(100 + run_idx)}
        launch_log = open(os.path.join(log_dir, f'ros2launch_{run_idx:02d}.log'), 'w')
        launch = subprocess.Popen(
            ['bash', '-lc',
             'source /opt/ros/jazzy/setup.bash && '
             'source ~/hydrone_ws/install/setup.bash && '
             f'exec ros2 launch hydrone_bringup {launch_file}'],
            stdin=subprocess.DEVNULL, stdout=launch_log, stderr=subprocess.STDOUT,
            env=env, preexec_fn=os.setsid)

        time.sleep(session_duration_s)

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
    return new_dirs, dt


def run_batch(n_runs, session_duration_s, log_dir, launch_file='maneuver_sitl.launch.py'):
    """Roda n_runs sessoes independentes, grava um summary log em log_dir e
    retorna [(run_idx, new_dirs), ...] para quem chamou decidir o que fazer
    com os dados (ex.: analise, gate de regressao). launch_file permite
    reusar a mesma orquestracao de SITL/mavproxy/limpeza para outros launches
    (ex.: run_mission_batch.py usa mission_sitl.launch.py)."""
    os.makedirs(log_dir, exist_ok=True)
    summary_path = os.path.join(log_dir, 'batch_summary.log')
    results = []
    with open(summary_path, 'a') as summary:
        summary.write(f'\n=== batch start {time.strftime("%Y-%m-%d %H:%M:%S")} '
                       f'N_RUNS={n_runs} SESSION_DURATION_S={session_duration_s} '
                       f'LAUNCH_FILE={launch_file} ===\n')
        summary.flush()

        for i in range(1, n_runs + 1):
            new_dirs, dt = _run_one_session(i, session_duration_s, log_dir, launch_file)
            line = (f'run {i:02d}/{n_runs}  dt={dt:.1f}s  '
                    f'new_dir={new_dirs[0] if new_dirs else "NENHUM (falhou)"}\n')
            summary.write(line)
            summary.flush()
            print(line, end='')
            results.append((i, new_dirs))

        summary.write(f'=== batch end {time.strftime("%Y-%m-%d %H:%M:%S")} ===\n')

    return results


def main():
    run_batch(N_RUNS, SESSION_DURATION_S, LOG_DIR)
    print('done')


if __name__ == '__main__':
    main()
