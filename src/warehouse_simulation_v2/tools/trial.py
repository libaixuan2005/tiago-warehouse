#!/usr/bin/env python3
"""Run one bounded, headless ROS launch, then evaluate the closed run."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


TOOLS = Path(__file__).resolve().parent


def terminate(signum, frame):
    # Convert external termination into a normal unwind through stop().
    raise SystemExit(128 + signum)


def stop(proc):
    # Only this launch process and its own new session are under our control.
    if proc.poll() is not None:
        return
    for sig, timeout in [(signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 5)]:
        try:
            # Non-interactive ros2 launch forwards SIGINT to every node itself.
            if sig == signal.SIGINT:
                proc.send_signal(sig)
            else:
                os.killpg(proc.pid, sig)
            proc.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['audit', 'deliver', 'crossing','patrol'])
    parser.add_argument('--traffic', choices=['geometric', 'timed'], default='timed')
    parser.add_argument('--tracking', choices=['rule', 'mpc', 'ppo'], default='rule')
    parser.add_argument('--leader-delay', type=float, default=0.)
    parser.add_argument('--seed', default='random')
    parser.add_argument('--count', default='random')
    parser.add_argument('--zones', default='A,B,C')
    parser.add_argument('--online', action='store_true')
    parser.add_argument('--roadblock', choices=['off', 'brief', 'audit', 'carry'], default='off')
    parser.add_argument('--timeout', type=int, default=2100, help='墙钟秒')
    parser.add_argument('--out', type=Path, default=Path.home()/'warehouse_ws/evidence/v2')
    parser.add_argument('--robots', default='3')
    parser.add_argument('--offer-seconds',default='0.0')
    parser.add_argument('--width', default='0')
    parser.add_argument('--sources', default='')
    parser.add_argument('--withdraw', default='')
    parser.add_argument('--fault-start', default='-1.0')
    parser.add_argument('--fault-duration', default='6.0')
    parser.add_argument('--return-home', default='false')
    parser.add_argument('--patrol-action', default='continue')
    parser.add_argument('--instruction', default='')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=args.mode+'_', dir=args.out.resolve()))
    log = folder/'output.log'
    env = dict(os.environ, ROS_LOG_DIR=str(folder), PYTHONNOUSERSITE='1')
    env.setdefault('ROS_DOMAIN_ID', '85')
    env.setdefault('GAZEBO_MASTER_URI', 'http://127.0.0.1:11685')
    cmd = ['ros2', 'launch', 'warehouse_simulation_v2', 'warehouse.launch.py',
           'gui:=false', 'mission:='+args.mode, 'box_seed:='+args.seed,
           'box_count:='+args.count, 'zones:='+args.zones, 'roadblock:='+args.roadblock,
           'traffic:='+args.traffic, 'leader_delay:='+str(args.leader_delay),
           'online:='+str(args.online).lower(), 'tracking:='+args.tracking]
    for key in ["offer_seconds","robots","width","sources","withdraw","fault_start","fault_duration","return_home","patrol_action","instruction"]:
        value = getattr(args, key)
        if value:
            cmd.append(key+':='+value)
    print('本轮日志', log, flush=True)
    signal.signal(signal.SIGTERM, terminate)
    with log.open('w') as stream:
        proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=stream,
                                stderr=subprocess.STDOUT, env=env,
                                start_new_session=True)
        deadline = time.monotonic()+args.timeout
        try:
            while time.monotonic() < deadline:
                summary = next(folder.glob('*/mission/summary.json'), None)
                if summary or proc.poll() is not None:
                    break
                time.sleep(1)
            else:
                print('超过本轮限时，请检查日志', file=sys.stderr)
                return 124
        finally:
            stop(proc)
    if not summary:
        print('启动或任务异常退出，请检查日志', file=sys.stderr)
        return 1
    root = summary.parents[1]
    if args.mode == 'crossing':
        return subprocess.run([sys.executable, str(TOOLS/'crossing.py'), str(root)]).returncode
    if not (root/'mission/audit.json').exists():
        print(summary.read_text())
        return 1
    result = subprocess.run([sys.executable, str(TOOLS/'evaluate.py'), str(root)])
    subprocess.run([sys.executable, str(TOOLS/'replay.py'), str(root)], check=True)
    return result.returncode


if __name__ == '__main__':
    raise SystemExit(main())
