#!/usr/bin/env python3
"""
Record one drive: ros2 bag (mcap, zstd, split) plus the camera relay, with a disk space guard.

Runs in the car container, started by the catmux layouts car_mrm / car_standard. Ctrl-C stops it.
Output: <root>/<date>/<stack>_<time>/{bag/, trip.json, record.log, status.txt}. Manage with scripts/bags.
"""

import argparse
import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
GB = 1e9
# large sensor topics: never ask the publisher (domain_bridge) for resends
BEST_EFFORT_TOPICS = (
    '/ouster/points',
    '/sensing/lidar/ouster_converted',
    '/sensing/lidar/concatenated/pointcloud',
    '/perception/obstacle_segmentation/pointcloud',
    '/perception/object_recognition/detection/pointcloud_map_filtered/pointcloud',
)
QOS_OVERRIDES = ''.join(
    f'{t}:\n  history: keep_last\n  depth: 10\n  reliability: best_effort\n  durability: volatile\n'
    for t in BEST_EFFORT_TOPICS)


def parse_topics(path):
    topics, regexes, cameras, sensor = [], [], [], []
    for number, line in enumerate(Path(path).read_text().splitlines(), 1):
        words = line.split('#')[0].split()
        if not words:
            continue
        if words[0] == 'camera' and len(words) == 5 and words[2] in ('stack', 'sensor'):
            cameras.append(words[1:])
        elif words[0] == 'sensor' and len(words) == 2 and words[1].startswith('/'):
            sensor.append(words[1])
        elif words[0] == 'regex' and len(words) == 2:
            regexes.append(words[1])
        elif len(words) == 1 and words[0].startswith('/'):
            topics.append(words[0])
        else:
            sys.exit(f'{path}:{number}: cannot read "{line}"')
    return topics, regexes, cameras, sensor


def free_gb(path):
    return shutil.disk_usage(path).free / GB


def size_gb(path):
    total = 0
    for f in Path(path).rglob('*'):
        try:
            total += f.stat().st_size if f.is_file() else 0
        except OSError:
            pass
    return total / GB


def say(text, out=None):
    line = f'[record {datetime.datetime.now():%H:%M:%S}] {text}'
    print(line, flush=True)
    if out:
        out.write_text(line + '\n')


def alarm(text, out=None):
    say(f'\033[1;41m NOT RECORDING \033[0m {text}', out)
    print('\a', end='', flush=True)
    if os.environ.get('TMUX'):
        subprocess.run(['tmux', 'display-message', '-d', '15000', f'NOT RECORDING: {text}'], check=False)


def stop_running(root):
    """Stop the recorder of this root cleanly (used by scripts/aw stop before the container goes)."""
    lock = root / '.recorder.lock'
    if not lock.exists():
        return 0
    with open(lock) as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return 0  # nothing holds it
        except BlockingIOError:
            pass
        pid = int(f.read().split()[0])
        print(f'stopping the trip recorder (pid {pid}) ...', flush=True)
        os.kill(pid, signal.SIGINT)
        for _ in range(180):
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                print('recording closed')
                return 0
            except BlockingIOError:
                time.sleep(0.5)
    print('the recorder did not stop within 90 s', file=sys.stderr)
    return 1


def end_process(proc, name, timeout):
    if proc is None or proc.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(wait)
            return
        except subprocess.TimeoutExpired:
            say(f'{name} does not stop, next signal')
        except ProcessLookupError:
            return


def summary(trip, topics):
    meta = trip / 'bag' / 'metadata.yaml'
    if not meta.exists():
        say(f'no metadata.yaml: repair with "ros2 bag reindex {trip / "bag"}"')
        return
    import yaml
    info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
    seconds = info['duration']['nanoseconds'] / 1e9
    empty = [t for t in topics if not counts.get(t)]
    say(f'saved {trip}: {seconds:.0f} s, {size_gb(trip):.2f} GB, {len(counts)} topics')
    if empty:
        say(f'listed topics without a single message ({len(empty)}): ' + ' '.join(empty))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stack', help='name of the stack, part of the folder name')
    p.add_argument('--topics', default=REPO / 'config' / 'recording' / 'car_topics.txt')
    p.add_argument('--root', type=Path, default=Path(os.environ.get('REC_ROOT', '/home/aw/autoware_bags')))
    p.add_argument('--allow-unmounted', action='store_true',
                   help='record even if --root is not a mounted host folder (tests)')
    p.add_argument('--min-free-start-gb', type=float, default=50.0)
    p.add_argument('--min-free-gb', type=float, default=20.0, help='stop below this')
    p.add_argument('--split-s', type=int, default=120)
    p.add_argument('--check-s', type=float, default=10.0)
    p.add_argument('--sensor-domain', type=int, default=0)
    p.add_argument('--sensor-cameras', choices=['compressed', 'all', 'off'], default='compressed')
    p.add_argument('--camera-rate', type=float, default=10.0)
    p.add_argument('--stop', action='store_true', help='stop the running recorder and exit')
    args = p.parse_args()
    root = args.root

    if args.stop:
        sys.exit(stop_running(root))
    if not args.stack or not re.fullmatch(r'[A-Za-z0-9_-]+', args.stack):
        p.error('--stack <name> is required (letters, digits, _ and -)')
    if not args.allow_unmounted and not os.path.ismount(root):
        alarm(f'{root} is not a folder of the host, a recording would be lost with the container. '
              'Start the container with scripts/aw (scripts/aw stop car, then again) or add '
              '-v <data disk>/bags:/home/aw/autoware_bags (docs/setup.md).')
        sys.exit(1)
    topics, regexes, cameras, sensor = parse_topics(args.topics)
    if args.sensor_cameras == 'off':
        sensor = []  # "off" means nothing at all in the sensor domain
    root.mkdir(parents=True, exist_ok=True)

    root_lock = open(root / '.recorder.lock', 'a+')
    try:
        fcntl.flock(root_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        alarm(f'another trip recorder already writes to {root}')
        sys.exit(1)
    root_lock.truncate(0)
    root_lock.write(f'{os.getpid()}\n')
    root_lock.flush()

    free = free_gb(root)
    if free < args.min_free_start_gb:
        alarm(f'only {free:.0f} GB free in {root}, need {args.min_free_start_gb:.0f} GB. '
              'Delete old recordings: scripts/bags list / keep / purge (on the host)')
        sys.exit(1)

    now = datetime.datetime.now()
    trip = root / f'{now:%Y-%m-%d}' / f'{args.stack}_{now:%H-%M-%S}'
    trip.mkdir(parents=True)
    # held as long as this recording runs: scripts/bags never deletes a locked recording
    trip_lock = open(trip / '.lock', 'w')
    fcntl.flock(trip_lock, fcntl.LOCK_EX)
    (trip / 'trip.json').write_text(json.dumps({
        'recorder': 'record_trip', 'stack': args.stack, 'start': now.isoformat(timespec='seconds'),
        'sensor_cameras': args.sensor_cameras, 'camera_rate_hz': args.camera_rate}, indent=1) + '\n')
    qos = trip / 'qos_overrides.yaml'
    qos.write_text(QOS_OVERRIDES)
    status = trip / 'status.txt'
    # the camera_info of cameras in the stack's domain is recorded via the relay as well
    relayed = [f'/recording/{c[0]}/{s}' for c in cameras
               if not (c[1] == 'sensor' and args.sensor_cameras == 'off')
               for s in ('image/compressed', 'camera_info')]
    relayed += [f'/recording{t}' for t in sensor]

    command = ['ros2', 'bag', 'record', '-o', str(trip / 'bag'), '-s', 'mcap',
               '--storage-preset-profile', 'zstd_fast', '--max-bag-duration', str(args.split_s),
               '--max-cache-size', str(500 * 1000 * 1000),
               '--qos-profile-overrides-path', str(qos), '--disable-keyboard-controls',
               '--node-name', 'trip_recorder', '--topics', *topics, *relayed]
    if regexes:
        command += ['--regex', '|'.join(f'(?:{r})' for r in regexes)]
    relay_command = [sys.executable, '-u', str(HERE / 'camera_relay.py'),
                     '--sensor-domain', str(args.sensor_domain),
                     '--sensor-cameras', args.sensor_cameras, '--rate', str(args.camera_rate)]
    for c in cameras:
        relay_command += ['--camera', *c]
    for t in sensor:
        relay_command += ['--sensor-topic', t]

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())

    log = open(trip / 'record.log', 'w')

    def low_priority():
        os.nice(5)  # the driving stack goes first

    def start(cmd):
        return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                preexec_fn=low_priority)

    say(f'recording to {trip} ({free:.0f} GB free, stops below {args.min_free_gb:.0f} GB). Ctrl-C stops.',
        status)
    bag = start(command)
    relay = start(relay_command) if cameras or sensor else None
    started = time.monotonic()
    last_t, last_size, log_pos = started, 0.0, 0
    reported_missing = relay_dead = False
    problem = None
    while not stop.wait(args.check_s):
        with open(trip / 'record.log', errors='replace') as f:
            f.seek(log_pos)
            for line in f:
                if line.startswith('[cameras]'):
                    print(line, end='', flush=True)
            log_pos = f.tell()
        if bag.poll() is not None:
            problem = f'ros2 bag record ended (code {bag.returncode}), see {trip / "record.log"}'
            break
        free = free_gb(root)
        if free < args.min_free_gb:
            problem = f'disk space: {free:.1f} GB free, limit {args.min_free_gb:.0f} GB'
            break
        if relay and relay.poll() is not None and not relay_dead:
            relay_dead = True
            alarm(f'camera relay ended: NO CAMERA IMAGES from now, see {trip / "record.log"}')
        t, size = time.monotonic(), size_gb(trip)
        rate = max(size - last_size, 0.0) / (t - last_t) * 60.0
        last_t, last_size = t, size
        left = f', about {(free - args.min_free_gb) / rate:.0f} min left' if rate > 0.01 else ''
        say(f'REC {(t - started) / 60:.1f} min, {size:.2f} GB, {rate:.2f} GB/min, {free:.0f} GB free{left}'
            + (', NO CAMERAS' if relay_dead else ''), status)
        if not reported_missing and t - started > 60:
            reported_missing = True
            subscribed = set(re.findall(r"Subscribed to topic '([^']+)'",
                                        (trip / 'record.log').read_text(errors='replace')))
            missing = [x for x in topics + relayed if x not in subscribed]
            if missing:
                say(f'after 60 s not published by anyone ({len(missing)}): ' + ' '.join(missing))

    end_process(relay, 'camera relay', 10)
    say('closing the bag ...')
    end_process(bag, 'ros2 bag record', 60)
    log.close()
    summary(trip, topics + relayed)
    if problem:
        alarm(problem, status)
        sys.exit(1)
    say('stopped', status)


if __name__ == '__main__':
    main()
