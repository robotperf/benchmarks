#!/usr/bin/env python3
"""Run the RobotPerf CPU perception benchmarks headless and summarise the latencies.

grey:  the authors' trace_<name>.launch.py (LTTng) + `ros2 bag play`, then their analyze_<name>.launch.py
black: the authors' trace_<name>_auto.launch.py (ros2_benchmark, MonitorNode) with TYPE=black
"""
import argparse
import json
import os
import pathlib
import re
import shutil
import signal
import statistics
import subprocess
import sys
import tempfile
import time

import check_paper

WS = pathlib.Path('/tmp/benchmark_ws')
SRC = WS / 'src/benchmarks/benchmarks/perception'
BENCH = {'a1': 'a1_perception_2nodes', 'a2': 'a2_rectify', 'a3': 'a3_stereo_image_proc', 'a5': 'a5_resize'}
BAG = {'a1': 'perception/image', 'a2': 'perception/image', 'a3': 'perception/image3', 'a5': 'perception/image'}
OUT = pathlib.Path(os.environ.get('OUTPUT_DIR') or tempfile.mkdtemp(prefix='robotperf_'))
ANSI = re.compile(r'\x1b\[[0-9;]*m')
MIN_IMAGES, MAX_LOST = 45, 10.0


def stop(proc):
    """Interrupt a launch process group and wait for it."""
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def wait_for(log, text, count, timeout=60):
    """Wait until `text` appears `count` times in a log file."""
    end = time.time() + timeout
    while time.time() < end:
        if log.read_text(errors='replace').count(text) >= count:
            return True
        time.sleep(0.5)
    return False


def grey(bench, rep):
    """One grey-box run. Return mean/max latency, images and lost messages, or None."""
    name = BENCH[bench]
    log = OUT / f'{bench}_grey_{rep}.log'
    traces = OUT / f'traces_{bench}_{rep}'
    env = dict(os.environ, ROS_TRACE_DIR=str(traces))
    launch_file = SRC / name / 'launch' / f'trace_{name}.launch.py'
    nodes = launch_file.read_text().count('            ComposableNode(')
    with open(log, 'w') as handle:
        proc = subprocess.Popen(['ros2', 'launch', name, launch_file.name], env=env, stdout=handle,
                                stderr=subprocess.STDOUT, start_new_session=True)
        ready = wait_for(log, 'Loaded node', nodes)
        time.sleep(3)
        if ready:
            subprocess.run(['ros2', 'bag', 'play', str(WS / 'src/rosbags' / BAG[bench])], stdout=handle,
                           stderr=subprocess.STDOUT, check=False, timeout=400)
        time.sleep(2)
        stop(proc)
    analysis = subprocess.run(
        [sys.executable, str(SRC / name / 'launch' / f'analyze_{name}.launch.py'), '--trace_path',
         str(traces / name), '--metrics', '[latency]'],
        capture_output=True, text=True, check=False)
    text = ANSI.sub('', analysis.stdout + analysis.stderr)
    (OUT / f'{bench}_grey_{rep}_analysis.log').write_text(text)
    shutil.rmtree(traces, ignore_errors=True)
    head = [line for line in text.splitlines() if 'Benchmark Mean' in line]
    row = [line for line in text.splitlines() if 'grey-boxed' in line]
    if not head or not row:
        return None
    cells = dict(zip([c.strip() for c in head[-1].split('|')], [c.strip(' *') for c in row[-1].split('|')]))

    def value(key):
        return float(re.search(r'[\d.]+', cells[key]).group())
    return {'mean': value('Benchmark Mean'), 'max': value('Benchmark Max'), 'images': int(value('Samples')),
            'lost': value('Lost Messages')}


def black(bench, rep):
    """One black-box run. Return mean/max latency, throughput and lost frames, or None."""
    name = BENCH[bench]
    result = pathlib.Path('/tmp/json')  # fixed path in the authors' launch files
    result.unlink(missing_ok=True)
    env = dict(os.environ, ROSBAG=BAG[bench], PACKAGE=name, TYPE='black', METRIC='latency',
               ROS_TRACE_DIR=str(OUT / 'traces_black'))
    with open(OUT / f'{bench}_black_{rep}.log', 'w') as handle:
        proc = subprocess.Popen(['launch_test', str(SRC / name / 'launch' / f'trace_{name}_auto.launch.py')],
                                env=env, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=600)
        except subprocess.TimeoutExpired:
            stop(proc)
    shutil.rmtree(OUT / 'traces_black', ignore_errors=True)
    if not result.exists():
        return None
    shutil.copy(result, OUT / f'{bench}_black_{rep}.json')
    data = json.loads(result.read_text())
    key = 'BasicPerformanceMetrics.'
    return {'mean': data[key + 'MEAN_LATENCY'], 'max': data[key + 'MAX_LATENCY'],
            'images': int(data[key + 'NUM_FRAMES_SENT']), 'fps': data[key + 'MEAN_FRAME_RATE'],
            'lost': 100 * data[key + 'NUM_MISSED_FRAMES'] / data[key + 'NUM_FRAMES_SENT']}


def reference(data, bench, kind):
    """Median of the mean latencies that the authors stored for the i7-8700K."""
    means = []
    for res in data[bench]:
        found = re.search(r'mean(?:_\w+)? ([\d.]+)', str(res.get('note')))
        if found and (res['hardware'], res['type'], res['metric']) == ('Intel i7-8700K', kind, 'latency'):
            means.append(float(found.group(1)))
    return statistics.median(means)


def main():
    """Run everything and print the result line."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--benchmarks', nargs='+', default=['a1', 'a2', 'a5'], choices=sorted(BENCH))
    parser.add_argument('--types', nargs='+', default=['grey', 'black'], choices=['grey', 'black'])
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    checks = {'C1 published numbers': check_paper.main() == 0}
    runs = {(b, k): [] for k in args.types for b in args.benchmarks}
    # Interleaved, so that a change of the host load affects all benchmarks alike
    for rep in range(1, args.repeats + 1):
        for (bench, kind), done in runs.items():
            load = os.getloadavg()[0]
            res = (grey if kind == 'grey' else black)(bench, rep)
            done.append(res)
            shown = 'no result' if res is None else ' '.join(f'{k}={v:.2f}' for k, v in res.items())
            print(f'[demo] {bench} {kind} run {rep}: {shown} (host load {load:.1f})', flush=True)
    (OUT / 'summary.json').write_text(json.dumps({f'{b}_{k}': v for (b, k), v in runs.items()}, indent=1))

    data = check_paper.load()
    median = {}
    print('\n| benchmark | type | median of mean latency (ms) | range | authors, i7-8700K (ms) |\n|---|---|---|---|---|')
    for (bench, kind), done in runs.items():
        means = [r['mean'] for r in done if r]
        if means:
            median[bench, kind] = statistics.median(means)
            print(f'| {bench} | {kind} | {median[bench, kind]:.2f} | {min(means):.2f}-{max(means):.2f} | '
                  f'{reference(data, bench, kind):.2f} |')
    print('Times are indicative only: they depend on this host and on its load.')

    if 'grey' in args.types:
        checks['C2 grey-box runs complete'] = all(
            r and r['images'] >= MIN_IMAGES and r['lost'] <= MAX_LOST
            for (_, kind), done in runs.items() if kind == 'grey' for r in done)
    if 'black' in args.types:
        checks['C4 black-box throughput 30 fps +-5 %'] = all(
            r and abs(r['fps'] / 30 - 1) <= 0.05
            for (_, kind), done in runs.items() if kind == 'black' for r in done)
    for kind in args.types:
        a1, a2, a3, a5 = (median.get((b, kind)) for b in ('a1', 'a2', 'a3', 'a5'))
        if a1 and a2 and a5:
            text = f'{kind}: a2/a1 = {a2 / a1:.2f}, a5/a1 = {a5 / a1:.2f}'
            passed = a2 < a5 < a1
            if kind == 'grey':
                passed = passed and 0.25 <= a2 / a1 <= 0.65 and 0.6 <= a5 / a1 <= 1.0
            checks[f'C3 order a2 < a5 < a1 ({text})'] = passed
        if a1 and a3:
            checks[f'extra: a3 > a1 ({kind}: a3/a1 = {a3 / a1:.2f})'] = a3 > a1
    for name, passed in checks.items():
        print(f'[demo] {"ok  " if passed else "FAIL"} {name}')
    good = all(checks.values())
    print(f'[demo] outputs in {OUT}\n[demo] RESULT: {"PASS" if good else "FAIL"}')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
