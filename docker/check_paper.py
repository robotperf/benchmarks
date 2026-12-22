#!/usr/bin/env python3
"""Compare the numbers printed in the RobotPerf paper with the results stored in benchmark.yaml files.

This recomputes published figures from published data; it measures nothing on this machine.
"""
import os
import pathlib
import sys

import yaml

ROOT = pathlib.Path(os.environ.get('ROBOTPERF_BENCHMARKS', '/tmp/benchmark_ws/src/benchmarks/benchmarks'))
# Fig. 2 of the paper: (Kria KR260 ms, KR260 + ROBOTCORE Perception ms, speed-up)
FIG2 = {'a1': (222, 67, 3.3), 'a2': (93, 21, 4.4), 'a5': (173, 15, 11.5)}
CPU, ORIN = 'Intel i7-12700H', 'NVIDIA AGX Orin Dev. Kit'


def load():
    """Return {benchmark id: [result, ...]} for every benchmark.yaml."""
    out = {}
    for path in sorted(ROOT.glob('*/*/benchmark.yaml')):
        data = yaml.safe_load(path.read_text())
        out[data['id']] = [r['result'] for r in data.get('results') or []]
    return out


def latencies(results, hardware):
    """Grey-box latencies (ms) of one platform, exact hardware name."""
    return [float(r['value']) for r in results
            if str(r['hardware']).strip() == hardware and r['metric'] == 'latency' and r['type'] == 'grey']


def main():
    """Print both comparisons and return 0 when every value agrees."""
    data = load()
    good = True
    print('Fig. 2 (Kria KR260 latency, ms): paper vs lowest grey-box value in benchmark.yaml')
    for bench, (plain, accel, ratio) in FIG2.items():
        ours_plain = min(latencies(data[bench], 'Kria KR260'))
        ours_accel = min(latencies(data[bench], 'Kria KR260 (ROBOTCORE® Perception)'))
        ours_ratio = ours_plain / ours_accel
        same = (round(ours_plain) == plain and round(ours_accel) == accel
                and abs(ours_ratio / ratio - 1) <= 0.02)
        good &= same
        print(f'  {bench}: paper {plain} -> {accel} ({ratio}x) | yaml {ours_plain:.2f} -> {ours_accel:.2f} '
              f'({ours_ratio:.2f}x) {"ok" if same else "DIFFERENT"}')
    print('Section IV-B: i7-12700H faster than AGX Orin on c1, c3, c4, c5 and 6.5x slower on c2')
    for bench in ('c1', 'c2', 'c3', 'c4', 'c5'):
        cpu, orin = min(latencies(data[bench], CPU)), min(latencies(data[bench], ORIN))
        same = round(cpu / orin, 1) == 6.5 if bench == 'c2' else cpu < orin
        good &= same
        print(f'  {bench}: i7-12700H {cpu:.3f} ms, AGX Orin {orin:.3f} ms, ratio {cpu / orin:.2f} '
              f'{"ok" if same else "DIFFERENT"}')
    print(f'[check_paper] RESULT: {"PASS" if good else "FAIL"}')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
