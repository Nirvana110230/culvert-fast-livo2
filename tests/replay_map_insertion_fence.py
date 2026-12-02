"""用独立的估计状态日志复算地图写入许可，不重建过滤后的估计轨迹。"""

import argparse
from collections import Counter
import csv
import io
import json
import math
from pathlib import Path
import subprocess


TIME_STAGE = {'LIO': ('LIO', 1), 'LIO_no_plane_match': ('LIO', 0),
              'VIO': ('VIO', 0), 'VIO_no_update': ('VIO', 0)}


def load_input(frontend):
    data = []
    with (frontend / 'keyframes/states.csv').open(newline='') as file:
        for row in csv.DictReader(file):
            if row['stage'] not in TIME_STAGE:
                continue
            stage, matches = TIME_STAGE[row['stage']]
            stamp = int(row['stamp_ns']) / 1e9
            values = [float(value) for key, value in row.items() if key not in ('stage', 'stamp_ns')]
            speed = math.hypot(*(float(row[field]) for field in ('vx', 'vy', 'vz')))
            finite = math.isfinite(speed) and all(math.isfinite(value) for value in values)
            data.append(f'{stamp:.9f} {stage} {int(finite)} {speed if finite else 0.} {matches}\n')
    return data


def replay(binary, frontend, speed, timeout):
    data = load_input(frontend)
    process = subprocess.run([str(binary), str(speed), str(timeout)], input=''.join(data), text=True,
                             capture_output=True, check=True)
    rows = list(csv.DictReader(io.StringIO(process.stdout)))
    if len(rows) != len(data):
        raise ValueError(f'unequal replay decision count for {frontend}')
    held = [row for row in rows if row['status'] in ('untrusted', 'diverged')]
    if any(row['write_allowed'] != '0' for row in held):
        raise ValueError('latched state permitted a write')
    allowed_lidar = {round(float(row['stamp_s']) * 1e9) for row in rows
                     if row['stage'] == 'LIO' and row['write_allowed'] == '1'}
    with (frontend / 'keyframes/index.csv').open(newline='') as file:
        frames = list(csv.DictReader(file))
    denied = [row for row in frames if int(row['stamp_ns']) not in allowed_lidar]
    counts = Counter(row['status'] for row in rows)
    return {'state_count': len(rows), 'status_counts': dict(counts), 'first_latched_row': held[0] if held else None,
            'historical_keyframes': len(frames), 'historical_keyframes_denied_by_decisions': len(denied),
            'historical_geometry_points_denied_by_decisions': sum(int(row['points']) for row in denied)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('inputs', nargs='+', metavar='NAME=FRONTEND_DIR')
    parser.add_argument('--speed', type=float, required=True)
    parser.add_argument('--match-timeout', type=float, required=True)
    args = parser.parse_args()
    samples = dict(item.split('=', 1) for item in args.inputs)
    results = {name: replay(args.binary.resolve(), Path(frontend), args.speed, args.match_timeout)
               for name, frontend in samples.items()}
    args.out.write_text(json.dumps({'speed_m_s': args.speed, 'match_timeout_s': args.match_timeout,
                                    'min_plane_matches': 1, 'source': 'recorded LIO/VIO after states only',
                                    'runs': results}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
