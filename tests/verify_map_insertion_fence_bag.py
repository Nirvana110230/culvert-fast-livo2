"""验证真实回放的闸门事件、点云关键帧边界与内部地图冻结。"""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path


def rows(path):
    with path.open(newline='') as file:
        return list(csv.DictReader(file))


def pcd_point_count(path):
    with path.open('rb') as file:
        for line in file:
            if line.startswith(b'POINTS '):
                return int(line.split()[1])
            if line.startswith(b'DATA '):
                break
    raise ValueError(f'PCD missing point count: {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replay', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--expect-latch', type=float, nargs=2, required=True, metavar=('FIRST', 'LAST'))
    args = parser.parse_args()
    fence = rows(args.replay / 'Log/map_insertion_fence.csv')
    locked_rows = [row for row in fence if row['status'] in ('untrusted', 'diverged')]
    first = locked_rows[0]
    lock = float(first['first_trust_loss_s'])
    assert args.expect_latch[0] <= lock <= args.expect_latch[1], first
    assert first['reason'] == 'excessive_speed', first
    assert all(row['map_write_allowed'] == '0' for row in locked_rows)

    trace = rows(args.replay / 'estimator_trace.csv')
    blocked = [r for r in trace if r['stage'] in ('LIO_fenced_prediction', 'VIO_fenced_prediction')]
    counts = {(int(r['lidar_voxels']), int(r['visual_voxels'])) for r in blocked}
    assert len(blocked) > 100 and len(counts) == 1
    assert min(float(r['stamp_s']) for r in blocked) >= lock - 1e-8

    frames = rows(args.replay / 'keyframes/index.csv')
    completion = json.loads((args.replay / 'keyframes/complete.json').read_text())
    states = rows(args.replay / 'keyframes/states.csv')
    assert len(frames) == completion['frames'] and len(states) == completion['state_samples']
    cutoff_ns = round(lock * 1e9)
    assert not [r for r in frames if int(r['stamp_ns']) > cutoff_ns]
    if first['stage'] == 'VIO':
        assert not [r for r in frames if int(r['stamp_ns']) == cutoff_ns and int(r['color_points']) > 0]
    post = [r for r in states if int(r['stamp_ns']) > cutoff_ns]
    assert post and all(r['stage'].endswith('_fenced_prediction') for r in post)

    result = {'first_latch': first, 'last_fence_log_sim_s': float(fence[-1]['stamp_s']),
              'fenced_state_stages': dict(Counter(r['stage'] for r in post)),
              'trace_blocked_updates': len(blocked), 'constant_lidar_and_visual_voxel_counts': list(counts.pop()),
              'geometry_keyframes': len(frames), 'last_keyframe_sim_s': int(frames[-1]['stamp_ns']) / 1e9,
              'geometry_points': sum(int(r['points']) for r in frames),
              'raw_map_points': pcd_point_count(args.replay / 'Log/pcd/all_raw_points.pcd')}
    args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
