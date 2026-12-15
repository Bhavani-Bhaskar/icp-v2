"""Offline MCAP extraction and sensor-only ICP replay commands."""

import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np

from .data import extract
from .estimator import IcpEstimator


def replay(cache_path, run_id, output_root='icp_results', limit=None, deskew=False):
    """Replay extracted sensor events without opening reference odometry."""
    cache = Path(cache_path).resolve()
    output = Path(output_root).resolve() / cache.name / run_id
    output.mkdir(parents=True, exist_ok=False)

    sensor_data = np.load(cache / 'sensors.npz')
    metadata = json.loads((cache / 'metadata.json').read_text())
    points = np.memmap(
        cache / 'points.bin', dtype='<f4', mode='r'
    ).reshape(-1, 4)
    estimator = IcpEstimator(deskew_enabled=deskew)
    imu_offset = metadata['clock_offsets_s']['imu']
    availability = []
    processed_scans = 0
    started = time.perf_counter()

    for arrival, kind, index in sensor_data['events']:
        index = int(index)
        if int(kind) == 0:
            sample = sensor_data['imu'][index]
            if index >= 20:
                estimator.add_imu(
                    sample[0] + imu_offset,
                    sample[2:5],
                    sample[5:8],
                )
            continue

        if limit is not None and processed_scans >= limit:
            break
        scan_info = sensor_data['scans'][index]
        first_point, point_count = int(scan_info[2]), int(scan_info[3])
        scan = np.asarray(
            points[first_point:first_point + point_count], dtype=float
        )
        record = estimator.process(scan_info[0], scan[:, :3], scan[:, 3])
        processed_scans += 1
        if record is not None:
            ready_time = max(scan_info[0], arrival) + record['processing_s']
            availability.append(ready_time)
        if processed_scans % 100 == 0:
            print(
                f'ICP: {processed_scans} scans, '
                f'{estimator.rejected} rejected',
                flush=True,
            )

    if not estimator.history:
        raise RuntimeError('No valid ICP states were produced')

    history = estimator.history
    poses = np.asarray([state['pose'] for state in history])
    np.savez(
        output / 'states.npz',
        stamps=np.asarray([state['stamp'] for state in history]),
        availability=np.maximum.accumulate(availability),
        poses=poses,
        velocities=np.asarray([state['velocity'] for state in history]),
        omegas=np.asarray([state['omega'] for state in history]),
        accepted=np.asarray([state['accepted'] for state in history]),
        fitness=np.asarray([state['fitness'] for state in history]),
        registration_rmse=np.asarray([state['rmse'] for state in history]),
        processing_s=np.asarray([state['processing_s'] for state in history]),
        measurement_stamps=np.asarray([
            state['measurement_stamp'] for state in history
        ]),
    )

    with (output / 'trajectory.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['stamp', 'x', 'y', 'z'])
        for state in history:
            writer.writerow([
                state['stamp'],
                state['pose'][0, 3],
                state['pose'][1, 3],
                state['pose'][2, 3],
            ])

    processing_ms = np.asarray([
        state['processing_s'] * 1000 for state in history
    ])
    runtime = {
        'wall_runtime_s': time.perf_counter() - started,
        'scans': processed_scans,
        'states': len(history),
        'rejected_scans': estimator.rejected,
        'keyframes': len(estimator.keyframes),
        'scan_time_ms': {
            'mean': float(processing_ms.mean()),
            'p95': float(np.percentile(processing_ms, 95)),
            'maximum': float(processing_ms.max()),
        },
        'sensor_only': True,
        'reference_opened': False,
    }
    (output / 'runtime.json').write_text(json.dumps(runtime, indent=2))
    (output / 'configuration.json').write_text(json.dumps({
        'method': 'icp',
        'estimator_version': 'locbench_v2',
        'deskew_enabled': deskew,
        'cache': str(cache),
        'imu_clock_offset_s': imu_offset,
        'output': str(output),
    }, indent=2))
    print(f'ICP replay complete: {output}', flush=True)
    return output


def main():
    """Provide extraction and replay subcommands."""
    parser = argparse.ArgumentParser(description='Standalone LocBench V2 ICP pipeline')
    commands = parser.add_subparsers(dest='command', required=True)

    extract_parser = commands.add_parser('extract')
    extract_parser.add_argument('bag')
    extract_parser.add_argument('output')

    replay_parser = commands.add_parser('run')
    replay_parser.add_argument('cache')
    replay_parser.add_argument('--run-id', required=True)
    replay_parser.add_argument('--output-root', default='icp_results')
    replay_parser.add_argument('--limit', type=int)
    replay_parser.add_argument('--deskew', action='store_true')

    args = parser.parse_args()
    if args.command == 'extract':
        extract(args.bag, args.output)
    else:
        replay(
            args.cache,
            args.run_id,
            args.output_root,
            args.limit,
            args.deskew,
        )


if __name__ == '__main__':
    main()
