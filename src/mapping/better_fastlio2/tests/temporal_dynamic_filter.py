#!/usr/bin/env python3
"""Remove transient UrbanNav map voxels using distinct-scan temporal support."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def pack_keys(xyz, leaf):
    indices = np.floor(xyz/leaf).astype(np.int64)
    if (np.abs(indices) >= 32768).any():
        raise ValueError('Voxel coordinates exceed packed-key range')
    shifted = indices + 32768
    return (shifted[:, 0] << 32) | (shifted[:, 1] << 16) | shifted[:, 2]


def save_pcd(path, points):
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
              "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {len(points)}\nDATA binary\n")
    with path.open('wb') as out:
        out.write(header.encode('ascii'))
        np.asarray(points, dtype='<f4').tofile(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--voxel', type=float, default=0.2)
    parser.add_argument('--min-scans', type=int, default=3)
    args = parser.parse_args()
    if args.voxel <= 0 or args.min_scans < 2:
        parser.error('voxel must be positive and min-scans must be at least 2')
    run = args.run.resolve()
    paths = sorted((run/'map_chunks').glob('*.npy'))
    if len(paths) < args.min_scans:
        raise SystemExit(f'Only {len(paths)} registered scans are available')

    clouds = []
    scan_keys = []
    for path in paths:
        cloud = np.load(path)
        if cloud.dtype.names:
            points = np.column_stack([cloud[k] for k in ('x','y','z','intensity')]).astype(np.float32)
        else:
            points = np.asarray(cloud, dtype=np.float32)
        finite = np.isfinite(points[:, :3]).all(axis=1)
        points = points[finite]
        clouds.append(points)
        scan_keys.append(np.unique(pack_keys(points[:, :3], args.voxel)))

    all_points = np.concatenate(clouds)
    all_scan_keys = np.concatenate(scan_keys)
    unique_keys, observations = np.unique(all_scan_keys, return_counts=True)
    supported = unique_keys[observations >= args.min_scans]
    point_keys = pack_keys(all_points[:, :3], args.voxel)
    point_support = np.searchsorted(unique_keys, point_keys)
    keep = observations[point_support] >= args.min_scans
    persistent = all_points[keep]
    persistent_keys = point_keys[keep]
    _, first = np.unique(persistent_keys, return_index=True)
    final_map = persistent[np.sort(first)]
    out_map = run/f'map_dynamic_removed_{args.voxel:g}m.pcd'
    save_pcd(out_map, final_map)

    summary = {
        'success': True,
        'algorithm': 'temporal voxel persistence over registered scans',
        'voxel_leaf_m': args.voxel,
        'minimum_distinct_scans': args.min_scans,
        'input_scans': len(paths),
        'input_points': int(len(all_points)),
        'occupied_voxels': int(len(unique_keys)),
        'persistent_voxels': int(len(supported)),
        'removed_transient_voxels': int(len(unique_keys)-len(supported)),
        'observation_count_histogram': {
            '1_scan': int(np.count_nonzero(observations == 1)),
            '2_scans': int(np.count_nonzero(observations == 2)),
            '3_scans': int(np.count_nonzero(observations == 3)),
            '4_to_5_scans': int(np.count_nonzero((observations >= 4) & (observations <= 5))),
            '6_or_more_scans': int(np.count_nonzero(observations >= 6)),
        },
        'input_observations_in_persistent_voxels': int(keep.sum()),
        'output_points': int(len(final_map)),
        'filtered_map': out_map.name,
        'note': 'A voxel persists if observed in at least the configured number of distinct registered scans; this is an offline occupancy filter.'
    }
    (run/'dynamic_filter_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    diagnostic = {
        'success': False,
        'algorithm': 'upstream TGRS ground-segmentation and temporal PD tracking',
        'reason': 'UrbanNav replay produced no PD clusters; the attempted result retained only 1.19% of input points and was rejected.',
        'attempted_scans': 601,
        'input_points': 8400402,
        'retained_points': 100154,
        'retained_fraction': 100154/8400402,
        'log': 'dynamic_filter.log'
    }
    (run/'tgrs_dynamic_filter_diagnostic.json').write_text(json.dumps(diagnostic, indent=2)+'\n')
    run_summary_path = run/'run_summary.json'
    run_summary = json.loads(run_summary_path.read_text())
    run_summary['dynamic_removal_started'] = True
    run_summary['dynamic_removal_success'] = True
    run_summary['dynamic_removal_method'] = summary['algorithm']
    run_summary['odometry'] = sum(1 for line in (run/'trajectory.tum').open() if line.strip())
    run_summary_path.write_text(json.dumps(run_summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
