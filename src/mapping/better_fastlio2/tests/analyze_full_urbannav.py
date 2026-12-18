#!/usr/bin/env python3
"""Evaluate a full UrbanNav 2 run, export an aligned trajectory, map, metrics and plot."""
import argparse
import csv
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml


def load_tum(path):
    data = np.loadtxt(path, dtype=float)
    if data.ndim == 1:
        data = data[None, :]
    data = data[np.isfinite(data).all(axis=1)]
    data = data[np.argsort(data[:, 0])]
    keep = np.r_[True, np.diff(data[:, 0]) > 0]
    return data[keep]


def rigid_align(source, target):
    """Return the rigid transform mapping source XYZ to target XYZ (no scale)."""
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    u, _, vt = np.linalg.svd((source-source_mean).T @ (target-target_mean))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(u @ vt)
    rotation = u @ correction @ vt
    translation = target_mean - source_mean @ rotation
    return rotation, translation


def stats(values):
    values = np.asarray(values, dtype=float)
    return {'count': int(values.size), 'rmse_m': float(np.sqrt(np.mean(values**2))),
            'median_m': float(np.median(values)), 'mean_m': float(np.mean(values)),
            'max_m': float(np.max(values))}


def voxel_downsample(points, leaf):
    if not len(points):
        return points
    keys = np.floor(points[:, :3] / leaf).astype(np.int64)
    _, ids = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(ids)]


def save_binary_pcd(path, points):
    header = ("# .PCD v0.7 - Point Cloud Data file format\n"
              "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
              "TYPE F F F F\nCOUNT 1 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {len(points)}\nDATA binary\n")
    packed = np.asarray(points, dtype='<f4')
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        packed.tofile(stream)


def read_binary_pcd_xyz(path):
    raw = path.read_bytes()
    marker = b'DATA binary\n'
    offset = raw.index(marker)+len(marker)
    dtype = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4')])
    points = np.frombuffer(raw, dtype=dtype, offset=offset)
    return np.column_stack([points[k] for k in ('x','y','z','intensity')])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--ground-truth', type=Path, default=Path('data/UrbanNav/GT_UrbanNav_2.txt'))
    parser.add_argument('--voxel', type=float, default=0.2)
    args = parser.parse_args()
    run = args.run.resolve()
    summary = json.loads((run/'run_summary.json').read_text())
    if not summary.get('success'):
        raise SystemExit('Refusing to score an incomplete/failed replay')

    trajectory = load_tum(run/'trajectory.tum')
    if len(trajectory) < 100:
        raise SystemExit(f'Too few trajectory poses: {len(trajectory)}')
    gt_raw = np.loadtxt(args.ground_truth, dtype=float)
    if gt_raw.ndim == 1:
        gt_raw = gt_raw[None, :]
    start = max(trajectory[0, 0], gt_raw[0, 0])
    end = min(trajectory[-1, 0], gt_raw[-1, 0])
    gt = gt_raw[(gt_raw[:, 0] >= start) & (gt_raw[:, 0] <= end)]
    if len(gt) < 100:
        raise SystemExit(f'Insufficient GT overlap ({len(gt)} samples, interval {start:.3f}..{end:.3f})')

    est_xyz = np.column_stack([np.interp(gt[:, 0], trajectory[:, 0], trajectory[:, k])
                               for k in (1, 2, 3)])
    gt_xyz = gt[:, 1:4]
    rotation, translation = rigid_align(est_xyz, gt_xyz)
    aligned = est_xyz @ rotation + translation
    error_xyz = aligned - gt_xyz
    error = np.linalg.norm(error_xyz, axis=1)
    metrics = {
        'dataset': 'UrbanNav_2_ros2',
        'run_success': summary['success'],
        'loop_closure_enabled': summary.get('loop_closure_enabled'),
        'multi_session_started': summary.get('multi_session_started'),
        'relocalization_started': summary.get('relocalization_started'),
        'dynamic_removal_started': summary.get('dynamic_removal_started'),
        'input_scans': summary['input_scans'], 'input_imu': summary['input_imu'],
        'odometry_count': int(len(trajectory)), 'matched_scans': summary['matched'],
        'map_chunks': summary['map_chunks'], 'gt_count': int(len(gt)),
        'trajectory_count': int(len(trajectory)),
        'overlap_start_s': float(start), 'overlap_end_s': float(end),
        'rigid_alignment': {'rotation_row_major': rotation.tolist(), 'translation_m': translation.tolist(),
                            'scale_applied': False, 'time_offset_applied_s': 0.0},
        'ate_position_3d': stats(error),
        'axis_rmse_m': {axis: float(np.sqrt(np.mean(error_xyz[:, i]**2)))
                        for i, axis in enumerate('xyz')},
    }
    for period in (1, 10):
        pairs = []
        for i, timestamp in enumerate(gt[:, 0]):
            j = np.searchsorted(gt[:, 0], timestamp+period)
            if j >= len(gt):
                break
            if abs((gt[j, 0]-timestamp)-period) > 0.20:
                continue
            ref_delta = gt_xyz[j] - gt_xyz[i]
            est_delta = (aligned[j] - aligned[i])
            pairs.append(abs(np.linalg.norm(est_delta)-np.linalg.norm(ref_delta)))
        if pairs:
            metrics[f'rpe_translation_{period}s'] = stats(pairs)

    log_text = (run/'lio.log').read_text(errors='replace')
    metrics['loop_closure_events'] = {
        'scan_context_candidates': len(re.findall(r'\[SC Loop found\]', log_text)),
        'icp_registration_successes': len(re.findall(r'\[ICP Regiteration success', log_text)),
    }

    np.savetxt(run/'trajectory_aligned.txt',
               np.column_stack((gt[:, 0], aligned, gt_xyz, error)), fmt='%.9f',
               header='timestamp aligned_x aligned_y aligned_z gt_x gt_y gt_z error_m')
    with (run/'position_errors.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['timestamp_s', 'error_m', 'error_x_m', 'error_y_m', 'error_z_m'])
        writer.writerows(zip(gt[:, 0], error, *error_xyz.T))

    chunks = sorted((run/'map_chunks').glob('*.npy'))
    clouds = []
    for path in chunks:
        cloud = np.load(path)
        if cloud.dtype.names:
            cloud = np.column_stack([cloud[name] for name in ('x', 'y', 'z', 'intensity')])
        clouds.append(np.asarray(cloud, dtype=np.float32))
    if not clouds:
        raise SystemExit('No registered map chunks were recorded')
    raw_map = np.concatenate(clouds).astype(np.float32, copy=False)
    finite = np.isfinite(raw_map[:, :3]).all(axis=1)
    raw_map = raw_map[finite]
    down = voxel_downsample(raw_map, args.voxel)
    save_binary_pcd(run/f'map_{args.voxel:g}m.pcd', down)
    metrics['map'] = {'raw_points_in_chunks': int(len(raw_map)), 'voxel_leaf_m': args.voxel,
                      'downsampled_points': int(len(down)), 'pcd': f'map_{args.voxel:g}m.pcd'}
    metrics['map_bounds_m'] = {'min_xyz': down[:, :3].min(axis=0).tolist(),
                               'max_xyz': down[:, :3].max(axis=0).tolist()}
    dynamic_summary_path = run/'dynamic_filter_summary.json'
    dynamic_points = None
    if dynamic_summary_path.exists():
        dynamic_summary = json.loads(dynamic_summary_path.read_text())
        dynamic_points = read_binary_pcd_xyz(run/dynamic_summary['filtered_map'])
        metrics['dynamic_removal'] = dynamic_summary
        metrics['dynamic_map_bounds_m'] = {'min_xyz': dynamic_points[:, :3].min(axis=0).tolist(),
                                           'max_xyz': dynamic_points[:, :3].max(axis=0).tolist()}
    params = yaml.safe_load((run/'params.yaml').read_text())['/**']['ros__parameters']
    metrics['config'] = {'path': 'params.yaml',
                         'loopClosureEnableFlag': bool(params['loop.loopClosureEnableFlag']),
                         'loopClosureFrequency': params['loop.loopClosureFrequency'],
                         'historyKeyframeSearchRadius': params['loop.historyKeyframeSearchRadius'],
                         'dynamic_filter_during_mapping': False,
                         'dynamic_removal_offline': dynamic_points is not None,
                         'dynamic_removal_method': metrics['dynamic_removal']['algorithm'] if dynamic_points is not None else None}
    (run/'metrics.json').write_text(json.dumps(metrics, indent=2)+'\n')

    figure, axes = plt.subplots(2, 3, figsize=(18, 10), constrained_layout=True)
    ax = axes[0, 0]
    ax.plot(gt_xyz[:, 0], gt_xyz[:, 1], label='UrbanNav GT', linewidth=1.5)
    ax.plot(aligned[:, 0], aligned[:, 1], label='better_fastlio2 + loop closure', linewidth=1.0)
    ax.set(title='Aligned trajectory (XY)', xlabel='East (m)', ylabel='North (m)', aspect='equal')
    ax.legend()
    axes[0, 1].plot(gt[:, 0]-gt[0, 0], error, linewidth=1)
    axes[0, 1].set(title=f'Position error: ATE RMSE {metrics["ate_position_3d"]["rmse_m"]:.3f} m',
                   xlabel='Elapsed time (s)', ylabel='Error (m)')
    if dynamic_points is not None:
        histogram = metrics['dynamic_removal']['observation_count_histogram']
        axes[0, 2].bar(list(histogram.keys()), list(histogram.values()), color='#4778a8')
        axes[0, 2].tick_params(axis='x', rotation=25)
        axes[0, 2].set(title='Voxel observations across scans', ylabel='Voxel count')
    else:
        axes[0, 2].axis('off')
    axes[1, 0].scatter(down[:, 0], down[:, 1], c=down[:, 2], s=0.12, cmap='viridis', rasterized=True)
    axes[1, 0].set(title=f'Registered map ({len(down):,} points, {args.voxel:g} m voxels)',
                   xlabel='Map X (m)', ylabel='Map Y (m)', aspect='equal')
    if dynamic_points is not None:
        axes[1, 1].scatter(dynamic_points[:, 0], dynamic_points[:, 1], c=dynamic_points[:, 2],
                           s=0.12, cmap='viridis', rasterized=True)
        axes[1, 1].set(title=f'Temporal persistence map ({len(dynamic_points):,} points)',
                       xlabel='Map X (m)', ylabel='Map Y (m)', aspect='equal')
    else:
        axes[1, 1].axis('off')
    axes[1, 2].plot(gt[:, 0]-gt[0, 0], error_xyz[:, 0], label='X')
    axes[1, 2].plot(gt[:, 0]-gt[0, 0], error_xyz[:, 1], label='Y')
    axes[1, 2].plot(gt[:, 0]-gt[0, 0], error_xyz[:, 2], label='Z')
    axes[1, 2].set(title='Aligned position error by axis', xlabel='Elapsed time (s)', ylabel='Error (m)')
    axes[1, 2].legend()
    figure.savefig(run/'overview.png', dpi=180)
    plt.close(figure)

    report = [
        '# better_fastlio2 UrbanNav 2 full-run evaluation', '',
        f'- Replay completed: **{summary["success"]}**; loop closure enabled: **{metrics["config"]["loopClosureEnableFlag"]}**.',
        f'- Input: {summary["input_scans"]} LiDAR scans, {summary["input_imu"]} IMU messages; '
        f'{summary["matched"]} matched odometry/cloud outputs.',
        f'- GT overlap: {len(gt)} samples over {end-start:.1f} s.',
        f'- ATE position RMSE: **{metrics["ate_position_3d"]["rmse_m"]:.3f} m**; '
        f'median {metrics["ate_position_3d"]["median_m"]:.3f} m; '
        f'max {metrics["ate_position_3d"]["max_m"]:.3f} m.',
        f'- Translation RPE RMSE: {metrics.get("rpe_translation_1s", {}).get("rmse_m", float("nan")):.3f} m / 1 s; '
        f'{metrics.get("rpe_translation_10s", {}).get("rmse_m", float("nan")):.3f} m / 10 s.',
        f'- Loop closure log: {metrics["loop_closure_events"]["scan_context_candidates"]} Scan Context candidates, '
        f'{metrics["loop_closure_events"]["icp_registration_successes"]} ICP registrations accepted.',
        f'- Map: {len(down):,} points after {args.voxel:g} m voxel downsampling.',
        f'- Temporal dynamic filter: {metrics.get("dynamic_removal", {}).get("removed_transient_voxels", 0):,} '
        f'of {metrics.get("dynamic_removal", {}).get("occupied_voxels", 0):,} voxels removed '
        f'(0.2 m grid, minimum 3 distinct scans). It is an offline persistence heuristic, not a semantic dynamic-object detector.',
        '- Evaluation uses independent rigid SE(3) alignment, with no scale or time offset. '
        'GT orientations are placeholders, so only position errors are scored.',
        '- Multi-session and online relocalization were intentionally not started.',
        '- The upstream TGRS dynamic classifier returned zero PD candidates on this dataset; its output was rejected '
        'and recorded in `tgrs_dynamic_filter_diagnostic.json`.',
        '', '## Artifacts', '',
        '- `metrics.json`: full metrics and run configuration',
        '- `overview.png`: trajectory, map, and errors',
        f'- `map_{args.voxel:g}m.pcd`: registered point cloud map',
        '- `map_dynamic_removed_0.2m.pcd`: registered map after temporal voxel-persistence filtering'
          if dynamic_points is not None else '- Dynamic-filtered map: not available',
        '- `trajectory.tum`, `trajectory_aligned.txt`, `position_errors.csv`: trajectories and point errors',
    ]
    (run/'REPORT.md').write_text('\n'.join(report)+'\n')
    print(json.dumps({'ate_rmse_m': metrics['ate_position_3d']['rmse_m'],
                      'matched_scans': summary['matched'], 'map_points': len(down),
                      'artifacts': str(run)}, indent=2))


if __name__ == '__main__':
    main()
