#!/usr/bin/env python3
"""Convert registered replay chunks to per-scan LiDAR coordinates for TGRS tracking."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def save_pcd(path, points):
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
              "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {len(points)}\nDATA binary\n")
    points = np.asarray(points, dtype='<f4')
    with path.open('wb') as out:
        out.write(header.encode('ascii'))
        points.tofile(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    run = args.run.resolve()
    out_dir = run/'dynamic_input'
    clouds_dir = out_dir/'clouds'
    clouds_dir.mkdir(parents=True, exist_ok=False)
    with (run/'per_frame.csv').open(newline='') as stream:
        frames = list(csv.DictReader(stream))
    trajectory = np.loadtxt(run/'trajectory.tum')
    poses = {int(round(row[0]*1e9)): row[1:8] for row in trajectory}
    selected = []
    for chunk_path in sorted((run/'map_chunks').glob('*.npy')):
        index = int(chunk_path.stem)
        if index >= len(frames):
            raise RuntimeError(f'Chunk index {index} exceeds matched frame count {len(frames)}')
        frame = frames[index]
        stamp = int(frame['stamp_ns'])
        pose = poses.get(stamp)
        if pose is None:
            raise RuntimeError(f'No trajectory pose exactly matches scan timestamp {stamp}')
        p = np.asarray(pose[:3], dtype=float)
        rot = Rotation.from_quat(pose[3:7])
        cloud = np.load(chunk_path)
        if cloud.dtype.names:
            xyz = np.column_stack([cloud[k] for k in ('x','y','z')]).astype(float)
            intensity = cloud['intensity'].astype(np.float32)
        else:
            xyz = cloud[:, :3].astype(float)
            intensity = cloud[:, 3].astype(np.float32)
        local = rot.inv().apply(xyz-p)
        points = np.column_stack((local, intensity)).astype(np.float32)
        frame_id = len(selected)
        save_pcd(clouds_dir/f'{frame_id:06d}.pcd', points)
        selected.append((frame_id, stamp/1e9, *pose))
    with (out_dir/'poses.tum').open('w') as stream:
        for row in selected:
            stream.write(' '.join(f'{float(x):.9f}' for x in row[1:])+'\n')
    print(f'prepared {len(selected)} local scans in {out_dir}')


if __name__ == '__main__':
    main()
