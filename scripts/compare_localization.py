"""Summarize timestamp-aligned base_link poses from the Gazebo mini benchmark."""
import argparse
from pathlib import Path

import numpy as np


def summarize(data):
    for algorithm in (name[:-2] for name in data.dtype.names
                      if name.endswith('_x') and name != 'truth_x'):
        dx = data[algorithm + '_x'] - data['truth_x']
        dy = data[algorithm + '_y'] - data['truth_y']
        error = 100 * np.hypot(dx, dy)
        yaw = data[algorithm + '_yaw'] - data['truth_yaw']
        heading = np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw)))
        stops = []
        for run in np.unique(data['run']):
            samples = data[data['run'] == run]
            assert np.all(np.diff(samples['t']) > 0)
            end = samples[-1]
            if end['controller'] == algorithm:
                stops.append(100 * np.hypot(end['truth_x'] - 1., end['truth_y']))
        print(f'{algorithm}: {len(error)} paired poses, '
              f'XY RMSE {np.sqrt(np.mean(error**2)):.2f} cm, '
              f'P95 {np.percentile(error, 95):.2f} cm, '
              f'bias ({100*dx.mean():.2f}, {100*dy.mean():.2f}) cm, '
              f'yaw RMSE {np.sqrt(np.mean(heading**2)):.3f} deg')
        if stops:
            print(f'  {len(stops)} stops: mean {np.mean(stops):.2f} cm, '
                  f'range {min(stops):.2f}–{max(stops):.2f} cm')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='?', type=Path, default=Path(__file__).resolve().parents[1]
                        / 'docs/validation/mini_localizers.csv')
    args = parser.parse_args()
    summarize(np.genfromtxt(args.csv, delimiter=',', names=True, dtype=None, encoding='utf-8'))
