"""Exercise the local NeuPAN solver with delayed pose feedback and noisy walls."""
from pathlib import Path
import unittest

import numpy as np
import yaml

try:
    from neupan import neupan
except ModuleNotFoundError as error:
    if error.name != 'neupan':
        raise
    neupan = None


CONFIG = Path(__file__).resolve().parents[1] / 'config/robots/turtlebot4'


@unittest.skipIf(neupan is None, 'Run in the project NeuPAN environment')
class WallTrackingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = yaml.safe_load((CONFIG / 'robot.yaml').read_text())
        params = config['neupan_node']['ros__parameters']
        speed = params['simulation_cruise_speed']
        cls.planner = neupan.init_from_yaml(
            str(CONFIG / params['planner_config_file']),
            pan={'dune_checkpoint': str(CONFIG / params['dune_checkpoint_file'])},
            ref_speed=speed, robot={'max_speed': [speed, 1.9]},
        )

    def test_straight_tracking(self):
        for wall_y in (2., .45, -.45, .38, -.38):
            with self.subTest(wall_y=wall_y):
                self.track_wall(wall_y)

    def track_wall(self, wall_y):
        rng = np.random.default_rng(45)
        planner = self.planner
        planner.set_initial_path([
            np.array([x, 0., 0., 1.])[:, None] for x in np.arange(0, 12, .05)
        ])
        planner.reset()
        pose = np.array([0., 0., .04])
        velocity = np.array([.8, 0.])
        history = [pose.copy()]
        rates = []
        for _ in range(75):
            x = pose[0] + np.linspace(-.6, 3., 140) + rng.normal(0, .004, 140)
            points = np.vstack((x, wall_y + rng.normal(0, .012, len(x))))
            # Two control periods of latency and small localization errors.
            measured = history[max(0, len(history)-3)] + rng.normal(0, [.003, .003, .005])
            command, _ = planner(measured[:, None], points)
            # 100 ms steps with the same acceleration limits as the base.
            velocity += np.clip(command[:, 0] - velocity, [-.05, -.2], [.05, .2])
            v, omega = velocity
            pose += .1 * np.array([v*np.cos(pose[2]), v*np.sin(pose[2]), omega])
            history.append(pose.copy())
            rates.append(omega)
        steady = np.array(history[16:])
        self.assertGreater(pose[0], 6.)
        self.assertLess(np.std(rates[15:]), .12)
        self.assertLess(np.std(steady[:, 1]), .06)
        self.assertLess(np.max(abs(steady[:, 1])), .20)


if __name__ == '__main__':
    unittest.main()
