"""Stationary geometry checks against synthetic PGM-style occupancy grids."""

import json
import math
import unittest

import numpy as np

from simple_follower_ros2.localization_geometry import LocalizationGeometry
from simple_follower_ros2.map_data import OccupancyGrid


def geometry(cells, yaw=0.):
    height, width = cells.shape
    grid = OccupancyGrid(width, height, .05, -2.525, -2.525, yaw,
                         tuple(cells[::-1].ravel()))
    return LocalizationGeometry(grid)


def rotate(points, degrees):
    angle = math.radians(degrees)
    cosine, sine = math.cos(angle), math.sin(angle)
    return np.asarray(points) @ np.array([[cosine, sine], [-sine, cosine]])


class TestLocalizationGeometry(unittest.TestCase):
    def setUp(self):
        # Two walls in the positive x and y directions, at x=2 and y=1.5.
        self.cells = np.zeros((110, 125), dtype=np.int8)
        self.cells[80, :] = 100
        self.cells[:, 90] = 100
        self.base = np.array([.25, -.3])
        self.vertical = np.array([(2., .05 * i) for i in range(-40, 30)])
        self.horizontal = np.array([(.05 * i, 1.5) for i in range(-30, 40)])
        self.points = np.vstack((self.vertical, self.horizontal))

    def test_perpendicular_walls_good_and_robust_to_a_few_blocked_beams(self):
        cloud = self.points.copy()
        cloud[::10] *= .45
        result = geometry(self.cells).evaluate(cloud.tolist(), tuple(self.base))
        self.assertTrue(result['sufficient'], result)
        self.assertAlmostEqual(result['match_ratio'], .90, delta=.01)
        self.assertLess(result['residual_m'], .01)
        self.assertEqual(result['best_dx_m'], 0.)
        self.assertEqual(result['best_dy_m'], 0.)
        self.assertEqual(result['best_yaw_deg'], 0.)
        self.assertEqual(result['gain'], 0.)
        json.dumps(result, allow_nan=False)

    def test_recovers_world_offset_and_yaw_around_base(self):
        # Invert a known diagnostic correction; the base is off the origin.
        cloud = rotate(self.points - self.base - [.08, -.04], -1.5) + self.base
        result = geometry(self.cells).evaluate(cloud, self.base)
        self.assertTrue(result['sufficient'], result)
        self.assertAlmostEqual(result['best_dx_m'], .08, delta=.011)
        self.assertAlmostEqual(result['best_dy_m'], -.04, delta=.011)
        self.assertEqual(result['best_yaw_deg'], 1.5)
        self.assertGreater(result['gain'], .25)
        self.assertLess(result['match_ratio'], .75)

    def test_rotated_map_origin_and_row_order(self):
        origin = np.array([-2.525, -2.525])
        base = rotate(self.base - origin, 35) + origin
        cloud = rotate(self.points - origin, 35) + origin
        result = geometry(self.cells, math.radians(35)).evaluate(cloud - [.04, .06], base)
        self.assertTrue(result['sufficient'], result)
        self.assertAlmostEqual(result['best_dx_m'], .04, delta=.011)
        self.assertAlmostEqual(result['best_dy_m'], .06, delta=.011)

    def test_single_wall_or_parallel_corridor_are_not_localized(self):
        self.cells[80, :] = 0
        self.cells[:, 20] = 100
        self.cells[:, 90] = 100
        matcher = geometry(self.cells)
        for cloud in (self.vertical, np.vstack((self.vertical, self.vertical - [3.5, 0]))):
            result = matcher.evaluate(cloud, self.base)
            self.assertFalse(result['sufficient'], result)
            self.assertIn('方向不足', result['reason'])
            self.assertEqual(result['match_ratio'], 1.)
            self.assertIsNone(result['best_yaw_deg'])

    def test_multiple_equally_good_nearby_poses(self):
        self.cells[:, 92] = 100
        result = geometry(self.cells).evaluate(self.points, self.base)
        self.assertFalse(result['sufficient'], result)
        self.assertIn('相似匹配', result['reason'])
        self.assertEqual(result['confidence'], 0.)

    def test_unknown_and_out_of_map_never_count_as_matches(self):
        self.cells[79:, :] = -1
        unknown = geometry(self.cells).evaluate(self.horizontal, self.base)
        self.assertFalse(unknown['sufficient'], unknown)
        self.assertEqual(unknown['known_ratio'], 0.)
        self.assertEqual(unknown['match_ratio'], 0.)
        off_map = geometry(self.cells).evaluate(self.vertical + [3., 0], self.base)
        self.assertFalse(off_map['sufficient'], off_map)
        self.assertEqual(off_map['match_ratio'], 0.)

    def test_obstructions_dominate(self):
        cloud = self.points.copy()
        cloud[::2] *= .45
        cloud[::3] *= .60
        result = geometry(self.cells).evaluate(cloud, self.base)
        self.assertFalse(result['sufficient'], result)
        self.assertIn('遮挡', result['reason'])

    def test_sparse_or_invalid_cloud(self):
        matcher = geometry(self.cells)
        for cloud in ([], [(math.inf, 1), (0, math.nan)], self.points[:10].tolist() * 10):
            result = matcher.evaluate(cloud, self.base)
            self.assertFalse(result['sufficient'], result)
            self.assertIsNone(result['gain'])
            json.dumps(result, allow_nan=False)
        self.assertFalse(matcher.evaluate(self.points, (math.nan, 2))['sufficient'])
        self.assertFalse(matcher.evaluate(self.points, (-4, 0))['sufficient'])
