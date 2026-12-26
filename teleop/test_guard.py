import math
import unittest

import numpy as np

from guard import _distances, check_scene


class Fixture:
    @staticmethod
    def points(side, positions):
        return positions[side]


class SceneTest(unittest.TestCase):
    def setUp(self):
        line = np.array([[0, 0, 0], [0, 0, .123], [.28, 0, .123],
                         [.53, 0, .123], [.621, 0, .123]])
        self.q = {"left": line, "right": line.copy()}

    def test_valid_geometry_is_independent_of_inter_arm_distance(self):
        # Same inward-facing fixture that previously triggered the tool margin.
        check_scene(Fixture, self.q, 1.48, 0., 0.)
        check_scene(Fixture, self.q, 1.48, -math.pi / 2, math.pi / 2)
        check_scene(Fixture, self.q, .535, -math.pi / 2, math.pi / 2)

    def test_folded_arms(self):
        for points in self.q.values():
            points[2:] = [[0, 0, .408], [.02, 0, .158], [.11, 0, .166]]
        check_scene(Fixture, self.q, .48, 0., 0.)

    def test_crossing_and_parallel_segments(self):
        horizontal = np.array([[-1., 0., 0.], [1., 0., 0.]])
        cases = [
            ([[0., -1., .09], [0., 1., .09]], .09),
            ([[.5, .2, 0.], [-.5, .2, 0.]], .2),
            ([[1.3, .4, 0.], [2., .4, 0.]], .5),
            ([[1.3, -1., 0.], [1.3, 1., 0.]], .3),
        ]
        for points, expected in cases:
            for a, b in ((horizontal, np.array(points)), (np.array(points), horizontal)):
                self.assertAlmostEqual(_distances(a, b)[0, 0], expected)

    def test_invalid_input_fails_closed(self):
        for sep in (0., -1., math.nan):
            with self.assertRaises(ValueError):
                check_scene(Fixture, self.q, sep, 0., 0.)
        for value in (math.nan, .53):
            self.q["left"][-1, 0] = value
            with self.assertRaises(ValueError):
                check_scene(Fixture, self.q, .6, 0., 0.)


if __name__ == "__main__":
    unittest.main()
