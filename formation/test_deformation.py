import math
import unittest

from deformation import edge_is_safe, schedule
from run import box_distance


class DeformationTest(unittest.TestCase):
    def test_narrow_gate_requires_preparation_and_recovery(self):
        config = dict(pieces=4, radius=0.25, separation=0.7,
                      deformation_search=dict(divisions=2, max_step=0.5))
        obstacle = (5.9, -1, -1, 6.1, 1.4, 1)

        def positions(node, beta):
            return [(3*node, 2*beta+3*drone, 0) for drone in range(3)]

        def obstacle_distance(point):
            return box_distance(point, obstacle)

        beta, _ = schedule(positions, obstacle_distance, config)
        self.assertEqual(beta, [0.0, 0.5, 1.0, 0.5, 0.0])

    def test_rejects_obstacle_between_safe_endpoints(self):
        start, end = [(-1, 0, 0)], [(1, 0, 0)]
        self.assertFalse(edge_is_safe(start, end, 0.25, lambda p: abs(p[0]), 0.7))

    def test_rejects_agents_swapping_through_each_other(self):
        start = [(-1, 0, 0), (1, 0, 0)]
        self.assertFalse(edge_is_safe(start, start[::-1], 0.25, lambda _: math.inf, 0.7))


if __name__ == '__main__':
    unittest.main()
