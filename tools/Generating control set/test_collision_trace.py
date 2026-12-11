import unittest
from pathlib import Path

from create_prims_file import _collision_trace


class CollisionTraceTests(unittest.TestCase):
    def test_exact_and_near_corner_crossings(self):
        self.assertEqual(_collision_trace([(0, 0), (1, 1)]), [(0, 0), (1, 1)])
        points = [(0, 0), (1, 1.0000000000000002)]
        expected = [(0, 0), (1, 0), (1, 1)]
        self.assertEqual(_collision_trace(points), expected)
        self.assertEqual(_collision_trace(points[::-1]), expected[::-1])

    def test_boundary_sample_and_reentry(self):
        self.assertEqual(_collision_trace([(0, 0), (-0.5, 0), (0, 0)]), [(0, 0)])
        self.assertEqual(
            _collision_trace([(0, 0), (-2, 0), (-2, 0), (0, 0)]),
            [(0, 0), (0, -1), (0, -2), (0, -1), (0, 0)],
        )

    def test_bundled_primitive_560(self):
        library = Path(__file__).resolve().parents[2] / "data" / "base_control_set.txt"
        block = library.read_text().split("prim ID is: 560\n")[1].split("prim end")[0]
        geometry, collision = block.split("collision is:\n")
        points = [tuple(map(float, line.split()))
                  for line in geometry.split("trajectory is:\n")[1].split("---")[0].splitlines()]
        cells = [tuple(map(int, line.split())) for line in collision.split("---")[0].splitlines()]
        self.assertEqual(cells[:3], [(0, 0), (1, 0), (1, 1)])
        self.assertEqual(_collision_trace(points), cells)
