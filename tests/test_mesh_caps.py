"""Mesh parsers stop at MAX_TRIANGLES whatever the format (P6-07 audit).

    python -m unittest discover -s tests -v
"""

import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import print_analysis  # noqa: E402


class MeshCapTest(unittest.TestCase):
    def test_a_short_obj_face_line_cannot_fan_out_past_the_cap(self):
        # 3 vertices, one face naming them 1,000 times: tiny file, ~1,000 triangles
        obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf " + " ".join(["1 2 3"] * 333) + "\n"
        with mock.patch.object(print_analysis, "MAX_TRIANGLES", 100):
            with self.assertRaisesRegex(ValueError, "too detailed"):
                print_analysis.parse_obj(obj.encode())
        self.assertGreater(len(print_analysis.parse_obj(obj.encode())), 100)

    def test_ascii_stl_has_the_same_cap_as_binary(self):
        facet = "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n"
        stl = ("solid p\n" + facet * 120 + "endsolid p\n").encode()
        with mock.patch.object(print_analysis, "MAX_TRIANGLES", 100):
            with self.assertRaisesRegex(ValueError, "too detailed"):
                print_analysis.parse_stl(stl)
        self.assertEqual(len(print_analysis.parse_stl(stl)), 120)


if __name__ == "__main__":
    unittest.main()
