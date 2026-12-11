"""Spec §15 "done when" (phase 5, P5-07): for each fixture part, the full list of
design issues and the faces each one highlights.

Faces are named by kind and place, not by number (OCCT's numbering can change
between versions). test_issue_faces.py checks each rule in detail; this file
pins the whole issue list per part, so a new or lost issue shows up here.
Needs CadQuery, like test_cnc_analysis.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    from OCP.TopoDS import TopoDS

    import cnc_analysis
    import face_mesh
except ImportError:  # pragma: no cover - local dev without OCCT
    cq = None

KIND = {"PLANE": "plane", "CYLINDER": "cylinder", "CONE": "cone", "SPHERE": "sphere", "TORUS": "torus"}


def _faces(wp, ids):
    m = face_mesh.face_index_map(face_mesh.whole_shape(wp))
    return [cq.Face(TopoDS.Face_s(m.FindKey(i + 1))) for i in ids]


def _kinds(faces):
    return sorted(KIND.get(f.geomType(), "other") for f in faces)


@unittest.skipIf(cq is None, "CadQuery / OCP not installed")
class IssueFacesSpecTest(unittest.TestCase):
    def check(self, wp, expected):
        """expected: [(code, severity, sorted face kinds)] in report order"""
        r = cnc_analysis.analyze_cnc_workplane(wp)
        got = [(i["code"], i["severity"], _kinds(_faces(wp, i["faces"]))) for i in r["dfm"]]
        self.assertEqual(got, expected)
        mesh = face_mesh.read_face_mesh(face_mesh.build_face_mesh(face_mesh.whole_shape(wp))["data"])
        for i in r["dfm"]:
            self.assertTrue(all(0 <= f < len(mesh["types"]) for f in i["faces"]), i["code"])
        return {i["code"]: _faces(wp, i["faces"]) for i in r["dfm"]}

    def test_clean_part_has_no_issues(self):
        self.check(cq.Workplane("XY").box(60, 40, 20).edges("|Z").fillet(4), [])

    def test_deep_hole_sharp_pocket_and_thin_wall(self):
        slot = cq.Workplane("XY").box(10, 30, 15).translate((34.4, 0, 2.5))
        wp = (
            cq.Workplane("XY").box(80, 50, 20)
            .faces(">Z").workplane().pushPoints([(-25, 10)]).hole(2, 18)
            .faces(">Z").workplane().center(-10, -5).rect(20, 14).cutBlind(-8)
            .cut(slot)
        )
        found = self.check(wp, [
            ("DEEP_HOLE", "warning", ["cylinder"]),
            ("SHARP_INTERNAL_CORNER", "warning", ["plane"] * 8),
            ("THIN_WALL", "warning", ["plane", "plane"]),
        ])
        [hole] = found["DEEP_HOLE"]
        self.assertAlmostEqual(hole.Center().x, -25, delta=0.5)
        self.assertAlmostEqual(hole.Center().y, 10, delta=0.5)
        # The 0.6 mm wall between the slot and the outside, both its sides
        xs = sorted(round(f.Center().x, 2) for f in found["THIN_WALL"])
        self.assertEqual(xs, [39.4, 40.0])
        # Sharp corners: pocket walls (z 2 to 10) and slot walls (z -5 to 10), never
        # an outside face, which would run down to the part's bottom at z -10
        for f in found["SHARP_INTERNAL_CORNER"]:
            b = f.BoundingBox()
            self.assertGreaterEqual(b.zmin, -5 - 0.01)
            self.assertTrue(
                b.xmax <= 0.01 or b.xmin >= 29.4 - 0.01,
                "a sharp-corner face outside the pocket (x -20 to 0) and the slot (x 29.4 on)",
            )

    def test_tiny_deep_hole_is_micro_and_deep_on_the_same_faces(self):
        wp = cq.Workplane("XY").box(40, 40, 20).faces(">Z").workplane().hole(0.8, 12)
        found = self.check(wp, [
            ("MICRO_HOLE", "warning", ["cylinder"]),
            ("DEEP_HOLE", "error", ["cylinder"]),
        ])
        self.assertTrue(found["MICRO_HOLE"][0].isSame(found["DEEP_HOLE"][0]))

    def test_whole_part_issues_highlight_nothing(self):
        two = cq.Workplane("XY").box(20, 20, 20).union(
            cq.Workplane("XY").box(10, 10, 10).translate((40, 0, 0)), clean=False
        )
        self.check(two, [("MULTI_BODY", "warning", [])])
        self.check(cq.Workplane("XY").box(2000, 900, 700), [("EXCEEDS_MACHINE_ENVELOPE", "error", [])])


if __name__ == "__main__":
    unittest.main()
