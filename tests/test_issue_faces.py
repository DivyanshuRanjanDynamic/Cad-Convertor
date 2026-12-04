"""Each design issue and feature names the right faces (phase 5, P5-02).

Faces are checked by geometry, not by number: OCCT's face order can change
between versions, but a hole's faces must be cylinders of its radius on its
axis, a thin wall's faces the two planes that make it, and so on. Every id is
also checked against the viewer's mesh, so the analysis and the mesh agree.
Needs CadQuery, like test_cnc_analysis.
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.TopoDS import TopoDS

    import cnc_analysis
    import face_mesh
    import sheet_analysis
except ImportError:  # pragma: no cover - local dev without OCCT
    cq = None

TYPE_OF = {"PLANE": "plane", "CYLINDER": "cylinder", "CONE": "cone", "SPHERE": "sphere", "TORUS": "torus"}


class _Part:
    """A part with its whole-shape faces and the viewer's mesh."""

    def __init__(self, wp):
        self.shape = face_mesh.whole_shape(wp)
        self.map = face_mesh.face_index_map(self.shape)
        self.mesh = face_mesh.read_face_mesh(face_mesh.build_face_mesh(self.shape)["data"])

    def face(self, i):
        return cq.Face(TopoDS.Face_s(self.map.FindKey(i + 1)))

    def kind(self, i):
        return TYPE_OF.get(self.face(i).geomType(), "other")

    def center(self, i):
        c = self.face(i).Center()
        return (c.x, c.y, c.z)

    def radius(self, i):
        if self.kind(i) != "cylinder":
            return None
        return BRepAdaptor_Surface(self.face(i).wrapped).Cylinder().Radius()

    def mesh_centroid(self, i):
        m = self.mesh
        start, count = m["ranges"][2 * i], m["ranges"][2 * i + 1]
        pts = [m["indices"][3 * t + k] for t in range(start, start + count) for k in range(3)]
        p = m["positions"]
        return tuple(sum(p[3 * v + a] for v in pts) / len(pts) for a in range(3))

    def bbox(self, i):
        b = self.face(i).BoundingBox()
        return b


@unittest.skipIf(cq is None, "CadQuery / OCP not installed")
class IssueFacesTest(unittest.TestCase):
    def assertMeshAgrees(self, part, ids):
        """The mesh's face i is the CAD face i: same type, triangles on that face."""
        for i in ids:
            self.assertEqual(face_mesh.FACE_TYPES[part.mesh["types"][i]], part.kind(i))
            b = part.bbox(i)
            x, y, z = part.mesh_centroid(i)
            tol = 0.2
            self.assertTrue(
                b.xmin - tol <= x <= b.xmax + tol and b.ymin - tol <= y <= b.ymax + tol
                and b.zmin - tol <= z <= b.zmax + tol,
                f"mesh face {i} is not where CAD face {i} is",
            )

    def issue(self, report, code):
        found = [i for i in report["dfm"] if i["code"] == code]
        self.assertTrue(found, f"{code} not raised; got {[i['code'] for i in report['dfm']]}")
        return found

    def test_holes_and_pocket_radii(self):
        pocket = cq.Workplane("XY").box(40, 20, 10).edges("|Z").fillet(3).translate((0, 0, 5))
        wp = (
            cq.Workplane("XY").box(100, 60, 20)
            .faces(">Z").workplane().rect(80, 40, forConstruction=True).vertices().hole(6)
            .cut(pocket)
        )
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        holes = [f for f in r["faceFeatures"] if f["kind"] == "hole"]
        self.assertEqual(len(holes), 4)
        centres = set()
        for h in holes:
            for i in h["faces"]:
                self.assertEqual(part.kind(i), "cylinder")
                self.assertAlmostEqual(part.radius(i), 3.0, places=3)
                x, y, _ = part.center(i)
                centres.add((round(x), round(y)))
            self.assertMeshAgrees(part, h["faces"])
        self.assertEqual(centres, {(40, 20), (40, -20), (-40, 20), (-40, -20)})
        corners = [f for f in r["faceFeatures"] if f["kind"] == "corner"]
        self.assertEqual(len(corners), 4)
        for c in corners:
            for i in c["faces"]:
                self.assertAlmostEqual(part.radius(i), 3.0, places=3)
        self.assertEqual(r["dfm"], [])

    def test_deep_small_hole_highlights_only_that_hole(self):
        wp = (
            cq.Workplane("XY").box(60, 60, 40)
            .faces(">Z").workplane().pushPoints([(-15, 0)]).hole(2, 30)
            .faces(">Z").workplane().pushPoints([(15, 0)]).hole(8)
        )
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [deep] = [i for i in self.issue(r, "DEEP_HOLE") if i["severity"] == "error"]
        self.assertTrue(deep["faces"])
        for i in deep["faces"]:
            self.assertIn(part.kind(i), ("cylinder", "cone"))
            x, y, _ = part.center(i)
            self.assertAlmostEqual(x, -15, delta=0.5)
            self.assertAlmostEqual(y, 0, delta=0.5)
        self.assertMeshAgrees(part, deep["faces"])

    def test_sharp_pocket_corners_highlight_the_pocket_walls(self):
        wp = cq.Workplane("XY").box(60, 40, 20).faces(">Z").workplane().rect(30, 20).cutBlind(-8)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [sharp] = self.issue(r, "SHARP_INTERNAL_CORNER")
        self.assertEqual(len(sharp["faces"]), 4)
        for i in sharp["faces"]:
            self.assertEqual(part.kind(i), "plane")
            b = part.bbox(i)
            # A pocket side wall: inside the pocket's footprint, 8 mm tall
            self.assertLessEqual(max(abs(b.xmin), abs(b.xmax)), 15.01)
            self.assertLessEqual(max(abs(b.ymin), abs(b.ymax)), 10.01)
            self.assertAlmostEqual(b.zlen, 8.0, places=3)
        self.assertMeshAgrees(part, sharp["faces"])

    def test_tight_radius_highlights_the_smallest_fillets(self):
        pocket = cq.Workplane("XY").box(30, 20, 10).edges("|Z").fillet(0.5).translate((0, 0, 5))
        wp = cq.Workplane("XY").box(60, 40, 20).cut(pocket)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [tight] = self.issue(r, "TIGHT_INTERNAL_RADIUS")
        self.assertEqual(len(tight["faces"]), 4)
        for i in tight["faces"]:
            self.assertAlmostEqual(part.radius(i), 0.5, places=3)
        self.assertMeshAgrees(part, tight["faces"])

    def test_thin_wall_highlights_both_sides_of_the_wall(self):
        # A 0.6 mm wall left between a slot and the outside at x = +30
        slot = cq.Workplane("XY").box(10, 30, 15).translate((24.4, 0, 2.5))
        wp = cq.Workplane("XY").box(60, 40, 20).cut(slot)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [thin] = self.issue(r, "THIN_WALL")
        self.assertEqual(len(thin["faces"]), 2)
        xs = sorted(part.center(i)[0] for i in thin["faces"])
        for i in thin["faces"]:
            self.assertEqual(part.kind(i), "plane")
        self.assertAlmostEqual(xs[0], 29.4, places=2)
        self.assertAlmostEqual(xs[1], 30.0, places=2)
        self.assertMeshAgrees(part, thin["faces"])

    def test_undercut_highlights_the_groove(self):
        # A pocket with a groove cut sideways into one wall: its ceiling can't be reached
        pocket = cq.Workplane("XY").box(30, 20, 12).translate((0, 0, 4))
        groove = cq.Workplane("XY").box(10, 20, 3).translate((19, 0, 2.5))
        wp = cq.Workplane("XY").box(60, 40, 20).cut(pocket).cut(groove)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [under] = self.issue(r, "UNDERCUT")
        self.assertTrue(under["faces"])
        for i in under["faces"]:
            b = part.bbox(i)
            # Every highlighted face is part of the groove (x from 14 to 24, z from 1 to 4)
            self.assertGreaterEqual(b.xmin, 14 - 0.01)
            self.assertLessEqual(b.xmax, 24 + 0.01)
            self.assertGreaterEqual(b.zmin, 1 - 0.01)
            self.assertLessEqual(b.zmax, 4 + 0.01)
        self.assertMeshAgrees(part, under["faces"])

    def test_turned_shaft_and_whole_part_issues(self):
        wp = cq.Workplane("XY").circle(15).extrude(50).faces(">Z").workplane().circle(10).extrude(30)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [turned] = [f for f in r["faceFeatures"] if f["kind"] == "turned"]
        self.assertEqual(sorted(turned["faces"]), list(range(part.map.Extent())))
        self.assertMeshAgrees(part, turned["faces"])
        # An issue about the whole part names no faces
        huge = cnc_analysis.analyze_cnc_workplane(cq.Workplane("XY").box(2000, 900, 700))
        [env] = self.issue(huge, "EXCEEDS_MACHINE_ENVELOPE")
        self.assertEqual(env["faces"], [])

    def test_second_body_uses_whole_shape_numbers(self):
        # CNC costs the largest body; its face ids must still be the mesh's
        small = cq.Workplane("XY").box(10, 10, 10).translate((-60, 0, 0))
        big = cq.Workplane("XY").box(60, 40, 20).faces(">Z").workplane().hole(6)
        wp = small.union(big, clean=False)
        part, r = _Part(wp), cnc_analysis.analyze_cnc_workplane(wp)
        [hole] = [f for f in r["faceFeatures"] if f["kind"] == "hole"]
        for i in hole["faces"]:
            self.assertEqual(part.kind(i), "cylinder")
            self.assertAlmostEqual(part.center(i)[0], 0, delta=0.5)
        self.assertMeshAgrees(part, hole["faces"])

    def test_sheet_bend_and_hole(self):
        base = cq.Workplane("XY").box(100, 50, 2, centered=False)
        flange = cq.Workplane("XY").box(2, 50, 40, centered=False)
        wp = base.union(flange)
        wp = wp.edges(cq.selectors.NearestToPointSelector((0, 25, 0))).fillet(3.9)
        wp = wp.edges(cq.selectors.NearestToPointSelector((2, 25, 2))).fillet(1.9)
        wp = wp.cut(cq.Workplane("XY").circle(3).extrude(10).translate((60, 25, -5)))
        part, r = _Part(wp), sheet_analysis.analyze_sheet_workplane(wp, [])
        [bend] = [f for f in r["faceFeatures"] if f["kind"] == "bend"]
        self.assertEqual(sorted(round(part.radius(i), 2) for i in bend["faces"]), [1.9, 3.9])
        [hole] = [f for f in r["faceFeatures"] if f["kind"] == "hole"]
        for i in hole["faces"]:
            self.assertAlmostEqual(part.radius(i), 3.0, places=3)
            self.assertAlmostEqual(part.center(i)[0], 60, delta=0.5)
        self.assertMeshAgrees(part, bend["faces"] + hole["faces"])


if __name__ == "__main__":
    unittest.main()
