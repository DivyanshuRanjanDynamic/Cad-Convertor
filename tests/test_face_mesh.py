"""Face-tagged mesh (phase 5, P5-01). Needs CadQuery, like test_cnc_analysis."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    import face_mesh
except ImportError:  # pragma: no cover - local dev without OCCT
    cq = None


def _mesh_area_and_volume(m):
    p, idx = m["positions"], m["indices"]
    area = vol = 0.0
    for t in range(len(idx) // 3):
        a, b, c = (p[3 * idx[3 * t + j] : 3 * idx[3 * t + j] + 3] for j in range(3))
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
        area += math.sqrt(sum(x * x for x in cr)) / 2
        vol += (
            a[0] * (b[1] * c[2] - b[2] * c[1])
            - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0])
        ) / 6
    return area, vol


def _props(shape):
    s, v = GProp_GProps(), GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, s)
    BRepGProp.VolumeProperties_s(shape, v)
    return s.Mass(), v.Mass()


@unittest.skipIf(cq is None, "CadQuery / OCP not installed")
class FaceMeshTest(unittest.TestCase):
    def _check(self, wp):
        shape = face_mesh.whole_shape(wp)
        r = face_mesh.build_face_mesh(shape)
        m = face_mesh.read_face_mesh(r["data"])
        self.assertEqual(r["faces"], face_mesh.face_index_map(shape).Extent())
        self.assertEqual(r["emptyFaces"], [])
        # Every face owns a run of triangles, one after another, covering all of them
        start = 0
        for f in range(r["faces"]):
            self.assertEqual(m["ranges"][2 * f], start)
            self.assertGreater(m["ranges"][2 * f + 1], 0)
            start += m["ranges"][2 * f + 1]
        self.assertEqual(start, r["triangles"])
        # Nothing missing or doubled, and triangles face outward (positive volume)
        area, vol = _mesh_area_and_volume(m)
        true_area, true_vol = _props(shape)
        self.assertAlmostEqual(area / true_area, 1.0, delta=0.01)
        self.assertAlmostEqual(vol / true_vol, 1.0, delta=0.01)
        self.assertEqual(len(r["data"]) % 4, 0)
        return shape, r, m

    def test_pocketed_block(self):
        pocket = cq.Workplane("XY").box(40, 20, 10).edges("|Z").fillet(3).translate((0, 0, 5))
        part = (
            cq.Workplane("XY").box(100, 60, 20)
            .faces(">Z").workplane().rect(80, 40, forConstruction=True).vertices().hole(6)
            .cut(pocket)
        )
        _, _, m = self._check(part)
        types = [face_mesh.FACE_TYPES[t] for t in m["types"]]
        self.assertEqual(types.count("cylinder"), 4 + 4)  # 4 holes, 4 pocket fillets

    def test_turned_shaft(self):
        self._check(cq.Workplane("XY").circle(15).extrude(50).faces(">Z").workplane().circle(10).extrude(30))

    def test_two_bodies_share_one_numbering(self):
        big = cq.Workplane("XY").box(20, 20, 20)
        small = cq.Workplane("XY").box(10, 10, 10).translate((40, 0, 0))
        part = big.union(small, clean=False)
        shape, r, _ = self._check(part)
        self.assertEqual(r["faces"], 12)
        # A face found on one solid maps to the same id in the whole-shape numbering
        face_map = face_mesh.face_index_map(shape)
        solids = sorted(part.solids().vals(), key=lambda s: -s.Volume())
        ids = {face_mesh.face_id(face_map, f.wrapped) for f in solids[1].Faces()}
        self.assertEqual(len(ids), 6)
        self.assertNotIn(None, ids)

    def test_sample_bracket(self):
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(here, "..", "..", "studio", "public", "samples", "mounting-bracket.step")
        if not os.path.exists(path):
            self.skipTest("sample bracket not in this checkout")
        self._check(cq.importers.importStep(path))

    def test_step_analyses_carry_the_mesh(self):
        import base64
        import gzip

        import cnc_analysis
        import sheet_analysis

        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(here, "..", "..", "studio", "public", "samples", "mounting-bracket.step")
        if not os.path.exists(path):
            self.skipTest("sample bracket not in this checkout")
        step = open(path, "rb").read()
        r = cnc_analysis.analyze_step_cnc(step)
        payload = r["faceMesh"]
        self.assertEqual(payload["format"], "mhfm-1")
        m = face_mesh.read_face_mesh(gzip.decompress(base64.b64decode(payload["gzipBase64"])))
        self.assertEqual(len(m["types"]), payload["faces"])
        self.assertEqual(len(m["indices"]) // 3, payload["triangles"])
        self.assertFalse(payload["overCap"])
        # Every face the analysis names exists in the mesh
        named = [f for x in r["faceFeatures"] + r["dfm"] for f in x["faces"]]
        self.assertTrue(r["faceFeatures"])
        self.assertTrue(all(0 <= f < payload["faces"] for f in named))
        # A sheet part through the same path
        flat = cq.Workplane("XY").box(100, 50, 2).faces(">Z").workplane().hole(8)
        import tempfile
        with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
            sheet_path = f.name
        try:
            cq.exporters.export(flat, sheet_path)
            s = sheet_analysis.analyze_step_sheet(open(sheet_path, "rb").read(), lambda wp: [])
        finally:
            os.unlink(sheet_path)
        self.assertEqual(s["faceMesh"]["faces"], 7)
        [hole] = [x for x in s["faceFeatures"] if x["kind"] == "hole"]
        self.assertTrue(all(0 <= f < 7 for f in hole["faces"]))

    def test_rejects_other_files(self):
        with self.assertRaises(ValueError):
            face_mesh.read_face_mesh(b"solid ascii stl")


if __name__ == "__main__":
    unittest.main()
