"""Integration tests for OCCT geometry extraction. Needs CadQuery — run inside the
service image:

    docker run --rm -v "$PWD:/app" -w /app cadquery/cadquery:latest \
        /opt/conda/envs/cq/bin/python -m unittest discover -s tests -v
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import cadquery as cq
    import cnc_analysis
except ImportError:  # pragma: no cover - local dev without OCCT
    cq = None


@unittest.skipIf(cq is None, "CadQuery / OCP not installed")
class CncAnalysisTest(unittest.TestCase):
    def test_pocketed_plate_with_holes(self):
        pocket = cq.Workplane("XY").box(40, 20, 10).edges("|Z").fillet(3).translate((0, 0, 5))
        part = (
            cq.Workplane("XY").box(100, 60, 20)
            .faces(">Z").workplane().rect(80, 40, forConstruction=True).vertices().hole(6)
            .cut(pocket)
        )
        r = cnc_analysis.analyze_cnc_workplane(part)

        self.assertEqual(r["process"]["recommended"], "cnc_machining_3axis")
        self.assertEqual(r["stock"]["dimensionsMm"], {"x": 105.0, "y": 65.0, "z": 25.0})
        self.assertEqual(r["setups"]["count"], 2)
        self.assertEqual(sorted(r["setups"]["directions"]), ["+Z", "-Z"])
        self.assertEqual(r["features"]["holeCount"], 4)
        hole = r["features"]["holes"][0]
        self.assertAlmostEqual(hole["diameterMm"], 6.0, places=2)
        self.assertAlmostEqual(hole["depthMm"], 20.0, places=2)
        self.assertTrue(hole["through"])
        self.assertAlmostEqual(r["features"]["minInternalRadiusMm"], 3.0, places=2)
        self.assertEqual(r["features"]["sharpInternalCorners"], 0)
        expected_removed = 105 * 65 * 25 - r["part"]["volumeMm3"]
        self.assertAlmostEqual(r["stock"]["removedVolumeMm3"], expected_removed, delta=1)

    def test_sharp_pocket_corners_flagged(self):
        part = cq.Workplane("XY").box(60, 40, 20).faces(">Z").workplane().rect(30, 20).cutBlind(-8)
        r = cnc_analysis.analyze_cnc_workplane(part)
        self.assertEqual(r["features"]["sharpInternalCorners"], 4)
        self.assertIn("SHARP_INTERNAL_CORNER", [i["code"] for i in r["dfm"]])

    def test_stepped_shaft_is_turned(self):
        part = cq.Workplane("XY").circle(15).extrude(50).faces(">Z").workplane().circle(10).extrude(30)
        r = cnc_analysis.analyze_cnc_workplane(part)

        self.assertEqual(r["process"]["recommended"], "cnc_turning")
        self.assertFalse(r["process"]["secondaryMilling"])
        self.assertGreater(r["process"]["turnableFraction"], 0.99)
        self.assertEqual(r["stock"]["shape"], "round_bar")
        self.assertEqual(r["stock"]["dimensionsMm"], {"diameter": 32.0, "length": 85.0})

    def test_plate_with_bore_is_not_turned(self):
        part = cq.Workplane("XY").box(100, 100, 10).faces(">Z").workplane().hole(50)
        r = cnc_analysis.analyze_cnc_workplane(part)
        self.assertEqual(r["process"]["recommended"], "cnc_machining_3axis")

    def test_t_slot_undercut_detected(self):
        slot = cq.Workplane("XY").box(90, 10, 20).translate((0, 0, 10))
        foot = cq.Workplane("XY").box(90, 24, 6).translate((0, 0, 3))
        part = cq.Workplane("XY").box(80, 50, 40).translate((0, 0, -10)).cut(slot).cut(foot.translate((0, 0, -10)))
        r = cnc_analysis.analyze_cnc_workplane(part)
        self.assertGreater(r["setups"]["inaccessibleAreaMm2"], 0)
        self.assertIn("UNDERCUT", [i["code"] for i in r["dfm"]])

    def test_thin_wall_measured(self):
        outer = cq.Workplane("XY").box(40, 40, 30)
        part = outer.faces(">Z").shell(-0.6)
        r = cnc_analysis.analyze_cnc_workplane(part)
        self.assertAlmostEqual(r["features"]["minWallThicknessMm"], 0.6, delta=0.05)

    # ── Typed features (vendor CAM plan, CAM-1a) ──
    def test_typed_features_on_a_drilled_block(self):
        part = (
            cq.Workplane("XY").box(60, 40, 15).faces(">Z").workplane()
            .pushPoints([(-15, 0)]).cboreHole(5, 9, 4)
            .faces(">Z").workplane().pushPoints([(0, 0)]).cskHole(5, 10, 90)
            .faces(">Z").workplane().pushPoints([(15, 0)]).hole(4, 8)
        )
        feats = cnc_analysis.analyze_cnc_workplane(part)["featuresV2"]
        by_type = {f["type"]: f for f in feats}
        self.assertEqual([f["id"] for f in feats], [f"F{i}" for i in range(len(feats))])
        self.assertEqual(sorted(f["direction"] for f in feats if f["type"] == "FACE"), ["+Z", "-Z"])
        self.assertEqual(len(by_type["OUTER_PROFILE"]["faces"]), 4)
        cbore = by_type["HOLE_CBORE"]
        self.assertEqual(cbore["direction"], "+Z")
        self.assertEqual(
            {k: cbore["dims"][k] for k in ("diameterMm", "cboreDiameterMm", "cboreDepthMm", "depthMm")},
            {"diameterMm": 5.0, "cboreDiameterMm": 9.0, "cboreDepthMm": 4.0, "depthMm": 15.0},
        )
        csink = by_type["HOLE_CSINK"]
        self.assertAlmostEqual(csink["dims"]["csinkDiameterMm"], 10.0, places=2)
        self.assertAlmostEqual(csink["dims"]["depthMm"], 15.0, places=2)
        self.assertEqual(len(csink["faces"]), 2)  # the bore and the cone
        self.assertEqual(by_type["HOLE_STD"]["dims"], {"diameterMm": 4.0, "through": False, "depthMm": 8.0})
        self.assertEqual(by_type["HOLE_STD"]["direction"], "+Z")

    def test_counterbore_from_the_bottom_points_down(self):
        part = cq.Workplane("XY").box(40, 40, 12).faces("<Z").workplane().cboreHole(4, 8, 3)
        feats = cnc_analysis.analyze_cnc_workplane(part)["featuresV2"]
        cbore = [f for f in feats if f["type"] == "HOLE_CBORE"]
        self.assertEqual(len(cbore), 1)
        self.assertEqual(cbore[0]["direction"], "-Z")

    def test_through_hole_and_pocket_are_not_profile(self):
        pocket = cq.Workplane("XY").box(40, 20, 10).edges("|Z").fillet(3).translate((0, 0, 5))
        part = cq.Workplane("XY").box(100, 60, 20).faces(">Z").workplane().hole(6).cut(pocket)
        feats = cnc_analysis.analyze_cnc_workplane(part)["featuresV2"]
        types = [f["type"] for f in feats]
        self.assertIn("HOLE_THROUGH", types)
        self.assertEqual(len(next(f for f in feats if f["type"] == "OUTER_PROFILE")["faces"]), 4)

    # ── Pockets (vendor CAM plan, CAM-1b) ──
    def _pockets(self, part):
        kinds = ("POCKET_STD", "POCKET_STEPPED", "POCKET_THROUGH", "SLOT", "SHOULDER")
        return [f for f in cnc_analysis.analyze_cnc_workplane(part)["featuresV2"] if f["type"] in kinds]

    def test_pocket_kinds(self):
        block = lambda: cq.Workplane("XY").box(80, 60, 20)
        cases = {
            "POCKET_STD": block().faces(">Z").workplane().rect(30, 20).cutBlind(-8),
            "POCKET_STEPPED": block().faces(">Z").workplane().rect(40, 30).cutBlind(-5)
                .faces(">Z").workplane().rect(20, 14).cutBlind(-10),
            "POCKET_THROUGH": block().faces(">Z").workplane().rect(30, 20).cutThruAll(),
            "SLOT": block().cut(cq.Workplane("XY").box(10, 80, 6).translate((0, 0, 7))),
            "SHOULDER": block().cut(cq.Workplane("XY").box(20, 80, 6).translate((30, 0, 7))),
        }
        depth = {"POCKET_STD": 8, "POCKET_STEPPED": 10, "POCKET_THROUGH": 20, "SLOT": 6, "SHOULDER": 6}
        for kind, part in cases.items():
            with self.subTest(kind):
                found = self._pockets(part)
                self.assertEqual([f["type"] for f in found], [kind])
                self.assertEqual(found[0]["direction"], "+Z")
                self.assertAlmostEqual(found[0]["dims"]["depthMm"], depth[kind], places=2)
        stepped = self._pockets(cases["POCKET_STEPPED"])[0]["dims"]
        self.assertEqual(stepped["levels"], 2)
        self.assertAlmostEqual(stepped["widthMm"], 14.0, places=2)
        self.assertAlmostEqual(self._pockets(cases["SLOT"])[0]["dims"]["widthMm"], 10.0, places=2)

    def test_recess_under_a_web_is_cut_from_its_open_side(self):
        # A 12 × 8 tunnel straight through along X: its floor faces +Z but the
        # top of the block covers it, so a 3-axis tool reaches it only from ±X
        part = cq.Workplane("XY").box(30, 60, 20).cut(cq.Workplane("XY").box(40, 12, 8))
        found = self._pockets(part)
        self.assertEqual(len(found), 1, found)
        self.assertIn(found[0]["direction"], ("+X", "-X"))
        self.assertEqual(found[0]["type"], "POCKET_THROUGH")
        self.assertAlmostEqual(found[0]["dims"]["depthMm"], 30.0, places=2)
        # An open-topped pocket keeps its own side
        open_top = cq.Workplane("XY").box(80, 60, 20).faces(">Z").workplane().rect(30, 20).cutBlind(-8)
        self.assertEqual(self._pockets(open_top)[0]["direction"], "+Z")

    def test_recess_no_3_axis_side_reaches_is_flagged(self):
        # A hollow block, reached only through a 10 × 10 window top to bottom: every
        # side has a cavity face looking away from it
        part = (cq.Workplane("XY").box(40, 40, 40).cut(cq.Workplane("XY").box(30, 30, 30))
                .cut(cq.Workplane("XY").box(10, 10, 60)))
        hidden = [f for f in self._pockets(part) if f["dims"].get("unreachable3Axis")]
        self.assertTrue(hidden, self._pockets(part))
        # … with the tilted directions (3+2) that reach it, each with points to cut
        tilts = hidden[0]["geometry"].get("tilts")
        self.assertTrue(tilts)
        for t in tilts:
            self.assertAlmostEqual(sum(c * c for c in t["dir"]), 1.0, places=3)
            self.assertTrue(t["pts"] and len(t["pts"]) % 3 == 0)
        # An ordinary pocket is never flagged
        open_top = cq.Workplane("XY").box(80, 60, 20).faces(">Z").workplane().rect(30, 20).cutBlind(-8)
        self.assertNotIn("unreachable3Axis", self._pockets(open_top)[0]["dims"])

    def test_filleted_pocket_with_hole_and_hole_bottom(self):
        pocket = cq.Workplane("XY").box(40, 20, 10).edges("|Z").fillet(3).translate((0, 0, 5))
        part = cq.Workplane("XY").box(80, 60, 20).cut(pocket).faces(">Z").workplane().pushPoints([(30, 20)]).hole(5, 6)
        feats = cnc_analysis.analyze_cnc_workplane(part)["featuresV2"]
        pk = next(f for f in feats if f["type"] == "POCKET_STD")
        self.assertAlmostEqual(pk["dims"]["cornerRadiusMm"], 3.0, places=2)
        self.assertEqual(len(pk["faces"]), 9)  # floor, 4 walls, 4 corner fillets
        hole = next(f for f in feats if f["type"] == "HOLE_STD")
        self.assertEqual(len(hole["faces"]), 2)  # its flat bottom joins the hole, not a pocket

    def test_l_shaped_outline_is_not_a_pocket(self):
        part = cq.Workplane("XY").polyline([(0, 0), (80, 0), (80, 30), (40, 30), (40, 60), (0, 60)]).close().extrude(20)
        self.assertEqual(self._pockets(part), [])
        outline = next(f for f in cnc_analysis.analyze_cnc_workplane(part)["featuresV2"] if f["type"] == "OUTER_PROFILE")
        self.assertEqual(len(outline["faces"]), 6)

    def test_narrow_deep_slot_warns(self):
        part = cq.Workplane("XY").box(40, 40, 20).cut(cq.Workplane("XY").box(2, 50, 12).translate((0, 0, 4)))
        codes = [i["code"] for i in cnc_analysis.analyze_cnc_workplane(part)["dfm"]]
        self.assertIn("NARROW_SLOT", codes)
        self.assertIn("DEEP_POCKET", codes)

    # ── Path geometry (vendor CAM plan, CAM-5a) ──
    def test_path_geometry_on_features(self):
        part = (
            cq.Workplane("XY").box(60, 40, 15).faces(">Z").workplane()
            .pushPoints([(0, 0)]).cskHole(5, 10, 90)
        )
        part = part.cut(cq.Workplane("XY").box(24, 8, 5).edges("|Z").fillet(2).translate((-10, -13, 5)))
        part = part.cut(cq.Workplane("XY").box(10, 10, 20).translate((18, 12, 0)))
        feats = {f["type"]: f for f in cnc_analysis.analyze_cnc_workplane(part)["featuresV2"]}
        self.assertEqual(feats["FACE"]["geometry"]["box"], [-30.0, -20.0, -7.5, 30.0, 20.0, 7.5])
        prof = feats["OUTER_PROFILE"]["geometry"]["loops"]
        self.assertEqual(len(prof), 1)
        self.assertEqual(len(prof[0]["pts"]) // 3, 4)  # the rectangle, without the pockets
        pocket = feats["POCKET_STD"]["geometry"]
        self.assertAlmostEqual(pocket["top"], 7.5, places=3)
        pts = pocket["loops"][0]["pts"]
        self.assertTrue(all(abs(z - 2.5) < 1e-6 for z in pts[2::3]))  # the floor's outline
        self.assertTrue(len(pts) // 3 > 8)  # rounded corners are followed
        through = feats["POCKET_THROUGH"]["geometry"]["loops"][0]["pts"]
        xs, ys = through[0::3], through[1::3]
        self.assertEqual((min(xs), max(xs), min(ys), max(ys)), (13.0, 23.0, 7.0, 17.0))
        csk = feats["HOLE_CSINK"]["geometry"]
        self.assertEqual(csk["entry"], [0.0, 0.0, 7.5])  # top of the countersink, not of the bore
        self.assertEqual(csk["axis"], [0.0, 0.0, -1.0])

    # ── DFM v2: material around holes (vendor CAM plan, CAM-2) ──
    def _issues(self, part, code):
        return [i for i in cnc_analysis.analyze_cnc_workplane(part)["dfm"] if i["code"] == code]

    def test_close_holes_flag_proximity_once(self):
        # Ø2.5 holes 3.5 mm apart: 1.0 mm wall, limit 1.25 (0.5 × Ø2.5) → warning
        part = cq.Workplane("XY").box(40, 40, 10).faces(">Z").workplane().pushPoints([(-1.75, 0), (1.75, 0)]).hole(2.5)
        found = self._issues(part, "HOLE_PROXIMITY")
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0]["severity"], "warning")
        self.assertIn("is 1.00 mm", found[0]["message"])
        self.assertEqual(len(found[0]["faces"]), 2)

    def test_nearly_touching_holes_are_an_error(self):
        # Ø4 holes with a 0.6 mm wall: under 0.25 × Ø4 = 1.0
        part = cq.Workplane("XY").box(40, 40, 10).faces(">Z").workplane().pushPoints([(-2.3, 0), (2.3, 0)]).hole(4)
        self.assertEqual(self._issues(part, "HOLE_PROXIMITY")[0]["severity"], "error")

    def test_hole_near_edge(self):
        # Ø4 hole centred 2.8 mm from the edge: 0.8 mm wall, limit 2.0
        part = cq.Workplane("XY").box(40, 40, 10).faces(">Z").workplane().center(20 - 2.8, 0).hole(4)
        found = self._issues(part, "HOLE_EDGE")
        self.assertEqual(len(found), 1)
        self.assertIn("0.80 mm", found[0]["message"])
        self.assertEqual(len(found[0]["faces"]), 2)  # the hole and the outside face

    def test_well_spaced_holes_and_cross_holes_are_clean(self):
        spaced = cq.Workplane("XY").box(60, 40, 10).faces(">Z").workplane().pushPoints([(-10, 0), (10, 0)]).hole(5)
        cross = (
            cq.Workplane("XY").box(40, 40, 20)
            .faces(">Z").workplane().hole(6)
            .faces(">X").workplane().hole(6)
        )
        for part in (spaced, cross):
            codes = [i["code"] for i in cnc_analysis.analyze_cnc_workplane(part)["dfm"]]
            self.assertNotIn("HOLE_PROXIMITY", codes)
            self.assertNotIn("HOLE_EDGE", codes)


if __name__ == "__main__":
    unittest.main()
