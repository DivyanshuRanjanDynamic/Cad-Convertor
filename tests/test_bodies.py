"""Multi-body STEP files list each body, located in the STL (P6 follow-up)."""
import base64
import os
import sys
import tempfile

import cadquery as cq

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from main import _convert_step_to_stl  # noqa: E402


def _step_bytes(workplane) -> bytes:
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "part.step")
        cq.exporters.export(workplane, path)
        with open(path, "rb") as f:
            return f.read()


def test_single_body_lists_no_bodies():
    result = _convert_step_to_stl(_step_bytes(cq.Workplane("XY").box(10, 10, 10)))
    assert result["bodies"] == []


def test_each_body_gets_size_and_its_triangle_run():
    plate = cq.Workplane("XY").box(40, 20, 3).val()
    pin = cq.Workplane("XY").cylinder(12, 2).translate((60, 0, 0)).val()
    block = cq.Workplane("XY").box(8, 8, 8).translate((0, 50, 0)).val()
    assembly = cq.Workplane("XY").newObject([cq.Compound.makeCompound([plate, pin, block])])

    result = _convert_step_to_stl(_step_bytes(assembly))
    bodies = result["bodies"]
    assert len(bodies) == 3
    assert sorted(round(b["volumeMm3"]) for b in bodies) == sorted([2400, round(3.14159 * 4 * 12), 512])
    assert {tuple(sorted(b["boundingBox"].values())) for b in bodies} >= {(3.0, 20.0, 40.0), (8.0, 8.0, 8.0)}
    # Runs are back to back and cover the whole STL
    assert bodies[0]["triangleStart"] == 0
    for a, b in zip(bodies, bodies[1:]):
        assert b["triangleStart"] == a["triangleStart"] + a["triangleCount"]
    assert sum(b["triangleCount"] for b in bodies) == result["triangleCount"]
    assert len(base64.b64decode(result["stl"])) > 0
