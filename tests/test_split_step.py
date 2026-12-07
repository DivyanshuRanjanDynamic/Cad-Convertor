"""A multi-body STEP splits into one STEP per distinct body, identical ones counted."""
import base64
import os
import sys
import tempfile

import cadquery as cq
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from split_step import split_step  # noqa: E402


def _step_bytes(solids) -> bytes:
    wp = cq.Workplane("XY").newObject([cq.Compound.makeCompound(solids)])
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "design.step")
        cq.exporters.export(wp, path)
        with open(path, "rb") as f:
            return f.read()


def _solids_in(step_b64: str):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "p.step")
        with open(path, "wb") as f:
            f.write(base64.b64decode(step_b64))
        return cq.importers.importStep(path).solids().vals()


def test_identical_bodies_become_one_part_with_a_count():
    plate = cq.Workplane("XY").box(40, 20, 3).val()
    pins = [cq.Workplane("XY").cylinder(12, 2).translate((60 + 10 * i, 0, 0)).val() for i in range(3)]
    result = split_step(_step_bytes([plate, *pins]))

    assert result["bodyCount"] == 4
    assert [p["count"] for p in result["parts"]] == [1, 3]  # largest first
    assert sorted(result["parts"][0]["boundingBox"].values()) == [3.0, 20.0, 40.0]
    for part in result["parts"]:
        solids = _solids_in(part["step"])
        assert len(solids) == 1
        assert abs(solids[0].Volume() - part["volumeMm3"]) < 1


def test_single_body_is_refused():
    with pytest.raises(ValueError, match="only one part"):
        split_step(_step_bytes([cq.Workplane("XY").box(5, 5, 5).val()]))
