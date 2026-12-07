"""Split a multi-body STEP file into one STEP per distinct body.

An assembly (or a multi-body part) is made as separate parts, so each distinct
body becomes its own STEP file the web app can add, analyse and price as a part.
Identical bodies (same size within 0.1 mm, volume within 0.5%) are one file with
a count, so a design with four identical brackets gives one bracket x 4.
"""
import base64
import os
import tempfile
import time
from typing import Any, Dict, List

import cadquery as cq

# More distinct parts than this is better split in CAD than in a browser wizard
MAX_SPLIT_PARTS = 20


def _size(solid) -> List[float]:
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box

    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(solid.wrapped, box, False, False)
    x0, y0, z0, x1, y1, z1 = box.Get()
    return [round(x1 - x0, 3), round(y1 - y0, 3), round(z1 - z0, 3)]


def _same_shape(a: Dict[str, Any], b: Dict[str, Any]) -> bool:
    if any(abs(p - q) > 0.1 for p, q in zip(sorted(a["size"]), sorted(b["size"]))):
        return False
    big = max(a["volume"], b["volume"])
    return big == 0 or abs(a["volume"] - b["volume"]) / big <= 0.005


def _step_of(solid) -> bytes:
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "part.step")
        cq.exporters.export(cq.Workplane("XY").newObject([solid]), path)
        with open(path, "rb") as f:
            return f.read()


def split_step(step_bytes: bytes) -> Dict[str, Any]:
    """Distinct bodies, largest first: each with its count, size, volume and STEP (base64).

    Raises ValueError for an unreadable file, a single body (nothing to split) or
    more than MAX_SPLIT_PARTS distinct bodies.
    """
    t0 = time.perf_counter()
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
        f.write(step_bytes)
        path = f.name
    try:
        shape = cq.importers.importStep(path)
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass
    if shape is None or shape.val() is None:
        raise ValueError("STEP file could not be parsed. Ensure it is a valid AP214/AP242 file.")

    solids = shape.solids().vals()
    if len(solids) < 2:
        raise ValueError("This file has only one part, so there is nothing to split.")

    groups: List[Dict[str, Any]] = []
    for solid in solids:
        body = {"solid": solid, "size": _size(solid), "volume": solid.Volume()}
        match = next((g for g in groups if _same_shape(g, body)), None)
        if match:
            match["count"] += 1
        else:
            groups.append({**body, "count": 1})
    if len(groups) > MAX_SPLIT_PARTS:
        raise ValueError(
            f"This design has {len(groups)} different parts. Split it into files of up to "
            f"{MAX_SPLIT_PARTS} parts in your CAD software."
        )

    groups.sort(key=lambda g: -g["volume"])
    parts = [
        {
            "count": g["count"],
            "boundingBox": dict(zip(("x", "y", "z"), g["size"])),
            "volumeMm3": round(g["volume"], 1),
            "step": base64.b64encode(_step_of(g["solid"])).decode("ascii"),
        }
        for g in groups
    ]
    return {
        "bodyCount": len(solids),
        "parts": parts,
        "analysisMs": int((time.perf_counter() - t0) * 1000),
    }
