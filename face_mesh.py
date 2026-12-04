"""Face-tagged mesh for the 3D viewer (phase 5, P5-01).

Each CAD face is tessellated on its own, so every triangle knows the face it came
from. Faces are numbered 0..F-1 in the order of OCCT's
``TopExp.MapShapes(shape, FACE)`` on the WHOLE imported shape; the analysis uses
the same numbering (``whole_shape`` + ``face_index_map``), so an issue's face list
points at the right triangles.

Binary layout (little-endian), version 1:

    0   4 bytes  magic  b"MHFM"
    4   uint32   version (1)
    8   uint32   V  vertex count
    12  uint32   T  triangle count
    16  uint32   F  face count
    20  float32  positions[3V]        (mm)
        uint32   indices[3T]          (into positions; counter-clockwise outward)
        uint32   faceRanges[2F]       (first triangle, triangle count) per face
        uint8    faceTypes[F]         (FACE_TYPES), then zero padding to 4 bytes

A face's vertices are not shared with its neighbours, so edges stay crisp.
"""

from __future__ import annotations

import base64
import gzip
import os
import struct
import time
import traceback
from array import array
from typing import Any, Dict, List, Optional

import cadquery as cq
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import (
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_IndexedMapOfShape

MAGIC = b"MHFM"
VERSION = 1
FACE_TYPES = ["plane", "cylinder", "cone", "sphere", "torus", "other"]
MAX_TRIANGLES = 400_000
MAX_COARSENINGS = 3
LINEAR_TOLERANCE = float(os.getenv("CAD_LINEAR_TOLERANCE", "0.1"))
ANGULAR_TOLERANCE = float(os.getenv("CAD_ANGULAR_TOLERANCE", "0.5"))

_SURFACE_TYPE = {
    GeomAbs_Plane: 0,
    GeomAbs_Cylinder: 1,
    GeomAbs_Cone: 2,
    GeomAbs_Sphere: 3,
    GeomAbs_Torus: 4,
}


def whole_shape(workplane: cq.Workplane):
    """The imported shape as one TopoDS_Shape: the numbering every face id uses."""
    vals = [v for v in workplane.vals() if isinstance(v, cq.Shape)]
    if not vals:
        raise ValueError("STEP file has no shapes.")
    if len(vals) == 1:
        return vals[0].wrapped
    return cq.Compound.makeCompound(vals).wrapped


def face_index_map(shape) -> TopTools_IndexedMapOfShape:
    """OCCT's indexed face map; face id = map index - 1."""
    face_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, face_map)
    return face_map


def face_id(face_map: TopTools_IndexedMapOfShape, face) -> Optional[int]:
    """The whole-shape id of a face found elsewhere (e.g. in one solid), or None."""
    i = face_map.FindIndex(face)
    return i - 1 if i > 0 else None


def _face_type(face) -> int:
    try:
        return _SURFACE_TYPE.get(BRepAdaptor_Surface(face).GetType(), 5)
    except Exception:  # pragma: no cover - defensive against odd surfaces
        return 5


def _tessellate(shape, face_map, linear: float, angular: float) -> Dict[str, Any]:
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, linear, False, angular, True)

    positions = array("f")
    indices = array("I")
    ranges = array("I")
    types = bytearray()
    empty: List[int] = []

    for i in range(1, face_map.Extent() + 1):
        face = TopoDS.Face_s(face_map.FindKey(i))
        types.append(_face_type(face))
        first = len(indices) // 3
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None or tri.NbTriangles() == 0:
            empty.append(i - 1)
            ranges.extend((first, 0))
            continue
        trsf = loc.Transformation()
        identity = loc.IsIdentity()
        base = len(positions) // 3
        for n in range(1, tri.NbNodes() + 1):
            p = tri.Node(n)
            if not identity:
                p = p.Transformed(trsf)
            positions.extend((p.X(), p.Y(), p.Z()))
        reversed_ = face.Orientation() == TopAbs_REVERSED
        for t in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(t).Get()
            if reversed_:
                b, c = c, b
            indices.extend((base + a - 1, base + b - 1, base + c - 1))
        ranges.extend((first, len(indices) // 3 - first))

    return {"positions": positions, "indices": indices, "ranges": ranges, "types": types, "empty": empty}


def build_face_mesh(shape, linear: float = 0.1, angular: float = 0.5) -> Dict[str, Any]:
    """Tessellate ``shape`` face by face. Coarsens past MAX_TRIANGLES.

    Returns {"data": bytes, "triangles", "vertices", "faces", "emptyFaces",
    "linearTolerance", "overCap", "ms"}.
    """
    t0 = time.perf_counter()
    face_map = face_index_map(shape)
    mesh = _tessellate(shape, face_map, linear, angular)
    tries = 0
    while len(mesh["indices"]) // 3 > MAX_TRIANGLES and tries < MAX_COARSENINGS:
        tries += 1
        # Curved faces gain triangles roughly as 1/sqrt(deflection): jump straight
        # to a tolerance that should fit, instead of creeping up by halves
        over = (len(mesh["indices"]) // 3) / MAX_TRIANGLES
        linear *= min(max(over * over * 1.2, 2.0), 16.0)
        angular = min(angular * 1.5, 1.0)
        mesh = _tessellate(shape, face_map, linear, angular)

    v = len(mesh["positions"]) // 3
    t = len(mesh["indices"]) // 3
    f = face_map.Extent()
    pad = (-f) % 4
    data = b"".join(
        [
            MAGIC,
            struct.pack("<IIII", VERSION, v, t, f),
            mesh["positions"].tobytes(),
            mesh["indices"].tobytes(),
            mesh["ranges"].tobytes(),
            bytes(mesh["types"]),
            b"\0" * pad,
        ]
    )
    return {
        "data": data,
        "vertices": v,
        "triangles": t,
        "faces": f,
        "emptyFaces": mesh["empty"],
        "linearTolerance": linear,
        # Still too big after coarsening: the viewer shows it without Features/DFM
        "overCap": t > MAX_TRIANGLES,
        "ms": int((time.perf_counter() - t0) * 1000),
    }


def read_face_mesh(data: bytes) -> Dict[str, Any]:
    """Decode the binary (tests and tools)."""
    if data[:4] != MAGIC:
        raise ValueError("Not a face mesh.")
    version, v, t, f = struct.unpack_from("<IIII", data, 4)
    if version != VERSION:
        raise ValueError(f"Unknown face mesh version {version}.")
    off = 20
    positions = array("f")
    positions.frombytes(data[off : off + 12 * v])
    off += 12 * v
    indices = array("I")
    indices.frombytes(data[off : off + 12 * t])
    off += 12 * t
    ranges = array("I")
    ranges.frombytes(data[off : off + 8 * f])
    off += 8 * f
    types = list(data[off : off + f])
    return {"positions": positions, "indices": indices, "ranges": ranges, "types": types}


def mesh_payload(workplane: cq.Workplane) -> Optional[Dict[str, Any]]:
    """The face mesh for an analysis response (P5-03): gzipped, base64, with its
    counts. None if it can't be made: the analysis never fails because of it."""
    try:
        r = build_face_mesh(whole_shape(workplane), LINEAR_TOLERANCE, ANGULAR_TOLERANCE)
        return {
            "format": "mhfm-1",
            "gzipBase64": base64.b64encode(gzip.compress(r["data"], 6)).decode("ascii"),
            "triangles": r["triangles"],
            "faces": r["faces"],
            "overCap": r["overCap"],
        }
    except Exception as exc:  # pragma: no cover - logged, analysis goes on
        print(f"[face-mesh] failed: {exc}")
        traceback.print_exc()
        return None
