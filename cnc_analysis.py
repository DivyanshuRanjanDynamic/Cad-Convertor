"""
MechHub CNC geometry extraction — OpenCASCADE side of /analyze-cnc.

Reads a STEP solid and measures the facts the costing model needs:
  • volume, surface area, bounding box
  • per-face sample points and which of the six 3-axis approach directions
    can reach them (ray-cast against the solid itself)
  • drilled holes (concave full cylinders, merged across split faces)
  • minimum internal radius, minimum wall thickness, concave plane/plane edges
  • rotational symmetry about the best candidate axis (turning detection)

Everything returned is plain data; `cnc_model.build_cnc_report` does the rest.
"""

import math
import os
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.BRepGProp import BRepGProp_Face
from OCP.GeomAbs import (
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_SurfaceOfRevolution,
    GeomAbs_Torus,
)
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_REVERSED
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Shape
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape
from OCP.gp import gp_Ax3, gp_Dir, gp_Lin, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec

import cnc_model
import face_mesh

Vec3 = Tuple[float, float, float]

RAY_OFFSET_MM = 0.02          # start rays just off the surface to avoid self-hits
WALL_COS_TOL = 0.05           # |n·d| below this → the face is a wall for direction d
FLOOR_COS = 0.7               # n·d above this → the tool's end faces it (a floor)
MAX_SIDE_MILL_DEPTH_MM = 50.0 # walls deeper than a standard 3×D flute can't be side-milled
AXIS_TOL_MM = 0.05            # coaxiality tolerance
PARALLEL_COS = 0.999
FULL_CIRCLE_SHARE = 0.98      # merged concave cylinders spanning ≥ this × 2π are holes
LARGE_FACE_SHARE = 0.05       # faces above this share of total area get 3 samples
MAX_SAMPLED_FACES = 2500      # beyond this, 1 sample per face to keep latency bounded

UV_CANDIDATES = [
    (0.5, 0.5), (0.25, 0.25), (0.75, 0.75), (0.25, 0.75), (0.75, 0.25),
    (0.5, 0.15), (0.5, 0.85), (0.15, 0.5), (0.85, 0.5),
    (0.1, 0.1), (0.9, 0.9), (0.1, 0.9), (0.9, 0.1),
]


# ── Small vector helpers (plain tuples keep the model code kernel-free) ───────

def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add_scaled(a: Vec3, b: Vec3, s: float) -> Vec3:
    return (a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s)


def _norm(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def _unit(a: Vec3) -> Optional[Vec3]:
    n = _norm(a)
    if n < 1e-12:
        return None
    return (a[0] / n, a[1] / n, a[2] / n)


def _pnt(p) -> Vec3:
    return (p.X(), p.Y(), p.Z())


def _dist_point_to_line(p: Vec3, origin: Vec3, axis: Vec3) -> float:
    d = _sub(p, origin)
    along = _dot(d, axis)
    return _norm(_add_scaled(d, axis, -along))


def _direction_label(n: Vec3) -> Optional[str]:
    for name, d in cnc_model.DIRECTIONS.items():
        if _dot(n, d) > PARALLEL_COS:
            return name
    return None


# ── Ray casting ───────────────────────────────────────────────────────────────

class _RayCaster:
    def __init__(self, solid_wrapped):
        self._inter = IntCurvesFace_ShapeIntersector()
        self._inter.Load(solid_wrapped, 1e-4)

    def first_hit(
        self, origin: Vec3, direction: Vec3, max_dist: float = 1e9
    ) -> Optional[Tuple[float, Any, float, float]]:
        """(distance, face, u, v) of the nearest intersection within max_dist, or None."""
        self._inter.Perform(gp_Lin(gp_Pnt(*origin), gp_Dir(*direction)), 1e-6, max_dist)
        if not self._inter.IsDone() or self._inter.NbPnt() == 0:
            return None
        best = None
        for i in range(1, self._inter.NbPnt() + 1):
            w = self._inter.WParameter(i)
            if best is None or w < best[0]:
                best = (w, self._inter.Face(i), self._inter.UParameter(i), self._inter.VParameter(i))
        return best

    def is_clear(self, origin: Vec3, direction: Vec3) -> bool:
        return self.first_hit(origin, direction) is None


# ── Face sampling ─────────────────────────────────────────────────────────────

def _face_normal_at(face_wrapped, u: float, v: float) -> Tuple[Optional[Vec3], Optional[Vec3]]:
    """Point and orientation-aware outward unit normal at (u, v)."""
    p = gp_Pnt()
    n = gp_Vec()
    BRepGProp_Face(face_wrapped).Normal(u, v, p, n)
    return _pnt(p), _unit((n.X(), n.Y(), n.Z()))


def _sample_face(face_wrapped, count: int) -> List[Tuple[Vec3, Vec3]]:
    """Up to `count` (point, outward normal) pairs lying inside the trimmed face."""
    u0, u1, v0, v1 = cq.Face(face_wrapped)._uvBounds()
    samples: List[Tuple[Vec3, Vec3]] = []
    for fu, fv in UV_CANDIDATES:
        u = u0 + fu * (u1 - u0)
        v = v0 + fv * (v1 - v0)
        state = BRepClass_FaceClassifier(face_wrapped, gp_Pnt2d(u, v), 1e-7).State()
        if state != TopAbs_IN:
            continue
        p, n = _face_normal_at(face_wrapped, u, v)
        if n is None:
            continue
        samples.append((p, n))
        if len(samples) >= count:
            break
    return samples


# ── Analytic surface descriptors ──────────────────────────────────────────────

def _surface_info(face_wrapped) -> Dict[str, Any]:
    adaptor = BRepAdaptor_Surface(face_wrapped)
    stype = adaptor.GetType()
    info: Dict[str, Any] = {"type": "other"}
    if stype == GeomAbs_Plane:
        ax = adaptor.Plane().Axis()
        info = {"type": "plane", "dir": _pnt(ax.Direction())}
    elif stype == GeomAbs_Cylinder:
        cyl = adaptor.Cylinder()
        ax = cyl.Axis()
        u0, u1, _, _ = cq.Face(face_wrapped)._uvBounds()
        info = {
            "type": "cylinder",
            "origin": _pnt(ax.Location()),
            "dir": _pnt(ax.Direction()),
            "radius": cyl.Radius(),
            "span": abs(u1 - u0),
        }
    elif stype == GeomAbs_Cone:
        ax = adaptor.Cone().Axis()
        info = {"type": "cone", "origin": _pnt(ax.Location()), "dir": _pnt(ax.Direction())}
    elif stype == GeomAbs_Torus:
        ax = adaptor.Torus().Axis()
        info = {"type": "torus", "origin": _pnt(ax.Location()), "dir": _pnt(ax.Direction())}
    elif stype == GeomAbs_Sphere:
        info = {"type": "sphere", "origin": _pnt(adaptor.Sphere().Location())}
    elif stype == GeomAbs_SurfaceOfRevolution:
        ax = adaptor.AxeOfRevolution()
        info = {"type": "revolution", "origin": _pnt(ax.Location()), "dir": _pnt(ax.Direction())}
    return info


def _is_coaxial(info: Dict[str, Any], origin: Vec3, axis: Vec3) -> bool:
    if "dir" not in info or "origin" not in info:
        return False
    if abs(_dot(info["dir"], axis)) < PARALLEL_COS:
        return False
    return _dist_point_to_line(info["origin"], origin, axis) < AXIS_TOL_MM


def _edges_of(face_wrapped) -> List[Any]:
    return [e.wrapped for e in cq.Face(face_wrapped).Edges()]


def _plane_is_revolved(face_wrapped, origin: Vec3, axis: Vec3) -> bool:
    """A planar face perpendicular to the axis is lathe-made only if every
    boundary edge is a circle centred on that axis (discs and annuli)."""
    for edge in _edges_of(face_wrapped):
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() != GeomAbs_Circle:
            return False
        circ_axis = curve.Circle().Axis()
        if abs(_dot(_pnt(circ_axis.Direction()), axis)) < PARALLEL_COS:
            return False
        if _dist_point_to_line(_pnt(circ_axis.Location()), origin, axis) > AXIS_TOL_MM:
            return False
    return True


# ── Feature detection ─────────────────────────────────────────────────────────

def _concave_cylinder(face_wrapped, info: Dict[str, Any], samples: List[Tuple[Vec3, Vec3]]) -> bool:
    """Outward normal pointing toward the axis → material surrounds it (hole/fillet)."""
    if not samples:
        return False
    p, n = samples[0]
    d = _sub(p, info["origin"])
    radial = _add_scaled(d, info["dir"], -_dot(d, info["dir"]))
    return _dot(n, radial) < 0


def _axial_extent(face_wrapped, origin: Vec3, axis: Vec3) -> Tuple[float, float]:
    ts = []
    for v in cq.Face(face_wrapped).Vertices():
        ts.append(_dot(_sub((v.X, v.Y, v.Z), origin), axis))
    if not ts:
        return (0.0, 0.0)
    return (min(ts), max(ts))


def _detect_holes(
    concave_cyls: List[Tuple[int, Any, Dict[str, Any]]],
    caster: _RayCaster,
) -> Tuple[List[Dict[str, Any]], set, Optional[float], List[Dict[str, Any]]]:
    """Merge split concave cylinders; full circles become holes, partial arcs
    are internal corner radii. Returns (holes, hole face indices, min radius,
    radii). Each hole and radius carries its OCCT faces in "faceShapes"."""
    groups: List[Dict[str, Any]] = []
    for idx, face, info in concave_cyls:
        for g in groups:
            if abs(g["radius"] - info["radius"]) < 1e-3 and _is_coaxial(info, g["origin"], g["dir"]):
                g["members"].append((idx, face))
                g["span"] += info["span"]
                break
        else:
            groups.append({
                "origin": info["origin"],
                "dir": info["dir"],
                "radius": info["radius"],
                "span": info["span"],
                "members": [(idx, face)],
            })

    holes: List[Dict[str, Any]] = []
    radii: List[Dict[str, Any]] = []
    hole_faces = set()
    min_internal_radius: Optional[float] = None
    for g in groups:
        if g["span"] < FULL_CIRCLE_SHARE * 2 * math.pi:
            r = g["radius"]
            min_internal_radius = r if min_internal_radius is None else min(min_internal_radius, r)
            radii.append({"radiusMm": round(r, 3), "faceShapes": [f for _, f in g["members"]]})
            continue

        t_min, t_max = math.inf, -math.inf
        for _, face in g["members"]:
            lo, hi = _axial_extent(face, g["origin"], g["dir"])
            t_min, t_max = min(t_min, lo), max(t_max, hi)
        depth = t_max - t_min
        if depth <= 1e-3:
            continue

        mid = _add_scaled(g["origin"], g["dir"], (t_min + t_max) / 2.0)
        neg = (-g["dir"][0], -g["dir"][1], -g["dir"][2])
        open_pos = caster.is_clear(mid, g["dir"])
        open_neg = caster.is_clear(mid, neg)

        holes.append({
            "diameterMm": round(2 * g["radius"], 3),
            "depthMm": round(depth, 3),
            "through": open_pos and open_neg,
            "axis": _direction_label(g["dir"]) or _direction_label(neg),
            # Side the drill enters from; a through hole prefers the + side
            "openDirection": _direction_label(
                g["dir"] if open_pos and (not open_neg or sum(g["dir"]) > 0) else neg
            ) if (open_pos or open_neg) else None,
            "faceShapes": [f for _, f in g["members"]],
            # Consumed by _measure_hole_walls, then removed
            "_axisLine": (g["origin"], g["dir"], g["radius"], t_min, t_max),
            "_faceIdx": {idx for idx, _ in g["members"]},
        })
        for idx, _ in g["members"]:
            hole_faces.add(idx)
    return holes, hole_faces, min_internal_radius, radii


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _measure_hole_walls(holes: List[Dict[str, Any]], caster: _RayCaster, face_map) -> None:
    """Thinnest material around each hole (DFM v2, CAM-2).

    Hole to hole: exact, from the axes of parallel holes whose depths overlap
    (axis distance minus both radii). Cross holes (non-parallel) are ignored:
    they meet on purpose. Adds "wallToHoleMm" and "wallToHole" (the nearest hole).
    Hole to outside: short rays radially out of the hole wall at a few depths,
    only as far as the DFM limit (0.5 × diameter); adds "wallToEdgeMm" and the
    exit face in "wallToEdgeFaceShapes" only when the wall is thinner than that.
    shortcut: 12 angles × 3 depths per hole can miss an edge wall thinner only
    between samples; add angles if real parts slip through."""
    owner: Dict[int, int] = {}
    for hi, h in enumerate(holes):
        for idx in h["_faceIdx"]:
            owner[idx] = hi

    for hi, h in enumerate(holes):
        origin, axis, radius, t_min, t_max = h["_axisLine"]
        best: Optional[Tuple[float, int]] = None
        for hj, other in enumerate(holes):
            if hj == hi:
                continue
            o2, a2, r2, s_min, s_max = other["_axisLine"]
            if abs(_dot(a2, axis)) < PARALLEL_COS:
                continue
            gap = _dist_point_to_line(o2, origin, axis)
            if gap < AXIS_TOL_MM:
                continue  # coaxial: a counterbore or a stepped bore, not two holes
            ends = [_dot(_sub(_add_scaled(o2, a2, t), origin), axis) for t in (s_min, s_max)]
            if min(max(ends), t_max) - max(min(ends), t_min) <= 0:
                continue  # one above the other: no wall between them
            wall = gap - radius - r2
            if wall > 0 and (best is None or wall < best[0]):
                best = (wall, hj)
        if best:
            h["wallToHoleMm"] = round(best[0], 3)
            h["wallToHole"] = best[1]

        reach = 0.5 * 2 * radius + RAY_OFFSET_MM  # cnc_model.HOLE_WALL_MIN_RATIO × diameter
        ref = min(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), key=lambda e: abs(_dot(e, axis)))
        u = _unit(_cross(axis, ref))
        v = _cross(axis, u)
        best_edge: Optional[Tuple[float, Any]] = None
        for frac in (0.25, 0.5, 0.75):
            centre = _add_scaled(origin, axis, t_min + frac * (t_max - t_min))
            for k in range(12):
                a = 2 * math.pi * k / 12
                radial = (
                    u[0] * math.cos(a) + v[0] * math.sin(a),
                    u[1] * math.cos(a) + v[1] * math.sin(a),
                    u[2] * math.cos(a) + v[2] * math.sin(a),
                )
                start = _add_scaled(centre, radial, radius + RAY_OFFSET_MM)
                hit = caster.first_hit(start, radial, reach)
                if hit is None:
                    continue
                w, hit_face, hu, hv = hit
                if face_map.FindIndex(hit_face) - 1 in owner:
                    continue  # into a hole: measured exactly above
                _, hit_n = _face_normal_at(hit_face, hu, hv)
                if hit_n is None or _dot(hit_n, radial) <= 0:
                    continue  # entered material: the start point was in a void
                wall = w + RAY_OFFSET_MM
                if best_edge is None or wall < best_edge[0]:
                    best_edge = (wall, hit_face)
        if best_edge:
            h["wallToEdgeMm"] = round(best_edge[0], 3)
            h["wallToEdgeFaceShapes"] = [best_edge[1]]


STEP_TOL_MM = 0.05            # coaxial holes/cones whose ends are this close touch
CSINK_RATIO = 1.3             # a coaxial cone this much wider than its hole is a countersink, not a chamfer


def _radial_range(face_wrapped, origin: Vec3, axis: Vec3) -> List[Tuple[float, float]]:
    """(axial position, distance from axis) of each vertex."""
    out = []
    for vx in cq.Face(face_wrapped).Vertices():
        p = (vx.X, vx.Y, vx.Z)
        out.append((_dot(_sub(p, origin), axis), _dist_point_to_line(p, origin, axis)))
    return out


def _hole_features(holes: List[Dict[str, Any]], cones: List[Tuple[int, Any, Dict[str, Any]]]) -> List[Dict[str, Any]]:
    """Group coaxial holes that touch end to end, plus their coaxial cones
    (drill points, chamfers, countersinks), into typed hole features (CAM-1a):
    HOLE_STD / HOLE_THROUGH / HOLE_CBORE / HOLE_CSINK. Uses each hole's
    "_axisLine"; each feature lists its holes (indices) and "faceShapes"."""
    parent = list(range(len(holes)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def coaxial(i: int, j: int) -> bool:
        oi, di, _, _, _ = holes[i]["_axisLine"]
        oj, dj, _, _, _ = holes[j]["_axisLine"]
        return abs(_dot(di, dj)) >= PARALLEL_COS and _dist_point_to_line(oj, oi, di) < AXIS_TOL_MM

    def span(j: int, origin: Vec3, axis: Vec3) -> Tuple[float, float]:
        oj, dj, _, a, b = holes[j]["_axisLine"]
        ends = [_dot(_sub(_add_scaled(oj, dj, t), origin), axis) for t in (a, b)]
        return min(ends), max(ends)

    for i in range(len(holes)):
        o, d, _, _, _ = holes[i]["_axisLine"]
        for j in range(i + 1, len(holes)):
            if not coaxial(i, j):
                continue
            a1, a2 = span(i, o, d)
            b1, b2 = span(j, o, d)
            if abs(a1 - b2) < STEP_TOL_MM or abs(a2 - b1) < STEP_TOL_MM:
                parent[find(j)] = find(i)

    groups: Dict[int, List[int]] = {}
    for i in range(len(holes)):
        groups.setdefault(find(i), []).append(i)

    out: List[Dict[str, Any]] = []
    for members in groups.values():
        members.sort(key=lambda i: holes[i]["diameterMm"])
        small, big = holes[members[0]], holes[members[-1]]
        o, d, r, _, _ = small["_axisLine"]
        lo = min(span(i, o, d)[0] for i in members)
        hi = max(span(i, o, d)[1] for i in members)
        shapes = [f for i in members for f in holes[i]["faceShapes"]]
        neg = (-d[0], -d[1], -d[2])

        def toward(t: float) -> Optional[str]:
            """Direction label pointing from the hole's middle to axial position t."""
            return _direction_label(d if t > (lo + hi) / 2 else neg)

        direction = small.get("openDirection") or small.get("axis")
        if len(members) > 1:
            b1, b2 = span(members[-1], o, d)
            direction = toward((b1 + b2) / 2) or direction  # the counterbore opens on its own side
        csink_d = csink_depth = None
        for _, cone_face, info in cones:
            if not _is_coaxial(info, o, d):
                continue
            pts = _radial_range(cone_face, o, d)
            if not pts or not any(lo - STEP_TOL_MM <= t <= hi + STEP_TOL_MM for t, _ in pts):
                continue
            shapes.append(cone_face)  # drill point, chamfer or countersink: colour it with the hole
            wide = max(rad for _, rad in pts)
            if len(members) == 1 and wide * 2 >= CSINK_RATIO * small["diameterMm"]:
                csink_d = round(2 * wide, 3)
                wide_t = max(pts, key=lambda tr: tr[1])[0]
                direction = toward(wide_t) or direction
                csink_depth = round(max(hi, wide_t) - min(lo, wide_t), 3)  # cylinder + countersink
        dims: Dict[str, Any] = {"diameterMm": small["diameterMm"], "through": bool(small["through"])}
        if len(members) > 1:
            kind = "HOLE_CBORE"
            dims.update(depthMm=round(hi - lo, 3), cboreDiameterMm=big["diameterMm"], cboreDepthMm=big["depthMm"])
        elif csink_d:
            kind = "HOLE_CSINK"
            dims.update(depthMm=csink_depth, csinkDiameterMm=csink_d)
        else:
            kind = "HOLE_THROUGH" if small["through"] else "HOLE_STD"
            dims["depthMm"] = small["depthMm"]
        out.append({
            "type": kind,
            "holes": members,
            "direction": direction,
            "dims": dims,
            "faceShapes": shapes,
        })
    return out


def _detect_turning(
    solid: cq.Solid,
    faces: List[Dict[str, Any]],
    total_area: float,
) -> Optional[Dict[str, Any]]:
    """Find the axis about which most of the surface is revolved."""
    candidates: List[Tuple[Vec3, Vec3, float]] = []
    for f in faces:
        info = f["info"]
        if info["type"] not in ("cylinder", "cone", "torus", "revolution"):
            continue
        for i, (o, d, w) in enumerate(candidates):
            if _is_coaxial(info, o, d):
                candidates[i] = (o, d, w + f["area"])
                break
        else:
            candidates.append((info["origin"], info["dir"], f["area"]))
    if not candidates:
        return None

    candidates.sort(key=lambda c: -c[2])
    best = None
    for origin, axis, _ in candidates[:5]:
        revolved = 0.0
        has_outer = False
        turned: List[int] = []
        for f_idx, f in enumerate(faces):
            info = f["info"]
            if info["type"] == "plane":
                if abs(_dot(info["dir"], axis)) > PARALLEL_COS and _plane_is_revolved(f["face"], origin, axis):
                    revolved += f["area"]
                    turned.append(f_idx)
            elif info["type"] == "sphere":
                if _dist_point_to_line(info["origin"], origin, axis) < AXIS_TOL_MM:
                    revolved += f["area"]
                    turned.append(f_idx)
            elif _is_coaxial(info, origin, axis):
                revolved += f["area"]
                turned.append(f_idx)
                if info["type"] == "cylinder" and not f["concave"]:
                    has_outer = True
        # A lathe needs an outer revolved surface to grip and turn.
        if not has_outer:
            continue
        fraction = revolved / total_area if total_area > 0 else 0.0
        if best is None or fraction > best["fraction"]:
            best = {"fraction": fraction, "origin": origin, "axis": axis, "revolved": revolved, "faces": turned}

    if best is None:
        return None

    # Envelope in the axis frame: radial extent → bar Ø, axial extent → length.
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(gp_Pnt(*best["origin"]), gp_Dir(*best["axis"])))
    local = cq.Shape.cast(BRepBuilderAPI_Transform(solid.wrapped, trsf, True).Shape())
    bb = local.BoundingBox()
    radius = max(abs(bb.xmin), abs(bb.xmax), abs(bb.ymin), abs(bb.ymax))

    return {
        "fraction": best["fraction"],
        "axis": {
            "origin": {"x": round(best["origin"][0], 3), "y": round(best["origin"][1], 3), "z": round(best["origin"][2], 3)},
            "direction": {"x": round(best["axis"][0], 4), "y": round(best["axis"][1], 4), "z": round(best["axis"][2], 4)},
        },
        "maxDiameterMm": round(2 * radius, 3),
        "lengthMm": round(bb.zlen, 3),
        "nonTurnedAreaMm2": round(total_area - best["revolved"], 2),
        "faceIndexes": best["faces"],
    }


def _iter_shape_list(shape_list) -> List[Any]:
    # Newer OCP bindings make TopTools_ListOfShape iterable; 7.5 (cadquery 2.1) does not.
    try:
        return list(shape_list)
    except TypeError:
        from OCP.TopTools import TopTools_ListIteratorOfListOfShape

        out = []
        it = TopTools_ListIteratorOfListOfShape(shape_list)
        while it.More():
            out.append(it.Value())
            it.Next()
        return out


def _concave_plane_edges(shape_wrapped, face_map, faces: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Straight edges where two planar faces meet at an inside (concave) angle."""
    edge_faces = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape_wrapped, TopAbs_EDGE, TopAbs_FACE, edge_faces)
    out: List[Dict[str, Any]] = []
    for i in range(1, edge_faces.Extent() + 1):
        edge = TopoDS.Edge_s(edge_faces.FindKey(i))
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() != GeomAbs_Line:
            continue
        idxs = sorted({face_map.FindIndex(f) - 1 for f in _iter_shape_list(edge_faces.FindFromIndex(i))})
        if len(idxs) != 2:
            continue
        f1, f2 = faces[idxs[0]], faces[idxs[1]]
        if f1["info"]["type"] != "plane" or f2["info"]["type"] != "plane":
            continue
        if not f1["samples"] or not f2["samples"]:
            continue
        n1, n2 = f1["samples"][0][1], f2["samples"][0][1]
        if abs(_dot(n1, n2)) > PARALLEL_COS:
            continue

        u_mid = (curve.FirstParameter() + curve.LastParameter()) / 2.0
        m = _pnt(curve.Value(u_mid))
        t = _pnt(curve.Line().Direction())
        to_c1 = _sub(f1["center"], m)
        d1 = _unit(_add_scaled(to_c1, t, -_dot(to_c1, t)))
        # Face 1 extends to the side face 2 looks at → the corner is inside.
        if d1 is not None and _dot(d1, n2) > 1e-3:
            out.append({"normals": [_direction_label(n1), _direction_label(n2)], "faceIndexes": idxs})
    return out


# ── Path geometry (CAM-5a) ────────────────────────────────────────────────────
# What each feature cuts, without a tool: outline loops and hole axes. The studio
# turns them into toolpaths for the tool a shop's plan picks (lib/cam/paths.ts).
# Loops are flat [x, y, z, …] lists: Firestore stores no arrays inside arrays.

PATH_DEFLECTION_MM = 0.05
MAX_LOOP_POINTS = 400
CHAIN_TOL_MM = 1e-3


def _edge_points(edge) -> List[Vec3]:
    curve = BRepAdaptor_Curve(edge)
    disc = GCPnts_QuasiUniformDeflection(curve, PATH_DEFLECTION_MM)
    if not disc.IsDone() or disc.NbPoints() < 2:
        return [_pnt(curve.Value(curve.FirstParameter())), _pnt(curve.Value(curve.LastParameter()))]
    return [_pnt(disc.Value(i)) for i in range(1, disc.NbPoints() + 1)]


def _flat_loop(points: List[Vec3]) -> Dict[str, List[float]]:
    if len(points) > 1 and _norm(_sub(points[0], points[-1])) < CHAIN_TOL_MM:
        points = points[:-1]
    if len(points) > MAX_LOOP_POINTS:
        step = len(points) / MAX_LOOP_POINTS
        points = [points[int(i * step)] for i in range(MAX_LOOP_POINTS)]
    return {"pts": [round(c, 3) for p in points for c in p]}


def _wire_loop(face_wrapped) -> List[Vec3]:
    """The face's outer boundary as one ordered loop."""
    pts: List[Vec3] = []
    exp = BRepTools_WireExplorer(BRepTools.OuterWire_s(TopoDS.Face_s(face_wrapped)))
    while exp.More():
        e = exp.Current()
        seg = _edge_points(e)
        if e.Orientation() == TopAbs_REVERSED:
            seg.reverse()
        pts.extend(seg if not pts else seg[1:])
        exp.Next()
    return pts


def _section_loops(shape_wrapped, face_map, point: Vec3, d: Vec3, keep: set) -> List[List[Vec3]]:
    """Loops where a plane through `point`, square to `d`, cuts the faces in `keep`."""
    sec = BRepAlgoAPI_Section(shape_wrapped, gp_Pln(gp_Pnt(*point), gp_Dir(*d)), False)
    sec.ComputePCurveOn1(True)
    sec.Approximation(False)
    sec.Build()
    if not sec.IsDone():
        return []
    pieces: List[List[Vec3]] = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        anc = TopoDS_Shape()
        if sec.HasAncestorFaceOn1(edge, anc) and face_map.FindIndex(anc) - 1 in keep:
            pieces.append(_edge_points(edge))
        exp.Next()
    loops: List[List[Vec3]] = []
    while pieces:
        loop = pieces.pop()
        grew = True
        while grew and _norm(_sub(loop[0], loop[-1])) > CHAIN_TOL_MM:
            grew = False
            for k, pc in enumerate(pieces):
                if _norm(_sub(pc[0], loop[-1])) < CHAIN_TOL_MM:
                    loop += pc[1:]
                elif _norm(_sub(pc[-1], loop[-1])) < CHAIN_TOL_MM:
                    loop += pc[-2::-1]
                else:
                    continue
                pieces.pop(k)
                grew = True
                break
        loops.append(loop)
    return loops


# ── Pockets (CAM-1b) ──────────────────────────────────────────────────────────

LEVEL_TOL_MM = 0.01           # floors closer than this along the tool axis are one level


def _face_neighbours(shape_wrapped, face_map, face_count: int) -> List[set]:
    """Face index → indices of the faces sharing an edge with it."""
    # Walks each face's edges: converting OCP's ancestor lists is ~100× slower
    edge_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape_wrapped, TopAbs_EDGE, edge_map)
    by_edge: List[set] = [set() for _ in range(edge_map.Extent())]
    for fi in range(face_count):
        exp = TopExp_Explorer(face_map.FindKey(fi + 1), TopAbs_EDGE)
        while exp.More():
            by_edge[edge_map.FindIndex(exp.Current()) - 1].add(fi)
            exp.Next()
    out: List[set] = [set() for _ in range(face_count)]
    for idxs in by_edge:
        for a in idxs:
            out[a] |= idxs - {a}
    return out


REACH_SHARE = 0.75            # share of a pocket's sample rays that must leave the part
UNREACHABLE_SHARE = 0.25      # best side below this: no 3-axis setup reaches the recess


def _reach_share(comp: Sequence[int], d: Vec3, faces, caster: "_RayCaster") -> float:
    """0 if any face of the group looks away from d (the tool can't get under it), else the
    share of its sample points with a clear line out of the part along d."""
    total = clear = 0
    for i in comp:
        for p, n in faces[i]["samples"]:
            if _dot(n, d) < -WALL_COS_TOL:
                return 0.0
            total += 1
            if caster.is_clear(_add_scaled(p, n, RAY_OFFSET_MM), d):
                clear += 1
    return clear / total if total else 0.0


def _reachable_side(comp, label: str, faces, caster: "_RayCaster", setup_dirs: Sequence[str]) -> Tuple[str, float]:
    """The side to cut a recess from, and the share of it that side reaches: its own if the
    tool can reach it, else the setup side (then any machine side) it is most open to; its
    own when none is open enough."""
    own = _reach_share(comp, cnc_model.DIRECTIONS[label], faces, caster)
    if own >= REACH_SHARE:
        return label, own
    best, best_share = label, own
    others = [sd for sd in setup_dirs if sd != label] + [sd for sd in cnc_model.DIRECTIONS if sd not in setup_dirs and sd != label]
    for sd in others:
        if sd not in cnc_model.DIRECTIONS:
            continue
        share = _reach_share(comp, cnc_model.DIRECTIONS[sd], faces, caster)
        if share > best_share:
            best, best_share = sd, share
    return (best, best_share) if best_share >= REACH_SHARE else (label, best_share)


# 3+2 (indexed 4/5-axis): the six machine sides, the 12 between two of them and the
# 8 between three; enough to show which tilts a recess needs, not a CAM tilt search
_TILTS: List[Vec3] = []
for _x in (-1, 0, 1):
    for _y in (-1, 0, 1):
        for _z in (-1, 0, 1):
            if (_x, _y, _z) != (0, 0, 0):
                _l = math.sqrt(_x * _x + _y * _y + _z * _z)
                _TILTS.append((_x / _l, _y / _l, _z / _l))
MAX_TILTS = 4
TILT_POINTS = 120             # sample points kept per tilt (its region for the toolpath)


def _tilt_plan(comp, faces, caster: "_RayCaster") -> List[Dict[str, Any]]:
    """Fewest tool directions (of _TILTS) that together reach a recess no single 3-axis
    side does: a sample is reached from d when its face doesn't look away from d and
    a ray along d leaves the part. Greedy: the direction reaching most of what's
    left, until 95% is reached, MAX_TILTS are used or no direction adds any.
    Each tilt: its unit direction, the sample points it takes, and its share."""
    samples = [(p, n) for i in comp for p, n in faces[i]["samples"]]
    if not samples:
        return []
    reach: List[set] = []
    for d in _TILTS:
        ok = set()
        for k, (p, n) in enumerate(samples):
            if _dot(n, d) >= -WALL_COS_TOL and caster.is_clear(_add_scaled(p, n, RAY_OFFSET_MM), d):
                ok.add(k)
        reach.append(ok)
    left = set(range(len(samples)))
    tilts: List[Dict[str, Any]] = []
    while left and len(tilts) < MAX_TILTS and len(left) > 0.05 * len(samples):
        j = max(range(len(_TILTS)), key=lambda t: len(reach[t] & left))
        took = reach[j] & left
        if not took:
            break
        left -= took
        pts = [samples[k][0] for k in sorted(took)]
        if len(pts) > TILT_POINTS:
            step = len(pts) / TILT_POINTS
            pts = [pts[int(i * step)] for i in range(TILT_POINTS)]
        tilts.append({
            "dir": [round(c, 4) for c in _TILTS[j]],
            "pts": [round(c, 3) for p in pts for c in p],
            "share": round(len(took) / len(samples), 3),
        })
    return tilts


def _detect_pockets(
    faces: List[Dict[str, Any]],
    neighbours: List[set],
    normal_hits: Dict[int, List[Optional[Tuple[float, int]]]],
    stock_idx: Dict[int, str],
    outer_idx: Dict[str, set],
    setup_dirs: Sequence[str],
    shape_wrapped=None,
    face_map=None,
    caster: Optional["_RayCaster"] = None,
) -> List[Dict[str, Any]]:
    """Recesses milled along one axis: POCKET_STD, POCKET_STEPPED, POCKET_THROUGH,
    SLOT (open to the side, walls on both sides) and SHOULDER (open, no walls).

    Faces left after holes, stock faces and outer walls are joined by shared
    edges; a group counts when it has a floor (flat face square to an axis) or a
    wall (its normal ray meets the part). Fillets and chamfers ride along.
    Floors and through-pocket axes must be setup directions.
    Reach: a pocket is cut from the side its floor faces only if the tool can get
    there: no face of it looks away from the tool (an overhang) and rays from its
    faces along that side leave the part. A floor under a web, say a slot open at
    both ends, is cut from a side it is open to instead, its floor then a wall.
    shortcut: one axis per pocket; pockets on sloped or curved floors are skipped
    (5-axis work), add a type for them if real parts need it."""
    outer_any = set().union(*outer_idx.values())

    def is_floor(i: int) -> Optional[str]:
        """Flat face square to a setup direction, facing it: the tool's end cuts it."""
        f = faces[i]
        if f["info"]["type"] != "plane":
            return None
        label = _direction_label(f["samples"][0][1])
        return label if label in setup_dirs else None

    candidates = {
        i for i in normal_hits if i not in stock_idx and (is_floor(i) or i not in outer_any)
    }

    def is_wall(i: int) -> bool:
        return any(h is not None for h in normal_hits[i])

    seen: set = set()
    out: List[Dict[str, Any]] = []
    for start in sorted(candidates):
        if start in seen:
            continue
        comp, stack = [], [start]
        seen.add(start)
        while stack:
            i = stack.pop()
            comp.append(i)
            for n in neighbours[i]:
                if n in candidates and n not in seen:
                    seen.add(n)
                    stack.append(n)

        floors = [i for i in comp if is_floor(i)]
        walls = [i for i in comp if i not in floors and is_wall(i)]
        if not floors and not walls:
            continue  # an outside chamfer or round: not a recess

        if floors:
            area_by_dir: Dict[str, float] = {}
            for i in floors:
                area_by_dir[is_floor(i)] = area_by_dir.get(is_floor(i), 0.0) + faces[i]["area"]
            label = max(area_by_dir, key=area_by_dir.get)
        else:
            label = next(
                (
                    sd for sd in setup_dirs
                    if sd in cnc_model.DIRECTIONS
                    and all(
                        abs(_dot(n, cnc_model.DIRECTIONS[sd])) <= WALL_COS_TOL
                        for i in comp for _, n in faces[i]["samples"]
                    )
                ),
                None,
            )
            if label is None:
                continue
        reach = 1.0
        if caster is not None:
            label, reach = _reachable_side(comp, label, faces, caster, setup_dirs)
        d = cnc_model.DIRECTIONS[label]
        floors = [
            i for i in comp
            if faces[i]["info"]["type"] == "plane" and _dot(faces[i]["samples"][0][1], d) > PARALLEL_COS
        ]
        walls = [i for i in comp if i not in floors and is_wall(i)]

        # The opening's level: the top of the pocket and of the faces around it
        # (a shoulder has no walls of its own; its riser is an outer wall)
        rim = set(comp).union(*(neighbours[i] for i in comp))
        tops = [_dot((vx.X, vx.Y, vx.Z), d) for i in rim for vx in cq.Face(faces[i]["face"]).Vertices()]
        bottoms = [_dot((vx.X, vx.Y, vx.Z), d) for i in comp for vx in cq.Face(faces[i]["face"]).Vertices()]
        top = max(tops)
        levels: List[float] = []
        for i in floors:
            lv = _dot(faces[i]["center"], d)
            if all(abs(lv - x) > LEVEL_TOL_MM for x in levels):
                levels.append(lv)
        depth = top - (min(levels) if levels else min(bottoms))

        # Open to the side: it borders an outer wall that runs along the tool axis
        comp_set = set(comp)
        side = outer_idx[label[1]]
        open_side = any(n in side for i in comp for n in neighbours[i])

        # Width: the closest pair of facing walls of this pocket, across the tool axis
        width: Optional[float] = None
        opposed = False
        for i in walls:
            for (p, n), h in zip(faces[i]["samples"], normal_hits[i]):
                if h is None or h[1] not in comp_set or abs(_dot(n, d)) > WALL_COS_TOL:
                    continue
                opposed = True
                width = h[0] if width is None else min(width, h[0])

        radius: Optional[float] = None
        for i in comp:
            info = faces[i]["info"]
            if info["type"] == "cylinder" and faces[i]["concave"] and abs(_dot(info["dir"], d)) >= PARALLEL_COS:
                radius = info["radius"] if radius is None else min(radius, info["radius"])

        if not floors:
            kind = "POCKET_THROUGH"
        elif open_side:
            kind = "SLOT" if opposed else "SHOULDER"
        elif len(levels) > 1:
            kind = "POCKET_STEPPED"
        else:
            kind = "POCKET_STD"
        dims: Dict[str, Any] = {"depthMm": round(depth, 3)}
        if floors:
            dims["floorAreaMm2"] = round(sum(faces[i]["area"] for i in floors), 2)
        if len(levels) > 1:
            dims["levels"] = len(levels)
        if width is not None:
            dims["widthMm"] = round(width, 3)
        if radius is not None:
            dims["cornerRadiusMm"] = round(radius, 3)
        if reach < UNREACHABLE_SHARE:
            dims["unreachable3Axis"] = True  # an overhang from every side: 4/5-axis work
        # Path geometry (CAM-5a): each floor's outline, or a slice half way down a through pocket
        if floors:
            loops = [_wire_loop(faces[i]["face"]) for i in floors]
        elif shape_wrapped is not None:
            mid = top - depth / 2
            loops = _section_loops(shape_wrapped, face_map, tuple(c * mid for c in d), d, comp_set)
        else:
            loops = []
        flat = [_flat_loop(lp) for lp in loops if len(lp) > 2]
        if not flat and not floors:
            # A lone wall: its slice is an open line; the toolpath runs along it on the open side
            flat = [dict(_flat_loop(lp), open=True) for lp in loops if len(lp) >= 2]
        geometry = {"top": round(top, 3), "loops": flat}
        if reach < UNREACHABLE_SHARE and caster is not None:
            tilts = _tilt_plan(comp, faces, caster)
            if tilts:
                geometry["tilts"] = tilts
        out.append({"type": kind, "direction": label, "dims": dims, "faceIndexes": sorted(comp), "geometry": geometry})
    return out


# ── Entry point ───────────────────────────────────────────────────────────────

def extract_cnc_geometry(workplane: cq.Workplane) -> Dict[str, Any]:
    solids = sorted(workplane.solids().vals(), key=lambda s: -s.Volume())
    if not solids:
        raise ValueError("STEP file contains no solid bodies — CNC costing needs a closed solid.")
    solid = solids[0]
    shape_wrapped = solid.wrapped

    bb = solid.BoundingBox()
    volume = solid.Volume()
    if volume <= 0:
        raise ValueError("Solid has zero or negative volume — check that the model is closed.")

    face_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape_wrapped, TopAbs_FACE, face_map)
    face_count = face_map.Extent()

    caster = _RayCaster(shape_wrapped)
    # Face ids shared with the viewer's mesh: numbered on the whole imported shape (P5-02)
    whole_map = face_mesh.face_index_map(face_mesh.whole_shape(workplane))

    def ids(shapes) -> List[int]:
        return sorted({i for i in (face_mesh.face_id(whole_map, f) for f in shapes) if i is not None})

    faces: List[Dict[str, Any]] = []
    total_area = 0.0
    for i in range(1, face_count + 1):
        fw = TopoDS.Face_s(face_map.FindKey(i))
        cf = cq.Face(fw)
        area = cf.Area()
        total_area += area
        c = cf.Center()
        fbb = cf.BoundingBox()
        faces.append({
            "face": fw,
            "area": area,
            "center": (c.x, c.y, c.z),
            "extent": {"X": fbb.xlen, "Y": fbb.ylen, "Z": fbb.zlen},
            "info": _surface_info(fw),
        })

    dense = face_count <= MAX_SAMPLED_FACES
    concave_cyls = []
    concave_cones = []
    for idx, f in enumerate(faces):
        n_samples = 3 if dense and f["area"] > LARGE_FACE_SHARE * total_area else 1
        f["samples"] = _sample_face(f["face"], n_samples)
        kind = f["info"]["type"]
        f["concave"] = kind in ("cylinder", "cone") and _concave_cylinder(f["face"], f["info"], f["samples"])
        if f["concave"]:
            (concave_cyls if kind == "cylinder" else concave_cones).append((idx, f["face"], f["info"]))

    holes, hole_faces, min_internal_radius, radii = _detect_holes(concave_cyls, caster)
    _measure_hole_walls(holes, caster, face_map)
    hole_features = _hole_features(holes, concave_cones)
    for hf in hole_features:
        # Path geometry (CAM-5a): where the drill enters and which way it goes in
        out_dir = cnc_model.DIRECTIONS.get(hf["direction"] or "")
        if out_dir is None:
            continue
        top = deep = None
        a = None
        for hi in hf["holes"]:
            origin, axis, _r, t_min, t_max = holes[hi]["_axisLine"]
            a = axis if _dot(axis, out_dir) >= 0 else tuple(-c for c in axis)
            for t in (t_min, t_max):
                p = _add_scaled(origin, axis, t)
                if top is None or _dot(p, a) > _dot(top, a):
                    top = p
                if deep is None or _dot(p, a) < _dot(deep, a):
                    deep = p
        if top is not None and a is not None:
            # The full depth (with a countersink's cone) back from the bottom: the drill's start
            depth = hf["dims"].get("depthMm")
            entry = _add_scaled(deep, a, depth) if depth else top
            hf["geometry"] = {
                "entry": [round(c, 3) for c in entry],
                "axis": [round(-c, 4) for c in a],
            }
    for h in holes:
        del h["_axisLine"], h["_faceIdx"]

    neighbours = _face_neighbours(shape_wrapped, face_map, face_count)
    owner_hf: Dict[int, int] = {}
    for k, hf in enumerate(hole_features):
        for shp in hf["faceShapes"]:
            owner_hf[face_map.FindIndex(shp) - 1] = k
    # Flat hole bottoms and counterbore shoulders (CAM-1b): planar faces bordered only by one hole
    for idx, f in enumerate(faces):
        if f["info"]["type"] != "plane" or idx in owner_hf:
            continue
        owners = {owner_hf.get(n) for n in neighbours[idx]}
        if len(owners) == 1 and None not in owners:
            k = owners.pop()
            hole_features[k]["faceShapes"].append(f["face"])
            owner_hf[idx] = k
    for hf in hole_features:
        hf["faces"] = ids(hf.pop("faceShapes"))

    # Stock faces (CAM-1a): planar faces lying on the bounding box, facing out, per direction
    extreme = {"+X": bb.xmax, "-X": -bb.xmin, "+Y": bb.ymax, "-Y": -bb.ymin, "+Z": bb.zmax, "-Z": -bb.zmin}
    stock_faces: Dict[str, Dict[str, Any]] = {}
    stock_idx: Dict[int, str] = {}
    # Outer walls (CAM-1a): every sample's normal ray leaves the part; grouped by the
    # axes they run parallel to (an outer profile is cut from a setup along that axis)
    outer_profile: Dict[str, List[Any]] = {"X": [], "Y": [], "Z": []}
    outer_idx: Dict[str, set] = {"X": set(), "Y": set(), "Z": set()}
    # Per face, per sample: (distance, face index) where its normal ray meets the part, or None
    normal_hits: Dict[int, List[Optional[Tuple[float, int]]]] = {}
    for idx, f in enumerate(faces):
        if not f["samples"] or idx in owner_hf or idx in hole_faces:
            continue
        if f["info"]["type"] == "plane":
            p, n = f["samples"][0]
            for name, d in cnc_model.DIRECTIONS.items():
                if _dot(n, d) > PARALLEL_COS and abs(_dot(p, d) - extreme[name]) < 0.01:
                    s = stock_faces.setdefault(name, {"faceShapes": [], "areaMm2": 0.0})
                    s["faceShapes"].append(f["face"])
                    s["areaMm2"] += f["area"]
                    stock_idx[idx] = name
        row: List[Optional[Tuple[float, int]]] = []
        for p, n in f["samples"]:
            hit = caster.first_hit(_add_scaled(p, n, RAY_OFFSET_MM), n)
            row.append(None if hit is None else (hit[0] + RAY_OFFSET_MM, face_map.FindIndex(hit[1]) - 1))
        normal_hits[idx] = row
        if all(h is None for h in row):
            for axis_name, e in (("X", (1.0, 0.0, 0.0)), ("Y", (0.0, 1.0, 0.0)), ("Z", (0.0, 0.0, 1.0))):
                if all(abs(_dot(n, e)) <= WALL_COS_TOL for _, n in f["samples"]):
                    outer_profile[axis_name].append(f["face"])
                    outer_idx[axis_name].add(idx)
    for s in stock_faces.values():
        s["faces"] = ids(s.pop("faceShapes"))
        s["areaMm2"] = round(s["areaMm2"], 2)
    outer_profile_ids = {k: ids(v) for k, v in outer_profile.items()}
    # Path geometry (CAM-5a): the outline half way up each axis that has outer walls
    box = (bb.xmin, bb.ymin, bb.zmin, bb.xmax, bb.ymax, bb.zmax)
    outer_profile_paths: Dict[str, Dict[str, Any]] = {}
    for axis_name, k in (("X", 0), ("Y", 1), ("Z", 2)):
        if not outer_idx[axis_name]:
            continue
        e = tuple(1.0 if j == k else 0.0 for j in range(3))
        mid = tuple((box[j] + box[j + 3]) / 2 for j in range(3))
        loops = _section_loops(shape_wrapped, face_map, mid, e, outer_idx[axis_name])
        outer_profile_paths[axis_name] = {"loops": [_flat_loop(lp) for lp in loops if len(lp) > 2]}


    for h in holes + radii:
        h["faces"] = ids(h.pop("faceShapes"))
        if "wallToEdgeFaceShapes" in h:
            h["wallToEdgeFaces"] = ids(h.pop("wallToEdgeFaceShapes"))

    # Accessibility per sample point for the 3-axis setup planner.
    sample_access: List[Dict[str, Any]] = []
    for idx, f in enumerate(faces):
        if not f["samples"]:
            continue
        share = f["area"] / len(f["samples"])
        for p, n in f["samples"]:
            start = _add_scaled(p, n, RAY_OFFSET_MM)
            reachable, floor = [], []
            for name, d in cnc_model.DIRECTIONS.items():
                c = _dot(n, d)
                if c < -WALL_COS_TOL:
                    continue
                if abs(c) <= WALL_COS_TOL and idx not in hole_faces:
                    if f["extent"][name[1]] > MAX_SIDE_MILL_DEPTH_MM:
                        continue
                if caster.is_clear(start, d):
                    reachable.append(name)
                    if c > FLOOR_COS:
                        floor.append(name)
            sample_access.append({
                "directions": reachable,
                "floorDirections": floor,
                "areaMm2": share,
                "faces": ids([f["face"]]),
            })

    # Pockets need the setups: a step on a block and an L-shaped outline are the same
    # shape turned 90°; only the direction the part is machined from tells them apart
    setup_dirs = cnc_model.plan_setups(sample_access)["directions"]
    pockets = _detect_pockets(faces, neighbours, normal_hits, stock_idx, outer_idx, setup_dirs, shape_wrapped, face_map, caster)
    for pk in pockets:
        pk["faces"] = ids(faces[i]["face"] for i in pk.pop("faceIndexes"))

    # Local wall thickness: inward ray from each face to the opposite skin.
    min_wall: Optional[float] = None
    thin_wall_faces: List[int] = []
    for f in faces:
        if not f["samples"]:
            continue
        p, n = f["samples"][0]
        inward = (-n[0], -n[1], -n[2])
        hit = caster.first_hit(_add_scaled(p, inward, RAY_OFFSET_MM), inward)
        if hit is None:
            continue
        w, hit_face, u, v = hit
        _, hit_n = _face_normal_at(hit_face, u, v)
        if hit_n is None or _dot(hit_n, n) > -0.9:
            continue  # exited through an adjacent face, not the opposite wall
        thickness = w + RAY_OFFSET_MM
        if min_wall is None or thickness < min_wall:
            min_wall = thickness
            thin_wall_faces = ids([f["face"], hit_face])

    turning = _detect_turning(solid, faces, total_area)
    if turning:
        turning["faces"] = ids(faces[i]["face"] for i in turning.pop("faceIndexes"))
    concave_edges = _concave_plane_edges(shape_wrapped, face_map, faces)
    for e in concave_edges:
        e["faces"] = ids(faces[i]["face"] for i in e.pop("faceIndexes"))

    return {
        "volumeMm3": volume,
        "surfaceAreaMm2": total_area,
        "bbox": (bb.xlen, bb.ylen, bb.zlen),
        "faceCount": face_count,
        "bodyCount": len(solids),
        "sampleAccess": sample_access,
        "holes": holes,
        "holeFeatures": hole_features,
        "stockFaces": stock_faces,
        "outerProfile": outer_profile_ids,
        "outerProfilePaths": outer_profile_paths,
        "boxMm": [round(c, 3) for c in box],
        "pockets": pockets,
        "minInternalRadiusMm": round(min_internal_radius, 3) if min_internal_radius is not None else None,
        "minWallThicknessMm": round(min_wall, 3) if min_wall is not None else None,
        "thinWallFaces": thin_wall_faces,
        "radii": radii,
        "concaveEdges": concave_edges,
        "turning": turning,
    }


def analyze_cnc_workplane(workplane: cq.Workplane) -> Dict[str, Any]:
    t0 = time.perf_counter()
    report = cnc_model.build_cnc_report(extract_cnc_geometry(workplane))
    report["analysisMs"] = int((time.perf_counter() - t0) * 1000)
    return report


def analyze_step_cnc(step_bytes: bytes) -> Dict[str, Any]:
    """STEP bytes → /analyze-cnc response body. Raises ValueError on bad input."""
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
        f.write(step_bytes)
        step_path = f.name
    try:
        shape = cq.importers.importStep(step_path)
        if shape is None or shape.val() is None:
            raise ValueError("STEP file could not be parsed. Ensure it is a valid AP214/AP242 file.")
        report = analyze_cnc_workplane(shape)
        report["faceMesh"] = face_mesh.mesh_payload(shape)
        return report
    finally:
        try:
            os.unlink(step_path)
        except OSError:
            pass
