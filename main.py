"""
MechHub CAD Converter — STEP → STL microservice
FastAPI + CadQuery (OCCT Python bindings)

Endpoints:
  GET  /health          → liveness probe
  POST /convert         → multipart STEP file → JSON (base64 STL + metadata)
                          [signed upload ticket from the web app, or service token]
  POST /analyze-bends   → multipart STEP file → JSON (bend analysis + flat pattern SVG)
  POST /analyze-cnc     → multipart STEP file → JSON (stock, setups, process, machining time, DFM)
                          [service token required]
  POST /internal/analyze-cnc → { fileUrl, fileName } (presigned S3 URL) → same JSON
                          [service token required — called by the web app's server only]

Response is 100% contract-compatible with the existing ConversionResult
TypeScript interface in the MechHub studio frontend.
"""

import base64
from collections import Counter
import datetime
import io
import math
import os
import struct
import tempfile
import time
import traceback
import uuid
from contextlib import asynccontextmanager
from threading import BoundedSemaphore, Lock
from typing import Optional, List, Dict, Any, Tuple

import cadquery as cq
import ezdxf
from cadquery.occ_impl.importers.dxf import _dxf_convert
from OCP.BRepClass import BRepClass_FaceClassifier
from OCP.TopAbs import TopAbs_IN
from fastapi import FastAPI, File, Header, HTTPException, UploadFile, BackgroundTasks, Query, Depends, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.concurrency import run_in_threadpool
from fastapi.responses import JSONResponse

from pydantic import BaseModel, Field

from cnc_analysis import analyze_step_cnc
from print_analysis import analyze_print_file
from sheet_analysis import analyze_sheet_workplane, analyze_step_sheet
from split_step import split_step
from drawing_ingest import ingest_drawing
from service_auth import require_service_token, validate_file_url, fetch_file
from convert_access import SERVICE_CALLER, ConvertQuota, RequireCallerMiddleware, authorize_convert

# ── Feature Extraction ────────────────────────────────────────────────────────

def _extract_hole_features(shape: cq.Workplane):
    """
    Industrial-grade hole detection.
    Analyzes cylindrical faces, validates axes, and calculates true geometric depth.
    """
    holes = []
    try:
        # 1. Focus on cylindrical surfaces (standard representation for holes)
        cylindrical_faces = shape.faces(cq.selectors.TypeSelector("CYLINDER")).vals()
        
        seen_centers = [] # Deduplicate by center + axis to avoid overlaps
        
        for face in cylindrical_faces:
            # Safely get the OCCT surface from the face
            # We use the BRepAdaptor to handle different OCCT version pointer types
            try:
                from OCP.BRepAdaptor import BRepAdaptor_Surface
                adaptor = BRepAdaptor_Surface(face.wrapped)
                surf = adaptor.Surface()
                
                center = face.Center()
                axis = surf.Cylinder().Position().Direction()
                radius = surf.Cylinder().Radius()
            except Exception:
                # Fallback to direct access if OCP structure differs
                try:
                    surf = face.wrapped.Surface().Value()
                    center = face.Center()
                    axis = surf.Position().Direction()
                    radius = surf.Radius()
                except:
                    continue # Skip faces that don't follow the cylinder schema
            
            # Simple heuristic to avoid non-hole cylinders (like curved edges of a plate)
            # True holes usually have a closed circular perimeter at their ends
            if radius < 0.1: continue # Ignore microscopic artifacts
            
            # 2. Differentiate between hole (negative) and boss (positive)
            # For accurate CAD, we check the normal vector relative to the part center
            # However, in OpenCASCADE, the surface orientation property is already a strong hint.
            # Here we use the bounding box extent along the axis for depth calculation.
            
            depth = 0
            # Projects edges onto the axis to find the max span (depth)
            points = []
            for edge in face.Edges():
                points.append(edge.Center())
            
            if len(points) >= 2:
                # Calculate span along axis
                axis_vec = cq.Vector(axis.X(), axis.Y(), axis.Z())
                proj_values = [cq.Vector(p.x, p.y, p.z).dot(axis_vec) for p in points]
                depth = max(proj_values) - min(proj_values)

            # Fallback depth calculation using surface area / circumference if necessary
            if depth < 0.01:
                depth = face.Area() / (2 * 3.14159 * radius)

            # 3. Deduplication: Check if we've already processed this cylinder
            is_dup = False
            for sc in seen_centers:
                dist = (center - sc).Length
                if dist < 0.5: # 0.5mm tolerance
                    is_dup = True
                    break
            
            if is_dup: continue
            seen_centers.append(center)

            holes.append({
                "center": {"x": round(center.x, 3), "y": round(center.y, 3), "z": round(center.z, 3)},
                "radius": round(radius, 3),
                "depth": round(depth, 3),
                "normal": {"x": round(axis.X(), 3), "y": round(axis.Y(), 3), "z": round(axis.Z(), 3)}
            })
            
    except Exception as e:
        print(f"[CAD Converter] Senior Hole Detection Warning: {e}")
    
    return holes

def _extract_bend_features(shape: cq.Workplane):
    """
    Industrial-grade sheet-metal bend extraction.
    - Accurately projects bend centerline axis lengths.
    - Calculates true bend angles between adjacent planar faces.
    - Detects fold direction (UP/DOWN) based on geometric convexity.
    """
    bends = []
    try:
        # 1. Isolate the part's centroid for direction reference
        part_centroid = shape.val().Center()
        
        # 2. Project cylindrical surfaces (the 'fillet' of the bend)
        cylindrical_faces = shape.faces(cq.selectors.TypeSelector("CYLINDER")).vals()
        print(f"[Bending] Analyzing {len(cylindrical_faces)} potential cylindrical faces...")
        
        seen_bend_centers = [] # Store center vectors for deduplication
        
        for idx, face in enumerate(cylindrical_faces):
            # 2.1 Filter Lateral Edges (The edges that define the 'width' of the bend)
            # In some exports, these can be 'LINE' or 'BSPLINE'.
            # We skip 'CIRCLE' and 'ELLIPSE' and 'OFFSET' as these are the arcs/ends of the cylinder.
            lateral_edges = [e for e in face.Edges() if e.geomType() not in ("CIRCLE", "ELLIPSE", "OFFSET")]
            
            if len(lateral_edges) < 1:
                continue
            
            try:
                # 3. Extract pure geometry data via OCCT BRepAdaptor
                # Fallback mechanism for different OCCT version pointer types
                try:
                    from OCP.BRepAdaptor import BRepAdaptor_Surface
                    adaptor = BRepAdaptor_Surface(face.wrapped)
                    surf = adaptor.Surface()
                    
                    axis_pos = surf.Cylinder().Position().Location()
                    axis_dir = surf.Cylinder().Position().Direction()
                    radius = surf.Cylinder().Radius()
                    
                    # Get parametric range for angle calculation
                    u_min, u_max = adaptor.FirstUParameter(), adaptor.LastUParameter()
                except Exception:
                    # Fallback to direct access if BRepAdaptor fails or structure differs
                    surf = face.wrapped.Surface().Value()
                    axis_pos = surf.Position().Location()
                    axis_dir = surf.Position().Direction()
                    radius = surf.Radius()
                    u_min, u_max = 0, 0 # Fallback will use face area logic
                
                if radius < 0.2 or radius > 50: continue # Filter micro-fillets or massive curves
                
                # 4. Find the true length of the bend axis
                # We use the built-in Length() method of the edge which is standard in OCP.
                length = sum(e.Length() for e in lateral_edges) / len(lateral_edges)
                
                # 4.1 Simple Spatial Deduplication
                # Prevents double-counting the inner and outer face of the same bend mesh.
                face_center = face.Center()
                is_duplicate = False
                for sc in seen_bend_centers:
                    dist = (face_center - sc).Length
                    if dist < (radius * 1.5 + 1.0): # Within proximity of the same bend
                        is_duplicate = True
                        break
                if is_duplicate: continue
                seen_bend_centers.append(face_center)
                
                # Construct start/end points on the axis
                vec_axis = cq.Vector(axis_dir.X(), axis_dir.Y(), axis_dir.Z())
                base_pos = cq.Vector(axis_pos.X(), axis_pos.Y(), axis_pos.Z())
                
                # Shift to the face center along the axis
                face_proj = cq.Vector(face_center.x, face_center.y, face_center.z).dot(vec_axis)
                base_proj = base_pos.dot(vec_axis)
                
                face_center_on_axis = base_pos + vec_axis * (face_proj - base_proj)
                
                start = face_center_on_axis - vec_axis * (length / 2.0)
                end = face_center_on_axis + vec_axis * (length / 2.0)
                
                # 5. Angle Calculation
                # Standard sheet metal: Angle = arc_length / radius (in radians)
                if abs(u_max - u_min) > 0.001:
                    angle_Rad = abs(u_max - u_min)
                else:
                    # Fallback angle calculation via arc length / radius
                    # .Area() and .Length() are both methods in OCCT/OCP/CadQuery wrappers
                    angle_Rad = face.Area() / (radius * length)
                
                angle_deg = round(angle_Rad * (180.0 / 3.14159), 1)
                
                # Hem detection: 180 degree bends are allowed.
                if angle_deg < 5 or angle_deg > 185: continue 
                
                # 6. Directional Detection (UP vs DOWN)
                # Some imported cylinders fail face.NormalAt(center) for partial trims.
                # Use robust normal sampling with midpoint fallback.
                face_center_v = cq.Vector(face_center.x, face_center.y, face_center.z)
                face_normal = _get_face_normal_at_point(face.wrapped, face_center_v)
                if face_normal is None:
                    face_normal = cq.Vector(0, 0, 1)
                vec_to_centroid = (
                    cq.Vector(part_centroid.x, part_centroid.y, part_centroid.z)
                    - face_center_v
                )

                # Industrial convexity check
                direction = "DOWN" if face_normal.dot(vec_to_centroid) > 0 else "UP"
                
                bends.append({
                    "start": {"x": round(start.x, 3), "y": round(start.y, 3), "z": round(start.z, 3)},
                    "end": {"x": round(end.x, 3), "y": round(end.y, 3), "z": round(end.z, 3)},
                    "angle": min(angle_deg, 180.0),
                    "direction": direction,
                    "radius": round(radius, 3)
                })
            except Exception as e:
                print(f"[Bending] Face #{idx} skipped: {e}")
                continue # Skip malformed bend faces
                
    except Exception as e:
        print(f"[CAD Converter] Senior Bend Analysis Error: {e}")
        
    return bends


# ── V2 Bend Analysis (Topology-Based) ─────────────────────────────────────────
# This is the new production algorithm used by the /analyze-bends endpoint.
# The original _extract_bend_features() above is preserved for backwards
# compatibility with the /convert endpoint.

def _get_face_normal_at_point(face, point):
    """
    Get the outward-pointing normal of a face at a given point.
    Returns cq.Vector or None.
    """
    try:
        from OCP.BRep import BRep_Tool
        from OCP.gp import gp_Pnt
        from OCP.GeomAPI import GeomAPI_ProjectPointOnSurf

        # The projector needs a Handle(Geom_Surface); BRepAdaptor_Surface.Surface()
        # returns a GeomAdaptor_Surface, which current OCP rejects.
        surf = BRep_Tool.Surface_s(face)

        # Project point onto surface to get (u, v) parameters
        projector = GeomAPI_ProjectPointOnSurf(
            gp_Pnt(point.x, point.y, point.z), surf
        )
        if projector.NbPoints() < 1:
            return None

        u, v = projector.Parameters(1)

        # Evaluate normal at (u, v)
        from OCP.BRepGProp import BRepGProp_Face
        prop = BRepGProp_Face(face)
        from OCP.gp import gp_Pnt as gp_Pnt2, gp_Vec
        pnt = gp_Pnt2()
        normal = gp_Vec()
        prop.Normal(u, v, pnt, normal)

        mag = normal.Magnitude()
        if mag < 1e-10:
            return None

        return cq.Vector(normal.X() / mag, normal.Y() / mag, normal.Z() / mag)
    except Exception:
        # Fallback: evaluate normal at face UV midpoint.
        try:
            from OCP.BRepAdaptor import BRepAdaptor_Surface
            from OCP.BRepGProp import BRepGProp_Face
            from OCP.gp import gp_Pnt as gp_Pnt2, gp_Vec

            adaptor = BRepAdaptor_Surface(face)
            u = 0.5 * (adaptor.FirstUParameter() + adaptor.LastUParameter())
            v = 0.5 * (adaptor.FirstVParameter() + adaptor.LastVParameter())
            prop = BRepGProp_Face(face)
            pnt = gp_Pnt2()
            normal = gp_Vec()
            prop.Normal(u, v, pnt, normal)
            mag = normal.Magnitude()
            if mag < 1e-10:
                return None
            return cq.Vector(normal.X() / mag, normal.Y() / mag, normal.Z() / mag)
        except Exception:
            return None


def _classify_face_type(face):
    """Universal Face Classifier (V3) using curvature analysis (c1, c2)."""
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.GeomLProp import GeomLProp_SLProps
        from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Cylinder

        adaptor = BRepAdaptor_Surface(face)
        stype = adaptor.GetType()

        # Phase 1: Direct Analytical Check
        if stype == GeomAbs_Plane: return 'PLANE'
        if stype == GeomAbs_Cylinder: return 'CYLINDER'

        # Phase 2: Differential Geometry Check (Curvature)
        # Sample at center (0.5) and quadrant points to be robust.
        samples = [(0.5, 0.5), (0.2, 0.2), (0.8, 0.8), (0.2, 0.8), (0.8, 0.2)]
        max_c1, max_c2 = 0.0, 0.0
        
        for u, v in samples:
            u_p = adaptor.FirstUParameter() + u * (adaptor.LastUParameter() - adaptor.FirstUParameter())
            v_p = adaptor.FirstVParameter() + v * (adaptor.LastVParameter() - adaptor.FirstVParameter())
            props = GeomLProp_SLProps(adaptor.Surface(), u_p, v_p, 2, 1e-7)
            if props.IsNormalDefined():
                c1 = abs(props.MaxCurvature())
                c2 = abs(props.MinCurvature())
                max_c1 = max(max_c1, c1)
                max_c2 = max(max_c2, c2)

        # Classification thresholds tuned for imported trimmed surfaces.
        if max_c1 < 5e-3: return 'PLANE'
        if max_c2 < 5e-3: return 'CYLINDER'
        
        if max_c1 < 1e-2:
            print(f"[DebugV3] Face potential miss: c1={max_c1:.6f}, c2={max_c2:.6f}")
        
        return 'OTHER'
    except Exception:
        return 'OTHER'


def _get_cylinder_radius(face):
    """Extract cylinder radius from a cylindrical face."""
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        return BRepAdaptor_Surface(face).Cylinder().Radius()
    except Exception:
        return None


def _edge_midpoint(edge):
    """Get the midpoint of an edge as a cq.Vector."""
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        curve = BRepAdaptor_Curve(edge)
        u_mid = (curve.FirstParameter() + curve.LastParameter()) / 2.0
        pnt = curve.Value(u_mid)
        return cq.Vector(pnt.X(), pnt.Y(), pnt.Z())
    except Exception:
        return None


def _shape_to_faces(shape_wrapped):
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer

    from OCP.TopoDS import TopoDS

    out = []
    exp = TopExp_Explorer(shape_wrapped, TopAbs_FACE)
    while exp.More():
        out.append(TopoDS.Face_s(exp.Current()))
        exp.Next()
    return out


def _list_from_toptools_shape_list(shape_list) -> List[Any]:
    out = []
    try:
        it = shape_list.Iterator()
        while it.More():
            out.append(it.Value())
            it.Next()
    except Exception:
        try:
            out = list(shape_list)
        except Exception:
            out = []
    return out


def _face_key(face) -> str:
    """Same key for the same face however it was reached (explorer, edge map).
    OCCT ≤ 7.7 (production image) hashes Python wrappers by identity and offers
    HashCode(); OCCT 7.8 dropped HashCode and made __hash__ topology-based."""
    try:
        return str(face.HashCode(2147483647))
    except AttributeError:
        return str(hash(face))


def _canonical_face_pair(f1, f2) -> Tuple[str, str]:
    a = _face_key(f1)
    b = _face_key(f2)
    return (a, b) if a <= b else (b, a)


def _edge_length(edge) -> float:
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        from OCP.GCPnts import GCPnts_AbscissaPoint

        curve = BRepAdaptor_Curve(edge)
        return float(
            GCPnts_AbscissaPoint.Length_s(
                curve, curve.FirstParameter(), curve.LastParameter()
            )
        )
    except Exception:
        return 0.0


def _edge_endpoints(edge) -> Optional[Tuple[cq.Vector, cq.Vector]]:
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        curve = BRepAdaptor_Curve(edge)
        p1 = curve.Value(curve.FirstParameter())
        p2 = curve.Value(curve.LastParameter())
        return (
            cq.Vector(p1.X(), p1.Y(), p1.Z()),
            cq.Vector(p2.X(), p2.Y(), p2.Z()),
        )
    except Exception:
        return None


def _face_midpoint(face) -> Optional[cq.Vector]:
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        adaptor = BRepAdaptor_Surface(face)
        u = 0.5 * (adaptor.FirstUParameter() + adaptor.LastUParameter())
        v = 0.5 * (adaptor.FirstVParameter() + adaptor.LastVParameter())
        p = adaptor.Value(u, v)
        return cq.Vector(p.X(), p.Y(), p.Z())
    except Exception:
        return None


def _is_edge_wall(face, thickness: Optional[float]) -> bool:
    """
    True for the thin faces that close off a sheet's cut edges (and hole walls).
    Such a face is a strip one thickness wide, so 2·area/perimeter ≈ thickness;
    the skins and bend faces of the sheet are far wider than that.
    """
    if not thickness or thickness <= 0:
        return False
    try:
        f = cq.Face(face)
        perimeter = sum(e.Length() for e in f.Edges())
        if perimeter <= 1e-9:
            return False
        return 2.0 * f.Area() / perimeter <= 1.25 * thickness
    except Exception:
        return False


def _cylinder_bend_row(
    face, part_centroid: cq.Vector, thickness: Optional[float]
) -> Optional[Dict[str, Any]]:
    """
    Bend candidate for a radiused bend's cylindrical skin face. Its edges with
    the neighbouring flats are tangent, so edge adjacency can't see it; read
    the bend off the cylinder instead (same conventions as the legacy detector:
    line on the bend axis, angle = angular span).
    """
    try:
        from OCP.BRepAdaptor import BRepAdaptor_Surface

        adaptor = BRepAdaptor_Surface(face)
        cyl = adaptor.Cylinder()
        radius = cyl.Radius()
        u_min, u_max = adaptor.FirstUParameter(), adaptor.LastUParameter()
        v_min, v_max = adaptor.FirstVParameter(), adaptor.LastVParameter()
        angle = math.degrees(abs(u_max - u_min))
        if angle < 2.0 or angle > 185.0:
            return None

        pos = cyl.Position()
        loc = pos.Location()
        d = pos.Direction()
        axis_dir = cq.Vector(d.X(), d.Y(), d.Z())
        axis_loc = cq.Vector(loc.X(), loc.Y(), loc.Z())
        p1 = axis_loc + axis_dir * v_min
        p2 = axis_loc + axis_dir * v_max

        # The bend opens toward its axis. Inner and outer skins share that
        # side, so both faces of one bend get the same direction.
        axis_mid = (p1 + p2) * 0.5
        mid = adaptor.Value(0.5 * (u_min + u_max), 0.5 * (v_min + v_max))
        to_arc = cq.Vector(mid.X(), mid.Y(), mid.Z()) - axis_mid
        to_centroid = part_centroid - axis_mid
        direction = "DOWN" if to_arc.dot(to_centroid) < 0 else "UP"

        # Report the inner bend radius for both skins: the outer (convex) one
        # sits a thickness further from the axis.
        mid_v = cq.Vector(mid.X(), mid.Y(), mid.Z())
        normal = _get_face_normal_at_point(face, mid_v)
        if normal is not None and normal.dot(to_arc) > 0 and thickness and radius - thickness > 0:
            radius -= thickness

        key = _face_key(face)
        return {
            "_face_pair": (key, key),
            "_start_v": p1,
            "_end_v": p2,
            "_edge_dir": axis_dir,
            "_edge_len": abs(v_max - v_min),
            "angle": round(angle, 1),
            "direction": direction,
            "radius": round(radius, 3),
        }
    except Exception:
        return None


def _default_radius_from_thickness(thickness: Optional[float]) -> float:
    if thickness and thickness > 0:
        return round(max(0.0, thickness * 0.5), 3)
    return 0.0


def _line_midpoint_from_bend(b: Dict[str, Any]) -> cq.Vector:
    s = b["start"]
    e = b["end"]
    return cq.Vector((s["x"] + e["x"]) * 0.5, (s["y"] + e["y"]) * 0.5, (s["z"] + e["z"]) * 0.5)


def _line_dir_from_bend(b: Dict[str, Any]) -> cq.Vector:
    s = b["start"]
    e = b["end"]
    v = cq.Vector(e["x"] - s["x"], e["y"] - s["y"], e["z"] - s["z"])
    return v.normalized() if v.Length > 1e-9 else cq.Vector(1, 0, 0)


def _line_length_from_bend(b: Dict[str, Any]) -> float:
    s = b["start"]
    e = b["end"]
    return math.sqrt((e["x"] - s["x"]) ** 2 + (e["y"] - s["y"]) ** 2 + (e["z"] - s["z"]) ** 2)


def _shortest_distance_between_lines(
    p1: cq.Vector, d1: cq.Vector, p2: cq.Vector, d2: cq.Vector
) -> float:
    # For nearly parallel lines, distance is norm((p2-p1) x d1).
    n = d1.cross(d2)
    n_len = n.Length
    diff = p2 - p1
    if n_len < 1e-8:
        return diff.cross(d1).Length
    return abs(diff.dot(n.normalized()))


def _normalize_bend_record(b: Dict[str, Any]) -> Dict[str, Any]:
    out = dict(b)
    out["angle"] = round(float(out["angle"]), 1)
    out["radius"] = round(max(0.0, float(out["radius"])), 3)
    out["direction"] = "UP" if out.get("direction", "UP") == "UP" else "DOWN"
    return out


def _post_filter_manufacturing_bends(
    bends: List[Dict[str, Any]], thickness: Optional[float]
) -> List[Dict[str, Any]]:
    if not bends:
        return []

    # Detect -> merge duplicates (inner/outer) -> merge collinear -> thresholds
    # -> manufacturability classify -> normalize.
    angle_merge_tol = 2.0
    dir_tol = 0.02
    line_dist_tol = max(1.5, (thickness or 1.0) * 1.5)
    endpoint_tol = max(1.0, (thickness or 1.0) * 1.2)
    min_len = max(5.0, (thickness or 1.0) * 3.0)
    min_angle = 10.0
    max_angle = 175.0
    min_cyl_coverage = 15.0

    work = [_normalize_bend_record(b) for b in bends]

    # 1) Duplicate merge by line-to-line distance + axis alignment (not midpoint only).
    consumed = [False] * len(work)
    deduped: List[Dict[str, Any]] = []
    for i, base in enumerate(work):
        if consumed[i]:
            continue
        p1 = _line_midpoint_from_bend(base)
        d1 = _line_dir_from_bend(base)
        cluster = [base]
        consumed[i] = True
        for j in range(i + 1, len(work)):
            if consumed[j]:
                continue
            cand = work[j]
            if abs(cand["angle"] - base["angle"]) > angle_merge_tol:
                continue
            d2 = _line_dir_from_bend(cand)
            if abs(abs(d1.dot(d2)) - 1.0) > dir_tol:
                continue
            p2 = _line_midpoint_from_bend(cand)
            dist = _shortest_distance_between_lines(p1, d1, p2, d2)
            if dist <= line_dist_tol:
                cluster.append(cand)
                consumed[j] = True
        # Representative: longest line, with largest radius on tie.
        cluster.sort(
            key=lambda b: (_line_length_from_bend(b), float(b["radius"])),
            reverse=True,
        )
        rep = dict(cluster[0])
        rep["angle"] = round(sum(b["angle"] for b in cluster) / len(cluster), 1)
        rep["radius"] = round(max(b["radius"] for b in cluster), 3)
        deduped.append(rep)

    # 2) Merge collinear connected segments with bend-axis consistency.
    merged: List[Dict[str, Any]] = []
    consumed = [False] * len(deduped)
    for i, base in enumerate(deduped):
        if consumed[i]:
            continue
        chain = [base]
        consumed[i] = True
        ds = _line_dir_from_bend(base)
        for j in range(i + 1, len(deduped)):
            if consumed[j]:
                continue
            cand = deduped[j]
            if cand["direction"] != base["direction"]:
                continue
            if abs(cand["angle"] - base["angle"]) > angle_merge_tol:
                continue
            dc = _line_dir_from_bend(cand)
            if abs(abs(ds.dot(dc)) - 1.0) > dir_tol:
                continue
            # Axis consistency
            axis_dist = _shortest_distance_between_lines(
                _line_midpoint_from_bend(base), ds, _line_midpoint_from_bend(cand), dc
            )
            if axis_dist > line_dist_tol:
                continue
            # Connectivity
            a1 = cq.Vector(base["start"]["x"], base["start"]["y"], base["start"]["z"])
            a2 = cq.Vector(base["end"]["x"], base["end"]["y"], base["end"]["z"])
            b1 = cq.Vector(cand["start"]["x"], cand["start"]["y"], cand["start"]["z"])
            b2 = cq.Vector(cand["end"]["x"], cand["end"]["y"], cand["end"]["z"])
            dmin = min(
                _endpoint_distance(a1, b1),
                _endpoint_distance(a1, b2),
                _endpoint_distance(a2, b1),
                _endpoint_distance(a2, b2),
            )
            if dmin <= endpoint_tol:
                chain.append(cand)
                consumed[j] = True

        if len(chain) == 1:
            merged.append(chain[0])
            continue

        pts = []
        for c in chain:
            pts.append(cq.Vector(c["start"]["x"], c["start"]["y"], c["start"]["z"]))
            pts.append(cq.Vector(c["end"]["x"], c["end"]["y"], c["end"]["z"]))
        axis = _line_dir_from_bend(chain[0])
        origin = pts[0]
        projs = [(p - origin).dot(axis) for p in pts]
        p_start = origin + axis * min(projs)
        p_end = origin + axis * max(projs)
        merged.append(
            {
                "start": {"x": round(p_start.x, 3), "y": round(p_start.y, 3), "z": round(p_start.z, 3)},
                "end": {"x": round(p_end.x, 3), "y": round(p_end.y, 3), "z": round(p_end.z, 3)},
                "angle": round(sum(c["angle"] for c in chain) / len(chain), 1),
                "direction": chain[0]["direction"],
                "radius": round(max(c["radius"] for c in chain), 3),
            }
        )

    # 3) Thresholds and manufacturability classification.
    filtered: List[Dict[str, Any]] = []
    for b in merged:
        angle = float(b["angle"])
        length = _line_length_from_bend(b)
        radius = float(b["radius"])
        if angle < min_angle:
            continue
        if angle > max_angle:
            continue
        if length < min_len:
            continue
        # Cylindrical coverage guard to kill tiny fillets/corners.
        if radius > 0 and angle < min_cyl_coverage:
            continue
        # Radius sanity using thickness if available.
        if thickness and thickness > 0:
            if radius > 0 and radius < 0.15 * thickness:
                continue
            if radius > 0 and radius > 20.0 * thickness and angle < 25.0:
                continue
        filtered.append(_normalize_bend_record(b))

    # 4) Bend connectivity graph pruning: keep this conservative to avoid
    # over-pruning valid manufacturing bends in sparse/complex imported models.
    if len(filtered) <= 1:
        return filtered
    mids = [_line_midpoint_from_bend(b) for b in filtered]
    dirs = [_line_dir_from_bend(b) for b in filtered]
    neighbor_counts = [0] * len(filtered)
    connect_dist = max(8.0, (thickness or 1.0) * 6.0)
    for i in range(len(filtered)):
        for j in range(i + 1, len(filtered)):
            if abs(abs(dirs[i].dot(dirs[j])) - 1.0) > 0.2:
                continue
            if (mids[i] - mids[j]).Length <= connect_dist:
                neighbor_counts[i] += 1
                neighbor_counts[j] += 1

    connected = [b for i, b in enumerate(filtered) if neighbor_counts[i] > 0]
    # Only apply pruning when enough structure exists; otherwise keep filtered set.
    if connected and len(connected) >= max(2, int(0.5 * len(filtered))):
        filtered = connected

    filtered.sort(
        key=lambda b: (
            b["start"]["x"], b["start"]["y"], b["start"]["z"],
            b["end"]["x"], b["end"]["y"], b["end"]["z"],
        )
    )
    return filtered


def _are_collinear(v1: cq.Vector, v2: cq.Vector, tol: float = 0.02) -> bool:
    if v1.Length < 1e-9 or v2.Length < 1e-9:
        return False
    a = v1.normalized()
    b = v2.normalized()
    return abs(abs(a.dot(b)) - 1.0) <= tol


def _endpoint_distance(a: cq.Vector, b: cq.Vector) -> float:
    return (a - b).Length


def _merge_collinear_segments(segments: List[Dict[str, Any]], tol: float = 1.0) -> Dict[str, Any]:
    if len(segments) == 1:
        return segments[0]

    # Build a simple path by greedily stitching nearest endpoints.
    used = [False] * len(segments)
    chain = [segments[0]]
    used[0] = True
    while True:
        extended = False
        head_s = chain[0]["_start_v"]
        head_e = chain[0]["_end_v"]
        tail_s = chain[-1]["_start_v"]
        tail_e = chain[-1]["_end_v"]
        for i, seg in enumerate(segments):
            if used[i]:
                continue
            a = seg["_start_v"]
            b = seg["_end_v"]
            if min(_endpoint_distance(a, head_s), _endpoint_distance(b, head_s)) <= tol:
                if _endpoint_distance(b, head_s) < _endpoint_distance(a, head_s):
                    seg = {**seg, "_start_v": b, "_end_v": a}
                chain.insert(0, seg)
                used[i] = True
                extended = True
                break
            if min(_endpoint_distance(a, tail_e), _endpoint_distance(b, tail_e)) <= tol:
                if _endpoint_distance(a, tail_e) > _endpoint_distance(b, tail_e):
                    seg = {**seg, "_start_v": b, "_end_v": a}
                chain.append(seg)
                used[i] = True
                extended = True
                break
            # Allow reversing first or last segment if needed.
            if min(_endpoint_distance(a, head_e), _endpoint_distance(b, head_e)) <= tol:
                if _endpoint_distance(b, head_e) < _endpoint_distance(a, head_e):
                    seg = {**seg, "_start_v": b, "_end_v": a}
                chain.insert(0, seg)
                used[i] = True
                extended = True
                break
            if min(_endpoint_distance(a, tail_s), _endpoint_distance(b, tail_s)) <= tol:
                if _endpoint_distance(a, tail_s) > _endpoint_distance(b, tail_s):
                    seg = {**seg, "_start_v": b, "_end_v": a}
                chain.append(seg)
                used[i] = True
                extended = True
                break
        if not extended:
            break

    first = chain[0]["_start_v"]
    last = chain[-1]["_end_v"]
    merged = dict(chain[0])
    merged["_start_v"] = first
    merged["_end_v"] = last
    merged["_edge_len"] = _endpoint_distance(first, last)
    merged["radius"] = round(sum(seg["radius"] for seg in chain) / len(chain), 3)
    return merged


def _extract_bend_features_v2(shape: cq.Workplane) -> List[Dict[str, Any]]:
    """
    Edge-adjacency bend detection:
    bend edge = edge with exactly two adjacent faces whose normals are not parallel.
    """
    try:
        from OCP.TopoDS import TopoDS

        wrapped = shape.val().wrapped
        edge_face_map = _build_edge_face_map(wrapped)
        thickness = _detect_thickness(shape)

        all_faces = _shape_to_faces(wrapped)
        face_type_by_key: Dict[str, str] = {}
        wall_keys = set()
        for face in all_faces:
            k = _face_key(face)
            face_type_by_key[k] = _classify_face_type(face)
            if _is_edge_wall(face, thickness):
                wall_keys.add(k)

        face_types = Counter(face_type_by_key[_face_key(face)] for face in all_faces)
        non_sheet_faces = sum(
            count for ft, count in face_types.items() if ft not in ("PLANE", "CYLINDER")
        )
        if non_sheet_faces > 0:
            print(f"[BendV2] Non-sheet candidate faces detected: {dict(face_types)}")
            # Keep detection running for mixed/dirty STEP models.
            # We later filter by edge-level angular checks.

        if not _validate_sheet_metal_shape(shape, thickness):
            # Do not fail hard; some valid parts still contain auxiliary geometry.
            print("[BendV2] Sheet-metal validation failed; continuing with tolerant detection.")

        flat_tol_deg = 2.0
        angle_tol_group_deg = 1.5
        parallel_dot_tol = math.cos(math.radians(flat_tol_deg))
        candidate_rows: List[Dict[str, Any]] = []
        skipped_non_manifold = 0
        skipped_boundary = 0
        skipped_wall = 0
        # Only planar normals are constant over the face, so only those are cached.
        face_normal_cache: Dict[str, Optional[cq.Vector]] = {}

        part_centroid = shape.val().Center()
        for face in all_faces:
            k = _face_key(face)
            if face_type_by_key[k] == "CYLINDER" and k not in wall_keys:
                row = _cylinder_bend_row(face, part_centroid, thickness)
                if row:
                    candidate_rows.append(row)

        for i in range(1, edge_face_map.Extent() + 1):
            edge = TopoDS.Edge_s(edge_face_map.FindKey(i))
            faces = [
                TopoDS.Face_s(f)
                for f in _list_from_toptools_shape_list(edge_face_map.FindFromIndex(i))
            ]
            if len(faces) < 2:
                skipped_boundary += 1
                continue
            if len(faces) > 2:
                skipped_non_manifold += 1
                continue

            f1, f2 = faces[0], faces[1]
            k1 = _face_key(f1)
            k2 = _face_key(f2)
            # Edges onto a sheet's thin edge walls are its outline, not bends.
            if k1 in wall_keys or k2 in wall_keys:
                skipped_wall += 1
                continue

            edge_pts = _edge_endpoints(edge)
            if not edge_pts:
                continue
            p1, p2 = edge_pts
            edge_len = _endpoint_distance(p1, p2)
            if edge_len < 0.5:
                continue

            edge_mid = _edge_midpoint(edge) or cq.Vector(
                (p1.x + p2.x) * 0.5,
                (p1.y + p2.y) * 0.5,
                (p1.z + p2.z) * 0.5,
            )

            def _normal(face, key):
                if face_type_by_key.get(key) != "PLANE":
                    return _get_face_normal_at_point(face, edge_mid)
                if key not in face_normal_cache:
                    face_normal_cache[key] = _get_face_normal_at_point(face, edge_mid)
                return face_normal_cache[key]

            n1 = _normal(f1, k1)
            n2 = _normal(f2, k2)
            if not n1 or not n2:
                continue

            dot = max(-1.0, min(1.0, n1.dot(n2)))
            if abs(dot) >= parallel_dot_tol:
                continue

            theta = math.degrees(math.acos(dot))
            if abs(theta - 180.0) <= flat_tol_deg or abs(theta) <= flat_tol_deg:
                continue

            bend_angle = 180.0 - theta
            if bend_angle < 2.0:
                continue

            edge_dir = (p2 - p1).normalized() if edge_len > 1e-9 else cq.Vector(1, 0, 0)
            cross = n1.cross(n2)
            signed = cross.dot(edge_dir)
            direction = "UP" if signed >= 0 else "DOWN"

            r1 = _get_cylinder_radius(f1)
            r2 = _get_cylinder_radius(f2)
            cyl_radii = [r for r in (r1, r2) if r is not None and r > 1e-6]
            radius = round(min(cyl_radii), 3) if cyl_radii else _default_radius_from_thickness(thickness)

            face_pair = _canonical_face_pair(f1, f2)
            candidate_rows.append(
                {
                    "_face_pair": face_pair,
                    "_start_v": p1,
                    "_end_v": p2,
                    "_edge_dir": edge_dir,
                    "_edge_len": edge_len,
                    "angle": round(bend_angle, 1),
                    "direction": direction,
                    "radius": radius,
                }
            )

        if len(candidate_rows) == 0:
            # Some STEP exports come in with fragmented/non-shared topology where
            # edge->face adjacency is effectively empty. Fall back to the legacy
            # cylindrical-face strategy instead of returning a hard 0 bends.
            print("[BendV2] No adjacency candidates; falling back to legacy bend detection.")
            return _post_filter_manufacturing_bends(_extract_bend_features(shape), thickness)

        # Group collinear splits: same adjacent faces + similar angle + same direction + connected.
        grouped: Dict[Tuple[str, str, str, int], List[Dict[str, Any]]] = {}
        for row in candidate_rows:
            angle_bucket = int(round(row["angle"] / angle_tol_group_deg))
            key = (row["_face_pair"][0], row["_face_pair"][1], row["direction"], angle_bucket)
            grouped.setdefault(key, []).append(row)

        merged_rows: List[Dict[str, Any]] = []
        for rows in grouped.values():
            rows_sorted = sorted(
                rows,
                key=lambda r: (
                    round(r["_start_v"].x, 3),
                    round(r["_start_v"].y, 3),
                    round(r["_start_v"].z, 3),
                ),
            )
            consumed = [False] * len(rows_sorted)
            for i, base in enumerate(rows_sorted):
                if consumed[i]:
                    continue
                batch = [base]
                consumed[i] = True
                for j in range(i + 1, len(rows_sorted)):
                    if consumed[j]:
                        continue
                    cand = rows_sorted[j]
                    if abs(cand["angle"] - base["angle"]) > angle_tol_group_deg:
                        continue
                    if not _are_collinear(base["_edge_dir"], cand["_edge_dir"]):
                        continue
                    # Must touch within tolerance to be same bend line.
                    d = min(
                        _endpoint_distance(base["_start_v"], cand["_start_v"]),
                        _endpoint_distance(base["_start_v"], cand["_end_v"]),
                        _endpoint_distance(base["_end_v"], cand["_start_v"]),
                        _endpoint_distance(base["_end_v"], cand["_end_v"]),
                    )
                    if d <= 1.0:
                        batch.append(cand)
                        consumed[j] = True

                merged_rows.append(_merge_collinear_segments(batch))

        # Stable ordering for frontend index-based hover coupling.
        merged_rows.sort(
            key=lambda r: (
                round(r["_start_v"].x, 3),
                round(r["_start_v"].y, 3),
                round(r["_start_v"].z, 3),
                round(r["_end_v"].x, 3),
                round(r["_end_v"].y, 3),
                round(r["_end_v"].z, 3),
            )
        )

        bends: List[Dict[str, Any]] = []
        for row in merged_rows:
            bends.append(
                {
                    "start": {
                        "x": round(row["_start_v"].x, 3),
                        "y": round(row["_start_v"].y, 3),
                        "z": round(row["_start_v"].z, 3),
                    },
                    "end": {
                        "x": round(row["_end_v"].x, 3),
                        "y": round(row["_end_v"].y, 3),
                        "z": round(row["_end_v"].z, 3),
                    },
                    "angle": row["angle"],
                    "direction": row["direction"],
                    "radius": round(row["radius"], 3),
                }
            )

        bends = _post_filter_manufacturing_bends(bends, thickness)
        print(
            f"[BendV2] candidates={len(candidate_rows)} merged={len(bends)} "
            f"boundarySkipped={skipped_boundary} nonManifoldSkipped={skipped_non_manifold} "
            f"wallSkipped={skipped_wall}"
        )
        return bends
    except Exception as e:
        print(f"[BendV2] Fatal: {e}")
        traceback.print_exc()
        return []


def _build_edge_face_map(shape_wrapped):
    """Build edge→face adjacency map from any B-Rep shape."""
    from OCP.TopExp import TopExp
    from OCP.TopAbs import TopAbs_FACE, TopAbs_EDGE
    from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape_wrapped, TopAbs_EDGE, TopAbs_FACE, edge_face_map)
    return edge_face_map


def _detect_thickness(shape: cq.Workplane) -> Optional[float]:
    """Detect sheet metal thickness by analyzing parallel planar face pairs."""
    print("[Thickness] Starting detection...")
    try:
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_FACE
        from OCP.TopoDS import TopoDS
        wrapped = shape.val().wrapped
        
        planar_faces = []
        exp = TopExp_Explorer(wrapped, TopAbs_FACE)
        while exp.More():
            face = TopoDS.Face_s(exp.Current())
            if _classify_face_type(face) == 'PLANE':
                from OCP.BRepAdaptor import BRepAdaptor_Surface
                adaptor = BRepAdaptor_Surface(face)
                plane = adaptor.Plane()
                normal = plane.Axis().Direction()
                loc = plane.Location()
                planar_faces.append({
                    'face': face,
                    'normal': cq.Vector(normal.X(), normal.Y(), normal.Z()),
                    'location': cq.Vector(loc.X(), loc.Y(), loc.Z()),
                    'area': cq.Face(face).Area(),
                })
            exp.Next()
        
        print(f"[Thickness] Testing {len(planar_faces)} planar faces.")
        if len(planar_faces) < 2: return None

        # Weight each parallel pair by its smaller face: the sheet's skins dominate,
        # not the many small parallel side walls (e.g. sprocket tooth flanks).
        thicknesses: Dict[float, float] = {}
        for i in range(len(planar_faces)):
            for j in range(i + 1, len(planar_faces)):
                n1 = planar_faces[i]['normal']
                n2 = planar_faces[j]['normal']
                if abs(n1.dot(n2)) > 0.99:  # Parallel
                    dist = abs(n1.dot(planar_faces[i]['location']) - n1.dot(planar_faces[j]['location']))
                    if 0.3 < dist < 15.0:
                        d = round(dist, 2)
                        weight = min(planar_faces[i]['area'], planar_faces[j]['area'])
                        thicknesses[d] = thicknesses.get(d, 0.0) + weight

        if not thicknesses: return None
        most_common = max(thicknesses, key=thicknesses.get)
        print(f"[Thickness] Detected: {most_common}mm")
        return most_common
    except Exception as e:
        print(f"[Thickness] Error: {e}")
        return None


def _validate_sheet_metal_shape(shape: cq.Workplane, thickness: Optional[float]) -> bool:
    """
    Basic sheet-metal validity checks:
    - only planar/cylindrical surfaces
    - reasonably constant thickness from parallel planar face pairs
    """
    if thickness is None or thickness <= 0:
        return False

    try:
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_FACE
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.TopoDS import TopoDS

        wrapped = shape.val().wrapped
        planar_faces = []
        exp = TopExp_Explorer(wrapped, TopAbs_FACE)
        while exp.More():
            face = TopoDS.Face_s(exp.Current())
            ftype = _classify_face_type(face)
            if ftype not in ("PLANE", "CYLINDER"):
                return False
            if ftype == "PLANE":
                plane = BRepAdaptor_Surface(face).Plane()
                normal = plane.Axis().Direction()
                loc = plane.Location()
                planar_faces.append(
                    {
                        "normal": cq.Vector(normal.X(), normal.Y(), normal.Z()).normalized(),
                        "location": cq.Vector(loc.X(), loc.Y(), loc.Z()),
                    }
                )
            exp.Next()

        if len(planar_faces) < 2:
            return False

        pair_dists = []
        for i in range(len(planar_faces)):
            for j in range(i + 1, len(planar_faces)):
                n1 = planar_faces[i]["normal"]
                n2 = planar_faces[j]["normal"]
                if abs(abs(n1.dot(n2)) - 1.0) <= 0.01:
                    dist = abs(
                        n1.dot(planar_faces[i]["location"]) - n1.dot(planar_faces[j]["location"])
                    )
                    if 0.3 < dist < 15.0:
                        pair_dists.append(dist)

        if not pair_dists:
            return False

        tol = max(0.25, thickness * 0.35)
        matches = [d for d in pair_dists if abs(d - thickness) <= tol]
        return len(matches) >= max(1, int(0.4 * len(pair_dists)))
    except Exception:
        return False


def _generate_flat_pattern_svg(shape: cq.Workplane, bends: List[Dict], thickness: Optional[float]) -> Optional[Dict[str, Any]]:
    """
    Generate a 2D top-down projection of the part as an SVG string,
    with bend lines overlaid.

    Uses OCCT's hidden line removal (HLR) algorithm to project the 3D shape
    onto the XY plane, producing a clean 2D outline.

    Returns:
        {
            "svg": "<svg>...</svg>",
            "viewBox": { "minX": ..., "minY": ..., "width": ..., "height": ... },
            "bendLines": [
                { "x1": ..., "y1": ..., "x2": ..., "y2": ..., "angle": ..., "direction": "UP"|"DOWN", "radius": ... }
            ]
        }
    or None on failure.
    """
    try:
        from OCP.gp import gp_Dir, gp_Ax2, gp_Pnt
        from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
        from OCP.HLRAlgo import HLRAlgo_Projector
        from OCP.BRepBndLib import BRepBndLib
        from OCP.Bnd import Bnd_Box
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopAbs import TopAbs_EDGE
        from OCP.BRepAdaptor import BRepAdaptor_Curve

        from OCP.TopAbs import TopAbs_FACE, TopAbs_EDGE
        from OCP.TopExp import TopExp_Explorer
        
        solid = shape.val().wrapped

        # Determine the best projection direction (V3 Orientation Logic)
        # We find the Largest Planar Face Normal. For a sheet metal part, 
        # this is almost always the main surface or base.
        proj_dir = gp_Dir(0, 0, 1)
        up_dir = gp_Dir(0, 1, 0)
        
        max_area = 0.0
        from OCP.TopoDS import TopoDS
        face_exp = TopExp_Explorer(solid, TopAbs_FACE)
        while face_exp.More():
            f = TopoDS.Face_s(face_exp.Current())
            if _classify_face_type(f) == 'PLANE':
                from OCP.BRepGProp import BRepGProp
                from OCP.GProp import GProp_GProps
                props = GProp_GProps()
                BRepGProp.SurfaceProperties_s(f, props)
                area = props.Mass()
                if area > max_area:
                    from OCP.BRepAdaptor import BRepAdaptor_Surface
                    adaptor = BRepAdaptor_Surface(f)
                    norm = adaptor.Plane().Axis().Direction()
                    # Orientation refinement
                    proj_dir = gp_Dir(norm.X(), norm.Y(), norm.Z())
                    if abs(proj_dir.Z()) < 0.9:
                        up_dir = gp_Dir(0, 0, 1)
                    else:
                        up_dir = gp_Dir(0, 1, 0)
                    max_area = area
            face_exp.Next()
            
        print(f"[DebugV3] Selected projection: ({proj_dir.X():.2f}, {proj_dir.Y():.2f}, {proj_dir.Z():.2f}) - Ref Area: {max_area:.1f}")

        # Run HLR (Hidden Line Removal) projection
        hlr = HLRBRep_Algo()
        hlr.Add(solid)

        origin = gp_Pnt(0, 0, 0)
        ax2 = gp_Ax2(origin, proj_dir, up_dir)
        projector = HLRAlgo_Projector(ax2)

        hlr.Projector(projector)
        hlr.Update()
        hlr.Hide()

        hlr_shape = HLRBRep_HLRToShape(hlr)

        # Get visible sharp edges (the main outline)
        visible_sharp = hlr_shape.VCompound()
        visible_smooth = hlr_shape.Rg1LineVCompound()
        visible_outline = hlr_shape.OutLineVCompound()

        # Collect all projected edge coordinates
        def edges_to_paths(compound):
            """Convert a TopoDS compound of projected edges into SVG path segments."""
            paths = []
            if compound is None or compound.IsNull():
                return paths
            explorer = TopExp_Explorer(compound, TopAbs_EDGE)
            while explorer.More():
                edge = TopoDS.Edge_s(explorer.Current())
                try:
                    curve = BRepAdaptor_Curve(edge)
                    n_pts = max(2, int((_edge_length(edge) or 1.0) / 0.5))  # sample every 0.5mm
                    n_pts = min(n_pts, 200)  # cap
                    u_start = curve.FirstParameter()
                    u_end = curve.LastParameter()
                    pts = []
                    for k in range(n_pts + 1):
                        u = u_start + (u_end - u_start) * k / n_pts
                        p = curve.Value(u)
                        pts.append((round(p.X(), 3), round(p.Y(), 3)))
                    if len(pts) >= 2:
                        paths.append(pts)
                except Exception:
                    pass
                explorer.Next()
            return paths

        outline_paths = edges_to_paths(visible_sharp)
        outline_paths += edges_to_paths(visible_smooth)
        outline_paths += edges_to_paths(visible_outline)

        if not outline_paths:
            print("[FlatPattern] No visible edges after HLR projection.")
            return None

        # Calculate bounding box of projected edges
        all_x = [p[0] for path in outline_paths for p in path]
        all_y = [p[1] for path in outline_paths for p in path]
        min_x, max_x = min(all_x), max(all_x)
        min_y, max_y = min(all_y), max(all_y)

        width = max_x - min_x
        height = max_y - min_y

        if width < 0.01 or height < 0.01:
            print("[FlatPattern] Degenerate projection (zero area).")
            return None

        # Add padding (10%)
        pad_x = width * 0.1
        pad_y = height * 0.1
        vb_x = min_x - pad_x
        vb_y = min_y - pad_y
        vb_w = width + 2 * pad_x
        vb_h = height + 2 * pad_y

        # Build SVG
        svg_parts = []
        svg_parts.append(
            f'<svg xmlns="http://www.w3.org/2000/svg" '
            f'viewBox="{vb_x:.3f} {vb_y:.3f} {vb_w:.3f} {vb_h:.3f}" '
            f'width="100%" height="100%" '
            f'style="background:#0f172a">'
        )

        # Outline edges
        for path in outline_paths:
            d = f"M {path[0][0]:.3f} {path[0][1]:.3f}"
            for pt in path[1:]:
                d += f" L {pt[0]:.3f} {pt[1]:.3f}"
            svg_parts.append(
                f'<path d="{d}" fill="none" stroke="#94a3b8" '
                f'stroke-width="{max(0.1, vb_w * 0.002):.4f}" '
                f'stroke-linecap="round" stroke-linejoin="round" />'
            )

        bb = shape.val().BoundingBox()
        lens = [bb.xlen, bb.ylen, bb.zlen]
        thin_axis = lens.index(min(lens))

        # Project bend lines onto the same 2D plane
        bend_lines_2d = []
        for bend in bends:
            s = bend["start"]
            e = bend["end"]

            # Project 3D coords → 2D by dropping the thin axis
            if thin_axis == 0:  # X is thin → project onto YZ
                x1, y1 = s["y"], s["z"]
                x2, y2 = e["y"], e["z"]
            elif thin_axis == 1:  # Y is thin → project onto XZ
                x1, y1 = s["x"], s["z"]
                x2, y2 = e["x"], e["z"]
            else:  # Z is thin → project onto XY
                x1, y1 = s["x"], s["y"]
                x2, y2 = e["x"], e["y"]

            bl = {
                "x1": round(x1, 3), "y1": round(y1, 3),
                "x2": round(x2, 3), "y2": round(y2, 3),
                "angle": bend["angle"],
                "direction": bend["direction"],
                "radius": bend["radius"],
            }
            bend_lines_2d.append(bl)

            # Draw bend line on SVG
            color = "#3B82F6" if bend["direction"] == "UP" else "#F97316"
            dash = "" if bend["direction"] == "UP" else f'stroke-dasharray="{vb_w * 0.01:.3f} {vb_w * 0.005:.3f}"'
            sw = max(0.15, vb_w * 0.003)
            svg_parts.append(
                f'<line x1="{x1:.3f}" y1="{y1:.3f}" x2="{x2:.3f}" y2="{y2:.3f}" '
                f'stroke="{color}" stroke-width="{sw:.4f}" '
                f'stroke-linecap="round" opacity="0.85" '
                f'{dash} '
                f'data-angle="{bend["angle"]}" data-direction="{bend["direction"]}" '
                f'data-radius="{bend["radius"]}" />'
            )

        svg_parts.append('</svg>')
        svg_string = '\n'.join(svg_parts)

        result = {
            "svg": svg_string,
            "viewBox": {
                "minX": round(vb_x, 3),
                "minY": round(vb_y, 3),
                "width": round(vb_w, 3),
                "height": round(vb_h, 3),
            },
            "bendLines": bend_lines_2d,
        }

        print(f"[FlatPattern] Generated SVG: {len(outline_paths)} edges, "
              f"{len(bend_lines_2d)} bend lines, "
              f"viewBox={vb_w:.1f}x{vb_h:.1f}")
        return result

    except Exception as e:
        print(f"[FlatPattern] Generation error: {e}")
        traceback.print_exc()
        return None


def _analyze_step_bends(step_bytes: bytes) -> dict:
    """
    Full bend analysis pipeline:
    1. Import STEP → CadQuery shape
    2. Detect bends via V2 topology algorithm
    3. Detect sheet metal thickness
    4. Generate 2D flat pattern SVG
    5. Return structured result
    """
    t0 = time.perf_counter()

    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as f:
        f.write(step_bytes)
        step_path = f.name

    try:
        shape = cq.importers.importStep(step_path)
        if shape is None or shape.val() is None:
            raise ValueError("STEP file could not be parsed.")

        # 1. Bend detection
        bends = _extract_bend_features_v2(shape)

        # 2. Thickness detection
        thickness = _detect_thickness(shape)

        # 3. Flat pattern (2D projection + bend lines)
        flat_pattern = _generate_flat_pattern_svg(shape, bends, thickness)

        # 4. Bounding box
        bounding_box = _exact_bounding_box(shape)

        elapsed_ms = int((time.perf_counter() - t0) * 1000)
        print(
            f"[analyze-bends] OK — {len(bends)} bends, "
            f"thickness={thickness}, {elapsed_ms} ms"
        )

        return {
            "bends": bends,
            "detectedThickness": thickness,
            "flatPattern": flat_pattern,
            "boundingBox": bounding_box,
        }

    finally:
        _safe_unlink(step_path)

# ── Constants ─────────────────────────────────────────────────────────────────

MAX_FILE_SIZE = 100 * 1024 * 1024  # 100 MB
ACCEPTED_EXTENSIONS = {".step", ".stp"}

# Tessellation quality — balance speed vs mesh detail.
# Linear deflection 0.1 mm gives good quality for most mechanical parts.
# Set via env vars to tune without redeploy.
LINEAR_TOLERANCE: float = float(os.getenv("CAD_LINEAR_TOLERANCE", "0.1"))
ANGULAR_TOLERANCE: float = float(os.getenv("CAD_ANGULAR_TOLERANCE", "0.5"))


# ── Application lifecycle ─────────────────────────────────────────────────────

@asynccontextmanager
async def lifespan(app: FastAPI):
    """Warm up CadQuery / OCCT kernel on startup so the first request is fast."""
    print("[CAD Converter] Warming up OCCT kernel…")
    try:
        # Create a tiny dummy box — forces OCCT to JIT-initialise.
        _ = cq.Workplane("XY").box(1, 1, 1)
        print("[CAD Converter] OCCT kernel ready ✓")
    except Exception as exc:  # pragma: no cover
        print(f"[CAD Converter] Kernel warm-up warning: {exc}")
    yield
    print("[CAD Converter] Shutting down.")


# ── FastAPI app ───────────────────────────────────────────────────────────────

app = FastAPI(
    title="MechHub CAD Converter",
    description="STEP → STL conversion service powered by CadQuery / OpenCASCADE",
    version="1.0.0",
    lifespan=lifespan,
)

# Reject unauthorised /convert uploads before their body is read. Registered
# before CORS so CORS stays outermost (preflights + CORS headers on 401s).
def _service_only(authorization: str) -> str:
    require_service_token(authorization)
    return "service"


app.add_middleware(
    RequireCallerMiddleware,
    paths={
        "/convert": authorize_convert,
        "/analyze-cnc": _service_only,
        "/internal/analyze-cnc": _service_only,
        "/internal/analyze-sheet": _service_only,
        "/internal/analyze-print": _service_only,
    },
)
convert_quota = ConvertQuota.from_env()

# CORS — allow the MechHub web app (production + local dev) to call directly.
# Restrict `allow_origins` to specific domains in production for tighter security.
allowed_origins = os.getenv(
    "CORS_ORIGINS",
    "https://mechhub.in,https://www.mechhub.in,https://studio.mechhub.in,http://localhost:3000,http://localhost:9002",
).split(",")

app.add_middleware(
    CORSMiddleware,
    allow_origins=[o.strip() for o in allowed_origins],
    allow_credentials=False,
    allow_methods=["GET", "POST", "OPTIONS"],
    allow_headers=["*"],
)


# ── Helpers ───────────────────────────────────────────────────────────────────

def _exact_bounding_box(shape) -> Dict[str, float]:
    """Bounding box from the B-rep geometry, ignoring any mesh: once a shape has been
    tessellated (STL export, HLR) CadQuery's BoundingBox() is padded by every face's
    triangulation tolerance — +22 mm per axis on a 400-face sprocket."""
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box

    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.val().wrapped, box, False, False)
    x0, y0, z0, x1, y1, z1 = box.Get()
    return {"x": round(x1 - x0, 3), "y": round(y1 - y0, 3), "z": round(z1 - z0, 3)}


def _solid_bounding_box(solid) -> Dict[str, float]:
    """Exact B-rep bounding box of one solid (see _exact_bounding_box)."""
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box

    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(solid.wrapped, box, False, False)
    x0, y0, z0, x1, y1, z1 = box.Get()
    return {"x": round(x1 - x0, 3), "y": round(y1 - y0, 3), "z": round(z1 - z0, 3)}


def _bodies(shape, triangle_count: int) -> List[Dict[str, Any]]:
    """Each solid in a multi-body STEP (an assembly or a multi-body part), so buyers
    can see the separate parts their design is made of. Empty for a single body.

    Call after the STL export: the faces then carry the triangulation the STL was
    written from. The STL lists faces solid by solid in this same order, so each
    body's triangles are one run: triangleStart/triangleCount locate it in the STL.
    If the counts don't add up (loose faces or shells besides the solids) the runs
    are left out and only the sizes are returned.
    """
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location

    solids = shape.solids().vals()
    if len(solids) < 2:
        return []
    bodies: List[Dict[str, Any]] = []
    start = 0
    for i, solid in enumerate(solids):
        count = 0
        for face in solid.Faces():
            tri = BRep_Tool.Triangulation_s(face.wrapped, TopLoc_Location())
            count += tri.NbTriangles() if tri is not None else 0
        bodies.append({
            "index": i,
            "boundingBox": _solid_bounding_box(solid),
            "volumeMm3": round(solid.Volume(), 1),
            "triangleStart": start,
            "triangleCount": count,
        })
        start += count
    if start != triangle_count:
        for body in bodies:
            del body["triangleStart"], body["triangleCount"]
    return bodies


def _count_triangles(stl_bytes: bytes) -> int:
    """Parse STL header to extract triangle count. Handles binary and ASCII."""
    if len(stl_bytes) < 84:
        return 0
    
    # ASCII STL check: starts with 'solid'
    if stl_bytes.startswith(b"solid"):
        # CadQuery writes ASCII STL: one "facet normal" line per triangle
        return stl_bytes.count(b"facet normal")
        
    (count,) = struct.unpack_from("<I", stl_bytes, 80)
    return count


def _convert_step_to_stl(step_bytes: bytes) -> dict:
    """Core conversion: raw STEP bytes → dict with stl/boundingBox/triangleCount.

    Uses CadQuery's importers/exporters which wrap the same OCCT B-Rep engine
    as Onshape, FreeCAD, and commercial CAD tools.

    Returns:
        {
            "stl":          str,   # base64-encoded binary STL
            "triangleCount": int,
            "boundingBox":  {"x": float, "y": float, "z": float}  # mm
        }

    Raises:
        ValueError: if the STEP file is corrupt or unreadable.
    """
    t0 = time.perf_counter()

    # Write STEP bytes to a temp file — CadQuery's STEP importer works on paths.
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as step_f:
        step_f.write(step_bytes)
        step_path = step_f.name

    stl_path = step_path.replace(".step", ".stl")

    try:
        # ── Import STEP ──────────────────────────────────────────────────────
        shape = cq.importers.importStep(step_path)

        # ── Validate ─────────────────────────────────────────────────────────
        if shape is None or shape.val() is None:
            raise ValueError(
                "STEP file could not be parsed. "
                "Ensure it is a valid AP214/AP242 file."
            )

        # ── Tessellate + export binary STL ───────────────────────────────────
        cq.exporters.export(
            shape,
            stl_path,
            exportType=cq.exporters.ExportTypes.STL,
            tolerance=LINEAR_TOLERANCE,
            angularTolerance=ANGULAR_TOLERANCE,
        )

        # ── Read STL ─────────────────────────────────────────────────────────
        with open(stl_path, "rb") as stl_f:
            stl_bytes_out = stl_f.read()

        # ── Bounding box (mm) ─────────────────────────────────────────────────
        bounding_box = _exact_bounding_box(shape)

        triangle_count = _count_triangles(stl_bytes_out)
        stl_b64 = base64.b64encode(stl_bytes_out).decode("utf-8")

        elapsed_ms = int((time.perf_counter() - t0) * 1000)
        print(
            f"[convert] OK — {triangle_count:,} triangles, "
            f"bbox={bounding_box}, {elapsed_ms} ms"
        )

        # ── Feature Extraction ───────────────────────────────────────────────
        bodies = _bodies(shape, triangle_count)
        hole_features = _extract_hole_features(shape)
        # Use V2 bend detection by default for better reliability
        bend_features = _extract_bend_features_v2(shape)
        thickness = _detect_thickness(shape)
        flat_pattern = _generate_flat_pattern_svg(shape, bend_features, thickness)

        return {
            "stl": stl_b64,
            "triangleCount": triangle_count,
            "boundingBox": bounding_box,
            "holes": hole_features,
            "bends": bend_features,
            "detectedThickness": thickness,
            "flatPattern": flat_pattern,
            "bodies": bodies,
        }

    finally:
        # Always clean up temp files, even if conversion fails.
        _safe_unlink(step_path)
        _safe_unlink(stl_path)


def _safe_unlink(path: str) -> None:
    """Delete a file silently if it exists."""
    try:
        os.unlink(path)
    except OSError:
        pass


# ── Async Conversion Job Store & S3 Helpers ─────────────────────────────────────

class ConversionJobStore:
    """
    Manages conversion job states in Firestore 'conversionJobs' collection,
    with an in-memory thread-safe dictionary fallback for local development.
    """

    # The memory copy holds results (base64 STL); keep only the newest jobs (P6-07)
    MEMORY_JOBS = 50

    def __init__(self):
        self._memory_store: Dict[str, Dict[str, Any]] = {}
        self._lock = Lock()
        self._db = None

        try:
            project_id = (
                os.getenv("FIREBASE_PROJECT_ID")
                or os.getenv("GCP_PROJECT")
                or os.getenv("GOOGLE_CLOUD_PROJECT")
            )
            client_email = os.getenv("FIREBASE_CLIENT_EMAIL")
            private_key = os.getenv("FIREBASE_PRIVATE_KEY")

            if project_id:
                from google.cloud import firestore

                if client_email and private_key:
                    from google.oauth2 import service_account

                    formatted_key = private_key.replace("\\n", "\n")
                    info = {
                        "type": "service_account",
                        "project_id": project_id,
                        "client_email": client_email,
                        "private_key": formatted_key,
                    }
                    creds = service_account.Credentials.from_service_account_info(info)
                    self._db = firestore.Client(project=project_id, credentials=creds)
                    print(f"[JobStore] Firestore client connected with service account for project: {project_id}")
                else:
                    self._db = firestore.Client(project=project_id)
                    print(f"[JobStore] Firestore client connected for project: {project_id}")
            else:
                print("[JobStore] No project_id found, using thread-safe in-memory store.")
                self._db = None
        except Exception as exc:
            self._db = None
            print(f"[JobStore] Firestore initialization skipped (using in-memory store): {exc}")

    def create_job(self, job_id: str, file_name: str, file_size: int, owner: str) -> dict:
        """`owner` is the caller id from RequireCallerMiddleware ("user:<uid>" or
        "service"); only that caller may read the job back (see /status)."""
        now = datetime.datetime.now(datetime.timezone.utc).isoformat()
        job_data = {
            "jobId": job_id,
            "status": "queued",
            "fileName": file_name,
            "fileSize": file_size,
            "owner": owner,
            "createdAt": now,
            "updatedAt": now,
            "result": None,
            "error": None,
        }

        with self._lock:
            self._memory_store[job_id] = job_data.copy()
            self._evict()

        if self._db:
            try:
                self._db.collection("conversionJobs").document(job_id).set(job_data)
            except Exception as exc:
                print(f"[JobStore] Error writing job to Firestore: {exc}")

        return job_data

    def update_job(self, job_id: str, updates: dict) -> dict:
        now = datetime.datetime.now(datetime.timezone.utc).isoformat()
        updates["updatedAt"] = now

        with self._lock:
            if job_id in self._memory_store:
                self._memory_store[job_id].update(updates)
                current = self._memory_store[job_id].copy()
            else:
                current = updates.copy()
                self._memory_store[job_id] = current
                self._evict()

        if self._db:
            try:
                self._db.collection("conversionJobs").document(job_id).update(updates)
            except Exception as exc:
                print(f"[JobStore] Error updating job in Firestore: {exc}")

        return current

    def _evict(self):
        """Drops the oldest jobs past MEMORY_JOBS (dicts keep insertion order). Lock held."""
        while len(self._memory_store) > self.MEMORY_JOBS:
            del self._memory_store[next(iter(self._memory_store))]

    @property
    def mode(self) -> str:
        """'firestore' when jobs are shared across replicas, else 'memory' (single replica only)."""
        return "firestore" if self._db else "memory"

    def get_job(self, job_id: str) -> Optional[dict]:
        # With Firestore, it is the source of truth: another replica may be running
        # this job, so a copy held here would go stale. Memory is only a fallback.
        if self._db:
            try:
                doc = self._db.collection("conversionJobs").document(job_id).get()
                if doc.exists:
                    return doc.to_dict()
            except Exception as exc:
                print(f"[JobStore] Error reading job from Firestore: {exc}")

        with self._lock:
            if job_id in self._memory_store:
                return self._memory_store[job_id].copy()
        return None


job_store = ConversionJobStore()


def _process_conversion_job_bg(job_id: str, step_bytes: bytes, filename: str):
    """Background task executing the CadQuery conversion and updating job status."""
    print(f"[Async Job {job_id}] Processing started for '{filename}' ({len(step_bytes):,} bytes)...")
    job_store.update_job(job_id, {"status": "processing"})

    try:
        # Customers' CAD files are never copied to storage here: preview
        # conversions are transient and the result goes back through /status.
        # (Copies used to land in AWS_S3_BUCKET — a public bucket — with their
        # URLs returned by the then-unauthenticated /status endpoint.)
        result = _convert_step_to_stl(step_bytes)

        job_store.update_job(job_id, {
            "status": "done",
            "result": result,
        })
        print(f"[Async Job {job_id}] Completed successfully!")

    except Exception as exc:
        err_text = str(exc)
        print(f"[Async Job {job_id}] Failed: {err_text}")
        traceback.print_exc()
        job_store.update_job(job_id, {
            "status": "failed",
            "error": err_text,
        })


def _run_conversion_job(job_id: str, step_bytes: bytes, filename: str, caller: str):
    """Background job wrapper that always frees the caller's quota slot."""
    try:
        _process_conversion_job_bg(job_id, step_bytes, filename)
    finally:
        convert_quota.release(caller)


# ── Routes ────────────────────────────────────────────────────────────────────

@app.get("/", tags=["ops"])
def root() -> dict:
    """Root endpoint — provides service status and quick links."""
    return {
        "service": "MechHub CAD Converter",
        "status": "online",
        "version": app.version,
        "endpoints": {
            "health": "/health",
            "convert": "/convert [POST]",
            "analyzeCnc": "/analyze-cnc [POST, service token]",
            "analyzeCncInternal": "/internal/analyze-cnc [POST, service token]",
            "analyzeSheetInternal": "/internal/analyze-sheet [POST, service token]",
            "analyzePrintInternal": "/internal/analyze-print [POST, service token]",
            "status": "/status/{jobId} [GET]",
        }
    }


@app.get("/health", tags=["ops"])
def health() -> dict:
    """Liveness probe — Railway / Docker health check hits this.
    jobStore must read "firestore" before running more than one replica:
    with "memory", a status poll that reaches another replica can't find the job."""
    return {"status": "ok", "version": app.version, "jobStore": job_store.mode}


async def _read_step_upload(file: UploadFile) -> Tuple[str, bytes]:
    """Validate extension and size of an uploaded STEP file; return (name, bytes)."""
    filename: str = file.filename or "upload"
    ext = os.path.splitext(filename.lower())[1]
    if ext not in ACCEPTED_EXTENSIONS:
        raise HTTPException(
            status_code=400,
            detail=f'Unsupported file type "{ext}". Please upload a .step or .stp file.',
        )

    # Starlette spooled the part to disk; refuse an oversize one before reading it into memory (P6-07)
    if (file.size or 0) > MAX_FILE_SIZE:
        raise HTTPException(status_code=413, detail="File too large. Maximum is 100 MB.")
    content = await file.read()
    if len(content) == 0:
        raise HTTPException(status_code=400, detail="Empty file received.")
    if len(content) > MAX_FILE_SIZE:
        size_mb = len(content) / 1_048_576
        raise HTTPException(
            status_code=413,
            detail=f"File too large ({size_mb:.1f} MB). Maximum is 100 MB.",
        )
    return filename, content


@app.post("/convert", tags=["conversion"])
async def convert(
    request: Request,
    background_tasks: BackgroundTasks,
    file: UploadFile = File(...),
    sync: bool = Query(False, description="Set to true for synchronous conversion")
) -> JSONResponse:
    """Convert an uploaded STEP file to a base64-encoded binary STL.

    Default mode: Asynchronous HTTP 202 returning `{ "jobId": "...", "status": "queued" }`.
    The client polls `/status/{jobId}` until completed.
    Pass `?sync=true` for direct inline conversion.

    Requires `Authorization: Bearer <ticket>` (checked by RequireCallerMiddleware);
    each caller is limited by `convert_quota`.
    """
    caller = getattr(request.state, "caller", None)
    if not caller:  # middleware not in front of this route — fail closed
        raise HTTPException(status_code=401, detail="Sign in to convert CAD files.")

    filename, content = await _read_step_upload(file)
    convert_quota.acquire(caller)

    # ── Synchronous override fallback ───────────────────────────────────────
    if sync:
        try:
            # OCCT work is CPU-bound — keep it off the event loop.
            result = await run_in_threadpool(_convert_step_to_stl, content)
            return JSONResponse(content=result)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        except Exception as exc:
            print(f"[convert sync] Error: {exc}")
            traceback.print_exc()
            raise HTTPException(status_code=500, detail=f"Conversion failed: {exc}") from exc
        finally:
            convert_quota.release(caller)

    # ── Default Async Flow ──────────────────────────────────────────────────
    try:
        job_id = uuid.uuid4().hex
        job_store.create_job(job_id, filename, len(content), owner=caller)
        background_tasks.add_task(_run_conversion_job, job_id, content, filename, caller)
    except Exception:
        convert_quota.release(caller)
        raise

    return JSONResponse(
        status_code=202,
        content={
            "jobId": job_id,
            "status": "queued",
            "fileName": filename,
            "fileSize": len(content),
            "createdAt": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        },
    )


# Never returned by /status: who owns the job, and the S3 links older jobs stored.
_PRIVATE_JOB_FIELDS = ("owner", "fileUrl", "resultUrl")


@app.get("/status/{job_id}", tags=["conversion"])
def get_job_status(job_id: str, authorization: Optional[str] = Header(default=None)) -> JSONResponse:
    """Retrieve async CAD conversion job status and result payload.

    Same credentials as /convert (a user's convert ticket, or the service token).
    A user sees only jobs they created — any other id is "not found", so job ids
    can't be used to read someone else's geometry.
    """
    caller = authorize_convert(authorization or "")
    job = job_store.get_job(job_id)
    if not job or (caller != SERVICE_CALLER and job.get("owner") != caller):
        raise HTTPException(status_code=404, detail=f"Job '{job_id}' not found.")
    return JSONResponse(content={k: v for k, v in job.items() if k not in _PRIVATE_JOB_FIELDS})


# At most this many analyses run at once (P6-07). The slot is held in the worker
# thread, so a request the caller abandons still counts until its work stops.
ANALYSIS_SLOTS = BoundedSemaphore(max(1, int(os.getenv("ANALYSIS_CONCURRENCY", "2"))))


def _bounded(fn, *args):
    with ANALYSIS_SLOTS:
        return fn(*args)


async def _run_cnc_analysis(filename: str, content: bytes) -> JSONResponse:
    try:
        # OCCT work is CPU-bound — keep it off the event loop.
        result = await run_in_threadpool(_bounded, analyze_step_cnc, content)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    except Exception as exc:
        print(f"[analyze-cnc] Error on {filename}: {exc}")
        traceback.print_exc()
        raise HTTPException(status_code=500, detail=f"CNC analysis failed: {exc}") from exc

    print(
        f"[analyze-cnc] OK — {filename}: {result['process']['recommended']}, "
        f"{result['setups']['count']} setups, {result['analysisMs']} ms"
    )
    return JSONResponse(content=result)


@app.post("/analyze-cnc", tags=["costing"], dependencies=[Depends(require_service_token)])
async def analyze_cnc(file: UploadFile = File(...)) -> JSONResponse:
    """Analyse an uploaded STEP part for CNC costing (service token required).

    Returns stock selection, removed volume, setup count, turning detection,
    per-material machining-time estimates and DFM issues. Material-agnostic:
    the web app prices any material / quantity from one analysis.
    """
    filename, content = await _read_step_upload(file)
    return await _run_cnc_analysis(filename, content)


class AnalyzeCncUrlRequest(BaseModel):
    fileUrl: str = Field(..., min_length=1, max_length=4096)
    fileName: str = Field(..., min_length=1, max_length=255)


@app.post(
    "/internal/analyze-cnc",
    tags=["costing"],
    dependencies=[Depends(require_service_token)],
)
async def analyze_cnc_from_url(body: AnalyzeCncUrlRequest) -> JSONResponse:
    """Analyse a STEP part the web app uploaded to S3 (service token required).

    The web app authenticates the customer, presigns a short-lived GET URL for
    their upload and calls here; the file never passes through the web app.
    """
    ext = os.path.splitext(body.fileName.lower())[1]
    if ext not in ACCEPTED_EXTENSIONS:
        raise HTTPException(
            status_code=400,
            detail=f'Unsupported file type "{ext}". Please upload a .step or .stp file.',
        )
    validate_file_url(body.fileUrl)

    content = await run_in_threadpool(fetch_file, body.fileUrl, MAX_FILE_SIZE)
    if len(content) == 0:
        raise HTTPException(status_code=400, detail="Empty file received.")
    return await _run_cnc_analysis(body.fileName, content)


PRINT_EXTENSIONS = {".step", ".stp", ".stl", ".obj"}


async def _fetch_for_analysis(body: AnalyzeCncUrlRequest, allowed: set, label: str) -> bytes:
    ext = os.path.splitext(body.fileName.lower())[1]
    if ext not in allowed:
        raise HTTPException(
            status_code=400,
            detail=f'Unsupported file type "{ext}" for {label}. Upload {", ".join(sorted(allowed))}.',
        )
    validate_file_url(body.fileUrl)
    content = await run_in_threadpool(fetch_file, body.fileUrl, MAX_FILE_SIZE)
    if len(content) == 0:
        raise HTTPException(status_code=400, detail="Empty file received.")
    return content


async def _run_analysis(label: str, filename: str, fn, *args) -> JSONResponse:
    try:
        # OCCT / mesh work is CPU-bound — keep it off the event loop.
        result = await run_in_threadpool(_bounded, fn, *args)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    except Exception as exc:
        print(f"[{label}] Error on {filename}: {exc}")
        traceback.print_exc()
        raise HTTPException(status_code=500, detail=f"{label} failed: {exc}") from exc
    print(f"[{label}] OK — {filename}, {result['analysisMs']} ms")
    return JSONResponse(content=result)


SHEET_EXTENSIONS = ACCEPTED_EXTENSIONS | {".dxf"}

# A DXF is a flat profile with no thickness. It is extruded by this nominal
# amount so the solid-based sheet analysis can measure it: flat area = volume / t
# and cut length = edge area / t come out exact for any t.
DXF_NOMINAL_THICKNESS_MM = 1.0


def _dxf_unflip_ocs(msp) -> None:
    """2D entities drawn with extrusion (0, 0, -1) — common in SolidWorks exports — store
    X mirrored in their OCS; CadQuery's DXF reader treats it as world X. Rewrite them in WCS."""
    for e in msp:
        kind = e.dxftype()
        if kind not in ("CIRCLE", "ARC", "LWPOLYLINE"):
            continue
        ex, ey, ez = e.dxf.extrusion
        if ez >= 0 or abs(ex) > 1e-9 or abs(ey) > 1e-9:
            continue
        if kind == "LWPOLYLINE":
            pts = [(-x, y, s, en, -b) for x, y, s, en, b in e.get_points("xyseb")]
            e.set_points(pts, "xyseb")
        else:
            cx, cy, cz = e.dxf.center
            e.dxf.center = (-cx, cy, cz)
            if kind == "ARC":  # mirroring in X reverses the sweep
                start, end = e.dxf.start_angle, e.dxf.end_angle
                e.dxf.start_angle, e.dxf.end_angle = 180.0 - end, 180.0 - start
        e.dxf.extrusion = (0.0, 0.0, 1.0)


def analyze_dxf_sheet(dxf_bytes: bytes) -> Dict[str, Any]:
    """DXF profile → /internal/analyze-sheet body, marked profileOnly (the customer
    picks the thickness). Units are taken as millimetres. Raises ValueError on bad input."""
    with tempfile.NamedTemporaryFile(suffix=".dxf", delete=False) as f:
        f.write(dxf_bytes)
        dxf_path = f.name
    try:
        try:
            doc = ezdxf.readfile(dxf_path)
        except Exception as exc:
            raise ValueError("DXF file could not be read. Save it as an ASCII DXF and try again.") from exc
        # importDXF builds faces per layer and fails on any open wire, so CAD flat
        # patterns (holes on INTERIOR_PROFILES, open lines on BEND / etch layers) break.
        # Join edges across all layers instead, and keep only closed contours.
        _dxf_unflip_ocs(doc.modelspace())
        wires = [w for w in _dxf_convert(list(doc.modelspace()), 1e-6) if w.IsClosed()]
        contours = []
        for w in wires:
            try:
                face = cq.Face.makeFromWires(w)
            except Exception:
                continue
            if face.isValid() and face.Area() > 0:
                contours.append((face, w))
        if not contours:
            raise ValueError(
                "No closed outline found in the DXF. Laser parts need closed contours — "
                "join open lines into a closed profile."
            )
        # Largest first; a contour inside an odd number of larger ones is a hole.
        # Booleans keep this independent of each contour's winding direction.
        contours.sort(key=lambda c: c[0].Area(), reverse=True)
        up = cq.Vector(0, 0, DXF_NOMINAL_THICKNESS_MM)
        body = None
        for i, (_, w) in enumerate(contours):
            point = w.startPoint().toPnt()
            depth = sum(
                1 for bigger, _ in contours[:i]
                if BRepClass_FaceClassifier(bigger.wrapped, point, 1e-6).State() == TopAbs_IN
            )
            # Extrude from wires: CadQuery 2.1 (production) can't extrude pending faces.
            slab = cq.Solid.extrudeLinear(w, [], up)
            if body is None:
                body = slab
            elif depth % 2:
                body = body.cut(slab)
            else:
                body = body.fuse(slab)
        solid = cq.Workplane("XY").add(body.Solids())
        result = analyze_sheet_workplane(solid, [], thickness_mm=DXF_NOMINAL_THICKNESS_MM)
        result["profileOnly"] = True
        return result
    finally:
        try:
            os.unlink(dxf_path)
        except OSError:
            pass


def _analyze_sheet_file(file_name: str, content: bytes) -> Dict[str, Any]:
    if os.path.splitext(file_name.lower())[1] == ".dxf":
        return analyze_dxf_sheet(content)
    return analyze_step_sheet(content, _extract_bend_features_v2)


@app.post(
    "/internal/analyze-sheet",
    tags=["costing"],
    dependencies=[Depends(require_service_token)],
)
async def analyze_sheet_from_url(body: AnalyzeCncUrlRequest) -> JSONResponse:
    """Sheet-metal facts for laser + bending + tapping costing (service token required):
    thickness, flat blank area, cut length, pierces, through holes and bends.
    A DXF is a flat profile: no bends, and thickness is chosen by the customer."""
    content = await _fetch_for_analysis(body, SHEET_EXTENSIONS, "sheet metal costing")
    return await _run_analysis("analyze-sheet", body.fileName, _analyze_sheet_file, body.fileName, content)


@app.post(
    "/internal/analyze-print",
    tags=["costing"],
    dependencies=[Depends(require_service_token)],
)
async def analyze_print_from_url(body: AnalyzeCncUrlRequest) -> JSONResponse:
    """FDM print facts (service token required): volume, surface area, and size on
    the bed + support volume for each of the six axis-up orientations."""
    content = await _fetch_for_analysis(body, PRINT_EXTENSIONS, "3D print costing")
    return await _run_analysis("analyze-print", body.fileName, analyze_print_file, body.fileName, content)


@app.post(
    "/internal/split-step",
    tags=["conversion"],
    dependencies=[Depends(require_service_token)],
)
async def split_step_from_url(body: AnalyzeCncUrlRequest) -> JSONResponse:
    """One STEP per distinct body of a multi-body STEP (service token required), so
    each can be added and priced as its own part. Identical bodies come back once,
    with a count. 422 for a single body or too many distinct parts."""
    content = await _fetch_for_analysis(body, ACCEPTED_EXTENSIONS, "splitting into parts")
    return await _run_analysis("split-step", body.fileName, split_step, content)


@app.post(
    "/internal/drawing-ingest",
    tags=["drawings"],
    dependencies=[Depends(require_service_token)],
)
async def drawing_ingest_from_url(body: AnalyzeCncUrlRequest) -> JSONResponse:
    """A PDF engineering drawing, every page turned upright (service token required):
    rotation applied, upright image, high-resolution tiles, text with positions,
    linework box, and an upright copy of the PDF. 422 for an encrypted PDF, more
    than 10 pages or over 20 MB (P7-02)."""
    content = await _fetch_for_analysis(body, {".pdf"}, "reading drawings")
    return await _run_analysis("drawing-ingest", body.fileName, ingest_drawing, content)
