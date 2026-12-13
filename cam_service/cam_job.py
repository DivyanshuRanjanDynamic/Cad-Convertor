"""FreeCAD CAM job: one STEP file in, toolpaths per setup out (vendor CAM, FreeCAD engine).

Run by server.py in its own freecadcmd process (one per job, killed on timeout):
    CAM_STEP=part.step CAM_OUT=out_dir CAM_OPTIONS=options.json freecadcmd -c "exec(open('cam_job.py').read())"
(paths in the environment: freecadcmd tries to open every file named on its command line)

options.json: {"endMills": [12, 6, ...], "drills": [2.5, ...] or "drillRange": {"min", "max", "step"},
              "allowanceMm": 2, "maxPoints": 400000}
Writes out_dir/result.json:
    setups: side, tool axis, work offset (G54...), zero at the stock's top front-left corner
    ops:    tool, faces it cuts, points + rapid flags in the PART's coordinates (for the
            viewer and stock sim), and G-code body lines in the SETUP's coordinates (for
            the studio's own post; FreeCAD's legacy Fanuc post breaks drill cycles)
    skipped: what no cutter in the library fits or reaches, with the reason

Learned in the spike (cad-converter/spikes/freecad_cam/README.md):
- FreeCAD 1.0's face op returns nothing headless: facing is a plain zigzag here.
- Adaptive needs ForceInsideOut = False to enter open steps from outside.
- A face's box overstates L-shaped floors: try cutters from big to small until one gives a path.
- Micro cutters on deep floors make huge programs: each cutter only goes 3×D (under Ø3)
  or 4×D deep, and the whole job stops adding ops past maxPoints.
"""

import json
import math
import os
import sys
import time
import traceback

import FreeCAD as App
import Part

import Path
import Path.Main.Job as PathJob
import Path.Op.Adaptive as PathAdaptive
import Path.Op.Drilling as PathDrilling
import Path.Op.Helix as PathHelix
import Path.Op.Profile as PathProfile
import Path.Tool.Bit as PathToolBit
import Path.Tool.Controller as PathToolController
import PathScripts.PathUtils as PathUtils

ENGINE = "freecad-1.0"
VERSION = 3  # 2: setups carry toSetup; 3: sliver faces aren't floors

# Headless: with several tool controllers FreeCAD asks the user to pick one; take the first
# (each op's tool controller is set right after it's created)
PathUtils.findToolController = lambda obj, proxy, name=None: (PathUtils.getToolControllers(obj, proxy) or [None])[0]

# ── Inputs ────────────────────────────────────────────────────────────────
STEP, OUT, OPTIONS = os.environ["CAM_STEP"], os.environ["CAM_OUT"], os.environ["CAM_OPTIONS"]
os.makedirs(OUT, exist_ok=True)
opts = json.load(open(OPTIONS))

SHAPES = os.path.join(App.getHomePath(), "Mod", "CAM", "Tools", "Shape")
END_MILLS = sorted({float(d) for d in opts.get("endMills") or [12, 10, 6, 4, 3, 2, 1]}, reverse=True)
_dr = opts.get("drillRange")
if _dr:
    _n = int(round((_dr["max"] - _dr["min"]) / _dr["step"]))
    DRILLS = [round(_dr["min"] + k * _dr["step"], 2) for k in range(_n + 1)]
else:
    DRILLS = sorted({float(d) for d in opts.get("drills") or [2.5, 3.3, 4.2, 5, 6.8, 8.5, 10.2]})
ALLOWANCE = max(0.5, min(5.0, float(opts.get("allowanceMm", 2))))
MAX_POINTS = int(opts.get("maxPoints", 400000))
FACE_TOOL = max(END_MILLS)
TOL = 1e-3
DRILL_FIT_MM = 0.6  # a drill within this of the hole size drills it; else it's helix-milled
SLIVER_AREA = 1.0  # mm²: a horizontal face smaller than this isn't a floor to machine
SLIVER_WIDTH = 0.1  # mm


def reach(dia):
    """How deep a cutter may go below the part top: 3×D under Ø3, else 4×D (long-series)."""
    return dia * (3 if dia < 3 else 4)


result = {"engine": ENGINE, "version": VERSION, "setups": [], "ops": [], "skipped": [], "errors": []}
t0 = time.time()
points_used = 0

# ── Model ─────────────────────────────────────────────────────────────────
shape = Part.Shape()
shape.read(STEP)
bb = shape.BoundBox
result["box"] = [bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax]
result["faces"] = len(shape.Faces)

DIRS = [
    ("+Z", App.Vector(0, 0, 1)), ("-Z", App.Vector(0, 0, -1)),
    ("+X", App.Vector(1, 0, 0)), ("-X", App.Vector(-1, 0, 0)),
    ("+Y", App.Vector(0, 1, 0)), ("-Y", App.Vector(0, -1, 0)),
]
OFFSETS = ["G54", "G55", "G56", "G57", "G58", "G59"]


def _mid(f):
    u0, u1, v0, v1 = f.ParameterRange
    return (u0 + u1) / 2, (v0 + v1) / 2


def is_plane(f):
    return f.Surface.__class__.__name__ == "Plane"


def floor_faces(s, top_z):
    """Planar faces facing +Z below the top: pocket floors and steps."""
    return [i for i, f in enumerate(s.Faces)
            if is_plane(f) and f.normalAt(*_mid(f)).z > 0.999 and f.BoundBox.ZMax < top_z - 0.05]


def hole_faces(s):
    """Cylindrical faces along Z that are holes (material outside): (index, dia, top z, bottom z).

    A hole's wall wraps at least half way round, often in several faces; a concave fillet is a
    quarter turn. So arcs are summed per axis and radius, and one face stands for the hole."""
    groups = {}
    for i, f in enumerate(s.Faces):
        su = f.Surface
        if su.__class__.__name__ != "Cylinder" or abs(abs(su.Axis.z) - 1) > 1e-6:
            continue
        u, v = _mid(f)
        p, n, c = f.valueAt(u, v), f.normalAt(u, v), su.Center
        to_axis = App.Vector(c.x - p.x, c.y - p.y, 0)
        if to_axis.Length < TOL or n.dot(to_axis) <= 0:
            continue
        u0, u1, _, _ = f.ParameterRange
        key = (round(c.x, 2), round(c.y, 2), round(su.Radius, 3))
        g = groups.setdefault(key, {"i": i, "dia": 2 * su.Radius, "span": 0.0, "top": -1e9, "bot": 1e9})
        g["span"] += u1 - u0
        g["top"] = max(g["top"], f.BoundBox.ZMax)
        g["bot"] = min(g["bot"], f.BoundBox.ZMin)
    return [(g["i"], g["dia"], g["top"], g["bot"]) for g in groups.values() if g["span"] >= math.pi * 0.99]


def open_above(s, solid_above, top):
    """Nothing of the part above this solid's footprint, up to the top."""
    try:
        return s.common(solid_above).Volume < 1e-3
    except Exception:
        return False


def make_tc(job, kind, dia, number):
    bit = PathToolBit.Factory.Create(f"{kind}_{dia:g}", os.path.join(SHAPES, "drill.fcstd" if kind == "drill" else "endmill.fcstd"))
    bit.Diameter = dia
    if kind != "drill":
        bit.CuttingEdgeHeight = max(reach(dia), 3)
        bit.Length = max(reach(dia) + 10, 30)
    # Speeds don't change the geometry: the studio sets them from the shop's cutting data
    tc = PathToolController.Create(f"T{number} {kind} {dia:g}", bit, number)
    tc.SpindleSpeed = 10000
    tc.HorizFeed = "1000 mm/min"
    tc.VertFeed = "300 mm/min"
    job.Proxy.addToolController(tc)
    return tc


# ── Path commands → points (part coords) and G-code lines (setup coords) ─────
CYCLES = ("G73", "G81", "G82", "G83")


def sample(op, back):
    """Points + rapid flags in part coords (arcs split every 5°), and the op's G-code lines."""
    pts, rapid, lines = [], [], []
    pos = App.Vector(0, 0, 0)
    have = False

    def push(q, fast):
        nonlocal have
        if not have:
            w = back.multVec(pos)
            pts.extend((w.x, w.y, w.z))
            have = True
        w = back.multVec(q)
        pts.extend((w.x, w.y, w.z))
        rapid.append(1 if fast else 0)

    for cmd in op.Path.Commands:
        name = cmd.Name.upper()
        p = cmd.Parameters
        if name.startswith("("):
            continue
        lines.append(cmd.toGCode())
        if name in ("G0", "G00", "G1", "G01", "G2", "G02", "G3", "G03"):
            nxt = App.Vector(p.get("X", pos.x), p.get("Y", pos.y), p.get("Z", pos.z))
            if name in ("G2", "G02", "G3", "G03") and ("I" in p or "J" in p):
                cx, cy = pos.x + p.get("I", 0), pos.y + p.get("J", 0)
                a0 = math.atan2(pos.y - cy, pos.x - cx)
                a1 = math.atan2(nxt.y - cy, nxt.x - cx)
                r = math.hypot(pos.x - cx, pos.y - cy)
                sweep = a1 - a0
                if name in ("G2", "G02") and sweep >= 0:
                    sweep -= 2 * math.pi
                if name in ("G3", "G03") and sweep <= 0:
                    sweep += 2 * math.pi
                n = max(2, int(abs(sweep) / math.radians(5)))
                for k in range(1, n + 1):
                    a = a0 + sweep * k / n
                    push(App.Vector(cx + r * math.cos(a), cy + r * math.sin(a), pos.z + (nxt.z - pos.z) * k / n), False)
            else:
                push(nxt, name in ("G0", "G00"))
            pos = nxt
        elif name in CYCLES:
            x, y = p.get("X", pos.x), p.get("Y", pos.y)
            r, z = p.get("R", pos.z), p.get("Z", pos.z)
            for q, fast in ((App.Vector(x, y, pos.z), 1), (App.Vector(x, y, r), 1), (App.Vector(x, y, z), 0), (App.Vector(x, y, r), 1)):
                push(q, fast)
            pos = App.Vector(x, y, r)
    return [round(v, 3) for v in pts], rapid, lines


def zigzag(stb, z, safe, dia):
    """Facing: one pass at z over the stock top, 60% stepover, entering from outside."""
    r, so = dia / 2, dia * 0.6
    y = stb.YMin + r * 0.4
    x0, x1 = stb.XMin - r - 2, stb.XMax + r + 2
    pts, rapid = [App.Vector(x0, y, safe), App.Vector(x0, y, z)], [1]
    left = True
    while True:
        xe = x1 if left else x0
        pts.append(App.Vector(xe, y, z)); rapid.append(0)
        if y >= stb.YMax - r * 0.4:
            break
        y = min(y + so, stb.YMax - r * 0.4)
        pts.append(App.Vector(xe, y, z)); rapid.append(0)
        left = not left
    pts.append(App.Vector(pts[-1].x, pts[-1].y, safe)); rapid.append(1)
    return pts, rapid


def f3(v):
    return f"{v:.3f}".rstrip("0").rstrip(".") if abs(v) >= 5e-4 else "0"


# ── Setups ────────────────────────────────────────────────────────────────
# A side is a setup when it reaches floors or holes nothing covers from above; top and
# bottom always (facing). Features done from an earlier side aren't cut again.
done_faces = set()
seq = 0

for label, d in DIRS:
    rot = App.Rotation(d, App.Vector(0, 0, 1))
    s = shape.copy()
    s.Placement = App.Placement(App.Vector(), rot).multiply(s.Placement)
    s = s.copy()
    sb = s.BoundBox
    top, bottom = label == "+Z", label == "-Z"
    # Program zero: the stock's top, front-left corner
    above = ALLOWANCE if top or bottom else 0.5
    shift = App.Vector(-(sb.XMin - ALLOWANCE), -(sb.YMin - ALLOWANCE), -(sb.ZMax + above))
    s.translate(shift)
    sb = s.BoundBox
    to_setup = App.Placement(shift, App.Rotation()).multiply(App.Placement(App.Vector(), rot))
    back = to_setup.inverse().toMatrix()

    floors = []
    for i in floor_faces(s, sb.ZMax):
        if i in done_faces:
            continue
        f = s.Faces[i]
        # Hairline faces where fillets and chamfers meet aren't floors to machine
        if f.Area < SLIVER_AREA or min(f.BoundBox.XLength, f.BoundBox.YLength) < SLIVER_WIDTH:
            result["slivers"] = result.get("slivers", 0) + 1
            continue
        if open_above(s, f.extrude(App.Vector(0, 0, sb.ZMax + 5 - f.BoundBox.ZMax)).translate(App.Vector(0, 0, 0.01)), sb.ZMax):
            floors.append(i)
    holes = []
    for h in hole_faces(s):
        if h[0] in done_faces:
            continue
        c = s.Faces[h[0]].Surface.Center
        cyl = Part.makeCylinder(max(h[1] / 2 - 0.05, 0.05), sb.ZMax + 5 - h[2], App.Vector(c.x, c.y, h[2] + 0.01))
        if open_above(s, cyl, sb.ZMax):
            holes.append(h)
    if not (top or bottom or floors or holes):
        continue

    t_setup = time.time()
    index = len(result["setups"])
    setup = {"index": index, "side": label, "axis": [d.x, d.y, d.z], "workOffset": OFFSETS[min(index, 5)],
             # Part → this setup's program coordinates (row-major 4×4), so ops made elsewhere
             # (the studio's estimated ones) can be posted with the same zero
             "toSetup": [round(v, 9) for v in to_setup.toMatrix().A],
             "floors": len(floors), "holes": len(holes)}
    doc = App.newDocument(f"setup{index}")
    try:
        model = doc.addObject("Part::Feature", "Model")
        model.Shape = s
        doc.recompute()
        job = PathJob.Create("Job", [model], None)
        job.Stock.ExtXneg = job.Stock.ExtXpos = ALLOWANCE
        job.Stock.ExtYneg = job.Stock.ExtYpos = ALLOWANCE
        job.Stock.ExtZneg = 0
        job.Stock.ExtZpos = above
        job.SetupSheet.SafeHeightOffset = 5
        job.SetupSheet.ClearanceHeightOffset = 10
        doc.recompute()
        base = job.Model.Group[0]
        tcs = {}

        def tc_for(kind, dia):
            if (kind, dia) not in tcs:
                tcs[(kind, dia)] = make_tc(job, kind, dia, len(tcs) + 1)
            return tcs[(kind, dia)]

        tc_for("endmill", FACE_TOOL)  # ops need a tool controller in the job to be created
        made = []  # (op kind, FreeCAD op, faces, depth)

        def skip(reason, faces=()):
            result["skipped"].append({"side": label, "reason": reason, "faces": list(faces)})

        # Roughing: per open floor, the largest end mill that fits it and reaches it
        for i in floors:
            fb = s.Faces[i].BoundBox
            width = min(fb.XLength, fb.YLength)
            depth = max(0.0, -above - fb.ZMax)  # below the part's top (stock top is Z0)
            fits = [t for t in END_MILLS if t <= width * 0.9]
            reaching = [t for t in fits if reach(t) >= depth]
            if not fits:
                skip(f"Floor {width:.2f} mm wide: no end mill in the library fits", [i]); continue
            if not reaching:
                skip(f"Floor {depth:.1f} mm deep: the end mills that fit (Ø{fits[0]:g} and under) can't reach it", [i]); continue
            got = None
            for dia in reaching:
                op = PathAdaptive.Create(f"Adaptive_F{i + 1}_{dia:g}")
                op.ToolController = tc_for("endmill", dia)
                op.Base = [(base, [f"Face{i + 1}"])]
                op.Side = "Inside"
                op.OperationType = "Clearing"
                op.StepOver = 20
                op.StepDown = max(0.3, min(dia, 6.0))
                op.FinishingProfile = True
                op.ForceInsideOut = False
                op.HelixDiameterLimit = dia * 0.5
                doc.recompute()
                if op.Path and len(op.Path.Commands) > 2:
                    got = op
                    break
                doc.removeObject(op.Name)
            if got:
                made.append(("ADAPTIVE", got, [i], depth))
            else:
                skip(f"Floor {width:.2f} mm wide: FreeCAD found no path for the end mills that fit", [i])

        # Outline profile, from the top only
        if top:
            op = PathProfile.Create("Profile")
            op.ToolController = tc_for("endmill", min(10.0, FACE_TOOL))
            op.processPerimeter = True
            op.processHoles = False
            op.processCircles = False
            op.Side = "Outside"
            made.append(("PROFILE", op, [], sb.ZLength))

        # Holes: a drill within 0.6 mm drills it (one op per size), else helix-milled
        by_drill = {}
        for i, dia, ztop, zbot in holes:
            drill = max((t for t in DRILLS if t <= dia + 0.05), default=None)
            if drill is not None and abs(drill - dia) <= DRILL_FIT_MM:
                by_drill.setdefault(drill, []).append(i)
                continue
            em = next((t for t in END_MILLS if t <= dia * 0.8 and reach(t) >= -above - zbot), None)
            if em is None:
                skip(f"Hole Ø{dia:.2f}: no drill or end mill in the library fits and reaches it", [i]); continue
            op = PathHelix.Create(f"Helix_F{i + 1}")
            op.ToolController = tc_for("endmill", em)
            op.Base = [(base, [f"Face{i + 1}"])]
            made.append(("HELIX", op, [i], -above - zbot))
        for drill, faces in sorted(by_drill.items()):
            op = PathDrilling.Create(f"Drill_{drill:g}")
            op.ToolController = tc_for("drill", drill)
            op.Base = [(base, [f"Face{i + 1}" for i in faces])]
            op.PeckEnabled = True
            op.PeckDepth = drill * 1.5
            made.append(("DRILL", op, faces, 0))
        doc.recompute()

        def add(kind, tool_kind, dia, pts, rapid, lines, faces, name):
            global seq, points_used
            n = len(pts) // 3
            if points_used + n > MAX_POINTS:
                skip(f"{name}: the program would pass {MAX_POINTS:,} moves; left out of the preview", faces)
                return
            points_used += n
            seq += 1
            result["ops"].append({
                "seq": f"S{index + 1}.{seq}.{kind}", "setup": index, "op": kind, "name": name,
                "tool": {"kind": tool_kind, "diameterMm": dia}, "faces": faces,
                "axis": [d.x, d.y, d.z], "points": pts, "rapid": rapid, "gcode": lines,
            })

        # Facing first: top and bottom, at the part's face
        if top or bottom:
            stb = job.Stock.Shape.BoundBox
            fp, fr = zigzag(stb, sb.ZMax, stb.ZMax + 5, FACE_TOOL)
            flat = []
            for q in fp:
                w = back.multVec(q)
                flat += [round(w.x, 3), round(w.y, 3), round(w.z, 3)]
            lines = [f"{'G0' if (k == 0 or fr[k - 1]) else 'G1'} X{f3(q.x)} Y{f3(q.y)} Z{f3(q.z)}" for k, q in enumerate(fp)]
            add("FACE", "end_mill", FACE_TOOL, flat, fr, lines, [], "Face")

        # FreeCAD 1.0's drill op moves to each hole with G0 X Y, then calls the cycle without
        # them: carry X Y into the cycle so a post can write one block per hole
        for kind, op, faces, depth in made:
            if not op.Path or len(op.Path.Commands) <= 2:
                skip(f"{op.Label}: FreeCAD returned no path", faces)
                continue
            if kind == "DRILL":
                fixed, xy = [], {}
                for c in op.Path.Commands:
                    prm = dict(c.Parameters)
                    if c.Name in ("G0", "G00") and ("X" in prm or "Y" in prm):
                        xy.update({k: prm[k] for k in ("X", "Y") if k in prm})
                    if c.Name in CYCLES and "X" not in prm and xy:
                        prm.update(xy)
                    fixed.append(Path.Command(c.Name, prm))
                op.Path = Path.Path(fixed)
            pts, rapid, lines = sample(op, back)
            tool = op.ToolController.Tool
            add(kind, "drill" if kind == "DRILL" else "end_mill", float(tool.Diameter), pts, rapid, lines, faces, op.Label)
    except Exception as e:  # report and carry on with the next side
        result["errors"].append(f"{label}: {e!r}: {traceback.format_exc()[-800:]}")
    setup["seconds"] = round(time.time() - t_setup, 1)
    result["setups"].append(setup)
    done_faces.update(floors)
    done_faces.update(h[0] for h in holes)
    App.closeDocument(doc.Name)

result["points"] = points_used
result["seconds"] = round(time.time() - t0, 1)
json.dump(result, open(os.path.join(OUT, "result.json"), "w"))
print(json.dumps({k: result[k] for k in ("seconds", "points", "errors")} | {"ops": len(result["ops"]), "skipped": len(result["skipped"])}))
