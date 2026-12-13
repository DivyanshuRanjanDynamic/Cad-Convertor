"""FreeCAD CAM spike: STEP in, toolpaths + G-code out, with no GUI.

Run inside the spike image:
    freecadcmd -c "exec(open('/work/cam_job.py').read())" -- part.step out_dir

Picks the setups from the faces each side can see, finds the features with
plain B-rep rules (floors, holes, outline), builds one FreeCAD CAM job per
setup (face, adaptive roughing, profile, drilling) and writes:
    out_dir/paths.json  toolpaths in the part's own coordinates, per op
    out_dir/setup_N.nc  Fanuc G-code per setup, from FreeCAD's fanuc post
    out_dir/report.json timings, op counts, what was skipped and why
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
import Path.Main.Stock as PathStock
import Path.Op.Adaptive as PathAdaptive
import Path.Op.Drilling as PathDrilling
import Path.Op.MillFace as PathMillFace
import Path.Op.Profile as PathProfile
import Path.Op.Helix as PathHelix
import Path.Tool.Bit as PathToolBit
import Path.Tool.Controller as PathToolController
from Path.Post.Processor import PostProcessor
import PathScripts.PathUtils as PathUtils

# Headless: with several tool controllers FreeCAD asks the user to pick one; take the first
# (each op's tool controller is set right after it's created)
PathUtils.findToolController = lambda obj, proxy, name=None: (PathUtils.getToolControllers(obj, proxy) or [None])[0]

if os.environ.get("CAM_DEBUG"):
    for m in os.environ["CAM_DEBUG"].split(","):
        Path.Log.setLevel(Path.Log.Level.DEBUG, m)

# ── Inputs ────────────────────────────────────────────────────────────────
args = [a for a in sys.argv if a not in ("-c",)]
args = args[args.index("--") + 1 :] if "--" in args else args[-2:]
STEP, OUT = args[0], args[1]
os.makedirs(OUT, exist_ok=True)

SHAPES = os.path.join(App.getHomePath(), "Mod", "CAM", "Tools", "Shape")
ALU = {"vc": 300.0, "fz": 0.05, "drill_vc": 90.0, "drill_f": 0.15}
MAX_RPM = 12000
STOCK_MM = 2.0  # stock allowance on every side
TOL = 1e-3

# A small shop tool library: end mills and drills, as the Cost Master tools give them
END_MILLS = [12.0, 10.0, 6.0, 4.0, 3.0, 2.0, 1.0, 0.8, 0.5]
DRILLS = [2.5, 3.3, 3.4, 4.0, 4.2, 4.5, 5.0, 5.5, 6.0, 6.8, 8.0, 8.5, 10.0, 10.2, 12.0]

report = {"file": os.path.basename(STEP), "setups": [], "skipped": [], "errors": []}
t0 = time.time()

# ── Model ─────────────────────────────────────────────────────────────────
shape = Part.Shape()
shape.read(STEP)
shape = shape.removeSplitter() if hasattr(shape, "removeSplitter") else shape
bb = shape.BoundBox
report["box"] = [bb.XLength, bb.YLength, bb.ZLength]
report["faces"] = len(shape.Faces)

# Setup directions: unit vectors the tool comes down along (part coords)
DIRS = {
    "+Z": App.Vector(0, 0, 1), "-Z": App.Vector(0, 0, -1),
    "+X": App.Vector(1, 0, 0), "-X": App.Vector(-1, 0, 0),
    "+Y": App.Vector(0, 1, 0), "-Y": App.Vector(0, -1, 0),
}


def rotation_to_top(d):
    """Rotation taking direction d to +Z (the machine's spindle axis)."""
    return App.Rotation(d, App.Vector(0, 0, 1))


def floor_faces(s, top_z):
    """Planar faces facing +Z below the top: pocket floors and steps."""
    out = []
    for i, f in enumerate(s.Faces):
        if f.Surface.__class__.__name__ != "Plane":
            continue
        n = f.normalAt(*_mid(f))
        if n.z > 0.999 and f.BoundBox.ZMax < top_z - 0.05:
            out.append(i)
    return out


def hole_faces(s):
    """Cylindrical faces along Z that are holes (material outside): (index, dia, top z, bottom z)."""
    out = []
    for i, f in enumerate(s.Faces):
        su = f.Surface
        if su.__class__.__name__ != "Cylinder":
            continue
        if abs(abs(su.Axis.z) - 1) > 1e-6:
            continue
        # A hole's face normal points toward its axis
        u, v = _mid(f)
        p = f.valueAt(u, v)
        n = f.normalAt(u, v)
        c = su.Center
        to_axis = App.Vector(c.x - p.x, c.y - p.y, 0)
        if to_axis.Length < TOL or n.dot(to_axis) <= 0:
            continue
        if f.Orientation == "Reversed":
            pass
        out.append((i, 2 * su.Radius, f.BoundBox.ZMax, f.BoundBox.ZMin))
    return out


def _mid(f):
    u0, u1, v0, v1 = f.ParameterRange
    return (u0 + u1) / 2, (v0 + v1) / 2


def speeds(kind, dia):
    scale = min(1.5, max(0.2, dia / 10))
    if kind == "drill":
        rpm = min(ALU["drill_vc"] * 1000 / (math.pi * dia), MAX_RPM)
        return rpm, rpm * ALU["drill_f"] * scale
    rpm = min(ALU["vc"] * 1000 / (math.pi * dia), MAX_RPM)
    flutes = 2 if dia < 3 else 3
    return rpm, rpm * flutes * ALU["fz"] * scale


def make_tc(job, kind, dia, number):
    shape_file = os.path.join(SHAPES, "drill.fcstd" if kind == "drill" else "endmill.fcstd")
    bit = PathToolBit.Factory.Create(f"{kind}_{dia:g}", shape_file)
    bit.Diameter = dia
    # The Fanuc post reads the old tool field ToolType (Tap/Drill/EndMill)
    bit.addProperty("App::PropertyString", "ToolType")
    bit.ToolType = "Drill" if kind == "drill" else "EndMill"
    if kind != "drill":
        bit.CuttingEdgeHeight = max(3 * dia, 10)
        bit.Length = max(4 * dia, 30)
    tc = PathToolController.Create(f"T{number} {kind} {dia:g}", bit, number)
    rpm, feed = speeds(kind, dia)
    tc.SpindleSpeed = round(rpm)
    tc.HorizFeed = f"{feed:.0f} mm/min"
    tc.VertFeed = f"{feed / 3:.0f} mm/min"
    tc.HorizRapid = "5000 mm/min"
    tc.VertRapid = "3000 mm/min"
    job.Proxy.addToolController(tc)
    return tc


# ── Path → points (part coordinates) ──────────────────────────────────────
def path_points(op, back):
    """Sample an op's commands into points + rapid flags, arcs split at 5°. back: machine→part."""
    pts, rapid = [], []
    pos = App.Vector(0, 0, 0)
    have = False
    for cmd in op.Path.Commands:
        name = cmd.Name.upper()
        p = cmd.Parameters
        if name in ("G0", "G00", "G1", "G01", "G2", "G02", "G3", "G03"):
            nxt = App.Vector(p.get("X", pos.x), p.get("Y", pos.y), p.get("Z", pos.z))
            seg = []
            if name in ("G2", "G02", "G3", "G03") and ("I" in p or "J" in p):
                cx, cy = pos.x + p.get("I", 0), pos.y + p.get("J", 0)
                a0 = math.atan2(pos.y - cy, pos.x - cx)
                a1 = math.atan2(nxt.y - cy, nxt.x - cx)
                r = math.hypot(pos.x - cx, pos.y - cy)
                cw = name in ("G2", "G02")
                sweep = a1 - a0
                if cw and sweep >= 0:
                    sweep -= 2 * math.pi
                if not cw and sweep <= 0:
                    sweep += 2 * math.pi
                n = max(2, int(abs(sweep) / math.radians(5)))
                for k in range(1, n + 1):
                    a = a0 + sweep * k / n
                    z = pos.z + (nxt.z - pos.z) * k / n
                    seg.append(App.Vector(cx + r * math.cos(a), cy + r * math.sin(a), z))
            else:
                seg.append(nxt)
            fast = name in ("G0", "G00")
            if not have:
                pts.append(back.multVec(pos if pos.Length else seg[0]))
                have = True
            for q in seg:
                pts.append(back.multVec(q))
                rapid.append(1 if fast else 0)
            pos = nxt
        elif name.startswith("G8") and name not in ("G80",):
            # Canned drill cycle: rapid over, feed to Z, back to R
            x, y = p.get("X", pos.x), p.get("Y", pos.y)
            r, z = p.get("R", pos.z), p.get("Z", pos.z)
            for q, fast in ((App.Vector(x, y, pos.z), 1), (App.Vector(x, y, r), 1), (App.Vector(x, y, z), 0), (App.Vector(x, y, r), 1)):
                if not have:
                    pts.append(back.multVec(pos))
                    have = True
                pts.append(back.multVec(q))
                rapid.append(fast)
            pos = App.Vector(x, y, r)
    flat = []
    for q in pts:
        flat += [round(q.x, 3), round(q.y, 3), round(q.z, 3)]
    return flat, rapid


# ── Setups ────────────────────────────────────────────────────────────────
# A side is a setup when it has floors or holes the top-down view reaches.
# Faces already done from an earlier setup are not cut again.
done_faces = set()
ops_out = []
tool_no = 0
seq = 0

for label, d in DIRS.items():
    rot = rotation_to_top(d)
    pl = App.Placement(App.Vector(0, 0, 0), rot)
    s = shape.copy()
    s.Placement = pl.multiply(s.Placement)
    s = s.copy()  # bake the placement
    sb = s.BoundBox
    floors = [i for i in floor_faces(s, sb.ZMax) if i not in done_faces]
    holes = [h for h in hole_faces(s) if h[0] not in done_faces and h[2] > sb.ZMax - 1e-3 - 1e9 * 0]
    # Holes reached from this side: their top is open to +Z (nothing above them)
    reach = []
    for h in holes:
        f = s.Faces[h[0]]
        c = f.Surface.Center
        above = Part.makeCylinder(max(h[1] / 2 - 0.05, 0.05), sb.ZMax + 5 - h[2], App.Vector(c.x, c.y, h[2] + 0.01))
        if s.common(above).Volume < 1e-3:
            reach.append(h)
    open_floors = []
    for i in floors:
        f = s.Faces[i]
        prism = f.extrude(App.Vector(0, 0, sb.ZMax + 5 - f.BoundBox.ZMax))
        try:
            hit = s.common(prism.translate(App.Vector(0, 0, 0.01)) or prism).Volume
        except Exception:
            hit = 1
        if hit < 1e-3:
            open_floors.append(i)
    first = label == "+Z"
    bottom = label == "-Z"
    if not first and not bottom and not open_floors and not reach:
        continue

    t_setup = time.time()
    setup = {"side": label, "floors": len(open_floors), "holes": len(reach), "ops": []}
    doc = App.newDocument(f"setup_{label.replace('+', 'p').replace('-', 'm')}")
    model = doc.addObject("Part::Feature", "Model")
    model.Shape = s
    doc.recompute()
    try:
        job = PathJob.Create("Job", [model], None)
        # Stock: the part's box plus the allowance on every side
        job.Stock.ExtXneg = job.Stock.ExtXpos = STOCK_MM
        job.Stock.ExtYneg = job.Stock.ExtYpos = STOCK_MM
        job.Stock.ExtZneg = 0 if not first else STOCK_MM
        job.Stock.ExtZpos = STOCK_MM if first or bottom else 0.5
        job.SetupSheet.SafeHeightOffset = 5
        job.SetupSheet.ClearanceHeightOffset = 10
        doc.recompute()
        base = job.Model.Group[0]
        # Pick the tool controllers this setup needs
        tcs = {}

        def tc_for(kind, dia):
            global tool_no
            key = (kind, dia)
            if key not in tcs:
                tool_no += 1
                tcs[key] = make_tc(job, kind, dia, tool_no)
            return tcs[key]

        # An op needs a tool controller in the job before it can be created
        tc_for("endmill", 12.0 if first else 6.0)

        made = []
        # 1. Face the top. FreeCAD 1.0's face op returns no path without its GUI (its
        # section lands on the envelope's bottom face), so the spike writes a plain
        # zigzag: one pass at the part top across the stock, 60% stepover.
        own = []
        if first or bottom:
            stb = job.Stock.Shape.BoundBox
            r, so = 6.0, 7.2
            z, safe = sb.ZMax, stb.ZMax + 5
            y = stb.YMin + r * 0.4
            pts = [App.Vector(stb.XMin - r - 2, y, safe), App.Vector(stb.XMin - r - 2, y, z)]
            rapid = [1]
            left = True
            while True:
                x_end = stb.XMax + r + 2 if left else stb.XMin - r - 2
                pts.append(App.Vector(x_end, y, z)); rapid.append(0)
                if y >= stb.YMax - r * 0.4:
                    break
                y = min(y + so, stb.YMax - r * 0.4)
                pts.append(App.Vector(x_end, y, z)); rapid.append(0)
                left = not left
            pts.append(App.Vector(pts[-1].x, pts[-1].y, safe)); rapid.append(1)
            own.append(("FACE", 12.0, pts, rapid))

        # 2. Adaptive roughing of each open floor: the largest end mill FreeCAD can fit.
        # A face's box overstates an L-shaped or narrow floor, so try sizes until one gives a path.
        for i in open_floors:
            fb = s.Faces[i].BoundBox
            width = min(fb.XLength, fb.YLength)
            got = None
            for dia in [t for t in END_MILLS if t <= width * 0.9]:
                aop = PathAdaptive.Create(f"Adaptive_F{i + 1}_{dia:g}")
                aop.ToolController = tc_for("endmill", dia)
                aop.Base = [(base, [f"Face{i + 1}"])]
                aop.Side = "Inside"
                aop.OperationType = "Clearing"
                aop.UseOutline = os.environ.get("CAM_OUTLINE") == "1"
                aop.StepOver = 20
                aop.StepDown = max(0.5, min(dia, 6.0))
                aop.FinishingProfile = True
                # Enter from outside the stock where the region is open; spiral in only when closed
                aop.ForceInsideOut = False
                aop.HelixDiameterLimit = dia * 0.5
                doc.recompute()
                if aop.Path and len(aop.Path.Commands) > 2:
                    got = aop
                    break
                doc.removeObject(aop.Name)
            if got:
                made.append(("ADAPTIVE", got))
            else:
                report["skipped"].append(f"{label}: floor {width:.2f} mm wide (Face{i + 1}): no end mill in the library fits")
        # 3. Outer profile, only from the first side
        if first:
            pop = PathProfile.Create("Profile")
            pop.ToolController = tc_for("endmill", 10.0)
            pop.processPerimeter = True
            pop.processHoles = False
            pop.processCircles = False
            pop.Side = "Outside"
            made.append(("PROFILE", pop))
        # 4. Drill the holes this side reaches, one op per drill size
        by_drill = {}
        for i, dia, ztop, zbot in reach:
            drill = max((t for t in DRILLS if t <= dia + 0.05), default=None)
            if drill is None or abs(drill - dia) > 0.6:
                # Too big (or odd) to drill: helix-mill it with the largest end mill under 80% of it
                em = next((t for t in END_MILLS if t <= dia * 0.8), None)
                if em is None:
                    report["skipped"].append(f"{label}: hole {dia:.2f} mm: no drill or end mill fits")
                    continue
                hop = PathHelix.Create(f"Helix_F{i + 1}")
                hop.ToolController = tc_for("endmill", em)
                hop.Base = [(base, [f"Face{i + 1}"])]
                made.append(("HELIX", hop))
                continue
            by_drill.setdefault(drill, []).append(i)
        for drill, faces in sorted(by_drill.items()):
            dop = PathDrilling.Create(f"Drill_{drill:g}")
            dop.ToolController = tc_for("drill", drill)
            dop.Base = [(base, [f"Face{i + 1}" for i in faces])]
            dop.PeckEnabled = True
            dop.PeckDepth = drill * 1.5
            made.append(("DRILL", dop))

        doc.recompute()
        back = pl.inverse().toMatrix()
        for kind, dia, pts, rapid in own:
            seq += 1
            flat = []
            for q in pts:
                w = back.multVec(q)
                flat += [round(w.x, 3), round(w.y, 3), round(w.z, 3)]
            rpm, feed = speeds("endmill", dia)
            ops_out.append({"seq": f"{label}.{seq}.{kind}", "op": kind, "toolDiameterMm": dia, "rpm": rpm, "feed": feed,
                            "axis": [d.x, d.y, d.z], "points": flat, "rapid": rapid})
            setup["ops"].append({"op": kind, "name": "Face (zigzag)", "tool": f"endmill {dia:g}", "commands": len(pts)})
        for kind, op in made:
            cmds = len(op.Path.Commands) if op.Path else 0
            info = {"op": kind, "name": op.Label, "tool": op.ToolController.Label, "commands": cmds}
            if cmds == 0:
                info["error"] = "no path"
            for k in ("StartDepth", "FinalDepth", "StepDown", "SafeHeight", "ClearanceHeight"):
                if hasattr(op, k):
                    info[k] = str(getattr(op, k))
            info["first"] = [c.toGCode() for c in op.Path.Commands[:4]] if op.Path else []
            setup["ops"].append(info)
            if cmds:
                seq += 1
                pts, rapid = path_points(op, back)
                tc = op.ToolController
                ops_out.append({
                    "seq": f"{label}.{seq}.{kind}",
                    "op": kind,
                    "toolDiameterMm": float(tc.Tool.Diameter),
                    "rpm": float(tc.SpindleSpeed),
                    "feed": float(tc.HorizFeed.getValueAs("mm/min")),
                    "axis": [d.x, d.y, d.z],
                    "points": pts,
                    "rapid": rapid,
                })
        # FreeCAD 1.0's drill op moves to each hole with G0 X Y, then calls G8x with no X Y;
        # the legacy Fanuc post drops those G0 moves, so carry X Y into each cycle line.
        for kind, op in made:
            if kind != "DRILL" or not op.Path:
                continue
            fixed, xy = [], {}
            for c in op.Path.Commands:
                prm = dict(c.Parameters)
                if c.Name in ("G0", "G00") and ("X" in prm or "Y" in prm):
                    xy.update({k: prm[k] for k in ("X", "Y") if k in prm})
                if c.Name in ("G81", "G82", "G83", "G73") and "X" not in prm and xy:
                    prm.update(xy)
                fixed.append(Path.Command(c.Name, prm))
            op.Path = Path.Path(fixed)

        # Post: Fanuc
        post_list = []
        last_tc = None
        for kind, op in made:
            if not op.Path or not op.Path.Commands:
                continue
            if op.ToolController is not last_tc:
                post_list.append(op.ToolController)
                last_tc = op.ToolController
            post_list.append(op)
        nc = os.path.join(OUT, f"setup_{label.replace('+', 'p').replace('-', 'm')}.nc")
        import importlib.util
        spec = importlib.util.spec_from_file_location("fanuc_post", os.path.join(App.getHomePath(), "Mod", "CAM", "Path", "Post", "scripts", "fanuc_post.py"))
        fanuc = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fanuc)
        fanuc.export(post_list, nc, "--no-show-editor")
        setup["gcode_lines"] = sum(1 for _ in open(nc)) if os.path.exists(nc) else 0
    except Exception as e:  # keep going: the spike reports every failure
        report["errors"].append(f"{label}: {e!r}")
        report["errors"].append(traceback.format_exc()[-1500:])
    setup["seconds"] = round(time.time() - t_setup, 1)
    report["setups"].append(setup)
    done_faces.update(open_floors)
    done_faces.update(h[0] for h in reach)
    App.closeDocument(doc.Name)

report["seconds"] = round(time.time() - t0, 1)
verts, tris = shape.tessellate(0.05)
mesh = {"positions": [round(c, 4) for v in verts for c in (v.x, v.y, v.z)], "index": [i for t in tris for i in t]}
json.dump({"ops": ops_out, "mesh": mesh, "box": [bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax]}, open(os.path.join(OUT, "paths.json"), "w"))
json.dump(report, open(os.path.join(OUT, "report.json"), "w"), indent=1)
print(json.dumps(report, indent=1))
