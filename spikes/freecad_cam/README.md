# FreeCAD CAM test (vendor CAM)

Can a proven open-source CAM engine generate MechHub's toolpaths and G-code from a STEP
file, with no screen and no user? Run 2026-12-13 on three parts: newattempt (16 mm
intricate part), 90° Puncher part D, TC-001 Holder block.

**Result: go, with three conditions (below).** FreeCAD's adaptive roughing, outline
profile, drilling and helix ops work headless and cut nothing they shouldn't; its facing op
and its Fanuc post don't.

## Files

| File | What it is |
|---|---|
| `Dockerfile` | Test image `mechhub-cam-spike`: FreeCAD 1.0 from conda-forge (4.5 GB). Ubuntu 24.04 has no FreeCAD package. |
| `cam_job.py` | STEP → setups → FreeCAD CAM jobs → `out/<part>/paths.json`, `setup_*.nc`, `report.json` |
| `run.sh` | `run.sh <part file in /parts> <out name>` inside the image |
| `show.py` | Prints a run's report |
| `studio/src/lib/cam/_fc.scratch.test.ts` | Replays FreeCAD's paths and ours through our stock sim (skipped unless `F` and `P` are set) |

```sh
docker build -t mechhub-cam-spike .
docker run --rm -v "$PWD:/work" -v "<folder with STEP files>:/parts" mechhub-cam-spike sh /work/run.sh part.step part
# then, from studio/: P=<our converter JSON for the part> F=<out/part> npx vitest run src/lib/cam/_fc.scratch.test.ts
```

## What the script does

1. Reads the STEP file and tries each side (+Z, −Z, ±X, ±Y). A side is a setup when it reaches
   floors or holes nothing covers from above (+Z and −Z always, for facing).
2. Per setup: facing (own zigzag, see below), **adaptive roughing** of each floor with the largest
   end mill that fits (tries sizes Ø12 → Ø0.5 until FreeCAD returns a path), **outline profile**
   from the top, **peck drilling** grouped by drill size, **helix milling** for holes no drill fits.
3. Writes the toolpaths in the part's own coordinates and Fanuc G-code per setup.

## Results

Replayed through our stock simulation on the same part mesh. "Over part" is stock left minus
the part's volume (0 = everything removed); "gouge" is part material cut away.

| Part | Over part, FreeCAD | Over part, ours | Gouge FreeCAD / ours | Machining min FreeCAD / ours | Compute | G-code lines |
|---|---|---|---|---|---|---|
| newattempt | 1,132 mm³ | 1,317 mm³ | 0 / 0 | 19.9 / 11.4 | 34 s | 158,000 |
| Puncher part D | 1,313 mm³ | 4,275 mm³ | 0 / 1 mm³ | 35.1 / 3.0 | 32 s | 246,000 |
| TC-001 | 21 mm³ | −66 mm³* | 0 / 0 | 1.3 / 15.1 | 2.5 s | 2,200 |

\* Below zero is the sim grid's error on thin features, not a gouge.

- **FreeCAD clears more on 2 of 3 parts** (Puncher D: 3× less stock left) and never cut the part.
- **Real G-code features:** G54, G43 length offsets, true arcs (G2/G3), G83 peck cycles, a tool
  change per tool.
- **Times blow up with micro cutters:** Puncher D's −Y floors got a Ø0.5 cutter going 6.5 mm deep
  (13×D: not realistic) — 4 ops of ~60,000 moves, most of its 35 minutes and 246,000 lines.

## What didn't work

1. **Facing op (MillFace):** returns an empty path headless in FreeCAD 1.0, with or without base
   faces (its depth section lands on the envelope's bottom face: "Discard empty section"). The
   script writes a plain zigzag instead — facing is simple.
2. **Fanuc post (`fanuc_post.py`, legacy):** needed a `ToolType` field added to every tool, and it
   writes drilling as `G0 X… Y…` between `G83` lines. On a Fanuc a G0 cancels the cycle, so the
   second hole would alarm. → Take FreeCAD's toolpaths (`op.Path.Commands`) and write G-code with
   our own post (extend `studio/src/lib/cam/gcode.ts` with arcs and canned cycles).
3. **Floors under 0.5 mm wide** (four 0.6 mm slots on TC-001 under the smallest tool that fits)
   are skipped.
4. **Adaptive needs `ForceInsideOut = False`** to enter open steps from outside; otherwise it
   reports "Start point not found" and returns nothing. And a floor's bounding box overstates
   L-shaped floors, hence the try-smaller-cutter loop.

## Conditions for wiring it in

1. **Our own post** for G-code (point 2 above), per controller.
2. **Rest machining and reach limits:** rough with the big cutter first and send small cutters
   only to what's left; cap depth per cutter (our planner's reach rules: ~4×D for micro end
   mills), else programs run to hundreds of thousands of lines.
3. **Background job:** 2–35 s per part and a ~4.5 GB engine. Run CAM after analysis, store the
   paths, show "CAM is being generated" until done. Our planner stays as the fallback and for what
   FreeCAD doesn't cover here: walls with no floor, chamfers, 3+2 tilted setups, tapping.

Not tested: walls without floors, chamfers, 3+2, finishing passes, other materials' speeds,
FreeCAD 1.1 (its tool-bit API changed).
