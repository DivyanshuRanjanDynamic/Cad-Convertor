# CAM service (vendor CAM, FreeCAD engine)

FreeCAD 1.0 CAM, headless, as a background job server. The studio's CAM tab asks for
precise toolpaths when it opens; until they're ready (or if this service is down) it
shows MechHub's own quick planner. Built from the spike in `../spikes/freecad_cam/`.

Its own image, not the converter's: FreeCAD brings its own OpenCascade, which clashes
with CadQuery's.

| File | What it is |
|---|---|
| `cam_job.py` | One job: STEP → setups → FreeCAD ops → `result.json` (runs in `freecadcmd`) |
| `server.py` | Job server, standard library only, runs on FreeCAD's Python |
| `Dockerfile` | `mambaorg/micromamba` + conda-forge `freecad=1.0.*` (~4.5 GB) |

## Routes

All but `/health` need `Authorization: Bearer <CAM_SERVICE_TOKEN>`.

| Route | |
|---|---|
| `GET /health` | `{ok, engine, workers}` |
| `POST /jobs` | `{fileUrl, fileName, options}` → `202 {jobId}`. `fileUrl`: https on `FILE_URL_ALLOWED_HOSTS`, as in the converter |
| `GET /jobs/{id}` | `{status: queued, running, done or failed, error?, seconds?}`; 404 once forgotten (an hour, or a restart) |
| `GET /jobs/{id}/result` | `result.json`, gzipped |

`options`: `endMills` (sizes), `drillRange` `{min, max, step}`, `allowanceMm`, `maxPoints`.

## What a job does

Per side that reaches floors or holes (top and bottom always): face (own zigzag), adaptive
roughing per floor with the largest end mill that fits **and** reaches it (3×D under Ø3,
else 4×D), outline profile from the top, peck drilling by size, helix milling for holes no
drill fits. Zero per setup at the stock's top front-left corner, work offsets G54–G59. Stops
adding ops past `maxPoints` moves. What nothing fits or reaches is listed in `skipped`.

## Environment

| Variable | Default | |
|---|---|---|
| `CAM_SERVICE_TOKEN` | `CONVERTER_SERVICE_TOKEN` | shared with the studio |
| `FILE_URL_ALLOWED_HOSTS` | `.amazonaws.com` | hosts `fileUrl` may point at |
| `CAM_WORKERS` | 2 | jobs at once (each a FreeCAD process) |
| `CAM_JOB_TIMEOUT_S` | 300 | a job is killed after this |
| `PORT` | 8090 | |

Studio side: `CAM_SERVICE_URL` (development falls back to `http://localhost:8090`) and
`CAM_SERVICE_TOKEN` (falls back to `CONVERTER_SERVICE_TOKEN`). Without a URL in production
the CAM tab just keeps the quick planner.

## Run locally

```sh
docker build -t mechhub-cam-service cad-converter/cam_service
docker run -d --name mechhub-cam -p 8090:8090 -e CAM_SERVICE_TOKEN=<CONVERTER_SERVICE_TOKEN from studio/.env.local> mechhub-cam-service
# while editing: add  -v "<repo>/cad-converter/cam_service:/app"  and  docker restart mechhub-cam
```

## Deploying (not done yet)

Cloud Run (or any container host) with 2 CPU / 4 GB per instance, concurrency ≈ `CAM_WORKERS`,
request timeout ≥ 60 s, min instances 1 (jobs live in memory: an instance scaled to zero
forgets them, and the studio then starts the job again). Set `CAM_SERVICE_URL` and
`CAM_SERVICE_TOKEN` on Vercel.
