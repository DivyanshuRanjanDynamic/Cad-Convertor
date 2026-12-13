"""CAM service (vendor CAM, FreeCAD engine): runs cam_job.py per STEP file, in the background.

The studio starts a job with a presigned S3 link, polls it, and fetches the gzipped result
once; it stores the result itself (S3), so this service keeps jobs only for an hour.

    GET  /health
    POST /jobs              {fileUrl, fileName, options} -> 202 {jobId}
    GET  /jobs/{id}         -> {status: queued|running|done|failed, error?, seconds?}
    GET  /jobs/{id}/result  -> result.json, gzipped (application/gzip)

Every route but /health needs `Authorization: Bearer <CAM_SERVICE_TOKEN>` (falls back to
CONVERTER_SERVICE_TOKEN). File links must be https on FILE_URL_ALLOWED_HOSTS, as in the
converter's service_auth.py. Standard library only: it runs on FreeCAD's own Python.
"""

import gzip
import hmac
import json
import os
import re
import secrets
import shutil
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
FREECADCMD = os.getenv("FREECADCMD", "/opt/conda/bin/freecadcmd")
PORT = int(os.getenv("PORT", "8090"))
WORKERS = int(os.getenv("CAM_WORKERS", "2"))
JOB_TIMEOUT_S = int(os.getenv("CAM_JOB_TIMEOUT_S", "300"))
JOB_TTL_S = 3600
MAX_FILE_SIZE = 100 * 1024 * 1024
MAX_BODY = 64 * 1024
FETCH_TIMEOUT_S = 60
STEP_NAME = re.compile(r"\.(step|stp)$", re.I)
JOB_ID = re.compile(r"^[A-Za-z0-9_-]{16,64}$")

jobs = {}  # id -> {status, dir, created, error, seconds}
lock = threading.Lock()
pool = ThreadPoolExecutor(max_workers=WORKERS)


def token():
    return (os.getenv("CAM_SERVICE_TOKEN") or os.getenv("CONVERTER_SERVICE_TOKEN") or "").strip()


def allowed_url(url):
    p = urlparse(url)
    host = (p.hostname or "").lower()
    if p.scheme != "https" or not host:
        return False
    for suffix in os.getenv("FILE_URL_ALLOWED_HOSTS", ".amazonaws.com").split(","):
        bare = suffix.strip().lower().lstrip(".")
        if bare and (host == bare or host.endswith("." + bare)):
            return True
    return False


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *a, **k):  # presigned links never redirect
        return None


opener = urllib.request.build_opener(_NoRedirect)


def fetch(url, path):
    with opener.open(url, timeout=FETCH_TIMEOUT_S) as res, open(path, "wb") as out:
        total = 0
        while True:
            chunk = res.read(1 << 20)
            if not chunk:
                return
            total += len(chunk)
            if total > MAX_FILE_SIZE:
                raise ValueError("File too large.")
            out.write(chunk)


def set_job(jid, **kw):
    with lock:
        jobs[jid].update(kw)


def run(jid, url, options):
    d = jobs[jid]["dir"]
    started = time.time()
    set_job(jid, status="running")
    try:
        part = os.path.join(d, "part.step")
        fetch(url, part)
        opts = os.path.join(d, "options.json")
        json.dump(options, open(opts, "w"))
        code = f"exec(open({os.path.join(HERE, 'cam_job.py')!r}).read())"
        env = {**os.environ, "CAM_STEP": part, "CAM_OUT": d, "CAM_OPTIONS": opts}
        proc = subprocess.run(
            [FREECADCMD, "-c", code], capture_output=True, text=True, timeout=JOB_TIMEOUT_S, cwd=d, env=env,
        )
        res = os.path.join(d, "result.json")
        if not os.path.exists(res):
            tail = (proc.stdout + proc.stderr)[-600:]
            raise RuntimeError(f"CAM job wrote no result (exit {proc.returncode}): {tail}")
        with open(res, "rb") as f, gzip.open(os.path.join(d, "result.json.gz"), "wb", 6) as g:
            shutil.copyfileobj(f, g)
        os.remove(res)
        os.remove(part)
        set_job(jid, status="done", seconds=round(time.time() - started, 1))
    except subprocess.TimeoutExpired:
        set_job(jid, status="failed", error=f"CAM took longer than {JOB_TIMEOUT_S} s and was stopped.")
    except urllib.error.HTTPError as e:
        set_job(jid, status="failed", error=f"Could not download the file ({e.code}).")
    except Exception as e:  # reported to the studio, which falls back to its own planner
        set_job(jid, status="failed", error=str(e)[:600])


def sweep():
    """Forget jobs older than an hour, and their files."""
    while True:
        time.sleep(300)
        now = time.time()
        with lock:
            old = [j for j, v in jobs.items() if now - v["created"] > JOB_TTL_S]
            for j in old:
                shutil.rmtree(jobs.pop(j)["dir"], ignore_errors=True)


class Handler(BaseHTTPRequestHandler):
    server_version = "mechhub-cam/1"

    def log_message(self, fmt, *args):  # one line per request, no query strings
        print(f"{self.command} {self.path.split('?')[0]} {args[1] if len(args) > 1 else ''}", flush=True)

    def send(self, status, body=None, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body or {}).encode()
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def authed(self):
        expected = token()
        if not expected:
            self.send(503, {"detail": "Service token not configured."})
            return False
        scheme, _, supplied = (self.headers.get("Authorization") or "").partition(" ")
        if scheme.lower() != "bearer" or not hmac.compare_digest(supplied.strip().encode(), expected.encode()):
            self.send(401, {"detail": "Invalid service credentials."})
            return False
        return True

    def do_GET(self):
        path = self.path.split("?")[0].rstrip("/")
        if path == "/health":
            return self.send(200, {"ok": True, "engine": "freecad-1.0", "workers": WORKERS})
        if not self.authed():
            return
        m = re.fullmatch(r"/jobs/([^/]+)(/result)?", path)
        if not m or not JOB_ID.match(m.group(1)):
            return self.send(404, {"detail": "Not found"})
        with lock:
            job = dict(jobs.get(m.group(1)) or {})
        if not job:
            return self.send(404, {"detail": "Unknown or expired job"})
        if m.group(2):
            if job["status"] != "done":
                return self.send(409, {"detail": f"Job is {job['status']}"})
            with open(os.path.join(job["dir"], "result.json.gz"), "rb") as f:
                return self.send(200, f.read(), "application/gzip")
        return self.send(200, {k: job[k] for k in ("status", "error", "seconds") if job.get(k) is not None})

    def do_POST(self):
        if self.path.split("?")[0].rstrip("/") != "/jobs":
            return self.send(404, {"detail": "Not found"})
        if not self.authed():
            return
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0 or length > MAX_BODY:
            return self.send(413 if length > MAX_BODY else 400, {"detail": "Bad body"})
        try:
            body = json.loads(self.rfile.read(length))
            url, name, options = body["fileUrl"], str(body.get("fileName", "part.step")), body.get("options") or {}
        except Exception:
            return self.send(400, {"detail": "Expected JSON {fileUrl, fileName, options}"})
        if not isinstance(url, str) or len(url) > 4096 or not allowed_url(url):
            return self.send(400, {"detail": "fileUrl host is not allowed."})
        if not STEP_NAME.search(name):
            return self.send(400, {"detail": "Only STEP files have CAM."})
        if not isinstance(options, dict):
            return self.send(400, {"detail": "options must be an object"})
        r = options.get("drillRange")
        dr = None
        if isinstance(r, dict) and all(isinstance(r.get(k), (int, float)) for k in ("min", "max", "step")):
            if 0.1 <= r["min"] <= r["max"] <= 50 and r["step"] in (0.1, 0.5, 1):
                dr = {"min": float(r["min"]), "max": float(r["max"]), "step": float(r["step"])}
        clean = {
            "endMills": [float(x) for x in options.get("endMills", []) if isinstance(x, (int, float)) and 0.1 <= x <= 50][:40],
            "drills": [float(x) for x in options.get("drills", []) if isinstance(x, (int, float)) and 0.3 <= x <= 50][:60],
            **({"drillRange": dr} if dr else {}),
            "allowanceMm": float(options.get("allowanceMm", 2)) if isinstance(options.get("allowanceMm", 2), (int, float)) else 2.0,
            "maxPoints": min(int(options.get("maxPoints", 400000)) if isinstance(options.get("maxPoints"), int) else 400000, 800000),
        }
        jid = secrets.token_urlsafe(18)
        with lock:
            jobs[jid] = {"status": "queued", "dir": tempfile.mkdtemp(prefix="cam-"), "created": time.time()}
        pool.submit(run, jid, url, clean)
        return self.send(202, {"jobId": jid})


if __name__ == "__main__":
    threading.Thread(target=sweep, daemon=True).start()
    print(f"CAM service on :{PORT} ({WORKERS} workers)", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
