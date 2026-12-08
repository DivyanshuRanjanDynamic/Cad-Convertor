"""Read a PDF engineering drawing and turn every page upright (P7-02).

For each page this returns what the web app needs before an AI model reads it:
the rotation that makes the content upright, a 200 DPI upright image, 300 DPI
tiles for small text, the PDF's own text with positions in upright page space,
and the box around the vector linework. It also returns an upright copy of the
PDF for the buyer's viewer.

Content may be rotated even when the page's /Rotate is 0 (a drawing exported
sideways), so orientation is measured, never read from the page:
  1. vector PDF with enough text: the direction of its text (exact, no OCR);
  2. otherwise Tesseract's orientation check, verified by checking again on the
     turned page;
  3. otherwise each of the four turns, keeping the best OCR confidence.

Python 3.8 (the converter image): no 3.9+ syntax.
"""
import base64
import hashlib
import os
import subprocess
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

import fitz  # PyMuPDF

MAX_DRAWING_BYTES = 20 * 1024 * 1024
MAX_PAGES = 10
IMAGE_DPI = 200
TILE_DPI = 300
OCR_DPI = 150
TILE_OVERLAP = 0.05
MIN_TEXT_CHARS = 20  # fewer and there is no usable text layer
MIN_VECTOR_PATHS = 50  # more and the page is vector linework, not a scan
TEXT_VOTE_SHARE = 0.6  # text-direction winner needs this share of characters
MAX_SPANS_PER_PAGE = 5000
FRAME_SHARE = 0.9  # linework this large is the sheet frame, not the part
TESSERACT_TIMEOUT_S = 60
TURNS = (0, 90, 180, 270)


def _b64(data: bytes) -> str:
    return base64.b64encode(data).decode("ascii")


def _turn(r: int) -> fitz.Matrix:
    """The rotation applied to page coordinates to show the page turned by r."""
    return fitz.Matrix(r)


def _upright_rect(page: fitz.Page, rect: fitz.Rect, r: int) -> fitz.Rect:
    """`rect` (page space) in the space of the page turned by r, origin at top-left."""
    m = _turn(r)
    turned_page = page.rect * m
    out = rect * m
    return fitz.Rect(out.x0 - turned_page.x0, out.y0 - turned_page.y0, out.x1 - turned_page.x0, out.y1 - turned_page.y0)


def _page_rect_from_upright(page: fitz.Page, rect: fitz.Rect, r: int) -> fitz.Rect:
    """Inverse of _upright_rect: a rect on the turned page back in page space."""
    m = _turn(r)
    turned_page = page.rect * m
    shifted = fitz.Rect(rect.x0 + turned_page.x0, rect.y0 + turned_page.y0, rect.x1 + turned_page.x0, rect.y1 + turned_page.y0)
    return shifted * ~m


def _render(page: fitz.Page, r: int, dpi: int, clip: Optional[fitz.Rect] = None) -> bytes:
    zoom = dpi / 72.0
    pix = page.get_pixmap(matrix=fitz.Matrix(zoom, zoom).prerotate(r), clip=clip, colorspace=fitz.csGRAY, alpha=False)
    return pix.tobytes("png")


# ── Orientation ──────────────────────────────────────────────────────────────


def _text_lines(page: fitz.Page) -> List[Dict[str, Any]]:
    lines = []
    for block in page.get_text("dict").get("blocks", []):
        for line in block.get("lines", []):
            text = "".join(span.get("text", "") for span in line.get("spans", [])).strip()
            if text:
                lines.append({"dir": line.get("dir", (1.0, 0.0)), "chars": len(text)})
    return lines


def _turn_for_direction(direction: Tuple[float, float]) -> Optional[int]:
    """The turn that makes text running in `direction` read left to right."""
    for r in TURNS:
        p = fitz.Point(direction) * _turn(r)
        if p.x > 0.9 and abs(p.y) < 0.2:
            return r
    return None  # slanted text: no vote


def _orientation_from_text(page: fitz.Page) -> Optional[Tuple[int, float]]:
    votes: Dict[int, int] = {}
    total = 0
    for line in _text_lines(page):
        r = _turn_for_direction(tuple(line["dir"]))
        total += line["chars"]
        if r is not None:
            votes[r] = votes.get(r, 0) + line["chars"]
    if total < MIN_TEXT_CHARS or not votes:
        return None
    r, chars = max(votes.items(), key=lambda kv: kv[1])
    share = chars / total
    return (r, round(share, 3)) if share >= TEXT_VOTE_SHARE else None


def _tesseract(png: bytes, args: List[str]) -> Optional[str]:
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "page.png")
        with open(path, "wb") as f:
            f.write(png)
        try:
            done = subprocess.run(
                ["tesseract", path, "stdout"] + args,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=TESSERACT_TIMEOUT_S,
                check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            return None
    return done.stdout.decode("utf-8", "replace") if done.returncode == 0 else None


def _osd(png: bytes) -> Optional[Tuple[int, float]]:
    """Tesseract's orientation check: (Rotate value, confidence), or None."""
    out = _tesseract(png, ["--psm", "0"])
    if not out:
        return None
    rotate, conf = None, None
    for row in out.splitlines():
        key, _, value = row.partition(":")
        if key.strip() == "Rotate":
            rotate = int(value.strip())
        elif key.strip() == "Orientation confidence":
            conf = float(value.strip())
    return (rotate % 360, conf or 0.0) if rotate is not None else None


def _ocr_confidence(png: bytes) -> float:
    """Mean word confidence (0-100) of a sparse-text OCR pass."""
    out = _tesseract(png, ["--psm", "11", "tsv"])
    if not out:
        return 0.0
    scores = []
    for row in out.splitlines()[1:]:
        cols = row.split("\t")
        if len(cols) == 12 and cols[11].strip():
            try:
                conf = float(cols[10])
            except ValueError:
                continue
            if conf >= 0:
                scores.append(conf)
    return sum(scores) / len(scores) if scores else 0.0


def _orientation_from_image(page: fitz.Page) -> Tuple[int, str, float]:
    osd = _osd(_render(page, 0, OCR_DPI))
    if osd is not None:
        rotate, conf = osd
        # Tesseract's sign convention is checked, not assumed: the turned page
        # must itself read as upright.
        for r in {rotate, (360 - rotate) % 360}:
            again = _osd(_render(page, r, OCR_DPI))
            if again is not None and again[0] == 0:
                return r, "osd", round(min(conf, 15.0) / 15.0, 3)
    scored = [(r, _ocr_confidence(_render(page, r, OCR_DPI))) for r in TURNS]
    best_r, best = max(scored, key=lambda s: s[1])
    if best <= 0:
        return 0, "none", 0.0
    return best_r, "ocr", round(best / 100.0, 3)


def page_orientation(page: fitz.Page) -> Tuple[int, str, float]:
    """(turn in degrees, how it was found, confidence 0-1) for a page with /Rotate 0."""
    from_text = _orientation_from_text(page)
    if from_text is not None:
        return from_text[0], "text", from_text[1]
    return _orientation_from_image(page)


# ── Page contents ────────────────────────────────────────────────────────────


def _spans(page: fitz.Page, r: int) -> List[Dict[str, Any]]:
    out = []
    for block in page.get_text("dict").get("blocks", []):
        for line in block.get("lines", []):
            for span in line.get("spans", []):
                text = span.get("text", "").strip()
                if not text:
                    continue
                box = _upright_rect(page, fitz.Rect(span["bbox"]), r)
                out.append({
                    "text": text,
                    "bbox": [round(v, 2) for v in (box.x0, box.y0, box.x1, box.y1)],
                    "size": round(span.get("size", 0.0), 2),
                })
                if len(out) >= MAX_SPANS_PER_PAGE:
                    return out
    return out


def _drawings_box(page: fitz.Page, r: int) -> Optional[List[float]]:
    """Box around the vector linework, leaving out the sheet frame."""
    union = None
    w, h = page.rect.width, page.rect.height
    for path in page.get_drawings():
        rect = fitz.Rect(path["rect"])
        if rect.is_empty and rect.width == 0 and rect.height == 0:
            continue
        if rect.width >= FRAME_SHARE * w or rect.height >= FRAME_SHARE * h:
            continue
        union = rect if union is None else union | rect
    if union is None:
        return None
    box = _upright_rect(page, union, r)
    return [round(v, 2) for v in (box.x0, box.y0, box.x1, box.y1)]


def _tiles(page: fitz.Page, r: int) -> List[Dict[str, Any]]:
    """2 x 2 overlapping tiles of the upright page at TILE_DPI, for small text."""
    upright = _upright_rect(page, page.rect, r)
    w, h = upright.width, upright.height
    ox, oy = w * TILE_OVERLAP, h * TILE_OVERLAP
    tiles = []
    for row in range(2):
        for col in range(2):
            x0 = max(0.0, col * w / 2 - ox)
            y0 = max(0.0, row * h / 2 - oy)
            x1 = min(w, (col + 1) * w / 2 + ox)
            y1 = min(h, (row + 1) * h / 2 + oy)
            clip = _page_rect_from_upright(page, fitz.Rect(x0, y0, x1, y1), r)
            tiles.append({
                "bbox": [round(v, 2) for v in (x0, y0, x1, y1)],
                "png": _b64(_render(page, r, TILE_DPI, clip)),
            })
    return tiles


def _set_upright(page: fitz.Page, r: int) -> None:
    """Give the PDF page the /Rotate that shows it turned by r (checked, not assumed)."""
    target = _turn(r)
    for value in TURNS:
        page.set_rotation(value)
        m = page.rotation_matrix
        if all(abs(a - b) < 1e-6 for a, b in zip((m.a, m.b, m.c, m.d), (target.a, target.b, target.c, target.d))):
            return
    page.set_rotation(0)


def ingest_drawing(pdf_bytes: bytes) -> Dict[str, Any]:
    """Every page of a PDF drawing, upright. Raises ValueError for a file we won't read."""
    t0 = time.perf_counter()
    if len(pdf_bytes) > MAX_DRAWING_BYTES:
        raise ValueError("Drawings must be under 20 MB.")
    try:
        doc = fitz.open(stream=pdf_bytes, filetype="pdf")
    except Exception as exc:  # noqa: BLE001 - PyMuPDF raises several types
        raise ValueError("This file could not be read as a PDF.") from exc
    try:
        if doc.needs_pass or doc.is_encrypted:
            raise ValueError("This PDF is password-protected. Upload it without a password.")
        if doc.page_count == 0:
            raise ValueError("This PDF has no pages.")
        if doc.page_count > MAX_PAGES:
            raise ValueError(f"Drawings can have up to {MAX_PAGES} pages; this one has {doc.page_count}.")

        pages = []
        for page in doc:
            if page.rotation:
                page.remove_rotation()  # page space = what the viewer shows
            has_text = len(page.get_text("text").strip()) >= MIN_TEXT_CHARS
            # CAD exports often draw text as outlines: vector linework, no text layer
            linework = len(page.get_drawings()) >= MIN_VECTOR_PATHS
            r, source, confidence = page_orientation(page)
            upright = _upright_rect(page, page.rect, r)
            pages.append({
                "index": page.number,
                "rotation": r,
                "orientationSource": source,
                "orientationConfidence": confidence,
                "hasTextLayer": has_text,
                "hasVectorLinework": linework,
                "width": round(upright.width, 2),
                "height": round(upright.height, 2),
                "imagePng": _b64(_render(page, r, IMAGE_DPI)),
                "imageDpi": IMAGE_DPI,
                "tiles": _tiles(page, r),
                "tileDpi": TILE_DPI,
                "spans": _spans(page, r),
                "drawingsBox": _drawings_box(page, r),
            })

        for page, info in zip(doc, pages):
            _set_upright(page, info["rotation"])
        # MechMasters see this copy, so drop the author, title and other file details
        # that can name the buyer (P7-09); what is drawn on the sheet stays
        doc.set_metadata({})
        doc.del_xml_metadata()
        upright_pdf = doc.tobytes(garbage=3, deflate=True)
    finally:
        doc.close()

    return {
        # Identifies a known sample drawing for the web app's fixture provider
        "sha256": hashlib.sha256(pdf_bytes).hexdigest(),
        "pageCount": len(pages),
        "pages": pages,
        "uprightPdf": _b64(upright_pdf),
        "analysisMs": int((time.perf_counter() - t0) * 1000),
    }
