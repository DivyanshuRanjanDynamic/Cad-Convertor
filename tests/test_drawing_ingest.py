"""PDF drawings come out upright whichever way the content was turned (P7-02).

The clamper's content is drawn sideways on a page whose /Rotate is 0, so it is the
first case. Each test turns it further (baked into the content, /Rotate stays 0),
as a vector PDF and as a scan with no text layer.
"""
import base64
import hashlib
import os
import sys

import fitz
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from drawing_ingest import MAX_PAGES, _orientation_from_text, _osd, ingest_drawing  # noqa: E402

CLAMPER = os.path.join(os.path.dirname(__file__), "drawings", "clamper-51.pdf")


def _clamper_turned(turn: int) -> bytes:
    """The clamper with its content turned by `turn` degrees and /Rotate 0."""
    doc = fitz.open(CLAMPER)
    page = doc[0]
    page.set_rotation((page.rotation + turn) % 360)
    page.remove_rotation()
    return doc.tobytes()


def _scan_of(pdf: bytes) -> bytes:
    """The same page as an image-only PDF: no text layer, like a scanner makes."""
    src = fitz.open(stream=pdf, filetype="pdf")
    pix = src[0].get_pixmap(dpi=150, colorspace=fitz.csGRAY)
    out = fitz.open()
    page = out.new_page(width=src[0].rect.width, height=src[0].rect.height)
    page.insert_image(page.rect, stream=pix.tobytes("png"))
    return out.tobytes()


def _reads_upright(result) -> bool:
    """The returned upright PDF's text runs left to right."""
    doc = fitz.open(stream=base64.b64decode(result["uprightPdf"]), filetype="pdf")
    page = doc[0]
    page.remove_rotation()
    found = _orientation_from_text(page)
    return found is not None and found[0] == 0


def _text_drawing(turn: int) -> bytes:
    """A small drawing with a real text layer, content turned by `turn`, /Rotate 0."""
    doc = fitz.open()
    page = doc.new_page(width=842, height=595)
    page.draw_rect(fitz.Rect(100, 100, 500, 400))
    page.insert_text((120, 450), "MATERIAL : S45C(S50C)", fontsize=14)
    page.insert_text((120, 480), "HEAT TREATMENT : SURFACE B  HFQ 48-52 HRC DEPTH 0.6", fontsize=11)
    page.insert_text((120, 510), "HOLE a 4 NOS DIA 6.5 DRILL THRU C.BORE DIA 10.8 DP 6.5", fontsize=11)
    page.set_rotation(turn)
    page.remove_rotation()
    return doc.tobytes()


@pytest.mark.parametrize("turn", [0, 90, 180, 270])
def test_text_layer_drawing_comes_out_upright(turn):
    result = ingest_drawing(_text_drawing(turn))
    page = result["pages"][0]
    assert page["orientationSource"] == "text"
    assert page["hasTextLayer"]
    assert _reads_upright(result)
    # Text positions are in upright page space: the material line is horizontal
    material = [s for s in page["spans"] if "S45C" in s["text"]]
    assert material, "material text not found"
    x0, y0, x1, y1 = material[0]["bbox"]
    assert x1 - x0 > y1 - y0
    assert 0 <= x0 < x1 <= page["width"] + 1 and 0 <= y0 < y1 <= page["height"] + 1
    assert page["width"] > page["height"]  # the landscape sheet is landscape again


def test_clamper_outlined_text_is_turned_by_tesseract():
    """The clamper draws its text as outlines: vector linework, no text layer."""
    turns = {}
    for turn in (0, 90, 180, 270):
        page = ingest_drawing(_clamper_turned(turn))["pages"][0]
        assert not page["hasTextLayer"] and page["hasVectorLinework"]
        assert page["orientationSource"] in ("osd", "ocr")
        assert len(page["tiles"]) == 4 and page["drawingsBox"] is not None
        osd = _osd(base64.b64decode(page["imagePng"]))
        assert osd is None or osd[0] == 0
        turns[turn] = page["rotation"]
    # Turning the content by t changes the correction by t, one way or the other
    assert len({(r + t) % 360 for t, r in turns.items()}) == 1 or len({(r - t) % 360 for t, r in turns.items()}) == 1
    assert turns[0] != 0  # the clamper is drawn sideways


@pytest.mark.parametrize("turn", [0, 90, 180, 270])
def test_scanned_drawing_turns_like_its_vector_twin(turn):
    vector = ingest_drawing(_clamper_turned(turn))["pages"][0]
    scanned = ingest_drawing(_scan_of(_clamper_turned(turn)))["pages"][0]
    assert not scanned["hasTextLayer"]
    assert scanned["orientationSource"] in ("osd", "ocr")
    assert scanned["rotation"] == vector["rotation"]
    osd = _osd(base64.b64decode(scanned["imagePng"]))
    assert osd is None or osd[0] == 0


def test_limits():
    with pytest.raises(ValueError, match="could not be read"):
        ingest_drawing(b"not a pdf")
    many = fitz.open()
    for _ in range(MAX_PAGES + 1):
        many.new_page()
    with pytest.raises(ValueError, match="up to 10 pages"):
        ingest_drawing(many.tobytes())
    locked = fitz.open(CLAMPER)
    data = locked.tobytes(encryption=fitz.PDF_ENCRYPT_AES_256, owner_pw="o", user_pw="u")
    with pytest.raises(ValueError, match="password"):
        ingest_drawing(data)


def test_sha256_identifies_the_file():
    with open(CLAMPER, "rb") as f:
        data = f.read()
    assert ingest_drawing(data)["sha256"] == hashlib.sha256(data).hexdigest()


def test_upright_copy_drops_the_file_details():
    doc = fitz.open(stream=_text_drawing(0), filetype="pdf")
    doc.set_metadata({"author": "A. Buyer", "title": "Acme Ltd clamp", "creator": "Acme CAD"})
    doc.set_xml_metadata("<x:xmpmeta xmlns:x='adobe:ns:meta/'>Acme Ltd</x:xmpmeta>")
    result = ingest_drawing(doc.tobytes())
    upright = fitz.open(stream=base64.b64decode(result["uprightPdf"]), filetype="pdf")
    assert not any(upright.metadata.get(k) for k in ("author", "title", "creator", "subject", "keywords"))
    assert "Acme" not in upright.get_xml_metadata()
