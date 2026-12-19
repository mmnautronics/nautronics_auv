"""Draws the detection record onto the snapshot (Tespit Kaydı bonus).

OpenCV's Hershey fonts only cover ASCII, so Turkish letters are transliterated
on the image; the UI shows the same information with proper spelling.
"""

from __future__ import annotations

_ASCII = str.maketrans('çğıöşüÇĞİÖŞÜ', 'cgiosuCGIOSU', '°')


def ascii_tr(text: str) -> str:
    return text.translate(_ASCII)


def format_latlon(lat: float, lon: float, digits: int = 6) -> str:
    return (f"{abs(lat):.{digits}f}° {'N' if lat >= 0 else 'S'}, "
            f"{abs(lon):.{digits}f}° {'E' if lon >= 0 else 'W'}")


def annotate_snapshot(image, bbox_xywh, label: str, lines: list[str]):
    """Return a copy of a BGR image with the bbox, its label and info lines drawn."""
    import cv2

    out = image.copy()
    h, w = out.shape[:2]
    x, y, bw, bh = (int(round(v)) for v in bbox_xywh)
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(w - 1, x + bw), min(h - 1, y + bh)
    thick = max(2, w // 320)
    green = (60, 220, 60)
    cv2.rectangle(out, (x0, y0), (x1, y1), green, thick)

    scale = max(0.45, w / 1280.0)
    font = cv2.FONT_HERSHEY_SIMPLEX
    label = ascii_tr(label)
    (tw, th), base = cv2.getTextSize(label, font, scale, 1)
    ty = y0 - 4 if y0 - th - base - 4 >= 0 else min(h - 1, y1 + th + 4)
    cv2.rectangle(out, (x0, ty - th - base), (x0 + tw + 4, ty + base // 2), green, -1)
    cv2.putText(out, label, (x0 + 2, ty - 2), font, scale, (0, 0, 0), 1, cv2.LINE_AA)

    # Info box, bottom-left.
    lines = [ascii_tr(s) for s in lines if s]
    if lines:
        sizes = [cv2.getTextSize(s, font, scale, 1)[0] for s in lines]
        lh = max(sz[1] for sz in sizes) + 8
        bw_ = max(sz[0] for sz in sizes) + 12
        top = h - lh * len(lines) - 8
        overlay = out.copy()
        cv2.rectangle(overlay, (0, top), (min(w - 1, bw_), h - 1), (0, 0, 0), -1)
        out = cv2.addWeighted(overlay, 0.6, out, 0.4, 0)
        for i, s in enumerate(lines):
            cv2.putText(out, s, (6, top + lh * (i + 1) - 4), font, scale,
                        (255, 255, 255), 1, cv2.LINE_AA)
    return out
