"""HUD overlay drawn on camera frames (OpenCV)."""
import math

import cv2

STAGE_COLORS = {  # BGR
    "NONE": (80, 200, 80), "WARNING": (0, 220, 255), "PARTIAL": (0, 140, 255),
    "FULL": (40, 40, 230), "HOLD": (40, 40, 230),
}


def draw_hud(img, title, aeb_on, speed_kmh, gap, ttc, stage, brake, t, collided):
    h, w = img.shape[:2]
    panel = img.copy()
    cv2.rectangle(panel, (0, 0), (w, 70), (20, 20, 20), -1)
    cv2.rectangle(panel, (20, 90), (380, 350), (20, 20, 20), -1)
    cv2.addWeighted(panel, 0.6, img, 0.4, 0, img)

    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, title, (20, 45), font, 1.0, (255, 255, 255), 2, cv2.LINE_AA)
    tag = "AEB ON" if aeb_on else "AEB OFF"
    tag_col = (80, 200, 80) if aeb_on else (120, 120, 120)
    (tw, _), _ = cv2.getTextSize(tag, font, 1.0, 2)
    cv2.putText(img, tag, (w - tw - 20, 45), font, 1.0, tag_col, 2, cv2.LINE_AA)

    gap_s = f"{gap:5.1f} m" if gap is not None else "  --"
    ttc_s = f"{ttc:5.2f} s" if ttc is not None and math.isfinite(ttc) else "  --"
    rows = [("t", f"{t:5.1f} s"), ("Speed", f"{speed_kmh:5.1f} km/h"),
            ("Gap", gap_s), ("TTC", ttc_s)]
    y = 130
    for k, v in rows:
        cv2.putText(img, k, (40, y), font, 0.8, (200, 200, 200), 2, cv2.LINE_AA)
        cv2.putText(img, v, (170, y), font, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        y += 40
    col = STAGE_COLORS.get(stage, (255, 255, 255))
    cv2.putText(img, stage, (40, y), font, 0.9, col, 2, cv2.LINE_AA)
    # brake bar
    cv2.putText(img, "Brake", (40, y + 40), font, 0.7, (200, 200, 200), 2, cv2.LINE_AA)
    cv2.rectangle(img, (130, y + 22), (350, y + 46), (90, 90, 90), 2)
    cv2.rectangle(img, (130, y + 22), (130 + int(220 * brake), y + 46), (40, 40, 230), -1)

    if stage in ("WARNING", "PARTIAL", "FULL"):
        cv2.rectangle(img, (0, 0), (w - 1, h - 1), col, 10)
    if collided:
        msg = "COLLISION"
        (tw, th), _ = cv2.getTextSize(msg, font, 2.5, 6)
        cv2.putText(img, msg, ((w - tw) // 2, h // 2), font, 2.5, (40, 40, 230), 6, cv2.LINE_AA)
    return img


def title_card(w, h, lines, n_frames):
    import numpy as np
    img = np.zeros((h, w, 3), dtype="uint8")
    font = cv2.FONT_HERSHEY_SIMPLEX
    y = h // 2 - 40 * (len(lines) - 1)
    for i, line in enumerate(lines):
        scale = 1.6 if i == 0 else 1.0
        (tw, _), _ = cv2.getTextSize(line, font, scale, 2)
        cv2.putText(img, line, ((w - tw) // 2, y), font, scale, (255, 255, 255), 2, cv2.LINE_AA)
        y += 80
    return [img] * n_frames
