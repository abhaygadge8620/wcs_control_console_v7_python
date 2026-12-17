import cv2
import numpy as np
import os

def _rotate_keep_bounds_rgba(rgba, angle_deg):
    h, w = rgba.shape[:2]
    cX, cY = w // 2, h // 2
    M = cv2.getRotationMatrix2D((cX, cY), angle_deg, 1.0)
    cos, sin = abs(M[0, 0]), abs(M[0, 1])
    newW = int(h * sin + w * cos)
    newH = int(h * cos + w * sin)
    M[0, 2] += (newW / 2) - cX
    M[1, 2] += (newH / 2) - cY
    return cv2.warpAffine(rgba, M, (newW, newH), flags=cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0, 0))

def _fit_rgba_to_wh(rgba, W, H):
    ih, iw = rgba.shape[:2]
    if iw == 0 or ih == 0:  # safety
        return np.zeros((H, W, 4), dtype=np.uint8)
    scale = min(W / iw, H / ih)
    nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
    resized = cv2.resize(rgba, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    canvas = np.zeros((H, W, 4), dtype=np.uint8)
    x0 = (W - nw) // 2
    y0 = (H - nh) // 2
    canvas[y0:y0 + nh, x0:x0 + nw] = resized
    return canvas

def _alpha_blit(dst_bgr, src_rgba, x, y):
    """Blend src RGBA into dst BGR at (x,y). Clips safely."""
    H, W = dst_bgr.shape[:2]
    h, w = src_rgba.shape[:2]
    if x >= W or y >= H or x + w <= 0 or y + h <= 0:
        return
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(W, x + w), min(H, y + h)
    sx0, sy0 = x0 - x, y0 - y
    sx1, sy1 = sx0 + (x1 - x0), sy0 + (y1 - y0)

    roi = dst_bgr[y0:y1, x0:x1]
    src = src_rgba[sy0:sy1, sx0:sx1]

    if src.shape[2] == 4:
        rgb = src[..., :3].astype(np.float32)
        alpha = (src[..., 3:4].astype(np.float32)) / 255.0
        base = roi.astype(np.float32)
        blended = alpha * rgb + (1.0 - alpha) * base
        roi[:] = blended.astype(np.uint8)
    else:
        roi[:] = src[..., :3]

class RollPitchOverlay:
    def __init__(self, assets_dir="../assets",
                 roll_file="roll.png", pitch_file="pitch.png",
                 roll_rect=(10, 10, 100, 120), pitch_rect=(120, 10, 100, 120)):
        # Load PNGs as RGBA
        self.roll_rgba = cv2.imread(os.path.join(assets_dir, roll_file), cv2.IMREAD_UNCHANGED)
        self.pitch_rgba = cv2.imread(os.path.join(assets_dir, pitch_file), cv2.IMREAD_UNCHANGED)

        # Fallbacks if missing
        if self.roll_rgba is None:
            self.roll_rgba = np.zeros((200, 200, 4), np.uint8)
            cv2.putText(self.roll_rgba, "ROLL", (40, 110), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255, 255), 2)
        if self.pitch_rgba is None:
            self.pitch_rgba = np.zeros((200, 200, 4), np.uint8)
            cv2.putText(self.pitch_rgba, "PITCH", (35, 110), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255, 255), 2)

        self.roll_rect = roll_rect
        self.pitch_rect = pitch_rect

    def draw(self, frame_bgr, roll_deg=0.0, pitch_deg=0.0):
        """
        Draw roll and pitch indicators with numeric readouts below them.
        """
        # Roll indicator
        rr = _rotate_keep_bounds_rgba(self.roll_rgba, -roll_deg)
        x, y, w, h = self.roll_rect
        rr_fit = _fit_rgba_to_wh(rr, w, h)
        _alpha_blit(frame_bgr, rr_fit, x, y)

        # Draw roll numeric readout
        roll_text = f"{roll_deg:.1f}"
        cv2.putText(frame_bgr, roll_text, (x+30, y + h + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)

        # Pitch indicator
        pr = _rotate_keep_bounds_rgba(self.pitch_rgba, -pitch_deg)
        x, y, w, h = self.pitch_rect
        pr_fit = _fit_rgba_to_wh(pr, w, h)
        _alpha_blit(frame_bgr, pr_fit, x, y)

        # Draw pitch numeric readout
        pitch_text = f"{pitch_deg:.1f}"
        cv2.putText(frame_bgr, pitch_text, (x+40, y + h + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
