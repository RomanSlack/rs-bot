"""Render-only cosmetics for the anduril skin: the side wordmark and the
scrolling-code front screen. None of this touches physics or the checks.
"""
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FREESANS_BOLD = "/usr/share/fonts/truetype/freefont/FreeSansBold.ttf"
MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"

# plate grey the wordmark sits on (matches render_lib anduril body_light)
_PLATE = (107, 112, 120)


def make_wordmark(text, out, out_r, s=512):
    """A nameplate: bold wordmark on the plate grey, with an orange rule under
    it. Square (the side decal is a cube texture, so it must be square). Writes
    `out` and its mirror `out_r` (for the +Y side plate)."""
    img = Image.new("RGB", (s, s), _PLATE)
    dr = ImageDraw.Draw(img)
    # fit the text to ~88% of the width
    size = 10
    while True:
        f = ImageFont.truetype(FREESANS_BOLD, size)
        tw = dr.textbbox((0, 0), text, font=f)[2]
        if tw > s * 0.88 or size > 400:
            break
        size += 2
    f = ImageFont.truetype(FREESANS_BOLD, size - 2)
    l, t, r, b = dr.textbbox((0, 0), text, font=f)
    tx = (s - (r - l)) / 2 - l
    ty = (s - (b - t)) / 2 - t - s * 0.03
    dr.text((tx, ty), text, font=f, fill=(238, 240, 244))
    # orange accent rule
    ry = ty + (b - t) + s * 0.10
    dr.rectangle([tx, ry, tx + (r - l), ry + s * 0.05], fill=(250, 107, 15))
    img.save(out)
    # the opposite side plate's outward face is rotated 180 by the cube mapping,
    # so its image is pre-rotated to land upright too
    img.transpose(Image.ROTATE_180).save(out_r)


# ---- scrolling code screen ----
_KW = ["def ", "return ", "self.", "for ", "if ", "obs = ", "ctrl = ", "yaw",
       "pitch", "balance(", "mj_step(", "state = STAND", "v_des", "q[i] +=",
       "np.clip(", "deploy()", "roll_foot", "kp*err", "wheel_torque", "0x1F",
       "targets[j]", "solve()", "linkage", "quat", "// settle", "vel[k]",
       "gains = ", "flip_rate", "3.14159", "assert ok", "0.207 m", "PID("]


def _code_strip(w, h, rows, seed=1):
    """A tall RGB strip of monospace code lines, white on near-black."""
    rng = np.random.RandomState(seed)
    fs = max(11, h // 20)
    f = ImageFont.truetype(MONO, fs)
    line_h = int(fs * 1.35)
    strip = Image.new("RGB", (w, rows * line_h), (10, 16, 13))
    dr = ImageDraw.Draw(strip)
    for i in range(rows):
        indent = " " * (2 * (rng.randint(0, 4)))
        n = rng.randint(2, 5)
        line = indent + " ".join(_KW[rng.randint(0, len(_KW))] for _ in range(n))
        line = line[:w // (fs // 2 + 1)]
        # mostly bright white, a few dim, occasional orange accent line
        if rng.rand() > 0.86:
            col = (250, 130, 30)
        else:
            v = 255 if rng.rand() > 0.25 else 150
            col = (v, v, v)
        dr.text((6, i * line_h), line, font=f, fill=col)
    return np.asarray(strip), line_h


class ScrollCode:
    """Holds a tall code strip and yields a (h, w, 3) window that scrolls up."""
    def __init__(self, w, h, rows=140, px_per_s=90.0, seed=1):
        self.w, self.h = w, h
        self.strip, _ = _code_strip(w, h, rows, seed)
        self.total = self.strip.shape[0]
        self.px_per_s = px_per_s

    def frame(self, t):
        off = int(t * self.px_per_s) % self.total
        win = np.empty((self.h, self.w, 3), np.uint8)
        end = off + self.h
        if end <= self.total:
            win[:] = self.strip[off:end]
        else:
            k = self.total - off
            win[:k] = self.strip[off:]
            win[k:] = self.strip[:end - self.total]
        return win


class FaceScreen:
    """An animated robot face for the front panel: two capsule eyes and a small
    mouth that glow, blink, and glance around. Deterministic in t (a fixed gaze
    and blink schedule) so a re-render of the same frame is identical."""
    def __init__(self, w, h, seed=3, col=(255, 150, 45)):
        self.w, self.h, self.col = w, h, col
        rng = np.random.RandomState(seed)
        self.T = 1.5                                  # seconds per gaze target
        self.n = 96
        self.gaze = rng.uniform(-1, 1, (self.n, 2)) * np.array([1.0, 0.7])
        self.gaze[0] = 0                              # start looking ahead
        bt, t = [], 1.0                               # blink times
        while t < self.n * self.T:
            bt.append(t)
            t += rng.uniform(1.8, 3.8)
            if rng.rand() > 0.8:                      # occasional double-blink
                bt.append(t); t += 0.28
        self.blinks = bt

    def _blink(self, t):                              # 1 open .. 0 shut
        a = 1.0
        for bt in self.blinks:
            d = abs(t - bt)
            if d < 0.13:
                a = min(a, d / 0.13)
        return a

    def _gaze_at(self, t):
        k = t / self.T
        i, f = int(k) % self.n, k - int(k)
        j = (i + 1) % self.n
        s = min(1.0, f / 0.18)                        # fast saccade, then hold
        s = s * s * (3 - 2 * s)
        return self.gaze[i] * (1 - s) + self.gaze[j] * s

    def frame(self, t):
        W, H = self.w, self.h
        img = Image.new("RGB", (W, H), (7, 9, 13))
        dr = ImageDraw.Draw(img)
        gx, gy = self._gaze_at(t)
        op = self._blink(t)
        ew, eh = W * 0.17, H * 0.27 * op + 2.0
        cy = H * 0.40 + gy * H * 0.045
        dx, dy = gx * W * 0.055, gy * H * 0.03
        glow = tuple(int(c * 0.30) for c in self.col)
        for sx in (-1, 1):
            cx = W * 0.5 + sx * W * 0.19 + dx
            box = [cx - ew / 2, cy - eh / 2 + dy, cx + ew / 2, cy + eh / 2 + dy]
            gb = [box[0] - 6, box[1] - 6, box[2] + 6, box[3] + 6]
            dr.rounded_rectangle(gb, radius=min(ew, eh) / 2 + 6, fill=glow)
            dr.rounded_rectangle(box, radius=min(ew, eh) / 2, fill=self.col)
        # mouth: a short rounded bar, a touch wider when "talking"
        mw = W * (0.20 + 0.03 * (0.5 + 0.5 * np.sin(t * 5.0)))
        mh, my = H * 0.028, H * 0.70
        dr.rounded_rectangle([W * 0.5 - mw / 2, my - mh / 2,
                              W * 0.5 + mw / 2, my + mh / 2],
                             radius=mh / 2, fill=self.col)
        return np.asarray(img, np.uint8)


def orient_screen(a):
    """Map an upright panel image to the +X cube face (found empirically)."""
    return np.rot90(a, k=1)


def upload_screen(m, renderer, img):
    """Overwrite the 'screen' cube texture with `img` (h, w, 3) and push to GPU.

    A cube texture stores its 6 faces stacked vertically (tex_height = 6*width);
    the same square image is written to every face so whichever face points out
    shows the code."""
    import mujoco
    tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXTURE, "screen")
    if tid < 0:
        return
    adr = m.tex_adr[tid]
    tw, th = int(m.tex_width[tid]), int(m.tex_height[tid])
    nfaces = th // tw
    face = np.asarray(Image.fromarray(img).resize((tw, tw)), np.uint8)
    stacked = np.tile(face, (nfaces, 1, 1))
    m.tex_data[adr:adr + tw * th * 3] = stacked.reshape(-1)
    mujoco.mjr_uploadTexture(m, renderer._mjr_context, tid)
