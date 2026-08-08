"""Equirectangular sky -> seamless cubemap cross for a MuJoCo skybox.

    uv run python make_skybox.py <equirect.png> <out_cross.png> [face_px]

Prints the gridsize / gridlayout to feed model.SKYBOX_GRID / SKYBOX_LAYOUT.
"""
import sys

import numpy as np
from PIL import Image

src, out = sys.argv[1], sys.argv[2]
F = int(sys.argv[3]) if len(sys.argv) > 3 else 1024
ROT = np.radians(float(sys.argv[4]) if len(sys.argv) > 4 else 0.0)  # spin sky

eq = np.asarray(Image.open(src).convert("RGB")).astype(np.float32)
Heq, Weq = eq.shape[:2]


def bilinear(u, v):
    u = u % Weq
    v = np.clip(v, 0, Heq - 1.001)
    u0 = np.floor(u).astype(int) % Weq
    u1 = (u0 + 1) % Weq
    v0 = np.floor(v).astype(int)
    v1 = np.clip(v0 + 1, 0, Heq - 1)
    fu = (u - np.floor(u))[..., None]
    fv = (v - v0)[..., None]
    return (eq[v0, u0] * (1 - fu) * (1 - fv) + eq[v0, u1] * fu * (1 - fv)
            + eq[v1, u0] * (1 - fu) * fv + eq[v1, u1] * fu * fv)


def sample(d):
    x, y, z = d[..., 0], d[..., 1], d[..., 2]
    r = np.sqrt(x * x + y * y + z * z)
    lon = np.arctan2(y, x) + ROT
    lat = np.arcsin(np.clip(z / r, -1, 1))
    return bilinear(((lon + np.pi) / (2 * np.pi)) * Weq,
                    ((np.pi / 2 - lat) / np.pi) * Heq)


lin = (np.arange(F) + 0.5) / F * 2 - 1
gx, gy = np.meshgrid(lin, lin)          # gx right, gy down (image)


def face(fwd, right, up):
    d = (np.array(fwd)[None, None] + gx[..., None] * np.array(right)[None, None]
         + (-gy)[..., None] * np.array(up)[None, None])
    return sample(d)


Z = (0, 0, 1)
faces = {
    "F": face((1, 0, 0), (0, 1, 0), Z),
    "R": face((0, 1, 0), (-1, 0, 0), Z),
    "B": face((-1, 0, 0), (0, -1, 0), Z),
    "L": face((0, -1, 0), (1, 0, 0), Z),
    "U": face((0, 0, 1), (0, 1, 0), (-1, 0, 0)),
    "D": face((0, 0, -1), (0, 1, 0), (1, 0, 0)),
}

# 3x4 horizontal cross
cross = np.zeros((3 * F, 4 * F, 3), np.float32)
pos = {"U": (0, 1), "L": (1, 0), "F": (1, 1), "R": (1, 2), "B": (1, 3), "D": (2, 1)}
for k, (r0, c0) in pos.items():
    cross[r0 * F:(r0 + 1) * F, c0 * F:(c0 + 1) * F] = faces[k]

Image.fromarray(cross.clip(0, 255).astype(np.uint8)).save(out)
print(f'wrote {out}  ({4*F}x{3*F})')
print('SKYBOX_GRID="3 4"  SKYBOX_LAYOUT=".U..LFRB.D.."')
