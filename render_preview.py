"""Quick preview: seamless cubemap sky + anduril skin + wordmark + code screen.

    uv run python render_preview.py <skin> <out.png> [azimuth]
"""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

import src.rsbot.model as model
model.SKYBOX_FILE = os.path.abspath("renders/sky/cubemap_cross.png")
model.SKYBOX_GRID = "3 4"
model.SKYBOX_LAYOUT = ".U..LFRB.D.."

skin = sys.argv[1] if len(sys.argv) > 1 else "anduril"
out = sys.argv[2] if len(sys.argv) > 2 else f"renders/views/preview-{skin}.png"
az = float(sys.argv[3]) if len(sys.argv) > 3 else 135.0

from screen_lib import make_wordmark, FaceScreen, orient_screen, upload_screen

if skin == "anduril":
    dd = Path("renders/decal"); dd.mkdir(exist_ok=True, parents=True)
    make_wordmark("RS-BOT", dd / "word.png", dd / "word_r.png")
    # The two outward side faces differ by a 180 rotation, so one plate gets the
    # upright image and the other the pre-rotated one (verified at az 90 / 270).
    model.DECAL_FILES = (os.path.abspath(dd / "word.png"),
                         os.path.abspath(dd / "word_r.png"))
    model.SCREEN_TEX = (256, 256)

from src.rsbot.model import load
from render_lib import apply_skin, hide_human
import fitcheck

W = H = 1400
m, d = load(meshes=True)
m.vis.global_.offwidth = W
m.vis.global_.offheight = H
apply_skin(m, skin)
hide_human(m)
fitcheck.pose(m, d, "wheel")

r = mujoco.Renderer(m, H, W)
if model.SCREEN_TEX:
    face = FaceScreen(*model.SCREEN_TEX)
    upload_screen(m, r, orient_screen(face.frame(0.5)))

opt = mujoco.MjvOption(); mujoco.mjv_defaultOption(opt)
cam = mujoco.MjvCamera()
torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
cam.lookat[:] = [d.xpos[torso][0], d.xpos[torso][1], 0.14]
cam.azimuth = az
cam.elevation = -12
cam.distance = 0.95
r.update_scene(d, camera=cam, scene_option=opt)
Image.fromarray(r.render()).save(out)
print(f"wrote {out}")
