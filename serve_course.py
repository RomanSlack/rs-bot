"""Drive the robot through an obstacle course.  uv run python serve_course.py
    -> http://localhost:8782

Same live browser sim and controls as serve.py (WASD drive, A/D turn, space to
shove, F to flip mode, drag to orbit), but the world has a ninja-warrior course
spliced in: grip zones, speed bumps, and a powered rotating sweeper arm that
knocks you around. Real physics throughout - the sweeper shoves on contact and
the balancer has to catch it. Wears the anduril skin, blue sky, and face screen.
"""
import math
import os
import threading

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import course  # noqa: E402
import src.rsbot.model as model  # noqa: E402

# course + dress-up, all set before the first load() in Sim._reset
model.SCENE_EXTRA = course.XML
model.SKYBOX_FILE = os.path.abspath("renders/sky/cubemap_cross.png")
model.SKYBOX_GRID = "3 4"
model.SKYBOX_LAYOUT = ".U..LFRB.D.."
model.SCREEN_TEX = (256, 256)

from pathlib import Path  # noqa: E402
from screen_lib import make_wordmark, FaceScreen, orient_screen, upload_screen  # noqa: E402
_dd = Path("renders/decal"); _dd.mkdir(exist_ok=True, parents=True)
make_wordmark("RS-BOT", _dd / "word.png", _dd / "word_r.png")
model.DECAL_FILES = (os.path.abspath(_dd / "word.png"),
                     os.path.abspath(_dd / "word_r.png"))

import serve  # noqa: E402
from serve import Sim, Handler, PORT as _P  # noqa: E402
from render_lib import apply_skin, hide_human  # noqa: E402

PORT = 8782


class CourseSim(Sim):
    def _reset(self):
        super()._reset()
        apply_skin(self.m, "anduril")
        hide_human(self.m)
        sid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, course.SPINNER)
        self.mocapid = int(self.m.body_mocapid[sid])
        self.face = FaceScreen(*model.SCREEN_TEX)

    def _pre_step(self):
        # spin the sweeper about z; a mocap body moves kinematically and shoves
        # the robot on contact
        a = course.SPIN_RATE * self.d.time
        self.d.mocap_quat[self.mocapid] = [math.cos(a / 2), 0.0, 0.0,
                                           math.sin(a / 2)]

    def _on_render(self, renderer):
        upload_screen(self.m, renderer, orient_screen(self.face.frame(self.d.time)))


SIM = CourseSim()
serve.SIM = SIM             # Handler reads serve.SIM

if __name__ == "__main__":
    from http.server import ThreadingHTTPServer
    threading.Thread(target=SIM.run, daemon=True).start()
    print(f"rs-bot course live at http://localhost:{PORT}")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
