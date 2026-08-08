"""Render helpers: swappable robot skins and scene dressing.

Render-only. Skins recolour the visual geoms after load (meshes=True); they do
not touch physics, mass, or any check. Add a skin by dropping a dict into SKINS.
"""
import mujoco

# body = printed structure (chassis, thighs, shins, yokes, brackets)
# link = the parallelogram rods and idler
# body      = printed structure, single colour (classic)
# body_light / body_dark = two-tone grey scheme (anduril): the chassis reads
#     lighter, the limbs darker, so the shape stays legible against a dark sky
# link      = the parallelogram rods and idler (the orange accent)
SKINS = {
    # the original: orange PA6-CF, blue linkage
    "classic": {"body": (0.88, 0.45, 0.13, 1.0), "link": (0.20, 0.55, 0.85, 1.0)},
    # defence-product / Portal look: two greys, hot-orange linkage
    "anduril": {"body_light": (0.42, 0.44, 0.47, 1.0),
                "body_dark": (0.20, 0.21, 0.23, 1.0),
                "link": (0.98, 0.42, 0.06, 1.0)},
}

# limb geoms take body_dark; anything else on the body takes body_light
_DARK = ("cad_thigh", "cad_shin", "cad_ankle", "cad_rollbracket")


def _gname(m, i):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or ""


def apply_skin(m, skin):
    """Recolour body and linkage geoms in place. `skin` is a name or a dict."""
    s = SKINS[skin] if isinstance(skin, str) else skin
    for i in range(m.ngeom):
        n = _gname(m, i)
        if n.startswith("cad_") and not n.startswith(("cad_wheel", "cad_servo")):
            if "body" in s:                       # single-colour skin
                m.geom_rgba[i] = s["body"]
            else:                                 # two-tone grey skin
                m.geom_rgba[i] = s["body_dark"] if n.startswith(_DARK) else s["body_light"]
        elif n.startswith(("lk_rod", "lk_idler")):
            m.geom_rgba[i] = s["link"]


def hide_human(m):
    """Drop the scale-reference figure so the background is clean."""
    hb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "human")
    if hb < 0:
        return
    for i in range(m.ngeom):
        if m.geom_bodyid[i] == hb:
            m.geom_rgba[i] = [0, 0, 0, 0]
