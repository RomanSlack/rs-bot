"""An obstacle course spliced into the sandbox world (model.SCENE_EXTRA).

Ninja-warrior style, laid out along +x: material zones with different grip, a
pair of speed bumps, a powered rotating sweeper arm, and a finish pad. The
sweeper is a mocap body (kinematically spun from the sim loop) so it shoves the
robot on contact without adding a joint to the model.

    import course, src.rsbot.model as model
    model.SCENE_EXTRA = course.XML

Drive forward (W) from the start pad and try to get past the sweeper.
"""

SPINNER = "spinner"       # mocap body name
SPIN_RATE = 1.7           # rad/s, set by the sim loop each step
ARM_Z = 0.30              # sweeper arm height (world m) - mid-chassis

_LANE_HY = 0.34           # half-width of the lane in y


def _mat(name, cx, hx, rgba, fric):
    return (f'<geom name="{name}" type="box" size="{hx} {_LANE_HY} 0.003" '
            f'pos="{cx} 0 0.003" rgba="{rgba}" friction="{fric}"/>')


def _bump(name, cx):
    return (f'<geom name="{name}" type="cylinder" size="0.018" '
            f'fromto="{cx} -{_LANE_HY} 0  {cx} {_LANE_HY} 0" '
            f'rgba="0.86 0.38 0.06 1" friction="1.0 0.005 0.0001"/>')


XML = "\n    ".join([
    "<!-- obstacle course (course.py) -->",
    # start pad
    _mat("mat_start", 0.15, 0.30, "0.18 0.19 0.21 1", "1.4 0.01 0.001"),
    # high-grip rubber
    _mat("mat_rubber", 0.75, 0.22, "0.10 0.10 0.12 1", "2.2 0.01 0.001"),
    # speed bumps
    _bump("bump_1", 1.12),
    _bump("bump_2", 1.30),
    # slick zone (low grip)
    _mat("mat_slick", 1.92, 0.28, "0.42 0.58 0.72 1", "0.45 0.005 0.0001"),
    # finish pad
    _mat("mat_finish", 3.05, 0.32, "0.16 0.30 0.16 1", "1.4 0.01 0.001"),
    # side rails, purely visual, to read as a lane
    f'<geom name="rail_l" type="box" size="1.6 0.012 0.03" '
    f'pos="1.5 {_LANE_HY+0.012} 0.03" rgba="0.30 0.31 0.34 1"/>',
    f'<geom name="rail_r" type="box" size="1.6 0.012 0.03" '
    f'pos="1.5 -{_LANE_HY+0.012} 0.03" rgba="0.30 0.31 0.34 1"/>',
    # the powered sweeper: a mocap body spun about z from the sim loop
    f'<body name="{SPINNER}" mocap="true" pos="2.45 0.42 0">',
    '  <geom name="spin_post" type="cylinder" size="0.022" '
    'fromto="0 0 0 0 0 0.58" rgba="0.12 0.13 0.15 1"/>',
    f'  <geom name="spin_arm" type="box" size="0.26 0.022 0.026" '
    f'pos="-0.26 0 {ARM_Z}" rgba="0.86 0.35 0.05 1"/>',
    f'  <geom name="spin_tip" type="box" size="0.05 0.045 0.045" '
    f'pos="-0.52 0 {ARM_Z}" rgba="0.95 0.52 0.10 1"/>',
    "</body>",
])
