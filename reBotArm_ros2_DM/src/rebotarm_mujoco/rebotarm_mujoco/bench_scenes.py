"""Two-finger MuJoCo workcells. Positions in metres, masses in kg."""
from dataclasses import dataclass
import math
import random
from xml.etree import ElementTree as ET


JOINT_TARGETS = "/rebotarm/mujoco/joint_targets"
PHYSICS_STATES = "/rebotarm/mujoco/physics_joint_states"
TABLE = 0.030
SCENES = {
    "default": (),
    "calibration": (),
    "s0": ("red_cube", "blue_block", "yellow_cylinder"),
    "s1": ("red_cube",),
    "g": ("red_cube",),
    "t1": ("egg", "cup"),
    "t2": ("cup",),
}


@dataclass(frozen=True)
class Scene:
    name: str = "default"
    seed: int = 0
    randomize: bool = False
    mass_g: float = 50.0
    friction: float = 1.5

    def __post_init__(self):
        if self.name not in SCENES:
            raise ValueError(f"Unknown scene {self.name!r}")
        if not (0 < self.mass_g <= 1000 and 0 < self.friction <= 10):
            raise ValueError("Expected 0 < mass_g <= 1000 and 0 < friction <= 10")
        if self.randomize and self.name not in ("s0", "g"):
            raise ValueError("randomize is only available for s0 and g")

    @classmethod
    def from_node(cls, node):
        return cls(**{field: node.declare_parameter(key, getattr(cls, field)).value
                      for field, key in PARAMETERS.items()})

    @property
    def objects(self):
        return SCENES[self.name]


PARAMETERS = {"name": "scene", "seed": "seed", "randomize": "randomize",
              "mass_g": "mass_g", "friction": "friction"}


def launch_parameters():
    """Forward identical typed settings into dynamics, IK and RGB child launches."""
    from launch.substitutions import LaunchConfiguration
    from launch_ros.parameter_descriptions import ParameterValue

    return {
        key: ParameterValue(LaunchConfiguration(key, default=str(getattr(Scene, field))),
                            value_type=type(getattr(Scene, field)))
        for field, key in PARAMETERS.items()
    }


def _vec(values):
    return " ".join(f"{x:.9g}" for x in values)


def _geom(parent, name, pos, size, color, kind="box", *, solid=False, **attrs):
    return ET.SubElement(parent, "geom", name=name, type=kind, pos=_vec(pos),
                         size=_vec(size), rgba=color, contype=str(int(solid)),
                         conaffinity=str(int(solid)), **attrs)


def _paint(world, name, x, y, w, h, color):
    _geom(world, name, (x, y, TABLE + 0.00006), (w/2, h/2, 0.00004), color)


def _frame(world, name, xy, w, h, color):
    x, y = xy
    for s in (-1, 1):
        _paint(world, f"{name}_x{s}", x + s*w/2, y, .003, h+.003, color)
        _paint(world, f"{name}_y{s}", x, y + s*h/2, w-.003, .003, color)


def _goal(world, name, xy, z=TABLE):
    ET.SubElement(world, "site", name=f"{name}_goal", pos=_vec((*xy, z)),
                  size="0.001", rgba="0 0 0 0")


def _checkerboard(world):
    for i in range(10):
        for j in range(7):
            color = "0.05 0.05 0.05 1" if (i+j) % 2 else "0.96 0.96 0.96 1"
            _paint(world, f"checker_{i}_{j}", .48+(i-4.5)*.03, (j-3)*.03, .03, .03, color)


def _blocks(world, scene, bodies):
    rng = random.Random(scene.seed)
    if scene.name == "s0":
        stations = [(.20, .115, .006), (.30, .115, .006), (.398, .115, .006)]
    else:
        # Leave space for a vertical 160 mm lift even at the far jitter corner.
        stations = [(.24 if scene.name == "g" else .28, .08, .030)]
    colors = ("0.76 0.18 0.12 1", "0.04 0.42 0.65 1", "0.83 0.57 0.04 1")
    for name, (x, y, jitter), color in zip(scene.objects, stations, colors):
        body = bodies[name]
        shape = body.find("geom")
        if scene.name != "s0":
            shape.attrib.update(size=".02 .02 .02", mass=str(scene.mass_g/1000),
                                friction=f"{scene.friction} 0.04 0.01", priority="1")
        z = TABLE + float(shape.get("size").split()[-1])
        dx, dy = [rng.uniform(-jitter, jitter) if scene.randomize else 0 for _ in range(2)]
        body.set("pos", _vec((x+dx, -y+dy, z)))
        _goal(world, name, (x, y))
        width = .096 if name == "blue_block" else .076
        _frame(world, name+"_start", (x, -y), width, .076, "0.30 0.37 0.43 1")
        _frame(world, name+"_end", (x, y), width, .076, color)
        _paint(world, name+"_center", x, y, .008, .008, color)


def _free(world, name, xyz):
    body = ET.SubElement(world, "body", name=name, pos=_vec(xyz))
    ET.SubElement(body, "freejoint")
    return body


_CONTACT = dict(solid=True, condim="6", friction="1.2 0.02 0.003",
                solref=".002 1", solimp=".98 .995 .0005")


def _cup(world, x, y):
    # Open rigid shell with 2 mm facets and a 4 mm bottom, 150 g total.
    body = _free(world, "cup", (x, y, TABLE+.035))
    color = "0.06 0.57 0.66 1"
    _geom(body, "cup_floor", (0, 0, -.033), (.026, .002), color, "cylinder",
          mass=".054", **_CONTACT)
    for i in range(16):
        angle = i*math.pi/8
        _geom(body, f"cup_wall_{i}", (.025*math.cos(angle), .025*math.sin(angle), .002),
              (.001, .0052, .033), color, euler=_vec((0, 0, angle)), mass=".006", **_CONTACT)


def _fragile(world):
    egg = _free(world, "egg", (.237, -.116, TABLE+.021))
    _geom(egg, "egg_shell", (0, 0, 0), (.029, .021, .021), "0.96 0.68 0.40 1",
          "ellipsoid", mass=".055", **_CONTACT)
    _cup(world, .367, -.116)
    tray = ET.SubElement(world, "body", name="tray", pos=".302 .116 .030")
    _geom(tray, "tray_floor", (0, 0, .002), (.13, .065, .002),
          "0.25 0.36 0.43 1", **_CONTACT)
    for i in (-1, 0, 1):
        _geom(tray, f"divider_{i}", (.128*i, 0, .008), (.002, .065, .008),
              "0.56 0.74 0.78 1", solid=True)
    for i in (-1, 1):
        _geom(tray, f"rim_{i}", (0, .063*i, .008), (.126, .002, .008),
              "0.56 0.74 0.78 1", solid=True)
    _goal(world, "egg", (.237, .116), TABLE+.004)
    _goal(world, "cup", (.367, .116), TABLE+.004)


def hand_x(t):
    """Eight simulated seconds per cycle, reaching across the route at t=6."""
    return .505 + .115 * math.sin(math.pi*t/4)


def _keepout(world):
    _cup(world, .263, -.190)
    _goal(world, "cup", (.263, .190))
    _frame(world, "cup_end", (.263, .190), .094, .094, "0.03 0.54 0.31 1")
    _geom(world, "bollard", (.46, .15, .085), (.036, .055),
          "0.9 0.55 0.06 1", "cylinder", solid=True)
    hand = ET.SubElement(world, "body", name="dummy_hand", mocap="true",
                         pos=_vec((hand_x(0), 0, .13)))
    color = "0.91 0.42 0.16 1"
    _geom(hand, "palm", (0, 0, 0), (.041, .04, .014), color, solid=True)
    for i, length in enumerate((.027, .032, .036, .03)):
        _geom(hand, f"digit_{i}", (-.04-length, .027-.018*i, 0),
              (.007, length), color, "capsule", solid=True, euler="0 1.57079633 0")
    _geom(hand, "thumb", (-.025, -.048, 0), (.009, .024), color,
          "capsule", solid=True, euler="0 1.57079633 0")
    _geom(hand, "keepout", (-.036, 0, 0), (.115, .074, .085), "0.97 0.10 0.08 0.22")


def apply_scene(root, scene):
    """Compose a fresh in-memory MJCF tree. Never edit the installed model."""
    if scene.name == "default":
        return
    world = root.find("worldbody")
    if root.get("model") != "rebotarm_b601_colored" or world is None:
        raise ValueError("Bench scenes require rebotarm_b601_colored.xml")
    table = world.find("body[@name='task_table']")
    for name in ("task_pick_zone", "task_place_zone"):
        table.remove(table.find(f"geom[@name='{name}']"))
    root.find("./asset/material[@name='table_mat']").set("rgba", ".62 .66 .69 1")
    bodies = {name: world.find(f"body[@name='{name}']") for name in SCENES["s0"]}
    for name, body in bodies.items():
        if name not in scene.objects:
            world.remove(body)
    ET.SubElement(world, "camera", name="bench_side", mode="fixed", pos=".32 -.87 .54",
                  xyaxes="1 0 0 0 .42 .9075", fovy="44")
    # A neutral sheet with short 50 mm ticks helps compare frames without
    # introducing extra moving bodies or extra collision surfaces.
    root.find("./asset/texture[@name='floor_checker']").attrib.update(
        rgb1=".21 .25 .30", rgb2=".18 .21 .25")
    _frame(world, "table_outline", (.42, 0), .584, .504, ".22 .30 .34 1")
    for i in range(-5, 6):
        for side in (-1, 1):
            _paint(world, f"tick_{side}_{i}", .42+.05*i, .244*side,
                   .002, .012 if i % 2 == 0 else .007, ".19 .26 .30 1")
    if scene.name == "calibration":
        _checkerboard(world)
    elif scene.name == "t1":
        _fragile(world)
    elif scene.name == "t2":
        _keepout(world)
    else:
        _blocks(world, scene, bodies)
