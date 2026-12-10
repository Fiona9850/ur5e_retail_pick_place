"""Load retail_scene.yaml and turn it into simple geometric primitives.

Both the Gazebo world generator and the MoveIt planning-scene publisher use this
module, so the simulated world and the robot's collision model always match.
"""
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

Vec3 = Tuple[float, float, float]
RGBA = Tuple[float, float, float, float]


def default_scene_file() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('ur5e_retail_gazebo'),
                        'config', 'retail_scene.yaml')


@dataclass
class Box:
    """Axis-aligned box: full size and centre position in the world frame."""
    name: str
    size: Vec3
    xyz: Vec3
    rgba: RGBA


@dataclass
class Item:
    """A pickable item standing on a shelf board."""
    name: str
    shape: str              # 'box' or 'cylinder'
    dims: Tuple[float, ...]  # box: (sx, sy, sz); cylinder: (radius, length)
    xyz: Vec3               # centre of the item in the world frame
    rgba: RGBA
    mass: float

    @property
    def height(self) -> float:
        return self.dims[2] if self.shape == 'box' else self.dims[1]

    @property
    def depth_x(self) -> float:
        """Extent along x (towards the shelf)."""
        return self.dims[0] if self.shape == 'box' else 2.0 * self.dims[0]

    @property
    def front_x(self) -> float:
        """x of the item face that looks at the robot."""
        return self.xyz[0] - self.depth_x / 2.0


@dataclass
class Camera:
    xyz: Vec3
    rpy: Vec3
    width: int
    height: int
    hfov: float
    update_rate: float
    topic: str


@dataclass
class Scene:
    robot_base_z: float
    camera: Optional[Camera] = None
    static_models: Dict[str, List[Box]] = field(default_factory=dict)
    items: List[Item] = field(default_factory=list)
    drop_xyz: Vec3 = (0.0, 0.0, 0.0)     # centre of the tote floor (top surface)
    shelf_front_x: float = 0.0
    shelf_depth: float = 0.0
    shelf_width: float = 0.0
    shelf_thickness: float = 0.0
    board_tops: List[float] = field(default_factory=list)

    def item(self, name: str) -> Item:
        for it in self.items:
            if it.name == name:
                return it
        raise KeyError(f'unknown item "{name}" (known: {[i.name for i in self.items]})')


def _rgba(rgb, alpha=1.0) -> RGBA:
    return (float(rgb[0]), float(rgb[1]), float(rgb[2]), alpha)


def load_scene(path: Optional[str] = None) -> Scene:
    with open(path or default_scene_file(), 'r') as f:
        cfg = yaml.safe_load(f)

    scene = Scene(robot_base_z=float(cfg['robot']['base_z']))

    # --- pedestal under the robot -----------------------------------------
    pd = cfg['pedestal']
    sx, sy, sz = pd['size']
    scene.static_models['pedestal'] = [
        Box('pedestal', (sx, sy, sz), (pd['xy'][0], pd['xy'][1], sz / 2.0), _rgba(pd['color']))]

    # --- shelf: boards, two side panels and a back panel ----------------------
    sh = cfg['shelf']
    fx, d, w, h, t = sh['front_x'], sh['depth'], sh['width'], sh['height'], sh['thickness']
    cx = fx + d / 2.0
    wood = _rgba(sh['color'])
    parts = []
    for i, top in enumerate(sh['board_tops']):
        parts.append(Box(f'board_{i}', (d, w - 2 * t, t), (cx, 0.0, top - t / 2.0), wood))
    parts.append(Box('side_left', (d, t, h), (cx, w / 2.0 - t / 2.0, h / 2.0), wood))
    parts.append(Box('side_right', (d, t, h), (cx, -(w / 2.0 - t / 2.0), h / 2.0), wood))
    parts.append(Box('back', (t, w, h), (fx + d + t / 2.0, 0.0, h / 2.0), _rgba(sh['back_color'])))
    scene.static_models['shelf'] = parts
    scene.shelf_front_x = fx
    scene.shelf_depth, scene.shelf_width, scene.shelf_thickness = d, w, t
    scene.board_tops = list(sh['board_tops'])

    # --- items ------------------------------------------------------------------
    for it in cfg.get('items', []):
        if it['shape'] == 'box':
            dims = tuple(float(v) for v in it['size'])
            height = dims[2]
        elif it['shape'] == 'cylinder':
            dims = (float(it['radius']), float(it['length']))
            height = dims[1]
        else:
            raise ValueError(f'item {it["name"]}: unknown shape {it["shape"]}')
        z = sh['board_tops'][it['board']] + height / 2.0 + 0.001
        x = fx + float(it.get('inset', 0.10))
        scene.items.append(Item(it['name'], it['shape'], dims, (x, float(it['y']), z),
                                _rgba(it['color']), float(it.get('mass', 0.15))))

    # --- packing table + open tote ------------------------------------------------
    ds = cfg['drop_station']
    tx, ty = ds['table_xy']
    tsx, tsy, th = ds['table_size']
    ix, iy = ds['tote_inner']
    wh, wt = ds['tote_wall_height'], ds['tote_wall_thickness']
    tote_rgba = _rgba(ds['tote_color'])
    floor_z = th + wt / 2.0
    wall_z = th + wt + wh / 2.0
    scene.static_models['drop_station'] = [
        Box('table', (tsx, tsy, th), (tx, ty, th / 2.0), _rgba(ds['table_color'])),
        Box('tote_floor', (ix + 2 * wt, iy + 2 * wt, wt), (tx, ty, floor_z), tote_rgba),
        Box('tote_wall_px', (wt, iy + 2 * wt, wh), (tx + ix / 2.0 + wt / 2.0, ty, wall_z), tote_rgba),
        Box('tote_wall_nx', (wt, iy + 2 * wt, wh), (tx - ix / 2.0 - wt / 2.0, ty, wall_z), tote_rgba),
        Box('tote_wall_py', (ix, wt, wh), (tx, ty + iy / 2.0 + wt / 2.0, wall_z), tote_rgba),
        Box('tote_wall_ny', (ix, wt, wh), (tx, ty - iy / 2.0 - wt / 2.0, wall_z), tote_rgba),
    ]
    scene.drop_xyz = (tx, ty, th + wt)

    # --- camera + its mount (pole and bracket are obstacles for the robot too) ---
    cam = cfg.get('camera')
    if cam:
        scene.camera = Camera(tuple(cam['xyz']), tuple(cam['rpy']), int(cam['width']),
                              int(cam['height']), float(cam['hfov']),
                              float(cam['update_rate']), cam['topic'])
        mx, my = cam['mount_xy']
        cx, cy, cz = cam['xyz']
        grey = (0.2, 0.2, 0.22, 1.0)
        scene.static_models['camera_mount'] = [
            Box('pole', (0.04, 0.04, cz + 0.05), (mx, my, (cz + 0.05) / 2.0), grey),
            Box('bracket', (abs(cx - mx) + 0.04, 0.03, 0.03), ((mx + cx) / 2.0, my, cz + 0.05), grey),
        ]
    return scene
