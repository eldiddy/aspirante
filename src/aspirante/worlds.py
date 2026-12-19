"""Procedural houses for the coverage benchmark: one description gives the Gazebo world and the map.

Every house is a list of axis-aligned boxes (walls and furniture parts). The world file renders
them in Gazebo; the map is what a 2D lidar mounted at LIDAR_Z would see of the same boxes: walls,
sofas, beds and the legs of tables and chairs, but not table tops. Space outside the outer walls
is unknown, as it would be after mapping the house from inside.

    ros2 run aspirante generate_worlds --worlds worlds --maps maps
"""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass, field

import numpy as np

LIDAR_Z = 0.17  # TurtleBot3 waffle LDS height above the floor
WALL_H, WALL_T = 1.0, 0.12
RES = 0.05

COLORS = {
    "wall": (0.93, 0.90, 0.84),
    "wood": (0.55, 0.38, 0.24),
    "dark_wood": (0.36, 0.25, 0.17),
    "green": (0.30, 0.45, 0.33),
    "sage": (0.56, 0.64, 0.52),
    "cream": (0.90, 0.86, 0.76),
    "stone": (0.62, 0.60, 0.56),
    "steel": (0.70, 0.71, 0.72),
}


@dataclass
class Box:
    x: float  # centre
    y: float
    sx: float
    sy: float
    sz: float
    z0: float = 0.0  # bottom height
    color: str = "wall"
    name: str = "part"


@dataclass
class House:
    name: str
    title: str
    size: tuple[float, float]  # outer width (x) and depth (y); the house spans [0, w] x [0, d]
    start: tuple[float, float]
    parts: list[Box] = field(default_factory=list)

    # --- walls -----------------------------------------------------------------------------
    def hwall(self, y: float, x0: float, x1: float, doors=()):
        """Wall along x at height y, with door gaps given as (centre_x, width)."""
        for a, b in _segments(x0, x1, doors):
            self.parts.append(Box((a + b) / 2, y, b - a + WALL_T, WALL_T, WALL_H, name="wall"))

    def vwall(self, x: float, y0: float, y1: float, doors=()):
        for a, b in _segments(y0, y1, doors):
            self.parts.append(Box(x, (a + b) / 2, WALL_T, b - a + WALL_T, WALL_H, name="wall"))

    def outer(self):
        w, d = self.size
        self.hwall(0, 0, w)
        self.hwall(d, 0, w)
        self.vwall(0, 0, d)
        self.vwall(w, 0, d)

    # --- furniture --------------------------------------------------------------------------
    def table(self, x, y, w, d, h=0.74, color="wood", leg=0.06):
        self.parts.append(Box(x, y, w, d, 0.04, h - 0.04, color, "table_top"))
        for sx in (-1, 1):
            for sy in (-1, 1):
                lx, ly = x + sx * (w / 2 - leg), y + sy * (d / 2 - leg)
                self.parts.append(Box(lx, ly, leg, leg, h - 0.04, 0, "dark_wood", "table_leg"))

    def chair(self, x, y, facing="+y", color="dark_wood"):
        s, leg = 0.44, 0.04
        self.parts.append(Box(x, y, s, s, 0.04, 0.44, color, "chair_seat"))
        for sx in (-1, 1):
            for sy in (-1, 1):
                self.parts.append(
                    Box(x + sx * (s / 2 - leg), y + sy * (s / 2 - leg), leg, leg, 0.44, 0, color, "chair_leg")
                )
        off = {"+y": (0, -s / 2), "-y": (0, s / 2), "+x": (-s / 2, 0), "-x": (s / 2, 0)}[facing]
        bx, by = (s, 0.04) if facing in "+y-y" else (0.04, s)
        self.parts.append(Box(x + off[0], y + off[1], bx, by, 0.45, 0.48, color, "chair_back"))

    def solid(self, x, y, w, d, h, color, name):
        """Furniture that reaches the floor: sofa, bed, wardrobe, counter, bathtub."""
        self.parts.append(Box(x, y, w, d, h, 0, color, name))

    def sofa(self, x, y, w, d, back="-y", color="green"):
        self.solid(x, y, w, d, 0.42, color, "sofa")
        if back in ("-y", "+y"):
            by = y - d / 2 + 0.1 if back == "-y" else y + d / 2 - 0.1
            self.parts.append(Box(x, by, w, 0.2, 0.4, 0.42, color, "sofa_back"))
        else:
            bx = x - w / 2 + 0.1 if back == "-x" else x + w / 2 - 0.1
            self.parts.append(Box(bx, y, 0.2, d, 0.4, 0.42, color, "sofa_back"))

    def stool(self, x, y, color="steel"):
        """Bar stool: a 0.36 m seat on four thin legs, a cluster of posts for the lidar."""
        s, leg = 0.36, 0.03
        self.parts.append(Box(x, y, s, s, 0.04, 0.66, color, "stool_seat"))
        for sx in (-1, 1):
            for sy in (-1, 1):
                self.parts.append(
                    Box(x + sx * (s / 2 - leg), y + sy * (s / 2 - leg), leg, leg, 0.66, 0, color, "stool_leg")
                )

    def plant(self, x, y):
        self.solid(x, y, 0.32, 0.32, 0.35, "stone", "plant_pot")
        self.parts.append(Box(x, y, 0.5, 0.5, 0.6, 0.35, "green", "plant"))


def _segments(a0: float, a1: float, doors) -> list[tuple[float, float]]:
    cuts, out, pos = sorted((c - w / 2, c + w / 2) for c, w in doors), [], a0
    for s, e in cuts:
        if s > pos:
            out.append((pos, s))
        pos = max(pos, e)
    if a1 > pos:
        out.append((pos, a1))
    return out


# --------------------------------------------------------------------------------------------
# The benchmark: four homes, each harder than the last.
# --------------------------------------------------------------------------------------------


def studio() -> House:
    """Level 1: one open room with a sofa, a coffee table and a dining set."""
    h = House("studio", "Studio · one room", (6.0, 4.5), (1.0, 1.0))
    h.outer()
    h.sofa(4.4, 0.65, 2.0, 0.9, back="-y")
    h.table(4.4, 1.9, 1.0, 0.5, h=0.4)
    h.table(1.6, 3.3, 1.2, 0.8)
    h.chair(1.2, 2.55, "+y")
    h.chair(2.0, 2.55, "+y")
    h.plant(5.55, 4.05)
    return h


def two_rooms() -> House:
    """Level 2: the course's failure case, two rooms joined by a single door."""
    h = House("two_rooms", "Two rooms · one door", (8.0, 4.5), (1.0, 1.0))
    h.outer()
    h.vwall(4.0, 0, 4.5, doors=[(2.25, 0.9)])
    h.sofa(1.8, 3.85, 2.2, 0.9, back="+y")
    h.table(1.8, 2.5, 0.9, 0.5, h=0.4)
    h.solid(6.9, 3.15, 1.6, 2.0, 0.5, "cream", "bed")
    h.solid(5.0, 4.15, 1.0, 0.5, 0.6, "wood", "nightstand_shelf")
    h.plant(7.55, 0.45)
    return h


def apartment() -> House:
    """Level 3: four rooms off a corridor, 0.9 m doors, furniture in every room."""
    h = House("apartment", "Apartment · corridor and four rooms", (10.0, 7.0), (1.0, 3.5))
    h.outer()
    h.hwall(2.8, 0, 10, doors=[(3.9, 0.9), (7.2, 0.9)])  # corridor y in [2.8, 4.2]
    h.hwall(4.2, 0, 10, doors=[(2.4, 0.9), (6.8, 0.9)])
    h.vwall(4.6, 0, 2.8)
    h.vwall(5.4, 4.2, 7.0)
    # living room (top left)
    h.sofa(1.6, 6.45, 2.4, 0.9, back="+y")
    h.table(1.6, 5.4, 1.0, 0.55, h=0.42)
    h.solid(4.95, 5.6, 0.5, 1.6, 0.55, "dark_wood", "tv_cabinet")
    h.plant(0.45, 4.65)
    # bedroom (top right)
    h.solid(8.7, 5.85, 1.6, 2.1, 0.5, "cream", "bed")
    h.solid(6.0, 6.65, 1.0, 0.55, 1.9, "wood", "wardrobe")
    h.solid(7.6, 6.7, 0.45, 0.45, 0.5, "wood", "nightstand")
    # kitchen and dining (bottom left)
    h.solid(2.3, 0.35, 4.3, 0.6, 0.9, "stone", "counter")
    h.table(2.4, 1.6, 1.2, 0.7)
    h.chair(1.5, 1.6, "+x")
    h.chair(3.3, 1.6, "-x")
    # study (bottom right)
    h.table(8.6, 0.65, 1.6, 0.7)
    h.chair(8.6, 1.3, "-y")
    h.solid(5.0, 1.4, 0.45, 2.0, 1.8, "dark_wood", "bookshelf")
    return h


def family_house() -> House:
    """Level 4: seven rooms, a long hallway, 0.9 m doors and a cluttered dining room."""
    h = House("family_house", "Family house · seven rooms and clutter", (14.0, 9.0), (6.0, 4.4))
    h.outer()
    # hallway y in [3.6, 5.0]
    h.hwall(3.6, 0, 14, doors=[(2.0, 0.9), (6.0, 1.2), (9.6, 0.9), (12.6, 0.9)])
    h.hwall(5.0, 0, 14, doors=[(1.8, 0.9), (6.4, 0.9), (11.6, 0.9)])
    h.vwall(4.2, 0, 3.6)
    h.vwall(8.4, 0, 3.6)
    h.vwall(11.0, 0, 3.6)
    h.vwall(4.6, 5.0, 9.0)
    h.vwall(9.2, 5.0, 9.0)
    # living room (top left)
    h.sofa(2.3, 8.45, 2.6, 0.9, back="+y")
    h.sofa(0.55, 6.9, 0.9, 1.8, back="-x", color="sage")
    h.table(2.3, 7.2, 1.1, 0.6, h=0.42)
    h.solid(4.2, 7.2, 0.5, 1.8, 0.55, "dark_wood", "tv_cabinet")
    h.plant(4.1, 5.45)
    # dining room (top centre): table with six chairs
    h.table(6.9, 7.0, 1.8, 0.9)
    for cx in (6.3, 6.9, 7.5):
        h.chair(cx, 6.15, "+y")
        h.chair(cx, 7.85, "-y")
    h.solid(6.9, 8.65, 2.4, 0.5, 0.9, "wood", "sideboard")
    h.plant(5.05, 8.55)
    # master bedroom (top right)
    h.solid(12.6, 7.55, 1.8, 2.1, 0.5, "cream", "bed")
    h.solid(11.3, 8.65, 0.5, 0.5, 0.5, "wood", "nightstand")
    h.solid(13.75, 6.0, 0.45, 1.6, 1.9, "wood", "wardrobe")
    h.solid(9.75, 5.75, 0.9, 0.5, 0.75, "wood", "dresser")
    # kitchen (bottom left)
    h.solid(2.1, 0.35, 3.9, 0.6, 0.9, "stone", "counter")
    h.solid(0.35, 2.0, 0.6, 2.4, 0.9, "stone", "counter_side")
    h.table(2.6, 2.1, 1.0, 0.7)
    h.chair(2.1, 1.3, "+y")
    h.chair(3.1, 1.3, "+y")
    # bathroom (bottom centre-left)
    h.solid(6.3, 0.45, 1.6, 0.75, 0.55, "steel", "bathtub")
    h.solid(7.95, 2.4, 0.5, 0.6, 0.85, "cream", "sink")
    # kids' room (bottom centre-right)
    h.solid(9.7, 0.6, 2.0, 1.0, 0.45, "sage", "bed_small")
    h.table(10.4, 2.9, 0.9, 0.5)
    h.chair(10.4, 2.3, "+y")
    h.plant(8.85, 3.15)
    # office (bottom right)
    h.table(12.5, 0.55, 1.8, 0.7)
    h.chair(12.2, 1.3, "-y")
    h.solid(13.75, 2.4, 0.45, 2.0, 1.8, "dark_wood", "bookshelf")
    return h


def dense_loft() -> House:
    """Level 5: furniture everywhere. Aisles of 0.65-0.7 m between bookshelves and sofas, a dining
    table with eight chairs in pairs, a bar with stools and a kids' table with four small chairs: clusters
    of thin legs the lidar sees as scattered posts, and 0.8 m doors."""
    h = House("dense_loft", "Dense loft · narrow aisles and chair legs", (12.0, 8.0), (1.0, 4.0))
    h.outer()
    # private rooms on the right, x in [8, 12]: library (bottom) and kids' room (top)
    h.vwall(8.0, 0, 8.0, doors=[(1.6, 0.8), (6.4, 0.8)])
    h.hwall(4.0, 8.0, 12.0)
    # living area (bottom left): two sofas and a coffee table with 0.65-0.7 m between them
    h.sofa(2.2, 0.5, 2.4, 0.8, back="-y")
    h.table(2.2, 1.6, 1.2, 0.6, h=0.42)  # front of sofa at 0.9, table from 1.3: 0.4 m (legs only)
    h.sofa(3.85, 1.4, 0.8, 1.8, back="+x", color="sage")  # 0.65 m from the table end (2.8 -> 3.45)
    h.solid(0.3, 2.4, 0.45, 1.4, 0.5, "dark_wood", "tv_bench")
    h.plant(5.2, 0.4)
    h.plant(0.4, 0.4)
    # dining (top left): table with eight chairs in pairs
    h.table(2.6, 6.2, 2.2, 1.0)
    for cx in (1.9, 3.3):
        h.chair(cx, 5.35, "+y")
        h.chair(cx, 7.05, "-y")
    for cy in (5.95, 6.45):
        h.chair(1.1, cy, "+x")
        h.chair(4.1, cy, "-x")
    h.plant(0.4, 7.6)
    # kitchen and bar (centre): island with four stools on its living side
    h.solid(6.6, 7.65, 2.6, 0.6, 0.9, "stone", "counter")
    h.solid(6.4, 5.4, 1.8, 0.7, 0.9, "stone", "island")
    for sx in (5.75, 6.2, 6.65, 7.1):
        h.stool(sx, 4.75)
    h.solid(7.6, 3.0, 0.5, 0.9, 0.8, "wood", "cabinet")
    # library (bottom right): two bookshelf rows, 0.7 m aisles between them, the wall and the end wall
    for y in (0.935, 1.985):
        h.solid(10.25, y, 1.9, 0.35, 1.8, "dark_wood", "bookshelf")
    h.solid(11.7, 3.55, 0.35, 0.65, 1.2, "wood", "filing_cabinet")
    h.table(10.0, 3.3, 1.2, 0.6)
    h.chair(10.0, 2.75, "+y")
    # kids' room (top right): bed, toy chest and a small table with four small chairs
    h.solid(11.0, 7.1, 1.8, 1.0, 0.45, "sage", "bed_small")
    h.solid(8.5, 7.6, 0.8, 0.45, 0.45, "wood", "toy_chest")
    h.table(9.9, 5.4, 0.7, 0.7, h=0.5)
    for dx, dy, f in ((0, -0.55, "+y"), (0, 0.55, "-y"), (-0.55, 0, "+x"), (0.55, 0, "-x")):
        h.chair(9.9 + dx, 5.4 + dy, f, "cream")
    h.plant(11.6, 4.45)
    return h


HOUSES = {f.__name__: f for f in (studio, two_rooms, apartment, family_house, dense_loft)}


# --------------------------------------------------------------------------------------------
# Outputs
# --------------------------------------------------------------------------------------------


def occupancy(house: House, res: float = RES, margin: float = 0.5) -> tuple[np.ndarray, tuple[float, float]]:
    """Map as map_server publishes it (row 0 at the origin): 0 free, 100 occupied, -1 unknown."""
    w, d = house.size
    origin = (-margin, -margin)
    rows, cols = int(round((d + 2 * margin) / res)), int(round((w + 2 * margin) / res))
    occ = np.zeros((rows, cols), dtype=np.int8)
    for b in house.parts:
        if b.z0 <= LIDAR_Z <= b.z0 + b.sz:
            c0, c1 = _span(b.x - b.sx / 2, b.x + b.sx / 2, origin[0], res, cols)
            r0, r1 = _span(b.y - b.sy / 2, b.y + b.sy / 2, origin[1], res, rows)
            occ[r0:r1, c0:c1] = 100
    occ[_outside(occ == 100)] = -1
    return occ, origin


def _span(a: float, b: float, origin: float, res: float, n: int) -> tuple[int, int]:
    return max(0, int(math.floor((a - origin) / res))), min(n, int(math.ceil((b - origin) / res)))


def _outside(walls: np.ndarray) -> np.ndarray:
    """Cells connected to the map border without crossing a wall."""
    from collections import deque

    out = np.zeros_like(walls)
    rows, cols = walls.shape
    queue = deque((r, c) for r in range(rows) for c in (0, cols - 1)) + deque(
        (r, c) for c in range(cols) for r in (0, rows - 1)
    )
    while queue:
        r, c = queue.popleft()
        if 0 <= r < rows and 0 <= c < cols and not out[r, c] and not walls[r, c]:
            out[r, c] = True
            queue.extend(((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)))
    return out


def write_map(house: House, folder: str) -> str:
    occ, origin = occupancy(house)
    img = np.full(occ.shape, 205, np.uint8)
    img[occ == 0] = 254
    img[occ == 100] = 0
    img = np.flipud(img)  # PGM rows start at the top of the map
    os.makedirs(folder, exist_ok=True)
    pgm = os.path.join(folder, house.name + ".pgm")
    with open(pgm, "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.tobytes())
    yml = os.path.join(folder, house.name + ".yaml")
    with open(yml, "w") as f:
        f.write(
            f"image: {house.name}.pgm\nmode: trinary\nresolution: {RES}\n"
            f"origin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.15\n"
        )
    return yml


def _material(color: str) -> str:
    r, g, b = COLORS[color]
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>"


def _camera(name: str, pose: str, hfov: float, width: int, height: int) -> str:
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <camera><horizontal_fov>{hfov:.4f}</horizontal_fov>
            <image><width>{width}</width><height>{height}</height></image>
            <clip><near>0.1</near><far>100</far></clip></camera>
          <always_on>1</always_on><update_rate>10</update_rate><visualize>false</visualize>
          <topic>/{name}/image</topic>
        </sensor>
      </link>
    </model>"""


def cameras(house: House) -> dict[str, tuple[str, float]]:
    """Overhead and three-quarter views that frame the whole house (pose string, hfov)."""
    w, d = house.size
    aspect = 16 / 9
    hfov = 1.0
    span = max(w, d * aspect) * 1.08
    z = span / 2 / math.tan(hfov / 2)
    overhead = (f"{w / 2} {d / 2} {z:.2f} 0 {math.pi / 2:.4f} {math.pi / 2:.4f}", hfov)
    pitch = 0.75
    dist = max(w, d) * 1.05
    hero = (
        f"{w / 2} {d / 2 - dist * math.cos(pitch):.2f} {dist * math.sin(pitch):.2f} 0 {pitch} {math.pi / 2:.4f}",
        1.15,
    )
    return {"overhead_cam": overhead, "hero_cam": hero}


def to_sdf(house: House) -> str:
    links = []
    for i, b in enumerate(house.parts):
        geom = f"<geometry><box><size>{b.sx:.3f} {b.sy:.3f} {b.sz:.3f}</size></box></geometry>"
        links.append(
            f"""      <link name="{b.name}_{i}"><pose>{b.x:.3f} {b.y:.3f} {b.z0 + b.sz / 2:.3f} 0 0 0</pose>
        <collision name="c">{geom}</collision>
        <visual name="v">{geom}{_material(b.color)}</visual></link>"""
        )
    w, d = house.size
    cams = "".join(_camera(n, p, f, 1280, 720) for n, (p, f) in cameras(house).items())
    floor = f"<geometry><box><size>{w:.2f} {d:.2f} 0.01</size></box></geometry>"
    return f"""<?xml version="1.0"?>
<!-- Generated by aspirante/worlds.py ({house.name}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="default">
    <physics name="2ms" type="ignored"><max_step_size>0.003</max_step_size><real_time_factor>2.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.85 0.82 0.76 1</background><shadows>true</shadows></scene>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.88 0.82 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
    <model name="ground"><static>true</static><link name="l">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>{_material("sage")}</visual>
    </link></model>
    <model name="floor"><static>true</static><pose>{w / 2} {d / 2} 0.005 0 0 0</pose><link name="l">
      <visual name="v">{floor}{_material("wood")}</visual></link></model>
    <model name="{house.name}"><static>true</static>
{chr(10).join(links)}
    </model>{cams}
  </world>
</sdf>
"""


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--worlds", default="worlds")
    p.add_argument("--maps", default="maps")
    p.add_argument("--index", default="config/houses.yaml", help="start poses and sizes for the launch file")
    a = p.parse_args(argv)
    os.makedirs(a.worlds, exist_ok=True)
    lines = []
    for name, make in HOUSES.items():
        house = make()
        with open(os.path.join(a.worlds, name + ".sdf"), "w") as f:
            f.write(to_sdf(house))
        write_map(house, a.maps)
        lines.append(
            f'{name}:\n  title: "{house.title}"\n  start: [{house.start[0]}, {house.start[1]}]\n'
            f"  size: [{house.size[0]}, {house.size[1]}]\n"
            + "".join(f'  {cam}: {{pose: "{pose}", hfov: {hfov}}}\n' for cam, (pose, hfov) in cameras(house).items())
        )
        print(f"{name}: {len(house.parts)} parts, start {house.start}")
    with open(a.index, "w") as f:
        f.write("# Generated by aspirante/worlds.py\n" + "".join(lines))


if __name__ == "__main__":
    main()
