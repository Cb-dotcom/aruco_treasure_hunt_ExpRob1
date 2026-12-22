#!/usr/bin/env python3
"""Generate the Nav2 map (map/treasure_map.*) from the collision boxes of the Gazebo world.

    ros2 run treasure_hunt_autonomy_bringup generate_map.py
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

PACKAGE_DIR = Path(__file__).resolve().parents[1]
WORLD = Path(get_package_share_directory("erl1")) / "worlds/treasure_world.sdf"
OUTPUT = PACKAGE_DIR / "map"

RESOLUTION = 0.05
ORIGIN_X = -11.0
ORIGIN_Y = -11.0
WIDTH = 440
HEIGHT = 440

# White = free; black = occupied.
grid = bytearray([254] * (WIDTH * HEIGHT))


def parse_pose(element):
    if element is None or not element.text:
        return [0.0] * 6
    return [float(v) for v in element.text.split()]


def add_box(cx, cy, yaw, sx, sy):
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    for row in range(HEIGHT):
        y = ORIGIN_Y + (HEIGHT - row - 0.5) * RESOLUTION

        for col in range(WIDTH):
            x = ORIGIN_X + (col + 0.5) * RESOLUTION

            dx = x - cx
            dy = y - cy

            local_x = cos_yaw * dx + sin_yaw * dy
            local_y = -sin_yaw * dx + cos_yaw * dy

            if abs(local_x) <= sx / 2 and abs(local_y) <= sy / 2:
                grid[row * WIDTH + col] = 0


root = ET.parse(WORLD).getroot()
count = 0

for model in root.findall(".//world/model"):
    name = model.get("name", "")

    if not (name.startswith("wall_") or
            name.startswith("inner_wall_") or
            name.startswith("aruco_box_")):
        continue

    mx, my, _, _, _, myaw = parse_pose(model.find("pose"))

    for link in model.findall("link"):
        lx, ly, _, _, _, lyaw = parse_pose(link.find("pose"))

        cx = mx + math.cos(myaw) * lx - math.sin(myaw) * ly
        cy = my + math.sin(myaw) * lx + math.cos(myaw) * ly

        for collision in link.findall("collision"):
            size_el = collision.find("geometry/box/size")
            if size_el is None:
                continue

            sx, sy, _ = map(float, size_el.text.split())
            px, py, _, _, _, pyaw = parse_pose(collision.find("pose"))

            yaw = myaw + lyaw
            bx = cx + math.cos(yaw) * px - math.sin(yaw) * py
            by = cy + math.sin(yaw) * px + math.cos(yaw) * py

            add_box(bx, by, yaw + pyaw, sx, sy)
            count += 1
            print(f"Added {name}: ({bx:.2f}, {by:.2f})")

OUTPUT.mkdir(parents=True, exist_ok=True)

with (OUTPUT / "treasure_map.pgm").open("wb") as file:
    file.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
    file.write(grid)

(OUTPUT / "treasure_map.yaml").write_text(
    "image: treasure_map.pgm\n"
    f"resolution: {RESOLUTION}\n"
    f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n"
    "negate: 0\n"
    "occupied_thresh: 0.65\n"
    "free_thresh: 0.196\n"
    "mode: trinary\n"
)

print(f"\nGenerated {count} collision boxes.")
print(f"Map: {WIDTH}x{HEIGHT}, resolution {RESOLUTION} m/cell")
print(f"Saved to {OUTPUT}")
