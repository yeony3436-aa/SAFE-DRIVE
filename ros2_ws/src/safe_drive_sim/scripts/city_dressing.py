"""
Visual-only town dressing for the connected road world.

Adds buildings, street trees, hedges and street lamps around the road grid,
plus a distant skyline that hides the empty horizon. Everything is a visual
without collision, so vehicle dynamics, contact checks and the planar LiDAR
(which only hits collision geometry) are unaffected. The camera does see these
objects, so the colours avoid the saturated red, yellow, green and orange that
the scene-calibrated camera rules look for (see sensor_perception.py), and an
exclusion zone keeps the central signal lamps on a plain background.

The layout is deterministic: a fixed random seed always gives the same world.
Facade textures are generated here as small PNG files.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw

SEED = 20261117
ROAD_HALF_WIDTH_M = 4.0
SIDEWALK_OUTER_M = 5.8  # road centre to outer sidewalk edge
EAST_WEST_ROADS_Y = (-56.0, 0.0, 56.0)
NORTH_SOUTH_ROADS_X = (-36.0, 2.0, 36.0)
GRID_X = (-40.0, 40.0)
GRID_Y = (-60.0, 60.0)
# Straight test road south of the grid and its link to the central road; keep
# in step with generate_connected_road.py.
STRAIGHT_ROAD_Y = -100.0
STRAIGHT_ROAD_X = (-240.0, 150.0)
LINK_ROAD_X = 2.0
FLOOR_HEIGHT_M = 3.2
BAY_WIDTH_M = 3.0
SCRIPTS_URI = 'file://safe_drive_road/materials/scripts'
TEXTURES_URI = 'file://safe_drive_road/materials/textures'

# Facade wall colours (RGB 0-255). All are low-saturation so no lit pixel can
# satisfy the camera's ORANGE/RED/YELLOW/GREEN rules.
FACADES = {
    'Sand': (206, 192, 166),
    'Stone': (186, 186, 180),
    'Slate': (150, 160, 172),
    'Cream': (226, 222, 208),
    'Taupe': (168, 156, 146),
}
ROOF_COLOR = '0.36 0.37 0.39 1'
ROOF_UNIT_COLOR = '0.55 0.56 0.57 1'
TRUNK_COLOR = '0.30 0.26 0.23 1'
# Foliage keeps green below 1.35 x red, so it can never pass the camera's
# GREEN lamp rule (green > 1.4 x red) however brightly it is lit.
CROWN_COLORS = ('0.24 0.31 0.20 1', '0.27 0.34 0.22 1', '0.22 0.29 0.21 1')
HEDGE_COLOR = '0.23 0.30 0.20 1'
LAMP_COLOR = '0.26 0.27 0.29 1'
LAMP_HEAD_COLOR = '0.85 0.86 0.82 1'

# No dressing inside these (x0, x1, y0, y1) areas: the signal lamps and their
# camera windows, the two crossings and their sidewalk approaches, and the
# objects already placed in the source world.
EXCLUSIONS = (
    (-9.0, 11.0, -9.0, 9.0),      # central signalized intersection
    (20.0, 34.0, -7.5, 7.5),      # outer crossing at x=27 and pedestrian path
    (17.0, 25.5, 5.8, 10.8),      # north pavilion
    (-27.5, -20.5, -10.8, -5.8),  # south pavilion
    (-19.0, -12.0, -9.0, -5.8),   # south planting bed and lamp
)
# Road surfaces plus sidewalks and a small margin outside the grid. Nothing is
# placed on them. Street trees and lamps use their own offsets beyond these.
BASE_ROAD_CORRIDORS = (
    (STRAIGHT_ROAD_X[0] - 2.0, STRAIGHT_ROAD_X[1] + 2.0,
     STRAIGHT_ROAD_Y - SIDEWALK_OUTER_M, STRAIGHT_ROAD_Y + SIDEWALK_OUTER_M),
    (LINK_ROAD_X - SIDEWALK_OUTER_M, LINK_ROAD_X + SIDEWALK_OUTER_M,
     STRAIGHT_ROAD_Y, GRID_Y[0]),
)
ROAD_CORRIDORS = BASE_ROAD_CORRIDORS
BLOCKED = EXCLUSIONS + ROAD_CORRIDORS


def _overlaps(box, others, margin=0.0):
    x0, x1, y0, y1 = box
    return any(x0 < b1 + margin and x1 > b0 - margin and
               y0 < c1 + margin and y1 > c0 - margin
               for b0, b1, c0, c1 in others)


def _visual(link, name, geometry, pose, color=None, script=None,
            shadows=True):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = ' '.join(f'{v:g}' for v in pose)
    shape = ET.SubElement(ET.SubElement(visual, 'geometry'), geometry[0])
    for key, value in geometry[1].items():
        ET.SubElement(shape, key).text = value
    material = ET.SubElement(visual, 'material')
    if script:
        element = ET.SubElement(material, 'script')
        ET.SubElement(element, 'uri').text = SCRIPTS_URI
        ET.SubElement(element, 'uri').text = TEXTURES_URI
        ET.SubElement(element, 'name').text = script
    else:
        ET.SubElement(material, 'ambient').text = color
        ET.SubElement(material, 'diffuse').text = color
    if not shadows:
        ET.SubElement(visual, 'cast_shadows').text = 'false'


def _box(link, name, x, y, z, sx, sy, sz, **kwargs):
    _visual(link, name, ('box', {'size': f'{sx:g} {sy:g} {sz:g}'}),
            (x, y, z, 0, 0, 0), **kwargs)


@dataclass
class Building:
    x: float
    y: float
    width: float
    depth: float
    floors: int
    facade: str
    front: str = ''  # block side facing a street: south, north, west, east

    @property
    def footprint(self):
        return (self.x - self.width / 2, self.x + self.width / 2,
                self.y - self.depth / 2, self.y + self.depth / 2)


class Facades:
    """Write facade textures and one OGRE material per repeat count."""

    def __init__(self, texture_dir: Path):
        self.texture_dir = texture_dir
        self.materials: dict[str, tuple[str, int, int]] = {}

    def write_textures(self):
        for name, wall in FACADES.items():
            image = Image.new('RGB', (128, 128), wall)
            draw = ImageDraw.Draw(image)
            shade = tuple(int(c * 0.82) for c in wall)
            draw.rectangle((0, 116, 127, 127), fill=shade)          # floor band
            draw.rectangle((22, 26, 105, 100), fill=(58, 68, 80))   # window
            draw.rectangle((26, 30, 101, 62), fill=(92, 108, 124))  # sky glint
            draw.rectangle((62, 26, 65, 100), fill=shade)           # mullion
            draw.rectangle((18, 100, 109, 106), fill=(232, 232, 228))  # sill
            image.save(self.texture_dir / f'Facade_{name}.png')

    def material(self, facade: str, bays: int, floors: int) -> str:
        name = f'SafeDrive/Facade/{facade}_{bays}x{floors}'
        self.materials[name] = (facade, bays, floors)
        return name

    def script(self) -> str:
        blocks = ['// Generated by scripts/city_dressing.py. Do not edit.']
        for name, (facade, bays, floors) in sorted(self.materials.items()):
            # OGRE scales a texture about its centre (0.5, 0.5), so an even
            # repeat count leaves half a window at both face edges. Scrolling
            # by half a tile on that axis puts whole tiles back on the edges.
            scroll_u = 0.5 if bays % 2 == 0 else 0.0
            scroll_v = 0.5 if floors % 2 == 0 else 0.0
            blocks.append(
                f'material {name}\n{{\n  technique\n  {{\n    pass\n    {{\n'
                f'      ambient 0.75 0.75 0.75 1\n'
                f'      diffuse 0.9 0.9 0.9 1\n'
                f'      texture_unit\n      {{\n'
                f'        texture Facade_{facade}.png\n'
                f'        scale {1 / bays:.6f} {1 / floors:.6f}\n'
                f'        scroll {scroll_u:g} {scroll_v:g}\n'
                f'        tex_address_mode wrap\n'
                f'        filtering trilinear\n'
                f'      }}\n    }}\n  }}\n}}')
        return '\n\n'.join(blocks) + '\n'


def _blocks():
    """Return the grass areas enclosed by roads and sidewalks."""
    ys = sorted(EAST_WEST_ROADS_Y)
    blocks = []
    for x_left, x_right in zip(NORTH_SOUTH_ROADS_X, NORTH_SOUTH_ROADS_X[1:]):
        for y_low, y_high in zip(ys, ys[1:]):
            blocks.append((x_left + SIDEWALK_OUTER_M, x_right - SIDEWALK_OUTER_M,
                           y_low + SIDEWALK_OUTER_M, y_high - SIDEWALK_OUTER_M))
    return blocks


def _frontage_buildings(rng, block, placed,
                        streets=('south', 'north', 'west', 'east'), corner=14.0):
    """Line the street sides of a block with buildings behind a tree strip."""
    x0, x1, y0, y1 = block
    setback = 3.2
    buildings = []
    sides = [s for s in (('south', y0 + setback, 1), ('north', y1 - setback, -1))
             if s[0] in streets]
    for side, front, inward in sides:
        x = x0 + 1.0
        while True:
            width = rng.choice((9.0, 12.0, 15.0))
            if x + width > x1 - 1.0:
                break
            depth = rng.choice((9.0, 12.0))
            cx, cy = x + width / 2, front + inward * depth / 2
            floors = rng.randint(2, 6)
            building = Building(cx, cy, width, depth, floors,
                                rng.choice(list(FACADES)), side)
            if _overlaps(building.footprint, list(BLOCKED) + placed, 0.5):
                x += 1.0  # slide along the street and try again
                continue
            buildings.append(building)
            placed.append(building.footprint)
            x += width + rng.choice((2.0, 3.0, 4.0))
    for side, front, inward in (('west', x0 + setback, 1), ('east', x1 - setback, -1)):
        if side not in streets:
            continue
        y = y0 + corner
        while True:
            depth = rng.choice((9.0, 12.0))
            if y + depth > y1 - corner:
                break
            width = rng.choice((9.0, 12.0))
            cx, cy = front + inward * width / 2, y + depth / 2
            floors = rng.randint(2, 5)
            building = Building(cx, cy, width, depth, floors,
                                rng.choice(list(FACADES)), side)
            if _overlaps(building.footprint, list(BLOCKED) + placed, 0.5):
                y += 1.0
                continue
            buildings.append(building)
            placed.append(building.footprint)
            y += depth + rng.choice((3.0, 4.0))
    return buildings


def _skyline_buildings(rng, placed):
    """Scatter larger, plainer buildings beyond the grid toward the fog."""
    buildings = []
    for _ in range(400):
        if len(buildings) >= 46:
            break
        angle = rng.uniform(0, 2 * math.pi)
        x = math.cos(angle) * rng.uniform(70, 125)
        y = math.sin(angle) * rng.uniform(90, 145)
        if abs(x) < GRID_X[1] + 12 and abs(y) < GRID_Y[1] + 12:
            continue
        building = Building(x, y, rng.choice((12.0, 15.0, 18.0, 24.0)),
                            rng.choice((12.0, 15.0, 18.0)), rng.randint(4, 12),
                            rng.choice(list(FACADES)))
        if not _overlaps(building.footprint, list(ROAD_CORRIDORS) + placed, 4.0):
            buildings.append(building)
            placed.append(building.footprint)
    return buildings


def _add_building(link, facades, building, index, near):
    height = building.floors * FLOOR_HEIGHT_M
    # Faces share one repeat count; footprints use whole bays so windows on
    # both face directions keep roughly the same proportions.
    bays = max(2, round((building.width + building.depth) / 2 / BAY_WIDTH_M))
    material = facades.material(building.facade, bays, building.floors)
    prefix = f'building_{index:02d}'
    _box(link, prefix + '_body', building.x, building.y, height / 2,
         building.width, building.depth, height, script=material, shadows=near)
    _box(link, prefix + '_roof', building.x, building.y, height + 0.15,
         building.width + 0.4, building.depth + 0.4, 0.3, color=ROOF_COLOR,
         shadows=near)
    if near:
        _box(link, prefix + '_roof_unit', building.x + building.width * 0.15,
             building.y - building.depth * 0.1, height + 0.8,
             building.width * 0.3, building.depth * 0.3, 1.0,
             color=ROOF_UNIT_COLOR)


def _street_positions(spacing, offset, rng, jitter=0.8):
    """Yield (x, y) points on both sides of every road, away from junctions."""
    for road_y in EAST_WEST_ROADS_Y:
        for side in (-1, 1):
            x = GRID_X[0] + 8.0
            while x < GRID_X[1] - 4.0:
                if all(abs(x - jx) > ROAD_HALF_WIDTH_M + 4.0 for jx in NORTH_SOUTH_ROADS_X):
                    yield x + rng.uniform(-jitter, jitter), road_y + side * offset
                x += spacing
    for road_x in NORTH_SOUTH_ROADS_X:
        for side in (-1, 1):
            y = GRID_Y[0] + 4.0
            while y < GRID_Y[1] - 4.0:
                if all(abs(y - jy) > ROAD_HALF_WIDTH_M + 4.0 for jy in EAST_WEST_ROADS_Y):
                    yield road_x + side * offset, y + rng.uniform(-jitter, jitter)
                y += spacing
    for side in (-1, 1):
        x = STRAIGHT_ROAD_X[0] + 6.0
        while x < STRAIGHT_ROAD_X[1] - 4.0:
            if abs(x - LINK_ROAD_X) > ROAD_HALF_WIDTH_M + 4.0:
                yield x + rng.uniform(-jitter, jitter), STRAIGHT_ROAD_Y + side * offset
            x += spacing
        y = STRAIGHT_ROAD_Y + ROAD_HALF_WIDTH_M + 8.0
        while y < GRID_Y[0] - 8.0:
            yield LINK_ROAD_X + side * offset, y + rng.uniform(-jitter, jitter)
            y += spacing


def _inside_grid_or_edge(x, y):
    return GRID_X[0] - 6 <= x <= GRID_X[1] + 6 and GRID_Y[0] - 6 <= y <= GRID_Y[1] + 6


def _add_tree(link, rng, name, x, y, scale=1.0, shadows=True):
    trunk = 2.4 * scale
    crown = rng.uniform(1.0, 1.35) * scale
    color = rng.choice(CROWN_COLORS)
    _visual(link, name + '_trunk',
            ('cylinder', {'radius': f'{0.14 * scale:g}', 'length': f'{trunk:g}'}),
            (x, y, trunk / 2, 0, 0, 0), color=TRUNK_COLOR, shadows=shadows)
    _visual(link, name + '_crown', ('sphere', {'radius': f'{crown:.2f}'}),
            (x, y, trunk + crown * 0.7, 0, 0, 0), color=color, shadows=shadows)
    _visual(link, name + '_crown_top', ('sphere', {'radius': f'{crown * 0.7:.2f}'}),
            (x + crown * 0.2, y - crown * 0.15, trunk + crown * 1.45, 0, 0, 0),
            color=color, shadows=shadows)


def add_city_dressing(world: ET.Element, texture_dir: Path, material_file: Path,
                      extra_corridors=()):
    """
    Append the ``town_dressing`` model to ``world``; write its assets.

    ``extra_corridors`` are further (x0, x1, y0, y1) road areas, such as the
    curve's segment boxes, that must stay clear like the built-in corridors.
    """
    global ROAD_CORRIDORS, BLOCKED
    ROAD_CORRIDORS = BASE_ROAD_CORRIDORS + tuple(extra_corridors)
    BLOCKED = EXCLUSIONS + ROAD_CORRIDORS
    rng = random.Random(SEED)
    facades = Facades(texture_dir)
    facades.write_textures()
    model = ET.SubElement(world, 'model', name='town_dressing')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='visuals')

    placed: list[tuple[float, float, float, float]] = []
    buildings = []
    for block in _blocks():
        buildings += _frontage_buildings(rng, block, placed)
    # One row of buildings also faces each boundary road from outside the grid.
    outer = SIDEWALK_OUTER_M
    for band, street in (
            ((-70.0, NORTH_SOUTH_ROADS_X[0] - outer, -62.0, 62.0), 'east'),
            ((NORTH_SOUTH_ROADS_X[-1] + outer, 70.0, -62.0, 62.0), 'west'),
            ((-42.0, 42.0, EAST_WEST_ROADS_Y[-1] + outer, 90.0), 'south'),
            ((-42.0, 42.0, -90.0, EAST_WEST_ROADS_Y[0] - outer), 'north')):
        buildings += _frontage_buildings(rng, band, placed, (street,), corner=2.0)
    # Buildings face the straight road from both sides, leaving its far west
    # start open so it reads as an approach from outside town.
    sy = STRAIGHT_ROAD_Y
    for band, street in (
            ((-200.0, STRAIGHT_ROAD_X[1], sy - 40.0, sy - outer), 'north'),
            ((-200.0, STRAIGHT_ROAD_X[1], sy + outer, GRID_Y[0] - 1.8), 'south')):
        buildings += _frontage_buildings(rng, band, placed, (street,), corner=2.0)
    near_count = len(buildings)
    buildings += _skyline_buildings(rng, placed)
    for index, building in enumerate(buildings):
        _add_building(link, facades, building, index, index < near_count)

    # Street trees stand in the grass strip just beyond the sidewalk.
    props: list[tuple[float, float, float, float]] = []
    tree_index = 0
    for x, y in _street_positions(9.0, SIDEWALK_OUTER_M + 1.1, rng):
        spot = (x - 1.3, x + 1.3, y - 1.3, y + 1.3)
        trunk = (x - 0.3, x + 0.3, y - 0.3, y + 0.3)
        if _overlaps(spot, list(EXCLUSIONS) + placed, 0.3) or _overlaps(trunk, ROAD_CORRIDORS):
            continue
        _add_tree(link, rng, f'street_tree_{tree_index:03d}', x, y)
        props.append(spot)
        tree_index += 1

    # A low hedge runs along the street-facing side of each block building.
    for index, building in enumerate(buildings[:near_count]):
        x0, x1, y0, y1 = building.footprint
        hx, hy, sx, sy = {
            'south': (building.x, y0 - 1.0, building.width, 0.7),
            'north': (building.x, y1 + 1.0, building.width, 0.7),
            'west': (x0 - 1.0, building.y, 0.7, building.depth),
            'east': (x1 + 1.0, building.y, 0.7, building.depth),
        }[building.front]
        hedge = (hx - sx / 2, hx + sx / 2, hy - sy / 2, hy + sy / 2)
        if _overlaps(hedge, BLOCKED):
            continue
        _box(link, f'hedge_{index:02d}', hx, hy, 0.45, sx, sy, 0.9,
             color=HEDGE_COLOR, shadows=False)

    # Street lamps on the grass edge, spaced wider than trees.
    lamp_index = 0
    for x, y in _street_positions(24.0, SIDEWALK_OUTER_M + 0.4, rng, jitter=0.0):
        spot = (x - 0.5, x + 0.5, y - 0.5, y + 0.5)
        post = (x - 0.1, x + 0.1, y - 0.1, y + 0.1)
        if (_overlaps(spot, list(EXCLUSIONS) + placed + props, 0.5)
                or _overlaps(post, ROAD_CORRIDORS)):
            continue
        # Find which road the lamp faces so the arm points over it.
        toward_x, toward_y = 0.0, 0.0
        for road_y in EAST_WEST_ROADS_Y + (STRAIGHT_ROAD_Y,):
            if abs(abs(y - road_y) - (SIDEWALK_OUTER_M + 0.4)) < 0.01:
                toward_y = math.copysign(1.0, road_y - y)
        if toward_y == 0.0:
            for road_x in NORTH_SOUTH_ROADS_X + (LINK_ROAD_X,):
                if abs(abs(x - road_x) - (SIDEWALK_OUTER_M + 0.4)) < 0.01:
                    toward_x = math.copysign(1.0, road_x - x)
        name = f'street_lamp_{lamp_index:02d}'
        _visual(link, name + '_post', ('cylinder', {'radius': '0.07', 'length': '5.0'}),
                (x, y, 2.5, 0, 0, 0), color=LAMP_COLOR)
        _box(link, name + '_arm', x + toward_x * 0.7, y + toward_y * 0.7, 4.95,
             0.08 + abs(toward_x) * 1.32, 0.08 + abs(toward_y) * 1.32, 0.08,
             color=LAMP_COLOR)
        _box(link, name + '_head', x + toward_x * 1.35, y + toward_y * 1.35, 4.88,
             0.45, 0.45, 0.12, color=LAMP_HEAD_COLOR)
        lamp_index += 1

    # Tree clumps between the grid and the skyline soften the far grass.
    clump_index = 0
    for _ in range(600):
        if clump_index >= 70:
            break
        x, y = rng.uniform(-110, 110), rng.uniform(-130, 130)
        if _inside_grid_or_edge(x, y):
            continue
        spot = (x - 2, x + 2, y - 2, y + 2)
        if _overlaps(spot, list(ROAD_CORRIDORS) + placed, 1.0):
            continue
        _add_tree(link, rng, f'far_tree_{clump_index:02d}', x, y,
                  scale=rng.uniform(1.2, 1.8), shadows=False)
        clump_index += 1

    material_file.write_text(facades.script())
    return {'buildings': len(buildings), 'near_buildings': near_count,
            'street_trees': tree_index, 'street_lamps': lamp_index,
            'far_trees': clump_index}
