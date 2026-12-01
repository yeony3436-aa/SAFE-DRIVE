"""
Build a compact, connected road grid around the validated signal scene.

Run from any directory. The source intersection world is left untouched.
"""

import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from city_dressing import add_city_dressing


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'worlds/signal_intersection.world'
OUTPUT = ROOT / 'worlds/connected_road.world'
MARKINGS = ROOT / 'config/connected_road_markings.json'
MATERIAL_DIR = ROOT / 'models/safe_drive_road/materials/scripts'
BASE_MATERIALS = MATERIAL_DIR / 'safe_drive_road.material'
GENERATED_MATERIALS = MATERIAL_DIR / 'safe_drive_connected_tiles.material'
CITY_MATERIALS = MATERIAL_DIR / 'safe_drive_city.material'
TEXTURE_DIR = ROOT / 'models/safe_drive_road/materials/textures'
ASPHALT = ('file://safe_drive_road/materials/scripts',
           'file://safe_drive_road/materials/textures', 'SafeDrive/Asphalt')
GRASS = ('file://safe_drive_road/materials/scripts',
         'file://safe_drive_road/materials/textures', 'SafeDrive/Grass')
CONCRETE = ('file://safe_drive_road/materials/scripts',
            'file://safe_drive_road/materials/textures', 'SafeDrive/Concrete')
YELLOW = '0.95 0.85 0.10 1'
WHITE = '0.95 0.95 0.95 1'
# Box faces map one texture copy per face, so long boxes stretch a shared
# material. Each textured box gets a generated material that repeats the
# texture at this real-world tile size in metres.
TILE_SIZE_M = {'SafeDrive/Asphalt': 4.0, 'SafeDrive/Concrete': 1.8,
               'SafeDrive/Grass': 3.0}
# With source-world fog starting at 150 m, 100 m tiles keep every tile corner
# under the fog start for a camera standing on that tile.
GRASS_HALF_EXTENT_M = 500.0
GRASS_TILE_M = 100.0
# Thin ground visuals receive shadows but do not cast them; this keeps the
# camera sensor's shadow pass cheap on integrated graphics.
FLAT_VISUAL_MAX_HEIGHT_M = 0.12
ROAD_HALF_WIDTH_M = 4.0
SIDEWALK_WIDTH_M = 1.8


def box(parent, kind, name, x, y, length, width, z=-0.05, height=0.1,
        color=None, texture=None, yaw=0.0):
    element = ET.SubElement(parent, kind, name=name)
    ET.SubElement(element, 'pose').text = f'{x:g} {y:g} {z:g} 0 0 {yaw:.6g}'
    ET.SubElement(ET.SubElement(ET.SubElement(element, 'geometry'), 'box'),
                  'size').text = f'{length:g} {width:g} {height:g}'
    if kind == 'visual':
        material = ET.SubElement(element, 'material')
        if texture:
            script = ET.SubElement(material, 'script')
            for uri in texture[:2]:
                ET.SubElement(script, 'uri').text = uri
            ET.SubElement(script, 'name').text = texture[2]
        else:
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color


def road(link, name, x, y, length, width):
    box(link, 'collision', name + '_collision', x, y, length, width)
    box(link, 'visual', name + '_asphalt', x, y, length, width,
        z=-0.045, height=0.01, texture=ASPHALT)


def paint(link, name, x, y, length, width, color=WHITE):
    box(link, 'visual', name, x, y, length, width,
        z=-0.028, height=0.012, color=color)


# Outer edge lines of boundary roads run continuously to these limits so they
# meet at the grid corners. No road joins on those sides.
OUTER_EDGE_LIMIT_X = 39.8
OUTER_EDGE_LIMIT_Y = 59.8
# A separate straight test road south of the grid, joined to the central
# north-south road by a link. It keeps the long approach of the original
# signal world for high-speed runs without lengthening roads inside the grid.
STRAIGHT_ROAD_Y = -100.0
STRAIGHT_ROAD_X = (-240.0, 150.0)
CENTRAL_ROAD_X = 2.0
# A left-hand curve continues the grid's east road (x=36 m) south from its end
# at y=-60 m and joins the straight road at x=76 m, giving a curve section for
# the integrated course. Centre and radius make it tangent at both ends.
CURVE_CENTER = (76.0, -60.0)
CURVE_RADIUS_M = 40.0
CURVE_SEGMENTS = 24
# The curve merges into the straight road between these x values; the
# straight road's centreline and north edge line leave a gap there.
CURVE_MERGE_X = (50.0, 77.0)


def curve_point(radius, angle):
    return (CURVE_CENTER[0] + radius * math.cos(angle),
            CURVE_CENTER[1] + radius * math.sin(angle))


def curve_segments():
    """Yield (start angle, end angle) for the curve, south then east."""
    step = (math.pi / 2) / CURVE_SEGMENTS
    for index in range(CURVE_SEGMENTS):
        yield math.pi + index * step, math.pi + (index + 1) * step


def curve_bounding_boxes(margin=0.0):
    """Axis-aligned boxes around each curve segment, for cutting and clearance."""
    boxes = []
    for a0, a1 in curve_segments():
        points = [curve_point(r, a) for r in (CURVE_RADIUS_M - 4.0, CURVE_RADIUS_M + 4.0)
                  for a in (a0, a1)]
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        boxes.append((min(xs) - margin, max(xs) + margin,
                      min(ys) - margin, max(ys) + margin))
    return boxes


def curved_road(link):
    """Build the curve from rotated boxes, with paint outside the merge."""
    for index, (a0, a1) in enumerate(curve_segments()):
        mid = (a0 + a1) / 2
        yaw = mid + math.pi / 2
        x, y = curve_point(CURVE_RADIUS_M, mid)
        length = 2 * CURVE_RADIUS_M * math.sin((a1 - a0) / 2) * 1.08
        box(link, 'collision', f'curve_{index:02d}_collision', x, y, length, 8, yaw=yaw)
        # The visual uses the outer-edge chord so neighbouring boxes meet at
        # the outer edge too; the centre-radius length left small notches
        # there. Collision geometry is unchanged.
        visual_length = 2 * (CURVE_RADIUS_M + 4.0) * math.sin((a1 - a0) / 2) * 1.02
        # 1 mm below the straight road so the merge does not flicker.
        box(link, 'visual', f'curve_{index:02d}_asphalt', x, y, visual_length, 8,
            z=-0.047, height=0.01, texture=ASPHALT, yaw=yaw)
        for offset, color, width, tag in ((0.0, YELLOW, 0.12, 'center'),
                                          (-3.75, WHITE, 0.1, 'inner_edge'),
                                          (3.75, WHITE, 0.1, 'outer_edge')):
            radius = CURVE_RADIUS_M + offset
            start, end = curve_point(radius, a0), curve_point(radius, a1)
            # Stop the paint where the curve overlaps the straight road.
            if min(start[1], end[1]) < STRAIGHT_ROAD_Y + ROAD_HALF_WIDTH_M - 0.1:
                continue
            px, py = curve_point(radius, mid)
            paint(link, f'curve_{index:02d}_{tag}', px, py,
                  2 * radius * math.sin((a1 - a0) / 2) * 1.02, width, color)
            link.findall('visual')[-1].find('pose').text = (
                f'{px:g} {py:g} -0.028 0 0 {yaw:.6g}')


# North-south signal faces at the central intersection. Each is the existing
# east-west face rotated +90 degrees about the junction centre, so placement
# and size match. Lit lamps are flat discs inside visors: the eastbound
# camera's lamp windows sit in front of these faces, and a visor keeps a lit
# north-south lamp out of that view (a sphere would be visible from the side).
JUNCTION_CENTER = (2.0, 0.0)
CROSS_SIGNALS = (
    # (new prefix, source east-west fixture)
    ('northbound', 'vehicle_signal_fixture'),
    ('southbound', 'westbound_vehicle_signal_fixture'),
)
LAMP_COLORS = {
    'red': '1 0.035 0.025 1',
    'yellow': '1 0.60 0.02 1',
    'green': '0.03 0.95 0.08 1',
}
HOUSING_COLOR = '0.035 0.045 0.05 1'


def _rotate_plus_90(x, y):
    dx, dy = x - JUNCTION_CENTER[0], y - JUNCTION_CENTER[1]
    return JUNCTION_CENTER[0] - dy, JUNCTION_CENTER[1] + dx


def _segment(p, q, width):
    """Four corners of a bar of ``width`` from point p to point q."""
    du, dv = q[0] - p[0], q[1] - p[1]
    scale = width / 2 / math.hypot(du, dv)
    nu, nv = -dv * scale, du * scale
    return [(p[0] + nu, p[1] + nv), (q[0] + nu, q[1] + nv),
            (q[0] - nu, q[1] - nv), (p[0] - nu, p[1] - nv)]


# Pedestrian-crossing pictogram in sign-face coordinates (u right, v up, m):
# a white triangle with a walking figure over zebra stripes, as on the blue
# Korean crossing sign. Each entry is (name, polygon, colour, height).
SIGN_BLACK = '0.05 0.05 0.06 1'
CROSSING_PICTOGRAM = [
    ('triangle', [(-0.27, -0.23), (0.27, -0.23), (0.0, 0.25)], WHITE, 0.003),
    *[(f'stripe_{i}', [(u - 0.03, -0.20), (u + 0.03, -0.20), (u + 0.03, -0.16),
                       (u - 0.03, -0.16)], SIGN_BLACK, 0.005)
      for i, u in enumerate((-0.15, -0.05, 0.05, 0.15))],
    ('head', [(0.015 + 0.028 * math.cos(a), 0.105 + 0.028 * math.sin(a))
              for a in (k * math.pi / 6 for k in range(12))], SIGN_BLACK, 0.005),
    ('body', _segment((0.005, 0.065), (-0.02, -0.035), 0.04), SIGN_BLACK, 0.005),
    ('front_leg', _segment((-0.02, -0.035), (0.04, -0.13), 0.03), SIGN_BLACK, 0.005),
    ('back_leg', _segment((-0.02, -0.035), (-0.075, -0.13), 0.03), SIGN_BLACK, 0.005),
    ('front_arm', _segment((0.0, 0.05), (0.06, 0.0), 0.025), SIGN_BLACK, 0.005),
    ('back_arm', _segment((0.0, 0.05), (-0.055, 0.005), 0.025), SIGN_BLACK, 0.005),
]


def add_crossing_sign_faces(world, roadside):
    """
    Turn each blank crossing plate to face the road and add the pictogram.

    The plates sit at x=-8.3 m beside the central crosswalk. They now face
    along the road (+x and -x) instead of across it, with the pictogram on
    both faces. Visual only; no collision is added.
    """
    model = ET.SubElement(world, 'model', name='crossing_sign_faces')
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='faces')
    for post in roadside.findall('visual'):
        if post.get('name', '').endswith('_crossing_sign_post'):
            # The 0.045 m post is thicker than the turned plate (0.08 m), so a
            # post through the plate showed on both faces. Stop it just above
            # the plate's lower edge (z=1.925 m).
            pose = post.find('./pose').text.split()
            pose[2] = '0.975'
            post.find('./pose').text = ' '.join(pose)
            post.find('./geometry/cylinder/length').text = '1.95'
    for plate in roadside.findall('visual'):
        name = plate.get('name', '')
        if not name.endswith('_crossing_sign'):
            continue
        pose = [float(value) for value in plate.find('./pose').text.split()]
        x, y, z = pose[:3]
        pose[5] = math.pi / 2
        plate.find('./pose').text = ' '.join(f'{value:g}' for value in pose)
        half_thickness = 0.04
        # Polylines are drawn in local XY and extruded along local +Z. With
        # rpy (pi/2, 0, normal * pi/2), local X is the viewer's right, Y is
        # up and Z points out of the face, so each shape stands on the plate.
        for side, normal in (('west', -1.0), ('east', 1.0)):
            yaw = normal * math.pi / 2
            for part, points, colour, height in CROSSING_PICTOGRAM:
                visual = ET.SubElement(link, 'visual', name=f'{name}_{side}_{part}')
                face_x = x + normal * half_thickness
                ET.SubElement(visual, 'pose').text = (
                    f'{face_x:.4f} {y:g} {z:g} {math.pi / 2:.6f} 0 {yaw:.6f}')
                polyline = ET.SubElement(ET.SubElement(visual, 'geometry'), 'polyline')
                for u, v in points:
                    ET.SubElement(polyline, 'point').text = f'{u:.4f} {v:.4f}'
                ET.SubElement(polyline, 'height').text = f'{height:g}'
                material = ET.SubElement(visual, 'material')
                ET.SubElement(material, 'ambient').text = colour
                ET.SubElement(material, 'diffuse').text = colour


def add_cross_street_signals(world):
    """Add north-south signal fixtures and their switchable lamp models."""
    lamp_positions = []
    for prefix, source_name in CROSS_SIGNALS:
        source = world.find(f"./model[@name='{source_name}']")
        fixture = ET.SubElement(world, 'model', name=f'{prefix}_vehicle_signal_fixture')
        ET.SubElement(fixture, 'static').text = 'true'
        link = ET.SubElement(fixture, 'link', name='post')
        housing_xy = None
        for visual in source.iter('visual'):
            copy = ET.fromstring(ET.tostring(visual))
            pose = [float(v) for v in copy.find('pose').text.split()]
            pose[0], pose[1] = _rotate_plus_90(pose[0], pose[1])
            size = copy.find('geometry/box/size')
            if size is not None:
                sx, sy, sz = size.text.split()
                size.text = f'{sy} {sx} {sz}'
            copy.find('pose').text = ' '.join(f'{v:g}' for v in pose)
            link.append(copy)
            if copy.get('name') == 'housing':
                housing_xy = (pose[0], pose[1])
        # The source faces point along -x (eastbound) or +x (westbound);
        # rotated, they point along -y (northbound) or +y (southbound).
        facing = -1.0 if prefix == 'northbound' else 1.0
        for lens in [v for v in link.findall('visual') if v.get('name').endswith('_lens')]:
            color = lens.get('name').split('_')[0]
            lx, ly, lz = (float(v) for v in lens.find('pose').text.split()[:3])
            # Hood: two side plates and a top plate from the housing face.
            hood_y = housing_xy[1] + facing * 0.30
            for side in (-1, 1):
                box(link, 'visual', f'{color}_visor_side_{"w" if side < 0 else "e"}',
                    lx + side * 0.24, hood_y, 0.02, 0.30, z=lz, height=0.40,
                    color=HOUSING_COLOR)
            box(link, 'visual', f'{color}_visor_top', lx, hood_y, 0.50, 0.30,
                z=lz + 0.20, height=0.02, color=HOUSING_COLOR)
            lit_y = ly + facing * 0.20
            lamp_positions.append((f'{prefix}_vehicle_{color}_lamp', lx, lit_y, lz))
        for visual in link.findall('visual'):
            if visual.find('cast_shadows') is None and visual.get('name') != 'pole':
                ET.SubElement(visual, 'cast_shadows').text = 'false'
    for name, x, y, z in lamp_positions:
        color = name.split('_')[-2]
        lamp = ET.SubElement(world, 'model', name=name)
        ET.SubElement(lamp, 'static').text = 'false'
        # Startup is all-red, so only the red lamps begin above ground.
        ET.SubElement(lamp, 'pose').text = (
            f'{x:g} {y:g} {z if color == "red" else -2.0:g} 0 0 0')
        bulb = ET.SubElement(lamp, 'link', name='bulb')
        ET.SubElement(bulb, 'gravity').text = 'false'
        visual = ET.SubElement(bulb, 'visual', name='lit')
        # The rotation lives in the visual: the signal node sets the model
        # orientation to identity when it moves a lamp.
        ET.SubElement(visual, 'pose').text = '0 0 0 1.5708 0 0'
        cylinder = ET.SubElement(ET.SubElement(visual, 'geometry'), 'cylinder')
        ET.SubElement(cylinder, 'radius').text = '0.15'
        ET.SubElement(cylinder, 'length').text = '0.02'
        material = ET.SubElement(visual, 'material')
        for tag in ('ambient', 'diffuse', 'emissive'):
            ET.SubElement(material, tag).text = LAMP_COLORS[color]
        ET.SubElement(visual, 'cast_shadows').text = 'false'
    return lamp_positions


def curve_inner_edge_end_x():
    """Return the x where curved_road() stops painting the inner edge near the merge."""
    radius, end_x = CURVE_RADIUS_M - 3.75, None
    for a0, a1 in curve_segments():
        start, end = curve_point(radius, a0), curve_point(radius, a1)
        if min(start[1], end[1]) >= STRAIGHT_ROAD_Y + ROAD_HALF_WIDTH_M - 0.1:
            end_x = end[0]
    return end_x


def horizontal_markings(link, name, y, gaps, outer_side=None,
                        extent=(-40.0, 40.0), outer_gaps=()):
    # Gaps around junctions leave the centerline out of turning space.
    # The returned intervals describe the centerline and the edge lines that
    # share its gaps; a continuous outer edge is extra paint outside them.
    points = [extent[0]] + [value for gap in gaps for value in gap] + [extent[1]]
    intervals = list(zip(points[::2], points[1::2]))
    for index, (start, end) in enumerate(intervals):
        if end <= start:
            continue
        paint(link, f'{name}_center_{index}', (start + end) / 2, y,
              end - start, 0.12, YELLOW)
        for side in (-3.75, 3.75):
            if side != outer_side:
                paint(link, f'{name}_edge_{index}_{side:g}',
                      (start + end) / 2, y + side, end - start, 0.1)
    if outer_side is not None:
        limits = ((-OUTER_EDGE_LIMIT_X, OUTER_EDGE_LIMIT_X)
                  if extent == (-40.0, 40.0) else extent)
        _outer_edge_runs(link, f'{name}_outer_edge', limits, outer_gaps,
                         lambda start, end: ((start + end) / 2, y + outer_side,
                                             end - start, 0.1))
    return [(start, end) for start, end in intervals if end > start]


def _outer_edge_runs(link, name, limits, gaps, placement):
    """Paint a continuous outer edge line, broken only where a road joins."""
    points = [limits[0]] + [value for gap in gaps for value in gap] + [limits[1]]
    runs = [(a, b) for a, b in zip(points[::2], points[1::2]) if b > a]
    for index, (start, end) in enumerate(runs):
        suffix = '' if len(runs) == 1 else f'_{index}'
        x, y, sx, sy = placement(start, end)
        paint(link, name + suffix, x, y, sx, sy)


def vertical_markings(link, name, x, gaps, outer_side=None, extent=(-60.0, 60.0)):
    points = [extent[0]] + [value for gap in gaps for value in gap] + [extent[1]]
    intervals = list(zip(points[::2], points[1::2]))
    for index, (start, end) in enumerate(intervals):
        if end <= start:
            continue
        paint(link, f'{name}_center_{index}', x, (start + end) / 2,
              0.12, end - start, YELLOW)
        for side in (-3.75, 3.75):
            if side != outer_side:
                paint(link, f'{name}_edge_{index}_{side:g}',
                      x + side, (start + end) / 2, 0.1, end - start)
    if outer_side is not None:
        paint(link, f'{name}_outer_edge', x + outer_side, 0,
              0.1, 2 * OUTER_EDGE_LIMIT_Y)
    return [(start, end) for start, end in intervals if end > start]


def sidewalk_rectangles(roads, cuts=()):
    """
    Return non-overlapping pavement rectangles that border every road.

    Each road gets a sidewalk band on both long sides. Bands are cut where
    any road surface lies, so pavements turn around junction corners and
    continue past T-junction outer sides without crossing a driving surface.
    Rectangles are (x_min, x_max, y_min, y_max) in metres.
    """
    bands = []
    for x0, x1, y0, y1 in roads:
        # Extending each band past the road end closes the outer grid corners.
        w = SIDEWALK_WIDTH_M
        if x1 - x0 >= y1 - y0:
            bands += [(x0 - w, x1 + w, y1, y1 + w),
                      (x0 - w, x1 + w, y0 - w, y0)]
        else:
            bands += [(x1, x1 + w, y0 - w, y1 + w),
                      (x0 - w, x0, y0 - w, y1 + w)]
    blocked = list(roads) + list(cuts)
    xs = sorted({value for rect in bands + blocked for value in rect[:2]})
    ys = sorted({value for rect in bands + blocked for value in rect[2:]})

    def inside(rects, x, y):
        return any(x0 < x < x1 and y0 < y < y1 for x0, x1, y0, y1 in rects)

    # Mark compressed grid cells, merge each row into runs, then stack
    # identical runs from adjacent rows to keep the visual count small.
    runs = {}
    for row in range(len(ys) - 1):
        cy = (ys[row] + ys[row + 1]) / 2
        start = None
        for column in range(len(xs)):
            filled = column < len(xs) - 1 and inside(
                bands, (xs[column] + xs[column + 1]) / 2, cy) and not inside(
                blocked, (xs[column] + xs[column + 1]) / 2, cy)
            if filled and start is None:
                start = xs[column]
            elif not filled and start is not None:
                runs.setdefault((start, xs[column]), []).append(row)
                start = None
    rectangles = []
    for (x0, x1), rows in sorted(runs.items()):
        first = previous = rows[0]
        for row in rows[1:] + [None]:
            if row is not None and row == previous + 1:
                previous = row
                continue
            # Coincident cut edges can leave zero-area strips; skip them.
            if ys[previous + 1] - ys[first] > 1e-6 and x1 - x0 > 1e-6:
                rectangles.append((x0, x1, ys[first], ys[previous + 1]))
            if row is not None:
                first = previous = row
    return sorted(rectangles, key=lambda rect: (rect[2], rect[0]))


def read_base_materials():
    """Read texture, ambient and diffuse values from the shared material file."""
    text = BASE_MATERIALS.read_text()
    materials = {}
    for name, body in re.findall(r'material\s+(\S+)\s*\{(.*?)\n\}', text, re.S):
        materials[name] = {
            key: re.search(rf'{key}\s+([^\n]+)', body).group(1).strip()
            for key in ('ambient', 'diffuse', 'texture')
        }
    return materials


def retile_textures(world):
    """Give each textured box a material whose repeat matches its size."""
    base = read_base_materials()
    generated = {}
    for visual in world.iter('visual'):
        name_element = visual.find('material/script/name')
        size_element = visual.find('geometry/box/size')
        if name_element is None or size_element is None:
            continue
        material = name_element.text
        if material not in TILE_SIZE_M:
            continue
        length, width = (float(value) for value in size_element.text.split()[:2])
        tile = TILE_SIZE_M[material]
        repeat_x = max(1.0, round(length / tile, 2))
        repeat_y = max(1.0, round(width / tile, 2))
        tiled = (f'{material}_{repeat_x:g}x{repeat_y:g}'
                 .replace('.', 'p').replace('SafeDrive/', 'SafeDrive/Tile/'))
        generated[tiled] = (base[material], repeat_x, repeat_y)
        name_element.text = tiled
    blocks = ['// Generated by scripts/generate_connected_road.py. Do not edit.\n'
              '// Values copy safe_drive_road.material; only texture repeat differs.']
    for name, (values, repeat_x, repeat_y) in sorted(generated.items()):
        blocks.append(
            f'material {name}\n{{\n  technique\n  {{\n    pass\n    {{\n'
            f'      ambient {values["ambient"]}\n'
            f'      diffuse {values["diffuse"]}\n'
            f'      texture_unit\n      {{\n'
            f'        texture {values["texture"]}\n'
            f'        scale {1 / repeat_x:.6f} {1 / repeat_y:.6f}\n'
            # Mirrored repeats hide seams in textures that do not tile.
            f'        tex_address_mode mirror\n'
            f'        filtering trilinear\n'
            f'      }}\n    }}\n  }}\n}}')
    GENERATED_MATERIALS.write_text('\n\n'.join(blocks) + '\n')


def main():
    marked_roads = []
    tree = ET.parse(SOURCE)
    world = tree.getroot().find('world')
    world.set('name', 'safe_drive_connected_road')
    # Chase view: the GUI camera stays behind the ego above the road and turns
    # with it. A fixed world-axis offset would pass through roadside trees and
    # through the town buildings when the ego drives north or south.
    track = world.find('./gui/camera/track_visual')
    track.find('xyz').text = '-10 0 2.8'
    ET.SubElement(track, 'inherit_yaw').text = 'true'
    road_link = world.find("./model[@name='road']/link")
    for element in list(road_link):
        name = element.get('name', '')
        if name == 'collision':
            element.find('./pose').text = '0 0 -0.05 0 0 0'
            element.find('./geometry/box/size').text = '80 8 0.1'
        elif name == 'asphalt':
            element.find('./pose').text = '0 0 -0.045 0 0 0'
            element.find('./geometry/box/size').text = '80 8 0.01'
        elif name.startswith(('center_line_', 'left_edge_line_',
                              'right_edge_line_')):
            road_link.remove(element)
    # Centre and edge lines stop at both painted crosswalks (central bars span
    # x=-6.8..-3.2, outer bars x=25.2..28.8) instead of running through them.
    intervals = horizontal_markings(
        road_link, 'main', 0,
        [(-40, -32), (-7, -3), (-2, 6), (25, 29), (32, 40)])
    marked_roads.append({'name': 'main', 'axis': 'x', 'center': 0,
                         'intervals': intervals})
    # An unsignalized pedestrian crossing before the east-side right turn.
    # The yield line uses the same 2.3 m approach gap as the central crossing.
    for index, y in enumerate((-3.45, -2.45, -1.45, -0.45,
                               0.55, 1.55, 2.55, 3.55), start=1):
        paint(road_link, f'outer_crosswalk_bar_{index}', 27, y, 3.6, 0.50)
    paint(road_link, 'outer_eastbound_yield_line',
          22.75, -1.75, 0.30, 3.30)

    cross_link = world.find("./model[@name='cross_road']/link")
    for element in list(cross_link):
        if element.get('name', '').endswith(('center_line', 'edge_line')) or \
                '_edge_line' in element.get('name', ''):
            cross_link.remove(element)
    road(cross_link, 'north_extension', 2, 41, 8, 38)
    road(cross_link, 'south_extension', 2, -51, 8, 18)
    # Link from the grid's south boundary road down to the straight road.
    link_south = STRAIGHT_ROAD_Y + ROAD_HALF_WIDTH_M
    road(cross_link, 'straight_link', CENTRAL_ROAD_X, (-60 + link_south) / 2,
         8, -60 - link_south)
    intervals = vertical_markings(cross_link, 'central', 2,
                                  [(-60, -52), (-4, 4), (52, 60)],
                                  extent=(link_south, 60.0))
    marked_roads.append({'name': 'central', 'axis': 'y', 'center': 2,
                         'intervals': intervals})
    # Stop lines for the north-south approaches, 2.4 m before the junction
    # like the westbound line (x=8.4 for a junction edge at x=6).
    paint(cross_link, 'northbound_stop_line', CENTRAL_ROAD_X + 1.75, -6.4, 3.30, 0.30)
    paint(cross_link, 'southbound_stop_line', CENTRAL_ROAD_X - 1.75, 6.4, 3.30, 0.30)
    cross_lamps = add_cross_street_signals(world)
    print('north-south lamps:', [(n, round(x, 2), round(y, 2), z) for n, x, y, z in cross_lamps])

    # Long sidewalks in the old scene would cross the two new side streets.
    # The south-arm grass and pavement overlap the generated grid pavement.
    # Keep the crossing entries, central signal fixtures, furniture and houses.
    roadside = world.find("./model[@name='roadside']/link")
    for element in list(roadside):
        name = element.get('name', '')
        if (name.endswith(('_west', '_east')) and
                name.startswith(('north_grass', 'south_grass',
                                 'north_sidewalk', 'south_sidewalk',
                                 'north_curb', 'south_curb', 'south_arm_'))):
            roadside.remove(element)
        elif name.startswith('north_crossing_sign'):
            # The source world placed this sign 0.3 m inside the north road
            # arm (x=-2 kerb), and that corner now holds the southbound
            # signal pole. Mirror the south sign instead: 1.5 m west of the
            # crosswalk on the north pavement.
            pose = element.find('./pose').text.split()
            pose[0] = '-8.3'
            element.find('./pose').text = ' '.join(pose)
        elif name.endswith('_crossing_entry'):
            # Tactile entry strips sit on top of the generated pavement.
            pose = element.find('./pose').text.split()
            pose[2] = '0.038'
            element.find('./pose').text = ' '.join(pose)
    add_crossing_sign_faces(world, roadside)
    # Junction asphalt overlaps at equal height flickers. North-south road
    # visuals sit 1 mm lower; collisions are unchanged.
    for element in cross_link.findall('visual'):
        if element.get('name', '').endswith('asphalt'):
            pose = element.find('./pose').text.split()
            pose[2] = '-0.046'
            element.find('./pose').text = ' '.join(pose)

    ring = ET.SubElement(world, 'model', name='connected_road_grid')
    ET.SubElement(ring, 'static').text = 'true'
    link = ET.SubElement(ring, 'link', name='road_surfaces')
    # A wide field keeps the grass edge far beyond the road grid; scene fog
    # in the source world blends that distant edge into the sky color.
    # Gazebo Classic applies fog per vertex, so the field is split into tiles
    # whose corners stay near the camera instead of one huge fogged face.
    tile = GRASS_TILE_M
    count = int(2 * GRASS_HALF_EXTENT_M / tile)
    for i in range(count):
        for j in range(count):
            box(link, 'visual', f'grass_{i:02d}_{j:02d}',
                -GRASS_HALF_EXTENT_M + (i + 0.5) * tile,
                -GRASS_HALF_EXTENT_M + (j + 0.5) * tile, tile, tile,
                z=-0.105, height=0.1, texture=GRASS)
    # The south road's outer edge breaks where the link (x=-2..6) and the
    # curve (outer edge x=32.25 to the east road's outer edge) leave it.
    curve_mouth_x = CURVE_CENTER[0] - (CURVE_RADIUS_M + 3.75)
    for y, name, outer, joins in [(-56, 'south', -3.75, [(-2, 6), (curve_mouth_x, 40)]),
                                  (56, 'north', 3.75, [])]:
        road(link, name, 0, y, 80, 8)
        intervals = horizontal_markings(link, name, y,
                                        [(-40, -32), (-2, 6), (32, 40)],
                                        outer_side=outer, outer_gaps=joins)
        marked_roads.append({'name': name, 'axis': 'x', 'center': y,
                             'intervals': intervals})
    for x, name, outer in [(-36, 'west', -3.75), (36, 'east', 3.75)]:
        road(link, name, x, 0, 8, 120)
        link.find(f"./visual[@name='{name}_asphalt']/pose").text = \
            f'{x:g} 0 -0.046 0 0 0'
        intervals = vertical_markings(link, name, x,
                                      [(-60, -52), (-4, 4), (52, 60)],
                                      outer_side=outer)
        marked_roads.append({'name': name, 'axis': 'y', 'center': x,
                             'intervals': intervals})

    x0, x1 = STRAIGHT_ROAD_X
    road(link, 'straight', (x0 + x1) / 2, STRAIGHT_ROAD_Y, x1 - x0, 8)
    intervals = horizontal_markings(
        link, 'straight', STRAIGHT_ROAD_Y,
        [(CENTRAL_ROAD_X - 4, CENTRAL_ROAD_X + 4), CURVE_MERGE_X], outer_side=-3.75,
        extent=STRAIGHT_ROAD_X)
    curved_road(link)
    merge_edge_start = curve_inner_edge_end_x()
    paint(link, 'straight_merge_north_edge', (merge_edge_start + CURVE_MERGE_X[1]) / 2,
          STRAIGHT_ROAD_Y + 3.75, CURVE_MERGE_X[1] - merge_edge_start, 0.1)
    marked_roads.append({'name': 'straight', 'axis': 'x',
                         'center': STRAIGHT_ROAD_Y, 'intervals': intervals})

    # Visual-only pavements follow every road edge and wrap around junction
    # corners. They have no collision, so they cannot block a vehicle turn.
    h = ROAD_HALF_WIDTH_M
    roads = [(-40, 40, y - h, y + h) for y in (-56, 0, 56)]
    roads += [(x - h, x + h, -60, 60) for x in (-36, 36)]
    roads += [(CENTRAL_ROAD_X - h, CENTRAL_ROAD_X + h, STRAIGHT_ROAD_Y + h, 60)]
    roads += [(x0, x1, STRAIGHT_ROAD_Y - h, STRAIGHT_ROAD_Y + h)]
    # Per-segment boxes cut the straight road's north pavement into steps
    # where the curve crosses it; leave that whole stretch as grass instead.
    curve_cuts = curve_bounding_boxes() + [
        (CURVE_MERGE_X[0] - 3.0, CURVE_MERGE_X[1],
         STRAIGHT_ROAD_Y + h, STRAIGHT_ROAD_Y + h + SIDEWALK_WIDTH_M)]
    for index, (x0, x1, y0, y1) in enumerate(sidewalk_rectangles(roads, curve_cuts)):
        box(link, 'visual', f'sidewalk_{index:02d}', (x0 + x1) / 2,
            (y0 + y1) / 2, x1 - x0, y1 - y0, z=-0.015, texture=CONCRETE)

    # Visual-only buildings, trees, hedges and lamps around the grid.
    counts = add_city_dressing(world, TEXTURE_DIR, CITY_MATERIALS,
                               extra_corridors=curve_bounding_boxes(margin=2.0))
    print('town dressing:', counts)

    # Road paint at the original intersection is kept, including its measured
    # stop line and crosswalk. Other junctions are currently unsignalized.
    retile_textures(world)
    for visual in world.iter('visual'):
        size = visual.find('geometry/box/size')
        if size is not None and visual.find('cast_shadows') is None and \
                float(size.text.split()[2]) <= FLAT_VISUAL_MAX_HEIGHT_M:
            ET.SubElement(visual, 'cast_shadows').text = 'false'
    ET.indent(tree, space='  ')
    OUTPUT.write_text('<?xml version="1.0" ?>\n' +
                      ET.tostring(tree.getroot(), encoding='unicode') + '\n')
    MARKINGS.parent.mkdir(parents=True, exist_ok=True)
    MARKINGS.write_text(json.dumps({
        'schema_version': 1,
        'source_world': OUTPUT.name,
        'lane_edge_offset_m': 3.75,
        'centerline_width_m': 0.12,
        'edge_line_width_m': 0.10,
        'roads': marked_roads,
    }, indent=2) + '\n')


if __name__ == '__main__':
    main()
