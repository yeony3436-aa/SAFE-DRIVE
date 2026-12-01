"""Stopped vehicle that can hide a crossing pedestrian from the ego sensors.

The occluder is a static model with a box collision, so the planar LiDAR and
the camera are both blocked by it. It stands outside the crossing corridor the
sensor decision watches, so it never blocks entry by itself; it only delays the
moment a pedestrian behind it becomes visible.
"""

from dataclasses import dataclass
import math
from typing import Any

OCCLUDER_MODEL_NAME = 'safe_drive_occluder'


@dataclass(frozen=True)
class OccluderConfig:
    """Stopped vehicle geometry; x is relative to the crossing centre."""

    offset_x: float
    center_y: float
    length: float = 4.8
    width: float = 2.0
    height: float = 2.3

    def center_x(self, crossing_x: float) -> float:
        """Return the world x of the vehicle centre."""
        return crossing_x + self.offset_x

    def footprint(self, crossing_x: float) -> tuple[float, float, float, float]:
        """Return (x_min, x_max, y_min, y_max) in world coordinates."""
        x = self.center_x(crossing_x)
        return (x - self.length / 2, x + self.length / 2,
                self.center_y - self.width / 2, self.center_y + self.width / 2)


def occluder_from_mapping(value: Any) -> OccluderConfig | None:
    """Parse the optional ``environment.occluder`` YAML mapping."""
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError('environment.occluder must be a mapping')
    config = OccluderConfig(
        offset_x=float(value['offset_x']),
        center_y=float(value['center_y']),
        length=float(value.get('length', 4.8)),
        width=float(value.get('width', 2.0)),
        height=float(value.get('height', 2.3)),
    )
    for name in ('offset_x', 'center_y', 'length', 'width', 'height'):
        if not math.isfinite(getattr(config, name)):
            raise ValueError(f'occluder {name} must be finite')
    if min(config.length, config.width, config.height) <= 0.0:
        raise ValueError('occluder dimensions must be positive')
    return config


def _visual(name: str, pose: tuple, size: tuple, rgb: tuple, shape: str = 'box') -> str:
    x, y, z, roll, pitch, yaw = pose
    if shape == 'box':
        geometry = f'<box><size>{size[0]:g} {size[1]:g} {size[2]:g}</size></box>'
    else:  # cylinder: (radius, length)
        geometry = f'<cylinder><radius>{size[0]:g}</radius><length>{size[1]:g}</length></cylinder>'
    ambient = ' '.join(f'{0.8 * c:.3f}' for c in rgb)
    diffuse = ' '.join(f'{c:.3f}' for c in rgb)
    return (f'<visual name="{name}"><pose>{x:.3f} {y:.3f} {z:.3f} {roll:g} {pitch:.4f} '
            f'{yaw:g}</pose><geometry>{geometry}</geometry><material><ambient>{ambient} 1'
            f'</ambient><diffuse>{diffuse} 1</diffuse></material></visual>')


def occluder_sdf(config: OccluderConfig) -> str:
    """Return a static delivery-van SDF model; its origin is the ground centre.

    The front faces -x (a westbound vehicle). Collision stays one box of the
    configured size so occlusion is predictable; only the visuals add detail.
    Paint and lamps avoid orange, which the camera uses for the pedestrian.
    """
    length, width, height = config.length, config.width, config.height
    half_l, half_w = length / 2, width / 2
    white, glass, dark, trim = (0.92, 0.93, 0.94), (0.10, 0.13, 0.17), (0.16, 0.16, 0.17), (0.55, 0.57, 0.6)
    blue, red, lamp, plate = (0.16, 0.33, 0.58), (0.75, 0.06, 0.06), (0.97, 0.97, 0.92), (0.96, 0.96, 0.96)
    floor = 0.42                       # body bottom above ground
    hood_x = -half_l + 0.75            # where the hood meets the windscreen
    roof = height
    belt = 1.25                        # window bottom line
    parts = [
        # Lower body over the full length and the tall cargo box behind the cab.
        _visual('lower_body', (0, 0, (floor + belt) / 2, 0, 0, 0), (length, width, belt - floor), white),
        _visual('cabin', ((hood_x + half_l) / 2 + 0.02, 0, (belt + roof) / 2, 0, 0, 0),
                (half_l - hood_x - 0.04, width, roof - belt), white),
        # Short sloped hood and a raked windscreen in front of the cabin.
        _visual('hood', ((-half_l + hood_x) / 2, 0, belt - 0.05, 0, 0.12, 0),
                (0.78, width - 0.04, 0.12), white),
        _visual('windscreen', (hood_x - 0.18, 0, (belt + roof) / 2 - 0.05, 0, -0.42, 0),
                (0.05, width - 0.16, roof - belt - 0.05), glass),
        _visual('roof_cap', (0.05, 0, roof + 0.02, 0, 0, 0), (length - 0.85, width - 0.06, 0.05), trim),
        # Company stripe and side windows (cab doors plus one rear window each side).
        _visual('stripe_left', (0.2, half_w + 0.006, 0.95, 0, 0, 0), (length - 1.0, 0.012, 0.16), blue),
        _visual('stripe_right', (0.2, -half_w - 0.006, 0.95, 0, 0, 0), (length - 1.0, 0.012, 0.16), blue),
    ]
    for side, sign in (('left', 1), ('right', -1)):
        y = sign * (half_w + 0.006)
        parts += [
            _visual(f'door_window_{side}', (hood_x + 0.45, y, belt + 0.38, 0, 0, 0), (0.85, 0.012, 0.62), glass),
            _visual(f'rear_window_{side}', (hood_x + 1.75, y, belt + 0.42, 0, 0, 0), (1.3, 0.012, 0.5), glass),
            _visual(f'door_seam_{side}', (hood_x + 0.95, y, (floor + roof) / 2 - 0.1, 0, 0, 0),
                    (0.02, 0.014, roof - floor - 0.35), trim),
            _visual(f'slide_seam_{side}', (hood_x + 2.55, y, (floor + roof) / 2 - 0.1, 0, 0, 0),
                    (0.02, 0.014, roof - floor - 0.35), trim),
            _visual(f'mirror_{side}', (hood_x + 0.05, sign * (half_w + 0.14), belt + 0.25, 0, 0, 0),
                    (0.08, 0.2, 0.22), dark),
            _visual(f'headlight_{side}', (-half_l - 0.005, sign * (half_w - 0.28), belt - 0.18, 0, 0, 0),
                    (0.02, 0.34, 0.16), lamp),
            _visual(f'taillight_{side}', (half_l + 0.005, sign * (half_w - 0.1), belt + 0.1, 0, 0, 0),
                    (0.02, 0.14, 0.5), red),
        ]
    parts += [
        _visual('grille', (-half_l - 0.006, 0, belt - 0.32, 0, 0, 0), (0.02, width - 0.9, 0.22), dark),
        _visual('front_bumper', (-half_l - 0.04, 0, floor + 0.08, 0, 0, 0), (0.12, width + 0.02, 0.22), dark),
        _visual('rear_bumper', (half_l + 0.04, 0, floor + 0.08, 0, 0, 0), (0.12, width + 0.02, 0.22), dark),
        _visual('front_plate', (-half_l - 0.105, 0, floor + 0.12, 0, 0, 0), (0.01, 0.52, 0.12), plate),
        _visual('rear_plate', (half_l + 0.105, 0, floor + 0.32, 0, 0, 0), (0.01, 0.52, 0.12), plate),
        _visual('rear_window', (half_l + 0.006, 0, belt + 0.45, 0, 0, 0), (0.012, width - 0.5, 0.45), glass),
    ]
    wheel_x = half_l - 0.8
    for index, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        x, y = sx * (wheel_x - (0.15 if sx < 0 else 0.0)), sy * (half_w - 0.08)
        parts += [
            _visual(f'tyre_{index}', (x, y, 0.36, 1.5708, 0, 0), (0.36, 0.24), dark, 'cylinder'),
            _visual(f'hub_{index}', (x, y + sy * 0.125, 0.36, 1.5708, 0, 0), (0.2, 0.01), trim, 'cylinder'),
        ]
    visuals = '\n      '.join(parts)
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{OCCLUDER_MODEL_NAME}">
    <static>true</static>
    <link name="body">
      <collision name="collision">
        <pose>0 0 {height / 2:g} 0 0 0</pose>
        <geometry><box><size>{length:g} {width:g} {height:g}</size></box></geometry>
      </collision>
      {visuals}
    </link>
  </model>
</sdf>
"""
