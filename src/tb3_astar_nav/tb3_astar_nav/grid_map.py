"""Occupancy-grid loading and coordinate helpers.

The planner reads the very same ``map.yaml`` + image pair that
``nav2_map_server`` (or ``map_saver_cli``) produces, so the A* node can
run without any Nav2 component.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


def _read_pgm(path: Path) -> np.ndarray:
    """Minimal P5/P2 PGM reader (map_saver writes binary P5)."""
    raw = path.read_bytes()
    tokens: list[bytes] = []
    i = 0
    n = len(raw)
    while len(tokens) < 4 and i < n:
        while i < n and raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while i < n and raw[i:i + 1] != b'\n':
                i += 1
            continue
        start = i
        while i < n and not raw[i:i + 1].isspace():
            i += 1
        tokens.append(raw[start:i])

    if len(tokens) < 4:
        raise ValueError(f'{path}: invalid PGM header')
    magic = tokens[0]
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if i < n and raw[i:i + 1] == b'\r':
        i += 1
    if i < n and raw[i:i + 1] in (b'\n', b' ', b'\t'):
        i += 1

    if magic == b'P5':
        dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
        buf = np.frombuffer(raw, dtype=dtype, count=width * height, offset=i)
        return buf.reshape(height, width).astype(np.uint32)
    if magic == b'P2':
        values = np.array(raw[i:].split(), dtype=np.uint32)
        return values.reshape(height, width)
    raise ValueError(f'{path}: unsupported PGM magic {magic!r}')


def _read_image(path: Path) -> np.ndarray:
    """Read a grayscale map image (PGM, PNG, BMP...)."""
    if path.suffix.lower() == '.pgm':
        return _read_pgm(path)
    try:
        import cv2  # type: ignore
    except ImportError as exc:  # pragma: no cover
        raise RuntimeError(
            f'{path}: install python3-opencv to read non-PGM maps') from exc
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f'{path}: cannot read image')
    return image.astype(np.uint32)


class GridMap:
    """2-D occupancy grid in the ROS ``map`` frame.

    ``occupancy`` is stored top-down (row 0 is the highest ``y``), matching
    the image orientation used by ``map_server``.
    """

    def __init__(self, occupancy: np.ndarray, resolution: float,
                 origin: tuple[float, float, float], frame_id: str = 'map'):
        self.occupancy = occupancy.astype(np.int8)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]),
                       float(origin[2]) if len(origin) > 2 else 0.0)
        self.frame_id = frame_id
        self.height, self.width = self.occupancy.shape

    # ------------------------------------------------------------------ load
    @classmethod
    def from_yaml(cls, yaml_path: str | Path, frame_id: str = 'map') -> 'GridMap':
        yaml_path = Path(yaml_path).expanduser()
        with yaml_path.open() as stream:
            meta = yaml.safe_load(stream)

        image_name = meta['image']
        image_path = Path(image_name)
        if not image_path.is_absolute():
            image_path = yaml_path.parent / image_path

        pixels = _read_image(image_path)
        resolution = float(meta.get('resolution', 0.05))
        negate = bool(meta.get('negate', 0))
        occupied_thresh = float(meta.get('occupied_thresh', 0.65))
        free_thresh = float(meta.get('free_thresh', 0.196))
        origin = meta.get('origin', [0.0, 0.0, 0.0])

        grey = pixels.astype(np.float64) / 255.0
        prob = grey if negate else 1.0 - grey

        occupancy = np.full(pixels.shape, UNKNOWN, dtype=np.int8)
        occupancy[prob > occupied_thresh] = OCCUPIED
        occupancy[prob < free_thresh] = FREE

        return cls(occupancy, resolution, origin, frame_id=frame_id)

    # ------------------------------------------------------------ conversions
    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """World -> (row, col). Row 0 is the top of the image."""
        yaw = self.origin[2]
        dx, dy = x - self.origin[0], y - self.origin[1]
        cos_a, sin_a = math.cos(-yaw), math.sin(-yaw)
        mx = cos_a * dx - sin_a * dy
        my = sin_a * dx + cos_a * dy
        col = int(math.floor(mx / self.resolution))
        row_bottom = int(math.floor(my / self.resolution))
        return self.height - 1 - row_bottom, col

    def grid_to_world(self, row: int, col: int) -> tuple[float, float]:
        """(row, col) -> world centre of that cell."""
        mx = (col + 0.5) * self.resolution
        my = (self.height - row - 0.5) * self.resolution
        yaw = self.origin[2]
        cos_a, sin_a = math.cos(yaw), math.sin(yaw)
        x = self.origin[0] + cos_a * mx - sin_a * my
        y = self.origin[1] + sin_a * mx + cos_a * my
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_occupied(self, row: int, col: int) -> bool:
        return self.occupancy[row, col] >= 65

    def is_known_free(self, row: int, col: int) -> bool:
        return self.occupancy[row, col] == FREE
