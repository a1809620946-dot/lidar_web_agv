"""Map file validation and occupancy geometry without ROS.

The Web upload path accepts only binary P5 PGM with maxval 255 and a YAML
descriptor whose image is a sibling.  Geometry helpers are used by the
topology compiler; they are deliberately conservative and treat unknown cells
as blocked.
"""

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import re

import yaml


class MapError(ValueError):
    """Invalid map YAML or PGM data."""


MAX_MAP_PIXELS = 12_000_000
MAX_MAP_SIDE = 10_000
MAP_ID_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')


@dataclass(frozen=True)
class MapMetadata:
    image_name: str
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    negate: int
    occupied_thresh: float
    free_thresh: float
    mode: str
    yaml_path: str


@dataclass(frozen=True)
class PgmImage:
    width: int
    height: int
    maxval: int
    pixels: bytes


@dataclass(frozen=True)
class OccupancyGrid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    cells: tuple

    def in_bounds(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def value_at(self, col, row):
        if not self.in_bounds(col, row):
            return -1
        return self.cells[row * self.width + col]

    def value_at_world(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = self.height - 1 - math.floor(
            (y - self.origin_y) / self.resolution)
        return self.value_at(col, row)

    def is_free_world(self, x, y):
        return self.value_at_world(x, y) == 0

    def circle_clear(self, x, y, radius):
        if not math.isfinite(x) or not math.isfinite(y):
            return False
        radius_cells = max(0, math.ceil(radius / self.resolution))
        center_col = math.floor((x - self.origin_x) / self.resolution)
        center_row = self.height - 1 - math.floor(
            (y - self.origin_y) / self.resolution)
        for row in range(center_row - radius_cells,
                         center_row + radius_cells + 1):
            for col in range(center_col - radius_cells,
                             center_col + radius_cells + 1):
                if not self.in_bounds(col, row):
                    return False
                if self.cells[row * self.width + col] != 0:
                    return False
        return True

    def segment_clear(self, start, end, radius):
        length = math.hypot(end[0] - start[0], end[1] - start[1])
        steps = max(1, math.ceil(length / (self.resolution / 2.0)))
        for index in range(steps + 1):
            ratio = index / steps
            x = start[0] + (end[0] - start[0]) * ratio
            y = start[1] + (end[1] - start[1]) * ratio
            if not self.circle_clear(x, y, radius):
                return False
        return True


def _resolve_image(yaml_path, image_name):
    if not isinstance(image_name, str) or not image_name:
        raise MapError('map YAML 缺少 image')
    if Path(image_name).is_absolute() or '..' in Path(image_name).parts:
        raise MapError('map image 必须是同目录相对路径')
    base = Path(yaml_path).resolve().parent
    image_path = (base / image_name).resolve()
    if image_path.parent != base:
        raise MapError('map image 越出 YAML 目录')
    return image_path


def load_map_yaml(path):
    yaml_path = Path(path).resolve()
    try:
        data = yaml.safe_load(yaml_path.read_text(encoding='utf-8')) or {}
    except (OSError, yaml.YAMLError) as error:
        raise MapError(f'读取 map YAML 失败: {error}') from error
    if not isinstance(data, dict):
        raise MapError('map YAML 必须是对象')

    image_name = data.get('image')
    _resolve_image(yaml_path, image_name)
    try:
        resolution = float(data.get('resolution'))
        origin = list(data.get('origin', []))
        if len(origin) != 3:
            raise ValueError('origin 必须有三项')
        origin_values = [float(value) for value in origin]
        occupied = float(data.get('occupied_thresh', 0.65))
        free = float(data.get('free_thresh', 0.25))
        negate = int(data.get('negate', 0))
    except (TypeError, ValueError) as error:
        raise MapError(f'map YAML 数值无效: {error}') from error

    if not math.isfinite(resolution) or resolution <= 0.0:
        raise MapError('resolution 必须是正数')
    if not all(math.isfinite(value) for value in origin_values):
        raise MapError('origin 必须是有限数值')
    if not 0.0 <= free < occupied <= 1.0:
        raise MapError('free_thresh/occupied_thresh 范围无效')
    if negate not in (0, 1):
        raise MapError('negate 只能是 0 或 1')
    mode = str(data.get('mode', 'trinary')).lower()
    if mode not in ('trinary', 'scale', 'raw'):
        raise MapError('mode 只能是 trinary/scale/raw')

    return MapMetadata(
        image_name=image_name,
        resolution=resolution,
        origin_x=origin_values[0],
        origin_y=origin_values[1],
        origin_yaw=origin_values[2],
        negate=negate,
        occupied_thresh=occupied,
        free_thresh=free,
        mode=mode,
        yaml_path=str(yaml_path),
    )


def _read_token(data, index):
    length = len(data)
    while index < length:
        byte = data[index:index + 1]
        if byte in b' \t\r\n':
            index += 1
        elif byte == b'#':
            newline = data.find(b'\n', index)
            index = length if newline < 0 else newline + 1
        else:
            break
    start = index
    while index < length and data[index:index + 1] not in b' \t\r\n#':
        index += 1
    if start == index:
        raise MapError('PGM 头不完整')
    return data[start:index], index


def read_pgm(path):
    try:
        data = Path(path).read_bytes()
    except OSError as error:
        raise MapError(f'读取 PGM 失败: {error}') from error
    tokens = []
    index = 0
    for _index in range(4):
        token, index = _read_token(data, index)
        tokens.append(token)
    if tokens[0] != b'P5':
        raise MapError('只支持二进制 P5 PGM')
    try:
        width = int(tokens[1])
        height = int(tokens[2])
        maxval = int(tokens[3])
    except ValueError as error:
        raise MapError('PGM 宽高或 maxval 无效') from error
    if not 0 < width <= MAX_MAP_SIDE or not 0 < height <= MAX_MAP_SIDE:
        raise MapError('PGM 尺寸无效')
    if width * height > MAX_MAP_PIXELS:
        raise MapError('PGM 像素过多')
    if maxval != 255:
        raise MapError('PGM maxval 必须为 255')

    if index < len(data) and data[index:index + 1] == b'\r':
        index += 1
    if index < len(data) and data[index:index + 1] == b'\n':
        index += 1
    pixels = data[index:index + width * height]
    if len(pixels) != width * height:
        raise MapError('PGM 像素数据长度不匹配')
    return PgmImage(width, height, maxval, pixels)


def load_occupancy(yaml_path):
    metadata = load_map_yaml(yaml_path)
    image_path = _resolve_image(Path(yaml_path).resolve(), metadata.image_name)
    image = read_pgm(image_path)
    cells = []
    for value in image.pixels:
        probability = (value / 255.0 if metadata.negate
                       else (255 - value) / 255.0)
        if probability >= metadata.occupied_thresh:
            cells.append(100)
        elif probability <= metadata.free_thresh:
            cells.append(0)
        else:
            cells.append(-1)
    return OccupancyGrid(
        width=image.width,
        height=image.height,
        resolution=metadata.resolution,
        origin_x=metadata.origin_x,
        origin_y=metadata.origin_y,
        origin_yaw=metadata.origin_yaw,
        cells=tuple(cells),
    )


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()
