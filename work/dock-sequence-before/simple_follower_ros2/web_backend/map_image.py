"""Minimal PNG encoder for occupancy maps.

The board has no Pillow and the browser cannot draw a P5 PGM, so the Web
mapping page used to ship a raw ``width * height`` JSON array (about 1 MB for a
400x562 map, several MB for a fresh SLAM map).  A grayscale PNG is 10-40 KB and
the browser decodes it natively.

Only 8-bit grayscale, no interlacing, filter type 0: enough for occupancy grids
and small enough to keep this dependency-free.
"""

import base64
import struct
import zlib

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'

# Trinary colour ramp: occupied is dark, free is light, unknown is mid grey.
OCCUPIED_SHADE = 0
FREE_SHADE = 254
UNKNOWN_SHADE = 205

# Above this many cells the encoder downsamples by an integer factor so a huge
# map cannot stall the ROS executor thread while a client is connected.
MAX_ENCODED_PIXELS = 2_500_000
MAX_PREVIEW_SIDE = 720


def _chunk(tag, payload):
    return (struct.pack('>I', len(payload)) + tag + payload
            + struct.pack('>I', zlib.crc32(tag + payload) & 0xFFFFFFFF))


def encode_gray_png(width, height, rows):
    """Encode top-down 8-bit grayscale rows (each ``width`` bytes)."""
    width = int(width)
    height = int(height)
    if width <= 0 or height <= 0:
        raise ValueError('PNG 尺寸无效')
    body = bytearray()
    for row in rows:
        row = bytes(row)
        if len(row) != width:
            raise ValueError('PNG 行长度与宽度不一致')
        body.append(0)
        body.extend(row)
    header = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    return (PNG_SIGNATURE
            + _chunk(b'IHDR', header)
            + _chunk(b'IDAT', zlib.compress(bytes(body), 6))
            + _chunk(b'IEND', b''))


def _downsample_rows(pixels, width, height, step):
    if step <= 1:
        return width, height, pixels
    new_width = max(1, width // step)
    new_height = max(1, height // step)
    rows = []
    for row in range(new_height):
        source = (row * step) * width
        line = bytearray(new_width)
        for col in range(new_width):
            line[col] = pixels[source + col * step]
        rows.append(bytes(line))
    return new_width, new_height, rows


def occupancy_png(values, width, height):
    """Encode an OccupancyGrid data array (-1/0..100, bottom-up) as PNG.

    Returns ``(png_bytes, scale)`` where ``scale`` is the integer downsample
    factor that was applied (1 = full resolution).
    """
    width = int(width)
    height = int(height)
    if len(values) != width * height:
        raise ValueError('occupancy 数据长度与尺寸不一致')
    cells = width * height
    step = 1
    while cells // (step * step) > MAX_ENCODED_PIXELS:
        step += 1
    shaded = bytearray(cells)
    for index, value in enumerate(values):
        number = int(value)
        if number > 50:
            shaded[index] = OCCUPIED_SHADE
        elif number == 0:
            shaded[index] = FREE_SHADE
        else:
            shaded[index] = UNKNOWN_SHADE
    if step == 1:
        rows = [
            shaded[row * width:(row + 1) * width]
            for row in range(height - 1, -1, -1)
        ]
        return encode_gray_png(width, height, rows), 1
    # Downsample on the flipped (top-down) orientation.
    flipped = bytearray(cells)
    for row in range(height):
        source = (height - 1 - row) * width
        flipped[row * width:(row + 1) * width] = shaded[
            source:source + width]
    new_width, new_height, rows = _downsample_rows(
        flipped, width, height, step)
    return encode_gray_png(new_width, new_height, rows), step


def occupancy_png_base64(values, width, height):
    png, scale = occupancy_png(values, width, height)
    return base64.b64encode(png).decode('ascii'), scale


def shades_png(shades, width, height):
    """Encode precomputed shade bytes (bottom-up, 0/205/254) as PNG."""
    width = int(width)
    height = int(height)
    if len(shades) != width * height:
        raise ValueError('shade 数据长度与尺寸不一致')
    cells = width * height
    step = 1
    while cells // (step * step) > MAX_ENCODED_PIXELS:
        step += 1
    flipped = bytearray(cells)
    for row in range(height):
        source = (height - 1 - row) * width
        flipped[row * width:(row + 1) * width] = shades[source:source + width]
    if step == 1:
        rows = [
            flipped[row * width:(row + 1) * width]
            for row in range(height)
        ]
        return encode_gray_png(width, height, rows), 1
    new_width, new_height, rows = _downsample_rows(
        flipped, width, height, step)
    return encode_gray_png(new_width, new_height, rows), step


def shades_png_base64(shades, width, height):
    png, scale = shades_png(shades, width, height)
    return base64.b64encode(png).decode('ascii'), scale


def pgm_to_png(image, max_side=MAX_PREVIEW_SIDE):
    """Encode a P5 ``PgmImage`` (top-down, 0 = occupied) as PNG."""
    width = int(image.width)
    height = int(image.height)
    pixels = bytes(image.pixels)
    step = 1
    while (max(width, height) // step) > max_side:
        step += 1
    if step == 1:
        rows = [pixels[row * width:(row + 1) * width] for row in range(height)]
        return encode_gray_png(width, height, rows)
    new_width, new_height, rows = _downsample_rows(
        pixels, width, height, step)
    return encode_gray_png(new_width, new_height, rows)
