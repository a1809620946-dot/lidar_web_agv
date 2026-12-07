"""Tests for the dependency-free PNG encoder used by the mapping page."""

import base64
import struct
import unittest
import zlib

from simple_follower_ros2.map_data import PgmImage
from simple_follower_ros2.web_backend.map_image import (
    FREE_SHADE,
    OCCUPIED_SHADE,
    PNG_SIGNATURE,
    UNKNOWN_SHADE,
    encode_gray_png,
    occupancy_png,
    occupancy_png_base64,
    pgm_to_png,
)


def decode_png(data):
    """Return (width, height, rows) using only zlib; good enough for tests."""
    assert data[:8] == PNG_SIGNATURE, 'bad signature'
    index = 8
    width = height = None
    idat = b''
    while index < len(data):
        (length,) = struct.unpack('>I', data[index:index + 4])
        tag = data[index + 4:index + 8]
        payload = data[index + 8:index + 8 + length]
        (crc,) = struct.unpack(
            '>I', data[index + 8 + length:index + 12 + length])
        assert crc == (zlib.crc32(tag + payload) & 0xFFFFFFFF), 'bad crc'
        if tag == b'IHDR':
            width, height, depth, color, _, _, interlace = struct.unpack(
                '>IIBBBBB', payload)
            assert depth == 8 and color == 0 and interlace == 0
        elif tag == b'IDAT':
            idat += payload
        index += 12 + length
    raw = zlib.decompress(idat)
    stride = width + 1
    rows = []
    for row in range(height):
        chunk = raw[row * stride:(row + 1) * stride]
        assert chunk[0] == 0, 'expected filter type 0'
        rows.append(chunk[1:])
    return width, height, rows


class EncodeGrayPngTest(unittest.TestCase):
    def test_round_trip_rows(self):
        rows = [bytes([0, 1, 2]), bytes([250, 251, 252])]
        width, height, decoded = decode_png(
            encode_gray_png(3, 2, rows))
        self.assertEqual((width, height), (3, 2))
        self.assertEqual(decoded, rows)

    def test_rejects_wrong_row_length(self):
        with self.assertRaises(ValueError):
            encode_gray_png(2, 1, [bytes([1, 2, 3])])


class OccupancyPngTest(unittest.TestCase):
    def test_palette_and_vertical_flip(self):
        # 2x2 grid, row-major bottom-up: bottom row free/occupied,
        # top row unknown/free.
        values = [0, 100, -1, 0]
        png, scale = occupancy_png(values, 2, 2)
        self.assertEqual(scale, 1)
        width, height, rows = decode_png(png)
        self.assertEqual((width, height), (2, 2))
        # PNG row 0 is the top of the map = the last OccupancyGrid row.
        self.assertEqual(rows[0], bytes([UNKNOWN_SHADE, FREE_SHADE]))
        self.assertEqual(rows[1], bytes([FREE_SHADE, OCCUPIED_SHADE]))

    def test_base64_frame_decodes(self):
        text, scale = occupancy_png_base64([0, 100], 2, 1)
        self.assertEqual(scale, 1)
        raw = base64.b64decode(text)
        self.assertEqual(raw[:8], PNG_SIGNATURE)

    def test_large_grid_is_downsampled(self):
        from unittest import mock
        import simple_follower_ros2.web_backend.map_image as module
        with mock.patch.object(module, 'MAX_ENCODED_PIXELS', 4):
            png, scale = occupancy_png([0] * 16, 4, 4)
        self.assertEqual(scale, 2)
        width, height, rows = decode_png(png)
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(rows, [bytes([FREE_SHADE, FREE_SHADE])] * 2)

    def test_length_mismatch_rejected(self):
        with self.assertRaises(ValueError):
            occupancy_png([0, 0, 0], 2, 2)


class ShadesPngTest(unittest.TestCase):
    def test_vertical_flip_of_precomputed_shades(self):
        from simple_follower_ros2.web_backend.map_image import shades_png
        # bottom row: free, free; top row: unknown, occupied
        shades = bytes([254, 254, 205, 0])
        png, scale = shades_png(shades, 2, 2)
        self.assertEqual(scale, 1)
        width, height, rows = decode_png(png)
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(rows[0], bytes([205, 0]))
        self.assertEqual(rows[1], bytes([254, 254]))

    def test_rejects_wrong_shade_length(self):
        from simple_follower_ros2.web_backend.map_image import shades_png
        with self.assertRaises(ValueError):
            shades_png(bytes([0, 0, 0]), 2, 2)


class PgmToPngTest(unittest.TestCase):
    def test_identity_rows_and_downsample(self):
        pixels = bytes([0, 255, 128, 64])
        image = PgmImage(2, 2, 255, pixels)
        width, height, rows = decode_png(pgm_to_png(image))
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(rows, [bytes([0, 255]), bytes([128, 64])])

        big = PgmImage(4, 4, 255, bytes(range(16)))
        width, height, rows = decode_png(pgm_to_png(big, max_side=2))
        self.assertEqual((width, height), (2, 2))
        self.assertEqual(rows, [bytes([0, 2]), bytes([8, 10])])


if __name__ == '__main__':
    unittest.main()
