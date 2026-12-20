import binascii
from pathlib import Path
import struct
import zlib

import pytest

from big_ros2_payload import image_io
from big_ros2_payload.image_io import (
    ImageDataError,
    encode_png,
    image_to_rgb,
    save_image_png,
)


class FakeImage:
    def __init__(self, width, height, encoding, data, step=None):
        self.width = width
        self.height = height
        self.encoding = encoding
        self.data = data
        channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
        self.step = width * channels.get(encoding, 3) if step is None else step


def parse_png(raw):
    assert raw[:8] == b'\x89PNG\r\n\x1a\n'
    chunks = {}
    offset = 8
    while offset < len(raw):
        (length,) = struct.unpack('>I', raw[offset:offset + 4])
        kind = raw[offset + 4:offset + 8]
        payload = raw[offset + 8:offset + 8 + length]
        (crc,) = struct.unpack('>I', raw[offset + 8 + length:offset + 12 + length])
        assert crc == binascii.crc32(kind + payload) & 0xffffffff
        chunks[kind] = chunks.get(kind, b'') + payload
        offset += 12 + length
    assert offset == len(raw)
    return chunks


def test_rgb8_save_round_trip_and_ihdr(tmp_path):
    image = FakeImage(2, 1, 'rgb8', bytes([255, 0, 0, 0, 255, 0]))
    output = save_image_png(image, tmp_path / 'nested' / 'frame.png')
    assert output == tmp_path / 'nested' / 'frame.png'
    chunks = parse_png(output.read_bytes())
    assert set(chunks) == {b'IHDR', b'IDAT', b'IEND'}
    header = struct.unpack('>IIBBBBB', chunks[b'IHDR'])
    assert header == (2, 1, 8, 2, 0, 0, 0)
    assert zlib.decompress(chunks[b'IDAT']) == bytes([0, 255, 0, 0, 0, 255, 0])


def test_supported_encodings_convert_to_rgb():
    assert image_to_rgb(FakeImage(2, 1, 'bgr8', bytes([10, 20, 30, 40, 50, 60])))[2] == bytes(
        [30, 20, 10, 60, 50, 40])
    assert image_to_rgb(FakeImage(1, 1, 'rgba8', bytes([10, 20, 30, 128])))[2] == bytes(
        [10, 20, 30])
    assert image_to_rgb(FakeImage(1, 1, 'bgra8', bytes([10, 20, 30, 255])))[2] == bytes(
        [30, 20, 10])
    assert image_to_rgb(FakeImage(2, 1, 'mono8', bytes([0, 127])))[2] == bytes(
        [0, 0, 0, 127, 127, 127])


def test_row_padding_is_honoured():
    image = FakeImage(1, 2, 'rgb8', bytes([10, 20, 30, 99, 40, 50, 60, 88]), step=4)
    assert image_to_rgb(image) == (1, 2, bytes([10, 20, 30, 40, 50, 60]))


def test_exposure_gain_scales_and_clips():
    image = FakeImage(2, 1, 'rgb8', bytes([100, 150, 200, 50, 128, 255]))
    assert image_to_rgb(image, exposure_gain=2.0)[2] == bytes(
        [200, 255, 255, 100, 255, 255])


def test_rejects_short_data_and_unknown_encoding():
    with pytest.raises(ImageDataError, match='数据长度'):
        image_to_rgb(FakeImage(2, 2, 'rgb8', bytes([0] * 11), step=6))
    with pytest.raises(ImageDataError, match='不支持'):
        image_to_rgb(FakeImage(1, 1, 'yuv422', bytes([0, 0])))


@pytest.mark.parametrize('gain', [0, -1.0, False, True, float('nan'), float('inf')])
def test_rejects_invalid_exposure_gain(gain):
    with pytest.raises(ImageDataError, match='曝光增益'):
        image_to_rgb(FakeImage(1, 1, 'rgb8', bytes([10, 20, 30])), gain)


def test_rejects_invalid_step_dimensions_and_png_length():
    with pytest.raises(ImageDataError, match='step'):
        image_to_rgb(FakeImage(2, 1, 'rgb8', bytes([0] * 6), step=5))
    for width, height in ((0, 2), (2, 0), (-1, 2)):
        with pytest.raises(ImageDataError):
            image_to_rgb(FakeImage(width, height, 'rgb8', b'', step=max(0, width * 3)))
    with pytest.raises(ImageDataError):
        encode_png(2, 1, bytes([1, 2, 3]))


def test_atomic_save_cleans_up_on_encode_and_replace_failures(tmp_path, monkeypatch):
    def fail_encode(*_args):
        raise RuntimeError('encode failed')

    monkeypatch.setattr(image_io, 'encode_png', fail_encode)
    image = FakeImage(1, 1, 'rgb8', bytes([1, 2, 3]))
    with pytest.raises(RuntimeError, match='encode failed'):
        save_image_png(image, tmp_path / 'out.png')
    assert list(tmp_path.iterdir()) == []

    monkeypatch.setattr(image_io, 'encode_png', image_io.encode_png)
    monkeypatch.setattr(image_io, 'encode_png', lambda *args: b'png')

    def fail_replace(self, target):
        raise OSError('replace failed')

    monkeypatch.setattr(Path, 'replace', fail_replace)
    with pytest.raises(OSError, match='replace failed'):
        save_image_png(image, tmp_path / 'out.png')
    assert list(tmp_path.iterdir()) == []


def test_larger_gradient_image_round_trip(tmp_path):
    width, height = 64, 48
    pixels = bytearray()
    for y in range(height):
        for x in range(width):
            pixels.extend((x * 4 % 256, y * 5 % 256, (x + y) % 256))
    output = save_image_png(FakeImage(width, height, 'rgb8', bytes(pixels)),
                            tmp_path / 'gradient.png')
    chunks = parse_png(output.read_bytes())
    scanlines = zlib.decompress(chunks[b'IDAT'])
    row_len = 1 + width * 3
    assert len(scanlines) == height * row_len
    last_row = (height - 1) * row_len
    assert scanlines[last_row + 1 + (width - 1) * 3:last_row + row_len] == bytes(
        [(63 * 4) % 256, (47 * 5) % 256, 110])
