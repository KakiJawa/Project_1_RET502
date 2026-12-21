"""Penyimpan foto tanpa dependensi tambahan (hanya numpy + zlib): sensor_msgs/Image -> file PNG."""
import struct
import zlib

import numpy as np


def image_to_rgb(width, height, step, encoding, data):
    """Ubah data sensor_msgs/Image menjadi array uint8 (H, W, 3) berurutan RGB."""
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1, '8UC1': 1, '8UC3': 3}.get(encoding)
    if ch is None:
        raise ValueError(f'encoding gambar tidak didukung: {encoding}')
    a = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)[:, :width * ch].reshape(height, width, ch)
    if ch == 1:
        return np.repeat(a, 3, axis=2)
    if encoding in ('bgr8', 'bgra8'):
        a = a[:, :, [2, 1, 0]]
    return np.ascontiguousarray(a[:, :, :3])


def write_png(path, rgb):
    """Tulis array (H, W, 3) uint8 sebagai PNG."""
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[i].tobytes() for i in range(h))

    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body) & 0xffffffff)

    png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))
    with open(path, 'wb') as f:
        f.write(png)
