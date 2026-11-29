"""The optional Earth/Moon picture conversion (python/vtvl/preview_planets.py): a synthetic textured sphere whose
picture encodes longitude and latitude is resampled to an equirectangular map, and each map pixel must show the
colour of its own direction."""
import io
import json
import math
import struct

import numpy as np

from vtvl import preview_planets as pp


def _sphere_glb(path, n_lat=24, n_lon=48):
    from PIL import Image
    # UV sphere, glTF y-up; u along longitude (east toward -z), v from the north pole down
    P, UV, F = [], [], []
    for i in range(n_lat + 1):
        lat = math.pi / 2 - math.pi * i / n_lat
        for k in range(n_lon + 1):
            lon = -math.pi + 2 * math.pi * k / n_lon
            P.append([math.cos(lat) * math.cos(lon), math.sin(lat), -math.cos(lat) * math.sin(lon)])
            UV.append([k / n_lon, i / n_lat])
    for i in range(n_lat):
        for k in range(n_lon):
            a, b = i * (n_lon + 1) + k, (i + 1) * (n_lon + 1) + k
            F += [[a, b, a + 1], [a + 1, b, b + 1]]
    P, UV, F = np.array(P, np.float32), np.array(UV, np.float32), np.array(F, np.uint32)
    # picture: red = u, green = v
    W, H = 256, 128
    img = np.zeros((H, W, 3), np.uint8)
    img[..., 0] = (np.arange(W) / (W - 1) * 255)[None, :]
    img[..., 1] = (np.arange(H) / (H - 1) * 255)[:, None]
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, "PNG")
    png = buf.getvalue()
    blob, views = b"", []
    for arr in (P, UV, F, png):
        raw = arr if isinstance(arr, bytes) else arr.tobytes()
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(raw)})
        blob += raw + b"\0" * (-len(raw) % 4)
    j = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
         "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "TEXCOORD_0": 1}, "indices": 2, "material": 0}]}],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": len(P), "type": "VEC3"},
                       {"bufferView": 1, "componentType": 5126, "count": len(UV), "type": "VEC2"},
                       {"bufferView": 2, "componentType": 5125, "count": F.size, "type": "SCALAR"}],
         "bufferViews": views, "buffers": [{"byteLength": len(blob)}],
         "materials": [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}],
         "textures": [{"source": 0}], "images": [{"bufferView": 3, "mimeType": "image/png"}]}
    js = json.dumps(j).encode()
    js += b" " * (-len(js) % 4)
    body = struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(blob), 0x004E4942) + blob
    path.write_bytes(b"glTF" + struct.pack("<II", 2, 12 + len(body)) + body)


def test_each_map_pixel_shows_its_own_direction(tmp_path):
    f = tmp_path / "s.glb"
    _sphere_glb(f)
    m = np.asarray(pp.equirect(f, 256, 0.0)).astype(float)
    H, W = m.shape[:2]
    for y in (20, 64, 100):
        for x in (10, 128, 240):
            lon = (x + 0.5) / W          # fraction of the way from -180 deg
            lat = (y + 0.5) / H          # fraction of the way from the north pole
            assert abs(m[y, x, 0] / 255 - lon) < 0.02 and abs(m[y, x, 1] / 255 - lat) < 0.02


def test_longitude_offset_shifts_the_map(tmp_path):
    f = tmp_path / "s.glb"
    _sphere_glb(f)
    a = np.asarray(pp.equirect(f, 256, 0.0)).astype(float)
    b = np.asarray(pp.equirect(f, 256, 90.0)).astype(float)
    assert np.abs(b[64, 64:192, 0] - a[64, 128:256, 0]).max() < 6     # +90 deg = a quarter of the width


def test_data_url_is_a_jpeg(tmp_path):
    from PIL import Image
    assert pp.data_url(Image.new("RGB", (8, 4))).startswith("data:image/jpeg;base64,")
