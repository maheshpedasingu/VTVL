"""E3-A1: the optional visual stand-in converter (python/vtvl/preview_model.py), on a tiny synthetic .glb."""
import base64
import json
import struct

import numpy as np
import pytest

from vtvl import preview_model as pm


def _cylinder(r, y0, y1, n=24):
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    V = np.array([[r * np.cos(t), y, r * np.sin(t)] for y in (y0, y1) for t in th], np.float32)
    F = [[i, (i + 1) % n, n + i] for i in range(n)] + [[(i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)]
    return V, np.array(F, np.uint32)


def _glb(path):
    """Booster: a unit-radius cylinder y 0..13 plus a 'Logo' patch; ship: a cylinder y 13..22."""
    meshes, acc, views, blob = [], [], [], b""
    parts = [("Superheavy V4", _cylinder(1.0, 0, 13), 0), ("Superheavy V4", _cylinder(1.01, 5, 6, 8), 1),
             ("Starship V4", _cylinder(1.0, 13, 22), 0)]
    nodes = [{"name": "root", "children": []}]
    for name, (V, F), mat in parts:
        for arr in (V, F):
            views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": arr.nbytes})
            blob += arr.tobytes()
        acc.append({"bufferView": len(views) - 2, "componentType": 5126, "count": len(V), "type": "VEC3"})
        acc.append({"bufferView": len(views) - 1, "componentType": 5125, "count": F.size, "type": "SCALAR"})
        meshes.append({"primitives": [{"attributes": {"POSITION": len(acc) - 2}, "indices": len(acc) - 1, "material": mat}]})
        nodes.append({"name": name, "children": [len(nodes) + 1]})
        nodes.append({"mesh": len(meshes) - 1})
        nodes[0]["children"].append(len(nodes) - 2)
    j = {"asset": {"version": "2.0", "extras": {"title": "Test", "author": "me", "license": "CC-BY-4.0", "source": "x"}},
         "scene": 0, "scenes": [{"nodes": [0]}], "nodes": nodes, "meshes": meshes, "accessors": acc, "bufferViews": views,
         "buffers": [{"byteLength": len(blob)}],
         "materials": [{"name": "Steel", "pbrMetallicRoughness": {"baseColorFactor": [0.5, 0.5, 0.5, 1], "metallicFactor": 0.9}},
                       {"name": "Logo", "pbrMetallicRoughness": {"baseColorFactor": [1, 0, 0, 1]}}]}
    js = json.dumps(j).encode()
    js += b" " * (-len(js) % 4)
    blob += b"\0" * (-len(blob) % 4)
    body = struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(blob), 0x004E4942) + blob
    path.write_bytes(b"glTF" + struct.pack("<II", 2, 12 + len(body)) + body)


def test_converter_scales_splits_and_strips_branding(tmp_path):
    f = tmp_path / "m.glb"
    _glb(f)
    d = pm.convert(f, cell_m=0.05)
    assert d["scale_m_per_unit"] == pytest.approx(4.5, rel=0.02)          # unit radius -> 9 m diameter
    assert d["booster"]["length_m"] == pytest.approx(13 * 4.5, rel=0.02)
    assert d["ship"]["length_m"] == pytest.approx(9 * 4.5, rel=0.02)
    assert len(d["palette"]) == 1                                          # the Logo material is gone
    assert d["credit"]["license"] == "CC-BY-4.0"
    for st in ("booster", "ship"):
        idx = np.frombuffer(base64.b64decode(d[st]["idx"]), np.uint32)
        assert idx.max() < d[st]["vertices"] and len(idx) == 3 * d[st]["triangles"]
    assert d["booster"]["hi"][1] == pytest.approx(0.0, abs=1e-6)           # booster origin at its top
    assert d["ship"]["lo"][1] == pytest.approx(0.0, abs=1e-6)              # ship origin at its base


def test_rejects_a_file_that_is_not_glb(tmp_path):
    f = tmp_path / "x.glb"
    f.write_bytes(b"nope")
    with pytest.raises(ValueError):
        pm.convert(f)
