"""Optional Earth and Moon surface pictures for the preview, from owner-supplied .glb models (LOCAL BUILDS ONLY until
their source and licence are recorded; see DECISIONS.md, 2026-11-29).

The models are textured spheres (a cube projected to a sphere, its picture laid out as a cube cross). The page
draws the Earth and the Moon itself (ray-traced spheres), so only the picture is needed: this file resamples it
to an equirectangular map (longitude across, latitude down) by finding, for every map pixel's direction, the
model triangle it falls in and interpolating that triangle's texture coordinates. VISUAL ONLY: nothing computed
depends on it.

    python -m vtvl.preview_planets FILE.glb OUT.jpg [--width 2048] [--lon0 DEG]
"""
from __future__ import annotations

import argparse
import base64
import io
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from vtvl.preview_model import _CT, _NC, _read_glb


def _mesh(path: Path):
    from PIL import Image
    j, binb = _read_glb(path)

    def acc(i):
        a = j["accessors"][i]
        bv = j["bufferViews"][a["bufferView"]]
        off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        dt, k = np.dtype(_CT[a["componentType"]]), _NC[a["type"]]
        return np.frombuffer(binb, dt, count=a["count"] * k, offset=off).reshape(a["count"], k)

    P, U, F, tex = [], [], [], None
    base = 0
    for m in j["meshes"]:
        for p in m["primitives"]:
            pos = acc(p["attributes"]["POSITION"]).astype(float)
            uv = acc(p["attributes"]["TEXCOORD_0"]).astype(float)
            idx = acc(p["indices"]).ravel().astype(np.int64) if "indices" in p else np.arange(len(pos))
            P.append(pos)
            U.append(uv)
            F.append(idx.reshape(-1, 3) + base)
            base += len(pos)
            if tex is None:
                pbr = j["materials"][p.get("material", 0)].get("pbrMetallicRoughness", {})
                img = j["images"][j["textures"][pbr["baseColorTexture"]["index"]]["source"]]
                bv = j["bufferViews"][img["bufferView"]]
                o = bv.get("byteOffset", 0)
                tex = Image.open(io.BytesIO(binb[o:o + bv["byteLength"]])).convert("RGB")
    return np.vstack(P), np.vstack(U), np.vstack(F), tex


def equirect(path: Path, width: int = 2048, lon0_deg: float = 0.0):
    """The model's picture as an equirectangular image (PIL). The model is glTF y-up: north is +y; longitude 0 is
    the model's +x direction, then shifted by lon0_deg (east positive)."""
    from PIL import Image
    P, U, F, tex = _mesh(path)
    D = P / np.linalg.norm(P, axis=1)[:, None]
    tri = D[F]                                            # (n, 3, 3)
    cen = tri.mean(axis=1)
    cen /= np.linalg.norm(cen, axis=1)[:, None]
    tree = cKDTree(cen)
    H = width // 2
    lon = (np.arange(width) + 0.5) / width * 2 * math.pi - math.pi + math.radians(lon0_deg)
    lat = math.pi / 2 - (np.arange(H) + 0.5) / H * math.pi
    LON, LAT = np.meshgrid(lon, lat)
    # glTF y-up; east (+lon) toward -z so that the frame is right-handed with north up
    d = np.stack([np.cos(LAT) * np.cos(LON), np.sin(LAT), -np.cos(LAT) * np.sin(LON)], axis=-1).reshape(-1, 3)
    uv = np.full((len(d), 2), np.nan)
    _, cand = tree.query(d, k=12)
    for k in range(cand.shape[1]):
        todo = np.isnan(uv[:, 0])
        if not todo.any():
            break
        t = cand[todo, k]
        a, b, c = tri[t, 0], tri[t, 1], tri[t, 2]
        n = np.cross(b - a, c - a)
        dd = d[todo]
        # Degenerate (zero-area) triangles and rays parallel to a triangle give inf or nan here; every comparison
        # with nan is False, so `ok` already rejects them. numpy's warnings about it are therefore silenced.
        with np.errstate(divide="ignore", invalid="ignore"):
            s = np.einsum("ij,ij->i", n, a) / np.einsum("ij,ij->i", n, dd)   # the ray d s meets the triangle's plane
            x = dd * s[:, None]
            v0, v1, v2 = b - a, c - a, x - a
            d00, d01, d11 = (v0 * v0).sum(1), (v0 * v1).sum(1), (v1 * v1).sum(1)
            d20, d21 = (v2 * v0).sum(1), (v2 * v1).sum(1)
            den = d00 * d11 - d01 * d01
            w1 = (d11 * d20 - d01 * d21) / den
            w2 = (d00 * d21 - d01 * d20) / den
            w0 = 1 - w1 - w2
            ok = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9) & (s > 0)
        f = F[t[ok]]
        uvi = w0[ok, None] * U[f[:, 0]] + w1[ok, None] * U[f[:, 1]] + w2[ok, None] * U[f[:, 2]]
        idx = np.flatnonzero(todo)[ok]
        uv[idx] = uvi
    miss = np.isnan(uv[:, 0])
    if miss.any():                                            # rare: fill from the nearest found pixel
        uv[miss] = uv[~miss][cKDTree(d[~miss]).query(d[miss])[1]]
    T = np.asarray(tex)
    th, tw = T.shape[:2]
    px = np.clip((uv[:, 0] % 1.0) * tw, 0, tw - 1).astype(int)
    py = np.clip((uv[:, 1] % 1.0) * th, 0, th - 1).astype(int)    # glTF UV: v down from the top
    return Image.fromarray(T[py, px].reshape(H, width, 3))


def data_url(img, quality: int = 85) -> str:
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=quality)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("glb", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--width", type=int, default=2048)
    ap.add_argument("--lon0", type=float, default=0.0)
    a = ap.parse_args(argv)
    equirect(a.glb, a.width, a.lon0).save(a.out, quality=90)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
