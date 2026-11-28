"""Optional visual stand-in model for the Earth–Moon preview (E3-A1, approved 2026-11-28).

Reads a glTF binary (.glb) of a two-stage vehicle whose scene has a node named "Starship…" (upper
stage) and "Superheavy…" (booster), as the CC-BY 4.0 model "Spacex Starship Ship 24 & Booster 7 V4"
by clarence365 (Sketchfab) has, and converts it to a compact mesh for the page:

  * world transforms applied; the two stages split by their scene nodes;
  * the "Logo" and "Serial_Number" materials removed (no branding on the page);
  * scaled so that the booster's hull diameter is the model's 9 m (the only vehicle dimension the
    simulation defines); stage lengths follow the model's proportions (ILLUSTRATIVE);
  * simplified by vertex clustering (cell size CELL_M) that keeps creases (normal bins);
  * each stage placed as the page expects: booster origin at its top, extending down -y; upper stage
    origin at its base, extending up +y; the upper stage's heat-shield side turned to -x.

VISUAL ONLY. The physics, masses and events come from the hypothetical vehicle; nothing in this file
feeds back into any computation. The .glb itself is not stored in the repository: pass its path.

    python -m vtvl.preview_model FILE.glb      # prints a summary
"""
from __future__ import annotations

import base64
import io
import json
import struct
from pathlib import Path

import numpy as np

CELL_M = 0.2            # clustering cell in metres (after scaling): the simplification level
DIAMETER_M = 9.0        # the model value the stand-in is scaled to
DROP_MATERIALS = ("Logo", "Serial_Number")
_CT = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
_NC = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def _read_glb(path: Path):
    b = Path(path).read_bytes()
    if b[:4] != b"glTF":
        raise ValueError(f"{path}: not a glTF binary (.glb)")
    n = struct.unpack("<I", b[12:16])[0]
    j = json.loads(b[20:20 + n])
    bl = struct.unpack("<I", b[20 + n:24 + n])[0]
    return j, b[28 + n:28 + n + bl]


def _local(nd) -> np.ndarray:
    if "matrix" in nd:
        return np.array(nd["matrix"], float).reshape(4, 4).T
    M = np.eye(4)
    if "scale" in nd:
        M = np.diag(list(nd["scale"]) + [1.0]) @ M
    if "rotation" in nd:
        x, y, z, w = nd["rotation"]
        R = np.eye(4)
        R[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        M = R @ M
    if "translation" in nd:
        T = np.eye(4)
        T[:3, 3] = nd["translation"]
        M = T @ M
    return M


def _materials(j, binb):
    out = []
    for m in j.get("materials", []):
        pbr = m.get("pbrMetallicRoughness", {})
        c = np.array(pbr.get("baseColorFactor", [1, 1, 1, 1])[:3], np.float64)
        if "baseColorTexture" in pbr:   # the texture's mean colour (the page has no textures)
            from PIL import Image
            img = j["images"][j["textures"][pbr["baseColorTexture"]["index"]]["source"]]
            bv = j["bufferViews"][img["bufferView"]]
            o = bv.get("byteOffset", 0)
            pic = Image.open(io.BytesIO(binb[o:o + bv["byteLength"]])).convert("RGB").resize((64, 64))
            c = c * ((np.asarray(pic, np.float64) / 255.0).reshape(-1, 3).mean(0) ** 2.2)
        out.append({"name": m.get("name", ""), "color": c, "metal": float(pbr.get("metallicFactor", 1.0))})
    return out


def _triangles(j, binb):
    """{'ship'|'booster': (V (n,3), F (m,3), material per triangle)} in model units, world frame."""
    def acc(i):
        a = j["accessors"][i]
        bv = j["bufferViews"][a["bufferView"]]
        off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        dt, k = np.dtype(_CT[a["componentType"]]), _NC[a["type"]]
        stride = bv.get("byteStride", 0)
        if stride and stride != dt.itemsize * k:
            raw = np.frombuffer(binb, np.uint8, count=stride * a["count"], offset=off).reshape(-1, stride)
            return np.ascontiguousarray(raw[:, :dt.itemsize * k]).view(dt).reshape(a["count"], k)
        return np.frombuffer(binb, dt, count=a["count"] * k, offset=off).reshape(a["count"], k)

    groups: dict[str, list] = {}

    def walk(i, P, group):
        nd = j["nodes"][i]
        M = P @ _local(nd)
        name = nd.get("name", "")
        if group is None and ("Starship" in name or "Superheavy" in name):
            group = "ship" if "Starship" in name else "booster"
        if "mesh" in nd and group:
            for p in j["meshes"][nd["mesh"]]["primitives"]:
                if p.get("mode", 4) != 4:
                    continue
                pos = acc(p["attributes"]["POSITION"]).astype(float)
                idx = acc(p["indices"]).ravel().astype(np.int64) if "indices" in p else np.arange(len(pos))
                groups.setdefault(group, []).append(((np.c_[pos, np.ones(len(pos))] @ M.T)[:, :3],
                                                     idx.reshape(-1, 3), p.get("material", 0)))
        for c in nd.get("children", []):
            walk(c, M, group)

    for r in j["scenes"][j.get("scene", 0)]["nodes"]:
        walk(r, np.eye(4), None)
    if set(groups) != {"ship", "booster"}:
        raise ValueError("the model needs one 'Starship…' node and one 'Superheavy…' node")
    out = {}
    for g, items in groups.items():
        Vs, Fs, Ms, base = [], [], [], 0
        for V, F, mat in items:
            Vs.append(V)
            Fs.append(F + base)
            Ms.append(np.full(len(F), mat))
            base += len(V)
        out[g] = (np.vstack(Vs), np.vstack(Fs), np.concatenate(Ms))
    return out


def _cluster(V, F, M, cell):
    """Vertex clustering that keeps creases: corners merge only within one material, one cell and
    one face-normal bin. Returns (positions, normals, material per vertex, faces)."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1)
    keep = area > 1e-14
    F, M, n, area = F[keep], M[keep], n[keep], area[keep]
    nu = n / area[:, None]
    corners = F.ravel()
    fn = np.repeat(nu, 3, axis=0)
    fm = np.repeat(M, 3)
    cellk = np.floor(V[corners] / cell).astype(np.int64)
    nbin = np.round(fn * 1.5).astype(np.int64)
    key = np.c_[fm, cellk, nbin]
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    k = len(uniq)
    P = np.zeros((k, 3))
    cnt = np.zeros(k)
    np.add.at(P, inv, V[corners])
    np.add.at(cnt, inv, 1)
    P /= cnt[:, None]
    N = np.zeros((k, 3))
    np.add.at(N, inv, np.repeat(n, 3, axis=0))     # area-weighted
    N /= np.maximum(np.linalg.norm(N, axis=1), 1e-30)[:, None]
    mat = uniq[:, 0]
    T = inv.reshape(-1, 3)
    ok = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
    T = np.unique(np.sort(T[ok], axis=1), axis=0, return_index=True)[1]
    T = inv.reshape(-1, 3)[ok][np.sort(T)]
    used, T = np.unique(T, return_inverse=True)      # drop vertices no triangle uses
    return P[used], N[used], mat[used], T.reshape(-1, 3)


def convert(path: Path, cell_m: float = CELL_M) -> dict:
    j, binb = _read_glb(path)
    mats = _materials(j, binb)
    tri = _triangles(j, binb)
    drop = {i for i, m in enumerate(mats) if m["name"] in DROP_MATERIALS}
    Vb = tri["booster"][0]
    # Axis and hull radius from the booster: the most common vertex radius about the box centre.
    cx, cz = (Vb[:, 0].min() + Vb[:, 0].max()) / 2, (Vb[:, 2].min() + Vb[:, 2].max()) / 2
    r = np.hypot(Vb[:, 0] - cx, Vb[:, 2] - cz)
    h, e = np.histogram(r, bins=180, range=(0, r.max()))
    r_hull = e[np.argmax(h)] + (e[1] - e[0]) / 2
    s = DIAMETER_M / 2 / r_hull
    y_top = Vb[:, 1].max()
    stages, palette_idx = {}, {}
    for g in ("booster", "ship"):
        V, F, M = tri[g]
        sel = ~np.isin(M, list(drop))
        V = (V - [cx, 0, cz]) * s
        if g == "booster":
            V[:, 1] -= y_top * s                     # origin at the top, extends to -y
        else:
            V[:, 1] -= V[:, 1].min()                 # origin at the base, extends to +y
            dark = np.array([mats[m]["color"].mean() < 0.02 and mats[m]["metal"] < 0.1 for m in M[sel]])
            cen = V[F[sel][dark].ravel()].mean(0) if dark.any() else np.array([-1.0, 0, 0])
            th = np.arctan2(cen[2], cen[0])          # turn the heat-shield side to -x
            c, si = np.cos(np.pi - th), np.sin(np.pi - th)
            V = V @ np.array([[c, 0, si], [0, 1, 0], [-si, 0, c]]).T
        P, N, mat, T = _cluster(V, F[sel], M[sel], cell_m)
        for m in np.unique(mat):
            palette_idx.setdefault(int(m), len(palette_idx))
        lo, hi = P.min(0), P.max(0)
        q = np.round((P - lo) / (hi - lo) * 65535).astype(np.uint16)
        stages[g] = {
            "length_m": float(hi[1] - lo[1]), "lo": lo.round(6).tolist(), "hi": hi.round(6).tolist(),
            "vertices": int(len(P)), "triangles": int(len(T)),
            "pos": base64.b64encode(q.tobytes()).decode(),
            "nrm": base64.b64encode(np.round(N * 127).astype(np.int8).tobytes()).decode(),
            "mat": base64.b64encode(np.array([palette_idx[int(m)] for m in mat], np.uint8).tobytes()).decode(),
            "idx": base64.b64encode(T.astype(np.uint32).tobytes()).decode(),
        }
    pal = [None] * len(palette_idx)
    for m, k in palette_idx.items():
        pal[k] = [*np.clip(mats[m]["color"], 0, 1).round(4).tolist(), round(mats[m]["metal"], 3)]
    asset = j.get("asset", {}).get("extras", {})
    return {"credit": {k: asset.get(k, "") for k in ("title", "author", "license", "source")},
            "removed_materials": list(DROP_MATERIALS), "scale_m_per_unit": s, "cell_m": cell_m,
            "palette": pal, "booster": stages["booster"], "ship": stages["ship"]}


if __name__ == "__main__":
    import sys
    if len(sys.argv) != 2:
        sys.exit("usage: python -m vtvl.preview_model FILE.glb")
    d = convert(Path(sys.argv[1]))
    size = len(json.dumps(d))
    print(json.dumps({**d["credit"], "scale_m_per_unit": round(d["scale_m_per_unit"], 4),
                      "booster": {k: d["booster"][k] for k in ("length_m", "vertices", "triangles")},
                      "ship": {k: d["ship"][k] for k in ("length_m", "vertices", "triangles")},
                      "page_bytes": size}, indent=1))
