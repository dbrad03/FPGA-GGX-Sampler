#!/usr/bin/env python3
"""glTF binary -> the triangle budget the on-chip scene memory can hold.

    python pt/scene.py IN.glb pt/assets/seven.pts --tris 5000

Needs numpy and vtk. Each glTF node is simplified on its own, so parts never
merge into each other, and gets a share of the budget by its triangle count.
Vertex normals are rebuilt afterwards: averaged over a corner's neighbours in the
same part, except across a crease.

Output (little endian): "PTS1", u32 ntri, u32 nmat, then nmat x 8 f32
{base r g b, alpha, metal, emit r g b}, then ntri x {9 f32 positions,
9 f32 normals, u32 material}. A material belongs to one part of the model, so a
hit's material index also says which part it is; PTS.parts.txt lists them.
"""
import argparse, json, struct, warnings
import numpy as np

warnings.filterwarnings("ignore", category=DeprecationWarning)   # vtk array helpers
CREASE = np.cos(np.radians(40))


def load_glb(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[12:16])[0]
    g, blob = json.loads(d[20:20 + n]), d[28 + n:]

    def accessor(i):
        a = g["accessors"][i]; v = g["bufferViews"][a["bufferView"]]
        dt = {5126: "<f4", 5125: "<u4", 5123: "<u2", 5121: "u1"}[a["componentType"]]
        k = {"VEC3": 3, "VEC2": 2, "SCALAR": 1}[a["type"]]
        size = np.dtype(dt).itemsize * k
        stride, off = v.get("byteStride", size), v.get("byteOffset", 0) + a.get("byteOffset", 0)
        rows = [np.frombuffer(blob, dt, k, off + j * stride) for j in range(a["count"])]
        return np.array(rows).reshape(-1, k)

    def matrix(nd):
        if "matrix" in nd:
            return np.array(nd["matrix"], float).reshape(4, 4).T
        x, y, z, w = nd.get("rotation", [0, 0, 0, 1])
        R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        M = np.eye(4)
        M[:3, :3] = R * np.array(nd.get("scale", [1, 1, 1]))
        M[:3, 3] = nd.get("translation", [0, 0, 0])
        return M

    parts = []

    def walk(i, M):
        nd = g["nodes"][i]; M = M @ matrix(nd)
        if "mesh" in nd:
            for p in g["meshes"][nd["mesh"]]["primitives"]:
                P = accessor(p["attributes"]["POSITION"]).astype(float) @ M[:3, :3].T + M[:3, 3]
                I = accessor(p["indices"]).reshape(-1, 3) if "indices" in p else np.arange(len(P)).reshape(-1, 3)
                parts.append((nd.get("name", ""), P, I.astype(int), g["materials"][p["material"]]))
        for c in nd.get("children", []):
            walk(c, M)

    for r in g["scenes"][g.get("scene", 0)]["nodes"]:
        walk(r, np.eye(4))
    return parts


def weld(P, I):
    key = np.round(P / 1e-5).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    I = inv.reshape(-1)[I]
    P = P[first]
    ok = (I[:, 0] != I[:, 1]) & (I[:, 1] != I[:, 2]) & (I[:, 2] != I[:, 0])
    return P, I[ok]


def simplify(P, I, target):
    if len(I) <= target:
        return P, I
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
    pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(P, deep=1))
    cells = vtk.vtkCellArray()
    cells.SetCells(len(I), numpy_to_vtkIdTypeArray(np.hstack([np.full((len(I), 1), 3), I]).astype(np.int64).ravel(), deep=1))
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    q = vtk.vtkQuadricDecimation(); q.SetInputData(pd)
    q.SetTargetReduction(1 - target / len(I)); q.VolumePreservationOn(); q.Update()
    out = q.GetOutput()
    return (vtk_to_numpy(out.GetPoints().GetData()).astype(float),
            vtk_to_numpy(out.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype(int))


def corner_normals(P, I):
    fn = np.cross(P[I[:, 1]] - P[I[:, 0]], P[I[:, 2]] - P[I[:, 0]])
    unit = fn / np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-30)
    around = [[] for _ in range(len(P))]
    for t, tri in enumerate(I):
        for v in tri:
            around[v].append(t)
    N = np.empty((len(I), 3, 3))
    for t, tri in enumerate(I):
        for k, v in enumerate(tri):
            near = [s for s in around[v] if unit[s] @ unit[t] > CREASE]
            s = fn[near].sum(0) if near else fn[t]
            N[t, k] = s / max(np.linalg.norm(s), 1e-30)
    return N


def material(m):
    p = m.get("pbrMetallicRoughness", {})
    emit = np.array(m.get("emissiveFactor", [0, 0, 0]), float)
    emit *= m.get("extensions", {}).get("KHR_materials_emissive_strength", {}).get("emissiveStrength", 1.0)
    base = p.get("baseColorFactor", [0.5, 0.5, 0.5, 1])[:3]
    rough = p.get("roughnessFactor", 1.0)
    return tuple(float(round(x, 4)) for x in (*base, rough * rough, p.get("metallicFactor", 1.0), *emit))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("glb"); ap.add_argument("out"); ap.add_argument("--tris", type=int, default=5000)
    a = ap.parse_args()
    parts = [(n, *weld(P, I), m) for n, P, I, m in load_glb(a.glb)]
    total = sum(len(p[2]) for p in parts)
    lo, hi = 0.0, 1.0
    for _ in range(12):     # the share that lands the whole model on budget
        f = (lo + hi) / 2
        done = [(n, *simplify(P, I, max(12, int(len(I) * f))), m) for n, P, I, m in parts]
        count = sum(len(p[2]) for p in done)
        lo, hi = (f, hi) if count <= a.tris else (lo, f)
        if count <= a.tris:
            best = done
    mats, rows = [], []
    for name, P, I, m in best:
        key = (name, material(m))
        if key not in mats:
            mats.append(key)
        N = corner_normals(P, I)
        for t in range(len(I)):
            rows.append(struct.pack("<18fI", *P[I[t]].ravel(), *N[t].ravel(), mats.index(key)))
        print(f"  {name:22s} {len(I):5d} tris  material {mats.index(key)} {key}")
    with open(a.out, "wb") as f:
        f.write(b"PTS1" + struct.pack("<II", len(rows), len(mats)))
        for m in mats:
            f.write(struct.pack("<8f", *m[1]))
        f.write(b"".join(rows))
    with open(a.out + ".parts.txt", "w") as f:
        f.writelines(f"{i} {n}\n" for i, (n, _) in enumerate(mats))
    if len(mats) > 64:
        print(f"WARNING: {len(mats)} materials, and the hardware index is 6 bits")
    print(f"{total} -> {len(rows)} triangles, {len(mats)} materials")


main()
