"""Shared readers for the Oxford Spires files used here (recover_gt.py, verify_fix.py, traj_check.py, make_media.py)."""
import os, re, zipfile
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

D = Path(__file__).parent / "data"
CACHE = Path(__file__).parent / "cache"


def tum(p):
    """TUM file (t x y z qx qy qz qw) -> (timestamps, N x 4 x 4 poses, base -> map)."""
    x = np.loadtxt(p, comments="#", ndmin=2)
    if not x.size or x.shape[1] != 8:
        raise ValueError(f"{p}: expected at least one pose with 8 TUM fields")
    if not np.isfinite(x).all():
        raise ValueError(f"{p}: pose fields must be finite")
    if np.any(np.diff(x[:, 0]) <= 0):
        raise ValueError(f"{p}: timestamps must be strictly increasing")
    if np.any(np.abs(np.linalg.norm(x[:, 4:8], axis=1) - 1) > 1e-6):  # released files are unit to 1e-12
        raise ValueError(f"{p}: quaternion not unit norm (wrong column order or corrupt row?)")
    T = np.tile(np.eye(4), (len(x), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(x[:, 4:8]).as_matrix()
    T[:, :3, 3] = x[:, 1:4]
    return x[:, 0], T


def interp(ts, T, tq, max_gap=0.06):
    """Pose at query times (slerp / lerp). A query on a stored sample returns that pose. NaN where the bracketing
    interval is longer than max_gap or tq is outside the trajectory (no extrapolation)."""
    ts = np.asarray(ts, dtype=float)
    T = np.asarray(T, dtype=float)
    tq = np.asarray(tq, dtype=float)
    if ts.ndim != 1 or len(ts) == 0 or T.shape != (len(ts), 4, 4) or tq.ndim != 1:
        raise ValueError("expected timestamps (N,), poses (N, 4, 4), queries (M,)")
    if not np.isfinite(ts).all() or np.any(np.diff(ts) <= 0):
        raise ValueError("timestamps must be finite and strictly increasing")
    if not np.isfinite(max_gap) or max_gap <= 0:
        raise ValueError("max_gap must be finite and positive")
    out = np.full((len(tq), 4, 4), np.nan)
    i = np.searchsorted(ts, tq); hit = (i < len(ts)) & (ts[np.minimum(i, len(ts) - 1)] == tq)
    out[hit] = T[i[hit]]
    if len(ts) == 1:
        return out
    j = np.clip(i, 1, len(ts) - 1)
    ok = ~hit & (tq > ts[0]) & (tq < ts[-1]) & (ts[j] - ts[j - 1] <= max_gap)
    for k in np.nonzero(ok)[0]:
        i0, i1 = j[k] - 1, j[k]; w = (tq[k] - ts[i0]) / (ts[i1] - ts[i0])
        R = Slerp([0, 1], Rotation.from_matrix(T[[i0, i1], :3, :3]))(w).as_matrix()
        out[k] = np.eye(4); out[k][:3, :3] = R; out[k][:3, 3] = (1 - w) * T[i0, :3, 3] + w * T[i1, :3, 3]
    return out


def pcd_layout(head_bytes, total_size, name="pcd"):
    """Parse a binary PCD header -> (record dtype, data offset, point count). The record layout comes from
    FIELDS / SIZE / TYPE / COUNT, and the byte count must be exact: total_size == offset + points * record size."""
    head, i = {}, 0
    while True:
        j = head_bytes.find(b"\n", i)
        if j < 0: raise ValueError(f"{name}: no DATA line in the PCD header")
        line = head_bytes[i:j].decode("ascii").strip(); i = j + 1
        if line and not line.startswith("#"): k, *v = line.split(); head[k] = v
        if line.startswith("DATA"): break
    missing = {"FIELDS", "SIZE", "TYPE", "POINTS", "DATA"} - head.keys()
    if missing: raise ValueError(f"{name}: PCD header lacks {sorted(missing)}")
    if head["DATA"][0] != "binary": raise ValueError(f"{name}: DATA {head['DATA'][0]} not supported (binary only)")
    f, ty = head["FIELDS"], head["TYPE"]; sz = list(map(int, head["SIZE"])); cn = list(map(int, head.get("COUNT", ["1"] * len(f))))
    if not len(f) == len(sz) == len(ty) == len(cn): raise ValueError(f"{name}: FIELDS/SIZE/TYPE/COUNT lengths differ")
    if not {"x", "y", "z"} <= set(f): raise ValueError(f"{name}: no x y z fields")
    dt = np.dtype([(nm if nm != "_" else f"_pad{q}", {"F": "f", "U": "u", "I": "i"}[t] + str(s), (c,) if c > 1 else ())
                   for q, (nm, s, t, c) in enumerate(zip(f, sz, ty, cn))])
    n = int(head["POINTS"][0])
    if total_size != i + n * dt.itemsize:
        raise ValueError(f"{name}: {total_size} bytes != header {i} + {n} points x {dt.itemsize} B")
    return dt, i, n


def read_pcd_xyz(buf, name="pcd"):
    """Binary PCD bytes -> finite x y z (float32)."""
    dt, off, n = pcd_layout(buf[:4096], len(buf), name)
    rec = np.frombuffer(buf, dtype=dt, count=n, offset=off)
    xyz = np.stack([rec["x"], rec["y"], rec["z"]], 1).astype(np.float32)
    return xyz[np.isfinite(xyz).all(1)]


def scans(zip_path, every=1, rmin=1.0, rmax=30.0):
    """Undistorted VILENS clouds (base frame), range-cropped, in time order. Returns [(t, xyz)], total count."""
    z = zipfile.ZipFile(zip_path); items = []
    for n in z.namelist():
        if not n.endswith(".pcd"): continue
        m = re.search(r"cloud_(\d+)_(\d+)\.pcd$", n)
        if not m: raise ValueError(f"{zip_path}: unexpected cloud name {n}")
        items.append(((int(m[1]), int(m[2])), n))
    items.sort()
    if any(a[0] == b[0] for a, b in zip(items, items[1:])): raise ValueError(f"{zip_path}: duplicate cloud timestamps")
    out = []
    for (s, ns), n in items[::every]:
        x = read_pcd_xyz(z.read(n), n); r = np.linalg.norm(x, axis=1)
        out.append((s + ns * 1e-9, x[(r > rmin) & (r < rmax)]))
    return out, len(items)


def tf(x, T): return x @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)


def map_points(voxel=0.05, name="cc_merged-cloud-1cm.pcd"):
    """The public TLS map voxelised in ONE pass (voxel centroids), cached as .npy keyed on the map file's size and
    mtime and the voxel in mm. (Chunked voxelising followed by a second pass merges neighbouring centroids and gives a
    coarser map than the stated voxel.)"""
    p = D / name; st = p.stat()
    CACHE.mkdir(exist_ok=True); c = CACHE / f"{Path(name).stem}_{st.st_size}_{st.st_mtime_ns}_v{round(voxel * 1000)}mm_1pass.npy"
    if c.exists(): return np.load(c)
    import open3d as o3d
    with open(p, "rb") as fh: dt, off, n = pcd_layout(fh.read(4096), st.st_size, name)
    mm = np.memmap(p, mode="r", offset=off, shape=(n,), dtype=dt)
    x = np.stack([mm["x"], mm["y"], mm["z"]], 1).astype(np.float64); x = x[np.isfinite(x).all(1)]  # ~2.7 GB
    pc = o3d.geometry.PointCloud(); pc.points = o3d.utility.Vector3dVector(x); del x
    out = np.asarray(pc.voxel_down_sample(voxel).points).astype(np.float32)
    tmp = c.with_suffix(f".{os.getpid()}.tmp.npy"); np.save(tmp, out); os.replace(tmp, c)  # atomic: no half-written cache
    return out
