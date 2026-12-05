"""Shared readers for the Oxford Spires files used here (same conventions as recover_gt.py)."""
import re, zipfile
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

D = Path(__file__).parent / "data"
CACHE = Path(__file__).parent / "cache"


def tum(p):
    """TUM file -> (timestamps, N x 4 x 4 poses, base -> map)."""
    x = np.loadtxt(p, comments="#", ndmin=2)
    if not x.size or x.shape[1] != 8:
        raise ValueError(f"{p}: expected at least one pose with 8 TUM fields")
    if not np.isfinite(x).all():
        raise ValueError(f"{p}: pose fields must be finite")
    if np.any(np.diff(x[:, 0]) <= 0):
        raise ValueError(f"{p}: timestamps must be strictly increasing")
    if np.any(np.linalg.norm(x[:, 4:8], axis=1) == 0):
        raise ValueError(f"{p}: zero quaternion")
    T = np.tile(np.eye(4), (len(x), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(x[:, 4:8]).as_matrix()
    T[:, :3, 3] = x[:, 1:4]
    return x[:, 0], T


def interp(ts, T, tq, max_gap=0.06):
    """Pose at query times (slerp / lerp); NaN where the trajectory has a gap > max_gap or tq is outside it."""
    ts = np.asarray(ts, dtype=float)
    T = np.asarray(T, dtype=float)
    tq = np.asarray(tq, dtype=float)
    if ts.ndim != 1 or len(ts) == 0 or T.shape != (len(ts), 4, 4) or tq.ndim != 1:
        raise ValueError("expected timestamps (N,), poses (N, 4, 4), queries (M,)")
    if not np.isfinite(ts).all() or np.any(np.diff(ts) <= 0):
        raise ValueError("timestamps must be finite and strictly increasing")
    if not np.isfinite(max_gap) or max_gap <= 0:
        raise ValueError("max_gap must be finite and positive")
    if len(ts) == 1:
        out = np.full((len(tq), 4, 4), np.nan)
        out[tq == ts[0]] = T[0]
        return out
    j = np.clip(np.searchsorted(ts, tq), 1, len(ts) - 1)
    ok = (tq >= ts[0]) & (tq <= ts[-1]) & (ts[j] - ts[j - 1] <= max_gap)
    out = np.full((len(tq), 4, 4), np.nan)
    for k in np.nonzero(ok)[0]:
        i0, i1 = j[k] - 1, j[k]; w = (tq[k] - ts[i0]) / (ts[i1] - ts[i0])
        R = Slerp([0, 1], Rotation.from_matrix(T[[i0, i1], :3, :3]))(w).as_matrix()
        out[k] = np.eye(4); out[k][:3, :3] = R; out[k][:3, 3] = (1 - w) * T[i0, :3, 3] + w * T[i1, :3, 3]
    return out


def read_pcd_xyz(buf):
    """Minimal binary PCD reader for x y z."""
    head, i = {}, 0
    while True:
        j = buf.index(b"\n", i); line = buf[i:j].decode().strip(); i = j + 1
        if line and not line.startswith("#"): k, *v = line.split(); head[k] = v
        if line.startswith("DATA"): break
    f, sz, ty = head["FIELDS"], list(map(int, head["SIZE"])), head["TYPE"]
    cn = list(map(int, head.get("COUNT", ["1"] * len(f)))); n = int(head["POINTS"][0])
    assert head["DATA"][0] == "binary", head["DATA"]
    dt = np.dtype([(nm if nm != "_" else f"_pad{q}", {"F": "f", "U": "u", "I": "i"}[t] + str(s), (c,) if c > 1 else ())
                   for q, (nm, s, t, c) in enumerate(zip(f, sz, ty, cn))])
    rec = np.frombuffer(buf, dtype=dt, count=n, offset=i)
    xyz = np.stack([rec["x"], rec["y"], rec["z"]], 1).astype(np.float32)
    return xyz[np.isfinite(xyz).all(1)]


def scans(zip_path, every=1, rmin=1.0, rmax=30.0):
    """Undistorted VILENS clouds (base frame), range-cropped. Returns [(t, xyz)], total count."""
    z = zipfile.ZipFile(zip_path); names = sorted(n for n in z.namelist() if n.endswith(".pcd"))
    out = []
    for n in names[::every]:
        m = re.search(r"cloud_(\d+)_(\d+)\.pcd$", n); assert m, n
        x = read_pcd_xyz(z.read(n)); r = np.linalg.norm(x, axis=1)
        out.append((int(m[1]) + int(m[2]) * 1e-9, x[(r > rmin) & (r < rmax)]))
    return out, len(names)


def tf(x, T): return x @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32)


def map_points(voxel=0.05, name="cc_merged-cloud-1cm.pcd"):
    """The public TLS map voxelised (cached as .npy after the first call)."""
    CACHE.mkdir(exist_ok=True); c = CACHE / f"{Path(name).stem}_v{int(voxel * 100)}cm.npy"
    if c.exists(): return np.load(c)
    import open3d as o3d
    p = D / name; buf = open(p, "rb").read(2048)
    hdr_end = buf.index(b"DATA binary\n") + len(b"DATA binary\n"); n = int(re.search(rb"POINTS (\d+)", buf)[1])
    mm = np.memmap(p, mode="r", offset=hdr_end, shape=(n,),
                   dtype=np.dtype([("i", "f4"), ("rgb", "f4"), ("x", "f4"), ("y", "f4"), ("z", "f4"), ("pad", "u1", (4,))]))
    keep = []
    for s in range(0, n, 20_000_000):
        q = mm[s:s + 20_000_000]; pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(np.stack([q["x"], q["y"], q["z"]], 1).astype(np.float64))
        keep.append(np.asarray(pc.voxel_down_sample(voxel).points))
    pc = o3d.geometry.PointCloud(); pc.points = o3d.utility.Vector3dVector(np.concatenate(keep))
    out = np.asarray(pc.voxel_down_sample(voxel).points).astype(np.float32); np.save(c, out)
    return out
