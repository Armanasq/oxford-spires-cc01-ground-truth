"""Smoke test on the real inputs, small amount, end to end. Run before any full run and after every pipeline change.
Pass criteria (S1-S7 written before the first run, 16 Dec 2026; S2b added the same day after a reviewer found the
map voxelised twice), each with a known answer from outside this code, unless marked as consistency or regression.
Warnings raised in this parent process while importing libraries are not checked; S7 checks the pipeline runs:
  S1 every input hashes to data/SHA256SUMS_*.txt (hashes recorded with the original download).
  S2 map byte accounting: file size == header + POINTS x 24 B, with POINTS = 113 996 107 and the file 2 735 906 782 B
     (Content-Length on Hugging Face).
  S2b the 5 cm evaluation map has 17 194 748 points within 0.1 % (an independent floor-grid centroid implementation
     by a blind reviewer, 16 Dec 2026; a chunked double voxelisation gave 13.9 M).
  S3 withdrawn GT: 15 789 pose rows by plain line count, quaternions unit norm.
  S4 clouds: 839 (cc01) and 583 (cc02), equal to the poses in the maintainers' vilens-slam-tum.txt (one per scan);
     first and last 3 clouds pass PCD byte accounting.
  S5 the maintainers' accepted cc02 GT places 12 evenly spaced cc02 scans on the map: median of per-scan medians < 5 cm.
     The withdrawn cc01 GT places cc01 scans > 1 m off (issue #55: "large translation and rotation").
  S6 the committed recovered file places 12 cc01 scans < 5 cm from the map (same plausibility bound as S5).
     Consistency only, not a known answer: it equals T_fix @ T_old (committed recover_gt.json) within 1 um, 1e-8 rad.
     Run the smoke test before a full run, not during one: S6 reads results/.
  S7 end to end at reduced size: recover_gt.py --every 40 and verify_fix.py --every 20 into smoke_out/ exit 0;
     no Python warning in either run except the known import-time messages listed in KNOWN_IMPORT_NOISE.
     Regression only, not a known answer: T_fix yaw within 0.1 deg of the published 59.013 deg.
usage: python smoke_test.py [--skip-e2e]"""
import hashlib, json, subprocess, sys, zipfile
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from spires_io import D, tum, interp, scans, tf, map_points, pcd_layout, read_pcd_xyz

HERE = Path(__file__).parent; fails = []
import platform, scipy, matplotlib, open3d
print(f"environment: Python {platform.python_version()}, NumPy {np.__version__}, SciPy {scipy.__version__}, "
      f"Open3D {open3d.__version__}, Matplotlib {matplotlib.__version__}", flush=True)
# emitted while importing open3d / matplotlib in some environments, before any data is read (checked 16 Dec 2026)
KNOWN_IMPORT_NOISE = ("jupyter_client/connect.py", "dash/_jupyter.py", "matplotlib/_mathtext.py")


def check(name, ok, info):
    print(f"{'PASS' if ok else 'FAIL'} {name}: {info}", flush=True)
    if not ok: fails.append(name)


# S1
bad = []
for lst in ("SHA256SUMS_small.txt", "SHA256SUMS_large.txt"):
    for ln in (D / lst).read_text().splitlines():
        h, f = ln.split()
        if not (D / f).exists(): bad.append(f"{f} missing"); continue
        s = hashlib.sha256()
        with open(D / f, "rb") as fh:
            for b in iter(lambda: fh.read(1 << 24), b""): s.update(b)
        if s.hexdigest() != h: bad.append(f"{f} hash differs")
check("S1 input hashes", not bad, bad or "all match")

# S2
p = D / "cc_merged-cloud-1cm.pcd"
with open(p, "rb") as fh: dt, off, n = pcd_layout(fh.read(4096), p.stat().st_size, p.name)
check("S2 map bytes", p.stat().st_size == 2_735_906_782 and n == 113_996_107 and dt.itemsize == 24,
      f"{p.stat().st_size} B = {off} + {n} x {dt.itemsize}")

# S3
rows = [ln for ln in (D / "cc01_gt-tum_OLD_cf9d44f.txt").read_text().splitlines() if ln.strip() and not ln.startswith("#")]
ts_old, T_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt")
check("S3 withdrawn GT rows", len(rows) == len(ts_old) == 15_789, f"{len(rows)} lines, {len(ts_old)} poses")

# S4
for seq, want in (("cc01", 839), ("cc02", 583)):
    z = zipfile.ZipFile(D / f"{seq}_undist-clouds.zip"); names = sorted(x for x in z.namelist() if x.endswith(".pcd"))
    n_slam = len(tum(D / f"{seq}_vilens-slam-tum.txt")[0])
    for nm in names[:3] + names[-3:]: read_pcd_xyz(z.read(nm), nm)  # raises on bad byte accounting
    check(f"S4 {seq} clouds", len(names) == want == n_slam, f"{len(names)} clouds, {n_slam} SLAM poses, 6 clouds byte-exact")

# S5 / S6
M = map_points(0.05); kd = cKDTree(M)
check("S2b map voxelised once", abs(len(M) - 17_194_748) <= 0.001 * 17_194_748, f"{len(M)} points at 5 cm")


def resid(zipname, ts, T, k=12):
    sc, _ = scans(D / zipname, every=1); idx = np.linspace(0, len(sc) - 1, k).astype(int)
    P = interp(ts, T, np.array([sc[i][0] for i in idx])); out = []
    for j, i in enumerate(idx):
        if not np.isfinite(P[j]).all(): continue
        x = sc[i][1][np.random.default_rng(i).choice(len(sc[i][1]), min(4000, len(sc[i][1])), replace=False)]
        out.append(np.median(kd.query(tf(x, P[j]), workers=-1)[0]))
    return float(np.median(out)), len(out)


ts2, T2 = tum(D / "cc02_gt-tum.txt")
r, k = resid("cc02_undist-clouds.zip", ts2, T2); check("S5 cc02 accepted GT on map", r < 0.05 and k >= 10, f"{r * 100:.2f} cm over {k} scans")
r, k = resid("cc01_undist-clouds.zip", ts_old, T_old); check("S5 cc01 withdrawn GT off map", r > 1.0 and k >= 10, f"{r:.2f} m over {k} scans")
R = json.loads(Path(HERE / "results" / "recover_gt.json").read_text()); T_fix = np.array(R["T_fix"])
ts_rec, T_rec = tum(HERE / "results" / "cc01_gt-tum_recovered.txt"); E = np.einsum("ij,njk->nik", T_fix, T_old)
dp = np.abs(T_rec[:, :3, 3] - E[:, :3, 3]).max(); da = Rotation.from_matrix(np.einsum("nji,njk->nik", T_rec[:, :3, :3], E[:, :3, :3])).magnitude().max()
check("S6 recovered == T_fix @ T_old", np.array_equal(ts_rec, ts_old) and dp < 1e-6 and da < 1e-8, f"max {dp:.1e} m, {da:.1e} rad")
r, k = resid("cc01_undist-clouds.zip", ts_rec, T_rec); check("S6 cc01 recovered GT on map", r < 0.05 and k >= 10, f"{r * 100:.2f} cm over {k} scans")

# S7
if "--skip-e2e" not in sys.argv:
    for cmd in (["recover_gt.py", "--every", "40", "--out", "smoke_out"], ["verify_fix.py", "--every", "20", "--out", "smoke_out"]):
        if cmd[0] == "verify_fix.py":  # verify reads the recovered file from its --out dir
            res = json.loads(Path(HERE / "smoke_out" / "recover_gt.json").read_text())
            yaw = res["T_fix_euler_zyx_deg"][0]; check("S7 smoke T_fix yaw", abs(yaw - 59.013) < 0.1, f"{yaw:.4f} deg")
        p = subprocess.run([sys.executable, "-W", "default", *cmd], cwd=HERE, capture_output=True, text=True)
        (HERE / "smoke_out").mkdir(exist_ok=True); (HERE / "smoke_out" / f"log_{cmd[0][:-3]}.txt").write_text(p.stdout + p.stderr)
        warn = [ln for ln in p.stderr.splitlines() if "Warning" in ln and not any(k in ln for k in KNOWN_IMPORT_NOISE)]
        check(f"S7 {cmd[0]}", p.returncode == 0 and not warn, f"exit {p.returncode}, warnings {warn[:3]}; tail: {p.stdout.strip().splitlines()[-1:]}")

print("SMOKE TEST", "PASS" if not fails else f"FAIL: {fails}")
sys.exit(1 if fails else 0)
