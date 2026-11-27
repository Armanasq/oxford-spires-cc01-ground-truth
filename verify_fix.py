"""Independent check of the PUBLISHED recovered trajectory (results/cc01_gt-tum_recovered.txt).

It does not refit T_fix and does not use recover_gt.py. It asks whether the file a user downloads places every LiDAR
scan of christ-church-01 on the public TLS map as well as the accepted ground truth of christ-church-02 places its scans.
All scans are used (cc01: 839, cc02: 583), not every 5th.

Pass rules, fixed before running (control = cc02 under its accepted GT, same map, same code):
  V1 whole sequence: median of per-scan median point-to-map distances <= 1.5 x control, and its 95th percentile
     <= 1.5 x the control's 95th percentile.
  V2 no failing segment: share of scans with per-scan median > 10 cm <= control share + 1 percentage point.
  V3 timing: the time shift that minimises the median residual lies within +-10 ms (sweep -200..+200 ms).
     A timestamp error would put the minimum elsewhere.
  V4 rigidity: each quarter of the sequence, registered as one block to the map from its recovered poses, needs a
     correction <= 2 cm and <= 0.05 deg. A non-rigid difference between the old and the public map, or drift in the old
     GT, would give quarters different corrections.
Outputs: results/verify.json, results/per_scan_residuals.csv
"""
import json, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import open3d as o3d
from spires_io import D, tum, interp, scans, tf, map_points

HERE = Path(__file__).parent; OUT = HERE / "results"; OUT.mkdir(exist_ok=True)
t0 = time.time(); log = lambda *s: print(f"[{time.time() - t0:6.0f}s]", *s, flush=True)

M = map_points(0.05); kd = cKDTree(M); log(f"map @5 cm: {len(M)} points")
sc1, n1 = scans(D / "cc01_undist-clouds.zip"); sc2, n2 = scans(D / "cc02_undist-clouds.zip"); log(f"scans cc01 {n1}, cc02 {n2}")
t1 = np.array([t for t, _ in sc1]); t2 = np.array([t for t, _ in sc2])
ts_rec, T_rec = tum(HERE / "results" / "cc01_gt-tum_recovered.txt")
ts_old, T_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt"); ts2, T2 = tum(D / "cc02_gt-tum.txt")


def med_dist(x, T, seed, n=4000):
    if not np.isfinite(T).all(): return np.nan, np.nan
    if len(x) > n: x = x[np.random.default_rng(seed).choice(len(x), n, replace=False)]
    d = kd.query(tf(x, T), k=1, workers=-1)[0]
    return float(np.median(d)), float((d < 0.10).mean())


def per_scan(sc, Tw): return np.array([med_dist(x, T, k) for k, ((_, x), T) in enumerate(zip(sc, Tw))])


P_rec = interp(ts_rec, T_rec, t1); P_old = interp(ts_old, T_old, t1); P2 = interp(ts2, T2, t2)
r_rec = per_scan(sc1, P_rec); r_old = per_scan(sc1, P_old); r2 = per_scan(sc2, P2); log("per-scan residuals done")
ok1 = np.isfinite(r_rec[:, 0]); ok2 = np.isfinite(r2[:, 0])
med = lambda r, ok: float(np.median(r[ok, 0])); p95 = lambda r, ok: float(np.percentile(r[ok, 0], 95))
fail = lambda r, ok: float((r[ok, 0] > 0.10).mean())
V1 = dict(recovered_median_m=med(r_rec, ok1), control_median_m=med(r2, ok2), removed_median_m=med(r_old, ok1),
          recovered_p95_m=p95(r_rec, ok1), control_p95_m=p95(r2, ok2),
          recovered_inlier10_median=float(np.median(r_rec[ok1, 1])), control_inlier10_median=float(np.median(r2[ok2, 1])),
          removed_inlier10_median=float(np.median(r_old[ok1, 1])), scans_with_pose=dict(cc01=int(ok1.sum()), cc02=int(ok2.sum())))
V1["pass"] = V1["recovered_median_m"] <= 1.5 * V1["control_median_m"] and V1["recovered_p95_m"] <= 1.5 * V1["control_p95_m"]
V2 = dict(recovered_share_over_10cm=fail(r_rec, ok1), control_share_over_10cm=fail(r2, ok2))
V2["pass"] = V2["recovered_share_over_10cm"] <= V2["control_share_over_10cm"] + 0.01
log("V1", V1); log("V2", V2)

shifts = np.r_[-0.2, -0.1, np.arange(-0.05, 0.0501, 0.005), 0.1, 0.2]; sel = np.arange(0, len(sc1), 4); curve = []
for s in shifts:
    Pw = interp(ts_rec, T_rec, t1[sel] + s)
    curve.append(float(np.nanmedian([med_dist(sc1[k][1], Pw[j], k)[0] for j, k in enumerate(sel)])))
best = float(shifts[int(np.nanargmin(curve))])
V3 = dict(shifts_s=shifts.round(4).tolist(), median_residual_m=curve, best_shift_s=best, pass_=abs(best) <= 0.010)
log("V3 best shift", best)

mpc = o3d.geometry.PointCloud(); mpc.points = o3d.utility.Vector3dVector(M.astype(np.float64))
mpc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30)); log("map normals")
quart = []
for q, idx in enumerate(np.array_split(np.nonzero(ok1)[0], 4)):
    pts = np.concatenate([tf(sc1[k][1], P_rec[k]) for k in idx[::2]]).astype(np.float64)
    s = o3d.geometry.PointCloud(); s.points = o3d.utility.Vector3dVector(pts); s = s.voxel_down_sample(0.05)
    s.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30))
    T = np.eye(4)
    for dmax in (0.3, 0.1):
        r = o3d.pipelines.registration.registration_icp(s, mpc, dmax, T, o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                                                        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        T = np.asarray(r.transformation)
    quart.append(dict(quarter=q + 1, scans=int(len(idx)), t_start=float(t1[idx[0]] - t1[0]), t_end=float(t1[idx[-1]] - t1[0]),
                      correction_cm=float(np.linalg.norm(T[:3, 3]) * 100), correction_deg=float(np.rad2deg(Rotation.from_matrix(T[:3, :3]).magnitude())),
                      fitness=float(r.fitness), rmse_cm=float(r.inlier_rmse * 100)))
    log("V4", quart[-1])
V4 = dict(quarters=quart, pass_=all(x["correction_cm"] <= 2.0 and x["correction_deg"] <= 0.05 for x in quart))

json.dump(dict(V1=V1, V2=V2, V3=V3, V4=V4, scans_total=dict(cc01=n1, cc02=n2), map_points_5cm=int(len(M)),
               runtime_s=round(time.time() - t0)), open(OUT / "verify.json", "w"), indent=1)
with open(OUT / "per_scan_residuals.csv", "w") as f:
    f.write("sequence,t_rel_s,median_m_recovered_or_gt,inlier10,median_m_removed_gt\n")
    for k in range(len(sc1)): f.write(f"cc01,{t1[k] - t1[0]:.3f},{r_rec[k, 0]:.4f},{r_rec[k, 1]:.3f},{r_old[k, 0]:.4f}\n")
    for k in range(len(sc2)): f.write(f"cc02,{t2[k] - t2[0]:.3f},{r2[k, 0]:.4f},{r2[k, 1]:.3f},\n")
log("PASS" if all([V1["pass"], V2["pass"], V3["pass_"], V4["pass_"]]) else "AT LEAST ONE TEST FAILED")
