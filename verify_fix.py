"""Check of the PUBLISHED recovered trajectory (<out>/cc01_gt-tum_recovered.txt) on every scan.

It does not refit T_fix. It is NOT independent of the fit: it scores against the same map with the same
nearest-neighbour residual that T_fix was registered on, so every comparison with the raw control favours cc01;
the fitted control (cc02 given the same map fit, from recover_gt.json) removes that advantage. V1h uses only the scans
recover_gt.py did not fit, but they are interleaved with the fitted ones (0.4-4.2 s, median 1.6 s, from the nearest fitted scan), so it is a
weak hold-out; the block hold-out in recover_gt.py (R2 cross-fit) is the stronger one.
All scans are used (cc01: 839, cc02: 583) unless --every is given (smoke test only).

Pass rules (control = cc02 under its accepted GT, same map, same code). V1-V4 were fixed before the first run;
V1h and the V4 fitness gate were added on 16 Dec 2026 after a review, when the results were known, and can only
turn a pass into a fail. Added the same day as reported numbers only: the fitted control, the control's V3 curve and
V4 quarters, and the V4 quarter spread:
  V1 whole sequence: median of per-scan median point-to-map distances <= 1.5 x control, and its 95th percentile
     <= 1.5 x the control's 95th percentile.  V1h: the same rule on the held-out cc01 scans only.
  V2 no failing segment: share of scans with per-scan median > 10 cm <= control share + 1 percentage point.
  V3 timing: the time shift that minimises the median residual lies within +-10 ms (sweep -200..+200 ms).
     Resolution: 10 ms is ~1.2 cm of motion at the 1.2 m/s walking speed, below the ~3 cm residual, so a smaller
     offset cannot be detected. The control is swept the same way for comparison.
  V4 rigidity: each quarter of the sequence, registered as one block to the map from its recovered poses, needs a
     correction <= 2 cm and <= 0.05 deg, and the ICP must hold at least half the points as inliers (fitness >= 0.5).
     Reported alongside: the same on the control's quarters, raw and after the same map fit as cc01 (fitted control),
     and each sequence's quarter spread (largest difference between two quarters' correction vectors), which measures
     drift without being dominated by a constant offset. cc01 was fitted to this map and the raw control was not.
Outputs: <out>/verify.json, <out>/per_scan_residuals.csv
"""
import argparse, json, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import open3d as o3d
from spires_io import D, tum, interp, scans, tf, map_points

ap = argparse.ArgumentParser(); ap.add_argument("--out", default="results"); ap.add_argument("--every", type=int, default=1); a = ap.parse_args()
HERE = Path(__file__).parent; OUT = HERE / a.out; OUT.mkdir(exist_ok=True)
t0 = time.time(); log = lambda *s: print(f"[{time.time() - t0:6.0f}s]", *s, flush=True)
R = json.loads(Path(OUT / "recover_gt.json").read_text())
if not all(R["verdict"].values()):
    raise SystemExit(f"recover_gt.json is refuted ({R['verdict']}); refusing to score a recovered trajectory")
if R["inputs"]["cloud_frame_chosen"] != "base":
    raise SystemExit(f"recover_gt.py chose the {R['inputs']['cloud_frame_chosen']} frame; this script assumes base-frame clouds")

M = map_points(0.05); kd = cKDTree(M); log(f"map @5 cm: {len(M)} points")
sc1, n1 = scans(D / "cc01_undist-clouds.zip", a.every); sc2, n2 = scans(D / "cc02_undist-clouds.zip", a.every); log(f"scans cc01 {len(sc1)}/{n1}, cc02 {len(sc2)}/{n2}")
t1 = np.array([t for t, _ in sc1]); t2 = np.array([t for t, _ in sc2])
ts_rec, T_rec = tum(OUT / "cc01_gt-tum_recovered.txt")
ts_old, T_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt"); ts2, T2 = tum(D / "cc02_gt-tum.txt")
held = ~np.isin(t1, np.array(R["fit_scan_times_cc01"]))  # same arithmetic as in recover_gt.py, so exact equality holds


def med_dist(x, T, seed, n=4000):
    if not np.isfinite(T).all(): return np.nan, np.nan
    if len(x) > n: x = x[np.random.default_rng(seed).choice(len(x), n, replace=False)]
    d = kd.query(tf(x, T), k=1, workers=-1)[0]
    return float(np.median(d)), float((d < 0.10).mean())


def per_scan(sc, Tw): return np.array([med_dist(x, T, k) for k, ((_, x), T) in enumerate(zip(sc, Tw))])


P_rec = interp(ts_rec, T_rec, t1); P_old = interp(ts_old, T_old, t1); P2 = interp(ts2, T2, t2)
P2f = np.einsum("ij,njk->nik", np.array(R["control_fitted"]["T_ctl"]), P2)  # control given the same map fit as cc01
r_rec = per_scan(sc1, P_rec); r_old = per_scan(sc1, P_old); r2 = per_scan(sc2, P2); r2f = per_scan(sc2, P2f); log("per-scan residuals done")
ok1 = np.isfinite(r_rec[:, 0]); ok2 = np.isfinite(r2[:, 0])
med = lambda r, ok: float(np.median(r[ok, 0])); p95 = lambda r, ok: float(np.percentile(r[ok, 0], 95))
fail = lambda r, ok: float((r[ok, 0] > 0.10).mean())
V1 = dict(recovered_median_m=med(r_rec, ok1), control_median_m=med(r2, ok2), removed_median_m=med(r_old, ok1),
          recovered_p95_m=p95(r_rec, ok1), control_p95_m=p95(r2, ok2),
          recovered_inlier10_median=float(np.median(r_rec[ok1, 1])), control_inlier10_median=float(np.median(r2[ok2, 1])),
          removed_inlier10_median=float(np.median(r_old[ok1, 1])), scans_with_pose=dict(cc01=int(ok1.sum()), cc02=int(ok2.sum())),
          fitted_control_median_m=med(r2f, ok2), fitted_control_p95_m=p95(r2f, ok2))
V1["pass"] = V1["recovered_median_m"] <= 1.5 * V1["control_median_m"] and V1["recovered_p95_m"] <= 1.5 * V1["control_p95_m"]
okh = ok1 & held
if okh.sum() < 10: raise SystemExit(f"only {okh.sum()} held-out scans: run without --every, or with one coprime to recover_gt's")
V1h = dict(heldout_scans=int(okh.sum()), fitted_scans=int((ok1 & ~held).sum()), heldout_median_m=med(r_rec, okh), heldout_p95_m=p95(r_rec, okh),
           fitted_median_m=med(r_rec, ok1 & ~held))
V1h["pass"] = V1h["heldout_median_m"] <= 1.5 * V1["control_median_m"] and V1h["heldout_p95_m"] <= 1.5 * V1["control_p95_m"]
V2 = dict(recovered_share_over_10cm=fail(r_rec, ok1), control_share_over_10cm=fail(r2, ok2))
V2["pass"] = V2["recovered_share_over_10cm"] <= V2["control_share_over_10cm"] + 0.01
log("V1", V1); log("V1h", V1h); log("V2", V2)

shifts = np.r_[-0.2, -0.1, np.arange(-0.05, 0.0501, 0.005), 0.1, 0.2]


def sweep(ts, T, tt, sc):
    sel = np.arange(0, len(sc), 4); curve = []
    for s in shifts:
        Pw = interp(ts, T, tt[sel] + s)
        curve.append(float(np.nanmedian([med_dist(sc[k][1], Pw[j], k)[0] for j, k in enumerate(sel)])))
    return curve


curve = sweep(ts_rec, T_rec, t1, sc1); curve2 = sweep(ts2, T2, t2, sc2)
best = float(shifts[int(np.nanargmin(curve))])
flat = shifts[np.array(curve) <= np.nanmin(curve) + 0.0005]  # descriptive: how flat the minimum is (within 0.5 mm)
V3 = dict(shifts_s=shifts.round(4).tolist(), median_residual_m=curve, best_shift_s=best, pass_=abs(best) <= 0.010,
          shifts_within_0p5mm_of_min_s=[float(flat.min()), float(flat.max())],
          control_median_residual_m=curve2, control_best_shift_s=float(shifts[int(np.nanargmin(curve2))]))
log("V3 best shift", best, "control", V3["control_best_shift_s"])

mpc = o3d.geometry.PointCloud(); mpc.points = o3d.utility.Vector3dVector(M.astype(np.float64))
mpc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30)); log("map normals")


def quarters(sc, P, ok, tt):
    out = []
    for q, idx in enumerate(np.array_split(np.nonzero(ok)[0], 4)):
        pts = np.concatenate([tf(sc[k][1], P[k]) for k in idx[::2]]).astype(np.float64)
        s = o3d.geometry.PointCloud(); s.points = o3d.utility.Vector3dVector(pts); s = s.voxel_down_sample(0.05)
        s.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30))
        T = np.eye(4)
        for dmax in (0.3, 0.1):
            r = o3d.pipelines.registration.registration_icp(s, mpc, dmax, T, o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                                                            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
            T = np.asarray(r.transformation)
        out.append(dict(quarter=q + 1, correction_t_cm=(T[:3, 3] * 100).tolist(),
                        correction_rotvec_deg=np.rad2deg(Rotation.from_matrix(T[:3, :3]).as_rotvec()).tolist(), scans=int(len(idx)), t_start=float(tt[idx[0]] - tt[0]), t_end=float(tt[idx[-1]] - tt[0]),
                        correction_cm=float(np.linalg.norm(T[:3, 3]) * 100), correction_deg=float(np.rad2deg(Rotation.from_matrix(T[:3, :3]).magnitude())),
                        fitness=float(r.fitness), rmse_cm=float(r.inlier_rmse * 100)))
        log("V4", out[-1])
    return out


def spread_cm(qs):  # largest difference between two quarters' corrections: drift, insensitive to a constant offset
    v = np.array([x["correction_t_cm"] for x in qs]); return float(max(np.linalg.norm(a - b) for a in v for b in v))


quart = quarters(sc1, P_rec, ok1, t1); quart2 = quarters(sc2, P2, ok2, t2); quart2f = quarters(sc2, P2f, ok2, t2)
V4 = dict(quarters=quart, control_quarters=quart2, fitted_control_quarters=quart2f,
          quarter_spread_cm=dict(cc01=spread_cm(quart), control=spread_cm(quart2), fitted_control=spread_cm(quart2f)),
          pass_=all(x["correction_cm"] <= 2.0 and x["correction_deg"] <= 0.05 and x["fitness"] >= 0.5 for x in quart))

(OUT / "verify.json").write_text(json.dumps(dict(V1=V1, V1h=V1h, V2=V2, V3=V3, V4=V4, scans_total=dict(cc01=n1, cc02=n2), every=a.every, map_points_5cm=int(len(M)),
               runtime_s=round(time.time() - t0)), indent=1))
with open(OUT / "per_scan_residuals.csv", "w") as f:
    f.write("sequence,t_rel_s,median_m_recovered_or_gt,inlier10,median_m_removed_gt,heldout\n")
    for k in range(len(sc1)): f.write(f"cc01,{t1[k] - t1[0]:.3f},{r_rec[k, 0]:.4f},{r_rec[k, 1]:.3f},{r_old[k, 0]:.4f},{int(held[k])}\n")
    for k in range(len(sc2)): f.write(f"cc02,{t2[k] - t2[0]:.3f},{r2[k, 0]:.4f},{r2[k, 1]:.3f},,\n")
ok_all = all([V1["pass"], V1h["pass"], V2["pass"], V3["pass_"], V4["pass_"]])
log("PASS" if ok_all else "AT LEAST ONE TEST FAILED")
raise SystemExit(0 if ok_all else 1)
