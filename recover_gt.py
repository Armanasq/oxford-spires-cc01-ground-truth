"""Step 2: recover the christ-church-01 ground truth in the public TLS-map frame, with a known-good control.

Hypothesis (from the maintainer, issue #55): the removed gt-tum.txt (rev cf9d44f) is correct up to ONE rigid transform
T_fix (old map frame -> public map frame). Then GT_new(t) = T_fix @ GT_old(t).
Refuted if any of these fail (thresholds fixed before the first run, see README):
  R1 residual: per-scan median point-to-map distance of cc01 placed by GT_new is within 1.5x of cc02's under its
     accepted GT (same scans type, same map, same code), median over scans.
  R2 rigidity: T_fix fitted on the first half of the scans and on the second half agree within 2 cm / 0.05 deg.
     Each half is registered from its own global (RANSAC) solution, not started from the full-data T_fix.
  R3 no residual drift: a per-scan ICP refinement starting at GT_new moves scans no more than it moves cc02's scans under
     the accepted GT (median correction within 1.5x).
The recovered trajectory is written only if R1-R3 all pass; otherwise the script exits with status 1.
Inputs in data/ (see README for sources and SHA256). Output: <out>/recover_gt.json, <out>/cc01_gt-tum_recovered.txt,
figs/residual_cdf.png.  usage: python recover_gt.py [--every 5] [--out results]
"""
import argparse, json, time
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from spires_io import D, tum, interp, scans, tf, map_points

ap = argparse.ArgumentParser(); ap.add_argument("--every", type=int, default=5); ap.add_argument("--out", default="results")
a = ap.parse_args()
HERE = Path(__file__).parent; OUT = HERE / a.out; FIG = OUT if a.out != "results" else HERE / "figs"; OUT.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True)
T_BASE_LIDAR = np.eye(4); T_BASE_LIDAR[:3, :3] = Rotation.from_quat([0, 0, 1, 0]).as_matrix(); T_BASE_LIDAR[2, 3] = 0.124  # sensor.yaml
t0 = time.time(); log = lambda *s: print(f"[{time.time() - t0:6.0f}s]", *s, flush=True)
o3d.utility.random.seed(0)  # RANSAC repeatable


def pcd(x): p = o3d.geometry.PointCloud(); p.points = o3d.utility.Vector3dVector(np.asarray(x, dtype=np.float64)); return p


# ---------------------------------------------------------------- inputs
log("loading")
ts2, T2 = tum(D / "cc02_gt-tum.txt"); ts1_old, T1_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt")
sc2, n2_all = scans(D / "cc02_undist-clouds.zip", a.every); log(f"cc02: {len(sc2)}/{n2_all} scans")
sc1, n1_all = scans(D / "cc01_undist-clouds.zip", a.every); log(f"cc01: {len(sc1)}/{n1_all} scans")
M05 = map_points(0.05); map05 = pcd(M05); log(f"map @5cm: {len(M05)} pts")
map30 = map05.voxel_down_sample(0.30); map30.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=1.0, max_nn=30))
map05.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30))
kd05 = cKDTree(M05)


def nn_dist(x, maxpts=4000, seed=0):
    if len(x) > maxpts: x = x[np.random.default_rng(seed).choice(len(x), maxpts, replace=False)]
    return kd05.query(x, k=1, workers=-1)[0]


def per_scan_stats(sc, Tw, frame):
    meds, fr10, used = [], [], []
    for k, ((t, x), T) in enumerate(zip(sc, Tw)):  # clouds already cropped to 1-30 m by scans()
        if not np.isfinite(T).all(): continue
        d = nn_dist(tf(x, T @ (T_BASE_LIDAR if frame == "lidar" else np.eye(4))), seed=k)
        meds.append(np.median(d)); fr10.append((d < 0.10).mean()); used.append(k)
    return np.array(meds), np.array(fr10), used


# frame hypothesis for the undistorted clouds, decided on the control (cc02): base frame vs lidar frame
Tw2 = interp(ts2, T2, np.array([t for t, _ in sc2]))
frames = {}
for fr in ("base", "lidar"):
    m, f10, _ = per_scan_stats(sc2[::4], Tw2[::4], fr); frames[fr] = dict(median_of_scan_medians_m=float(np.median(m)), inlier10=float(np.median(f10)))
    log(f"control cc02, clouds in {fr} frame: median scan residual {np.median(m):.3f} m, inliers<10cm {np.median(f10):.2f}")
FRAME = min(frames, key=lambda k: frames[k]["median_of_scan_medians_m"]); T_SC = T_BASE_LIDAR if FRAME == "lidar" else np.eye(4)
log("cloud frame chosen on control:", FRAME)

# ---------------------------------------------------------------- control and broken case
r2_med, r2_f10, _ = per_scan_stats(sc2, Tw2, FRAME)
Tw1_old = interp(ts1_old, T1_old, np.array([t for t, _ in sc1]))
r1o_med, r1o_f10, _ = per_scan_stats(sc1, Tw1_old, FRAME)
log(f"cc02 accepted GT: median {np.median(r2_med):.3f} m | cc01 OLD GT: median {np.median(r1o_med):.3f} m; cc01 scans without GT pose: {int((~np.isfinite(Tw1_old).all((1, 2))).sum())}")


# ---------------------------------------------------------------- fit T_fix: aggregate scans in the OLD frame, global + ICP
def aggregate(sc, Tw, sel, v):
    pts = [tf(sc[k][1], Tw[k] @ T_SC) for k in sorted(sel) if np.isfinite(Tw[k]).all()]
    return pcd(np.concatenate(pts)).voxel_down_sample(v)


def fit_fix(sel, sc=sc1, Tw=Tw1_old):
    src30 = aggregate(sc, Tw, sel, 0.30); src30.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=1.0, max_nn=30))
    feat = lambda p: o3d.pipelines.registration.compute_fpfh_feature(p, o3d.geometry.KDTreeSearchParamHybrid(radius=1.5, max_nn=100))
    g = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        src30, map30, feat(src30), feat(map30), True, 0.9,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9), o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(0.9)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(2_000_000, 0.9999))
    T = g.transformation; log(f"  global RANSAC fitness {g.fitness:.3f} rmse {g.inlier_rmse:.3f}")
    for v, dmax in ((0.30, 2.0), (0.30, 0.8), (0.10, 0.3), (0.05, 0.12)):
        src = src30 if v == 0.30 else aggregate(sc, Tw, sel, v)
        tgt = map30 if v == 0.30 else map05
        if not src.has_normals(): src.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=4 * v, max_nn=30))
        r = o3d.pipelines.registration.registration_icp(src, tgt, dmax, T, o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                                                        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60))
        T = r.transformation; log(f"  ICP v={v} dmax={dmax}: fitness {r.fitness:.3f} rmse {r.inlier_rmse:.4f}")
    return np.asarray(T), r, np.asarray(g.transformation)


def dT(Ta, Tb): D_ = np.linalg.inv(Ta) @ Tb; return float(np.linalg.norm(D_[:3, 3])), float(np.rad2deg(Rotation.from_matrix(D_[:3, :3]).magnitude()))


T_fix, r_all, _ = fit_fix(set(range(len(sc1))))
half = len(sc1) // 2
T_A, _, G_A = fit_fix(set(range(half))); T_B, _, G_B = fit_fix(set(range(half, len(sc1))))
R2 = dT(T_A, T_B)

Tw1_new = np.einsum("ij,njk->nik", T_fix, Tw1_old)
r1n_med, r1n_f10, used1 = per_scan_stats(sc1, Tw1_new, FRAME)
# block hold-out: each half's scans placed with the T_fix fitted on the OTHER half only (reported, not a pass rule);
# same scans, same subsample seeds as r1n_med, so the two are compared scan for scan
Tw_cross = np.concatenate([np.einsum("ij,njk->nik", T_B, Tw1_old[:half]), np.einsum("ij,njk->nik", T_A, Tw1_old[half:])])
rx_med, _, usedx = per_scan_stats(sc1, Tw_cross, FRAME); assert usedx == used1
inB = np.array(used1) >= half
# fitted control: the same global + ICP fit applied to cc02 under its accepted GT. cc01 was fitted to this map and the
# control was not, which favours cc01 in every map-based comparison; T_ctl @ GT2 removes that advantage (reported).
log("fitted control (cc02)")
T_ctl, r_ctl, _ = fit_fix(set(range(len(sc2))), sc2, Tw2)
r2f_med, r2f_f10, _ = per_scan_stats(sc2, np.einsum("ij,njk->nik", T_ctl, Tw2), FRAME)


# ---------------------------------------------------------------- R3: per-scan ICP correction from the GT pose (both sequences)
def corrections(sc, Tw, step=3):
    out = []
    for k in range(0, len(sc), step):
        T = Tw[k]
        if not np.isfinite(T).all(): continue
        s = pcd(tf(sc[k][1], T @ T_SC)).voxel_down_sample(0.05); s.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.25, max_nn=30))
        r = o3d.pipelines.registration.registration_icp(s, map05, 0.15, np.eye(4), o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                                                        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=40))
        out.append(dT(np.eye(4), np.asarray(r.transformation)))
    return np.array(out)


c2 = corrections(sc2, Tw2); c1 = corrections(sc1, Tw1_new)

res = dict(
    inputs=dict(map_points_5cm=len(M05), map_eval_voxel_m=0.05, scans_used=dict(cc01=len(sc1), cc02=len(sc2)), scans_total=dict(cc01=n1_all, cc02=n2_all),
                every=a.every, range_m=[1, 30], cloud_frame_chosen=FRAME, frame_test=frames),
    fit_scan_times_cc01=[t for t, _ in sc1],  # scans the fit saw; verify_fix.py reports the held-out rest separately
    T_fix=T_fix.tolist(), T_fix_translation_m=float(np.linalg.norm(T_fix[:3, 3])), T_fix_rotation_deg=float(np.rad2deg(Rotation.from_matrix(T_fix[:3, :3]).magnitude())),
    T_fix_euler_zyx_deg=Rotation.from_matrix(T_fix[:3, :3]).as_euler("zyx", degrees=True).tolist(),
    final_icp=dict(fitness=r_all.fitness, rmse=r_all.inlier_rmse),
    residual=dict(cc02_accepted=dict(median=float(np.median(r2_med)), p90=float(np.percentile(r2_med, 90)), inlier10=float(np.median(r2_f10))),
                  cc01_old=dict(median=float(np.median(r1o_med)), p90=float(np.percentile(r1o_med, 90)), inlier10=float(np.median(r1o_f10))),
                  cc01_recovered=dict(median=float(np.median(r1n_med)), p90=float(np.percentile(r1n_med, 90)), inlier10=float(np.median(r1n_f10)))),
    control_fitted=dict(T_ctl=T_ctl.tolist(), T_ctl_from_identity=dT(np.eye(4), T_ctl), final_icp=dict(fitness=r_ctl.fitness, rmse=r_ctl.inlier_rmse),
                        residual=dict(median=float(np.median(r2f_med)), p90=float(np.percentile(r2f_med, 90)), inlier10=float(np.median(r2f_f10))),
                        cc01_recovered_over_fitted_control=float(np.median(r1n_med) / np.median(r2f_med))),
    R2_halves=dict(dtrans_m=R2[0], drot_deg=R2[1], ransac_A_to_final_A=dT(G_A, T_A), ransac_B_to_final_B=dT(G_B, T_B),
                   T_A=T_A.tolist(), T_B=T_B.tolist(),
                   crossfit_median_m=dict(halfB_scans_with_T_A=float(np.median(rx_med[inB])), halfA_scans_with_T_B=float(np.median(rx_med[~inB])),
                                          halfB_scans_with_T_fix=float(np.median(r1n_med[inB])), halfA_scans_with_T_fix=float(np.median(r1n_med[~inB])))),
    R3_corrections=dict(cc02_median_m=float(np.median(c2[:, 0])), cc02_median_deg=float(np.median(c2[:, 1])),
                        cc01_median_m=float(np.median(c1[:, 0])), cc01_median_deg=float(np.median(c1[:, 1])),
                        cc02_p90_m=float(np.percentile(c2[:, 0], 90)), cc01_p90_m=float(np.percentile(c1[:, 0], 90))))
res["verdict"] = dict(R1=bool(np.median(r1n_med) <= 1.5 * np.median(r2_med)), R2=bool(R2[0] <= 0.02 and R2[1] <= 0.05),
                      R3=bool(np.median(c1[:, 0]) <= 1.5 * np.median(c2[:, 0])))
(OUT / "recover_gt.json").write_text(json.dumps(res, indent=1))
log(json.dumps(res["residual"]), json.dumps(res["R2_halves"]), json.dumps(res["R3_corrections"]), json.dumps(res["verdict"]))
if not all(res["verdict"].values()):
    (OUT / "cc01_gt-tum_recovered.txt").unlink(missing_ok=True)  # never leave an earlier run's file next to a refuted JSON
    log("REFUTED: at least one of R1-R3 failed; no recovered trajectory written"); raise SystemExit(1)

# recovered trajectory: every OLD pose, re-expressed in the public map frame (TUM, same timestamps as written in the old file)
stamps = [ln.split()[0] for ln in (D / "cc01_gt-tum_OLD_cf9d44f.txt").read_text().splitlines() if ln.strip() and not ln.startswith("#")]
assert len(stamps) == len(T1_old)
T1_new_all = np.einsum("ij,njk->nik", T_fix, T1_old); q = Rotation.from_matrix(T1_new_all[:, :3, :3]).as_quat()
with open(OUT / "cc01_gt-tum_recovered.txt", "w") as f:
    f.write(f"# christ-church-01 GT re-expressed in the public christ-church TLS frame: T_fix @ T_old (T_fix in recover_gt.json). UNOFFICIAL.\n")
    for s, T, qq in zip(stamps, T1_new_all, q):
        f.write(f"{s} {T[0, 3]:.9f} {T[1, 3]:.9f} {T[2, 3]:.9f} {qq[0]:.12f} {qq[1]:.12f} {qq[2]:.12f} {qq[3]:.12f}\n")

import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(6.4, 3.8), constrained_layout=True)
for v, lab, col in ((r2_med, "christ-church-02, accepted GT (control)", "#2a78d6"), (r1n_med, "christ-church-01, recovered GT", "#1baf7a"),
                    (r1o_med, "christ-church-01, removed GT (old frame)", "#eb6834")):
    s = np.sort(v); ax.plot(s, np.arange(1, len(s) + 1) / len(s), lw=2, color=col, label=lab)
ax.set_xscale("log"); ax.set_xlabel("per-scan median distance to TLS map (m)", fontsize=9); ax.set_ylabel("fraction of scans", fontsize=9)
ax.grid(True, color="#e6e6e3", lw=0.6); [ax.spines[s].set_visible(False) for s in ("top", "right")]; ax.legend(fontsize=8, frameon=False)
fig.savefig(FIG / "residual_cdf.png", dpi=160, facecolor="#fcfcfb")
log("recovered trajectory written")
