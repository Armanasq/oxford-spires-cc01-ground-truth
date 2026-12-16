"""Figures for INVESTIGATION.md that the pipeline does not make. Run after verify_fix.py.
  inv1_error.png        the accepted christ-church-02 GT and the withdrawn christ-church-01 GT, each used as published,
                        scans on the public TLS map, and the base-frame height of both over time
  inv2_timing_quarters  V3 timing curves and V4 per-quarter correction vectors for cc01, the control and the fitted control
Checks (written before the first run, 16 Dec 2026). The script exits 1 if one fails:
  F1 the plotted cc02 scans sit 2.82 +- 0.3 cm from the map (median of per-scan medians); 2.82 cm is a blind reviewer's
     independent recomputation over all cc02 scans on the one-pass 5 cm map (16 Dec 2026). Known answer
  F2 the plotted withdrawn cc01 scans sit more than 1 m from the map (issue #55: "large translation and rotation")
  F3 the withdrawn file has 15 789 poses (plain line count, smoke test S3), at least 1 000 recovered poses lie within
     0.5 m (xy) of a cc02 GT pose, and at those poses the median of z(recovered) - z(cc02) is within 5 cm of zero.
     The cc02 heights come from the maintainers' accepted file, T_fix only from the map fit, so this cross-checks
     T_fix's vertical part against an independent source. 5 cm is the voxel size of the map the last ICP stage uses.
     History: the first version compared whole-sequence medians, cc02 minus withdrawn, against T_fix's vertical
     translation 4.888 m +- 0.3 m. It failed on 16 Dec 2026 (5.551 m) because 82 % of cc01 poses are more than 0.5 m
     from the cc02 path, on other ground. Arman ruled the same day to replace it with this version. The replacement
     was written after the -0.9 cm same-place median was known, so it is not a blind test
  F4 the plotted V3 minima and V4 quarter spreads equal results/verify.json. Consistency only
Also writes results/investigation_numbers.json: numbers quoted in INVESTIGATION.md that no other script writes
usage: python investigation_figs.py"""
import json, sys
from pathlib import Path
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from scipy.spatial import cKDTree
from spires_io import D, tum, interp, scans, tf, map_points

HERE = Path(__file__).parent; FIG = HERE / "figs"
V = json.loads((HERE / "results" / "verify.json").read_text()); R = json.loads((HERE / "results" / "recover_gt.json").read_text())
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
C_OLD, C_NEW, C_CTL, C_FIT = "#c0392b", "#1e8449", "#7f8c8d", "#2471a3"
DCMAP = LinearSegmentedColormap.from_list("d", [(0, "#1e8449"), (0.25, "#1e8449"), (0.5, "#f1c40f"), (1, "#c0392b")])
GRAY = LinearSegmentedColormap.from_list("g", ["#ffffff", "#1c2833"])
fails = []


def check(name, ok, info):
    print(f"{'PASS' if ok else 'FAIL'} {name}: {info}", flush=True)
    if not ok: fails.append(name)


M = map_points(0.05); kd = cKDTree(M)
sc1, _ = scans(D / "cc01_undist-clouds.zip"); sc2, _ = scans(D / "cc02_undist-clouds.zip")
t1 = np.array([t for t, _ in sc1]); t2 = np.array([t for t, _ in sc2])
ts_old, T_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt"); ts2, T2 = tum(D / "cc02_gt-tum.txt")
P_old = interp(ts_old, T_old, t1); P2 = interp(ts2, T2, t2)

# ---- inv1: both files used as published, on the public map
ok_old = np.isfinite(P_old).all((1, 2)); ok2 = np.isfinite(P2).all((1, 2))
xy = np.r_[P_old[ok_old, :2, 3], P2[ok2, :2, 3]]; lo = xy.min(0) - 25; hi = xy.max(0) + 25; res = 0.10
zc = float(np.median(P2[ok2, 2, 3])); slab = M[(M[:, 2] > zc - 1.0) & (M[:, 2] < zc + 1.5)]
H, _, _ = np.histogram2d(slab[:, 0], slab[:, 1], bins=[int((hi[0] - lo[0]) / res), int((hi[1] - lo[1]) / res)], range=[[lo[0], hi[0]], [lo[1], hi[1]]])
RAST = np.log1p(H.T); RAST = np.clip(RAST / np.percentile(RAST[RAST > 0], 99), 0, 1)

fig = plt.figure(figsize=(14, 9.2)); gs = fig.add_gridspec(2, 2, height_ratios=[3.2, 1])
ax = [fig.add_subplot(gs[0, 0])]; ax.append(fig.add_subplot(gs[0, 1], sharex=ax[0], sharey=ax[0])); axz = fig.add_subplot(gs[1, :])
meds = {}
for j, (sc, P, ok, title, c, key) in enumerate([(sc2, P2, ok2, "christ-church-02, accepted GT (control)", C_CTL, "cc02"),
                                                 (sc1, P_old, ok_old, "christ-church-01, withdrawn GT", C_OLD, "cc01_old")]):
    ax[j].imshow(RAST, extent=[lo[0], hi[0], lo[1], hi[1]], origin="lower", cmap=GRAY, interpolation="nearest")
    ks = np.nonzero(ok)[0][::6]; pts, m = [], []
    for k in ks:
        x = sc[k][1]; x = x if len(x) <= 800 else x[np.random.default_rng(k).choice(len(x), 800, replace=False)]
        p = tf(x, P[k]); d = kd.query(p, workers=-1)[0]; pts.append((p, d)); m.append(np.median(d))
    meds[key] = float(np.median(m)); p = np.concatenate([a for a, _ in pts]); d = np.concatenate([b for _, b in pts])
    ax[j].scatter(p[:, 0], p[:, 1], s=0.15, c=np.clip(d / 0.4, 0, 1), cmap=DCMAP, vmin=0, vmax=1, rasterized=True)
    ax[j].plot(P[ok, 0, 3], P[ok, 1, 3], color=c, lw=1.4); ax[j].plot(*P[ok][0, :2, 3], "o", color=c, ms=8, mec="white")
    ax[j].set_title(f"{title}\nmedian scan-to-map distance {meds[key] * 100:.1f} cm" if meds[key] < 1 else
                    f"{title}\nmedian scan-to-map distance {meds[key]:.2f} m", fontsize=10.5)
    ax[j].set_aspect("equal"); ax[j].set_xlabel("x in the public TLS map frame (m)")
ax[0].set_ylabel("y (m)")
ax[1].text(0.02, 0.02, "scan points: green < 10 cm from the TLS map, red > 40 cm\ndot: first pose", transform=ax[1].transAxes, fontsize=8.5, bbox=dict(fc="white", ec="0.8"))
axz.plot(ts2 - ts2[0], T2[:, 2, 3], color=C_CTL, lw=1.2, label="christ-church-02, accepted GT")
axz.plot(ts_old - ts_old[0], T_old[:, 2, 3], color=C_OLD, lw=1.2, label="christ-church-01, withdrawn GT")
axz.set_xlabel("time from the first pose (s)"); axz.set_ylabel("z of the base frame (m)"); axz.legend(frameon=False, fontsize=8.5, loc="center right")
fig.tight_layout(); fig.savefig(FIG / "inv1_error.png", dpi=130); plt.close(fig)
check("F1 cc02 on map", abs(meds["cc02"] - 0.0282) <= 0.003, f"{meds['cc02'] * 100:.2f} cm over {len(np.nonzero(ok2)[0][::6])} scans")
check("F2 cc01 withdrawn off map", meds["cc01_old"] > 1.0, f"{meds['cc01_old']:.2f} m")
n_lines = sum(1 for ln in (D / "cc01_gt-tum_OLD_cf9d44f.txt").read_text().splitlines() if ln.strip() and not ln.startswith("#"))
ts_r, T_r = tum(HERE / "results" / "cc01_gt-tum_recovered.txt")
dn, inn = cKDTree(T2[:, :2, 3]).query(T_r[:, :2, 3]); near = dn < 0.5; dzp = T_r[near, 2, 3] - T2[inn[near], 2, 3]
check("F3 same-place heights", len(T_old) == n_lines == 15789 and near.sum() >= 1000 and abs(np.median(dzp)) <= 0.05,
      f"{len(T_old)} poses, {n_lines} lines; {near.sum()} poses within 0.5 m of the cc02 path, "
      f"median z(recovered) - z(cc02) {np.median(dzp) * 100:+.2f} cm")

# ---- inv2: timing curves and per-quarter correction vectors
fig, ax = plt.subplots(1, 2, figsize=(12, 3.9), gridspec_kw=dict(width_ratios=[1, 1.35]))
s = np.array(V["V3"]["shifts_s"]) * 1000
for key, c, lab in (("median_residual_m", C_NEW, "christ-church-01, recovered"), ("control_median_residual_m", C_CTL, "christ-church-02, accepted (control)")):
    r = np.array(V["V3"][key]) * 100; ax[0].plot(s, r, "o-", color=c, ms=3, label=lab); ax[0].plot(s[np.argmin(r)], r.min(), "o", color=c, ms=8, mfc="none")
ax[0].axvspan(-10, 10, color=C_NEW, alpha=0.08); ax[0].set_xlim(-60, 60); ax[0].set_ylim(2.6, 5.2)
ax[0].set_xlabel("time shift applied to the GT (ms)"); ax[0].set_ylabel("median scan-to-map distance (cm)")
ax[0].set_title("V3: residual against time shift (circle: minimum)", fontsize=10); ax[0].legend(frameon=False, fontsize=8.5)
groups = (("quarters", C_NEW, "cc01 recovered"), ("control_quarters", C_CTL, "cc02 control"), ("fitted_control_quarters", C_FIT, "cc02 fitted control"))
w = 0.26
for i, axis in enumerate("xyz"):
    for g, (key, c, lab) in enumerate(groups):
        v = [q["correction_t_cm"][i] for q in V["V4"][key]]
        ax[1].bar(np.arange(4) + 5 * i + (g - 1) * w, v, w, color=c, label=lab if i == 0 else None)
    ax[1].text(5 * i + 1.5, 1.45, f"{axis}", ha="center", fontsize=11)
ax[1].axhline(0, color="0.3", lw=0.8); ax[1].set_ylim(-1.1, 1.6)
ax[1].set_xticks([q + 5 * i for i in range(3) for q in range(4)], [f"Q{q + 1}" for _ in range(3) for q in range(4)], fontsize=8)
ax[1].set_ylabel("correction (cm)"); ax[1].set_title("V4: translation each quarter needs to fit the map best, per axis", fontsize=10)
ax[1].legend(frameon=False, fontsize=8.5, loc="lower right")
fig.tight_layout(); fig.savefig(FIG / "inv2_timing_quarters.png", dpi=140); plt.close(fig)
best = float(s[np.argmin(V["V3"]["median_residual_m"])] / 1000); best2 = float(s[np.argmin(V["V3"]["control_median_residual_m"])] / 1000)


def spread(qs): v = np.array([q["correction_t_cm"] for q in qs]); return max(np.linalg.norm(a - b) for a in v for b in v)


sp = {k: spread(V["V4"][q]) for k, q in (("cc01", "quarters"), ("control", "control_quarters"), ("fitted_control", "fitted_control_quarters"))}
check("F4 plotted values", abs(best - V["V3"]["best_shift_s"]) < 1e-9 and abs(best2 - V["V3"]["control_best_shift_s"]) < 1e-9
      and all(abs(sp[k] - V["V4"]["quarter_spread_cm"][k]) < 1e-9 for k in sp), f"V3 minima {best * 1000:+.0f} / {best2 * 1000:+.0f} ms, spreads {sp}")
# ---- numbers quoted in INVESTIGATION.md that no other script writes
Tf = np.array(R["T_fix"])


def stamp_match(ts, tq):  # exact sample at the scan time, and no sample within 0.5 ms
    d = np.abs(ts[np.clip(np.searchsorted(ts, tq), 0, len(ts) - 1)] - tq)
    d = np.minimum(d, np.abs(ts[np.clip(np.searchsorted(ts, tq) - 1, 0, len(ts) - 1)] - tq))
    return int((d == 0).sum()), int((d > 0.0005).sum())


c = np.linalg.solve(np.eye(2) - Tf[:2, :2], Tf[:2, 3]); p = T_old[:, :3, 3]; disp = np.linalg.norm(p @ Tf[:3, :3].T + Tf[:3, 3] - p, axis=1)
N = dict(scan_stamps=dict(cc01=dict(zip(("exact_sample", "none_within_0p5ms"), stamp_match(ts_old, t1)), scans=len(t1)),
                          cc02=dict(zip(("exact_sample", "none_within_0p5ms"), stamp_match(ts2, t2)), scans=len(t2))),
         fixed_point_xy_m=c.tolist(), two_sin_half_yaw=float(2 * np.sin(np.deg2rad(R["T_fix_rotation_deg"]) / 2)),
         pose_displacement_m=dict(min=float(disp.min()), median=float(np.median(disp)), max=float(disp.max())),
         start_offset_to_cc02_m=float(np.linalg.norm(T_r[0, :3, 3] - T2[0, :3, 3])),
         heights=dict(cc01_poses_beyond_0p5m_of_cc02_path=float(1 - near.mean()), median_z_recovered_near=float(np.median(T_r[near, 2, 3])),
                      median_z_recovered_elsewhere=float(np.median(T_r[~near, 2, 3])), same_place_dz_median_m=float(np.median(dzp)),
                      same_place_dz_p5_p95_m=np.percentile(dzp, [5, 95]).tolist(), start_z_difference_m=float(T2[0, 2, 3] - T_old[0, 2, 3])),
         quarter_durations_s={k: [round(q["t_end"] - q["t_start"], 1) for q in V["V4"][k]] for k in ("quarters", "control_quarters")})
(HERE / "results" / "investigation_numbers.json").write_text(json.dumps(N, indent=1)); print(json.dumps(N))
print("FIGURES PASS" if not fails else f"FIGURES FAIL: {fails}"); sys.exit(1 if fails else 0)
