"""Figures and video for the README and the project page (docs/). Run after verify_fix.py.
usage: python make_media.py [--audit PATH_TO_lidar-ground-truth-audit/results]"""
import argparse, json, subprocess, shutil
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from scipy.spatial import cKDTree
from spires_io import D, tum, interp, scans, tf, map_points

ap = argparse.ArgumentParser(); ap.add_argument("--audit", default=""); ap.add_argument("--no-video", action="store_true"); a = ap.parse_args()
HERE = Path(__file__).parent; FIG = HERE / "figs"; FIG.mkdir(exist_ok=True); MED = HERE / "docs" / "media"; MED.mkdir(parents=True, exist_ok=True)
V = json.loads(Path(HERE / "results" / "verify.json").read_text()); R = json.loads(Path(HERE / "results" / "recover_gt.json").read_text())
T_fix = np.array(R["T_fix"])
assert R["inputs"]["cloud_frame_chosen"] == "base", "figures assume base-frame clouds"
assert all(R["verdict"].values()), f"recover_gt.json is refuted: {R['verdict']}"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 110})
C_OLD, C_NEW, C_CTL = "#c0392b", "#1e8449", "#7f8c8d"

M = map_points(0.05); kd = cKDTree(M)
sc1, _ = scans(D / "cc01_undist-clouds.zip"); t1 = np.array([t for t, _ in sc1])
ts_rec, T_rec = tum(HERE / "results" / "cc01_gt-tum_recovered.txt"); ts_old, T_old = tum(D / "cc01_gt-tum_OLD_cf9d44f.txt")
P_rec = interp(ts_rec, T_rec, t1); P_old = interp(ts_old, T_old, t1); ok = np.isfinite(P_rec).all((1, 2)) & np.isfinite(P_old).all((1, 2))

# ---- site raster: map points in a height slab around the walking height (walls dark, open ground light)
zc = float(np.median(P_rec[ok, 2, 3])); slab = M[(M[:, 2] > zc - 1.0) & (M[:, 2] < zc + 1.5)]
xy_all = np.r_[P_rec[ok, :2, 3], P_old[ok, :2, 3]]; lo = xy_all.min(0) - 30; hi = xy_all.max(0) + 30; res = 0.10
H, xe, ye = np.histogram2d(slab[:, 0], slab[:, 1], bins=[int((hi[0] - lo[0]) / res), int((hi[1] - lo[1]) / res)], range=[[lo[0], hi[0]], [lo[1], hi[1]]])
RAST = np.log1p(H.T); RAST /= np.percentile(RAST[RAST > 0], 99); RAST = np.clip(RAST, 0, 1)
EXT = [lo[0], hi[0], lo[1], hi[1]]; GRAY = LinearSegmentedColormap.from_list("g", ["#ffffff", "#1c2833"])
DCMAP = LinearSegmentedColormap.from_list("d", [(0, "#1e8449"), (0.25, "#1e8449"), (0.5, "#f1c40f"), (1, "#c0392b")])


def sub(x, n, seed): return x if len(x) <= n else x[np.random.default_rng(seed).choice(len(x), n, replace=False)]


# ---- Figure 1: before / after on the site, with the two map frames
fig, ax = plt.subplots(1, 2, figsize=(13, 6.2), sharex=True, sharey=True)
for j, (P, title, c) in enumerate([(P_old, "Withdrawn ground truth used as published (old map frame)", C_OLD),
                                   (P_rec, "Recovered ground truth  =  T_fix · withdrawn", C_NEW)]):
    ax[j].imshow(RAST, extent=EXT, origin="lower", cmap=GRAY, interpolation="nearest")
    ks = np.nonzero(ok)[0][::6]; pts = [tf(sub(sc1[k][1], 800, k), P[k]) for k in ks]
    zs = np.concatenate([np.full(len(x), P[k][2, 3]) for k, x in zip(ks, pts)]); pts = np.concatenate(pts)
    d = kd.query(pts, workers=-1)[0]
    if j == 1:  # the caption's numbers for the remaining red points (>= 40 cm from the map) of the recovered panel
        red = d >= 0.40; kd2 = cKDTree(M[:, :2]); hn = kd2.query(pts[red, :2], distance_upper_bound=0.30, workers=-1)[0]
        (HERE / "results" / "fig1_stats.json").write_text(json.dumps(dict(points=int(len(d)), scans=int(len(ks)), red_share=float(red.mean()), red_points=int(red.sum()),
                       red_no_map_point_within_30cm_xy=float(np.isinf(hn).mean()),
                       red_more_than_1m_below_sensor=float((pts[red, 2] < zs[red] - 1.0).mean()),
                       definition="red: 3D distance to the 5 cm map >= 40 cm; xy test: no map point (any height) within 30 cm "
                                  "horizontally; sensor height: base-frame origin of the scan's pose"),
                  indent=1))
    ax[j].scatter(pts[:, 0], pts[:, 1], s=0.15, c=np.clip(d / 0.4, 0, 1), cmap=DCMAP, vmin=0, vmax=1, rasterized=True)
    ax[j].plot(P[ok, 0, 3], P[ok, 1, 3], color=c, lw=1.4)
    ax[j].set_title(title, fontsize=10.5); ax[j].set_aspect("equal"); ax[j].set_xlabel("x in the public TLS map frame (m)")
ax[0].set_ylabel("y (m)")
o = T_fix[:2, 3]; ex = T_fix[:2, 0] * 12; ey = T_fix[:2, 1] * 12
for axx in ax:
    axx.annotate("", xy=o + ex, xytext=o, arrowprops=dict(arrowstyle="->", color="#2471a3", lw=2))
    axx.annotate("", xy=o + ey, xytext=o, arrowprops=dict(arrowstyle="->", color="#2471a3", lw=2))
for axx in ax:
    axx.text(*(o + ex * 1.15), "x_old", color="#2471a3", fontsize=9, ha="center"); axx.text(*(o + ey * 1.25), "y_old", color="#2471a3", fontsize=9, ha="center")
ax[1].text(*(o + np.array([18, 22])), "origin and axes of the\nold map frame", color="#2471a3", fontsize=9)
ax[1].text(0.02, 0.02, f"T_fix: {R['T_fix_rotation_deg']:.2f}° about z, t = ({T_fix[0, 3]:.2f}, {T_fix[1, 3]:.2f}, {T_fix[2, 3]:.2f}) m\n"
           "scan points: green < 10 cm from the TLS map, red > 40 cm", transform=ax[1].transAxes, fontsize=8.5,
           bbox=dict(fc="white", ec="0.8"))
x0, y0 = P_rec[ok, :2, 3].min(0) - 25; x1, y1 = np.maximum(P_rec[ok, :2, 3].max(0), P_old[ok, :2, 3].max(0)) + 25
x0 = min(x0, P_old[ok, 0, 3].min() - 25); y0 = min(y0, P_old[ok, 1, 3].min() - 25); ax[0].set_xlim(x0, x1); ax[0].set_ylim(y0, y1)
fig.tight_layout(); fig.savefig(FIG / "fig1_before_after.png", dpi=150); plt.close(fig)

# ---- Figure 2: per-scan residual over the whole sequence (log scale)
rows = np.genfromtxt(HERE / "results" / "per_scan_residuals.csv", delimiter=",", names=True, dtype=None, encoding=None)
c1 = rows[rows["sequence"] == "cc01"]; c2 = rows[rows["sequence"] == "cc02"]
fig, ax = plt.subplots(figsize=(10, 3.6))
ax.semilogy(c1["t_rel_s"], c1["median_m_removed_gt"], ".", ms=2.5, color=C_OLD, label="christ-church-01, withdrawn GT")
ax.semilogy(c1["t_rel_s"], c1["median_m_recovered_or_gt"], ".", ms=2.5, color=C_NEW, label="christ-church-01, recovered GT")
ax.semilogy(c2["t_rel_s"], c2["median_m_recovered_or_gt"], ".", ms=2.5, color=C_CTL, label="christ-church-02, accepted GT (control)")
ax.set_xlabel("time from the first scan (s)"); ax.set_ylabel("per-scan median distance\nto the TLS map (m)")
ax.legend(loc="center right", fontsize=8.5, markerscale=4, frameon=False); ax.grid(alpha=0.25, which="both")
fig.tight_layout(); fig.savefig(FIG / "fig2_residual_vs_time.png", dpi=150); plt.close(fig)

# ---- Figure 3: CDF of per-scan residuals
fig, ax = plt.subplots(figsize=(5.6, 3.8))
for v, c, lab in [(c1["median_m_recovered_or_gt"], C_NEW, "cc01 recovered"), (c2["median_m_recovered_or_gt"], C_CTL, "cc02 accepted (control)"),
                  (c1["median_m_removed_gt"], C_OLD, "cc01 withdrawn")]:
    v = np.sort(v[np.isfinite(v)]) * 100; ax.plot(v, np.arange(1, len(v) + 1) / len(v), color=c, lw=2, label=lab)
ax.set_xscale("log"); ax.set_xlabel("per-scan median distance to the TLS map (cm)"); ax.set_ylabel("fraction of scans")
ax.legend(frameon=False, fontsize=8.5); ax.grid(alpha=0.25, which="both"); fig.tight_layout(); fig.savefig(FIG / "fig3_residual_cdf.png", dpi=150); plt.close(fig)

# ---- Figure 4: timing test and rigidity test
fig, ax = plt.subplots(1, 2, figsize=(10.5, 3.6))
s = np.array(V["V3"]["shifts_s"]) * 1000; r = np.array(V["V3"]["median_residual_m"]) * 100
ax[0].plot(s, r, "o-", color=C_NEW, ms=3); ax[0].axvspan(-10, 10, color=C_NEW, alpha=0.08)
ax[0].set_xlabel("time shift applied to the recovered GT (ms)"); ax[0].set_ylabel("median residual (cm)"); ax[0].set_title("V3: timing", fontsize=10)
q = V["V4"]["quarters"]; xs = np.arange(len(q))
ax[1].bar(xs - 0.2, [x["correction_cm"] for x in q], 0.4, color=C_NEW, label="translation (cm)")
ax2 = ax[1].twinx(); ax2.bar(xs + 0.2, [x["correction_deg"] for x in q], 0.4, color="#2471a3", label="rotation (deg)")
ax[1].axhline(2.0, color=C_NEW, ls="--", lw=1); ax2.axhline(0.05, color="#2471a3", ls=":", lw=1)
ax[1].set_ylim(0, 2.4); ax2.set_ylim(0, 0.06); ax2.spines["right"].set_visible(True)
ax[1].set_xticks(xs, [f"Q{x['quarter']}" for x in q]); ax[1].set_ylabel("correction (cm)"); ax2.set_ylabel("correction (deg)")
ax[1].set_title("V4: rigidity, correction each quarter needs (dashed: pass limits)", fontsize=10)
h1, l1 = ax[1].get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels(); ax[1].legend(h1 + h2, l1 + l2, frameon=False, fontsize=8.5, loc="upper left")
fig.tight_layout(); fig.savefig(FIG / "fig4_timing_rigidity.png", dpi=150); plt.close(fig)

# ---- Figure 5: independent per-scan audit (lidar-ground-truth-audit)
if a.audit:
    S = {k: json.loads(Path(Path(a.audit) / f"summary_{k}.json").read_text()) for k in ("cc01", "cc02", "kb02")}
    lab = {"cc01": "christ-church-01\nrecovered", "cc02": "christ-church-02\nofficial", "kb02": "keble-college-02\nofficial"}
    fig, ax = plt.subplots(1, 2, figsize=(9.5, 3.4))
    ks = list(S); col = [C_NEW, C_CTL, C_CTL]
    ax[0].bar(range(3), [S[k]["prereg"]["median_d_cm"] for k in ks], color=col); ax[0].set_xticks(range(3), [lab[k] for k in ks], fontsize=8.5)
    ax[0].set_ylabel("median distance of the released pose\nfrom its own map-registration optimum (cm)", fontsize=8.5)
    ax[1].bar(range(3), [100 * S[k]["prereg"]["frac_holdout_better_mine"] for k in ks], color=col); ax[1].set_xticks(range(3), [lab[k] for k in ks], fontsize=8.5)
    ax[1].set_ylim(80, 100); ax[1].set_ylabel("% scans where the audit pose fits\nheld-out points better", fontsize=8.5)
    fig.tight_layout(); fig.savefig(FIG / "fig5_audit.png", dpi=150); plt.close(fig)

if a.no_video:
    [shutil.copy(f, MED / f.name) for f in FIG.glob("fig*.png")]; raise SystemExit(0)
# ---- Video: follow-cam, withdrawn (left) vs recovered (right); every 2nd scan, 12 fps
FR = HERE / "cache" / "frames"; shutil.rmtree(FR, ignore_errors=True); FR.mkdir(parents=True)
idx = np.nonzero(ok)[0][::2]; W = 22.0
res_old = dict(zip(c1["t_rel_s"].round(3), c1["median_m_removed_gt"])); res_new = dict(zip(c1["t_rel_s"].round(3), c1["median_m_recovered_or_gt"]))


def frame(i):
    k = idx[i]; fig, ax = plt.subplots(1, 2, figsize=(19.2, 10.8), dpi=100)
    for j, (P, title, c) in enumerate([(P_old, "Withdrawn ground truth (old map frame)", C_OLD), (P_rec, "Recovered ground truth (T_fix applied)", C_NEW)]):
        p = P[k, :2, 3]; axx = ax[j]
        axx.imshow(RAST, extent=EXT, origin="lower", cmap=GRAY, interpolation="nearest")
        trail = P[idx[: i + 1], :2, 3]; axx.plot(trail[:, 0], trail[:, 1], color=c, lw=2)
        pts = tf(sub(sc1[k][1], 6000, k), P[k]); d = kd.query(pts, workers=1)[0]
        axx.scatter(pts[:, 0], pts[:, 1], s=2, c=np.clip(d / 0.4, 0, 1), cmap=DCMAP, vmin=0, vmax=1)
        axx.plot(*p, "o", color=c, ms=9, mec="white", mew=1.5)
        axx.set_xlim(p[0] - W, p[0] + W); axx.set_ylim(p[1] - W * 1.05, p[1] + W * 1.05); axx.set_aspect("equal"); axx.set_xticks([]); axx.set_yticks([])
        rr = (res_old if j == 0 else res_new).get(round(t1[k] - t1[0], 3), np.nan)
        axx.set_title(f"{title}\nmedian scan-to-map distance {rr * 100:.1f} cm", fontsize=17, color=c)
    fig.suptitle(f"Oxford Spires, 2024-03-18-christ-church-01   t = {t1[k] - t1[0]:5.1f} s   "
                 "(scan points coloured by distance to the TLS map: green < 10 cm, red > 40 cm)", fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.925)); fig.savefig(FR / f"f{i:05d}.png"); plt.close(fig)


with Pool(24) as pool: pool.map(frame, range(len(idx)))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "12", "-i", str(FR / "f%05d.png"), "-vf", "scale=1920:-2",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26", "-movflags", "+faststart", str(MED / "cc01_withdrawn_vs_recovered.mp4")], check=True)
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(MED / "cc01_withdrawn_vs_recovered.mp4"), "-vf", "fps=6,scale=720:-2",
                "-t", "12", str(MED / "preview.gif")], check=True)
for f in FIG.glob("fig*.png"): shutil.copy(f, MED / f.name)
print("frames", len(idx), "video", (MED / "cc01_withdrawn_vs_recovered.mp4").stat().st_size // 1024, "KB")
