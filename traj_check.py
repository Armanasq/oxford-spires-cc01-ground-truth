"""Step 1 (trajectories only): is the removed christ-church-01 GT internally consistent, i.e. plausibly correct up to one
rigid transform? Compares SE(3)-aligned ATE of the released VILENS-SLAM and HBA trajectories against
  cc01: the OLD gt-tum.txt (revision cf9d44f, removed in 5db07d0)   cc02: the current, accepted gt-tum.txt (control)
Rigid alignment leaves ATE unchanged under any world-frame offset, so a small ATE says only that the old GT has the same
*shape* as an independent-looking estimate; it says nothing about the offset itself (step 2 does that against the TLS map).
It cannot rank GT accuracy: the two sequences differ in path and coverage, and if the GT was initialised from or refined
against the SLAM trajectory, agreement partly reflects shared provenance.
The GT is interpolated at each estimate time (spires_io.interp: no extrapolation, no interval longer than 60 ms), the
same rule for both sequences.
usage: python traj_check.py   (reads data/, writes results/traj_check.json)"""
import json
from pathlib import Path
import numpy as np
from spires_io import D, tum, interp

OUT = Path(__file__).parent / "results"


def umeyama_se3(X, Y):  # R, t minimising |R X + t - Y|
    if len(X) < 3: raise ValueError(f"need >= 3 matched poses for a rigid fit, got {len(X)}")
    mx, my = X.mean(0), Y.mean(0); U, _, Vt = np.linalg.svd((Y - my).T @ (X - mx))
    S = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]); R = U @ S @ Vt
    return R, my - R @ mx


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True); res = {}
    for seq, gt in (("cc01", "cc01_gt-tum_OLD_cf9d44f.txt"), ("cc02", "cc02_gt-tum.txt")):
        tg, Tg = tum(D / gt); pg = Tg[:, :3, 3]
        res[seq] = dict(gt_file=gt, gt_poses=len(tg), gt_rate_hz=float(1 / np.median(np.diff(tg))), gt_duration_s=float(tg[-1] - tg[0]),
                        gt_path_m=float(np.linalg.norm(np.diff(pg, axis=0), axis=1).sum()))
        for est in ("vilens-slam", "hba"):
            te, Te = tum(D / f"{seq}_{est}-tum.txt")
            Pg = interp(tg, Tg, te); ok = np.isfinite(Pg).all((1, 2))
            R, t = umeyama_se3(Te[ok, :3, 3], Pg[ok, :3, 3]); e = np.linalg.norm(Te[ok, :3, 3] @ R.T + t - Pg[ok, :3, 3], axis=1)
            res[seq][est] = dict(n_matched=int(ok.sum()), n_est=int(len(te)), outside_gt_or_in_gap=int((~ok).sum()),
                                 ate_rmse_m=float(np.sqrt((e ** 2).mean())), ate_median_m=float(np.median(e)), ate_max_m=float(e.max()),
                                 align_yaw_deg=float(np.rad2deg(np.arctan2(R[1, 0], R[0, 0]))), align_t_m=t.tolist())
    (OUT / "traj_check.json").write_text(json.dumps(res, indent=1))
    for s, r in res.items():
        print(f"{s}: GT {r['gt_poses']} poses, {r['gt_rate_hz']:.1f} Hz, {r['gt_duration_s']:.0f} s, {r['gt_path_m']:.0f} m")
        for est in ("vilens-slam", "hba"):
            x = r[est]; print(f"   {est:11s} matched {x['n_matched']}/{x['n_est']}  ATE rmse {x['ate_rmse_m']:.3f} m  median {x['ate_median_m']:.3f}  max {x['ate_max_m']:.3f}")
