# Recovering the christ-church-01 ground truth of the Oxford Spires dataset

**Live page with the video and figures: https://armanasq.github.io/oxford-spires-cc01-ground-truth/**

[![LiDAR scans placed by the withdrawn (left) and the recovered (right) ground truth](docs/media/preview.gif)](https://armanasq.github.io/oxford-spires-cc01-ground-truth/media/cc01_withdrawn_vs_recovered.mp4)

*Every scan of the sequence placed on the public terrestrial-laser-scanner (TLS) map, by the withdrawn ground truth (left)
and by the recovered one (right). Points are green when they lie within 10 cm of the map and red beyond 40 cm. Click for
the full 35 s video.*

## The problem

The [Oxford Spires dataset](https://github.com/ori-drs/oxford_spires_dataset) gives every LiDAR sequence a
ground-truth trajectory obtained by registering each scan to a TLS map. In
[issue #55](https://github.com/ori-drs/oxford_spires_dataset/issues/55) (opened 26 Aug 2025), a user reported that the
ground truth of `2024-03-18-christ-church-01` was "displaced by a large translation and rotation with respect to the GT
map", while every other Christ Church sequence was aligned. On 9 May 2026 the maintainers removed the file:

> "it was generated with an old version of the ground truth map which is a different coordinate frame than the public one
> [...] This will be updated later after I implement a new ground truth pipeline."

Until that pipeline exists, christ-church-01 has no usable ground truth. The recording is 794 s and 925 m long.

## What the cause is

The maintainers' explanation predicts something testable: if only the map frame changed, the withdrawn trajectory is
correct up to **one rigid transform** `T_fix` from the old map frame to the public one. A timestamp error, drift in the old
ground truth, or a non-rigid difference between the two maps would each break that prediction in a different way, so I
tested each of them.

| possible cause | what it would produce | observed |
|---|---|---|
| frame change only (maintainers' explanation) | one rigid `T_fix` fits the whole sequence; after it, scans sit on the map as well as in an accepted sequence | **yes**: residual 3.16 cm vs 2.98 cm in the control (V1) |
| frame change between two levelled surveys | `T_fix` is a rotation about the vertical axis plus a translation | **yes**: yaw 59.013°, roll and pitch < 0.04°, t = (−24.54, 19.90, 4.89) m |
| drift in the old ground truth | different corrections for different parts of the sequence | **no**: each quarter needs 0.3–0.7 cm and < 0.015° (V4) |
| non-rigid change between the old and new map | the same | **no** (V4) |
| timestamp offset | residual minimised at a non-zero time shift | **no**: minimum at +5 ms, inside ±10 ms (V3) |
| trajectory itself wrong | disagreement with the released SLAM trajectory | **no**: 5.9 cm ATE against VILENS-SLAM after SE(3) alignment; the accepted christ-church-02 ground truth gives 17.3 cm |

So the trajectory was right and was only expressed in the wrong frame. A levelled rotation of 59° plus a 32 m offset
is what you would expect if the two TLS registrations used a different reference scan station as their origin.

![before and after](figs/fig1_before_after.png)

*Scans from the whole sequence, every 6th one, on a height slice of the TLS map. Left: placed by the withdrawn file, so
the courtyard appears rotated and shifted. Right: after `T_fix`. The remaining red points on the right (2.6 % of points)
are not pose errors: 93 % of them have no map surface within 30 cm horizontally, and most lie more than 1 m below the
sensor. They are ground the TLS survey did not capture.*

## Approach

I recovered the ground truth instead of regenerating it, because recovery can be checked against the data the
dataset already provides, while a new registration pipeline would need its own validation. The rules were set before
running, and every test is relative to a **control**: christ-church-02, a sequence with an accepted ground truth, processed
by the same code against the same map. A result counts only if christ-church-01 does as well as the control.

**Recovery (`recover_gt.py`)**
1. Decide the frame of the undistorted clouds on the control, not on the sequence being fixed. Base frame gives 2.9 cm
   and LiDAR frame 1.43 m, so the clouds are in the base frame.
2. Aggregate the christ-church-01 scans in the old frame using the withdrawn poses.
3. Register the aggregate to the public map with FPFH + RANSAC (fitness 0.94), then point-to-plane ICP at
   30 → 30 → 10 → 5 cm (final fitness 0.92, RMSE 4.1 cm). The result is `T_fix`.
4. Write `T_fix · T_old` for all 15 789 poses with the original timestamps.

Pre-registered refutation tests: R1 residual ≤ 1.5× control; R2 `T_fix` fitted on each half agrees within 2 cm and
0.05°; R3 per-scan ICP refinement moves scans no more than it moves the control's.

**Independent verification (`verify_fix.py`).** This tests only the published file, the one a user downloads. It does
not refit `T_fix`, and it uses every scan: 830 of 839 in christ-church-01 (9 fall in gaps of the old file) and 579 of 583
in the control. Its rules were also fixed before running: V1 whole-sequence residual, V2 no failing segment, V3 timing,
V4 rigidity per quarter.

**Third check, a different method.** In
[lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit), every scan is re-registered to the map
with a separate point-to-plane Gauss–Newton solver. The audit measures how far each ground-truth pose sits from its own
map-registration optimum, with hold-out points that the pose was not fitted to. It treats the recovered christ-church-01
exactly like the official sequences.

## Results

| test | christ-church-01, recovered | control | rule | |
|---|---|---|---|---|
| R1 residual, every 5th scan (median of per-scan medians) | 3.16 cm (withdrawn: 4.89 m) | 2.99 cm | ≤ 1.5× control | pass |
| R2 `T_fix` from first vs second half | 0.80 cm, 0.012° apart | – | ≤ 2 cm, 0.05° | pass |
| R3 per-scan ICP correction (median) | 5.6 cm, 0.068° | 6.3 cm, 0.077° | ≤ 1.5× control | pass |
| V1 residual, all scans: median / 95th percentile | 3.16 / 5.62 cm (withdrawn: 4.89 m) | 2.98 / 5.71 cm | ≤ 1.5× control | pass |
| V1 points within 10 cm of the map (median scan) | 96.6 % (withdrawn: 0.5 %) | 95.7 % | – | |
| V2 scans with median residual > 10 cm | 0 % | 1.6 % | ≤ control + 1 pt | pass |
| V3 best time shift | +5 ms | – | within ±10 ms | pass |
| V4 correction needed per quarter | 0.31, 0.48, 0.60, 0.65 cm; ≤ 0.014° | – | ≤ 2 cm, 0.05° | pass |
| audit: distance of pose from its map optimum (median) | 1.36 cm | 1.66 cm (keble-college-02: 1.67 cm) | – | |
| audit: scans where both half-scan solutions are closer to the audit pose | 100 % | 100 % | – | |

![per-scan residual over time](figs/fig2_residual_vs_time.png)

*Per-scan median distance to the TLS map over the whole recording. The recovered christ-church-01 (green) follows the
same band as the accepted christ-church-02 (grey); the withdrawn file (red) is 2–16 m off.*

| | |
|---|---|
| ![residual CDF](figs/fig3_residual_cdf.png) | ![independent audit](figs/fig5_independent_audit.png) |

![timing and rigidity](figs/fig4_timing_rigidity.png)

## The fix

`results/cc01_gt-tum_recovered.txt`: 15 789 poses in TUM format (`timestamp x y z qx qy qz qw`, base → public
christ-church TLS map frame), with the same timestamps as the withdrawn file. It is a drop-in for
`sequences/2024-03-18-christ-church-01/processed/trajectory/gt-tum.txt`.

Or apply `T_fix` yourself to the withdrawn file (`gt-tum.txt` at revision `cf9d44f` of the Hugging Face dataset):

```python
import numpy as np
from scipy.spatial.transform import Rotation as R
T_fix = np.array([[ 0.514845034, -0.857283260, -0.000057920, -24.536985389],
                  [ 0.857283108,  0.514844900,  0.000634581,  19.896905102],
                  [-0.000514195, -0.000376365,  0.999999797,   4.888326707],
                  [ 0.0,          0.0,          0.0,           1.0        ]])
x = np.loadtxt("gt-tum_cf9d44f.txt")                       # t x y z qx qy qz qw, old map frame
T = np.tile(np.eye(4), (len(x), 1, 1)); T[:, :3, :3] = R.from_quat(x[:, 4:8]).as_matrix(); T[:, :3, 3] = x[:, 1:4]
T = T_fix @ T                                              # public TLS map frame
out = np.c_[x[:, 0], T[:, :3, 3], R.from_matrix(T[:, :3, :3]).as_quat()]
```

**This is not an official release.** It inherits whatever error the old ground truth had in its own frame. The audit puts
that error at the same level as the official sequences, but the maintainers' new pipeline should replace it. Until then
it is a working ground truth, and once the new one lands it gives that pipeline an independent check.

## Limits

- One sequence at one site. The method assumes the old ground truth was internally correct, which V1–V4 and the audit
  support but cannot prove below about 1 cm.
- The residuals are limited by the 5 cm evaluation voxel, the 1–30 m range crop and the map's coverage (for example the
  unscanned ground in the south of the courtyard). The control has the same limits, which is why every test is relative.
- A smooth non-rigid difference between the old and new maps smaller than about 1 cm would not be detected.
- The 9 scans that fall in gaps longer than 60 ms in the old file are not repaired.

## Trajectory I/O checks

The shared TUM reader expects eight numeric fields per row, scalar-last quaternion order and strictly increasing timestamps. Poses map the base frame into the public map frame. Interpolation retains the original gap exclusion and does not extrapolate; a single-pose trajectory is only defined at its recorded timestamp.

Run `python -m unittest discover -s tests -v` with NumPy and SciPy installed to check the reader and interpolation using synthetic trajectories. These checks require no Oxford Spires download and do not reproduce the registration or the released validation figures.

## Reproduce

Inputs go in `data/` (not committed); sources and SHA256 are listed in `data/SHA256SUMS_*.txt`. The large files come
from [huggingface.co/datasets/ori-drs/oxford_spires_dataset](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset):
the public `ground_truth_map/christ-church/merged-cloud-1cm.pcd`, the `processed/vilens-slam/undist-clouds.zip` of both
sequences, the accepted christ-church-02 `gt-tum.txt`, and the withdrawn christ-church-01 `gt-tum.txt` at revision
`cf9d44f`. `fetch_ranged.sh` downloads large files in parallel byte ranges.

```bash
python traj_check.py                    # trajectory shape vs the released SLAM trajectories (seconds)
python recover_gt.py --every 5          # T_fix, R1-R3, recovered file (~50 min on 32 cores)
python verify_fix.py                    # V1-V4 on all scans (~5 min)
python make_media.py --audit <lidar-ground-truth-audit>/results   # figures and video
```

Tested with Python 3.12, Open3D 0.19, NumPy 1.26, SciPy and Matplotlib; ffmpeg for the video. Outputs:
`results/recover_gt.json`, `results/verify.json`, `results/per_scan_residuals.csv` and the logs.

## Why this matters beyond one file

Map-registered ground truth is used by several LiDAR and visual SLAM benchmarks, and its accuracy is usually stated
rather than measured. This recovery led to the question of how far such ground truth can be checked from the released
data alone. [lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit) is the pre-registered
follow-up on three Oxford Spires sequences at two sites (1 740 scans). It finds the released poses 1.4–1.7 cm from their
own registration optimum, with a small vertical offset of the same sign on every sequence.

## License

Code: MIT ([LICENSE](LICENSE)). `results/cc01_gt-tum_recovered.txt` is derived from the Oxford Spires dataset and is
shared under its licence, [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Please cite the dataset:
Y. Tao et al., "The Oxford Spires Dataset," *International Journal of Robotics Research*, 2025 (arXiv:2411.10546).

## Author and maintainer

**Arman Asgharpoor Golroudbari**

[ORCID](https://orcid.org/0000-0001-6271-4533) · [Google Scholar](https://scholar.google.com/citations?user=IlAgF9UAAAAJ) · [Academic website](https://armanasq.github.io/) · [GitHub](https://github.com/Armanasq) · [Academic email](mailto:A.Asgharpoor@ut.ac.ir)

## Citation

Cite this repository for the independent trajectory recovery and verification, not as the official Oxford Spires release. Cite the original Oxford Spires dataset separately and observe its data licence. Machine-readable citation metadata: [CITATION.cff](CITATION.cff).

```bibtex
@misc{asgharpoor2026spirescc01,
  author = {Asgharpoor Golroudbari, Arman},
  title = {{Recovering the christ-church-01 ground truth of the Oxford Spires dataset}},
  year = {2026},
  url = {https://github.com/Armanasq/oxford-spires-cc01-ground-truth},
  note = {Research repository; specify the revision used}
}
```
