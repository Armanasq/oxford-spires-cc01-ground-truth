# Recovering the christ-church-01 ground truth of the Oxford Spires dataset

**Live page with the video and figures: https://armanasq.github.io/oxford-spires-cc01-ground-truth/**

The full investigation, from reproducing the error to testing the fix, with the commands for each step, is in
[INVESTIGATION.md](INVESTIGATION.md), also as a [web page](https://armanasq.github.io/oxford-spires-cc01-ground-truth/investigation.html).

[![LiDAR scans placed by the withdrawn (left) and the recovered (right) ground truth](docs/media/preview.gif)](https://armanasq.github.io/oxford-spires-cc01-ground-truth/media/cc01_withdrawn_vs_recovered.mp4)

*Every second scan of the sequence placed on the public terrestrial-laser-scanner (TLS) map, by the withdrawn ground truth (left)
and by the recovered one (right). Points are green when they lie within 10 cm of the map and red beyond 40 cm. Click for
the full 35 s video.*

## The problem

The [Oxford Spires dataset](https://github.com/ori-drs/oxford_spires_dataset) gives every LiDAR sequence a
ground-truth trajectory obtained by registering each scan to a TLS map. In
[issue #55](https://github.com/ori-drs/oxford_spires_dataset/issues/55) (opened 26 Aug 2025 to relay a user's report), the
ground truth of `2024-03-18-christ-church-01` was described as "displaced by a large translation and rotation with respect to the GT
map", while every other Christ Church sequence was aligned. On 9 May 2026 the maintainers removed the file:

> "it was generated with an old version of the ground truth map which is a different coordiante [sic] frame than the public one
> [...] This will be updated later after I implement a new ground truth pipeline."

Until that pipeline exists, christ-church-01 has no usable ground truth. The recording is 794 s and 925 m long.

## What the cause is

The maintainers' explanation predicts something testable: if only the map frame changed, the withdrawn trajectory is
correct up to **one rigid transform** `T_fix` from the old map frame to the public one. A timestamp error, drift in the old
ground truth, or a non-rigid difference between the two maps would each break that prediction in a different way, so I
tested each of them.

| possible cause | what it would produce | observed |
|---|---|---|
| frame change only (maintainers' explanation) | one rigid `T_fix` fits the whole sequence; after it, scans sit on the map as well as in an accepted sequence | **yes**: residual 3.05 cm vs 2.83 cm in the control and 2.78 cm in the fitted control, 1.10× (V1) |
| frame change between two levelled surveys | `T_fix` is a rotation about the vertical axis plus a translation | **yes**: yaw 59.013°, roll and pitch < 0.04°, t = (−24.54, 19.90, 4.89) m |
| drift in the old ground truth | different corrections for different parts of the sequence | **not above about 1 cm**: each quarter needs 0.37–0.55 cm and ≤ 0.014°, and the quarters' corrections differ from each other by at most 0.91 cm, against 1.79 cm for the control's quarters, raw or fitted (V4) |
| non-rigid change between the old and new map | the same | **not above about 1 cm** (V4) |
| timestamp offset | residual minimised at a non-zero time shift | **not above about 10 ms**: minimum at +5 ms, but the residual is within 0.5 mm of it from 0 to +10 ms; the control's minimum is at 0 ms with +5 ms 0.1 mm higher (V3). 10 ms is about 1.2 cm of walking motion, below the 3 cm residual, so smaller offsets cannot be resolved |
| trajectory shape wrong | disagreement with the released SLAM trajectory | **not contradicted**: 5.7 cm ATE against VILENS-SLAM after SE(3) alignment (836 of 839 poses). This checks shape only and cannot rank accuracy: the accepted christ-church-02 ground truth is 17.3 cm from its own SLAM trajectory on a different path, and if the ground truth was initialised from SLAM, the agreement partly reflects shared provenance |

So the withdrawn trajectory is consistent with being correct and expressed in the wrong frame, to the resolution of
these tests (about 1 cm and 10 ms); they make the alternatives unlikely, they do not prove the old trajectory exact.
A levelled rotation of 59° plus a 32 m offset is what two TLS registrations with different origins would give, for
example a different reference scan station. That is a hypothesis: the registration report shipped with the map lists
the 44 setups and their link errors but no station coordinates, so it was not tested.

![before and after](figs/fig1_before_after.png)

*Scans from the whole sequence, every 6th one, on a height slice of the TLS map. Left: placed by the withdrawn file, so
the courtyard appears rotated and shifted. Right: after `T_fix`. The remaining red points on the right (2.5 % of points,
≥ 40 cm from the map) are mostly not pose errors: 89 % of them have no map point at any height within 30 cm
horizontally, and 83 % lie more than 1 m below the sensor, i.e. ground the TLS survey did not capture
(`results/fig1_stats.json`, computed by `make_media.py` on the points shown).*

## Approach

I recovered the ground truth instead of regenerating it, because recovery can be checked against the data the
dataset already provides, while a new registration pipeline would need its own validation. The pass rules are stated in
the scripts' docstrings and were committed with the first results; there is no separately dated pre-registration. Every
test is relative to a **control**: christ-church-02, a sequence with an accepted ground truth, processed by the same code
against the same map. A result counts only if christ-church-01 stays within the rule's margin of the control (1.5× for
residuals). christ-church-01 was fitted to this map and the control was not, which favours christ-church-01; the
**fitted control** (christ-church-02 given the same global + ICP fit, `T_ctl`) removes that advantage and is reported
next to the raw control.

**Recovery (`recover_gt.py`)**
1. Decide the frame of the undistorted clouds on the control, not on the sequence being fixed. Base frame gives 2.8 cm
   and LiDAR frame 1.43 m, so the clouds are in the base frame. This is the only choice made on the control, and it is
   binary.
2. Aggregate the christ-church-01 scans in the old frame using the withdrawn poses.
3. Register the aggregate to the public map with FPFH + RANSAC (fitness 0.94), then point-to-plane ICP at
   30 → 30 → 10 → 5 cm (final fitness 0.92, RMSE 4.0 cm). The result is `T_fix`.
4. Write `T_fix · T_old` for all 15 789 poses with the original timestamps.

Refutation tests: R1 residual ≤ 1.5× control; R2 `T_fix` fitted on each half agrees within 2 cm and 0.05°; R3 per-scan
ICP refinement moves scans no more than 1.5× as far as it moves the control's. Each half in R2 is registered from its
own global (RANSAC) solution, so their agreement is not inherited from the full fit. The trajectory file is written only
if R1–R3 pass. The thresholds were fixed before running but were not derived from a minimum-detectable-effect
calculation; the control columns below show how far each number sits from the control's.

**Verification of the published file (`verify_fix.py`).** This tests only the file a user downloads. It does not refit
`T_fix`, and it uses every scan with a pose: 836 of 839 in christ-church-01 (3 fall in gaps longer than 60 ms in the old
file) and all 583 in the control. It is not independent of the fit: it scores against the same map with the same
nearest-neighbour residual that `T_fix` was registered on. What it adds is the control, raw and fitted. Rules V1–V4
were stated before the first run: V1 whole-sequence residual, V2 no failing segment, V3 timing, V4 rigidity per quarter.
Added on 16 Dec 2026 after a review, with the earlier results known, and able only to turn a pass into a fail: V1h (V1
on the 670 scans the fit did not use) and an ICP fitness ≥ 0.5 gate in V4. Added as reported numbers: the fitted
control, the control's V3 curve and V4 quarters, and each sequence's V4 quarter spread (the largest difference between
two quarters' correction vectors, which measures drift without being dominated by a constant offset). The V1h scans
are interleaved with the fitted ones (each 0.4–4.2 s, median 1.6 s, from the nearest fitted scan, in the same courtyard), so V1h is a weak hold-out. The stronger one is
the block hold-out in `recover_gt.py`: each half's scans placed with the `T_fix` fitted on the other half only.

121 of the 839 christ-church-01 scans have no sample of the withdrawn ground truth within 0.5 ms of their timestamp (none
of christ-church-02's do), so their poses are interpolated between samples up to 60 ms apart; the withdrawn file's
timestamps follow the scans less closely than the accepted files' do.

**Third check, a different method.** In
[lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit), every scan is re-registered to the map
with a separate point-to-plane Gauss–Newton solver. It is a different method, not independent evidence: same author, same
map and same clouds, so it shares any error of the map. The audit measures how far each ground-truth pose sits from its own
map-registration optimum, with hold-out points that the pose was not fitted to. It treats the recovered christ-church-01
exactly like the official sequences. Its numbers below come from `results/summary_*.json` at commit
[`53cd8e4`](https://github.com/Armanasq/lidar-ground-truth-audit/tree/53cd8e43c95d24500904497b1b986b49d8eeb8f7/results)
of that repository and cannot be reproduced from this one. The audit scored the previous release of the recovered file
(SHA256 `9f122f79…`), which differs from the current one by at most 0.23 mm and 0.0002° per pose. Like the map-based
tests here, its distance to the map optimum favours a trajectory that was fitted to the map, so christ-church-01 being
closer than the official sequences is expected and is not evidence that it is better. The audit skipped 58 of 420
christ-church-01 scans that had no ground-truth sample within 0.5 ms, against none for christ-church-02.

## Results

| test | christ-church-01, recovered | control | rule | |
|---|---|---|---|---|
| R1 residual, every 5th scan (median of per-scan medians) | 3.04 cm (withdrawn: 4.89 m) | 2.85 cm | ≤ 1.5× control | pass |
| R2 `T_fix` from first vs second half, each from its own RANSAC | 0.79 cm, 0.012° apart | – | ≤ 2 cm, 0.05° | pass |
| R2 block hold-out: each half placed by the other half's `T_fix` | 3.19 / 2.95 cm (with the full `T_fix`: 3.18 / 2.91 cm) | – | reported | |
| R3 per-scan ICP correction (median) | 5.4 cm, 0.068° | 6.2 cm, 0.077° | ≤ 1.5× control | pass |
| V1 residual, all scans: median / 95th percentile | 3.05 / 5.55 cm (withdrawn: 4.89 m) | 2.83 / 5.63 cm; fitted control 2.78 / 5.57 cm | ≤ 1.5× control | pass |
| V1h the same on the 670 scans the fit did not use | 3.05 / 5.55 cm (fitted scans: 3.07 cm) | 2.83 / 5.63 cm | ≤ 1.5× control | pass |
| V1 points within 10 cm of the map (median scan) | 96.7 % (withdrawn: 0.5 %) | 95.8 % | – | |
| V2 scans with median residual > 10 cm | 0 % | 1.5 % | ≤ control + 1 pt | pass |
| V3 best time shift (within 0.5 mm of the minimum) | +5 ms (0 to +10 ms) | 0 ms | within ±10 ms | pass |
| V4 correction needed per quarter | 0.37, 0.55, 0.54, 0.43 cm; ≤ 0.014°; ICP fitness 0.85–0.97 | 1.06–1.27 cm; fitted control 0.52–1.03 cm; ≤ 0.014° | ≤ 2 cm, 0.05°, fitness ≥ 0.5 | pass |
| V4 quarter spread: largest difference between two quarters' corrections | 0.91 cm | 1.79 cm (fitted: 1.79 cm) | reported | |
| fitted control: correction the same map fit applies to the accepted christ-church-02 ground truth | – | 0.72 cm, 0.003° | reported | |
| audit (external, commit `53cd8e4`): distance of pose from its map optimum (median) | 1.36 cm | 1.66 cm (keble-college-02: 1.67 cm) | – | |
| audit (external, commit `53cd8e4`): scans where both half-scan solutions are closer to the audit pose | 100 % | 100 % | – | |

![per-scan residual over time](figs/fig2_residual_vs_time.png)

*Per-scan median distance to the TLS map over the whole recording. The recovered christ-church-01 (green) follows the
same band as the accepted christ-church-02 (grey); the withdrawn file (red) is 1.8–16.3 m off.*

| | |
|---|---|
| ![residual CDF](figs/fig3_residual_cdf.png) | ![separate audit](figs/fig5_audit.png) |

![timing and rigidity](figs/fig4_timing_rigidity.png)

## The fix

`results/cc01_gt-tum_recovered.txt`: 15 789 poses in TUM format (`timestamp x y z qx qy qz qw`, base → public
christ-church TLS map frame), with the same timestamps as the withdrawn file. It is a drop-in for
`sequences/2024-03-18-christ-church-01/processed/trajectory/gt-tum.txt`.

Or apply `T_fix` yourself to the withdrawn file (`gt-tum.txt` at revision `cf9d44f` of the Hugging Face dataset):

```python
import numpy as np
from scipy.spatial.transform import Rotation as R
T_fix = np.array([[ 0.514846627, -0.857282304, -0.000055921, -24.536949816],
                  [ 0.857282152,  0.514846494,  0.000631946,  19.896866686],
                  [-0.000512965, -0.000373296,  0.999999799,   4.888382179],
                  [ 0.0,          0.0,          0.0,           1.0        ]])
x = np.loadtxt("gt-tum_cf9d44f.txt")                       # t x y z qx qy qz qw, old map frame
T = np.tile(np.eye(4), (len(x), 1, 1)); T[:, :3, :3] = R.from_quat(x[:, 4:8]).as_matrix(); T[:, :3, 3] = x[:, 1:4]
T = T_fix @ T                                              # public TLS map frame
out = np.c_[x[:, 0], T[:, :3, 3], R.from_matrix(T[:, :3, :3]).as_quat()]
```

**This is not an official release.** It inherits whatever error the old ground truth had in its own frame. The tests
above put that error within the margins of the official christ-church-02 ground truth on the same map, but the
maintainers' new pipeline should replace it. Until then
it is a working ground truth, and once the new one lands it gives that pipeline an independent check.

## Limits

- One sequence at one site, and one control sequence (christ-church-02, a different and shorter path).
- The method assumes the old ground truth was internally correct, which V1–V4 and the audit support but cannot prove
  below about 1 cm. A constant error shared by the whole old trajectory would be absorbed into `T_fix`.
- The map-based tests use the same map and residual that `T_fix` was fitted on; the fitted control and the block
  hold-out make them more than a restatement of the fit, the interleaved V1h scans barely do.
- The pass thresholds (1.5× control, 2 cm, 0.05°, ±10 ms) were set before running without a minimum-detectable-effect
  calculation, and they are loose: 1.5× the control allows a median about 1.4 cm worse. The measured margins are
  much smaller (1.10× the fitted control), but no test was sized to detect a given error.
- V4 sees only the mean offset of each ~200 s quarter; drift inside a quarter is not tested.
- A time offset below about 10 ms is not resolved (the sweep's minimum is flat within 0.5 mm from 0 to +10 ms). V3 can
  find bookkeeping offsets between the trajectory and the clouds, not sensor synchronisation errors, since both carry
  the same header timestamps.
- The residuals are limited by the 5 cm evaluation voxel, the 1–30 m range crop and the map's coverage (for example the
  unscanned ground in the south of the courtyard). The control has the same limits, which is why every test is relative.
- A smooth non-rigid difference between the old and new maps smaller than about 1 cm would not be detected.
- The 3 scans that fall in gaps longer than 60 ms in the old file are not repaired.
- `T_fix` is a rotation of 59° about the vertical plus a 32 m offset; why the old map frame differs this way (for
  example a different reference scan station) was not tested.

## Trajectory I/O checks

The shared TUM reader expects eight numeric fields per row, scalar-last quaternion order and strictly increasing timestamps. Poses map the base frame into the public map frame. Interpolation retains the original gap exclusion and does not extrapolate; a single-pose trajectory is only defined at its recorded timestamp.

Run `python -m unittest discover -s tests -v` with NumPy and SciPy installed. The tests use hand-calculated answers: the
quaternion column order, asymmetric interpolation and its bounds, a query on a stored pose after a gap, the PCD record
layout and byte accounting, the time order of clouds, the point transform and the rigid fit. They need no Oxford Spires
download and do not reproduce the registration; `smoke_test.py` does that on the real inputs.

## Reproduce

Inputs go in `data/` (not committed); their SHA256 are listed in `data/SHA256SUMS_*.txt` and their sources here. The large files come
from [huggingface.co/datasets/ori-drs/oxford_spires_dataset](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset):
the public `ground_truth_map/christ-church/merged-cloud-1cm.pcd`, the `processed/vilens-slam/undist-clouds.zip` of both
sequences, the accepted christ-church-02 `gt-tum.txt`, and the withdrawn christ-church-01 `gt-tum.txt` at revision
`cf9d44f`. `fetch_ranged.sh <url> <out> [parts] [sha256]` downloads large files in parallel byte ranges and checks
each part's byte count and, if given, the SHA256.

```bash
(cd data && sha256sum -c SHA256SUMS_small.txt SHA256SUMS_large.txt)   # inputs are the ones used here
python smoke_test.py | tee results/log_smoke.txt   # real inputs, small amount, end to end; criteria in its docstring (~25 min)
python traj_check.py                    # trajectory shape vs the released SLAM trajectories (seconds)
python recover_gt.py --every 5          # T_fix, R1-R3, recovered file only if R1-R3 pass (~45 min on 32 cores)
python verify_fix.py                    # V1-V4 and V1h on all scans (~9 min)
python make_media.py --audit <lidar-ground-truth-audit>/results   # figures, video, results/fig1_stats.json
```

Last run on 16 Dec 2026 with Python 3.10, Open3D 0.19.0, NumPy 1.26.4, SciPy 1.15.3 and Matplotlib 3.8.1; ffmpeg for the
video. Outputs:
`results/recover_gt.json`, `results/verify.json`, `results/per_scan_residuals.csv` and the logs.

## Why this matters beyond one file

Map-registered ground truth is used by several LiDAR and visual SLAM benchmarks, and its accuracy is usually stated
rather than measured. This recovery led to the question of how far such ground truth can be checked from the released
data alone. [lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit) is the follow-up on
three Oxford Spires sequences at two sites (1 740 scans: two released ground truths and this recovered one). It finds the
poses 1.4–1.7 cm from their
own registration optimum, with a small vertical offset of the same sign on every sequence (its `results/` at commit
`53cd8e4`).

## License

Code: MIT ([LICENSE](LICENSE)). `results/cc01_gt-tum_recovered.txt` is derived from the Oxford Spires dataset and is
shared under its licence, [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Please cite the dataset:
Y. Tao, M. Á. Muñoz-Bañón, L. Zhang, J. Wang, L. F. T. Fu and M. Fallon, "The Oxford Spires Dataset: Benchmarking
Large-Scale LiDAR-Visual Localisation, Reconstruction and Radiance Field Methods," *International Journal of Robotics
Research*, 2025 (arXiv:2411.10546).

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
