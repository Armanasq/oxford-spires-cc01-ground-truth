# Why the christ-church-01 ground truth missed the map, and how it was recovered

Arman Asgharpoor Golroudbari · 16 December 2026

[Oxford Spires dataset](https://github.com/ori-drs/oxford_spires_dataset) · [issue #55](https://github.com/ori-drs/oxford_spires_dataset/issues/55) · [this repository](https://github.com/Armanasq/oxford-spires-cc01-ground-truth)

Oxford Spires gives each LiDAR sequence a ground-truth trajectory registered to a terrestrial laser scanner (TLS) map of
the site. For `2024-03-18-christ-church-01` the published trajectory put the LiDAR scans metres away from the map, and
the maintainers withdrew it on 9 May 2026. This is the investigation from that report to a recovered trajectory,
written so that each step can be rerun from the original files. Every number comes from the scripts in this
repository and the result files they write (section 8), except those of the external audit in section 5.4.

[![Scans placed by the withdrawn (left) and the recovered (right) ground truth](docs/media/preview.gif)](https://armanasq.github.io/oxford-spires-cc01-ground-truth/media/cc01_withdrawn_vs_recovered.mp4)

*Every second scan of christ-church-01 placed on the TLS map by the withdrawn ground truth (left) and by the recovered
one (right). Scan points are green within 10 cm of the map and red beyond 40 cm. The link opens the full 35 s video.*

## 1. The report

The first sign was [issue #31](https://github.com/ori-drs/oxford_spires_dataset/issues/31), opened on 9 May 2025. Its
author merged LiDAR scans with the ground-truth poses and the LiDAR-to-base extrinsic, `Pworld = Ti Tr P`, and could
not make the result fit `merged-cloud-1cm.pcd`. A maintainer replied on 4 July 2025:

> "This gt-tum.txt trajectory was obtained with an old version of the TLS map, and we have pending to update it. The
> sequences 02, 03, and 05 are correctly aligned with the current TLS map (merged-cloud-1cm.pcd)."

On 26 August 2025 Maurice Fallon opened [issue #55](https://github.com/ori-drs/oxford_spires_dataset/issues/55) to
relay a user's email. Its first point was about this sequence:

> "It seems that the "2024-03-18-christ-church-01" GT trajectory is displaced by a large translation and rotation with
> respect to the GT map (!). [...] The GT trajectories are perfectly aligned with the GT maps for all other spots and
> for the other sequences of "Christ Church", so it looks like some bug (?)."

Its second point asked whether ground-truth poses are stamped at each cloud's header time. On 9 May 2026 the file was removed
([Hugging Face commit `5db07d0`](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/commit/5db07d0e5f98994a5269e6f9a9b21e72a5cc9d4a))
with this reply:

> "it was generated with an old version of the ground truth map which is a different coordiante [sic] frame than the
> public one. [...] This will be updated later after I implement a new ground truth pipeline."

The thread names a cause. It does not give the old frame or the transform between the two frames, it does not say
whether the withdrawn trajectory had any other fault, and the timestamp question was never answered. Until the new
pipeline exists, a 794 s, 925 m sequence has no usable ground truth.

## 2. Reproducing the error

### 2.1 Inputs at fixed revisions

The withdrawn file survives in revision `cf9d44f` of the Hugging Face dataset. Every other input is read at revision
`6dd5b6e`, the `main` branch on 16 December 2026. At that revision the Hugging Face API reports, for every input, the
same SHA256 as `data/SHA256SUMS_*.txt`.

| file in `data/` | path in the dataset | revision | bytes |
|---|---|---|---:|
| `cc01_gt-tum_OLD_cf9d44f.txt` | `sequences/2024-03-18-christ-church-01/processed/trajectory/gt-tum.txt` | `cf9d44f` | 2 462 768 |
| `cc02_gt-tum.txt` | `sequences/2024-03-18-christ-church-02/processed/trajectory/gt-tum.txt` | `6dd5b6e` | 2 240 218 |
| `cc0{1,2}_undist-clouds.zip` | `sequences/2024-03-18-christ-church-0{1,2}/processed/vilens-slam/undist-clouds.zip` | `6dd5b6e` | 619 861 108, 521 846 719 |
| `cc0{1,2}_vilens-slam-tum.txt`, `cc0{1,2}_hba-tum.txt` | `sequences/.../processed/trajectory/` | `6dd5b6e` | 74–107 kB |
| `cc_merged-cloud-1cm.pcd` | `ground_truth_map/christ-church/merged-cloud-1cm.pcd` | `6dd5b6e` | 2 735 906 782 |
| `cc_FinalizeReport.pdf` | `ground_truth_map/christ-church/FinalizeReport.pdf` | `6dd5b6e` | 727 958 |

```bash
git clone https://github.com/Armanasq/oxford-spires-cc01-ground-truth && cd oxford-spires-cc01-ground-truth/data
HF=https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve; REV=6dd5b6ec224e098b1dc1a795668392fc3d3e8d81
curl -L -o cc01_gt-tum_OLD_cf9d44f.txt $HF/cf9d44f/sequences/2024-03-18-christ-church-01/processed/trajectory/gt-tum.txt
curl -L -o cc02_gt-tum.txt $HF/$REV/sequences/2024-03-18-christ-church-02/processed/trajectory/gt-tum.txt
for s in 1 2; do S=$HF/$REV/sequences/2024-03-18-christ-church-0$s/processed
  curl -L -o cc0${s}_vilens-slam-tum.txt $S/trajectory/vilens-slam-tum.txt
  curl -L -o cc0${s}_hba-tum.txt $S/trajectory/hba-tum.txt
  ../fetch_ranged.sh $S/vilens-slam/undist-clouds.zip cc0${s}_undist-clouds.zip
done
../fetch_ranged.sh $HF/$REV/ground_truth_map/christ-church/merged-cloud-1cm.pcd cc_merged-cloud-1cm.pcd 16
curl -L -o cc_FinalizeReport.pdf $HF/$REV/ground_truth_map/christ-church/FinalizeReport.pdf
sha256sum -c SHA256SUMS_small.txt SHA256SUMS_large.txt
```

`fetch_ranged.sh` downloads in parallel byte ranges and fails if any part has the wrong size. The check prints `OK`
for all eleven files. The withdrawn file is gone from `main`, which the server confirms with status 404:

```bash
curl -s -o /dev/null -w "%{http_code}\n" $HF/main/sequences/2024-03-18-christ-church-01/processed/trajectory/gt-tum.txt
404
```

### 2.2 What the files contain

The trajectories are in TUM format, one pose per row: time in seconds, position, then the quaternion with the scalar
last. The first rows of the withdrawn christ-church-01 file and of the accepted christ-church-02 file:

```text
1710752541.055687064 -28.38047182372206 28.09049837705518 -3.577977987066893 -0.05482289183359163 0.1201087841668451 -0.8357418653686347 0.5330139444396549
1710754089.975849000 -63.68971552832019 8.775551137311492 1.327858408926459 -0.0448946099843725 0.03747437858222986 -0.5502272693083737 0.8329646433394859
```

Each row is a rigid transform $T_{MB}(t)$ that maps a point from the base frame $B$ of the handheld rig into the map
frame $M$, so a scan point $s$ lands at $T_{MB}(t)\,s$. The files hold 15 789 and 14 379 poses at 20 Hz.

The map is a binary PCD file. Its header, without the WIDTH, HEIGHT and VIEWPOINT lines:

```text
FIELDS Intensity rgb x y z _
SIZE 4 4 4 4 4 1
TYPE F F F F F U
COUNT 1 1 1 1 1 4
POINTS 113996107
DATA binary
```

The last field is four bytes of padding, declared as one byte with `COUNT 4`, so each record is 24 bytes and x, y, z
sit at byte offsets 8, 12 and 16. The file size confirms the layout, since 214 header bytes plus 113 996 107 × 24 is
exactly 2 735 906 782. A reader that ignores `COUNT` takes 21-byte records and decodes wrong coordinates without raising an
error. One of my readers in an earlier project did this, so `spires_io.pcd_layout` now refuses any file whose size
disagrees with its header.

The scans are 839 (christ-church-01) and 583 (christ-church-02) motion-undistorted clouds from the maintainers'
VILENS-SLAM run, named `cloud_<sec>_<nsec>.pcd`, one per SLAM pose. The files do not say which frame their points are
in, which section 3.1 tests.

```mermaid
graph LR
  L["L: LiDAR"] -- "T_BL: 180° about z, 0.124 m up (sensor config)" --> B["B: base of the rig"]
  B -- "T_OB(t): withdrawn cc01 file" --> O["O: old TLS map frame"]
  B -- "T_MB(t): accepted files" --> M["M: public TLS map frame"]
  O -- "T_fix = T_MO: unknown" --> M
```

### 2.3 What a correct ground truth looks like

To compare a trajectory with the map I need one number per scan that is small when the scan sits on mapped surfaces.
For scan $k$ with points $s_{k,i}$ I use the median distance from each transformed point to its nearest map point:

$$r_k = \operatorname{median}_i \; \min_{m \in \mathcal{M}} \big\| T_{MB}(t_k)\, s_{k,i} - m \big\|$$

and summarise a sequence by the median of $r_k$ over its scans. The median keeps points with nothing mapped near them,
such as ground the TLS did not capture (section 5.5), from dominating $r_k$. The points are cropped to 1–30 m from the sensor, at most 4 000 are sampled per scan to bound the run time, and the map is
voxelised at 5 cm (17.19 M points). The voxel spacing and the crop set a floor under $r_k$ that does not depend on
the pose, so a value can only be read next to a control processed by the same code.

The control is christ-church-02, recorded the same morning in the same courtyard, whose ground truth the maintainers
say is aligned with this map. Its 583 scans give a median of 2.83 cm, with 95.8 % of points in the median scan within
10 cm of the map.

![The accepted christ-church-02 ground truth and the withdrawn christ-church-01 ground truth, each used as published](figs/inv1_error.png)

*Top: every sixth scan placed by each file in the public TLS map frame, over a 2.5 m height slice of the map. Points
are coloured by distance to the map. Bottom: height of the base frame in each file.*

### 2.4 The withdrawn trajectory, used as published

The same code applied to christ-church-01 with the withdrawn file gives a median of 4.89 m. In the median scan 0.5 % of
points lie within 10 cm of the map, and per-scan values range from 1.8 m to 16.3 m. The top right panel shows what the
user in issue #55 saw. The scans still form a recognisable square courtyard with a round gap at its centre, but the
square is turned and shifted against the map. The bottom panel adds that the withdrawn trajectory starts at a height
of −3.58 m. The accepted christ-church-02 file starts at +1.33 m.

The scans hold together well enough to show a courtyard, so the poses are not random, and the misplacement includes a
rotation and a vertical offset. Still open are whether one transform explains every pose, whether the timestamps are
right and how large the pose error is. The residual cannot answer the last question. A scan placed 40 m from where it belongs still finds some map point a few metres away, so $r_k$
grows with the misplacement only while the misplacement is small (section 4.2 puts numbers on this).

## 3. Investigating the discrepancy

### 3.1 Which frame are the clouds in?

The poster of issue #31 multiplied the clouds by the LiDAR-to-base extrinsic $T_{BL}$ (a half turn about z and
0.124 m up). If the undistorted clouds are already in the base frame, that step alone misplaces every point, and any
test of the ground truth would be testing the wrong thing. I decided this on the control, so that the decision could
not be tuned to the sequence under investigation. On every 20th christ-church-02 scan:

| clouds assumed in | median residual | points within 10 cm |
|---|---:|---:|
| base frame, $T_{MB}(t)\,s$ | 2.82 cm | 96.6 % |
| LiDAR frame, $T_{MB}(t)\,T_{BL}\,s$ | 142.8 cm | 3.7 % |

The undistorted clouds are in the base frame, and the LiDAR-frame hypothesis is rejected. This was the only choice
made on the control, and it is binary. It also shows that `Ti Tr P` in issue #31 is wrong for these clouds. Whether
that poster used these clouds or the raw ones is not stated.

### 3.2 Does the withdrawn trajectory have the right shape?

If the withdrawn trajectory were wrong in itself, no frame correction could save it. Its shape can be checked without the
map, against the two estimates the maintainers released for the same sequence: the trajectory of their LiDAR-inertial SLAM
system, VILENS-SLAM, and its refinement by hierarchical LiDAR bundle adjustment (HBA). `traj_check.py` interpolates the ground truth at each estimate's timestamps, removes the best rigid
transform between them (Umeyama, SE(3)) and reports the remaining error (ATE):

```text
$ python traj_check.py
cc01: GT 15789 poses, 20.0 Hz, 794 s, 925 m
   vilens-slam matched 836/839  ATE rmse 0.057 m  median 0.048  max 0.495
   hba         matched 836/839  ATE rmse 0.067 m  median 0.046  max 0.297
cc02: GT 14379 poses, 20.0 Hz, 561 s, 642 m
   vilens-slam matched 583/583  ATE rmse 0.173 m  median 0.120  max 0.546
   hba         matched 583/583  ATE rmse 0.122 m  median 0.069  max 0.386
```

The alignment removes any constant transform, and a change of map frame is one, so this test cannot see the error from
section 2. For the same reason it cannot rank accuracy. The accepted christ-church-02 ground truth is 17.3 cm from its
own SLAM trajectory, three times further than the withdrawn one, because the two walks differ in path and coverage, and
if the ground truth was initialised from SLAM the agreement partly reflects shared origin. An earlier version of this
repository presented the 5.9 cm figure as evidence that the withdrawn trajectory was right. That
overstated it. The result says only that nothing in the shape contradicts the frame-change explanation.

### 3.3 Timestamps

Both files are sampled at 20 Hz. Every christ-church-02 scan time is also a sample time of its ground truth. In the
withdrawn file this holds for 717 of the 839 scans, and for 121 no sample lies within 0.5 ms of the scan time.
The pipeline therefore interpolates, linearly in position and spherically in rotation, between samples at most 60 ms
apart. That bridges one normal 50 ms interval but not a missing sample, and nothing is extrapolated. Three scans fall
in longer gaps and are left without a pose. A separate check of the published file in an earlier version took the
nearest pose within 5 ms instead, and lost 4 of its 30 sampled scans that way. The first full verification also
returned no pose for scans whose time equals a sample next to a gap. A query that falls exactly on a sample now
returns that sample, which raised the scans with a pose from 830 to 836. Whether the ground truth refers to the cloud header time, the second question
in issue #55, cannot be read from the files, so it becomes one of the hypotheses below.

### 3.4 Candidate explanations and what each predicts

| explanation | what it predicts |
|---|---|
| A: the map frame changed and nothing else (maintainers) | one constant transform $T_\mathrm{fix}$ moves every scan onto the map, after which the residual matches the control's |
| A': as A, between two levelled TLS surveys | $T_\mathrm{fix}$ is a rotation about the vertical plus a translation, with roll and pitch near zero |
| B: drift or local errors in the withdrawn trajectory | different parts of the sequence need different corrections |
| C: the old and new maps differ non-rigidly | the same as B |
| D: a constant timestamp offset | the residual is smallest at a non-zero time shift |
| E: the clouds are in another frame | rejected in 3.1 |

These are not exclusive. A could hold while B adds a small drift on top, so each test below reports a size as well as
a verdict.

## 4. Fitting the frame correction

### 4.1 The model

If A holds, the public-frame trajectory is

$$T_{MB}(t) = T_\mathrm{fix}\, T_{OB}(t) \qquad \text{for every } t,$$

with one unknown constant $T_\mathrm{fix} = T_{MO}$. It can be estimated by registering christ-church-01
to the map as a whole. Placing every scan with its withdrawn pose gives a point cloud of the courtyard in the old
frame, and registering that cloud to the public map gives $T_\mathrm{fix}$.

The model assumes that

- the withdrawn trajectory is correct in its own frame (tested in section 5)
- the two maps differ by a rigid transform over the area walked (tested in section 5)
- the clouds are in the base frame (section 3.1)

A constant error shared by all withdrawn poses cannot be separated from $T_\mathrm{fix}$ and is absorbed into it.

Regenerating the ground truth would register each scan to the map anew, which is what the maintainers' new pipeline
will do, and it needs its own validation. Recovering it by per-scan correction would move each pose to its own map
optimum. Correcting the coordinate representation, as done here, applies one transform to every pose and changes
nothing else. Relative motion is untouched, because

$$T_{MB}(t_i)^{-1}\, T_{MB}(t_j) = T_{OB}(t_i)^{-1}\, T_\mathrm{fix}^{-1}\, T_\mathrm{fix}\, T_{OB}(t_j) = T_{OB}(t_i)^{-1}\, T_{OB}(t_j)$$

so the corrected file inherits every error the withdrawn file had in its own frame. By the same identity, an evaluation
that aligns trajectories before computing ATE, or that uses relative pose error, gives identical numbers with the
withdrawn and the recovered file. The frame error mattered only where scans and map are used together, as in
localisation against the map or reconstruction evaluation.

### 4.2 Why the fit needs a global step

Write $T_\mathrm{fix}$ as a rotation $R$ and a translation $t$. A point with old-frame coordinates $p$ moves by
$\delta(p) = R\,p + t - p$. Since $R$ turns almost only about the vertical, its upper-left
2×2 block $R_{xy}$ is a plane rotation by $\theta$, and the horizontal motion is a rotation about the fixed point $c$
that solves $(I - R_{xy})\,c = t_{xy}$, so

$$\|\delta_{xy}(p)\| = 2 \sin(\theta/2)\, \|p_{xy} - c\| .$$

With the $T_\mathrm{fix}$ found below ($\theta$ = 59.01°, $c$ = (−29.85, −11.73) m), $2\sin(\theta/2)$ = 0.985, so a pose
moves horizontally by almost its distance from $c$, plus 4.89 m vertically. Over the trajectory that is 5.0 m at the
pose nearest $c$, 38 m at the median and 74 m at most. The nearest-neighbour residual of the same poses is 1.8–16.3 m.
A local method such as ICP needs a starting point within its correspondence distance, here 2 m at the coarsest stage,
so the search starts with a global registration that does not need one.

### 4.3 Procedure

`recover_gt.py` aggregates every fifth scan (168 of 839) in the old frame and voxelises the result at 30 cm. FPFH
features (radius 1.5 m) of this cloud are matched to those of the map, and RANSAC on three-point samples (inlier
distance 0.9 m, up to 2 million iterations) finds an initial transform. Point-to-plane ICP then refines it in four
stages, each minimising $\sum_i \big((T s_i - m_i)^\top n_i\big)^2$ over the source points $s_i$ that have a map point
$m_i$, with normal $n_i$, within $d_{\max}$.

A condensed sketch of `fit_fix` in `recover_gt.py`:

```python
o3d.utility.random.seed(0)                       # repeatable RANSAC
g = registration_ransac_based_on_feature_matching(src30, map30, fpfh(src30), fpfh(map30), True, 0.9,
        TransformationEstimationPointToPoint(False), 3, [EdgeLength(0.9), Distance(0.9)], RANSACConvergenceCriteria(2_000_000, 0.9999))
T = g.transformation
for voxel, dmax in ((0.30, 2.0), (0.30, 0.8), (0.10, 0.3), (0.05, 0.12)):
    target = map30 if voxel == 0.30 else map05    # the 10 cm stage also registers to the 5 cm map
    T = registration_icp(aggregate(voxel), target, dmax, T, TransformationEstimationPointToPlane()).transformation
```

The log of the full fit (`results/log_recover.txt`) shows each stage. Fitness is the share of source points with a
match within $d_{\max}$ and the RMSE is taken over those matches, so neither is comparable across stages.

| stage | voxel | $d_{\max}$ | fitness | inlier RMSE |
|---|---:|---:|---:|---:|
| RANSAC | 30 cm | 0.9 m | 0.939 | 24.0 cm |
| ICP 1 | 30 cm | 2.0 m | 0.964 | 27.7 cm |
| ICP 2 | 30 cm | 0.8 m | 0.936 | 15.6 cm |
| ICP 3 | 10 cm | 0.3 m | 0.951 | 5.6 cm |
| ICP 4 | 5 cm | 0.12 m | 0.922 | 4.0 cm |

When each half of the sequence was fitted on its own (section 5.2), the RANSAC result was 10.3 cm and 0.13° from the
final transform for the first half, and 9.4 cm and 0.22° for the second, well within ICP's reach.

### 4.4 The result

```text
T_fix = [ 0.514846627  -0.857282304  -0.000055921  -24.536949816 ]
        [ 0.857282152   0.514846494   0.000631946   19.896866686 ]
        [-0.000512965  -0.000373296   0.999999799    4.888382179 ]
```

That is a rotation of 59.013° about the vertical, with pitch −0.003° and roll −0.036°, and a translation of
(−24.54, 19.90, 4.89) m. A rotation almost purely about the vertical is what A' predicts. No record says that the
old survey was levelled, so this fits A' without confirming it. A rotation of that size, with a 32 m offset, is what two registrations of the same scan stations with a
different origin would produce, for example a different reference station. That remains a hypothesis. The registration
report shipped with the public map lists its 44 setups and their link errors but no station coordinates, so it could not be
checked.

Applying it to the withdrawn file takes a few lines, and the result is `results/cc01_gt-tum_recovered.txt`, all 15 789
poses with the original timestamp strings:

```python
x = np.loadtxt("data/cc01_gt-tum_OLD_cf9d44f.txt")                  # t x y z qx qy qz qw, old map frame
T = np.tile(np.eye(4), (len(x), 1, 1)); T[:, :3, :3] = Rotation.from_quat(x[:, 4:8]).as_matrix(); T[:, :3, 3] = x[:, 1:4]
T = T_fix @ T                                                       # public TLS map frame
out = np.c_[x[:, 0], T[:, :3, 3], Rotation.from_matrix(T[:, :3, :3]).as_quat()]
```

```text
withdrawn  1710752541.055687064 -28.380 28.090 -3.578  -0.0548  0.1201 -0.8357 0.5330
recovered  1710752541.055687064 -63.230 10.027  1.314  -0.1071  0.0774 -0.4649 0.8755
```

The recovered trajectory starts 1.3 m from where christ-church-02 starts (−63.69, 8.78, 1.33). The numbers in this
section and section 4.2 that no pipeline script writes are in `results/investigation_numbers.json`.

A check of the heights failed first. When writing this document I expected the median height of christ-church-02
minus that of the withdrawn file to equal the vertical translation of $T_\mathrm{fix}$, 4.888 m, within 0.3 m. It came
out at 5.551 m. The cause, found with a second test, was my criterion. 82 % of christ-church-01's poses are more than
0.5 m horizontally from any christ-church-02 pose, mostly on lower ground (median height 0.71 m against 1.34 m on the
shared path). Where the two paths meet, the recovered height minus christ-church-02's has a median of −0.9 cm, with 90 %
of values between −4.8 and +2.8 cm. The start heights differ by 4.906 m. The check in `investigation_figs.py` now
compares heights only where the paths meet and passes if that median is within 5 cm of zero, the voxel size of the
map the last ICP stage uses. I wrote that version after seeing the −0.9 cm, so it is not a blind test.

## 5. Testing the correction

A scan that sits on the map after $T_\mathrm{fix}$ shows that the fit converged. It does not show that A is true, since
a registration can pull a drifting trajectory onto the map on average. The residual tests are therefore read against
the control, christ-church-02, which has the same residual floor (section 2.3), and the tests that separate A from B
and C fit or check parts of the sequence separately.

| test | what it checks | rule |
|---|---|---|
| R1 | median residual of the scans the fit used (every fifth) | ≤ 1.5× control |
| R2 | $T_\mathrm{fix}$ fitted on each half separately | halves agree within 2 cm and 0.05° |
| R3 | ICP correction each scan needs from its recovered pose | median ≤ 1.5× control |
| V1 | median and 95th percentile of the residual, all scans | ≤ 1.5× control |
| V1h | V1 on the 670 scans the fit did not use | ≤ 1.5× control |
| V2 | share of scans with residual over 10 cm | ≤ control's share + 1 percentage point |
| V3 | time shift that minimises the residual | within ±10 ms |
| V4 | ICP correction each quarter of the sequence needs | ≤ 2 cm, 0.05°, ICP fitness ≥ 0.5 |

The comparison with the control starts out biased. $T_\mathrm{fix}$ was fitted to this map and the control's
ground truth was not, which favours christ-church-01 in any map-based score. So the control is reported twice. The
raw control uses its accepted ground truth. The fitted control is the same ground truth after the same global and ICP
fit, which moves it by 0.72 cm and 0.003°.

R1–R3 decide whether `recover_gt.py` writes the recovered file at all. V1–V4 check the published file, V1 and V2 on
every scan, V3 on every fourth and V4 on every second scan of each quarter. The scripts' docstrings say the rules were
fixed before the first run. Git cannot confirm this, because each script was first committed together with its
results. V1h and the fitness minimum in V4 were added after the review of 16 December 2026 (section 8), with the
results known, and can only turn a pass into a fail. The thresholds were chosen
without calculating the smallest error each test could reliably detect. They are also loose, since "within 1.5× the control" allows a median
about 1.4 cm worse than the control's, so the measured margins below matter more than the pass marks.

### 5.1 Residual over the whole sequence

![before and after](figs/fig1_before_after.png)

*Every sixth scan on a height slice of the TLS map, placed by the withdrawn file (left) and after $T_\mathrm{fix}$
(right). The blue arrows mark the origin and axes of the old map frame, drawn in the public frame.*

![per-scan residual over time](figs/fig2_residual_vs_time.png)

| all scans with a pose (836 and 583) | christ-church-01, recovered | control, raw | control, fitted | rule |
|---|---:|---:|---:|---|
| median of $r_k$ (V1) | 3.05 cm | 2.83 cm | 2.78 cm | ≤ 1.5× raw control: pass |
| 95th percentile of $r_k$ (V1) | 5.55 cm | 5.63 cm | 5.57 cm | ≤ 1.5× raw control: pass |
| points within 10 cm, median scan | 96.7 % | 95.8 % | | |
| scans with $r_k$ > 10 cm (V2) | 0 % | 1.5 % | | ≤ control + 1 percentage point: pass |
| withdrawn file, median of $r_k$ | 4.89 m | | | |

The recovered sequence is 1.10× the fitted control, a difference of 2.7 mm. In the time series it follows the
control's band for the whole 794 s. Its worst scan is 7.5 cm, at 137 s. The control has nine scans above 10 cm, near
400 s and 540 s, up to 33 cm. I did not investigate those.

With every fifth scan, the set the fit used, R1 gives 3.04 cm against 2.85 cm. The scans the fit did not use (670,
V1h) give 3.05 cm, against 3.07 cm for the fitted ones. They lie between fitted scans, 0.4–4.2 s from the nearest, so
this is a weak hold-out.

### 5.2 Is one transform enough?

B and C predict that different parts of the sequence want different corrections. R2, V4 and R3 test this over half
the sequence, a quarter and a single scan.

R2 fits $T_\mathrm{fix}$ separately on the first and second halves of the sequence, each from its own RANSAC solution.
The two transforms differ by 0.79 cm and 0.012° (rule: ≤ 2 cm and 0.05°). The first version of this repository
started both half-fits from the full-data $T_\mathrm{fix}$, so their agreement could have been inherited from it. That
version gave 0.80 cm. The current one gives 0.79 cm with independent starts, though the evaluation map also changed
between the two (section 8). As a block hold-out, each half was
placed with the transform fitted on the other half only. The median residual is 3.19 cm (second half) and 2.95 cm
(first half), against 3.18 and 2.91 cm with the full $T_\mathrm{fix}$.

V4 splits each sequence into four quarters with equal numbers of scans, 187–203 s long for christ-church-01 and
115–169 s for the control. It registers each quarter, as one block placed by its
ground truth, to the map with ICP and records the correction ICP applies.

![timing curves and per-quarter corrections](figs/inv2_timing_quarters.png)

| | Q1 | Q2 | Q3 | Q4 | largest difference between two quarters |
|---|---:|---:|---:|---:|---:|
| christ-church-01, recovered | 0.37 cm | 0.55 cm | 0.54 cm | 0.43 cm | 0.91 cm |
| control, raw | 1.22 cm | 1.06 cm | 1.23 cm | 1.27 cm | 1.79 cm |
| control, fitted | 0.92 cm | 0.92 cm | 0.52 cm | 1.03 cm | 1.79 cm |

Rotations are at most 0.014° for christ-church-01, and ICP fitness is 0.85–0.97. Drift between quarters would show as
a large difference between quarters' corrections. christ-church-01's quarters differ by at most 0.91 cm, about half
the control's 1.79 cm. The raw control's corrections in z are positive in all four quarters, +0.3 to +1.2 cm. After
the whole-sequence fit, three of the four stay positive. The cause was not investigated.

R3 is the finest scale. It runs ICP from each recovered pose on its own scan (every 15th scan). The median correction
is 5.4 cm and 0.068° for christ-church-01, against 6.2 cm and 0.077° for the raw control. A single scan constrains
its pose poorly, so these values measure the per-scan registration as much as the ground truth. R3 and V2 were run
only against the raw control, so christ-church-01's lower values are partly the fitting advantage described above.

### 5.3 Is there a time offset?

V3 shifts the ground-truth timestamps by −200 to +200 ms (5 ms steps near zero) and recomputes the median residual on
every fourth scan. Hypothesis D predicts a minimum away from zero. The minimum is at +5 ms, but the curve is within
0.5 mm of it from 0 to +10 ms. The control's minimum is at 0 ms, with +5 ms only 0.1 mm higher. At a walking speed of 1.2 m/s, 10 ms is 1.2 cm of
motion, small against a 3 cm residual, so offsets below about 10 ms cannot be resolved. The test can detect
bookkeeping offsets between the trajectory and the clouds. It cannot detect sensor synchronisation errors, because
both carry the same header timestamps.

### 5.4 A different method

In [lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit), every scan is registered to the map
again with a separate point-to-plane Gauss–Newton solver. The audit measures how far each ground-truth pose sits from
its own registration optimum and checks the result on held-out points. At commit `53cd8e4` the median distance is
1.36 cm for the recovered christ-church-01, against 1.66 cm for christ-church-02 and 1.67 cm for keble-college-02, a
sequence from another Oxford Spires site.
That commit scored the previous release of the recovered file, which differs from the current one by at most 0.23 mm
and 0.0002° per pose. The audit uses a different method but is not independent evidence. It has the same author, map and
clouds, and like every map-based test it favours a trajectory fitted to the map. So christ-church-01 being closer than
the accepted sequences is expected and does not make it better. It also skipped 58 of 420 christ-church-01 scans that
had no ground-truth sample within 0.5 ms.

### 5.5 What the remaining red points are

After the fix, 2.5 % of the points in the right panel of the before-and-after figure are 40 cm or more from the map. I
measured where they are on the plotted points (`results/fig1_stats.json`). 89 % have no map point at any height
within 30 cm horizontally, and 83 % lie more than 1 m below the sensor. So most of them are probably ground the TLS survey did
not capture. In the figure they gather along the southern edge of the courtyard, where the control's scans in section
2.3 are red too. The rest were not classified.

### 5.6 Where each explanation stands

| explanation | evidence | status |
|---|---|---|
| A: map frame change only | halves fitted separately agree within 0.79 cm, and each half placed by the other half's fit is at most 0.4 mm worse (R2). The residual is 1.10× the fitted control (V1), but on the fit's own data | supported, within the resolutions below |
| A': levelled surveys | roll and pitch of $T_\mathrm{fix}$ below 0.04° | supported |
| B: drift in the withdrawn trajectory | quarter corrections differ by ≤ 0.91 cm, control 1.79 cm (V4), and halves agree within 0.79 cm (R2) | not detected between quarters, and drift inside a quarter was not tested |
| C: non-rigid map difference | the same tests | not detected at that scale |
| D: timestamp offset | flat minimum from 0 to +10 ms (V3) | not detected above about 10 ms |
| E: clouds in the LiDAR frame | 142.8 cm against 2.82 cm on the control | rejected |
| a different reference station | no station coordinates available | untested |

## 6. What the evidence supports

The withdrawn christ-church-01 trajectory, transformed by one rigid $T_\mathrm{fix}$, places the scans on the public
TLS map as closely as the accepted christ-church-02 ground truth places its own. That holds to about 3 mm in the
median residual against the fitted control, 1 cm between quarters and 10 ms in time. This is what the maintainers'
explanation predicts. The resolutions are read from the control's quarter spread and the shape of the timing curve.
No drift or time offset was injected to confirm that the tests would catch one of that size.

The result does not make the withdrawn trajectory exact. Errors smaller than those resolutions, drift within a
quarter, and any constant error of the withdrawn trajectory (absorbed into $T_\mathrm{fix}$) pass through unchanged.
The evidence comes from christ-church-01 alone, with christ-church-02, a different and shorter path, as the only
control. The recovered file is a corrected coordinate representation of the withdrawn ground truth, not a new ground
truth. It is unofficial, and it should give way
to the maintainers' regenerated trajectory, which it can then help check.

## 7. Recommendations for dataset validation

- Record the map version and frame with every ground-truth file, and keep the transforms between map versions. With
  those, this fault would have been one matrix product
- Score every released trajectory against the released map with a scan-to-map residual, and compare sequences of the
  same site. christ-church-01 scored 4.89 m against 2.83 cm, which a release check would have flagged
- Remember that ATE and relative pose error after alignment cannot see a frame error (section 4.1). Any benchmark that
  uses the map needs a check in the map frame
- State the frame of every released point cloud. Issue #31 suggests it was not obvious, and the wrong choice costs
  1.4 m here
- Stamp ground-truth poses at the cloud times, or document the convention. 121 of 839 scans here have no pose sample
  within 0.5 ms, and the question in issue #55 is still open
- Check readers by byte accounting before trusting their output. A padding field with `COUNT 4` is easy to misread

Open questions remain:

- why the old frame is turned by 59°
- why the raw control's quarters all want an upward correction of up to 1.2 cm
- what the control's outlier scans near 400 s and 540 s are
- whether the withdrawn trajectory drifts within a quarter of the sequence

## 8. Reproducing the investigation

### Environment

Python 3.10.12, NumPy 1.26.4, SciPy 1.15.3, Open3D 0.19.0, Matplotlib 3.8.1, and ffmpeg for the
video. The full recovery takes about 45 minutes on 32 cores. The first version's run needed about 20 GB of RAM.

### Commands

After the downloads of section 2.1:

```bash
python -m unittest discover -s tests -v      # 15 tests with hand-computed answers, no data needed
python smoke_test.py | tee results/log_smoke.txt   # real inputs, small amount, end to end (~25 min)
python traj_check.py                          # section 3.2 (seconds)
python recover_gt.py --every 5                # sections 3.1, 4 and R1-R3 (~45 min)
python verify_fix.py                          # V1-V4, V1h (~9 min)
python make_media.py --audit <lidar-ground-truth-audit>/results   # figures, video, fig1_stats.json
python investigation_figs.py                  # the two figures made for this document
python build_pages.py                         # docs/investigation.html, the web copy of this file (needs pandoc)
```

`smoke_test.py` must pass before a full run. Its criteria are listed in its docstring, and all but two have a known
answer from outside the code. It checks that:

- the inputs hash to the recorded values
- the map size equals the header plus 24 bytes per point
- the 5 cm map has 17.19 M points, as a reviewer's independent implementation found
- the accepted christ-church-02 ground truth places its scans under 5 cm from the map
- the withdrawn file places christ-church-01's scans over 1 m from it
- the recovered file equals $T_\mathrm{fix}$ applied to the withdrawn one (consistency only)
- the pipeline runs end to end on a few scans with no warnings other than known import-time messages, and gives a
  yaw within 0.1° of 59.013° (regression only)

The run of 16 December 2026 passed, and its log is `results/log_smoke.txt`. `recover_gt.py` writes the recovered file
only if R1–R3 pass, and `verify_fix.py` exits with status 1 if any V test fails. `investigation_figs.py` exits with
status 1 if any of its checks F1–F4 fails. All four passed on 16 December 2026, F3 in the rewritten form described in
section 4.4.

### Outputs

| file | content |
|---|---|
| `results/cc01_gt-tum_recovered.txt` | the recovered trajectory, a drop-in for the withdrawn `gt-tum.txt` |
| `results/recover_gt.json` | $T_\mathrm{fix}$, frame test, R1–R3, halves, block hold-out, fitted control |
| `results/verify.json`, `results/per_scan_residuals.csv` | V1–V4 and V1h, per-scan residuals of both sequences |
| `results/traj_check.json` | section 3.2 |
| `results/fig1_stats.json` | section 5.5 |
| `results/investigation_numbers.json` | sections 3.3, 4.2 and 4.4 |
| `results/log_*.txt` | console output of each run |

### Numbers that changed

A review of 16 December 2026 by reviewers who had not seen the earlier conclusions changed
several numbers published before. If you used an earlier version, these are the differences:

| | before | now | why |
|---|---|---|---|
| residual, recovered vs control | 3.16 vs 2.98 cm | 3.05 vs 2.83 cm | the map had been voxelised twice in chunks (13.9 M points instead of 17.19 M), which raised every residual by about 1.3 mm |
| control | raw only | raw and fitted | the raw control was not fitted to the map, which favoured christ-church-01 |
| R2 halves | started from $T_\mathrm{fix}$ | own RANSAC each | the agreement could have been inherited (0.80 → 0.79 cm, so it was not) |
| scans with a pose | 830 | 836 | a query exactly on a sample next to a gap now returns that sample |
| SLAM agreement | evidence the trajectory was right | shape check only | alignment removes the frame error, and the control agrees worse |
| drift | ruled out from each quarter's correction size | quarters differ by ≤ 0.91 cm, control 1.79 cm | the earlier text had no comparison with the control |
| timing | ruled out (minimum at +5 ms) | not resolved below about 10 ms | the curve is flat within 0.5 mm from 0 to +10 ms |
| red points after the fix | 2.6 %, 93 % unscanned | 2.5 %, 89 % | now computed and saved by `make_media.py` |

## References

- Y. Tao, M. Á. Muñoz-Bañón, L. Zhang, J. Wang, L. F. T. Fu and M. Fallon, "The Oxford Spires Dataset: Benchmarking
  Large-Scale LiDAR-Visual Localisation, Reconstruction and Radiance Field Methods," *International Journal of
  Robotics Research*, 2025. [arXiv:2411.10546](https://arxiv.org/abs/2411.10546)
- [ori-drs/oxford_spires_dataset issue #31](https://github.com/ori-drs/oxford_spires_dataset/issues/31) and
  [issue #55](https://github.com/ori-drs/oxford_spires_dataset/issues/55)
- Hugging Face dataset [ori-drs/oxford_spires_dataset](https://huggingface.co/datasets/ori-drs/oxford_spires_dataset):
  revisions `cf9d44f` (withdrawn file), `5db07d0` (removal) and `6dd5b6e` (inputs used here)
- R. B. Rusu, N. Blodow and M. Beetz, "Fast Point Feature Histograms (FPFH) for 3D registration," ICRA 2009
- Y. Chen and G. Medioni, "Object modelling by registration of multiple range images," *Image and Vision Computing*, 1992 (point-to-plane ICP)
- S. Umeyama, "Least-squares estimation of transformation parameters between two point patterns," *IEEE TPAMI*, 1991
- Q.-Y. Zhou, J. Park and V. Koltun, "Open3D: A modern library for 3D data processing," arXiv:1801.09847, 2018
- [lidar-ground-truth-audit](https://github.com/Armanasq/lidar-ground-truth-audit), commit `53cd8e4`

Code is MIT-licensed. The recovered trajectory is derived from the Oxford Spires dataset and shared under its licence,
CC BY-NC-SA 4.0.
