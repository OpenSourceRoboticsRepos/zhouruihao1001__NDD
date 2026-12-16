# CLAUDE.md

## What this is

NDD (Zhou, He, Zhang, Lin, Guan, "NDD: A 3D Point Cloud Descriptor Based on Normal Distribution for Loop
Closure Detection", IROS 2022, arXiv 2209.12513): a global LiDAR descriptor for loop closure detection. Each
scan is voxel-downsampled (0.75 m), yaw-normalised with PCA, split into a polar grid (N_r = 20 rings x
N_s = 60 sectors, 80 m range) and every cell with more than 4 points is summarised by a 3-D normal
distribution: its differential entropy and its probability density score. The two 20x60 layers stacked
form the (2x20)x60 descriptor. Matching: column-wise sums give a rotation alignment key (best circular
shift by cosine similarity), then the correlation coefficient of the aligned full descriptors is the
similarity (paper loop threshold 0.65). The "1-scale" NDD-P variant uses the score layer only.

## Layout

- `NDD_demo.m` - upstream demo: descriptors of KITTI 08 scans 1684 and 209 (a reverse-direction revisit),
  prints `[similarity distance]`, shows the descriptor image (`data_dir = '.\data\'`, Windows path).
- `src/` - `NDD.m` (two-layer descriptor), `NDD_P.m` (score only), `corr_sim.m` / `corr_sim_P.m`
  (alignment + correlation similarity), `readBin.m` (KITTI .bin -> `pointCloud`, z + 1.73 m), `indd.m`
  (SVD variant, unused; file name and function name `INDD` differ), `deg2utm.m`, `XY2Theta.m` (unused helpers).
- `data/001684.bin`, `data/000209.bin` - bundled KITTI 08 Velodyne scans (float32 x, y, z, intensity).
- `cpp/include/` - headers only (`NDD.h`: `NDDManager` class modelled on Scan Context, KD-tree via
  nanoflann, `DIST_THRES = 0.35`); there is no C++ implementation or build file in the repo.

## Dependencies

MATLAB with the Computer Vision Toolbox (`pointCloud`, `pcdownsample`), Statistics Toolbox (`pca`) and Image
Processing Toolbox (`mean2`). No neural networks, no training.

## Docker (replication)

- `Dockerfile` (`ubuntu:22.04`, apt `octave` 6.4, `gnuplot-nox`, `fonts-freefont-otf`): runs the MATLAB code
  in GNU Octave. `docker/octave_shims/` adds minimal stand-ins for the toolbox functions (appended at the end of
  the path, so a real implementation wins if present): `pointCloud` (struct with `Location`), `pcdownsample`
  (`'gridAverage'` only: voxel grid anchored at the cloud minimum, mean per voxel), `pca` (sorted covariance
  eigenvectors, MATLAB sign convention), `mean2`.
- Also fetches six KITTI 00 scans (Patchwork++ repo, pinned commit, ~12 MB) into `/opt/ndd_negatives` as
  non-loop controls.
- `docker/run_demo.m` (default `CMD`, runs as non-root user `ndd`): writes a Linux copy of `NDD_demo.m` (only
  the data path changed) to the output dir and `run()`s it, saves the descriptor image with `imwrite`, then
  compares the loop pair with the non-loop scans, checks rotation invariance (yaw 45/90/180/270 deg) and prints
  `[demo] RESULT: PASS|FAIL`. Output dir: `$NDD_OUT` or a temp dir; negatives dir: `$NDD_NEG_DIR`.

```bash
docker build -t ndd .
docker run --rm ndd
docker run --rm -v "$PWD/out:/out" -e NDD_OUT=/out ndd     # keep ndd_000209.png
```

Runtime ~2 s on CPU. Note: the similarity depends on the voxel-grid anchoring of `pcdownsample` (shifting
the grid by a fraction of a voxel moves the loop-pair similarity between about 0.53 and 0.63), so values can
differ from MATLAB's.
