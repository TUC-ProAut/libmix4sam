---
venue: RAL
year: 2021
repo: TUC-ProAut__libmix4sam
url: https://github.com/TUC-ProAut/libmix4sam
commit: 6a7dac7
paper: Advancing Mixture Models for Least Squares Optimization
languages: C++, MATLAB, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/psr2d_montecarlo.py
base_image: ubuntu:22.04
gpu_required: "no"
data: synthetic (bundled example points; Monte Carlo point sets generated at run time)
demo: builds GTSAM 4.2a9 + libmix4sam (C++ and Python wrapper), runs the C++ and Python testPsr2DFactor examples against their ground truth, then a 50-run Monte Carlo 2D point-set registration comparing MaxMix / SumMix / MaxSumMix (Python port of the paper's MATLAB setup)
run_command: docker build --progress=plain -t osrr/tuc-proaut__libmix4sam:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/tuc-proaut__libmix4sam:demo
result: partial
result_detail: "C++ and Python examples recover Pose2(0.25,-0.25,0.18) exactly; Monte Carlo 2D PSR (500 runs): MaxSumMix RMSE 0.100 m / 1.31 deg, 6.6 iters, NEES 4.8; SumMix 0.102 m / 1.34 deg, 22 iters, NEES 0.64; MaxMix 0.117 m / 1.50 deg, 5.0 iters, NEES 6.3; paper's MATLAB experiments not run (need MATLAB + GTSAM MATLAB toolbox)"
fixes: GTSAM 4.2a9 built with the repo's gtsamConfig.cmake but MATLAB toolbox off; libmix4sam against system-installed GTSAM with MATLAB wrapper off; libeigen3-dev added because the system-GTSAM CMake branch calls find_package(Eigen3); make install for liblibmix4sam.so; own Python port of genPsr2DProblem/optimizePsr2DProblem for the Monte Carlo
image_size: 1.15 GB
build_minutes: 9
work_minutes: 45
date: "2026-12-19"
---

## Summary

libmix4sam extends GTSAM with Gaussian-mixture noise models (MaxMix, SumMix and the paper's
MaxSumMix) and point-set-registration / radar Doppler factors. The repo has no Dockerfile;
I added one (Ubuntu 22.04, Python 3.10) that builds GTSAM 4.2a9 using the repository's
`gtsamConfig.cmake` preload (MATLAB toolbox switched off) and then libmix4sam with its C++
example and pybind11 Python wrapper. The default container command runs the C++ and Python
`testPsr2DFactor` examples (both recover the ground-truth pose exactly) and a small Monte Carlo
2D point-set registration that compares the three mixture implementations. This Monte Carlo is a
simplified Python port of the paper's MATLAB experiment code. All runs were CPU only
(`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, `make -j3`).

The paper's own experiments (MATLAB `runPsr2DExperiment` / `runRadarExperiment` with
`parfor`) need MATLAB, the GTSAM MATLAB mex toolbox and the Parallel Computing Toolbox. They
were not run, so the result is `partial`.

## Repository

- C++ library (`libmix4sam/robust/NoiseModelNew.*`, `libmix4sam/registration/{PsrFactor,RadarDopplerFactor}.*`), CMake built on GTSAM's CMake tools; wrapper interface `libmix4sam.i` (GTSAM `wrap`: pybind11 Python and MATLAB mex).
- `examples/testPsr2DFactor.cpp`, `python/examples/testPsr2DFactor.py`, `matlab/libmix4sam/tests/testPsr2DFactor.m`: the same 4-point 2D registration example.
- `matlab/+libmix4sam/+registration/`: experiment generators / runners / evaluation for the paper (2D PSR and radar ego-motion), all MATLAB, using the GTSAM MATLAB toolbox, `parfor`, `RandStream`, `inputParser`.
- README asks for GTSAM 4.2a9, built with `cmake -C gtsamConfig.cmake`. It notes that the published numbers used the GTSAM 4.0 `LevenbergMarquardtOptimizer.cpp`, because the stopping criterion changed later.

## Steps

1. Read README, CMake files, wrapper interface, examples and the MATLAB experiment code. No NN training anywhere.
2. Wrote `Dockerfile`: apt toolchain + Boost + Python 3.10, `numpy<2`, `pyparsing<3.2`; GTSAM 4.2a9 cloned and configured with `-C gtsamConfig.cmake -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF -DGTSAM_PYTHON_VERSION=3.10`, `make -j3 install` + `make python-install` (about 7 min). Then libmix4sam configured with `-DUSE_LOCAL_GTSAM_BUILD=OFF -DUSE_LOCAL_GTSAM_INSTALL=OFF -DLIBMIX4SAM_BUILD_MATLAB_WRAP=OFF`.
3. First build: GTSAM fine, libmix4sam configure failed:
   `Could not find a package configuration file provided by "Eigen3"`. The system-GTSAM branch of the top-level CMakeLists calls `find_package(Eigen3 REQUIRED)`. Fix: separate `apt-get install libeigen3-dev` layer (keeps the GTSAM layer cached).
4. Second build: library, example and Python wrapper compiled and pip-installed, but my `cp build/liblibmix4sam.so` failed (the library is in a subfolder). Replaced it with `make install` (installs `/usr/local/lib/liblibmix4sam.so` + headers).
5. Wrote `docker/run_demo.sh` (examples + pose check against the ground truth, temp output dir) and `docker/psr2d_montecarlo.py`, a port of `genPsr2DProblem` defaults: 10 landmarks in a 10 x 10 m square, 40 % turned into 3-point clusters (std 0.1 m), polar noise 3 deg / 0.2 m converted to Cartesian covariances, transformation x,y in [-0.5,0.5] m, theta in [-20,20] deg, zero init. The port uses `optimizePsr2DProblem` without scaling or outlier model and LM with default parameters. The script reports RMSE, convergence rate (err < 0.5 m and < 2 deg), LM iterations and mean NEES (ideal 3). The image runs as non-root user `demo`; this was tested.
6. Octave route: not attempted for the experiments. The GTSAM MATLAB wrapper is generated mex + MATLAB classdef code for MATLAB (`matlab_wrap`, needs `Matlab_MEX_COMPILER`), and the experiment scripts use `parfor`/`gcp`/`RandStream`. The Python/C++ path was used instead.

## Result

Default run (50 Monte Carlo runs, seed 123), about 1.5 s:

```
[demo] 1/3 C++ example examples/testPsr2DFactor.cpp
Initial error: 239.479584, values: 1
   0  1.359478e+01    2.26e+02    1.00e-05     1    1.55e-04
   1  1.055623e+01    3.04e+00    1.00e-06     1    3.13e-05
   2  1.055623e+01    1.90e-08    1.00e-07     1    2.17e-05
Value 1: (gtsam::Pose2)
(0.25, -0.25, 0.18)
[demo]   estimate (0.2500, -0.2500, 0.1800) vs ground truth (0.25, -0.25, 0.18): max abs error 0.00e+00
[demo] 2/3 Python example python/examples/testPsr2DFactor.py
[demo]   estimate (0.2500, -0.2500, 0.1800) vs ground truth (0.25, -0.25, 0.18): max abs error 0.00e+00
[demo] 3/3 Monte Carlo 2D point-set registration (MaxMix / SumMix / MaxSumMix)
[demo] Monte Carlo 2D PSR: 50 runs, seed 123
      impl  RMSE_t[m]  RMSE_r[deg]  conv%  iters  meanNEES  time[s]
    MaxMix     0.1076       1.3128   84.0   5.24     5.140     0.09
    SumMix     0.0952       1.1957   90.0  23.56     0.330     0.65
 MaxSumMix     0.0954       1.1225   96.0   6.56     3.982     0.13
[demo] RESULT: PASS
```

Larger run (`-e DEMO_MC_RUNS=500 -e DEMO_SEED=7`):

```
      impl  RMSE_t[m]  RMSE_r[deg]  conv%  iters  meanNEES  time[s]
    MaxMix     0.1173       1.4981   85.8   4.97     6.284     0.85
    SumMix     0.1020       1.3418   90.8  22.25     0.637     6.39
 MaxSumMix     0.1001       1.3071   90.0   6.64     4.833     1.26
```

The comparison with the paper is only qualitative, and it agrees with the paper's argument.
MaxSumMix is as accurate as SumMix (slightly better here). It needs about 3x fewer LM iterations,
about as many as MaxMix. Its covariance is more credible than MaxMix's (NEES closer to 3):
MaxMix is overconfident and SumMix is too conservative. The paper's own figures/tables were not
recomputed.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TUC-ProAut__libmix4sam.git
cd TUC-ProAut__libmix4sam
docker build --progress=plain -t osrr/tuc-proaut__libmix4sam:demo .
docker run --rm --cpus=3 osrr/tuc-proaut__libmix4sam:demo
# larger Monte Carlo, CSV kept on the host:
docker run --rm --cpus=3 -e DEMO_MC_RUNS=500 -e DEMO_OUTPUT_DIR=/out -v <out>:/out osrr/tuc-proaut__libmix4sam:demo
```

(On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is needed.)
The output directory must be writable by the container user (`demo`, uid 1000).

## Limitations / notes

- The paper's experiments (MATLAB, GTSAM MATLAB toolbox, Parallel Computing Toolbox) were not run; there is no MATLAB licence, and the mex-based wrapper is not usable from Octave. The radar ego-motion experiments (`RadarDopplerFactor`) are not exercised by the demo. The factor is compiled and wrapped, but the experiment data/generator is MATLAB-only.
- The Monte Carlo is my simplified Python port: no landmark-set repetition, no scaling, no outlier model and a different random generator than MATLAB `RandStream`, so the numbers are not comparable one-to-one with the paper.
- GTSAM 4.2a9 is used as the README recommends. The published numbers used the GTSAM 4.0 LM stopping criterion, which was not patched in.
- MATLAB wrappers are disabled in both GTSAM and libmix4sam (`GTSAM_INSTALL_MATLAB_TOOLBOX=OFF`, `LIBMIX4SAM_BUILD_MATLAB_WRAP=OFF`).
- Build: `make -j3`; runs with `--cpus=3`, CPU only (host GPU unavailable and not needed).

## Reviewer note (2026-12-19)
Verified against the run log of the 500-run Monte Carlo (MaxMix 0.1173 m / 1.50 deg / 4.97 it / NEES 6.28; SumMix 0.1020 / 1.34 / 22.25 / 0.64; MaxSumMix 0.1001 / 1.31 / 6.64 / 4.83; `[demo] RESULT: PASS`). The default run also passes. Partial stands: the paper's MATLAB experiments (GTSAM MATLAB toolbox, parfor) were not run. The Monte Carlo is the agent's simplified Python port of the problem generator, so it is a qualitative check only (MaxSumMix as accurate as SumMix with about 3x fewer iterations; MaxMix overconfident, SumMix conservative).
