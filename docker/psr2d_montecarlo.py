"""Small Monte Carlo 2D point-set registration with libmix4sam (headless).

A simplified Python port of matlab/+libmix4sam/+registration/genPsr2DProblem.m
and optimizePsr2DProblem.m (the paper's 2D point-set registration setup):
10 landmarks in a 10 m x 10 m square, 40 % of them turned into clusters of
3 points (std 0.1 m), polar measurement noise (3 deg, 0.2 m), random
transformation (x, y in [-0.5, 0.5] m, theta in [-20, 20] deg), zero
initialisation. The fixed point set is modelled as a GMM and every point of
the current set gets a Psr2DPriorFactor with the chosen mixture noise model
(MaxMix, SumMix or MaxSumMix). Reports accuracy, iterations and covariance
credibility (mean NEES, ideal value 3) per implementation.

Environment variables: DEMO_MC_RUNS (default 50), DEMO_SEED (default 123),
DEMO_OUTPUT_DIR (optional; a CSV with all estimates is written there).
"""
import csv
import os
import sys
import time

import gtsam
import libmix4sam
import numpy as np

IMPLEMENTATIONS = ("MaxMix", "SumMix", "MaxSumMix")
SIGMA_PHI = 3.0 * np.pi / 180.0
SIGMA_R = 0.2


def make_landmarks(rng, amount=10, size=10.0, cluster_frac=0.4, cluster_n=3, cluster_std=0.1):
    pts = rng.random((amount, 2)) * size - size / 2.0
    idx = rng.permutation(amount)[: int(round(amount * cluster_frac))]
    extra = []
    for i in idx:
        for _ in range(cluster_n - 1):
            extra.append(pts[i] + rng.standard_normal(2) * cluster_std)
    if extra:
        pts = np.vstack([pts, np.array(extra)])
    return pts


def polar_cov(p):
    r = max(np.hypot(p[0], p[1]), 1e-3)
    phi = np.arctan2(p[1], p[0])
    jac = np.array([[-r * np.sin(phi), np.cos(phi)], [r * np.cos(phi), np.sin(phi)]])
    return jac @ np.diag([SIGMA_PHI ** 2, SIGMA_R ** 2]) @ jac.T


def noisy_view(rng, pts):
    """Return noisy measurements and covariances of world points pts (sensor frame)."""
    meas, covs = [], []
    for p in pts:
        c = polar_cov(p)
        meas.append(p + np.linalg.cholesky(c) @ rng.standard_normal(2))
        covs.append(c)
    return meas, covs


def optimize(fixed, fixed_cov, current, current_cov, impl, init):
    ref = libmix4sam.Mixture()
    for p, c in zip(fixed, fixed_cov):
        ref.add(libmix4sam.MixComponent(gtsam.noiseModel.Gaussian.Covariance(c), 1.0 / len(fixed), p))
    noise = getattr(libmix4sam.noiseModelNew, impl).Create(ref)
    graph = gtsam.NonlinearFactorGraph()
    for p, c in zip(current, current_cov):
        graph.add(libmix4sam.Psr2DPriorFactor(1, p, gtsam.Point2(0, 0), noise,
                                              gtsam.noiseModel.Gaussian.Covariance(c)))
    values = gtsam.Values()
    values.insert(1, init)
    params = gtsam.LevenbergMarquardtParams()
    optimizer = gtsam.LevenbergMarquardtOptimizer(graph, values, params)
    result = optimizer.optimizeSafely()
    pose = result.atPose2(1)
    cov = gtsam.Marginals(graph, result).marginalCovariance(1)
    return np.array([pose.x(), pose.y(), pose.theta()]), cov, optimizer.iterations()


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def main():
    runs = int(os.environ.get("DEMO_MC_RUNS", "50"))
    seed = int(os.environ.get("DEMO_SEED", "123"))
    rng = np.random.default_rng(seed)
    rows = []
    stats = {k: {"et": [], "er": [], "it": [], "nees": [], "t": 0.0} for k in IMPLEMENTATIONS}
    for run in range(runs):
        world = make_landmarks(rng)
        gt = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5),
                       rng.uniform(-20, 20) * np.pi / 180.0])
        gt_pose = gtsam.Pose2(*gt)
        fixed, fixed_cov = noisy_view(rng, world)
        cur_true = [gt_pose.transformTo(gtsam.Point2(*p)) for p in world]
        current, current_cov = noisy_view(rng, np.array(cur_true))
        for impl in IMPLEMENTATIONS:
            t0 = time.perf_counter()
            est, cov, iters = optimize(fixed, fixed_cov, current, current_cov, impl, gtsam.Pose2())
            stats[impl]["t"] += time.perf_counter() - t0
            err = est - gt
            err[2] = wrap(err[2])
            nees = float(err @ np.linalg.solve(cov, err))
            s = stats[impl]
            s["et"].append(np.hypot(err[0], err[1]))
            s["er"].append(abs(err[2]) * 180.0 / np.pi)
            s["it"].append(iters)
            s["nees"].append(nees)
            rows.append([run, impl, *gt, *est, iters, nees])

    print(f"[demo] Monte Carlo 2D PSR: {runs} runs, seed {seed}")
    print(f"{'impl':>10} {'RMSE_t[m]':>10} {'RMSE_r[deg]':>12} {'conv%':>6} {'iters':>6} {'meanNEES':>9} {'time[s]':>8}")
    ok = True
    for impl in IMPLEMENTATIONS:
        s = stats[impl]
        et, er = np.array(s["et"]), np.array(s["er"])
        conv = 100.0 * np.mean((et < 0.5) & (er < 2.0))
        print(f"{impl:>10} {np.sqrt(np.mean(et ** 2)):10.4f} {np.sqrt(np.mean(er ** 2)):12.4f} "
              f"{conv:6.1f} {np.mean(s['it']):6.2f} {np.mean(s['nees']):9.3f} {s['t']:8.2f}")
        ok = ok and conv >= 50.0 and np.all(np.isfinite(s["nees"]))

    out_dir = os.environ.get("DEMO_OUTPUT_DIR")
    if out_dir:
        path = os.path.join(out_dir, "psr2d_montecarlo.csv")
        with open(path, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["run", "impl", "gt_x", "gt_y", "gt_theta", "x", "y", "theta", "iterations", "nees"])
            w.writerows(rows)
        print(f"[demo] wrote {path}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
