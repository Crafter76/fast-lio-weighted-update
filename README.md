# FAST-LIO weighted update

Repository: <https://github.com/Crafter76/fast-lio-weighted-update> ·
License: GPL-2.0 · Status: verified against upstream `main` `7cc4175d` and
`ROS2` `cc3c9e8b` (last re-checked 2026-12-27).

Per-measurement weights and robust kernels for the iterated error-state Kalman
update of [FAST-LIO](https://github.com/hku-mars/FAST_LIO), applied **inside**
`update_iterated_dyn_share_modified` rather than by scaling the measurement
covariance at the call site.

Upstream FAST-LIO treats every point-to-plane residual as equally reliable: the
covariance `LASER_POINT_COV` (1e-3) is a compile-time constant and there is no
mechanism to attenuate, reject or robustify individual measurements. This patch
adds one:

* **per-measurement weights** `w_i ∈ [0, 1]` (inverse-variance scale,
  `R_i = R / w_i`), supplied by the measurement callback;
* **robust kernels** (Huber, Cauchy) applied to the ratio residuals with
  iteratively reweighted least squares;
* **zero weights** that remove a measurement from the update (square-root
  formulation, no `1/w` singularity);
* a **bit-compatible default**: an empty weight vector reproduces the original
  unweighted update, so existing deployments are unaffected.

The patch touches one file, `include/IKFoM_toolkit/esekfom/esekfom.hpp`, and its
context is identical on the `main` (ROS 1) and `ROS2` branches.

## Repository layout

```
patches/
  fastlio_weighted_update.patch              core: esekfom.hpp (ROS 1 + ROS 2)
  fastlio_weighted_update_demo_ros1.patch    demo node: /lidar_weight (ROS 1)
  fastlio_weighted_update_demo_ros2.patch    demo node: /lidar_weight (ROS 2)
  fastlio_ros2_cxx17.patch                   ROS 2 branch: -std=c++17 (Jazzy+)
docs/
  math.md                                    derivation and numerical notes
  ros2_migration.md                          ROS 1 -> ROS 2 port notes
tests/
  test_weighted_update.cpp                   numeric tests vs closed-form MAP
  run_tests.sh
CITATION.cff                                 citation metadata
```

## Upstream base

| Branch | Commit | Patch context |
|---|---|---|
| `main` (ROS 1, catkin) | `7cc4175d` | `esekfom.hpp` line 1619 |
| `ROS2` (ROS 2, ament) | `cc3c9e8b` | `esekfom.hpp` line 1619 |

`esekfom.hpp` is byte-identical on both branches, so a single core patch serves
both.

## Apply

```bash
# ROS 1
git clone --recursive https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO
git apply /path/to/fastlio_weighted_update.patch
git apply /path/to/fastlio_weighted_update_demo_ros1.patch   # optional demo
catkin_make -DCMAKE_BUILD_TYPE=Release

# ROS 2
git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git fast_lio_ros2
cd fast_lio_ros2
git apply /path/to/fastlio_weighted_update.patch
git apply /path/to/fastlio_weighted_update_demo_ros2.patch   # optional demo
git apply /path/to/fastlio_ros2_cxx17.patch                  # needed on Jazzy+
colcon build --symlink-install
```

Check without building:

```bash
git apply --check fastlio_weighted_update.patch
```

The `--recursive` flag matters: `include/ikd-Tree` is a git submodule.

## Using weights

FAST-LIO's measurement callback fills `dyn_share_datastruct`, which now carries
a weight vector:

```cpp
void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    // ... residual and Jacobian assembly ...

    // One weight per valid point, in [0, 1]. 1.0 = full trust.
    ekfom_data.weights = Eigen::Matrix<double, Eigen::Dynamic, 1>::Constant(
        effct_feat_num, channel_weight);
}
```

Any weighting policy fits here: a global channel weight driven by a degradation
detector, a per-sector attenuation, a per-beam reliability map, or a function of
range. The update multiplies the measurement information by `w_i`; the effective
standard deviation is `sigma_i = sigma / sqrt(w_i)`.

`w_i = 1` is the vanilla filter, `w_i = 0.25` doubles the standard deviation,
`w_i = 0` removes the point. Non-finite and negative values are treated as zero.

## Robust kernels

```cpp
kf.set_robust_kernel(esekfom::ROBUST_KERNEL_HUBER, 1.345);   // or

kf.set_robust_kernel(esekfom::ROBUST_KERNEL_CAUCHY, 2.385);
```

The kernel is applied to the standardized residual `z_i = |h_i| / sigma_i`
inside every iteration (IRLS), so it also reacts to gross outliers produced by
moving objects or by a wrong data association. Kernel weights multiply the prior
weights and never exceed 1, i.e. the robust pass can only down-weight.

## Demo node

The optional demo patches add:

| Interface | Type | Meaning |
|---|---|---|
| `/lidar_weight` (subscribe) | `std_msgs/Float32` | channel weight, clamped to [0, 1] |
| `mapping/robust_kernel` (ROS 1) / `mapping.robust_kernel` (ROS 2) | `int` | 0 none, 1 Huber, 2 Cauchy |
| `mapping/robust_tuning` (ROS 1) / `mapping.robust_tuning` (ROS 2) | `double` | kernel threshold in sigma |

```bash
rostopic pub -1 /lidar_weight std_msgs/Float32 "data: 0.25"     # ROS 1
ros2 topic pub --once /lidar_weight std_msgs/msg/Float32 "{data: 0.25}"  # ROS 2
```

The demo applies the weight uniformly to all residuals of the scan. Per-point
policies are a matter of replacing the `Constant` call above.

## Tests

The numeric tests link against the patched header and a 23-DOF toy state whose
measurement Jacobian has the same 12-column layout as FAST-LIO's. Because the
toy model is linear, the iterated update reduces to a closed-form MAP estimate
that the tests recompute independently with Eigen.

```bash
cd tests && ./run_tests.sh
# macOS with Homebrew Boost:
CXXFLAGS="-I/opt/homebrew/include" ./run_tests.sh
```

Covered:

1. uniform weights reproduce the unweighted update (1e-10);
2. fractional weights reproduce the MAP estimate, gain form (`dof < n`);
3. the `dof > n` information-form branch reproduces the MAP estimate;
4. `w_i = 0` removes a measurement; all-zero weights keep the prior; NaN equals zero;
5. Huber and Cauchy suppress a single 50-sigma outlier;
6. the robust kernel is neutral on clean data.

Result on the bundled case: `|x - x_true|` = 12.59 (plain), 0.73 (Huber),
0.079 (Cauchy); 11 checks, 0 failures.

## Verified on

* **ROS 2 Jazzy**, Ubuntu 24.04, aarch64 (**Raspberry Pi 5**, 4 cores): the
  patched ROS 2 branch builds with `colcon` against `livox_ros_driver2`
  (2 min 10 s, 4 workers) and runs on a recorded Mid-360 bag at 10 Hz with the
  `/lidar_weight` topic live (see `docs/verification.md`).
* macOS arm64 / clang, Eigen 5: numeric tests.
* Patch application checked with `git apply --check` on pristine upstream
  checkouts of both branches.

## Weight semantics versus sigma scaling

If a policy is specified as "sigma multiplied by `s`" (as in the chapter 4
experiments, where the lidar factor noise is scaled by `s`), the corresponding
weight is

```
w = 1 / s^2
```

because the weight divides the covariance, not the standard deviation:
`R_eff = R / w = R s^2`. A factor `s = 10` is `w = 0.01`.

## Limitations

* The core patch changes only the update; it does not inject degradations, and
  it does not decide when to attenuate. That policy stays with the caller.
* Robust kernels reweight the residuals of the current linearization; the Huber
  kernel keeps the problem convex, Cauchy is redescending and can have local
  minima, as usual in IRLS.
* The weighted path is dense by design: `Hᵀ W H` has no sparse shortcut, so
  with `USE_sparse` defined the update falls back to dense matrices. This is not
  a regression: `USE_sparse` does not compile in upstream `esekfom.hpp` at all —
  the sparse branch of `update_iterated_dyn_share_modified` references
  undeclared `K_`, `P_inv` and `HTH` (checked with `-DUSE_sparse
  -fsyntax-only`). FAST-LIO's default build never defines it.
* The demo uses a file-scope `std::atomic<double>` as a lock-free hand-off
  between the ROS callback thread and the mapping loop. It is the smallest safe
  interface, not a general configuration API; an upstream merge may prefer a
  parameter service or a queue.
* The core patch does not log anything: no `printf`/`std::cerr` was added to the
  header-only library, so it cannot pollute a consumer's logs.
* The demo patches are ROS 1 / ROS 2 specific; the core patch is not.

## License

The patch modifies GPL-2.0 code and is distributed under the same license; see
`LICENSE`.

## Citation

If this patch is useful in academic work, please cite the upstream FAST-LIO
papers:

```bibtex
@article{xu2022fast,
  title   = {FAST-LIO2: Fast Direct LiDAR-Inertial Odometry},
  author  = {Xu, Wei and Cai, Yixi and He, Dongjiao and Lin, Jiarong and Zhang, Fu},
  journal = {IEEE Transactions on Robotics},
  volume  = {38},
  number  = {4},
  pages   = {2053--2073},
  year    = {2022},
  doi     = {10.1109/TRO.2022.3141876}
}
```

See also `CITATION.cff`.
