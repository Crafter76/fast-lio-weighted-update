# Verification log

Everything below was executed on 2026-11-08 and re-checked on 2026-12-27.
On the re-check upstream was unchanged (`main` `7cc4175d`, `ROS2` `cc3c9e8b`),
all patches still applied cleanly, the numeric tests passed again on macOS
arm64 (11 checks, 0 failures) and on the Raspberry Pi 5 aarch64, and the
`colcon` build on the Pi succeeded again (2 min 16 s, 4 workers). Commands are given so that each
result can be reproduced.

## 1. Patch application (pristine checkouts)

Upstream snapshots were taken from the GitHub tarballs of `main` (`7cc4175d`)
and `ROS2` (`cc3c9e8b`), plus the `ikd-Tree` submodule (`fast_lio` branch).

```
$ cd pristine-main && git init -q .
$ git apply --check fastlio_weighted_update.patch
$ git apply --check fastlio_weighted_update_demo_ros1.patch
core patch: clean on ROS1
ros1 demo: clean
```

```
$ cd pristine-ros2 && git init -q .
$ git apply --check fastlio_weighted_update.patch
$ git apply --check fastlio_weighted_update_demo_ros2.patch
$ git apply --check fastlio_ros2_cxx17.patch
core patch: clean on ROS2
ros2 demo: clean
```

The patched `esekfom.hpp` is identical on both branches after applying the core
patch (`sha1 bfedf3be…`).

## 2. Numeric tests

### macOS arm64, clang, Eigen 5.0.1

```
$ cd tests && ./run_tests.sh
FAST-LIO weighted update tests
state DOF: 23, jacobian cols: 12
[1] uniform weights == unweighted path
[2] fractional per-measurement weights == MAP (dof < n)
[3] dof > n branch (information form) == MAP
[4] zero weight excludes a measurement
[5] Huber/Cauchy kernels suppress a single outlier
    |x-x_true|: plain 1.259e+01, huber 7.332e-01, cauchy 7.896e-02
[6] robust kernel is neutral on clean data
11 checks, 0 failures
```

### Raspberry Pi 5, aarch64, g++ 13, Eigen 3.4.0

```
$ g++ -std=c++14 -O2 -w -I FAST_LIO/include -I /usr/include/eigen3 test_weighted_update.cpp
$ ./test_weighted_update
FAST-LIO weighted update tests
state DOF: 23, jacobian cols: 12
[1] uniform weights == unweighted path
...
    |x-x_true|: plain 1.269e+01, huber 7.359e-01, cauchy 6.978e-02
11 checks, 0 failures
```

## 2b. `USE_sparse` is not a working configuration upstream

`esekfom.hpp` contains a commented-out `//#define USE_sparse`. Compiling the
pristine upstream header with the macro enabled fails before any patch code is
reached:

```
$ c++ -std=c++14 -fsyntax-only -DUSE_sparse -I <pristine include> test_weighted_update.cpp
esekfom.hpp:1769:5: error: use of undeclared identifier 'K_'
esekfom.hpp:1771:40: error: use of undeclared identifier 'P_inv'
esekfom.hpp:1771:77: error: use of undeclared identifier 'HTH'
```

The sparse branch of `update_iterated_dyn_share_modified` is dead code: it
references variables declared in the dense branch. The weighted path therefore
does not "lose" sparse support — it is dense because the dense configuration is
the only one that compiles.

## 3. Build: ROS 2 Jazzy on Raspberry Pi 5

Host: Ubuntu 24.04.5, aarch64, 4 cores, 8 GB; ROS 2 Jazzy; PCL 1.14;
`livox_ros_driver2` built from source in a separate workspace with
Livox-SDK2 installed in `/usr/local`.

```
$ source /opt/ros/jazzy/setup.bash
$ source ~/ws_livox/install/setup.bash
$ source ~/fastlio_weighted_ws/install/setup.bash
$ cd ~/fastlio_weighted_ws
$ colcon build --parallel-workers 4
Starting >>> FAST_LIO
Finished <<< fast_lio [2min 10s]
Summary: 1 package finished [2min 10s]
```

Only warnings: the upstream `boost/bind.hpp` deprecation note and an
`mtkmath.hpp` ABI note for `std::pair<double,double>` under C++17. No errors.

Without `fastlio_ros2_cxx17.patch` the build fails in `rclcpp` headers:

```
error: 'is_convertible_v' is not a member of 'std'
```

## 4. Runtime smoke test on a recorded Mid-360 bag

Bag: `window1` (146 Livox CustomMsg + 2926 Imu, 14.6 s, mcap).

```
$ ros2 run fast_lio fastlio_mapping --ros-args \
      --params-file config/mid360.yaml &
$ ros2 bag play ~/bags/window1 &
$ ros2 topic pub -1 /lidar_weight std_msgs/msg/Float32 "{data: 0.25}"
$ ros2 topic pub -1 /lidar_weight std_msgs/msg/Float32 "{data: 1.0}"
```

```
[INFO] [laser_mapping]: p_pre->lidar_type 1
[INFO] [laser_mapping]: Node init finished.
IMU Initial Done
[INFO] [laser_mapping]: Initialize the map kdtree

$ ros2 topic hz /Odometry
average rate: 10.003
average rate: 10.001
average rate: 10.000
```

`/Odometry` is published at 10 Hz, the weight topic is accepted during the run,
and the log contains no errors, aborts or segmentation faults.

## 5. A/B: does the weight change the estimate?

Same bag, two runs, odometry sampled from `/Odometry` (`pose.pose.position`);
in the second run `/lidar_weight` was published at 5 Hz with `data: 0.01`.

| Run | samples | final position (m) | trajectory length (m) |
|---|---|---|---|
| `w = 1.0` (vanilla) | 139 | (-0.0298, -0.0356, -0.0287) | 0.4059 |
| `w = 0.01` (lidar nearly off) | 139 | (-0.0296, -0.0146, -0.0185) | 0.1997 |

Final positions differ by 0.023 m and the path length halves: with the lidar
down-weighted the trajectory becomes IMU-driven and much smoother. The window is
nearly static, so the absolute numbers are small — the point of the test is that
the topic has a measurable effect end to end.

## 6. Known caveats

* `FAST_LIO/Log` must exist for the node to open `Log/pos_log.txt`; the upstream
  tarball ships it, a fresh clone may not.
* `runtime_pos_log_enable: true` is required for the per-frame `pos_log.txt`
  dump; the A/B comparison above uses `/Odometry` instead.
* The bags on the stand are short (15 s) and were recorded with the robot almost
  stationary; they validate the plumbing, not the odometry accuracy.
