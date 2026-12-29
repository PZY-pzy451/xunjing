# Copied SLAM engine snapshot — provenance (v0.2.0)

These files are a **verbatim snapshot** of the project's pure-C++17 research engine, copied
into the Android project so the mobile build is self-contained and does not modify
`xunjing/slam-research/stereo-inertial-iekf`.

| Item | Value |
|---|---|
| Upstream root | `D:\视觉仓储\xunjing\slam-research\stereo-inertial-iekf` |
| Copied at | 2026-12-27 ~23:04 Asia/Shanghai (task-7) |
| Upstream engine version | `0.1.0` (research prototype, synthetic closed-loop replay) |
| Local modifications | **None** — all 11 files copied byte-for-byte; hashes in [`COPIED_FILES.sha256`](COPIED_FILES.sha256) matched source at copy time |
| Upstream license file | none present in upstream tree; project-internal research code, copied only for internal Android integration |

## Copied files (11)

```
include/xunjing/slam/engine.hpp
include/xunjing/slam/types.hpp
include/xunjing/slam/math/so3.hpp
include/xunjing/slam/imu/imu_propagation.hpp
include/xunjing/slam/map/ikd_tree.hpp
include/xunjing/slam/fusion/ieskf.hpp
include/xunjing/slam/fusion/point_to_plane.hpp
include/xunjing/slam/vision/depth_frontend.hpp
include/xunjing/slam/vision/sgbm_stereo.hpp
src/fusion/engine.cpp
src/vision/sgbm_stereo.cpp
```

SHA-256 + byte size for each file: see [`COPIED_FILES.sha256`](COPIED_FILES.sha256).

## What is NOT copied / not compiled

- Upstream `tests/`, `tools/`, `CMakeLists*.txt`, `build/` artifacts and Isaac/EuRoC drivers: not needed.
- **OpenCV is not installed or linked on Android.** `src/vision/sgbm_stereo.cpp` is compiled
  without `XUNJING_HAVE_OPENCV`, i.e. as the upstream stub (`sgbmAvailable() == false`,
  `SGBMDisparity` throws if used). The synthetic depth front-end + IESKF + ikd-Tree path
  does not use OpenCV. The JSON self-test reports `"opencvLinked": false`.
- `XUNJING_HAVE_OPENCV` must NOT be defined in the Android CMake target.

## Eigen dependency (vendored)

- Location: `app/src/main/cpp/third_party/eigen/Eigen/` (301 header files, ~4.84 MB) +
  `LICENSE.eigen3.copyright`.
- Version: **Eigen 3.3.7** (`EIGEN_WORLD_VERSION 3`, `EIGEN_MAJOR_VERSION 3`,
  `EIGEN_MINOR_VERSION 7` in `Eigen/src/Core/util/Macros.h`), copied from the WSL
  `/usr/include/eigen3/Eigen` (Ubuntu `libeigen3-dev` 3.3.7, the same headers used by the
  upstream WSL validation).
- License: MPL2 (see `third_party/eigen/LICENSE.eigen3.copyright`).
- Header-only; no Eigen `.cpp` is compiled. Included as `SYSTEM` include for
  `xunjing_slam_engine` so upstream headers do not trigger our `-Werror`.

## Re-sync procedure (if upstream changes)

1. Copy the 11 files from upstream into this directory, preserving `include/` and `src/` layout.
2. Regenerate `COPIED_FILES.sha256` (hash + size + relative path) and confirm hashes match.
3. Rebuild with `scripts/build-slam-release.ps1`; rerun the host JNI smoke
   (`scripts/host-slam-jni-smoke.sh`) and `scripts/verify-slam-release.py`.
4. Update `README_SLAM_INTEGRATION.md` with new metrics/hashes.

## Integration boundary

- `app/src/main/cpp/CMakeLists.txt` builds `xunjing_slam_engine` (STATIC) from
  `src/fusion/engine.cpp` + `src/vision/sgbm_stereo.cpp`, then links it into
  `libxunjing_slam.so` together with the Android-specific bridge files
  (`src/native_info.cpp`, `src/jni_bridge.cpp`, `src/slam_bridge.cpp`).
- The engine is invoked only via `slam_bridge.cpp` -> `pipeline::defaultSyntheticConfig()` +
  `pipeline::runSynthetic(cfg, false)`. Its built-in synthetic self-test is real engine
  computation on synthetic data; it is not a real camera/IMU SLAM pipeline.
