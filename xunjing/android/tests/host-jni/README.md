# Host JNI tests — version note

This directory contains host-side real-JVM tests for the `xunjing_slam` JNI bridge.

| Test | Path | Status / scope |
|---|---|---|
| **v0.2.0 (current)** | `HostSlamJniSmoke.java` + `scripts/host-slam-jni-smoke.sh` | Current: runs the real linked stereo-inertial-iekf engine through JNI (`runSyntheticSlamSelfTest()`) and validates the returned JSON metrics. Requires the copied engine + Eigen; host x86_64 Linux harness build. Result: **39/39 PASS** in `build-logs/slam-0.2.0/host-slam-jni-smoke.log`; raw JSON in `build-logs/slam-0.2.0/host-selftest-result.json` and `artifacts/slam-0.2.0/host-selftest-result.json`. |
| **v0.1.0 (archived)** | `HostJniSmoke.java` + `scripts/host-jni-smoke.sh` | Metadata-only shell test (`slamCore=not-integrated`, jni=1, version 0.1.0). Kept as v0.1.0 history with its log `build-logs/host-jni-smoke.log` (9/9 PASS at that time). It is **not** expected to pass against the v0.2.0 sources — do not run it for v0.2.0. |

The v0.1.0 artifacts are untouched under `artifacts/`; the v0.2.0 artifacts are under
`artifacts/slam-0.2.0/`. See `README_SLAM_INTEGRATION.md` for the full report.

Run the current host engine JNI smoke (from `xunjing/android` in WSL):

```bash
bash scripts/host-slam-jni-smoke.sh /tmp/xunjing-linux-jdk \
  "/mnt/d/视觉仓储/xunjing/android/build-logs/slam-0.2.0/host-selftest-result.json"
```
