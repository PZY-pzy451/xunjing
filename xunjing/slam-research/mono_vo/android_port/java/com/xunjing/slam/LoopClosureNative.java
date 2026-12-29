package com.xunjing.slam;

/**
 * v17.0.0 / task-72: JNI facade for the OFFLINE C++ loop-closure post-processing library
 * (mono_vo_loop_closure.h/.cpp, task-53; compiled into the existing libmono_slam.so).
 *
 * This is an OFFLINE EXPERIMENT (not online loop closure): it reads a previously recorded
 * loop DB + baseline camera trajectory (host EuRoC600 demo four-piece set), runs candidate
 * filtering + ORB/PnP verification + cross-segment Sim3 + pose graph on a background thread,
 * and writes a corrected trajectory. It does NOT modify mono_vo/SLAM live state, maps or
 * calibration profiles, and never uses GT.
 *
 * Native method (implemented in app/src/main/cpp/loop_closure_jni.cpp):
 *   nativeRunLoopClosure(String demoDir, String outDir) -> JSON string
 *     demoDir: contains loop_db.bin, frames.csv, trajectory_tum.txt, calib_used.json
 *     outDir : writable dir (call outDir.mkdirs() first); outputs trajectory_tum.txt,
 *              loopclosure_cpp.json, frames.csv, calib_used.json
 *   Returns e.g. {"ok":true,"schema":"xunjing.loopclosure.jni.v1",
 *     "accepted_loops":27,"candidate_pairs":2603,"verified_pairs":47,
 *     "segment_scale_to_ref0":{"0":1.0,"1":0.9255775543,"2":1.73700953},
 *     "graph_cost_before":2.030398884,"graph_cost_after":0.6239106935,
 *     "corrected_rows":556,"runtime_ms":...,"trajectory_tum":"...",
 *     "result_json":"<loopclosure_cpp.json full text>"}
 *     failure: {"ok":false,"schema":"...","error":"missing input: ..."}
 *   Never throws across JNI; invalid/missing inputs return readable error JSON.
 *
 * Threading / performance: host EuRoC600 ~25.4 s (CPU 123%, peak RSS 26 MB); AVD/arm64 not
 * measured; estimate 40-100 s. Call from a background executor, show progress, use a timeout
 * >=180 s (no cancellation API; ignore a late result if the user leaves). Do NOT run on the UI
 * thread and do not run two calls concurrently on the same outDir. No GT on device: verify
 * loops/scales/cost/rows/runtime only; do NOT claim ATE from device output.
 * Docs: mono_vo/docs/ANDROID_V17_LOOP_CLOSURE_JNI.md, android_port/README.md.
 */
public final class LoopClosureNative {
    static { System.loadLibrary("mono_slam"); }

    private LoopClosureNative() {}

    /** Version string of the C++ loop-closure module. */
    public static native String nativeVersion();

    /**
     * Run the offline loop-closure pipeline (blocking; background thread recommended).
     * @return JSON string; see class docs. Never throws across JNI.
     */
    public static native String nativeRunLoopClosure(String demoDir, String outDir);
}
