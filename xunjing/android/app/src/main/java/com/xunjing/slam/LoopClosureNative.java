package com.xunjing.slam;

/**
 * v17.0.0 JNI facade for the OFFLINE C++17 loop-closure post-processing demo
 * (mono_vo_loop_closure 2.2.0-cpp, task-53/72). Called on a background thread by
 * LoopClosureActivity only; never used by MonoVoEngine / live or replayed SLAM.
 *
 * nativeRunLoopClosure(demoDir, outDir) returns a JSON string:
 *  success: {"ok":true,"schema":"xunjing.loopclosure.jni.v1","accepted_loops":27,...,
 *            "segment_scale_to_ref0":{"0":1.0,"1":0.9255775543,"2":1.73700953},
 *            "graph_cost_before":...,"graph_cost_after":...,"corrected_rows":556,
 *            "runtime_ms":...,"loops":[...],"result_json":"<loopclosure_cpp.json text>",...}
 *  failure: {"ok":false,"error":"readable reason","missing":[...]}
 * Out files: outDir/{loopclosure_cpp.json,trajectory_tum.txt,frames.csv,calib_used.json}.
 */
public final class LoopClosureNative {
    static { System.loadLibrary("mono_slam"); }

    /** Offline demo only: demoDir must contain loop_db.bin/frames.csv/trajectory_tum.txt/calib_used.json. */
    public static native String nativeRunLoopClosure(String demoDir, String outDir);

    /**
     * v24-C POST-PROCESSING on a SAVED map (not online): mapDir must contain
     * map.json + dense_keyframes.json + keyframes/.  minFrameGap <= 0 uses 70.
     * Returns xunjing.maploop.v1 JSON. Writes outDir/{maploop_result.json,
     * corrected_trajectory_tum.txt, corrected_keyframes.json}.  Not fed back to
     * live tracking; no GT; arbitrary monocular scale; forward-only maps may
     * legitimately return 0 accepted loops. Call on a background thread.
     */
    public static native String nativeRunMapLoopClosure(String mapDir, String outDir, int minFrameGap);

    /** e.g. "mono_vo_loop_closure 2.2.0-cpp | mono_vo_map_loop 0.1.0-v24 | loop_closure_jni v24.0.0". */
    public static native String nativeVersion();

    private LoopClosureNative() {}
}
