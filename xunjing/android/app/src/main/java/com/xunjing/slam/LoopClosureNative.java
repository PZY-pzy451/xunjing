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

    /** e.g. "mono_vo_loop_closure 2.2.0-cpp | loop_closure_jni v17.0.0 (offline C++17 JNI)". */
    public static native String nativeVersion();

    private LoopClosureNative() {}
}
