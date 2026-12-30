package com.xunjing.slam;

/**
 * v24-C Java facade for SAVED-MAP loop-closure post-processing
 * (mono_vo_map_loop 0.1.0-v24, header-only C++17; JNI in loop_closure_jni.cpp).
 *
 * <p><b>Honest scope:</b> this is POST-PROCESSING ONLY. It reads a saved map
 * directory (map.json + dense_keyframes.json + keyframes/) and writes corrected
 * files; it is NOT called by MonoVoEngine / StreamActivity and does NOT feed
 * corrections into live tracking or a live map. No GT is read; monocular scale
 * remains arbitrary; a cross-segment Sim3 is an estimated relative scale.
 * Forward-only maps without a spatial revisit may legitimately return
 * accepted_loops=0, optimized=false, corrected == original.</p>
 *
 * <p>Expected use from a background thread (not UI):</p>
 * <pre>
 *   String resultJson = MapLoopPost.runOnSavedMap(mapDir, outDir, 70);
 *   // resultJson: {"ok":true,"schema":"xunjing.maploop.v1", ...}
 *   // outDir/maploop_result.json, corrected_trajectory_tum.txt,
 *   //        corrected_keyframes.json
 * </pre>
 *
 * The mapDir is usually the app external files mono_maps/<map_id>/ directory
 * after adding a keyframes/ folder (or a host-prepared map directory). Do not
 * point outDir at the live map directory.
 *
 * <p>v25-B: StreamActivity.saveDense() calls this via {@link AutoLoop} after saving
 * the map and before auto dense; AutoLoopCore then applies corrected poses back
 * (backup/rollback). That is <b>save-time automatic loop closure + apply</b>, not
 * live/in-engine loop closure. The manual WorldDetail button remains post-hoc.</p>
 */
public final class MapLoopPost {
    public static final String SCHEMA = "xunjing.maploop.v1";
    public static final int DEFAULT_MIN_FRAME_GAP = 70;

    private MapLoopPost() {}

    /** Default minFrameGap=70: run posthoc loop closure + Sim3 + pose graph on a saved map. */
    public static String runOnSavedMap(String mapDir, String outDir) {
        return LoopClosureNative.nativeRunMapLoopClosure(mapDir, outDir, DEFAULT_MIN_FRAME_GAP);
    }

    /** minFrameGap <= 0 uses default (70). Call from a background thread. */
    public static String runOnSavedMap(String mapDir, String outDir, int minFrameGap) {
        return LoopClosureNative.nativeRunMapLoopClosure(mapDir, outDir,
                minFrameGap > 0 ? minFrameGap : DEFAULT_MIN_FRAME_GAP);
    }

    /** e.g. "mono_vo_loop_closure 2.2.0-cpp | mono_vo_map_loop 0.1.0-v24 | loop_closure_jni v24.0.0 ...". */
    public static String version() {
        return LoopClosureNative.nativeVersion();
    }
}
