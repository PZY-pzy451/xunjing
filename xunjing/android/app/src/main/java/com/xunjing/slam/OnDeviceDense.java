package com.xunjing.slam;

import android.util.Log;

/**
 * v5.0 on-device dense reconstruction JNI bridge (task-29 libdense_ondevice.so).
 *
 * Native library (cpp-core task-29): MiDaS small depth → per-frame RANSAC scale alignment to VO
 * sparse points → TSDF fusion → Marching Cubes → dense.xmesh / dense_points.ply / dense_meta.json.
 * Java declares a 4-argument nativeReconstruct (modelPath, datasetDir, outDir, maxDim) and
 * nativeVersion; cpp-core exports the matching JNI symbols.  Loading is guarded so the app still
 * starts (and reports the exact reason) when the .so is missing for an ABI.
 */
public final class OnDeviceDense {
    private static final String TAG = "OnDeviceDense";
    private static Throwable loadError = null;
    static {
        try { System.loadLibrary("dense_ondevice"); }
        catch (Throwable t) { loadError = t; Log.w(TAG, "loadLibrary dense_ondevice failed: " + t); }
    }
    private OnDeviceDense() {}

    /** Native synchronous reconstruct; returns UTF-8 JSON {ok, ms, depth_ms, align_ms, tsdf_ms, mc_ms, keyframes, used_frames, vertices, triangles, points, output_dir, error}. */
    public static native String nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim);
    /**
     * v27: explicit depth-inference backend selection.
     * backend: 0=OpenCV DNN CPU (same as nativeReconstruct), 1=ONNX Runtime NNAPI EP,
     * 2=ONNX Runtime CPU.  Native falls back NNAPI -> ORT CPU -> OpenCV CPU on failure and
     * returns requested_backend/actual_backend/backend_fallback/backend_note in the JSON.
     */
    public static native String nativeReconstructBackend(String modelPath, String datasetDir, String outDir, int maxDim, int backend);
    /** Native library version string (e.g. "dense_ondevice 1.0.0 / task-29"). */
    public static native String nativeVersion();

    public static boolean isAvailable() { return loadError == null; }
    public static String loadErrorText() { return loadError == null ? "" : (loadError.getClass().getSimpleName() + ": " + loadError.getMessage()); }
    public static String version() {
        if (!isAvailable()) return "unavailable (" + loadErrorText() + ")";
        try { String v = nativeVersion(); return v == null ? "unknown" : v; }
        catch (Throwable t) { return "error: " + t; }
    }
    /** Friendly version for UI (strips internal task ids); full native string stays in logs. */
    public static String friendlyVersion() {
        return version().replaceAll("\\(task-\\d+;\\s*", "(");
    }
}
