package com.xunjing.slam;

/**
 * Java/JNI bridge for the v5 on-device dense reconstruction library
 * (libdense_ondevice.so, task-29).  Native methods are synchronous and
 * CPU-heavy: call {@link #nativeReconstruct} on a background thread after
 * SLAM/replay capture has stopped or in parallel with UI only if memory allows.
 *
 * <p>Native ABI (must stay in sync with src/ondevice_jni.cpp):
 * <pre>
 * Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct(JNIEnv*, jclass,
 *     jstring modelPath, jstring datasetDir, jstring outDir, jint maxDim)
 * Java_com_xunjing_slam_OnDeviceDense_nativeVersion(JNIEnv*, jclass)
 * </pre>
 *
 * <p>Input datasetDir is a v4-style keyframe bundle:
 *   dense_keyframes.json (frames[] with image_rel, Rwc[9], twc[3], K/K_row_major, D, width, height),
 *   map.json (map_points[].xyz; trajectory optional), keyframes/frame_XXXX.jpg.
 * The v4.0 capture directory can be used directly (copy map.json/dense_keyframes.json/keyframes).
 *
 * <p>modelPath points to the extracted MiDaS v2.1 small ONNX (66,764,249 B;
 * assets/mono/depth/midas_v21_small.onnx -> files/models/...).
 *
 * <p>outDir receives dense.xmesh, dense_mesh.ply, dense_points.ply,
 * dense_meta.json (id=ondevice_&lt;map_id&gt;, vertices/triangles/points/keyframes,
 * bounds_min/max, counts, ...), depth_alignment.json, ondevice_result.json and
 * progress.txt (stage=depth i=.. n=.. / align / tsdf i=.. n=.. / mc / export / done).
 *
 * <p>Returned JSON: ok, ms, depth_ms, align_ms, tsdf_ms, mc_ms, export_ms,
 * keyframes, used_frames, vertices, triangles, points, output_dir, id,
 * voxel_size_units, grid{nx,ny,nz}, stage, error.  maxDim &lt;= 0 -> default 128;
 * 128 is recommended on 2 GB Android devices, 160 is supported for higher detail.
 */
public final class OnDeviceDense {
    static {
        System.loadLibrary("dense_ondevice");
    }

    private OnDeviceDense() {}

    public static final int DEFAULT_MAX_DIM = 128;

    /** @return JSON statistics; ok=false + error on failure (never throws for normal I/O errors). */
    public static native String nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim);

    public static native String nativeVersion();
}
