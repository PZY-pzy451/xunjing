package com.xunjing.slam;

import android.util.Log;

/**
 * JNI wrapper for libmono_slam.so (pure monocular, IMU-free VO + YOLO DNN).
 *
 * Native pack (float[] out, capacity 6640):
 *   [0..39]  header
 *     0 state (0 INIT, 1 TRACKING, 2 LOST, 3 RESET, 4 ERROR)
 *     1 poseValid  2 initialized  3 frameIndex  4 resetsTotal  5 initRestarts
 *     6 firstTrackingFrame  7 kltSurvived  8 trackedFeatures  9 trackedWithLandmark
 *    10 pnpCorrespondences 11 pnpInliers 12 newFeatures 13 newLandmarks 14 mapPoints
 *    15 initAttemptFrames 16 totalInitFrames 17 reprojRmsePx 18 reprojMedianPx
 *    19 initParallaxPx 20 initTriAngleDeg 21 processMs 22 trackMs 23 pnpMs
 *    24 triangulationMs 25 n2dOutput 26 n3dOutput 27 errorCode
 *    28..36 R_wc (row-major, camera->world)  37..39 t_wc (camera position in world)
 *   [40..3040)   n2d * 5: u, v, trackId, landmarkId(-1 none), ageFrames
 *   [3040..6640) n3d * 6: x, y, z (world), id, observations, createdFrame
 *
 * Pose convention: T_wc (camera -> world), p_world = R_wc * p_cam + t_wc.  World
 * frame = first initialised camera frame (identity there); scale is arbitrary
 * (first two-view baseline = 1 relative unit).  No IMU is used anywhere.
 */
public final class MonoSlamEngine {
    private static final String TAG = "MonoSlamEngine";
    public static final int STATE_INIT = 0, STATE_TRACKING = 1, STATE_LOST = 2, STATE_RESET = 3, STATE_ERROR = 4;

    public static final int HDR = 48; // v5.1: +[40..47] segment/dynamic stats (mono_vo 1.2.0)
    public static final int MAX2D = 600, MAX3D = 12000; // v3.0: full point cloud output (cap >= 10k)
    public static final int STRIDE2D = 5, STRIDE3D = 6;
    public static final int OFF2D = HDR, OFF3D = HDR + MAX2D * STRIDE2D;
    public static final int CAPACITY = OFF3D + MAX3D * STRIDE3D;

    static {
        System.loadLibrary("mono_slam");
    }

    public static final class Frame {
        public int state = STATE_ERROR;
        public boolean poseValid = false, initialized = false;
        public int frameIndex = -1, resetsTotal = 0, initRestarts = 0, firstTrackingFrame = -1;
        public int kltSurvived = 0, trackedFeatures = 0, trackedWithLandmark = 0;
        public int pnpCorrespondences = 0, pnpInliers = 0, newFeatures = 0, newLandmarks = 0;
        public int mapPoints = 0, initAttemptFrames = 0, totalInitFrames = 0;
        public float reprojRmsePx = 0, reprojMedianPx = 0, initParallaxPx = 0, initTriAngleDeg = 0;
        public float processMs = 0, trackMs = 0, pnpMs = 0, triangulationMs = 0;
        /** Wall time of the whole JNI call (includes array copy + native pack decode + engine). */
        public double jniCallMs = 0;
        public int errorCode = 0, n2d = 0, n3d = 0;
        public float[] Rwc = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
        public float[] twc = new float[3];
        public float[] features2d; // n2d * 5
        public float[] map3d;      // n3d * 6
        // v5.1 mono_vo 1.2.0 header[40..47]
        public int segmentId = 0, segmentStartFrame = 0;
        public boolean approxAnchorValid = false, dynamicMaskApplied = false;
        public int dynamicBoxesUsed = 0, dynamicMaskPx = 0, kltRejectedDynamic = 0;
        public float dynamicMaskMs = 0;

        public String stateName() { return MonoSlamEngine.stateName(state); }
    }

    private final long handle;
    private final int width, height;
    private final float[] out = new float[CAPACITY];
    private final float[] hdr = new float[HDR];

    public MonoSlamEngine(int width, int height, MonoCalibration cal) { this(width, height, cal, 0, 0); }

    /** preset: 0 = Android live defaults, 1 = upstream EuRoC MH01 preset, 2 = upstream Isaac preset.
     *  v6.0 slamFlags: bit0 experimental light local BA, bit1 experimental ORB relocalization; 0 = legacy mono_vo default path. */
    public MonoSlamEngine(int width, int height, MonoCalibration cal, int preset) { this(width, height, cal, preset, 0); }

    public MonoSlamEngine(int width, int height, MonoCalibration cal, int preset, int slamFlags) {
        this.width = width; this.height = height;
        long h = nativeCreate(width, height, cal.fx, cal.fy, cal.cx, cal.cy, cal.dist, preset, slamFlags);
        if (h == 0) throw new IllegalStateException("nativeCreate failed (invalid intrinsics/config)");
        this.handle = h;
        Log.i(TAG, "ENGINE_CREATED " + nativeEngineInfo(handle));
    }

    public int getWidth() { return width; }
    public int getHeight() { return height; }

    /** v7.0 mono_vo 2.1 map persistence: save current segment map to MOEV2MAP v1 file; returns JSON {ok,bytes,keyframes,map_points,...}. */
    public String saveMap(String path) {
        try { return nativeSaveMap(handle, path); } catch (Throwable t) { return "{\"ok\":false,\"error\":\"exception\"}"; }
    }
    /** v7.0: load a saved map as prior (needs enable_relocalization=true at engine creation; prior used at init first 3 / LOST). */
    public String loadMap(String path) {
        try { return nativeLoadMap(handle, path); } catch (Throwable t) { return "{\"ok\":false,\"error\":\"exception\"}"; }
    }

    /** v6/v7 experimental SLAM v2 + map persistence stats of the last processed frame (JSON; call only when experimental modes ON). */
    public String slamStatsJson() {
        try { return nativeSlamStatsJson(handle); } catch (Throwable t) { return "{\"ok\":false,\"error\":\"exception\"}"; }
    }

    public Frame process(byte[] gray, long timestampNs) { return process(gray, timestampNs, null); }

    /** v5.1: optional packed dynamic boxes [count,(x1,y1,x2,y2,score,classId)*count] in pixel xyxy of gray.
     *  null / empty -> exact legacy no-mask process(gray,ts). */
    public Frame process(byte[] gray, long timestampNs, float[] boxesPacked) {
        Frame f = new Frame();
        if (gray == null || gray.length < width * height) {
            f.state = STATE_ERROR; f.errorCode = 1; Log.w(TAG, "process: bad gray buffer len=" + (gray == null ? -1 : gray.length));
            return f;
        }
        int st;
        long callT0 = System.nanoTime();
        try {
            if (boxesPacked != null && boxesPacked.length >= 1 && boxesPacked[0] > 0.5f) {
                st = nativeProcessWithBoxes(handle, gray, timestampNs, boxesPacked, out);
            } else {
                st = nativeProcess(handle, gray, timestampNs, out);
            }
        } catch (Throwable t) {
            Log.e(TAG, "nativeProcess threw", t);
            f.state = STATE_ERROR; f.errorCode = 2; return f;
        }
        f.jniCallMs = (System.nanoTime() - callT0) / 1e6;
        System.arraycopy(out, 0, hdr, 0, HDR);
        f.state = st;
        f.poseValid = hdr[1] > 0.5f;
        f.initialized = hdr[2] > 0.5f;
        f.frameIndex = (int) hdr[3];
        f.resetsTotal = (int) hdr[4];
        f.initRestarts = (int) hdr[5];
        f.firstTrackingFrame = (int) hdr[6];
        f.kltSurvived = (int) hdr[7];
        f.trackedFeatures = (int) hdr[8];
        f.trackedWithLandmark = (int) hdr[9];
        f.pnpCorrespondences = (int) hdr[10];
        f.pnpInliers = (int) hdr[11];
        f.newFeatures = (int) hdr[12];
        f.newLandmarks = (int) hdr[13];
        f.mapPoints = (int) hdr[14];
        f.initAttemptFrames = (int) hdr[15];
        f.totalInitFrames = (int) hdr[16];
        f.reprojRmsePx = hdr[17]; f.reprojMedianPx = hdr[18];
        f.initParallaxPx = hdr[19]; f.initTriAngleDeg = hdr[20];
        f.processMs = hdr[21]; f.trackMs = hdr[22]; f.pnpMs = hdr[23]; f.triangulationMs = hdr[24];
        f.n2d = Math.max(0, Math.min(MAX2D, (int) hdr[25]));
        f.n3d = Math.max(0, Math.min(MAX3D, (int) hdr[26]));
        f.errorCode = (int) hdr[27];
        System.arraycopy(out, 28, f.Rwc, 0, 9);
        System.arraycopy(out, 37, f.twc, 0, 3);
        f.features2d = new float[f.n2d * STRIDE2D];
        System.arraycopy(out, OFF2D, f.features2d, 0, f.features2d.length);
        f.map3d = new float[f.n3d * STRIDE3D];
        System.arraycopy(out, OFF3D, f.map3d, 0, f.map3d.length);
        f.segmentId = (int) hdr[40]; f.segmentStartFrame = (int) hdr[41]; f.approxAnchorValid = hdr[42] > 0.5f;
        f.dynamicMaskApplied = hdr[43] > 0.5f; f.dynamicBoxesUsed = (int) hdr[44]; f.dynamicMaskPx = (int) hdr[45];
        f.kltRejectedDynamic = (int) hdr[46]; f.dynamicMaskMs = hdr[47];
        return f;
    }

    public void reset() { nativeReset(handle); }
    public String info() { return nativeEngineInfo(handle); }
    public void close() { nativeDestroy(handle); }

    public static String stateName(int s) {
        switch (s) {
            case STATE_INIT: return "INITIALIZING";
            case STATE_TRACKING: return "TRACKING";
            case STATE_LOST: return "LOST";
            case STATE_RESET: return "RESET";
            case STATE_ERROR: return "ERROR";
            default: return "UNKNOWN";
        }
    }

    private static native long nativeCreate(int width, int height, double fx, double fy, double cx, double cy, double[] dist, int preset, int slamFlags);
    private static native String nativeSlamStatsJson(long handle);
    private static native String nativeSaveMap(long handle, String path);
    private static native String nativeLoadMap(long handle, String path);
    private static native void nativeDestroy(long handle);
    private static native void nativeReset(long handle);
    private static native int nativeProcess(long handle, byte[] gray, long timestampNs, float[] out);
    private static native int nativeProcessWithBoxes(long handle, byte[] gray, long timestampNs, float[] boxesPacked, float[] out);
    private static native String nativeEngineInfo(long handle);
    public static native String nativeVersion();
}
