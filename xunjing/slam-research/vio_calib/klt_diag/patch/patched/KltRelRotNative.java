package com.xunjing.slam;

/**
 * v12.0.0 JNI facade for the on-device KLT + essential relative-rotation trajectory frontend.
 *
 * Pipeline (pure vision; no IMU, no GT): ORB corner detection on each gray frame -> KLT direct tracking to
 * i+lag frames (lags 1,2,4; forward-backward check) -> findEssentialMat RANSAC x2 thresholds + recoverPose
 * -> R_rel(cam_j <- cam_i) -> multi-lag edge list -> BFS chain init + robust SO(3) rotation averaging
 * (Huber + 3 outlier-rejection stages) -> per-frame R_wc (gauge frame 0 = I; t=0 arbitrary, not estimated).
 * Java writes standard TUM (timestamp_sec, T_wc, t=0) and feeds C++ B10 hand-eye JNI + page QC.
 *
 * task-63 / v14 optional gyro magnitude gate (default OFF unless nativeSetGyro(...,gateDeg>0)):
 *   nativeSetFrameTs(h, allFrameSensorTsNs); nativeSetGyro(h, gyroTsec[], gx[], gy[], gz[], gateDegDegrees);
 *   call both once after nativeCreate and before the nativeStep loop (see REPORT_KLTT_GATE_PATCH.md).
 *   Gate = |angle(R_essential) - |integrated (gyro - staticBias)| over [frame_i, frame_j]|| > gateDeg(deg);
 *   gateDeg=25.0 (g25) recommended / 10.0 (g10) alternative; 0 disables. Only magnitude used; no axes/td.
 */
public final class KltRelRotNative {
    static { System.loadLibrary("mono_slam"); }
    private KltRelRotNative() {}
    public static native long nativeCreate(int w, int h, double fx, double fy, double cx, double cy,
                                            double[] dist, int[] lags, int nfeat, double fbMax,
                                            int win, int maxLevel, double ransac, double minInl,
                                            double maxAng, int sweeps, double huber);
    /** task-63: all frame sensor_timestamp_ns (same order as nativeStep idx) for gyro gate endpoints; call before loop. */
    public static native void nativeSetFrameTs(long handle, long[] tsNs);
    /** task-63: gyro timestamps (seconds, same epoch as frame ts) + raw gyro x/y/z (rad/s) + gateDeg in DEGREES (25.0=g25, 10.0=g10, <=0 off); returns 1 if ready. */
    public static native int nativeSetGyro(long handle, double[] tsSec, double[] gx, double[] gy, double[] gz, double gateDeg);
    /** Feed one gray frame in sequence (byte[w*h], 0..255); returns {edges, accepted(0/1), lastInl, lastAngleDeg, lastLag, edgeCount}. */
    public static native float[] nativeStep(long handle, byte[] gray, int idx);
    /** Solve rotation averaging. Returns float[3 + N*10]: [N, edges, activeEdges, then per frame: valid, R_wc[9] row-major]. */
    public static native float[] nativeFinish(long handle);
    public static native String nativeStats(long handle);
    public static native void nativeDestroy(long handle);
}
