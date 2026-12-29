package com.xunjing.slam;

/**
 * v12.0.0 / v14.0.0 JNI facade for the on-device KLT + essential relative-rotation trajectory frontend.
 *
 * Pipeline (pure vision; no IMU, no GT): ORB corner detection on each gray frame -> KLT direct tracking to
 * i+lag frames (lags 1,2,4; forward-backward check) -> findEssentialMat RANSAC x2 thresholds + recoverPose
 * -> R_rel(cam_j <- cam_i) -> multi-lag edge list -> BFS chain init + robust SO(3) rotation averaging
 * (Huber + 3 outlier-rejection stages) -> per-frame R_wc (gauge frame 0 = I; t=0 arbitrary, not estimated).
 * Java writes standard TUM (timestamp_sec, T_wc, t=0) and feeds C++ B10 hand-eye JNI + page QC.
 */
public final class KltRelRotNative {
    static { System.loadLibrary("mono_slam"); }
    private KltRelRotNative() {}
    public static native long nativeCreate(int w, int h, double fx, double fy, double cx, double cy,
                                            double[] dist, int[] lags, int nfeat, double fbMax,
                                            int win, int maxLevel, double ransac, double minInl,
                                            double maxAng, int sweeps, double huber);
    /** Feed one gray frame in sequence (byte[w*h], 0..255); returns {edges, accepted(0/1), lastInl, lastAngleDeg, lastLag, edgeCount}. */
    public static native float[] nativeStep(long handle, byte[] gray, int idx, long tsNs);
    /** v14 optional gyro magnitude gating: supply gyro samples (seconds + rad/s) and gateDeg (degrees); mirrors host g10/g25. Call before nativeStep loop. */
    public static native void nativeSetGyro(long handle, double[] tsSec, float[] gx, float[] gy, float[] gz, double gateDeg);
    /** Solve rotation averaging. Returns float[3 + N*10]: [N, edges, activeEdges, then per frame: valid, R_wc[9] row-major]. */
    public static native float[] nativeFinish(long handle);
    public static native String nativeStats(long handle);
    public static native void nativeDestroy(long handle);
}
