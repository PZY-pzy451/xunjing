package com.xunjing.slam;

/**
 * v25.0 JNI facade for the ikd-Tree goal-gap gate (decision input to "set goal").
 *
 * <p>{@link #nativeGoalGate(float[], float, float, float, float)} is implemented in
 * libmono_slam.so (mono_slam_jni.cpp).  It builds a fresh MonoVoIkdIndex from the flat
 * sparse map points, runs an exact kNN from the goal position, and returns a JSON string:
 * {@code {ok,evaluated,skipped,pass,reason,nearest_dist,radius,inside_count,n_points,
 * query_ms,method,unit}}.  All lengths are VO relative units (non-metric).  This is a
 * geometric goal-gap gate only, NOT A-star / ESDF / safe navigation.</p>
 */
public final class IkdQueryNative {
    static { System.loadLibrary("mono_slam"); }

    /**
     * @param xyz    flat [x0,y0,z0,x1,y1,z1,...] sparse map points (relative units)
     * @param qx,qy,qz goal position (relative units)
     * @param radius gate radius (relative units; <=0 means skip)
     * @return JSON string; never throws for bad numeric input (returns ok=false/skipped)
     */
    public static native String nativeGoalGate(float[] xyz, float qx, float qy, float qz, float radius);

    private IkdQueryNative() {}
}
