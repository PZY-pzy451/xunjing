package com.xunjing.slam;

/**
 * Java/JNI bridge for the Xunjing spatial-map engine (task-22, Android v3.0).
 *
 * <p>Native library: {@code libspatial_map.so}.  All methods return a JSON
 * string (see {@code schemas/} and {@code API_ANDROID.md}).  This bridge is
 * intended for offline / on-demand spatial analysis of a saved mono map
 * (planes + lines + anchor/grid + A*), not for per-frame real-time work.
 *
 * <p>Integration:
 * <pre>
 *   // app/src/main/java/com/xunjing/slam/SpatialMapBridge.java  (this file)
 *   // app/src/main/cpp: add android/spatial_map_jni.cpp + src/{geometry,anchor,
 *   //   occupancy_grid,planner}.cpp + include/xunjing/spatial headers,
 *   //   and link Eigen (existing third_party/eigen).  See android/CMakeLists.spatial.txt.
 *   // or ship prebuilt libspatial_map.so per ABI under jniLibs/&lt;abi&gt;/.
 *   String json = SpatialMapBridge.analyzeRelative(xyz, trajectory);
 * </pre>
 *
 * <p>Input conventions: points/trajectory are VO world points in flat
 * (x,y,z,x,y,z,...) double arrays.  The real v2.1 mono map is relative-scale
 * and has no gravity: call {@link #analyzeRelative(double[], double[])} for a
 * clearly non-metric demo, or pass a caller-supplied gravity vector and known
 * camera height / grid-cell length to {@link #nativeAnalyzeWorld} for an
 * explicitly anchored (manual) metric result.  Never treat a fallback grid as
 * gravity-aligned or metric.
 */
public final class SpatialMapBridge {
    static {
        System.loadLibrary("spatial_map");
    }

    private SpatialMapBridge() {}

    // ---- nativeAnalyzeWorld params[] indices --------------------------------
    public static final int P_CAMERA_HEIGHT_M = 0;        // <= 0: unknown; H_m above ground
    public static final int P_KNOWN_CELL_M = 1;           // <= 0: unknown; L_m real grid cell
    public static final int P_OBSERVED_CELL_UNITS = 2;    // same grid cell measured in VO units
    public static final int P_DESIRED_CELL_M = 3;         // metric cell size when scale known
    public static final int P_DESIRED_CELL_UNITS_UNSCALED = 4; // cell size when relative
    public static final int P_PLANE_THRESHOLD = 5;        // RANSAC plane inlier distance (VO units)
    public static final int P_PLANE_MIN_INLIERS = 6;
    public static final int P_PLANE_MAX_PLANES = 7;
    public static final int P_OBSTACLE_MIN_HEIGHT_UNITS = 8;
    public static final int P_OBSTACLE_MAX_HEIGHT_UNITS = 9; // <= 0: no upper bound
    public static final int P_INFLATION_UNITS = 10;
    public static final int P_GROUND_FREE_BAND_UNITS = 11;
    public static final int P_TRAJECTORY_CORRIDOR_UNITS = 12;
    public static final int P_MIN_NORMAL_UP_DOT = 13;
    public static final int P_MARGIN_CELLS = 14;
    public static final int P_COUNT = 15;

    // ---- nativeAnalyzeWorld flags[] indices --------------------------------
    public static final int F_ALL_OBSTACLES = 0;        // true: ignore height filter; all points obstacle candidates
    public static final int F_ALLOW_UNKNOWN = 1;        // A* may traverse Unknown at 1.5x cost
    public static final int F_SMOOTH_PATH = 2;          // LOS path smoothing
    public static final int F_ALLOW_RELATIVE_FALLBACK = 3;
    public static final int F_MARK_GROUND_FREE = 4;
    public static final int F_MARK_TRAJECTORY_FREE = 5;
    public static final int F_FORCE_TRAJECTORY_FREE = 6;
    public static final int F_COUNT = 7;

    /** Native version string (not a SLAM accuracy claim). */
    public static native String nativeVersion();

    /**
     * Runs geometry + anchor + grid + A* on caller-supplied world points.
     *
     * @param xyz flat (x,y,z)*N point cloud (required, &gt;= 3 points)
     * @param trajectory flat camera centres twc (optional; empty for none)
     * @param gravityUp world "up" from IMU/user, length 3; empty = NO gravity (not invented)
     * @param cameraForward world camera forward direction, length 3; empty = use fallbackForward
     * @param fallbackUp projection normal for non-gravity relative demo (e.g. {0,0,1})
     * @param fallbackForward heading for grid u-axis when cameraForward missing (e.g. {0,1,0})
     * @param params see P_* constants; defaults via {@link #buildDefaultParams()}
     * @param flags see F_* constants; defaults via {@link #buildDefaultFlags()}
     * @param startWorld optional A* start world point {x,y,z}; empty/null = choose far trajectory pair
     * @param goalWorld optional A* goal world point {x,y,z}; empty/null = choose far trajectory pair
     * @return JSON (schema "xunjing.spatial.jni_result.v1") or {"error": "..."}
     */
    public static native String nativeAnalyzeWorld(
            double[] xyz, double[] trajectory,
            double[] gravityUp, double[] cameraForward,
            double[] fallbackUp, double[] fallbackForward,
            double[] params, boolean[] flags,
            double[] startWorld, double[] goalWorld);

    /** Built-in synthetic room self-test: 6 planes + 3 lines + metric anchor. */
    public static native String nativeSyntheticRoomJson();

    /** Built-in synthetic nav self-test: metric 8x6 m grid + A* detour (28 cells, ~8.1 m). */
    public static native String nativeSyntheticNavJson();

    /** Default parameters: relative/fallback demo-ish; cell 0.25 units, plane th 0.20. */
    public static double[] buildDefaultParams() {
        double[] p = new double[P_COUNT];
        p[P_CAMERA_HEIGHT_M] = 0.0;
        p[P_KNOWN_CELL_M] = 0.0;
        p[P_OBSERVED_CELL_UNITS] = 0.0;
        p[P_DESIRED_CELL_M] = 0.25;
        p[P_DESIRED_CELL_UNITS_UNSCALED] = 0.25;
        p[P_PLANE_THRESHOLD] = 0.20;
        p[P_PLANE_MIN_INLIERS] = 30.0;
        p[P_PLANE_MAX_PLANES] = 6.0;
        p[P_OBSTACLE_MIN_HEIGHT_UNITS] = 0.10;
        p[P_OBSTACLE_MAX_HEIGHT_UNITS] = 0.0;
        p[P_INFLATION_UNITS] = 0.0;
        p[P_GROUND_FREE_BAND_UNITS] = 0.05;
        p[P_TRAJECTORY_CORRIDOR_UNITS] = 0.6;
        p[P_MIN_NORMAL_UP_DOT] = 0.90;
        p[P_MARGIN_CELLS] = 2.0;
        return p;
    }

    /** Default flags: all points obstacles, allow unknown, smooth, relative fallback, trajectory free. */
    public static boolean[] buildDefaultFlags() {
        boolean[] f = new boolean[F_COUNT];
        f[F_ALL_OBSTACLES] = true;
        f[F_ALLOW_UNKNOWN] = true;
        f[F_SMOOTH_PATH] = true;
        f[F_ALLOW_RELATIVE_FALLBACK] = true;
        f[F_MARK_GROUND_FREE] = true;
        f[F_MARK_TRAJECTORY_FREE] = true;
        f[F_FORCE_TRAJECTORY_FREE] = true;
        return f;
    }

    /**
     * Real v2.1 mono-map relative demo: NO gravity, NO metric scale, fallback
     * projection frame up=(0,0,1), heading=(0,1,0), 0.25 VO-unit cells, all map
     * points as obstacles, trajectory corridor 0.6, allow unknown, smoothing.
     * Result anchor.available=false, metric=false, path_length_m=0 by design.
     */
    public static String analyzeRelative(double[] xyz, double[] trajectory) {
        return nativeAnalyzeWorld(
                xyz, trajectory,
                new double[0], new double[0],
                new double[]{0.0, 0.0, 1.0}, new double[]{0.0, 1.0, 0.0},
                buildDefaultParams(), buildDefaultFlags(),
                new double[0], new double[0]);
    }

    /**
     * Manual-hypothesis metric anchor for the real map: caller supplies up and
     * camera height H_m (and possibly known cell).  This is NOT measured gravity
     * and NOT a validated metric reconstruction; result anchor.mode / notes say
     * how it was obtained.
     */
    public static String analyzeWithManualUp(double[] xyz, double[] trajectory,
                                             double[] gravityUp, double cameraHeightM) {
        double[] p = buildDefaultParams();
        p[P_CAMERA_HEIGHT_M] = cameraHeightM;
        p[P_GROUND_FREE_BAND_UNITS] = 0.30;
        p[P_OBSTACLE_MIN_HEIGHT_UNITS] = 0.20;
        p[P_OBSTACLE_MAX_HEIGHT_UNITS] = 4.50;
        boolean[] f = buildDefaultFlags();
        f[F_ALL_OBSTACLES] = false;
        return nativeAnalyzeWorld(
                xyz, trajectory,
                gravityUp, new double[0],
                new double[]{0.0, 0.0, 1.0}, new double[]{0.0, 1.0, 0.0},
                p, f, new double[0], new double[0]);
    }
}
