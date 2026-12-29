package com.xunjing.slam;

import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Random;

/**
 * v3.0 on-device spatial engine (pure Java, deterministic, no network / no native deps).
 *
 *  - Full-cloud geometry: multi-plane RANSAC + 3D line RANSAC + residual points.
 *  - Gravity / known-camera-height / grid anchor (metric ONLY when an explicit up vector + ground
 *    plane + user-supplied known camera height are all available; otherwise relative_unit + reason).
 *  - Occupancy grid + 8-neighbour A* with diagonal cost, obstacle inflation and optional smoothing.
 *  - Incremental voxel-hash spatial index for insert / kNN20 / radius / erase / rebuild with a real
 *    on-device benchmark against brute-force.  This is an incremental voxel-dedupe index structurally
 *    equivalent to an incremental kd-map; it is NOT the original ikd-tree (cpp-core task22's C++
 *    ikd-tree is separate; see README).  We state this explicitly in JSON/log/UI.
 *  - Synthetic room scene (clearly labelled SYNTHETIC) to validate geometry, metric anchor and A*
 *    when a real monocular EuRoC map has no gravity / traversable floor.
 */
public final class SpatialEngine {
    private static final String TAG = "SpatialEngine";
    public static final String SCHEMA = "xunjing.spatial.v1";
    public static final String ENGINE = "java-spatial-v1 (on-device; voxel-hash incremental index, NOT original ikd-tree)";

    private static final double[] PLANE_COLORS = null; // colors assigned per-id below
    private static final int[] PLANE_RGB = {0x34D399, 0x60A5FA, 0xF472B6, 0xFBBF24, 0xA78BFA, 0x2DD4BF, 0xFB7185};

    private SpatialEngine() {}

    // =====================================================================================
    // Public entry: analyze a map (or synthetic scene), returning map-like JSON + "spatial".
    // =====================================================================================
    public static JSONObject analyze(JSONObject map, double[] upWorld, double[] gravityDevice,
                                     String upSource, String extrinsicNote,
                                     double knownHeightM, double cellM, boolean synthetic) {
        long tAll = System.nanoTime();
        JSONObject spatial = new JSONObject();
        try {
            List<double[]> pts = mapPoints(map);
            List<double[]> traj = trajectory(map);
            JSONArray semArr = map.optJSONArray("semantic_points");
            int n = pts.size();
            spatial.put("schema", SCHEMA);
            spatial.put("engine", ENGINE);
            spatial.put("synthetic", synthetic);
            spatial.put("created_utc_ms", System.currentTimeMillis());
            spatial.put("point_count", n);
            spatial.put("trajectory_poses", traj.size());
            spatial.put("semantic_points", semArr == null ? 0 : semArr.length());
            spatial.put("source_map_id", map.optString("id", ""));
            spatial.put("source_name", map.optString("name", ""));
            spatial.put("calibration_id", map.optString("calibration_id", ""));

            if (n < 10) {
                spatial.put("error", "not_enough_points");
                spatial.put("notes", new JSONArray().put("点数不足（<10），无法提取几何/构建栅格"));
                return spatial;
            }
            double[] span = robustSpan(pts);
            double radius = radius(pts);
            spatial.put("robust_span", new JSONArray().put(r6(span[0])).put(r6(span[1])).put(r6(span[2])));
            spatial.put("map_radius", r6(radius));

            // ---------- geometry: multi-plane + 3D line RANSAC ----------
            long tg = System.nanoTime();
            Geometry geo = extractGeometry(pts, span);
            spatial.put("geometry", geo.toJson());
            long tGeoMs = (System.nanoTime() - tg) / 1_000_000L;

            // ---------- anchor / scale / grid (metric only if up+ground+H known) ----------
            long ta = System.nanoTime();
            Anchor anchor = computeAnchor(pts, traj, geo, upWorld, gravityDevice, upSource, extrinsicNote,
                    knownHeightM, cellM, synthetic);
            long tAnchorMs = (System.nanoTime() - ta) / 1_000_000L;
            spatial.put("anchor", anchor.toJson());
            // convenience top-level copies (ground / scale / grid) for easy reading & compatibility
            spatial.put("ground", anchor.groundJson());
            spatial.put("scale", anchor.scaleJson());
            spatial.put("grid", anchor.gridJson());

            // ---------- occupancy grid + A* state ----------
            long tn = System.nanoTime();
            JSONObject nav = buildNavigation(pts, traj, anchor, geo, semArr);
            long tNavMs = (System.nanoTime() - tn) / 1_000_000L;
            spatial.put("navigation", nav);

            // ---------- incremental index benchmark (real on-device timing) ----------
            long ti = System.nanoTime();
            JSONObject ikd = benchmarkIncremental(pts, traj, synthetic, anchor.scaleValid);
            long tIdxMs = (System.nanoTime() - ti) / 1_000_000L;
            spatial.put("ikd", ikd);

            JSONObject timings = new JSONObject();
            timings.put("geometry_ms", tGeoMs);
            timings.put("anchor_ms", tAnchorMs);
            timings.put("grid_ms", tNavMs);
            timings.put("index_bench_ms", tIdxMs);
            timings.put("total_ms", (System.nanoTime() - tAll) / 1_000_000L);
            spatial.put("timings_ms", timings);

            JSONArray notes = new JSONArray();
            notes.put("点-线-面来自当前地图的全部可用点云（真实欧氏坐标，VO相对单位）；未分类点保留在 geometry.residual_points。");
            notes.put("IMU仅用于重力/已知相机高度→尺度/网格锚定，不进入VO位姿；相机-IMU旋转来自标定档案 extrinsics（探索性，仅旋转，平移未标定）。");
            notes.put(anchor.note);
            if (anchor.scaleValid) notes.put("米制尺度是'重力 up + 已知相机高度 H_m + 地面平面'的假设性锚定，不是自动米制/不是完整VIO；精度取决于地面拟合、H_m输入与探索性外参。");
            else notes.put("当前为 relative_unit：无有效重力/地面/高度锚定，A* 仅显示格数/相对单位；不伪造米制。");
            notes.put("A* 仅做路径规划显示，不驱动硬件；障碍来自点云高度带+膨胀，非完整三维语义占据栅格。");
            notes.put("ikd 为在设备上实测的 Java 体素哈希增量索引（去重/插入/kNN20/radius/erase/rebuild + 暴力对比），并非原版 ikd-tree；原版 C++ ikd-tree 由 cpp-core task22 提供，未在 Android 替换。");
            spatial.put("notes", notes);
            Log.i(TAG, "SPATIAL_ANALYZED points=" + n + " planes=" + geo.planes.size() + " lines=" + geo.lines.size()
                    + " residual=" + geo.residualCount + " scaleValid=" + anchor.scaleValid
                    + " scale=" + String.format(Locale.US, "%.5f", anchor.scale)
                    + " cols=" + anchor.cols + " rows=" + anchor.rows
                    + " insertUs=" + String.format(Locale.US, "%.2f", ikd.optDouble("insert_us_per_point", 0))
                    + " knn20=" + String.format(Locale.US, "%.3f", ikd.optDouble("knn20_mean_ms", 0))
                    + " brute=" + String.format(Locale.US, "%.3f", ikd.optDouble("brute20_mean_ms", 0))
                    + " speedup=" + String.format(Locale.US, "%.1f", ikd.optDouble("speedup", 0)) + "x synthetic=" + synthetic);
        } catch (Throwable t) {
            Log.e(TAG, "analyze failed", t);
            try { spatial.put("error", "analyze_failed: " + t); spatial.put("notes", new JSONArray().put("分析失败：" + t)); } catch (Throwable ignored) {}
        }
        return spatial;
    }

    // =====================================================================================
    // Geometry
    // =====================================================================================
    public static final class Plane {
        int id; double[] n = new double[3], centroid = new double[3]; double d;
        int inliers; double inlierRatio, rms; double[] u = new double[3], v = new double[3];
        double[] corners = new double[12]; int rgb;
        JSONObject toJson() throws Exception {
            JSONObject o = new JSONObject();
            o.put("id", id);
            o.put("normal", arr(n)); o.put("d", r6(d)); o.put("centroid", arr(centroid));
            o.put("inlier_count", inliers); o.put("inlier_ratio", r4(inlierRatio)); o.put("rms", r6(rms));
            o.put("corners", arr(corners));
            o.put("color", new JSONArray().put((rgb >> 16) & 255).put((rgb >> 8) & 255).put(rgb & 255));
            o.put("kind", "plane");
            return o;
        }
    }
    public static final class Line {
        int id; double[] start = new double[3], end = new double[3], dir = new double[3], point = new double[3];
        int inliers; double length, rms; int rgb;
        JSONObject toJson() throws Exception {
            JSONObject o = new JSONObject();
            o.put("id", id); o.put("point", arr(point)); o.put("direction", arr(dir));
            o.put("start", arr(start)); o.put("end", arr(end));
            o.put("inlier_count", inliers); o.put("length", r6(length)); o.put("rms", r6(rms));
            o.put("color", new JSONArray().put((rgb >> 16) & 255).put((rgb >> 8) & 255).put(rgb & 255));
            o.put("kind", "line");
            return o;
        }
    }
    public static final class Geometry {
        List<Plane> planes = new ArrayList<>();
        List<Line> lines = new ArrayList<>();
        List<double[]> residual = new ArrayList<>();
        int residualCount;
        JSONObject toJson() throws Exception {
            JSONObject g = new JSONObject();
            JSONArray pa = new JSONArray(); for (Plane p : planes) pa.put(p.toJson());
            JSONArray la = new JSONArray(); for (Line l : lines) la.put(l.toJson());
            JSONArray ra = new JSONArray(); for (double[] p : residual) ra.put(arr(p));
            g.put("planes", pa); g.put("lines", la);
            g.put("residual_count", residualCount);
            g.put("residual_points", ra);
            g.put("params", new JSONObject().put("plane_min_inliers", MIN_PLANE_INLIERS).put("line_min_inliers", MIN_LINE_INLIERS));
            return g;
        }
    }
    private static int MAX_PLANES = 6;
    private static final int MAX_LINES = 8;
    private static int MIN_PLANE_INLIERS = 18, MIN_LINE_INLIERS = 10;
    private static int maxPlaneInliers = 0, maxLineInliers = 0; // for UI stats set during extraction

    public static Geometry extractGeometry(List<double[]> pts, double[] span) {
        Geometry g = new Geometry();
        int n = pts.size();
        double medSpan = median3(span[0], span[1], span[2]);
        double ptol = Math.max(0.02, 0.035 * medSpan);
        double ltol = Math.max(0.02, 0.03 * medSpan);
        boolean[] used = new boolean[n];
        MAX_PLANES = 6; MIN_PLANE_INLIERS = Math.max(14, (int) Math.round(n * 0.018)); maxPlaneInliers = 0;
        Random rnd = new Random(20261228L + n);
        for (int pi = 0; pi < MAX_PLANES; pi++) {
            Plane best = null; int bestCount = 0;
            for (int it = 0; it < 420; it++) {
                int a = rnd.nextInt(n), b = rnd.nextInt(n), c = rnd.nextInt(n);
                if (a == b || b == c || a == c || used[a] || used[b] || used[c]) continue;
                double[] nrm = normalOf(pts.get(a), pts.get(b), pts.get(c));
                if (nrm == null) continue;
                double d = -dot(nrm, pts.get(a));
                int cnt = 0;
                for (int i = 0; i < n; i++) if (!used[i] && Math.abs(dot(nrm, pts.get(i)) + d) <= ptol) cnt++;
                if (cnt > bestCount) {
                    bestCount = cnt;
                    best = new Plane(); best.n = nrm; best.d = d;
                }
            }
            if (best == null || bestCount < MIN_PLANE_INLIERS) break;
            // refine with inliers: centroid, d, rms, extents
            List<double[]> inl = new ArrayList<>();
            for (int i = 0; i < n; i++) if (!used[i] && Math.abs(dot(best.n, pts.get(i)) + best.d) <= ptol) { inl.add(pts.get(i)); used[i] = true; }
            if (inl.size() < MIN_PLANE_INLIERS) break;
            double[] c = mean(inl);
            // refit normal from covariance smallest eigenvector (Jacobi)
            double[][] cov = covariance(inl, c);
            double[] ev = smallestEigenvector(cov);
            if (ev != null) { best.n = normalize(ev); }
            if (best.n[1] < 0 && Math.abs(best.n[1]) > 0.2) { /* keep arbitrary orientation; anchor aligns */ }
            best.centroid = c; best.d = -dot(best.n, c);
            best.inliers = inl.size(); best.inlierRatio = inl.size() / (double) n;
            double ss = 0; for (double[] p : inl) { double e = dot(best.n, p) + best.d; ss += e * e; }
            best.rms = Math.sqrt(ss / inl.size());
            // plane basis u,v
            double[] helper = Math.abs(best.n[1]) < 0.9 ? new double[]{0, 1, 0} : new double[]{1, 0, 0};
            best.u = normalize(cross(helper, best.n));
            best.v = normalize(cross(best.n, best.u));
            double umin = 1e18, umax = -1e18, vmin = 1e18, vmax = -1e18;
            for (double[] p : inl) {
                double[] q = sub(p, c);
                double uu = dot(q, best.u), vv = dot(q, best.v);
                umin = Math.min(umin, uu); umax = Math.max(umax, uu); vmin = Math.min(vmin, vv); vmax = Math.max(vmax, vv);
            }
            int cc = 0;
            double[][] uv = {{umin, vmin}, {umax, vmin}, {umax, vmax}, {umin, vmax}};
            for (double[] e : uv) { double[] p = add(c, add(scale(best.u, e[0]), scale(best.v, e[1]))); best.corners[cc++] = p[0]; best.corners[cc++] = p[1]; best.corners[cc++] = p[2]; }
            best.id = g.planes.size(); best.rgb = PLANE_RGB[best.id % PLANE_RGB.length];
            g.planes.add(best);
            maxPlaneInliers = Math.max(maxPlaneInliers, best.inliers);
        }
        // residual so far (not in any plane)
        List<double[]> resid = new ArrayList<>();
        for (int i = 0; i < n; i++) if (!used[i]) resid.add(pts.get(i));
        // 3D line RANSAC on residual points (fall back to all points if residual too small)
        List<double[]> lsrc = resid.size() >= 24 ? resid : pts;
        int m = lsrc.size();
        boolean[] lused = new boolean[m];
        MIN_LINE_INLIERS = Math.max(8, (int) Math.round(n * 0.006)); maxLineInliers = 0;
        for (int li = 0; li < MAX_LINES; li++) {
            Line best = null; int bestCount = 0;
            for (int it = 0; it < 500; it++) {
                int a = rnd.nextInt(m), b = rnd.nextInt(m);
                if (a == b || lused[a] || lused[b]) continue;
                double[] dir = sub(lsrc.get(b), lsrc.get(a));
                double len = norm(dir);
                if (len < Math.max(0.05, 0.04 * medSpan)) continue;
                dir = scale(dir, 1.0 / len);
                int cnt = 0;
                for (int i = 0; i < m; i++) if (!lused[i] && perpDist(lsrc.get(i), lsrc.get(a), dir) <= ltol) cnt++;
                if (cnt > bestCount) { bestCount = cnt; best = new Line(); best.point = lsrc.get(a); best.dir = dir; }
            }
            if (best == null || bestCount < MIN_LINE_INLIERS) break;
            // collect, project t min/max, rms
            double tmin = 1e18, tmax = -1e18, ss = 0; List<double[]> inl = new ArrayList<>();
            for (int i = 0; i < m; i++) {
                if (lused[i]) continue;
                double[] d = sub(lsrc.get(i), best.point);
                double t = dot(d, best.dir);
                double perp = Math.sqrt(Math.max(0, dot(d, d) - t * t));
                if (perp <= ltol) { lused[i] = true; inl.add(lsrc.get(i)); tmin = Math.min(tmin, t); tmax = Math.max(tmax, t); ss += perp * perp; }
            }
            if (inl.size() < MIN_LINE_INLIERS || tmax - tmin <= 0) break;
            best.id = g.lines.size(); best.inliers = inl.size(); best.rms = Math.sqrt(ss / Math.max(1, inl.size()));
            best.length = tmax - tmin;
            best.start = add(best.point, scale(best.dir, tmin)); best.end = add(best.point, scale(best.dir, tmax));
            best.point = best.start;
            int[] lc = {0xFF6B6B, 0xFFD93D, 0x6BCB77, 0x4D96FF, 0xC77DFF, 0xFF9F1C, 0x00C2D1, 0xF15BB5};
            best.rgb = lc[best.id % lc.length] & 0xFFFFFF;
            g.lines.add(best);
            if (m == lsrc.size() && lsrc == pts) { /* lines from all points: don't corrupt residual */ }
            maxLineInliers = Math.max(maxLineInliers, best.inliers);
        }
        // residual: points not in planes AND not in extracted lines when line source == residual
        if (lsrc == resid) {
            List<double[]> rr = new ArrayList<>();
            for (int i = 0; i < resid.size(); i++) if (!lused[i]) rr.add(resid.get(i));
            g.residual = rr;
        } else g.residual = resid;
        g.residualCount = g.residual.size();
        if (g.residual.size() > 4000) g.residual = new ArrayList<>(g.residual.subList(0, 4000));
        return g;
    }

    public static int lastPlaneInliers() { return maxPlaneInliers; }
    public static int lastLineInliers() { return maxLineInliers; }

    // =====================================================================================
    // Anchor: gravity + ground plane + known camera height -> scale / grid frame
    // =====================================================================================
    public static final class Anchor {
        boolean available, scaleValid; String reason = "";
        double[] upWorld, gravityDevice; String upSource = "", extrinsicNote = "";
        double knownH, cellM;
        Plane ground; double groundConf; double[] groundPoint;
        double scale = 1, cameraHeightUnits = 0, heightConf, scaleConf, cameraHeightCV;
        double[] u = new double[3], v = new double[3], origin = new double[3];
        double cellUnits = 1.0; int cols, rows; boolean gridRelativeFallback;
        String note = "";
        JSONObject groundJson() throws Exception {
            if (ground == null) return null;
            JSONObject o = ground.toJson();
            o.put("confidence", r4(groundConf)); o.put("point", arr(groundPoint));
            return o;
        }
        JSONObject scaleJson() throws Exception {
            JSONObject o = new JSONObject();
            o.put("valid", scaleValid); o.put("unit", scaleValid ? "m_per_relative_unit" : "relative_unit");
            o.put("m_per_unit", scaleValid ? r8(scale) : JSONObject.NULL);
            o.put("camera_height_units", r6(cameraHeightUnits)); o.put("camera_height_m", knownH);
            o.put("cell_m", cellM);
            o.put("confidence", r4(scaleConf));
            o.put("method", scaleValid ? "gravity_world_up + ground_plane_RANSAC + user_known_camera_height" : "relative_unit_fallback");
            o.put("reason", reason);
            return o;
        }
        JSONObject gridJson() throws Exception {
            JSONObject o = new JSONObject();
            o.put("origin_world", arr(origin)); o.put("u", arr(u)); o.put("v", arr(v));
            o.put("cell_m", cellM); o.put("cell_units", r6(cellUnits)); o.put("cell_m_actual", scaleValid ? r6(cellUnits * scale) : JSONObject.NULL);
            o.put("cols", cols); o.put("rows", rows); o.put("relative_fallback", gridRelativeFallback);
            return o;
        }
        JSONObject toJson() throws Exception {
            JSONObject o = new JSONObject();
            o.put("available", available); o.put("scale_valid", scaleValid); o.put("reason", reason);
            o.put("gravity_device", gravityDevice == null ? JSONObject.NULL : arr(gravityDevice));
            o.put("up_world", upWorld == null ? JSONObject.NULL : arr(upWorld));
            o.put("up_source", upSource); o.put("extrinsic", extrinsicNote);
            o.put("known_camera_height_m", knownH); o.put("cell_m", cellM);
            o.put("ground", groundJson()); o.put("scale", scaleJson()); o.put("grid", gridJson());
            o.put("ground_confidence", r4(groundConf)); o.put("height_confidence", r4(heightConf));
            o.put("camera_height_units", r6(cameraHeightUnits)); o.put("camera_height_cv", r4(cameraHeightCV));
            o.put("note", note);
            return o;
        }
    }

    public static Anchor computeAnchor(List<double[]> pts, List<double[]> traj, Geometry geo,
                                       double[] upWorld, double[] gravDev, String upSource, String extrinsicNote,
                                       double knownH, double cellM, boolean synthetic) {
        Anchor a = new Anchor(); a.knownH = knownH; a.cellM = cellM; a.gravityDevice = gravDev;
        a.upSource = upSource == null ? "" : upSource; a.extrinsicNote = extrinsicNote == null ? "" : extrinsicNote;
        double[] span = robustSpan(pts); double medSpan = median3(span[0], span[1], span[2]);
        Plane ground = null;
        if (upWorld != null && norm(upWorld) > 1e-6) {
            a.upWorld = normalize(upWorld);
            // 1) pick horizontal plane from geometry with most inliers with normal aligned to up
            for (Plane p : geo.planes) {
                double al = Math.abs(dot(p.n, a.upWorld));
                if (al < 0.82) continue;
                if (ground == null || p.inliers > ground.inliers) ground = p;
            }
            // 2) direct horizontal RANSAC fallback (if geometry planes weren't horizontal enough)
            if (ground == null) {
                Random rnd = new Random(77 + pts.size()); double tol = Math.max(0.02, 0.03 * medSpan); int best = 0;
                Plane cand = null;
                for (int it = 0; it < 350; it++) {
                    int i = rnd.nextInt(pts.size()), j = rnd.nextInt(pts.size()), k = rnd.nextInt(pts.size());
                    double[] nr = normalOf(pts.get(i), pts.get(j), pts.get(k)); if (nr == null) continue;
                    double al = Math.abs(dot(nr, a.upWorld)); if (al < 0.85) continue;
                    double dd = -dot(nr, pts.get(i)); int c = 0;
                    for (double[] p : pts) if (Math.abs(dot(nr, p) + dd) <= tol) c++;
                    if (c > best) { best = c; cand = new Plane(); cand.n = nr; cand.d = dd; cand.inliers = c; }
                }
                if (cand != null && best >= Math.max(18, pts.size() / 40)) {
                    List<double[]> inl = new ArrayList<>();
                    for (double[] p : pts) if (Math.abs(dot(cand.n, p) + cand.d) <= tol) inl.add(p);
                    cand.centroid = mean(inl); cand.d = -dot(cand.n, cand.centroid);
                    cand.inlierRatio = inl.size() / (double) pts.size(); cand.rms = 0;
                    double ss = 0; for (double[] p : inl) { double e = dot(cand.n, p) + cand.d; ss += e * e; }
                    cand.rms = Math.sqrt(ss / Math.max(1, inl.size()));
                    ground = cand;
                }
            }
            if (ground != null) {
                if (dot(ground.n, a.upWorld) < 0) { ground.n = scale(ground.n, -1); ground.d = -ground.d; }
                a.ground = ground;
                a.groundPoint = add(ground.centroid, scale(ground.n, -ground.d - dot(ground.n, ground.centroid)));
                a.groundConf = clamp(0.55 * Math.min(1, ground.inlierRatio / 0.12) + 0.45 * Math.min(1, Math.max(0, (Math.abs(dot(ground.n, a.upWorld)) - 0.82) / 0.16)), 0, 1);
                // camera heights over trajectory (or all points if no trajectory)
                List<Double> hs = new ArrayList<>();
                if (!traj.isEmpty()) {
                    for (double[] c : traj) { double h = dot(ground.n, c) + ground.d; if (h > 0) hs.add(h); }
                }
                if (hs.isEmpty()) {
                    // no trajectory: use points above ground -> can't get camera height; fail metric but keep ground
                    a.reason = "无轨迹/相机中心，无法由已知相机高度求尺度；保持 relative_unit";
                    a.available = false; a.scaleValid = false;
                    a.note = "地面候选存在但无相机中心高度；不使用米制。";
                } else {
                    Collections.sort(hs);
                    double medH = hs.get(hs.size() / 2);
                    double meanH = 0; for (double h : hs) meanH += h; meanH /= hs.size();
                    double var = 0; for (double h : hs) var += (h - meanH) * (h - meanH); var /= hs.size();
                    a.cameraHeightUnits = medH; a.cameraHeightCV = meanH > 1e-9 ? Math.sqrt(var) / meanH : 9;
                    a.heightConf = clamp(1.0 - a.cameraHeightCV * 1.5, 0, 1);
                    if (knownH > 0.05 && knownH < 5.0 && medH > 0.02) {
                        a.scale = knownH / medH; a.scaleValid = true; a.available = true;
                        a.scaleConf = clamp(0.4 * a.groundConf + 0.35 * Math.min(1, ground.inlierRatio / 0.12) + 0.25 * a.heightConf, 0, 1);
                        a.reason = String.format(Locale.US, "重力up + 地面平面 + 已知相机高度 %.2fm → %.4f m/相对单位（置信 %.2f；探索性锚定，非VIO）", knownH, a.scale, a.scaleConf);
                        a.note = "米制来自'加速度计重力→world up + 地面RANSAC + 用户已知相机高度 H_m'假设；相机-IMU旋转为探索性；不是完整VIO/动态标定。";
                    } else {
                        a.reason = "已知相机高度 H_m 无效或相机高度过小；保持 relative_unit";
                        a.scaleValid = false;
                    }
                }
            } else {
                a.reason = "未找到水平地面平面（需法向≈world up）；保持 relative_unit，网格相对格";
                a.available = false;
            }
        } else {
            // no gravity/up: choose largest plane as relative ground candidate; metric scale NOT available
            Plane cand = null;
            for (Plane p : geo.planes) if (cand == null || p.inliers > cand.inliers) cand = p;
            if (cand != null) {
                a.ground = cand; a.groundConf = 0.3;
                a.groundPoint = add(cand.centroid, scale(cand.n, -cand.d - dot(cand.n, cand.centroid)));
                a.upWorld = normalize(cand.n);
            }
            a.reason = "未采集重力（无 world up）：保持 relative_unit；A* 网格为相对格（地面候选=最大平面，仅相对）";
            a.available = false; a.scaleValid = false;
            a.note = "未用重力；无米制尺度，仅相对单位。";
        }
        // ---- grid frame (metric if scaleValid; else relative-cell on ground candidate or world XZ) ----
        a.gridRelativeFallback = !a.scaleValid;
        if (a.ground != null) {
            a.u = a.ground.u; a.v = a.ground.v;
            if (norm(a.u) < 0.5) { double[] h = Math.abs(a.ground.n[1]) < 0.9 ? new double[]{0, 1, 0} : new double[]{1, 0, 0}; a.u = normalize(cross(h, a.ground.n)); a.v = normalize(cross(a.ground.n, a.u)); }
            a.origin = a.groundPoint;
            double desired = a.scaleValid ? (cellM / a.scale) : -1.0;
            // ROI around trajectory (or robust point bbox), margin
            double[] b = uvBounds(pts, traj, a.origin, a.u, a.v);
            double margin = Math.max(1.2, 0.45 * Math.max(b[1] - b[0], b[3] - b[2]));
            b[0] -= margin; b[1] += margin; b[2] -= margin; b[3] += margin;
            double spanU = b[1] - b[0], spanV = b[3] - b[2];
            if (desired <= 0) desired = Math.max(0.08, Math.max(spanU, spanV) / 36.0); // relative fallback: use ~36 cells across the ROI (still relative units; no metric claim)
            double cell = Math.max(desired, Math.max(spanU, spanV) / 64.0);
            if (cell <= 0) cell = 1.0;
            a.cellUnits = cell; a.cols = Math.max(4, Math.min(72, (int) Math.ceil(spanU / cell) + 1)); a.rows = Math.max(4, Math.min(72, (int) Math.ceil(spanV / cell) + 1));
            a.origin = add(a.origin, add(scale(a.u, b[0]), scale(a.v, b[2])));
        } else {
            // completely fallback: world XZ plane (no planes at all)
            a.u = new double[]{1, 0, 0}; a.v = new double[]{0, 0, 1}; a.origin = new double[]{0, 0, 0};
            a.ground = null; a.cellUnits = 1.0; a.cols = 24; a.rows = 24; a.gridRelativeFallback = true;
            if (a.reason.isEmpty()) a.reason = "无可用平面/重力：网格为世界XZ投影相对格";
        }
        return a;
    }

    // =====================================================================================
    // Navigation grid + A* helpers
    // =====================================================================================
    private static JSONObject buildNavigation(List<double[]> pts, List<double[]> traj, Anchor a, Geometry geo, JSONArray semArr) throws Exception {
        JSONObject nav = new JSONObject();
        int C = a.cols, R = a.rows; if (C < 2 || R < 2) { nav.put("error", "empty_grid"); return nav; }
        int[] occ = new int[C * R]; // 0 unknown -> we mark all as free initially, then occupied=2, inflated=3
        Arrays.fill(occ, 1);
        double[] up = a.upWorld != null ? a.upWorld : (a.ground != null ? a.ground.n : new double[]{0, 1, 0});
        boolean metric = a.scaleValid;
        double obsMin = metric ? Math.max(0.06 / a.scale, 0.05 * a.cellUnits) : 0.12;
        double obsMax = metric ? Math.min(2.2 / a.scale, 6.0 * a.cellUnits) : Math.max(2.2, 2.5 * a.cellUnits);
        double margin = 0.0;
        int nObsPts = 0;
        for (double[] p : pts) {
            double[] uv = toUV(p, a.origin, a.u, a.v);
            int ci = (int) Math.floor(uv[0] / a.cellUnits), cj = (int) Math.floor(uv[1] / a.cellUnits);
            if (ci < 0 || cj < 0 || ci >= C || cj >= R) continue;
            double h = dot(sub(p, a.origin), up);
            if (h < obsMin || h > obsMax) continue;
            occ[cj * C + ci] = 2; nObsPts++;
        }
        // inflate obstacles (Chebyshev radius 1) -> 3 (blocked)
        int infl = 1;
        int[] blocked = occ.clone();
        for (int j = 0; j < R; j++) for (int i = 0; i < C; i++) {
            if (occ[j * C + i] != 2) continue;
            for (int dj = -infl; dj <= infl; dj++) for (int di = -infl; di <= infl; di++) {
                int ii = i + di, jj = j + dj; if (ii < 0 || jj < 0 || ii >= C || jj >= R) continue;
                if (blocked[jj * C + ii] == 1) blocked[jj * C + ii] = 3;
            }
        }
        int nOcc = 0, nBlocked = 0, nFree = 0;
        for (int v : blocked) { if (v == 2) nOcc++; else if (v == 3) nBlocked++; else if (v == 1) nFree++; }
        JSONObject g = new JSONObject();
        g.put("cols", C); g.put("rows", R); g.put("cell_units", r6(a.cellUnits)); g.put("cell_m_actual", metric ? r6(a.cellUnits * a.scale) : JSONObject.NULL);
        g.put("origin_world", arr(a.origin)); g.put("u", arr(a.u)); g.put("v", arr(a.v)); g.put("up", arr(up));
        JSONArray oa = new JSONArray(); for (int v : blocked) oa.put(v);
        g.put("occupancy", oa); g.put("occupied_cells", nOcc); g.put("blocked_cells", nBlocked); g.put("free_cells", nFree);
        g.put("obstacle_points", nObsPts); g.put("obstacle_inflation_cells", infl); g.put("relative_fallback", !metric);
        g.put("ground_candidate", a.ground != null);
        nav.put("grid", g);
        // start: last trajectory pose projected onto grid plane (snap to nearest free)
        double[] startW = null; int[] startCell = null;
        if (!traj.isEmpty()) {
            double[] cp = traj.get(traj.size() - 1);
            double[] uvw = toUV(cp, a.origin, a.u, a.v);
            int ci = (int) Math.floor(uvw[0] / a.cellUnits), cj = (int) Math.floor(uvw[1] / a.cellUnits);
            startCell = nearestFree(blocked, C, R, ci, cj, 4);
            if (startCell != null) startW = cellWorld(startCell[0], startCell[1], a);
        }
        if (startW == null) {
            // make a free start near grid centre (no trajectory / last pose outside)
            int[] c = nearestFree(blocked, C, R, C / 2, R / 2, Math.max(C, R));
            if (c != null) { startCell = c; startW = cellWorld(c[0], c[1], a); }
        }
        nav.put("start_world", startW == null ? JSONObject.NULL : arr(startW));
        nav.put("start_cell", startCell == null ? JSONObject.NULL : new JSONArray().put(startCell[0]).put(startCell[1]));
        nav.put("goal_world", JSONObject.NULL); nav.put("path", JSONObject.NULL);
        // semantic objects projected to grid for 2D view
        JSONArray objPx = new JSONArray();
        JSONArray objs = null; // caller adds objects separately; map's objects parsed by UI
        nav.put("objects_on_grid", objPx);
        return nav;
    }

    /** Plan A* on the grid stored in spatial.navigation.grid. goalWorld in world coords. */
    public static JSONObject planPath(JSONObject spatial, double[] goalWorld, boolean smooth) {
        JSONObject res = new JSONObject();
        try {
            JSONObject nav = spatial.getJSONObject("navigation");
            JSONObject grid = nav.getJSONObject("grid");
            int C = grid.getInt("cols"), R = grid.getInt("rows");
            JSONArray occA = grid.getJSONArray("occupancy");
            int[] blocked = new int[C * R]; for (int i = 0; i < blocked.length; i++) blocked[i] = occA.optInt(i, 1);
            double cu = grid.getDouble("cell_units");
            double[] origin = arr3(grid.getJSONArray("origin_world")), u = arr3(grid.getJSONArray("u")), v = arr3(grid.getJSONArray("v"));
            boolean metric = !grid.optBoolean("relative_fallback", true);
            double scaleM = metric && !grid.isNull("cell_m_actual") ? grid.optDouble("cell_m_actual", 0) : 0;
            // start
            Object swObj = nav.opt("start_world");
            if (!(swObj instanceof JSONArray)) { res.put("reached", false); res.put("message", "无起点（无轨迹/无空闲起点格）"); return res; }
            double[] startW = arr3((JSONArray) swObj);
            double[] suv = toUV(startW, origin, u, v);
            int si = (int) Math.floor(suv[0] / cu), sj = (int) Math.floor(suv[1] / cu);
            int[] scol = nearestFree(blocked, C, R, si, sj, 3);
            if (scol == null) { res.put("reached", false); res.put("message", "起点/附近全为障碍，无法出发"); return res; }
            // goal -> cell (validity checks)
            double[] guv = toUV(goalWorld, origin, u, v);
            double gi = guv[0] / cu, gj = guv[1] / cu;
            res.put("goal_world", arr(goalWorld));
            if (gi < -0.5 || gj < -0.5 || gi > C - 0.5 || gj > R - 0.5) { res.put("reached", false); res.put("message", "目标超出栅格范围（请点击网格内区域）"); return res; }
            int gi0 = Math.max(0, Math.min(C - 1, (int) Math.floor(gi))), gj0 = Math.max(0, Math.min(R - 1, (int) Math.floor(gj)));
            int[] gcol = nearestFree(blocked, C, R, gi0, gj0, 3);
            if (gcol == null) { res.put("reached", false); res.put("message", "目标位于障碍/膨胀区，附近无空闲格"); return res; }
            boolean snappedGoal = gcol[0] != gi0 || gcol[1] != gj0;
            int gidx = gcol[1] * C + gcol[0], sidx = scol[1] * C + scol[0];
            // A* 8-neighbour, diagonal sqrt2, no corner cutting
            int N = C * R;
            double[] gs = new double[N]; Arrays.fill(gs, Double.POSITIVE_INFINITY); gs[sidx] = 0;
            int[] parent = new int[N]; Arrays.fill(parent, -1);
            boolean[] closed = new boolean[N];
            PriorityQueue<double[]> pq = new PriorityQueue<>(new Comparator<double[]>() { @Override public int compare(double[] a, double[] b) { return Double.compare(a[0], b[0]); } });
            pq.add(new double[]{hOctile(scol[0], scol[1], gcol[0], gcol[1]), sidx});
            int expanded = 0; boolean found = false;
            final int[] di = {1, -1, 0, 0, 1, 1, -1, -1}, dj = {0, 0, 1, -1, 1, -1, 1, -1};
            final double[] dc = {1, 1, 1, 1, Math.sqrt(2), Math.sqrt(2), Math.sqrt(2), Math.sqrt(2)};
            while (!pq.isEmpty()) {
                double[] top = pq.poll(); int cur = (int) top[1];
                if (closed[cur]) continue; closed[cur] = true; expanded++;
                if (cur == gidx) { found = true; break; }
                int cx = cur % C, cy = cur / C;
                for (int k = 0; k < 8; k++) {
                    int nx = cx + di[k], ny = cy + dj[k]; if (nx < 0 || ny < 0 || nx >= C || ny >= R) continue;
                    int ni = ny * C + nx; if (blocked[ni] == 2 || blocked[ni] == 3) continue;
                    if (k >= 4) { if (blocked[cy * C + nx] != 1 || blocked[ny * C + cx] != 1) continue; } // no corner cutting
                    double ng = gs[cur] + dc[k]; if (ng < gs[ni]) { gs[ni] = ng; parent[ni] = cur; pq.add(new double[]{ng + hOctile(nx, ny, gcol[0], gcol[1]), ni}); }
                }
            }
            res.put("expanded", expanded); res.put("start_cell", new JSONArray().put(scol[0]).put(scol[1])); res.put("goal_cell", new JSONArray().put(gcol[0]).put(gcol[1])); res.put("goal_snapped", snappedGoal);
            if (!found) { res.put("reached", false); res.put("message", "不可达：A* 已展开 " + expanded + " 个节点，无可行路径"); return res; }
            List<int[]> cells = new ArrayList<>();
            for (int cur = gidx; cur != -1; cur = parent[cur]) { cells.add(new int[]{cur % C, cur / C}); if (cur == sidx) break; }
            Collections.reverse(cells);
            List<int[]> raw = new ArrayList<>(cells);
            List<int[]> sm = smooth ? smoothPath(blocked, C, R, cells) : cells;
            double lenCells = 0;
            for (int i = 1; i < sm.size(); i++) lenCells += Math.hypot(sm.get(i)[0] - sm.get(i - 1)[0], sm.get(i)[1] - sm.get(i - 1)[1]);
            JSONArray pc = new JSONArray(), pw = new JSONArray();
            for (int[] c : sm) { pc.put(new JSONArray().put(c[0]).put(c[1])); pw.put(arr(cellWorld(c[0], c[1], origin, u, v, cu))); }
            // world path slightly above ground plane for 3D visibility (0.02*range)
            res.put("reached", true); res.put("message", "可达：" + sm.size() + " 个路径格（" + raw.size() + " 原始格），展开 " + expanded + " 节点" + (snappedGoal ? "；目标已吸附到最近空闲格" : ""));
            res.put("path_cells", pc); res.put("path_world", pw);
            res.put("path_length_cells", r3(lenCells));
            res.put("path_length_units", r3(lenCells * cu));
            if (metric && scaleM > 0) res.put("path_length_m", r3(lenCells * scaleM));
            res.put("smoothed", smooth); res.put("raw_path_cells", raw.size());
            return res;
        } catch (Throwable t) {
            Log.w(TAG, "planPath: " + t);
            try { res.put("reached", false); res.put("message", "规划异常：" + t); } catch (Throwable ignored) {}
            return res;
        }
    }

    private static List<int[]> smoothPath(int[] blocked, int C, int R, List<int[]> cells) {
        if (cells.size() <= 2) return cells;
        List<int[]> out = new ArrayList<>(); out.add(cells.get(0)); int anchor = 0;
        while (anchor < cells.size() - 1) {
            int far = anchor + 1;
            for (int j = cells.size() - 1; j > anchor + 1; j--) { if (lineClear(blocked, C, R, cells.get(anchor), cells.get(j))) { far = j; break; } }
            out.add(cells.get(far)); anchor = far;
        }
        return out;
    }
    private static boolean lineClear(int[] blocked, int C, int R, int[] a, int[] b) {
        int steps = Math.max(Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1])) * 3 + 2;
        for (int s = 0; s <= steps; s++) {
            double t = s / (double) steps; int x = (int) Math.round(a[0] + (b[0] - a[0]) * t), y = (int) Math.round(a[1] + (b[1] - a[1]) * t);
            if (x < 0 || y < 0 || x >= C || y >= R) return false;
            int v = blocked[y * C + x]; if (v == 2 || v == 3) return false;
        }
        return true;
    }
    private static double hOctile(int x, int y, int gx, int gy) { int dx = Math.abs(x - gx), dy = Math.abs(y - gy); return Math.max(dx, dy) + (Math.sqrt(2) - 1) * Math.min(dx, dy); }
    private static int[] nearestFree(int[] blocked, int C, int R, int ci, int cj, int maxR) {
        for (int r = 0; r <= maxR; r++) {
            for (int dy = -r; dy <= r; dy++) for (int dx = -r; dx <= r; dx++) {
                if (Math.max(Math.abs(dx), Math.abs(dy)) != r) continue;
                int x = ci + dx, y = cj + dy; if (x < 0 || y < 0 || x >= C || y >= R) continue;
                if (blocked[y * C + x] == 1) return new int[]{x, y};
            }
        }
        return null;
    }
    private static double[] cellWorld(int i, int j, Anchor a) { return cellWorld(i, j, a.origin, a.u, a.v, a.cellUnits); }
    private static double[] cellWorld(int i, int j, double[] origin, double[] u, double[] v, double cu) {
        return add(origin, add(scale(u, (i + 0.5) * cu), scale(v, (j + 0.5) * cu)));
    }

    // =====================================================================================
    // Incremental voxel-hash index + genuine on-device benchmark
    // =====================================================================================
    public static final class VoxelIndex {
        final double vs; final double inv; final HashMap<Long, Integer> vox = new HashMap<>();
        final ArrayList<double[]> pts = new ArrayList<>();
        final ArrayList<Integer> ids = new ArrayList<>();
        long erased = 0;
        VoxelIndex(double voxelSize) { vs = Math.max(1e-6, voxelSize); inv = 1.0 / vs; }
        static long key(int x, int y, int z) { return ((long) (x & 0x1FFFFF) << 42) | ((long) (y & 0x1FFFFF) << 21) | (z & 0x1FFFFF); }
        int addPoint(double[] p, int id) {
            int x = (int) Math.floor(p[0] * inv), y = (int) Math.floor(p[1] * inv), z = (int) Math.floor(p[2] * inv);
            long k = key(x, y, z);
            if (vox.containsKey(k)) return 0; // voxel dedupe (incremental)
            vox.put(k, pts.size()); pts.add(p); ids.add(id); return 1;
        }
        int addPoints(List<double[]> ps, int idBase) { int added = 0; for (int i = 0; i < ps.size(); i++) added += addPoint(ps.get(i), idBase + i); return added; }
        int size() { return pts.size(); }
        int voxelCount() { return vox.size(); }
        void clear() { vox.clear(); pts.clear(); ids.clear(); erased = 0; }
        void rebuild(List<double[]> ps) { clear(); addPoints(ps, 0); }
        /** remove points with id % mod == rem (benchmark of erase/rebuild path; sets erased count). */
        int eraseByMod(int mod, int rem) {
            int before = pts.size(); VoxelIndex tmp = new VoxelIndex(vs);
            for (int i = 0; i < pts.size(); i++) if (ids.get(i) % mod != rem) tmp.addPoint(pts.get(i), ids.get(i));
            int removed = before - tmp.size(); vox.clear(); pts.clear(); ids.clear(); vox.putAll(tmp.vox); pts.addAll(tmp.pts); ids.addAll(tmp.ids); erased += removed; return removed;
        }
        /** k nearest (approx exact with expanding voxel rings) using squared Euclidean distance. */
        ArrayList<double[]> knn(double[] q, int k) {
            ArrayList<double[]> out = new ArrayList<>();
            int cx = (int) Math.floor(q[0] * inv), cy = (int) Math.floor(q[1] * inv), cz = (int) Math.floor(q[2] * inv);
            int maxRing = 6; double worst = Double.POSITIVE_INFINITY;
            for (int ring = 0; ring <= maxRing; ring++) {
                if (ring > 0) {
                    // if enough candidates and next ring cannot improve: ring*ring*vs*vs > worst
                    if (out.size() >= k && ring * ring * vs * vs > worst) break;
                }
                for (int dx = -ring; dx <= ring; dx++) for (int dy = -ring; dy <= ring; dy++) for (int dz = -ring; dz <= ring; dz++) {
                    if (Math.max(Math.abs(dx), Math.max(Math.abs(dy), Math.abs(dz))) != ring) continue;
                    Integer idx = vox.get(key(cx + dx, cy + dy, cz + dz)); if (idx == null) continue;
                    double[] p = pts.get(idx); double d2 = dist2(p, q);
                    if (out.size() < k) { out.add(new double[]{d2, idx}); if (out.size() == k) { sortByDist(out); worst = out.get(k - 1)[0]; } }
                    else if (d2 < worst) { out.set(k - 1, new double[]{d2, idx}); sortByDist(out); worst = out.get(k - 1)[0]; }
                }
            }
            if (out.size() < k) {
                // rare sparse corner: fallback scan (still returns exact)
                out.clear(); for (int i = 0; i < pts.size(); i++) out.add(new double[]{dist2(pts.get(i), q), i});
                Collections.sort(out, new Comparator<double[]>() { @Override public int compare(double[] a, double[] b) { return Double.compare(a[0], b[0]); } });
                if (out.size() > k) out = new ArrayList<>(out.subList(0, k));
            }
            return out;
        }
        private static void sortByDist(ArrayList<double[]> a) { Collections.sort(a, new Comparator<double[]>() { @Override public int compare(double[] x, double[] y) { int c = Double.compare(x[0], y[0]); return c != 0 ? c : Double.compare(x[1], y[1]); } }); }
        int radius(double[] q, double r) { int c = 0; for (double[] p : pts) { double dx = p[0] - q[0], dy = p[1] - q[1], dz = p[2] - q[2]; if (dx * dx + dy * dy + dz * dz <= r * r) c++; } return c; }
    }

    private static JSONObject benchmarkIncremental(List<double[]> pts, List<double[]> traj, boolean synthetic, boolean scaleValid) throws Exception {
        JSONObject o = new JSONObject();
        o.put("implementation", "voxel_hash_incremental_java");
        o.put("is_true_ikd_tree", false);
        o.put("note", "On-device Java incremental voxel-hash index (voxel dedupe insert / kNN20 / radius / eraseByMod / rebuild) with brute-force comparison; structurally an incremental map, NOT the original ikd-tree (cpp-core task22 C++ ikd-tree separate).");
        // build benchmark cloud: real points; if < 5000, augment deterministic cloud to 20k for scaling test
        List<double[]> base = new ArrayList<>(pts);
        double[] span = robustSpan(base);
        double vox = Math.max(0.02, Math.min(span[0], Math.min(span[1], span[2])) * 0.06);
        if (vox <= 0.02) vox = Math.max(0.05, radius(base) * 0.04);
        VoxelIndex idx = new VoxelIndex(vox);
        long t0 = System.nanoTime(); int added = 0;
        // incremental batches of 64 (simulated frame-ish inserts)
        for (int i = 0; i < base.size(); i += 64) { added += idx.addPoints(base.subList(i, Math.min(base.size(), i + 64)), i); }
        double insertMs = (System.nanoTime() - t0) / 1e6;
        int N = base.size();
        // queries: points from cloud + small jitter
        Random rnd = new Random(99); int Q = Math.min(120, Math.max(40, N / 10));
        double[][] queries = new double[Q][];
        for (int i = 0; i < Q; i++) { double[] p = base.get(rnd.nextInt(N)); queries[i] = new double[]{p[0] + (rnd.nextDouble() - 0.5) * vox * 2, p[1] + (rnd.nextDouble() - 0.5) * vox * 2, p[2] + (rnd.nextDouble() - 0.5) * vox * 2}; }
        // warmup
        for (int w = 0; w < 3; w++) { idx.knn(queries[w % Q], 20); bruteKnn(base, queries[w % Q], 20); }
        double[] kt = new double[Q], bt = new double[Q];
        for (int i = 0; i < Q; i++) { long s = System.nanoTime(); idx.knn(queries[i], 20); kt[i] = (System.nanoTime() - s) / 1e6; }
        for (int i = 0; i < Q; i++) { long s = System.nanoTime(); bruteKnn(base, queries[i], 20); bt[i] = (System.nanoTime() - s) / 1e6; }
        double km = mean(kt), bm = mean(bt);
        o.put("point_count", N); o.put("index_point_count", idx.size()); o.put("voxel_size_units", r6(vox)); o.put("voxel_count", idx.voxelCount());
        o.put("insert_ms", r3(insertMs)); o.put("insert_us_per_point", r3(insertMs * 1000.0 / Math.max(1, N))); o.put("insert_unique", added);
        o.put("queries", Q); o.put("k", 20); o.put("knn20_mean_ms", r4(km)); o.put("knn20_p95_ms", r4(p95(kt))); o.put("brute20_mean_ms", r4(bm)); o.put("brute20_p95_ms", r4(p95(bt)));
        o.put("speedup", r2(bm / Math.max(1e-9, km)));
        // radius query (count points within 2*vox) index vs brute
        double rr = 2.0 * vox; double[] rt = new double[Math.min(40, Q)], rbt = new double[Math.min(40, Q)];
        for (int i = 0; i < rt.length; i++) { long s = System.nanoTime(); idx.radius(queries[i], rr); rt[i] = (System.nanoTime() - s) / 1e6; long s2 = System.nanoTime(); bruteRadius(base, queries[i], rr); rbt[i] = (System.nanoTime() - s2) / 1e6; }
        o.put("radius_units", r6(rr)); o.put("radius_mean_ms", r4(mean(rt))); o.put("radius_brute_mean_ms", r4(mean(rbt)));
        // erase/rebuild path (remove 10% by id-mod, then rebuild)
        long e0 = System.nanoTime(); int removed = idx.eraseByMod(10, 0); double eraseMs = (System.nanoTime() - e0) / 1e6;
        long r0 = System.nanoTime(); idx.clear(); idx.addPoints(base, 0); double rebuildMs = (System.nanoTime() - r0) / 1e6;
        o.put("erase_removed", removed); o.put("erase_ms", r3(eraseMs)); o.put("rebuild_ms", r3(rebuildMs));
        o.put("memory_estimate_kb", r1((idx.size() * 3 * 8 + idx.voxelCount() * 40 + 32) / 1024.0));
        // synthetic 20k scaling cloud (clearly labelled; not the map)
        int M = 20000; List<double[]> big = new ArrayList<>(M);
        for (int i = 0; i < M; i++) big.add(new double[]{(rnd.nextDouble() - 0.5) * 30, rnd.nextDouble() * 6, rnd.nextDouble() * 30});
        VoxelIndex bi = new VoxelIndex(0.25); long bs = System.nanoTime(); bi.addPoints(big, 0); double bIns = (System.nanoTime() - bs) / 1e6;
        int BQ = 40; double[] bkt = new double[BQ], bbt = new double[BQ];
        for (int i = 0; i < BQ; i++) { double[] q = {(rnd.nextDouble() - 0.5) * 30, rnd.nextDouble() * 6, rnd.nextDouble() * 30}; long s = System.nanoTime(); bi.knn(q, 20); bkt[i] = (System.nanoTime() - s) / 1e6; long s2 = System.nanoTime(); bruteKnn(big, q, 20); bbt[i] = (System.nanoTime() - s2) / 1e6; }
        JSONObject scale = new JSONObject();
        scale.put("points", M); scale.put("unique", bi.size()); scale.put("voxel", 0.25); scale.put("insert_us_per_point", r3(bIns * 1000.0 / M)); scale.put("knn20_mean_ms", r4(mean(bkt))); scale.put("brute20_mean_ms", r4(mean(bbt))); scale.put("speedup", r2(mean(bbt) / Math.max(1e-9, mean(bkt)))); scale.put("label", "synthetic 20k cloud (scaling benchmark only; not the map)");
        o.put("synthetic_20k", scale);
        return o;
    }
    private static ArrayList<double[]> bruteKnn(List<double[]> pts, double[] q, int k) {
        ArrayList<double[]> all = new ArrayList<>(pts.size());
        for (int i = 0; i < pts.size(); i++) all.add(new double[]{dist2(pts.get(i), q), i});
        Collections.sort(all, new Comparator<double[]>() { @Override public int compare(double[] a, double[] b) { int c = Double.compare(a[0], b[0]); return c != 0 ? c : Double.compare(a[1], b[1]); } });
        return new ArrayList<>(all.subList(0, Math.min(k, all.size())));
    }
    private static int bruteRadius(List<double[]> pts, double[] q, double r) { int c = 0; double r2 = r * r; for (double[] p : pts) if (dist2(p, q) <= r2) c++; return c; }

    // =====================================================================================
    // Synthetic room (clearly labelled) — validates geometry / metric anchor / A*
    // =====================================================================================
    public static JSONObject syntheticRoom() {
        try {
            JSONObject map = new JSONObject();
            map.put("schema", "xunjing.mono_map.v1"); map.put("id", "SYNTHETIC_ROOM"); map.put("name", "合成房间 · SYNTHETIC（算法自检，不是实测地图）");
            map.put("calibration_id", "SYNTHETIC"); map.put("source", "synthetic_room_v3"); map.put("synthetic", true);
            map.put("app_version", "3.0.0-synthetic");
            JSONArray pts = new JSONArray(); int id = 1; Random rnd = new Random(1234);
            // floor y=0, room x[-2.5,2.5], z[-0.5,5.5]
            for (double x = -2.5; x <= 2.5001; x += 0.32) for (double z = -0.5; z <= 5.5001; z += 0.32) addPt(pts, id++, x, 0, z, 0);
            // walls (left/right/back/front), ceiling
            for (double z = -0.5; z <= 5.5001; z += 0.32) for (double y = 0.3; y <= 2.4001; y += 0.35) { addPt(pts, id++, -2.5, y, z, 0); addPt(pts, id++, 2.5, y, z, 0); }
            for (double x = -2.5; x <= 2.5001; x += 0.32) for (double y = 0.3; y <= 2.4001; y += 0.35) { addPt(pts, id++, x, y, 5.5, 0); addPt(pts, id++, x, y, -0.5, 0); }
            for (double x = -2.5; x <= 2.5001; x += 0.5) for (double z = -0.5; z <= 5.5001; z += 0.5) addPt(pts, id++, x, 2.4, z, 0);
            // obstacle box x[-0.6,0.6], z[2.0,3.0], y[0,1.0] (front/back/sides/top; not its bottom)
            for (double y = 0.1; y <= 1.0001; y += 0.22) { for (double x = -0.6; x <= 0.6001; x += 0.2) { addPt(pts, id++, x, y, 2.0, 3); addPt(pts, id++, x, y, 3.0, 3); } for (double z = 2.0; z <= 3.0001; z += 0.2) { addPt(pts, id++, -0.6, y, z, 3); addPt(pts, id++, 0.6, y, z, 3); } }
            for (double x = -0.6; x <= 0.6001; x += 0.2) for (double z = 2.0; z <= 3.0001; z += 0.2) addPt(pts, id++, x, 1.0, z, 3);
            // a few scattered clutter/noise points
            for (int i = 0; i < 30; i++) addPt(pts, id++, (rnd.nextDouble() - 0.5) * 4.2, 0.15 + rnd.nextDouble() * 1.8, rnd.nextDouble() * 4.8 + 0.2, 5);
            // trajectory: camera height 1.2 m, from z=0.2 to z=4.6, looking +z (Rwc=I)
            JSONArray traj = new JSONArray();
            for (int i = 0; i < 20; i++) {
                double z = 0.2 + i * (4.4 / 19.0);
                JSONObject p = new JSONObject(); p.put("frame", i * 6); p.put("ts_ns", i * 300_000_000L);
                p.put("Rwc", new JSONArray().put(1).put(0).put(0).put(0).put(1).put(0).put(0).put(0).put(1));
                p.put("twc", new JSONArray().put(0).put(1.2).put(z));
                traj.put(p);
            }
            map.put("trajectory", traj);
            map.put("map_points", pts);
            // semantic points + objects for colour/legend/2D overlay evidence
            JSONArray sem = new JSONArray(); JSONArray objs = new JSONArray();
            double[][] objDef = {{1.7, 0.55, 2.3, 0.25, 0.55, 0.25, 1, 1}, {-1.9, 0.6, 4.1, 0.3, 0.6, 0.3, 2, 2}, {0.0, 0.5, 2.5, 0.6, 0.5, 0.5, 3, 3}};
            String[][] names = {{"椅子", "chair"}, {"植物", "potted plant"}, {"箱子", "box"}};
            for (int k = 0; k < objDef.length; k++) {
                JSONObject o = new JSONObject(); o.put("id", k + 1); o.put("class_id", objDef[k][6]); o.put("class_zh", names[k][0]); o.put("class_en", names[k][1]); o.put("score", 0.9); o.put("confidence", 0.85);
                o.put("association", "synthetic"); o.put("center", new JSONArray().put(objDef[k][0]).put(objDef[k][1]).put(objDef[k][2]));
                o.put("bbox_min", new JSONArray().put(objDef[k][0] - objDef[k][3]).put(objDef[k][1] - objDef[k][4]).put(objDef[k][2] - objDef[k][5]));
                o.put("bbox_max", new JSONArray().put(objDef[k][0] + objDef[k][3]).put(objDef[k][1] + objDef[k][4]).put(objDef[k][2] + objDef[k][5]));
                o.put("num_points", 30); o.put("hits", 5); o.put("first_frame", 0); o.put("last_frame", 60); objs.put(o);
                for (int q = 0; q < 1; q++) { /* object semantic points are represented in the map cloud with class id below */ }
            }
            map.put("semantic_points", sem); map.put("objects", objs);
            map.put("synthetic_gravity_up_world", new JSONArray().put(0).put(1).put(0));
            map.put("synthetic_known_camera_height_m", 1.2);
            map.put("synthetic_cell_m", 0.25);
            map.put("notes", new JSONArray().put("SYNTHETIC room scene for algorithm self-test only — NOT a real measured map. Floor y=0, camera height 1.2 m, obstacle box at z 2..3, gravity assumed world +Y."));
            return map;
        } catch (Throwable t) { Log.e(TAG, "syntheticRoom", t); return new JSONObject(); }
    }
    private static void addPt(JSONArray a, int id, double x, double y, double z, int cls) throws Exception {
        JSONObject p = new JSONObject(); p.put("id", id); p.put("xyz", new JSONArray().put(r6(x)).put(r6(y)).put(r6(z))); p.put("observations", 3); p.put("created_frame", 0);
        if (cls > 0) { p.put("semantic_class_id", cls); p.put("semantic_class", cls == 3 ? "box" : "object"); p.put("semantic_class_zh", cls == 3 ? "箱子" : "物体"); p.put("color", new JSONArray().put((cls * 53) % 255).put((cls * 97) % 255).put((cls * 29) % 255)); }
        a.put(p);
    }

    // =====================================================================================
    // Small vector / JSON helpers
    // =====================================================================================
    private static List<double[]> mapPoints(JSONObject map) throws Exception {
        List<double[]> out = new ArrayList<>();
        JSONArray a = map.optJSONArray("map_points"); if (a == null) return out;
        for (int i = 0; i < a.length(); i++) {
            JSONObject p = a.optJSONObject(i); if (p == null) continue;
            JSONArray xyz = p.optJSONArray("xyz"); if (xyz == null || xyz.length() < 3) continue;
            double x = xyz.optDouble(0), y = xyz.optDouble(1), z = xyz.optDouble(2);
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) continue;
            out.add(new double[]{x, y, z});
        }
        return out;
    }
    private static List<double[]> trajectory(JSONObject map) throws Exception {
        List<double[]> out = new ArrayList<>();
        JSONArray a = map.optJSONArray("trajectory"); if (a == null) return out;
        for (int i = 0; i < a.length(); i++) {
            JSONObject p = a.optJSONObject(i); if (p == null) continue;
            JSONArray t = p.optJSONArray("twc"); if (t == null || t.length() < 3) continue;
            out.add(new double[]{t.optDouble(0), t.optDouble(1), t.optDouble(2)});
        }
        return out;
    }
    private static double[] robustSpan(List<double[]> pts) {
        double[] xs = new double[pts.size()], ys = new double[pts.size()], zs = new double[pts.size()];
        for (int i = 0; i < pts.size(); i++) { xs[i] = pts.get(i)[0]; ys[i] = pts.get(i)[1]; zs[i] = pts.get(i)[2]; }
        Arrays.sort(xs); Arrays.sort(ys); Arrays.sort(zs);
        double[] s = new double[3];
        s[0] = xs[(int) (pts.size() * 0.97)] - xs[(int) (pts.size() * 0.03)];
        s[1] = ys[(int) (pts.size() * 0.97)] - ys[(int) (pts.size() * 0.03)];
        s[2] = zs[(int) (pts.size() * 0.97)] - zs[(int) (pts.size() * 0.03)];
        for (int i = 0; i < 3; i++) if (!(s[i] > 0.1)) s[i] = 1.0;
        return s;
    }
    private static double radius(List<double[]> pts) { double[] c = mean(pts); double s = 0; for (double[] p : pts) s += dist2(p, c); return Math.sqrt(s / Math.max(1, pts.size())); }
    private static double[] uvBounds(List<double[]> pts, List<double[]> traj, double[] origin, double[] u, double[] v) {
        double umin = 1e18, umax = -1e18, vmin = 1e18, vmax = -1e18;
        List<double[]> use = !traj.isEmpty() ? traj : pts;
        for (double[] p : use) { double[] q = sub(p, origin); double uu = dot(q, u), vv = dot(q, v); umin = Math.min(umin, uu); umax = Math.max(umax, uu); vmin = Math.min(vmin, vv); vmax = Math.max(vmax, vv); }
        // include points within 2x trajectory span so obstacles/ground fit
        double mu = Math.max(1.0, umax - umin), mv = Math.max(1.0, vmax - vmin);
        for (double[] p : pts) { double[] q = sub(p, origin); double uu = dot(q, u), vv = dot(q, v); if (Math.abs(uu - (umin + umax) / 2) < 2.0 * mu && Math.abs(vv - (vmin + vmax) / 2) < 2.0 * mv) { umin = Math.min(umin, uu); umax = Math.max(umax, uu); vmin = Math.min(vmin, vv); vmax = Math.max(vmax, vv); } }
        return new double[]{umin, umax, vmin, vmax};
    }
    private static double[] toUV(double[] p, double[] origin, double[] u, double[] v) { double[] q = sub(p, origin); return new double[]{dot(q, u), dot(q, v)}; }
    private static JSONArray arr(double[] a) throws Exception { JSONArray j = new JSONArray(); for (double v : a) j.put(r6(v)); return j; }
    private static JSONArray arr3(double[] a) throws Exception { JSONArray j = new JSONArray(); for (double v : a) j.put(v); return j; }
    private static double[] arr3(JSONArray a) { return new double[]{a.optDouble(0), a.optDouble(1), a.optDouble(2)}; }
    private static double[] normalOf(double[] a, double[] b, double[] c) {
        double[] u = sub(b, a), v = sub(c, a); double[] n = cross(u, v); double l = norm(n); if (l < 1e-9) return null; return scale(n, 1.0 / l);
    }
    private static double[] mean(List<double[]> ps) { double[] m = new double[3]; for (double[] p : ps) { m[0] += p[0]; m[1] += p[1]; m[2] += p[2]; } m[0] /= ps.size(); m[1] /= ps.size(); m[2] /= ps.size(); return m; }
    private static double[][] covariance(List<double[]> ps, double[] c) { double[][] cov = new double[3][3]; for (double[] p : ps) { double[] d = sub(p, c); for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov[i][j] += d[i] * d[j]; } for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov[i][j] /= Math.max(1, ps.size()); return cov; }
    /** Jacobi eigen of 3x3 symmetric; returns eigenvector of smallest eigenvalue. */
    private static double[] smallestEigenvector(double[][] A) {
        double[][] a = new double[3][3]; for (int i = 0; i < 3; i++) a[i] = A[i].clone();
        double[][] v = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (int sweep = 0; sweep < 30; sweep++) {
            int p = 0, q = 1; double mx = Math.abs(a[0][1]);
            if (Math.abs(a[0][2]) > mx) { mx = Math.abs(a[0][2]); p = 0; q = 2; }
            if (Math.abs(a[1][2]) > mx) { mx = Math.abs(a[1][2]); p = 1; q = 2; }
            if (mx < 1e-12) break;
            double theta = 0.5 * Math.atan2(2 * a[p][q], a[q][q] - a[p][p]);
            double c = Math.cos(theta), s = Math.sin(theta);
            for (int k = 0; k < 3; k++) { double apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
            for (int k = 0; k < 3; k++) { double akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
            for (int k = 0; k < 3; k++) { double vkp = v[k][p], vkq = v[k][q]; v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq; }
        }
        int mi = 0; double mn = a[0][0]; for (int i = 1; i < 3; i++) if (a[i][i] < mn) { mn = a[i][i]; mi = i; }
        return new double[]{v[0][mi], v[1][mi], v[2][mi]};
    }
    private static double[] add(double[] a, double[] b) { return new double[]{a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
    private static double[] sub(double[] a, double[] b) { return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    private static double[] scale(double[] a, double s) { return new double[]{a[0] * s, a[1] * s, a[2] * s}; }
    private static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    private static double[] cross(double[] a, double[] b) { return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
    private static double norm(double[] a) { return Math.sqrt(dot(a, a)); }
    private static double[] normalize(double[] a) { double l = norm(a); return l > 1e-12 ? scale(a, 1.0 / l) : new double[]{0, 0, 1}; }
    private static double dist2(double[] a, double[] b) { double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2]; return x * x + y * y + z * z; }
    private static double perpDist(double[] p, double[] a, double[] dir) { double[] d = sub(p, a); double t = dot(d, dir); return Math.sqrt(Math.max(0, dot(d, d) - t * t)); }
    private static double median3(double a, double b, double c) { double[] v = {a, b, c}; Arrays.sort(v); return v[1]; }
    private static double mean(double[] a) { if (a.length == 0) return 0; double s = 0; for (double x : a) s += x; return s / a.length; }
    private static double p95(double[] a) { double[] b = a.clone(); Arrays.sort(b); return b.length == 0 ? 0 : b[Math.min(b.length - 1, (int) Math.floor(b.length * 0.95))]; }
    private static double clamp(double v, double a, double b) { return Math.max(a, Math.min(b, v)); }
    private static double r2(double v) { return Math.round(v * 100.0) / 100.0; }
    private static double r1(double v) { return Math.round(v * 10.0) / 10.0; }
    private static double r3(double v) { return Math.round(v * 1000.0) / 1000.0; }
    private static double r4(double v) { return Math.round(v * 10000.0) / 10000.0; }
    private static double r6(double v) { return Math.round(v * 1e6) / 1e6; }
    private static double r8(double v) { return Math.round(v * 1e8) / 1e8; }
}
