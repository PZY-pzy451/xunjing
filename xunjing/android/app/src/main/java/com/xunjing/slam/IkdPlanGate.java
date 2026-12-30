package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;

/**
 * v25.0 ikd-Tree goal-gap gate (decision input to "set goal"; NOT path planning / A-star / ESDF / safe nav).
 *
 * <p>Before a goal annotation is saved, WorldDetail asks this helper to build a fresh
 * {@link MonoVoIkdIndex} (via {@link IkdQueryNative}) from the current world's sparse
 * {@code map_points} and query the goal position. If the nearest map point is closer than
 * the gate radius the goal is rejected with {@code reason=goal_too_close_to_ikd_obstacle};
 * otherwise the goal is saved and its annotation carries
 * {@code plan_gate{ok,pass,nearest_dist,radius,n_points,inside_count,query_ms,unit:"relative_unit"}}.
 *
 * <p><b>Honest scope:</b> sparse map points are geometry anchors, not a certified obstacle
 * map; the radius is a relative fraction (default 2%) of the sparse-map 3D extent, NOT metres.
 * A pass means only "the goal is not within the ikd gap radius of a sparse map point" — it
 * is not a collision-free or navigation-safe check. No path planning / A-star / ESDF is performed.
 */
public final class IkdPlanGate {
    private static final String TAG = "IkdPlanGate";
    public static final String SCHEMA = "xunjing.ikd_plan_gate.v1";
    public static final float DEFAULT_RADIUS_FRACTION = 0.02f; // 2% of sparse map 3D extent (relative units)
    public static final int MAX_POINTS = 12000;
    public static final String REASON_NEAR = "goal_too_close_to_ikd_obstacle";

    private IkdPlanGate() {}

    private static JSONObject skipped(String reason, double radius, int nPoints) {
        JSONObject g = new JSONObject();
        try {
            g.put("ok", false); g.put("evaluated", false); g.put("skipped", true); g.put("pass", true);
            g.put("reason", reason == null ? "skipped" : reason);
            g.put("nearest_dist", -1.0); g.put("radius", radius); g.put("inside_count", 0);
            g.put("n_points", nPoints); g.put("query_ms", 0.0); g.put("unit", "relative_unit");
            g.put("scheme", SCHEMA);
        } catch (Throwable ignored) {}
        return g;
    }

    /** Flatten map_points entries ({@code xyz:[x,y,z]} or x/y/z fields) into a finite float[]. */
    public static float[] flattenMapPoints(JSONArray pts) {
        if (pts == null) return new float[0];
        final int cap = Math.min(pts.length(), MAX_POINTS);
        float[] tmp = new float[cap * 3];
        int n = 0;
        for (int i = 0; i < cap; i++) {
            JSONObject o = pts.optJSONObject(i);
            if (o == null) continue;
            double x = Double.NaN, y = Double.NaN, z = Double.NaN;
            JSONArray a = o.optJSONArray("xyz");
            if (a == null) a = o.optJSONArray("position");
            if (a != null && a.length() >= 3) {
                x = a.optDouble(0, Double.NaN); y = a.optDouble(1, Double.NaN); z = a.optDouble(2, Double.NaN);
            } else {
                x = o.optDouble("x", Double.NaN); y = o.optDouble("y", Double.NaN); z = o.optDouble("z", Double.NaN);
            }
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) continue;
            tmp[n * 3] = (float) x; tmp[n * 3 + 1] = (float) y; tmp[n * 3 + 2] = (float) z;
            n++;
        }
        float[] out = new float[n * 3];
        System.arraycopy(tmp, 0, out, 0, out.length);
        return out;
    }

    /** 3D bounding-box diagonal of the sparse map points (relative units; 0 when fewer than 2 points). */
    public static float extentDiagonal(float[] xyz) {
        if (xyz == null || xyz.length < 6) return 0f;
        float minx = Float.MAX_VALUE, miny = Float.MAX_VALUE, minz = Float.MAX_VALUE;
        float maxx = -Float.MAX_VALUE, maxy = -Float.MAX_VALUE, maxz = -Float.MAX_VALUE;
        for (int i = 0; i + 2 < xyz.length; i += 3) {
            if (!Float.isFinite(xyz[i]) || !Float.isFinite(xyz[i + 1]) || !Float.isFinite(xyz[i + 2])) continue;
            minx = Math.min(minx, xyz[i]); maxx = Math.max(maxx, xyz[i]);
            miny = Math.min(miny, xyz[i + 1]); maxy = Math.max(maxy, xyz[i + 1]);
            minz = Math.min(minz, xyz[i + 2]); maxz = Math.max(maxz, xyz[i + 2]);
        }
        if (!(maxx >= minx)) return 0f;
        double dx = maxx - minx, dy = maxy - miny, dz = maxz - minz;
        return (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    /** Gate radius = fraction * 3D extent diagonal (relative units; 2% default). */
    public static float radiusFor(float[] xyz, float fraction) {
        if (!(fraction > 0f)) return 0f;
        return extentDiagonal(xyz) * fraction;
    }

    /**
     * Evaluate the ikd goal-gap gate for a point in a World.  Runs synchronously (call on a
     * background thread); loads the current world's sparse map.json + map_points.
     * Never throws; on any missing data/JNI error returns a skipped gate (pass=true, ok=false)
     * so that a goal can still be saved and the absence of gate evidence is explicit.
     */
    public static JSONObject evaluateForWorld(Context ctx, String worldId, float gx, float gy, float gz) {
        try {
            JSONObject world = WorldStore.loadWorld(ctx, worldId);
            if (world == null) return skipped("world_missing", 0, 0);
            JSONObject layers = world.optJSONObject("layers");
            JSONObject sp = layers == null ? null : layers.optJSONObject("sparse");
            String mid = sp == null ? "" : sp.optString("mapid", "");
            if (mid.isEmpty()) return skipped("no_sparse_map", 0, 0);
            JSONObject map = MonoMapStore.loadMap(ctx, mid);
            if (map == null) return skipped("no_sparse_map", 0, 0);
            float[] xyz = flattenMapPoints(map.optJSONArray("map_points"));
            if (xyz.length < 9) return skipped("no_sparse_map_points", 0, xyz.length / 3);
            float diag = extentDiagonal(xyz);
            float radius = radiusFor(xyz, DEFAULT_RADIUS_FRACTION);
            JSONObject g;
            try {
                g = new JSONObject(IkdQueryNative.nativeGoalGate(xyz, gx, gy, gz, radius));
            } catch (Throwable t) {
                Log.w(TAG, "nativeGoalGate failed: " + t);
                g = skipped("ikd_gate_exception", radius, xyz.length / 3);
            }
            boolean ok = g.optBoolean("ok", false);
            boolean nSkipped = g.optBoolean("skipped", false);
            boolean ev = g.optBoolean("evaluated", ok);
            g.put("scheme", SCHEMA);
            g.put("evaluated", ev);
            g.put("skipped", nSkipped || !ok);
            g.put("pass", g.optBoolean("pass", true));
            g.put("radius_fraction", DEFAULT_RADIUS_FRACTION);
            g.put("extent_diag", diag);
            g.put("unit", "relative_unit");
            if (!ok) {
                g.put("pass", true);
                if (g.optString("reason", "").isEmpty()) g.put("reason", "ikd_gate_unavailable");
            } else if (!nSkipped && !g.optBoolean("pass", true)) {
                g.put("reason", REASON_NEAR);
            }
            // v25.1: route-corridor decision (still ikd-based, still NOT A*/ESDF/safe nav):
            // sample a straight 3D line from the latest saved trajectory pose to the goal and
            // query the same ikd index at each sample. Goal may pass while the straight corridor
            // is blocked -> recorded as route.blocked=true (suggest detour), not silently hidden.
            if (ok && !nSkipped) {
                try {
                    JSONObject route = evaluateRouteCorridor(ctx, map, xyz, radius, gx, gy, gz);
                    if (route != null) g.put("route", route);
                } catch (Throwable t) { Log.w(TAG, "route gate: " + t); }
            }
            return g;
        } catch (Throwable t) {
            Log.w(TAG, "evaluateForWorld: " + t);
            return skipped("ikd_gate_exception", 0, 0);
        }
    }

    /** True only when the native ikd gate actually ran and found the nearest point inside radius. */
    public static boolean isBlocked(JSONObject gate) {
        return gate != null && gate.optBoolean("ok", false) && gate.optBoolean("evaluated", false)
                && !gate.optBoolean("skipped", false) && !gate.optBoolean("pass", true);
    }

    /** v25.1: true when the straight start->goal corridor (ikd-sampled) has at least one blocked sample. */
    public static boolean isRouteBlocked(JSONObject gate) {
        if (gate == null) return false;
        JSONObject r = gate.optJSONObject("route");
        return r != null && r.optBoolean("checked", false) && !r.optBoolean("pass", true);
    }

    /**
     * Straight-line route corridor sampled with the ikd index from the latest saved camera pose to
     * the goal. Honest scope: 16 samples / 3D straight line / same gap radius; NOT A*, ESDF, or a
     * collision-free path. A blocked result means "straight corridor crosses an ikd gap zone".
     */
    private static JSONObject evaluateRouteCorridor(Context ctx, JSONObject map, float[] xyz,
                                                    float radius, float gx, float gy, float gz) throws Exception {
        JSONObject r = new JSONObject();
        r.put("checked", false); r.put("pass", true); r.put("samples", 0); r.put("blocked", 0);
        JSONArray tr = map.optJSONArray("trajectory");
        if (tr == null || tr.length() == 0) { r.put("reason", "no_trajectory"); return r; }
        double sx = Double.NaN, sy = Double.NaN, sz = Double.NaN;
        for (int i = tr.length() - 1; i >= 0; i--) {
            JSONObject row = tr.optJSONObject(i);
            if (row == null) continue;
            JSONArray tw = row.optJSONArray("twc");
            if (tw == null) tw = row.optJSONArray("t");
            if (tw != null && tw.length() >= 3) {
                sx = tw.optDouble(0, Double.NaN); sy = tw.optDouble(1, Double.NaN); sz = tw.optDouble(2, Double.NaN);
                if (Double.isFinite(sx) && Double.isFinite(sy) && Double.isFinite(sz)) break;
            }
        }
        if (!Double.isFinite(sx)) { r.put("reason", "no_last_pose"); return r; }
        double dx = gx - sx, dy = gy - sy, dz = gz - sz;
        double dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
        r.put("start", new JSONArray().put(sx).put(sy).put(sz));
        r.put("goal", new JSONArray().put(gx).put(gy).put(gz));
        r.put("start_goal_dist", dist);
        if (!(dist > 1e-6) || !(radius > 0f)) { r.put("reason", "degenerate"); return r; }
        final int N = 16;
        int blocked = 0; double minNearest = Double.POSITIVE_INFINITY;
        // exclude the first 15% (near start, which is intentionally near the camera's own map points)
        for (int i = 3; i <= N; i++) {
            double t = i / (double) N;
            float qx = (float) (sx + dx * t), qy = (float) (sy + dy * t), qz = (float) (sz + dz * t);
            JSONObject qg = new JSONObject(IkdQueryNative.nativeGoalGate(xyz, qx, qy, qz, radius));
            if (!qg.optBoolean("ok", false) || qg.optBoolean("skipped", false)) continue;
            r.put("samples", r.optInt("samples", 0) + 1);
            double nn = qg.optDouble("nearest_dist", -1);
            if (nn >= 0 && nn < minNearest) minNearest = nn;
            if (!qg.optBoolean("pass", true) || qg.optInt("inside_count", 0) > 0) blocked++;
        }
        r.put("checked", r.optInt("samples", 0) > 0);
        r.put("blocked", blocked);
        r.put("pass", blocked == 0);
        if (minNearest < Double.POSITIVE_INFINITY) r.put("min_nearest_dist", minNearest);
        r.put("method", "ikd_straight_line_corridor_gate_v25_1");
        r.put("note", "16-point straight 3D corridor, same gap radius; NOT A*/ESDF/path planning/safe navigation");
        if (blocked > 0) r.put("reason", "straight_corridor_blocked_by_ikd_obstacles");
        return r;
    }

    /**
     * v26: short human-readable summary (1-2 lines) for the info card / toast / dialog:
     * "目标间隙 ✓ nearest 51.32 / r 4.85 · inside 0" + optional "直线通道 ✓ 未见阻挡 · min 6.68".
     * Gate logic/fields are untouched; use {@link #describeDetail(JSONObject)} for the long
     * technical + boundary text shown in the collapsed "详情与边界" card.
     */
    public static String describe(JSONObject gate) {
        if (gate == null) return "ikd 门控无结果（未执行）";
        if (gate.optBoolean("skipped", false)) {
            return "ikd 间隙门控未执行：" + gate.optString("reason", "skipped") + "（仍保存目标；无门控证据）";
        }
        boolean pass = gate.optBoolean("pass", true);
        String s = String.format(java.util.Locale.US, "目标间隙 %s nearest %.2f / r %.2f · inside %d%s",
                pass ? "✓" : "✗", gate.optDouble("nearest_dist", -1), gate.optDouble("radius", 0),
                gate.optInt("inside_count", 0), pass ? "" : " · 未通过（太近稀疏点）");
        JSONObject r = gate.optJSONObject("route");
        if (r != null && r.optBoolean("checked", false)) {
            boolean rp = r.optBoolean("pass", true);
            s += String.format(java.util.Locale.US, "\n直线通道 %s %s", rp ? "✓" : "✗",
                    rp ? "未见阻挡" : ("阻挡 " + r.optInt("blocked", 0) + "/" + r.optInt("samples", 0) + " 点，需绕行"));
            if (r.has("min_nearest_dist")) s += String.format(java.util.Locale.US, " · min %.2f", r.optDouble("min_nearest_dist", -1));
        }
        return s;
    }

    /** v26: long technical/boundary explanation for the collapsed "详情与边界" section (and logs). */
    public static String describeDetail(JSONObject gate) {
        if (gate == null) return "ikd 门控无结果（未执行）；无门控证据。";
        StringBuilder sb = new StringBuilder();
        if (gate.optBoolean("skipped", false)) {
            sb.append("ikd 目标间隙门控未执行：").append(gate.optString("reason", "skipped")).append("（仍保存目标；无门控证据，不等于通过）。");
            sb.append("\n边界：未执行门控时不能把该目标当作已验证；不是路径规划、A*/ESDF 或安全导航。");
            return sb.toString();
        }
        boolean pass = gate.optBoolean("pass", true);
        sb.append(String.format(java.util.Locale.US,
                "ikd 目标间隙门控（%s）：nearest=%.4f / radius=%.4f（相对单位，非米制）· inside=%d · points=%d · query=%.2fms",
                gate.optString("method", "ikd_knn_goal_gap_gate"), gate.optDouble("nearest_dist", -1), gate.optDouble("radius", 0),
                gate.optInt("inside_count", 0), gate.optInt("n_points", 0), gate.optDouble("query_ms", 0)));
        if (!pass) sb.append("\n判定：nearest < radius → 目标过近，不保存目标。");
        sb.append(String.format(java.util.Locale.US, "\n半径规则：稀疏 map_points 3D 包围盒对角线的 %.1f%%（相对单位，非米制）。",
                gate.optDouble("radius_fraction", DEFAULT_RADIUS_FRACTION) * 100.0));
        JSONObject r = gate.optJSONObject("route");
        if (r != null) {
            if (r.optBoolean("checked", false)) {
                sb.append(String.format(java.util.Locale.US,
                        "\n直线通道（ikd %d 点采样，非A*）：blocked=%d/%d · minNearest=%.4f · 起点→目标 %.2f（相对单位）",
                        r.optInt("samples", 0), r.optInt("blocked", 0), r.optInt("samples", 0),
                        r.optDouble("min_nearest_dist", -1), r.optDouble("start_goal_dist", -1)));
                if (!r.optBoolean("pass", true)) sb.append("；直线通道被阻挡仅提示需绕行（不重规划、不自动拒绝已通过的目标间隙）");
            } else {
                sb.append("\n直线通道：未检查（").append(r.optString("reason", "no_samples")).append("）");
            }
        } else {
            sb.append("\n直线通道：未记录（旧数据/未检查）");
        }
        sb.append("\n边界：稀疏点不是认证障碍物；pass 不代表可通行/安全；这是目标间隙 + 直线通道门控，不是路径规划、A*/ESDF 或安全导航。");
        return sb.toString();
    }

    /**
     * Attach the gate evidence to an existing goal annotation WITHOUT modifying WorldStore:
     * reads worlds/&lt;id&gt;/annotations.json, sets plan_gate on the matching item and writes
     * the sidecar atomically. Call only after WorldStore.addGoal succeeded.
     */
    public static boolean attachPlanGate(Context ctx, String worldId, String annotationId, JSONObject gate) {
        if (ctx == null || worldId == null || annotationId == null || gate == null) return false;
        try {
            File dir = WorldStore.worldDir(ctx, worldId);
            if (dir == null) return false;
            File f = new File(dir, WorldStore.ANNOTATIONS_JSON);
            if (!f.isFile()) return false;
            JSONObject root = new JSONObject(MonoMapStore.readText(f));
            JSONArray items = root.optJSONArray("items");
            if (items == null) return false;
            for (int i = 0; i < items.length(); i++) {
                JSONObject a = items.optJSONObject(i);
                if (a == null || !annotationId.equals(a.optString("id", ""))) continue;
                a.put("plan_gate", new JSONObject(gate.toString()));
                MonoMapStore.writeJsonAtomic(f, root);
                return true;
            }
        } catch (Throwable t) {
            Log.w(TAG, "attachPlanGate: " + t);
        }
        return false;
    }
}
