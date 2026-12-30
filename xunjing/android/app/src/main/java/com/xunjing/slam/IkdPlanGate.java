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

    /** Human-readable one/two line summary for dialog/toast/log. */
    public static String describe(JSONObject gate) {
        if (gate == null) return "ikd门控无结果（未执行）";
        if (gate.optBoolean("skipped", false)) {
            return "ikd间隙门控未执行：" + gate.optString("reason", "skipped") + "（仍保存目标；无门控证据）";
        }
        String s = String.format(java.util.Locale.US, "nearest=%.4f / radius=%.4f（相对单位，非米制）· inside=%d · points=%d · %.2fms",
                gate.optDouble("nearest_dist", -1), gate.optDouble("radius", 0),
                gate.optInt("inside_count", 0), gate.optInt("n_points", 0), gate.optDouble("query_ms", 0));
        return s + (gate.optBoolean("pass", true) ? " → 通过" : " → 未通过（太近 ikd 地图点）");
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
