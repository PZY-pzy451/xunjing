package com.xunjing.slam;

import android.content.Context;
import android.content.SharedPreferences;
import android.util.Log;

import org.json.JSONObject;

import java.io.File;

/**
 * v25-B Android facade for <b>save-time automatic loop closure + apply</b>.
 *
 * <p>Called from StreamActivity.saveDense() on its background IO executor AFTER the map is
 * saved and keyframes finalized, BEFORE the on-device dense job starts (if dense is enabled).
 * It runs the existing saved-map post-processor (MapLoopPost / mono_vo_map_loop), and if
 * accepted_loops&gt;0 &amp;&amp; optimized applies the corrected poses back to map.json and
 * dense_keyframes.json via AutoLoopCore (backup + rollback + world loop.json).</p>
 *
 * <p><b>Naming / honesty:</b> this is “保存时自动回环应用” — a save-time automatic loop pass.
 * It is NOT an in-engine real-time loop closure, never feeds poses into live tracking, and
 * does not run inside MonoVoEngine::process(). Monocular relative scale; no GT; no metric
 * claim. The manual WorldDetail “回环后处理” button remains post-hoc and unchanged.</p>
 */
public final class AutoLoop {
    private static final String TAG = "AutoLoop";
    public static final String PREF_NAME = "xunjing_v25";
    public static final String PREF_KEY = "auto_loop_v25";
    public static final int DEFAULT_MIN_FRAME_GAP = MapLoopPost.DEFAULT_MIN_FRAME_GAP;

    private AutoLoop() {}

    private static SharedPreferences prefs(Context c) {
        return c.getApplicationContext().getSharedPreferences(PREF_NAME, Context.MODE_PRIVATE);
    }

    /** Default ON. Can be turned off from the Stream page toggle (or prefs). */
    public static boolean isEnabled(Context c) {
        try { return prefs(c).getBoolean(PREF_KEY, true); } catch (Throwable t) { return true; }
    }

    public static void setEnabled(Context c, boolean on) {
        try { prefs(c).edit().putBoolean(PREF_KEY, on).apply(); } catch (Throwable ignored) {}
        try { AppLog.event("AUTOLOOP", "pref auto_loop_v25=" + (on ? "on" : "off")); } catch (Throwable ignored) {}
    }

    public static File loopOutDir(Context c, String mapId) {
        File base = c.getExternalFilesDir(null);
        if (base == null) base = c.getFilesDir();
        return new File(new File(base, "loop_out"), mapId);
    }

    public static File worldLoopFile(Context c, String mapId) {
        // Do not modify WorldStore; write the same sidecar WorldStore reads: worlds/<mapid>/loop.json
        return new File(new File(WorldStore.worldsRoot(c), mapId), "loop.json");
    }

    static boolean validMapId(String id) {
        return id != null && !id.trim().isEmpty() && !id.contains("/") && !id.contains("\\") && !id.equals(".") && !id.equals("..");
    }

    static boolean hasKeyframes(File mapDir) {
        File kfs = new File(mapDir, "keyframes");
        File[] fs = kfs.listFiles();
        return kfs.isDirectory() && fs != null && fs.length > 0;
    }

    /**
     * Synchronous (call on a background thread): run MapLoopPost on a just-saved map, then
     * apply corrected poses if loops were accepted+optimized. Never throws; returns Outcome.
     */
    public static AutoLoopCore.Outcome runForSavedMap(Context ctx, String mapId) {
        AutoLoopCore.Outcome o = new AutoLoopCore.Outcome();
        o.mapId = mapId == null ? "" : mapId;
        long t0 = android.os.SystemClock.elapsedRealtime();
        File outDir = null;
        File worldLoop = null;
        try {
            if (ctx == null || !validMapId(mapId)) {
                o.ok = false; o.reason = "invalid_map_id";
                return o;
            }
            if (!isEnabled(ctx)) {
                o.ok = true; o.skipped = true; o.unchanged = true; o.reason = "pref_disabled";
                Log.i(TAG, "AUTOLOOP skipped map=" + mapId + " reason=pref_disabled");
                try { AppLog.event("AUTOLOOP", "skip map=" + mapId + " reason=pref_disabled"); } catch (Throwable ignored) {}
                return o;
            }
            File mapDir = new File(MonoMapStore.mapsDir(ctx), mapId);
            outDir = loopOutDir(ctx, mapId);
            worldLoop = worldLoopFile(ctx, mapId);
            if (!new File(mapDir, "map.json").isFile() || !new File(mapDir, "dense_keyframes.json").isFile()) {
                o = AutoLoopCore.fail(o, mapDir, outDir, worldLoop, "map_or_dense_keyframes_missing", "");
                logDone("map=" + mapId, o, t0); return o;
            }
            if (!hasKeyframes(mapDir)) {
                o = AutoLoopCore.fail(o, mapDir, outDir, worldLoop, "no_keyframes_images", "");
                logDone("map=" + mapId, o, t0); return o;
            }
            if (outDir.exists()) {
                // remove stale corrected files from a previous run so an error can never read old outputs
                for (String f : new String[]{"maploop_result.json", "corrected_keyframes.json", "corrected_trajectory_tum.txt", "applied_map.json"}) {
                    try { new File(outDir, f).delete(); } catch (Throwable ignored) {}
                }
            }
            if (!outDir.exists()) outDir.mkdirs();
            Log.i(TAG, "AUTOLOOP start map=" + mapId + " mode=save_time_auto run=MapLoopPost then AutoLoopCore.apply; source=" + AutoLoopCore.SOURCE);
            try { AppLog.event("AUTOLOOP", "start map=" + mapId + " mode=save_time_auto source=" + AutoLoopCore.SOURCE); } catch (Throwable ignored) {}
            String raw = null;
            try {
                raw = MapLoopPost.runOnSavedMap(mapDir.getAbsolutePath(), outDir.getAbsolutePath(), DEFAULT_MIN_FRAME_GAP);
            } catch (Throwable t) {
                Log.e(TAG, "AUTOLOOP native exception map=" + mapId, t);
                o = AutoLoopCore.fail(o, mapDir, outDir, worldLoop, "native_exception", String.valueOf(t));
                logDone("map=" + mapId, o, t0); return o;
            }
            // If native returned ok=false and did not write a result file, preserve its error text.
            String rawError = "";
            try {
                if (raw != null && raw.trim().startsWith("{")) {
                    JSONObject rj = new JSONObject(raw);
                    if (!rj.optBoolean("ok", true)) rawError = rj.optString("error", "");
                }
            } catch (Throwable ignored) {}
            if (!new File(outDir, "maploop_result.json").isFile() && rawError != null && !rawError.isEmpty()) {
                o = AutoLoopCore.fail(o, mapDir, outDir, worldLoop, "native_failed", rawError);
                logDone("map=" + mapId, o, t0); return o;
            }
            AutoLoopCore.Outcome res = AutoLoopCore.applyResult(mapDir, outDir, worldLoop, false);
            if (res.mapId == null || res.mapId.isEmpty()) res.mapId = mapId;
            // refresh World layers (loop layer from loop.json; dense stale when sparse changed) — WorldStore itself untouched
            if (res.applied || res.unchanged || res.skipped) {
                try { WorldStore.sync(ctx); } catch (Throwable t) { Log.w(TAG, "WorldStore.sync after autoloop: " + t); }
            }
            logDone("map=" + mapId, res, t0);
            return res;
        } catch (Throwable t) {
            Log.e(TAG, "AUTOLOOP fatal map=" + mapId, t);
            try { o.ok = false; o.applied = false; o.reason = "autoloop_exception"; o.error = String.valueOf(t); } catch (Throwable ignored) {}
            try { if (outDir != null && worldLoop != null) AutoLoopCore.fail(o, new File(MonoMapStore.mapsDir(ctx), mapId), outDir, worldLoop, "autoloop_exception", String.valueOf(t)); } catch (Throwable ignored) {}
            return o;
        }
    }

    /** Stream save path calls this; logs are the single source for AVD grep. */
    static void logDone(String label, AutoLoopCore.Outcome o, long t0) {
        long totalMs = android.os.SystemClock.elapsedRealtime() - t0;
        String msg = "AUTOLOOP done " + label + " applied=" + o.applied + " loops=" + o.loops + " optimized=" + o.optimized
                + " cost=" + String.format(java.util.Locale.US, "%.6f->%.6f", o.costBefore, o.costAfter)
                + " runtime_ms=" + String.format(java.util.Locale.US, "%.1f", o.runtimeMs)
                + " total_ms=" + totalMs + " corrected_rows=" + o.correctedRows
                + " trajectory_updated=" + o.trajectoryUpdated + " map_kf_updated=" + o.mapKeyframesUpdated + " dense_kf_updated=" + o.denseKeyframesUpdated
                + " skipped=" + o.skipped + " unchanged=" + o.unchanged + " rollback=" + o.rollback
                + " reason=" + o.reason + (o.error.isEmpty() ? "" : " error=" + o.error);
        Log.i(TAG, msg);
        try { AppLog.event("AUTOLOOP", msg); } catch (Throwable ignored) {}
        try {
            if (o.applied) AppLog.event("STREAM", "autoloop applied map=" + o.mapId + " loops=" + o.loops + " cost=" + o.costBefore + "->" + o.costAfter + " corrected_rows=" + o.correctedRows);
            else if (o.rollback) AppLog.event("STREAM", "autoloop rollback map=" + o.mapId + " reason=" + o.reason);
        } catch (Throwable ignored) {}
    }
}
