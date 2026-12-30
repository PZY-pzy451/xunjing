package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;

/**
 * v25.1 — in-capture (replay-end) online loop pass.
 *
 * <p><b>What this is:</b> when the Stream replay finishes (after the last tracked frame, BEFORE the
 * user presses save), we take a read-only snapshot of the current VO trajectory + staged keyframe
 * records/images, run the existing offline map-loop optimizer on that snapshot, and if it accepts
 * loops we write the corrected poses back into the live session's in-memory trajectory
 * (Run.traj) and staged keyframe records (DenseKeyframeCapture). The later save+dense therefore
 * uses loop-corrected poses without waiting for the save-time AutoLoop pass; World loop.json is
 * published with source=maplocal_online_v25_1 and the save-time AutoLoop is skipped.
 *
 * <p><b>What this is NOT:</b> not real-time / engine-internal loop closure. The VIO engine is not
 * modified during tracking, the live pose display / BA / sparse map_points are not re-optimized,
 * and no feedback is sent back into MonoVoEngine. It is an "end-of-capture-session, before save"
 * automatic loop apply for the recorded map + dense keyframes. Save-time AutoLoop remains the
 * fallback when no loop is found here (or for live-camera sessions).
 */
public final class LoopOnline {
    private static final String TAG = "LoopOnline";
    public static final String SOURCE = "maplocal_online_v25_1";
    public static final String SCHEMA = "xunjing.online_loop.v25_1";

    public static final class Result {
        public boolean attempted = false;
        public boolean applied = false;
        public String reason = "";
        public AutoLoopCore.Outcome outcome;
        public JSONObject correctedMap;
        public JSONObject correctedDense;
        public JSONObject worldLoop;
        public String snapshotDir = "";
    }

    private LoopOnline() {}

    private static boolean writeText(File f, String s) {
        try {
            File p = f.getParentFile();
            if (p != null) p.mkdirs();
            try (FileOutputStream o = new FileOutputStream(f)) { o.write(s.getBytes("UTF-8")); }
            return true;
        } catch (Throwable t) { Log.w(TAG, "writeText " + f + ": " + t); return false; }
    }

    private static void copyFile(File a, File b) throws IOException {
        File p = b.getParentFile(); if (p != null) p.mkdirs();
        try (FileInputStream in = new FileInputStream(a); FileOutputStream out = new FileOutputStream(b)) {
            byte[] buf = new byte[65536]; int n;
            while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
        }
    }

    /**
     * Run a loop pass on a snapshot of the current capture. Blocking; call from the capture worker
     * (never the UI thread). Returns a Result; on any failure {@code applied=false} and the live
     * trajectory/records are untouched by this class.
     */
    public static Result runSnapshot(Context ctx, JSONObject map, JSONArray frames, String tag) {
        Result r = new Result();
        r.attempted = true;
        final long t0 = System.currentTimeMillis();
        try {
            if (ctx == null || map == null || frames == null || frames.length() < 4) {
                r.reason = "not_enough_keyframes"; return r;
            }
            File root = new File(ctx.getCacheDir(), "online_loop");
            File snap = new File(root, "snap_" + tag);
            File out = new File(root, "out_" + tag);
            File world = new File(root, "world_" + tag);
            deleteTree(snap); deleteTree(out); deleteTree(world);
            out.mkdirs(); world.mkdirs();
            File kfDst = new File(snap, "keyframes"); kfDst.mkdirs();

            // copy staged keyframe images (staging dir is not modified)
            File sd = DenseKeyframeCapture.stagingDirForLoop();
            int copied = 0;
            if (sd != null) {
                File srcKf = new File(sd, "keyframes");
                File[] fs = srcKf.listFiles();
                if (fs != null) for (File f : fs) {
                    if (f.isFile() && f.getName().endsWith(".jpg")) {
                        try { copyFile(f, new File(kfDst, f.getName())); copied++; } catch (Throwable ignored) {}
                    }
                }
            }
            if (copied < 2) { r.reason = "snapshot_images_missing"; return r; }

            JSONObject smap = new JSONObject(map.toString());
            smap.put("map_id", "online_snapshot_" + tag);
            smap.put("name", "在线回环快照（回放结束）");
            if (!writeText(new File(snap, "map.json"), smap.toString())) { r.reason = "snapshot_map_write_failed"; return r; }
            JSONObject dense = new JSONObject();
            dense.put("schema", "xunjing.dense_keyframes.v1");
            dense.put("map_id", "online_snapshot_" + tag);
            dense.put("source", "replay_online_snapshot");
            dense.put("frames", frames);
            dense.put("keyframe_count", frames.length());
            dense.put("images_written", copied);
            dense.put("note", "v25.1 in-capture replay-end snapshot; poses corrected by online loop before save");
            if (!writeText(new File(snap, "dense_keyframes.json"), dense.toString())) { r.reason = "snapshot_dense_write_failed"; return r; }

            r.snapshotDir = snap.getAbsolutePath();
            AppLog.event("ONLINE_LOOP", "snapshot_ready tag=" + tag + " frames=" + frames.length() + " images=" + copied + " map_bytes=" + new File(snap, "map.json").length());
            Log.i(TAG, "ONLINE_LOOP_SNAPSHOT tag=" + tag + " frames=" + frames.length() + " images=" + copied);

            String raw = MapLoopPost.runOnSavedMap(snap.getAbsolutePath(), out.getAbsolutePath(), AutoLoop.DEFAULT_MIN_FRAME_GAP);
            Log.i(TAG, "ONLINE_LOOP_POST tag=" + tag + " result=" + (raw == null ? "null" : raw.substring(0, Math.min(180, raw.length()))));
            AutoLoopCore.Outcome o = AutoLoopCore.applyResult(snap, out, new File(world, "loop.json"), false);
            r.outcome = o;
            r.applied = o != null && o.applied;
            r.reason = o == null ? "null_outcome" : o.reason;
            if (r.applied) {
                r.correctedMap = AutoLoopCore.readJson(new File(snap, "map.json"));
                r.correctedDense = AutoLoopCore.readJson(new File(snap, "dense_keyframes.json"));
                r.worldLoop = AutoLoopCore.readJson(new File(world, "loop.json"));
            }
            AppLog.event("ONLINE_LOOP", "done tag=" + tag + " applied=" + r.applied + " loops=" + (o == null ? 0 : o.loops)
                    + " optimized=" + (o == null ? false : o.optimized) + " cost=" + (o == null ? 0 : o.costBefore) + "->" + (o == null ? 0 : o.costAfter)
                    + " rows=" + (o == null ? 0 : o.correctedRows) + " ms=" + (System.currentTimeMillis() - t0) + " reason=" + r.reason);
            Log.i(TAG, "ONLINE_LOOP_DONE tag=" + tag + " applied=" + r.applied + " loops=" + (o == null ? 0 : o.loops)
                    + " rows=" + (o == null ? 0 : o.correctedRows) + " ms=" + (System.currentTimeMillis() - t0) + " reason=" + r.reason);
        } catch (Throwable t) {
            r.reason = "exception:" + t;
            Log.e(TAG, "ONLINE_LOOP_FAIL tag=" + tag, t);
            AppLog.event("ONLINE_LOOP", "fail tag=" + tag + " err=" + t);
        }
        return r;
    }

    /**
     * Publish a successful online-loop result into the final world/loop_out after the map id is
     * known. Mirrors AutoLoopCore's world loop.json fields but tags the source as the online pass.
     */
    public static void publishWorldLoop(Context ctx, String mapId, Result r) {
        if (ctx == null || mapId == null || r == null || !r.applied) return;
        try {
            JSONObject lj = r.worldLoop == null ? new JSONObject() : new JSONObject(r.worldLoop.toString());
            lj.put("map_id", mapId);
            lj.put("world_id", mapId);
            lj.put("world_loop_file", "worlds/" + mapId + "/loop.json");
            lj.put("source", SOURCE);
            lj.put("kind", SOURCE);
            lj.put("online_loop_closure", false);
            lj.put("auto_applied_to_live", false);
            lj.put("timing", "capture_replay_end_before_save");
            int loops = r.outcome == null ? 0 : r.outcome.loops;
            double cb = r.outcome == null ? 0 : r.outcome.costBefore;
            double ca = r.outcome == null ? 0 : r.outcome.costAfter;
            int rows = r.outcome == null ? 0 : r.outcome.correctedRows;
            lj.put("summary", String.format(java.util.Locale.US,
                    "回放结束在线回环已应用：%d loops · cost %.4f→%.4f · %d 行（非实时引擎内闭环）", loops, cb, ca, rows));
            // final map was already corrected BEFORE save (no pre_loop backup in the final map dir;
            // the online snapshot backups live in cache only). Do not claim final backup files.
            lj.put("backup_map", "");
            lj.put("backup_dense_keyframes", "");
            lj.put("backup_note", "online snapshot backups are cache-only; final map was corrected before save");
            lj.put("note", "回放结束、保存前在线回环已应用到当前轨迹与关键帧记录；非实时引擎内闭环；不改变实时VIO/BA。");
            File wf = AutoLoop.worldLoopFile(ctx, mapId);
            writeText(wf, lj.toString());
            File out = AutoLoop.loopOutDir(ctx, mapId);
            if (out != null) {
                out.mkdirs();
                JSONObject am = new JSONObject();
                am.put("schema", AutoLoopCore.SCHEMA);
                am.put("map_id", mapId);
                am.put("applied", true);
                am.put("unchanged", false);
                am.put("source", SOURCE);
                am.put("timing", "capture_replay_end_before_save");
                am.put("loops", loops);
                am.put("corrected_rows", r.outcome == null ? 0 : r.outcome.correctedRows);
                am.put("trajectory_updated", r.outcome == null ? 0 : r.outcome.trajectoryUpdated);
                am.put("map_keyframes_updated", r.outcome == null ? 0 : r.outcome.mapKeyframesUpdated);
                am.put("dense_keyframes_updated", r.outcome == null ? 0 : r.outcome.denseKeyframesUpdated);
                am.put("note", "online snapshot result applied to in-memory trajectory/staged keyframes before save; no second save-time AutoLoop");
                writeText(new File(out, "applied_map.json"), am.toString());
            }
            Log.i(TAG, "ONLINE_LOOP_PUBLISH map=" + mapId + " loops=" + (r.outcome == null ? 0 : r.outcome.loops));
            AppLog.event("ONLINE_LOOP", "published map=" + mapId + " loops=" + (r.outcome == null ? 0 : r.outcome.loops) + " source=" + SOURCE);
        } catch (Throwable t) {
            Log.w(TAG, "publishWorldLoop: " + t);
            AppLog.event("ONLINE_LOOP", "publish_failed map=" + mapId + " err=" + t);
        }
    }

    public static void deleteTree(File f) {
        if (f == null || !f.exists()) return;
        File[] cs = f.listFiles();
        if (cs != null) for (File c : cs) deleteTree(c);
        //noinspection ResultOfMethodCallIgnored
        f.delete();
    }
}
