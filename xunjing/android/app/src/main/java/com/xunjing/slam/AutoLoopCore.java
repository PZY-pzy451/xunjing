package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TimeZone;

/**
 * v25-B AutoLoop core (pure Java/org.json; no Android imports, so host-testable).
 *
 * <p>Applies an ALREADY COMPUTED saved-map loop-closure result (MapLoopPost / native
 * mono_vo_map_loop) back into the saved map, with backup/rollback.  This class does NOT
 * detect loops itself; AutoLoop (Android facade) runs MapLoopPost then calls this.</p>
 *
 * <p><b>Honest naming:</b> this is <b>save-time automatic loop closure + apply</b>
 * ("保存时自动回环应用"), NOT a live/in-engine loop closure. It is never called from
 * MonoVoEngine::process(), does not feed corrected poses into live tracking, and no GT is
 * used. Monocular scale stays relative; cost/ATE are not metric claims.</p>
 *
 * <p>Only trajectory/keyframe poses are changed: map.json trajectory[] and keyframes[],
 * dense_keyframes.json frames[].Rwc/twc. All other fields (frames, timestamps, map_points,
 * K/D, image paths, stats...) are preserved.  If no accepted loop or not optimized, the map
 * is left byte-for-byte unchanged.  If an exception happens while writing, both files are
 * restored from the pre-call content and the loop layer is recorded as rollback.</p>
 */
public final class AutoLoopCore {
    public static final String SCHEMA = "xunjing.autoloop.v25";
    public static final String SOURCE = "maplocal_auto_v25";
    public static final String WORLD_LOOP_SCHEMA = "xunjing.world.loop.v1";
    public static final String MAP_BACKUP = "map.json.pre_loop";
    public static final String DENSE_BACKUP = "dense_keyframes.json.pre_loop";

    private AutoLoopCore() {}

    public static final class Outcome {
        public boolean ok = true;
        public boolean applied = false;
        public boolean optimized = false;
        public boolean unchanged = false;
        public boolean skipped = false;
        public boolean rollback = false;
        public String reason = "";
        public String error = "";
        public String mapId = "";
        public int loops = 0, candidates = 0, verified = 0;
        public int correctedRows = 0, correctedKeyframes = 0;
        public int trajectoryUpdated = 0, mapKeyframesUpdated = 0, denseKeyframesUpdated = 0;
        public double costBefore = 0.0, costAfter = 0.0, runtimeMs = 0.0;

        public JSONObject toJson() {
            JSONObject o = new JSONObject();
            try {
                o.put("schema", SCHEMA); o.put("map_id", mapId); o.put("source", SOURCE);
                o.put("ok", ok); o.put("applied", applied); o.put("optimized", optimized);
                o.put("unchanged", unchanged); o.put("skipped", skipped); o.put("rollback", rollback);
                o.put("reason", reason); o.put("error", error);
                o.put("loops", loops); o.put("candidate_pairs", candidates); o.put("verified_pairs", verified);
                o.put("corrected_rows", correctedRows); o.put("corrected_keyframes", correctedKeyframes);
                o.put("trajectory_updated", trajectoryUpdated); o.put("map_keyframes_updated", mapKeyframesUpdated);
                o.put("dense_keyframes_updated", denseKeyframesUpdated);
                o.put("cost_before", costBefore); o.put("cost_after", costAfter); o.put("runtime_ms", runtimeMs);
                o.put("online_loop_closure", false); o.put("auto_applied_to_live", false); o.put("gt_used", false);
            } catch (Throwable ignored) {}
            return o;
        }
    }

    static final class Pose {
        int order = -1;
        long tsNs = 0;
        double[] twc = new double[3];
        double[] rwc = new double[9];
        long srcFrame = -1;
    }

    // ------------------------------------------------------------------ public entry

    /**
     * Apply result files in {@code outDir} (maploop_result.json, corrected_keyframes.json,
     * corrected_trajectory_tum.txt) to {@code mapDir}/{map.json,dense_keyframes.json}.
     * @param worldLoopFile destination for worlds/<mapid>/loop.json (null = skip)
     * @param injectFailAfterMapWrite test-only: throw after map.json is written (host rollback test)
     */
    public static Outcome applyResult(File mapDir, File outDir, File worldLoopFile,
                                      boolean injectFailAfterMapWrite) {
        Outcome o = new Outcome();
        try {
            File resultFile = new File(outDir, "maploop_result.json");
            if (!resultFile.isFile()) return fail(o, mapDir, outDir, worldLoopFile, "maploop_result_missing", "");
            JSONObject result;
            try { result = readJson(resultFile); }
            catch (Throwable t) { return fail(o, mapDir, outDir, worldLoopFile, "maploop_result_parse_failed", t.toString()); }
            if (result == null) return fail(o, mapDir, outDir, worldLoopFile, "maploop_result_empty", "");
            o.mapId = result.optString("map_id", "");
            o.loops = result.optInt("accepted_loops", 0);
            o.optimized = result.optBoolean("optimized", false);
            o.candidates = result.optInt("candidate_pairs", 0);
            o.verified = result.optInt("verified_pairs", 0);
            o.costBefore = result.optDouble("cost_before", 0.0);
            o.costAfter = result.optDouble("cost_after", 0.0);
            o.runtimeMs = result.optDouble("runtime_ms", 0.0);
            o.correctedRows = result.optInt("corrected_rows", 0);
            o.correctedKeyframes = result.optInt("corrected_keyframes", 0);
            if (!result.optBoolean("ok", false)) {
                return fail(o, mapDir, outDir, worldLoopFile, "maploop_not_ok", result.optString("error", ""));
            }

            File mf = new File(mapDir, "map.json");
            File df = new File(mapDir, "dense_keyframes.json");
            if (!mf.isFile() || !df.isFile()) return fail(o, mapDir, outDir, worldLoopFile, "map_or_dense_keyframes_missing", "");

            JSONObject map;
            JSONObject dk;
            String origMap;
            String origDk;
            try {
                origMap = readText(mf);
                origDk = readText(df);
                map = new JSONObject(origMap);
                dk = new JSONObject(origDk);
            } catch (Throwable t) { return fail(o, mapDir, outDir, worldLoopFile, "map_json_parse_failed", t.toString()); }

            // Idempotency: a previous AutoLoop apply already wrote poses + marker. Do not apply twice.
            JSONObject prior = map.optJSONObject("auto_loop");
            if (prior != null && prior.optBoolean("applied", false)) {
                o.ok = true; o.skipped = true; o.unchanged = true; o.reason = "already_applied";
                // Keep prior applied records/loop layer intact on an idempotent second call.
                return o;
            }

            // No accepted loops / not optimized: MUST leave map files byte-identical.
            if (o.loops <= 0 || !o.optimized) {
                o.ok = true; o.unchanged = true;
                o.reason = o.loops <= 0 ? "no_accepted_loops" : "not_optimized";
                writeAppliedMap(outDir, o, true, false, false);
                writeWorldLoop(worldLoopFile, o, false, false);
                return o;
            }

            File ckFile = new File(outDir, "corrected_keyframes.json");
            File tumFile = new File(outDir, "corrected_trajectory_tum.txt");
            if (!ckFile.isFile() || !tumFile.isFile()) {
                return fail(o, mapDir, outDir, worldLoopFile, "corrected_files_missing", "need corrected_keyframes.json + corrected_trajectory_tum.txt");
            }
            JSONObject ck;
            List<Pose> poses;
            JSONArray ckList;
            try {
                ck = readJson(ckFile);
                ckList = ck == null ? null : ck.optJSONArray("keyframes");
                poses = parseTum(readText(tumFile));
            } catch (Throwable t) { return fail(o, mapDir, outDir, worldLoopFile, "corrected_parse_failed", t.toString()); }
            if (ckList == null || ckList.length() == 0 || poses.isEmpty()) {
                return fail(o, mapDir, outDir, worldLoopFile, "corrected_files_empty", "ck=" + (ckList == null ? -1 : ckList.length()) + " tum=" + poses.size());
            }

            // Apply in memory; validation is complete before any original file is touched.
            int[] trajCounts;
            int denseUpdated;
            try {
                trajCounts = applyMapPoses(map, poses);
                denseUpdated = applyDensePoses(dk, ckList);
            } catch (Throwable t) {
                return fail(o, mapDir, outDir, worldLoopFile, "pose_match_failed", t.toString());
            }
            // Require *all* entities updated, otherwise a partial apply would corrupt consistency.
            JSONArray traj = map.optJSONArray("trajectory");
            JSONArray kfs = map.optJSONArray("keyframes");
            JSONArray frames = dk.optJSONArray("frames");
            int nTraj = traj == null ? 0 : traj.length();
            int nKf = kfs == null ? 0 : kfs.length();
            int nFrames = frames == null ? 0 : frames.length();
            if (trajCounts[0] != nTraj || trajCounts[1] != nKf || denseUpdated != nFrames) {
                return fail(o, mapDir, outDir, worldLoopFile, "pose_match_incomplete",
                        "traj " + trajCounts[0] + "/" + nTraj + ", map_kf " + trajCounts[1] + "/" + nKf + ", dense_kf " + denseUpdated + "/" + nFrames);
            }
            o.trajectoryUpdated = trajCounts[0]; o.mapKeyframesUpdated = trajCounts[1]; o.denseKeyframesUpdated = denseUpdated;

            String iso = isoNow();
            File mBackup = new File(mapDir, MAP_BACKUP);
            File dBackup = new File(mapDir, DENSE_BACKUP);
            boolean mBakExisted = mBackup.isFile();
            boolean dBakExisted = dBackup.isFile();
            JSONObject auto = new JSONObject();
            auto.put("schema", SCHEMA); auto.put("source", SOURCE); auto.put("applied", true); auto.put("auto", true);
            auto.put("applied_utc", iso); auto.put("loops", o.loops); auto.put("optimized", true);
            auto.put("cost_before", o.costBefore); auto.put("cost_after", o.costAfter);
            auto.put("runtime_ms", o.runtimeMs); auto.put("corrected_rows", o.correctedRows);
            auto.put("corrected_keyframes", o.correctedKeyframes);
            auto.put("candidate_pairs", o.candidates); auto.put("verified_pairs", o.verified);
            auto.put("backup_map", MAP_BACKUP); auto.put("backup_dense_keyframes", DENSE_BACKUP);
            auto.put("note", "保存时自动回环并应用（AutoLoop v25）；非实时在线/不回灌实时跟踪；单目相对尺度无GT/非米制。");
            map.put("auto_loop", auto);
            JSONObject mapStats = map.optJSONObject("stats");
            if (mapStats != null) mapStats.put("auto_loop_applied", true);
            dk.put("auto_loop", new JSONObject(auto.toString()));

            boolean mapWritten = false;
            try {
                if (!mBakExisted) writeTextAtomic(mBackup, origMap);
                if (!dBakExisted) writeTextAtomic(dBackup, origDk);
                // Sanity: backups must be valid JSON before touching originals.
                readJson(mBackup); readJson(dBackup);
                writeTextAtomic(mf, map.toString(2));
                mapWritten = true;
                if (injectFailAfterMapWrite) throw new IOException("injected failure after map.json write (host rollback test)");
                writeTextAtomic(df, dk.toString(2));
                writeAppliedMap(outDir, o, false, true, false);
                writeWorldLoop(worldLoopFile, o, true, false);
                o.ok = true; o.applied = true;
                return o;
            } catch (Throwable t) {
                // Roll back to pre-call content (not only backups, which may be older).
                try { if (mapWritten) writeTextAtomic(mf, origMap); } catch (Throwable ignored) {}
                try { writeTextAtomic(df, origDk); } catch (Throwable ignored) {}
                o.ok = false; o.applied = false; o.rollback = true; o.unchanged = true;
                o.reason = "apply_exception_rolled_back"; o.error = t.toString();
                writeAppliedMap(outDir, o, false, false, true);
                writeWorldLoop(worldLoopFile, o, false, true);
                return o;
            }
        } catch (Throwable t) {
            try { o.ok = false; o.applied = false; o.reason = "autoloop_exception"; o.error = t.toString(); } catch (Throwable ignored) {}
            return o;
        }
    }

    static Outcome fail(Outcome o, File mapDir, File outDir, File worldLoopFile, String reason, String err) {
        o.ok = false; o.applied = false; o.reason = reason; o.error = err == null ? "" : err;
        try { writeAppliedMap(outDir, o, false, false, false); } catch (Throwable ignored) {}
        try { writeWorldLoop(worldLoopFile, o, false, false); } catch (Throwable ignored) {}
        return o;
    }

    // ------------------------------------------------------------------ pose matching

    /** @return {trajectoryUpdated, mapKeyframesUpdated} */
    static int[] applyMapPoses(JSONObject map, List<Pose> poses) throws Exception {
        JSONArray traj = map.optJSONArray("trajectory");
        if (traj == null || traj.length() == 0) throw new IllegalStateException("map.json trajectory[] missing/empty");
        int nTraj = traj.length();
        int updatedTraj = 0;
        for (int i = 0; i < nTraj; i++) {
            JSONObject row = traj.optJSONObject(i);
            if (row == null) throw new IllegalStateException("trajectory[" + i + "] not object");
            Pose p = findPose(row, poses, i, nTraj);
            if (p == null) throw new IllegalStateException("no corrected TUM pose for trajectory[" + i + "] frame=" + row.optInt("frame", -1));
            putPose(row, p);
            updatedTraj++;
        }
        int updatedKf = 0;
        JSONArray kfs = map.optJSONArray("keyframes");
        if (kfs != null) {
            for (int i = 0; i < kfs.length(); i++) {
                JSONObject row = kfs.optJSONObject(i);
                if (row == null) continue;
                Pose p = findPose(row, poses, row.optInt("trajectory_index", -1), nTraj);
                if (p == null) throw new IllegalStateException("no corrected TUM pose for map keyframes[" + i + "] frame=" + row.optInt("frame", -1));
                putPose(row, p);
                updatedKf++;
            }
        }
        return new int[]{updatedTraj, updatedKf};
    }

    static Pose findPose(JSONObject row, List<Pose> poses, int orderHint, int trajCount) {
        // 1) nearest by timestamp (ns); TUM timestamps are rounded to ~100-200 ns by double seconds.
        Pose best = null; long bestDiff = Long.MAX_VALUE;
        long ts = row.optLong("ts_ns", Long.MIN_VALUE);
        if (ts != Long.MIN_VALUE) {
            for (Pose p : poses) {
                long d = Math.abs(p.tsNs - ts);
                if (d < bestDiff) { bestDiff = d; best = p; }
            }
            if (best != null && bestDiff <= 5_000_000L) return best; // <=5 ms
        }
        // 2) fallback by order/index only if counts line up
        if (poses.size() == trajCount && orderHint >= 0 && orderHint < poses.size()) return poses.get(orderHint);
        // 3) fallback by TUM row == frame field (only when timestamps unavailable)
        int frame = row.optInt("frame", -1);
        if (ts == Long.MIN_VALUE && frame >= 0) {
            for (Pose p : poses) if (p.srcFrame == frame) return p;
            if (frame < poses.size()) return poses.get(frame);
        }
        return null;
    }

    static void putPose(JSONObject row, Pose p) throws Exception {
        JSONArray rr = new JSONArray();
        for (double v : p.rwc) rr.put(v);
        JSONArray tt = new JSONArray();
        for (double v : p.twc) tt.put(v);
        row.put("Rwc", rr); row.put("twc", tt);
    }

    static int applyDensePoses(JSONObject dk, JSONArray ckList) throws Exception {
        JSONArray frames = dk.optJSONArray("frames");
        if (frames == null || frames.length() == 0) throw new IllegalStateException("dense_keyframes.json frames[] missing/empty");
        Map<Integer, JSONObject> byFrame = new LinkedHashMap<>();
        List<JSONObject> all = new ArrayList<>();
        for (int i = 0; i < ckList.length(); i++) {
            JSONObject k = ckList.optJSONObject(i);
            if (k == null) continue;
            all.add(k);
            if (k.has("frame")) byFrame.put(k.optInt("frame", -1), k);
        }
        int updated = 0;
        for (int i = 0; i < frames.length(); i++) {
            JSONObject f = frames.optJSONObject(i);
            if (f == null) continue;
            JSONObject k = byFrame.get(f.optInt("frame", -1));
            if (k == null) {
                // fallback: timestamp nearest (ck ts_ns vs frame ts_ns/timestamp_ns)
                long ts = f.has("ts_ns") ? f.optLong("ts_ns") : f.optLong("timestamp_ns", Long.MIN_VALUE);
                long bd = Long.MAX_VALUE;
                if (ts != Long.MIN_VALUE) for (JSONObject c : all) {
                    long ct = c.optLong("ts_ns", Long.MIN_VALUE);
                    if (ct == Long.MIN_VALUE) continue;
                    long d = Math.abs(ct - ts);
                    if (d < bd) { bd = d; k = c; }
                }
                if (k != null && bd > 5_000_000L) k = null;
            }
            if (k == null) throw new IllegalStateException("no corrected keyframe for dense frames[" + i + "] frame=" + f.optInt("frame", -1));
            JSONArray rr = k.optJSONArray("corrected_Rwc"), tt = k.optJSONArray("corrected_twc");
            if (rr == null || rr.length() != 9 || tt == null || tt.length() != 3) {
                throw new IllegalStateException("corrected keyframe missing corrected_Rwc[9]/corrected_twc[3] for frame=" + f.optInt("frame", -1));
            }
            f.put("Rwc", copyArray(rr)); f.put("twc", copyArray(tt));
            updated++;
        }
        return updated;
    }

    // ------------------------------------------------------------------ TUM parsing

    static List<Pose> parseTum(String text) {
        List<Pose> out = new ArrayList<>();
        if (text == null) return out;
        String[] lines = text.replace("\r", "").split("\n");
        int order = 0;
        for (String line : lines) {
            String s = line.trim();
            if (s.isEmpty() || s.startsWith("#")) continue;
            String[] p = s.split("\\s+");
            if (p.length < 8) continue;
            try {
                double ts = Double.parseDouble(p[0]);
                double tx = Double.parseDouble(p[1]), ty = Double.parseDouble(p[2]), tz = Double.parseDouble(p[3]);
                double qx = Double.parseDouble(p[4]), qy = Double.parseDouble(p[5]), qz = Double.parseDouble(p[6]), qw = Double.parseDouble(p[7]);
                double n = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
                if (!(n > 1e-9) || !Double.isFinite(ts)) continue;
                qx /= n; qy /= n; qz /= n; qw /= n;
                Pose pose = new Pose();
                pose.order = order++;
                pose.tsNs = Math.round(ts * 1e9);
                pose.srcFrame = pose.order; // TUM row order equals trajectory/frame order in this pipeline
                pose.twc[0] = tx; pose.twc[1] = ty; pose.twc[2] = tz;
                // TUM quaternion (qx,qy,qz,qw) -> R_wc (p_world = R_wc*p_cam + t_wc); verified against
                // corrected_keyframes.json on the real40 fixture (frame 0/30/117).
                pose.rwc[0] = 1 - 2 * (qy * qy + qz * qz);
                pose.rwc[1] = 2 * (qx * qy - qz * qw);
                pose.rwc[2] = 2 * (qx * qz + qy * qw);
                pose.rwc[3] = 2 * (qx * qy + qz * qw);
                pose.rwc[4] = 1 - 2 * (qx * qx + qz * qz);
                pose.rwc[5] = 2 * (qy * qz - qx * qw);
                pose.rwc[6] = 2 * (qx * qz - qy * qw);
                pose.rwc[7] = 2 * (qy * qz + qx * qw);
                pose.rwc[8] = 1 - 2 * (qx * qx + qy * qy);
                out.add(pose);
            } catch (Throwable ignored) { /* skip malformed row */ }
        }
        return out;
    }

    // ------------------------------------------------------------------ records

    static void writeAppliedMap(File outDir, Outcome o, boolean unchangedFlag, boolean appliedFlag, boolean rollbackFlag) {
        try {
            if (outDir == null) return;
            if (!outDir.exists()) outDir.mkdirs();
            JSONObject j = o.toJson();
            j.put("schema", SCHEMA + ".applied");
            j.put("unchanged", unchangedFlag && !appliedFlag && !rollbackFlag);
            j.put("applied", appliedFlag);
            j.put("rollback", rollbackFlag);
            j.put("applied_utc", isoNow());
            j.put("note", "AutoLoop v25 saved-map apply audit; applied=false => original map files were not changed (or were rolled back).");
            writeTextAtomic(new File(outDir, "applied_map.json"), j.toString(2));
        } catch (Throwable ignored) {}
    }

    static void writeWorldLoop(File loopFile, Outcome o, boolean applied, boolean rollback) {
        if (loopFile == null) return;
        try {
            JSONObject j = new JSONObject();
            j.put("schema", WORLD_LOOP_SCHEMA);
            j.put("world_id", o.mapId); j.put("map_id", o.mapId);
            j.put("source", SOURCE); j.put("auto", true); j.put("kind", "maplocal_auto_v25");
            j.put("applied", applied);
            j.put("available", applied);
            j.put("status", applied ? "ready" : (rollback ? "rollback" : (o.reason.equals("no_accepted_loops") || o.reason.equals("not_optimized") ? "no_loops" : (o.reason.equals("already_applied") ? "already_applied" : "failed"))));
            j.put("optimized", o.optimized);
            j.put("loops", o.loops); j.put("accepted_loops", o.loops);
            j.put("candidate_pairs", o.candidates); j.put("verified_pairs", o.verified);
            j.put("cost_before", o.costBefore); j.put("cost_after", o.costAfter);
            j.put("runtime_ms", o.runtimeMs); j.put("corrected_rows", o.correctedRows);
            j.put("corrected_keyframes", o.correctedKeyframes);
            j.put("unchanged", !applied && !rollback);
            j.put("rollback", rollback);
            j.put("reason", o.reason); j.put("error", o.error);
            j.put("online_loop_closure", false); j.put("auto_applied_to_live", false); j.put("gt_used", false);
            j.put("applied_utc", isoNow());
            j.put("backup_map", applied ? MAP_BACKUP : "");
            j.put("backup_dense_keyframes", applied ? DENSE_BACKUP : "");
            if (applied) {
                j.put("summary", String.format(Locale.US, "保存时自动回环已应用：%d loops · cost %.4f→%.4f · %d 行（非实时在线）",
                        o.loops, o.costBefore, o.costAfter, o.correctedRows));
                j.put("note", "保存地图后 AutoLoop v25 自动检测并写回轨迹/关键帧；非实时在线、不回灌实时跟踪；单目相对尺度、无GT、非米制。备份 map.json.pre_loop / dense_keyframes.json.pre_loop；原地图可由备份恢复。");
            } else if (rollback) {
                j.put("summary", "自动回环应用失败：已回滚，原地图未改变");
                j.put("note", "apply 异常，map.json/dense_keyframes.json 已恢复为调用前内容；详见 loop_out applied_map.json。");
            } else if (o.reason.equals("already_applied")) {
                j.put("summary", "自动回环此前已应用；本次未重复修改");
                j.put("note", "幂等跳过（map.json 已有 auto_loop.applied=true）。");
            } else if (o.reason.equals("no_accepted_loops") || o.reason.equals("not_optimized")) {
                j.put("summary", "保存时自动回环：无可用回环，原地图未修改");
                j.put("note", "accepted_loops=0 或 optimized=false；corrected 与 original 相同则不做写回。");
            } else {
                j.put("summary", "自动回环未应用：" + (o.reason.isEmpty() ? "failed" : o.reason));
                j.put("note", "自动回环失败，原地图未改变；错误：" + o.error);
            }
            j.put("world_loop_file", "worlds/" + o.mapId + "/loop.json");
            writeTextAtomic(loopFile, j.toString(2));
        } catch (Throwable ignored) {}
    }

    // ------------------------------------------------------------------ basic IO

    public static JSONObject readJson(File f) throws Exception {
        String t = readText(f);
        if (t == null) return null;
        if (t.startsWith("\uFEFF")) t = t.substring(1);
        return new JSONObject(t);
    }

    public static String readText(File f) throws IOException {
        if (f == null || !f.isFile()) return null;
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    public static void writeTextAtomic(File f, String text) throws IOException {
        if (f == null) throw new IOException("null target");
        File parent = f.getParentFile();
        if (parent != null && !parent.exists()) parent.mkdirs();
        File tmp = new File(parent, f.getName() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(tmp)) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
            out.flush();
        }
        try {
            Files.move(tmp.toPath(), f.toPath(), StandardCopyOption.REPLACE_EXISTING);
        } catch (Throwable t) {
            // Fallback for filesystems where atomic move is not supported.
            byte[] data = text.getBytes(StandardCharsets.UTF_8);
            try (FileOutputStream out = new FileOutputStream(f)) { out.write(data); out.flush(); }
            try { tmp.delete(); } catch (Throwable ignored) {}
        }
    }

    static JSONArray copyArray(JSONArray a) throws Exception {
        JSONArray b = new JSONArray();
        for (int i = 0; i < a.length(); i++) b.put(a.get(i));
        return b;
    }

    static String isoNow() {
        SimpleDateFormat f = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US);
        f.setTimeZone(TimeZone.getTimeZone("UTC"));
        return f.format(new Date());
    }
}
