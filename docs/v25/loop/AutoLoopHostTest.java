package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * v25-B host test of the ACTUAL AutoLoopCore Java class (no Android runtime, no mocks).
 * Uses the real40 fixture (map.json + dense_keyframes.json + 40 keyframes) and the real
 * MapLoopPost outputs from docs/v24/slam/evidence/real40 (10 loops, optimized=true).
 *
 * Scenarios: apply / idempotent second call / rollback after map write / no-loop unchanged.
 */
public final class AutoLoopHostTest {
    static int pass = 0, fail = 0;
    static final List<String> lines = new ArrayList<>();
    static final List<String> fails = new ArrayList<>();

    static void check(String name, boolean cond, String detail) {
        if (cond) { pass++; lines.add("PASS " + name + (detail == null || detail.isEmpty() ? "" : " | " + detail)); }
        else { fail++; fails.add(name + " | " + detail); lines.add("FAIL " + name + " | " + detail); }
    }

    static byte[] bytes(File f) throws IOException { return Files.readAllBytes(f.toPath()); }
    static String text(File f) throws IOException { return new String(bytes(f), StandardCharsets.UTF_8); }
    static String sha(File f) throws Exception {
        MessageDigest md = MessageDigest.getInstance("SHA-256");
        byte[] d = md.digest(bytes(f));
        StringBuilder sb = new StringBuilder();
        for (byte b : d) sb.append(String.format("%02x", b & 255));
        return sb.toString();
    }
    static boolean same(byte[] a, byte[] b) { return Arrays.equals(a, b); }
    static JSONObject load(File f) throws Exception { return new JSONObject(text(f)); }

    static void copyDir(File src, File dst) throws IOException {
        if (src.isDirectory()) {
            dst.mkdirs();
            File[] fs = src.listFiles();
            if (fs != null) for (File f : fs) copyDir(f, new File(dst, f.getName()));
        } else {
            File p = dst.getParentFile(); if (p != null) p.mkdirs();
            Files.copy(src.toPath(), dst.toPath(), StandardCopyOption.REPLACE_EXISTING);
        }
    }
    static void deleteTree(File f) {
        if (f == null || !f.exists()) return;
        if (f.isDirectory()) { File[] fs = f.listFiles(); if (fs != null) for (File c : fs) deleteTree(c); }
        f.delete();
    }

    static void copyFileTo(File src, File dst) throws Exception {
        File p = dst.getParentFile(); if (p != null) p.mkdirs();
        Files.copy(src.toPath(), dst.toPath(), StandardCopyOption.REPLACE_EXISTING);
    }

    /** One fresh work dir with fixture + real loop outputs. */
    static File fresh(String name, File workRoot, File fixture, File evidence) throws Exception {
        File d = new File(workRoot, name);
        deleteTree(d);
        File mapDir = new File(d, "map");
        File outDir = new File(d, "loop_out");
        copyDir(fixture, mapDir);
        for (String f : new String[]{"maploop_result.json", "corrected_keyframes.json", "corrected_trajectory_tum.txt"}) {
            File p = new File(evidence, f);
            if (p.isFile()) copyFileTo(p, new File(outDir, f));
        }
        return d;
    }
    static File worldLoopFor(File d) throws Exception {
        JSONObject map = load(new File(d, "map/map.json"));
        String mid = map.optString("id", "map");
        return new File(d, "worlds/" + mid + "/loop.json");
    }

    static double[] arr(JSONArray a) {
        double[] x = new double[a.length()];
        for (int i = 0; i < a.length(); i++) x[i] = a.optDouble(i);
        return x;
    }
    static boolean near(double[] a, double[] b, double tol) {
        if (a == null || b == null || a.length != b.length) return false;
        for (int i = 0; i < a.length; i++) if (Math.abs(a[i] - b[i]) > tol) return false;
        return true;
    }

    public static void main(String[] args) throws Exception {
        File fixture = new File(args[0]);
        File evidence = new File(args[1]);
        File workRoot = new File(args[2]);
        deleteTree(workRoot); workRoot.mkdirs();
        JSONObject originalMap = load(new File(fixture, "map.json"));
        String mapId = originalMap.optString("id", "map");
        JSONObject originalDk = load(new File(fixture, "dense_keyframes.json"));
        JSONObject ck = load(new File(evidence, "corrected_keyframes.json"));
        JSONArray ckList = ck.getJSONArray("keyframes");
        String[] tumLines = text(new File(evidence, "corrected_trajectory_tum.txt")).replace("\r", "").split("\n");

        // ------------------------------------------------------------------ A. apply
        File da = fresh("apply", workRoot, fixture, evidence);
        File mapA = new File(da, "map");
        File outA = new File(da, "loop_out");
        File worldA = worldLoopFor(da);
        byte[] mOrig = bytes(new File(mapA, "map.json"));
        byte[] dOrig = bytes(new File(mapA, "dense_keyframes.json"));
        String mOrigSha = sha(new File(mapA, "map.json"));
        String dOrigSha = sha(new File(mapA, "dense_keyframes.json"));
        AutoLoopCore.Outcome oa = AutoLoopCore.applyResult(mapA, outA, worldA, false);
        check("A1 apply outcome", oa.ok && oa.applied && oa.loops == 10 && oa.optimized, "ok=" + oa.ok + " applied=" + oa.applied + " loops=" + oa.loops + " optimized=" + oa.optimized + " reason=" + oa.reason);
        check("A2 apply counts", oa.trajectoryUpdated == 120 && oa.mapKeyframesUpdated == 13 && oa.denseKeyframesUpdated == 40,
                "traj=" + oa.trajectoryUpdated + " map_kf=" + oa.mapKeyframesUpdated + " dense_kf=" + oa.denseKeyframesUpdated);
        byte[] mNew = bytes(new File(mapA, "map.json"));
        byte[] dNew = bytes(new File(mapA, "dense_keyframes.json"));
        File mBak = new File(mapA, "map.json.pre_loop"), dBak = new File(mapA, "dense_keyframes.json.pre_loop");
        check("A3 backups exist+original", mBak.isFile() && dBak.isFile() && same(mOrig, bytes(mBak)) && same(dOrig, bytes(dBak)),
                "map_bak_sha=" + (mBak.isFile() ? sha(mBak) : "-") + " dense_bak_sha=" + (dBak.isFile() ? sha(dBak) : "-"));
        JSONObject mapNew = load(new File(mapA, "map.json"));
        JSONObject dkNew = load(new File(mapA, "dense_keyframes.json"));
        check("A4 map trajectory frames/ts preserved", mapNew.getJSONArray("trajectory").length() == 120 && mapNew.getJSONArray("keyframes").length() == 13,
                "traj=" + mapNew.getJSONArray("trajectory").length() + " kf=" + mapNew.getJSONArray("keyframes").length());
        // non-pose fields preserved
        boolean metaOk = mapNew.optString("name").equals(originalMap.optString("name"))
                && mapNew.optString("id").equals(originalMap.optString("id"))
                && mapNew.getJSONArray("map_points").toString().equals(originalMap.getJSONArray("map_points").toString())
                && mapNew.optJSONObject("calibration").toString().equals(originalMap.optJSONObject("calibration").toString())
                && dkNew.getJSONArray("frames").length() == 40
                && dkNew.optString("note", "").equals(originalDk.optString("note", ""));
        check("A5 non-pose fields preserved", metaOk, "name/id/map_points/calibration/dense note+frames");
        // all trajectory frames/ts unchanged, poses updated for all rows
        int trajChanged = 0, trajOrderOk = 1, denseChanged = 0, denseMetaOk = 1, kfMetaOk = 1, denseMatchOk = 1;
        JSONArray ot = originalMap.getJSONArray("trajectory"), nt = mapNew.getJSONArray("trajectory");
        for (int i = 0; i < 120; i++) {
            JSONObject a = ot.getJSONObject(i), b = nt.getJSONObject(i);
            if (a.optInt("frame", -1) != b.optInt("frame", -1) || a.optLong("ts_ns", -1) != b.optLong("ts_ns", -1) || a.optLong("utc_ms", -1) != b.optLong("utc_ms", -1)) trajOrderOk = 0;
            if (!a.getJSONArray("twc").toString().equals(b.getJSONArray("twc").toString())) trajChanged++;
        }
        JSONArray od = originalDk.getJSONArray("frames"), nd = dkNew.getJSONArray("frames");
        for (int i = 0; i < 40; i++) {
            JSONObject a = od.getJSONObject(i), b = nd.getJSONObject(i);
            if (a.optInt("frame") != b.optInt("frame") || a.optLong("ts_ns") != b.optLong("ts_ns") || !a.optString("image_rel").equals(b.optString("image_rel"))
                    || a.getJSONArray("K").toString().equals("") || !a.getJSONArray("K").toString().equals(b.getJSONArray("K").toString())
                    || !a.getJSONArray("D").toString().equals(b.getJSONArray("D").toString())) denseMetaOk = 0;
            if (!a.getJSONArray("twc").toString().equals(b.getJSONArray("twc").toString())) denseChanged++;
            // compare against corrected_keyframes by frame
            JSONObject k = null;
            for (int j = 0; j < ckList.length(); j++) if (ckList.getJSONObject(j).optInt("frame", -1) == b.optInt("frame", -1)) { k = ckList.getJSONObject(j); break; }
            if (k == null || !near(arr(b.getJSONArray("Rwc")), arr(k.getJSONArray("corrected_Rwc")), 1e-9) || !near(arr(b.getJSONArray("twc")), arr(k.getJSONArray("corrected_twc")), 1e-9)) denseMatchOk = 0;
        }
        // pose-graph gauge: frame 0 stays fixed (delta 0); 119/120 trajectory rows and 39/40 dense KFs change.
        check("A6 trajectory order/ts preserved (120) & 119/120 poses changed (frame0 gauge fixed)", trajOrderOk == 1 && trajChanged == 119, "changed=" + trajChanged + "/120 order_ok=" + trajOrderOk);
        check("A7 dense KF metadata preserved (40) & 39/40 poses changed (frame0 gauge fixed)", denseMetaOk == 1 && denseChanged == 39, "changed=" + denseChanged + "/40 meta_ok=" + denseMetaOk);
        check("A8 dense poses == corrected_keyframes (all 40)", denseMatchOk == 1, "match=" + denseMatchOk);
        // map keyframes sampled rows: compare against TUM rows by frame; and map trajectory row30/117 vs corrected KF
        JSONArray mk = mapNew.getJSONArray("keyframes");
        boolean kfMatch = true; int kfChanged = 0;
        for (int i = 0; i < mk.length(); i++) {
            JSONObject k = mk.getJSONObject(i);
            int fr = k.optInt("frame", -1);
            if (fr < 0 || fr >= tumLines.length) { kfMatch = false; break; }
            String[] p = tumLines[fr].trim().split("\\s+");
            double[] twc = new double[]{Double.parseDouble(p[1]), Double.parseDouble(p[2]), Double.parseDouble(p[3])};
            if (!near(arr(k.getJSONArray("twc")), twc, 1e-9)) kfMatch = false;
            if (!k.getJSONArray("twc").toString().equals(originalMap.getJSONArray("keyframes").getJSONObject(i).getJSONArray("twc").toString())) kfChanged++;
        }
        check("A9 map keyframes follow corrected TUM (13; frame0 gauge fixed -> 12 changed)", kfMatch && kfChanged == 12, "match=" + kfMatch + " changed=" + kfChanged + "/13");
        JSONObject ck30 = ckList.getJSONObject(10); // frame 30
        JSONObject tr30 = nt.getJSONObject(30);
        // TUM stores the (qx,qy,qz,qw) rounded to 9 decimals; matrix component diff vs corrected_keyframes is ~5e-7.
        check("A10 trajectory row30 == corrected KF frame30 (TUM quat rounding <=1e-5)", ck30.optInt("frame") == 30 && near(arr(tr30.getJSONArray("twc")), arr(ck30.getJSONArray("corrected_twc")), 1e-8)
                && near(arr(tr30.getJSONArray("Rwc")), arr(ck30.getJSONArray("corrected_Rwc")), 1e-5), "twc=" + tr30.getJSONArray("twc"));
        JSONObject ck117 = ckList.getJSONObject(39);
        JSONObject tr117 = nt.getJSONObject(117);
        check("A11 trajectory row117 == corrected KF frame117", near(arr(tr117.getJSONArray("twc")), arr(ck117.getJSONArray("corrected_twc")), 1e-9), "orig twc=" + ot.getJSONObject(117).getJSONArray("twc") + " new=" + tr117.getJSONArray("twc"));
        JSONObject al = mapNew.optJSONObject("auto_loop");
        check("A12 map auto_loop marker", al != null && al.optBoolean("applied") && al.optString("source").equals("maplocal_auto_v25") && al.optInt("loops") == 10, String.valueOf(al));
        JSONObject wl = load(worldA);
        check("A13 world loop.json applied", wl.optBoolean("available") && wl.optBoolean("applied") && wl.optString("source").equals("maplocal_auto_v25") && wl.optInt("loops") == 10
                && wl.optBoolean("online_loop_closure") == false && wl.optDouble("cost_before") > 0.14 && wl.optDouble("cost_after") < 0.04, wl.optString("summary") + " | " + wl.optString("note"));
        JSONObject ap = load(new File(outA, "applied_map.json"));
        check("A14 applied_map.json applied", ap.optBoolean("ok") && ap.optBoolean("applied") && !ap.optBoolean("unchanged") && ap.optInt("loops") == 10, String.valueOf(ap));
        check("A15 backup shas match originals", sha(mBak).equals(mOrigSha) && sha(dBak).equals(dOrigSha), mOrigSha.substring(0, 16) + " / " + dOrigSha.substring(0, 16));

        // ------------------------------------------------------------------ B. idempotent 2nd AutoLoop call
        byte[] mApplied = bytes(new File(mapA, "map.json")), dApplied = bytes(new File(mapA, "dense_keyframes.json")), wApplied = bytes(worldA), apApplied = bytes(new File(outA, "applied_map.json"));
        AutoLoopCore.Outcome ob = AutoLoopCore.applyResult(mapA, outA, worldA, false);
        check("B1 second call already_applied skip", ob.ok && ob.skipped && ob.reason.equals("already_applied") && !ob.applied, "reason=" + ob.reason + " skipped=" + ob.skipped);
        check("B2 second call changes nothing", same(mApplied, bytes(new File(mapA, "map.json"))) && same(dApplied, bytes(new File(mapA, "dense_keyframes.json"))) && same(wApplied, bytes(worldA)) && same(apApplied, bytes(new File(outA, "applied_map.json"))), "map/dense/world/applied bytes unchanged");

        // ------------------------------------------------------------------ C. rollback after map.json write
        File dc = fresh("rollback", workRoot, fixture, evidence);
        File mapC = new File(dc, "map"), outC = new File(dc, "loop_out"), worldC = worldLoopFor(dc);
        byte[] mC0 = bytes(new File(mapC, "map.json")), dC0 = bytes(new File(mapC, "dense_keyframes.json"));
        AutoLoopCore.Outcome oc = AutoLoopCore.applyResult(mapC, outC, worldC, true);
        check("C1 rollback outcome", !oc.ok && !oc.applied && oc.rollback && oc.unchanged, "ok=" + oc.ok + " rollback=" + oc.rollback + " reason=" + oc.reason + " err=" + oc.error);
        check("C2 rollback restores original bytes", same(mC0, bytes(new File(mapC, "map.json"))) && same(dC0, bytes(new File(mapC, "dense_keyframes.json"))), "map/dense == pre-call");
        boolean rollbackRestored = same(mC0, bytes(new File(mapC, "map.json"))) && same(dC0, bytes(new File(mapC, "dense_keyframes.json")));
        check("C3 rollback backups hold original", same(mC0, bytes(new File(mapC, "map.json.pre_loop"))) && same(dC0, bytes(new File(mapC, "dense_keyframes.json.pre_loop"))), "backups ok");
        JSONObject wC = load(worldC);
        JSONObject apC = load(new File(outC, "applied_map.json"));
        check("C4 rollback records", wC.optBoolean("rollback") && !wC.optBoolean("applied") && !wC.optBoolean("available") && wC.optString("status").equals("rollback") && apC.optBoolean("rollback") && !apC.optBoolean("applied"),
                "world status=" + wC.optString("status") + " applied_map rollback=" + apC.optBoolean("rollback"));
        // after rollback, a normal retry can still apply (no stale auto_loop marker left)
        AutoLoopCore.Outcome oc2 = AutoLoopCore.applyResult(mapC, outC, worldC, false);
        check("C5 retry after rollback applies cleanly", oc2.ok && oc2.applied && oc2.loops == 10 && oc2.trajectoryUpdated == 120 && oc2.denseKeyframesUpdated == 40,
                "applied=" + oc2.applied + " loops=" + oc2.loops + " reason=" + oc2.reason);
        check("C6 retry backup still original", same(mC0, bytes(new File(mapC, "map.json.pre_loop"))) && same(dC0, bytes(new File(mapC, "dense_keyframes.json.pre_loop"))), "backup unchanged");

        // ------------------------------------------------------------------ D. no accepted loops -> byte-identical, no backups
        File dd = fresh("noloop", workRoot, fixture, evidence);
        File mapD = new File(dd, "map"), outD = new File(dd, "loop_out"), worldD = worldLoopFor(dd);
        // derive a no-loop result fixture from the real output (logic test; not a new loop run)
        JSONObject nr = load(new File(outD, "maploop_result.json"));
        nr.put("accepted_loops", 0); nr.put("optimized", false); nr.put("corrected_rows", 0); nr.put("corrected_keyframes", 0); nr.put("loop_edges", 0);
        nr.put("loops", new JSONArray());
        AutoLoopCore.writeTextAtomic(new File(outD, "maploop_result.json"), nr.toString(2));
        byte[] mD0 = bytes(new File(mapD, "map.json")), dD0 = bytes(new File(mapD, "dense_keyframes.json"));
        AutoLoopCore.Outcome odOut = AutoLoopCore.applyResult(mapD, outD, worldD, false);
        check("D1 no-loop unchanged outcome", odOut.ok && odOut.unchanged && !odOut.applied && odOut.reason.equals("no_accepted_loops"), "ok=" + odOut.ok + " unchanged=" + odOut.unchanged + " reason=" + odOut.reason);
        check("D2 no-loop map/dense byte-identical", same(mD0, bytes(new File(mapD, "map.json"))) && same(dD0, bytes(new File(mapD, "dense_keyframes.json"))), "bytes unchanged");
        check("D3 no backups created", !new File(mapD, "map.json.pre_loop").exists() && !new File(mapD, "dense_keyframes.json.pre_loop").exists(), "no .pre_loop files");
        JSONObject wD = load(worldD), apD = load(new File(outD, "applied_map.json"));
        check("D4 no-loop records", !wD.optBoolean("applied") && !wD.optBoolean("available") && wD.optString("status").equals("no_loops") && apD.optBoolean("unchanged") && !apD.optBoolean("applied"),
                "world status=" + wD.optString("status") + " summary=" + wD.optString("summary"));

        // ------------------------------------------------------------------ summary
        StringBuilder sb = new StringBuilder();
        sb.append("v25-B AutoLoopCore host test\n");
        sb.append("fixture=").append(fixture.getAbsolutePath()).append("\n");
        sb.append("evidence=").append(evidence.getAbsolutePath()).append("\n");
        sb.append("PASS=").append(pass).append(" FAIL=").append(fail).append("\n\n");
        for (String l : lines) sb.append(l).append("\n");
        System.out.println(sb.toString());
        JSONObject res = new JSONObject();
        res.put("schema", "xunjing.autoloop.hosttest.v25");
        res.put("pass_count", pass); res.put("fail_count", fail);
        res.put("fixture", fixture.getAbsolutePath()); res.put("loop_evidence", evidence.getAbsolutePath());
        res.put("map_id", mapId);
        res.put("apply", new JSONObject().put("applied", oa.applied).put("loops", oa.loops).put("trajectory_updated", oa.trajectoryUpdated).put("map_keyframes_updated", oa.mapKeyframesUpdated).put("dense_keyframes_updated", oa.denseKeyframesUpdated).put("cost_before", oa.costBefore).put("cost_after", oa.costAfter).put("runtime_ms", oa.runtimeMs));
        res.put("map_json_sha256_before", mOrigSha); res.put("map_json_sha256_after", sha(new File(mapA, "map.json")));
        res.put("dense_keyframes_sha256_before", dOrigSha); res.put("dense_keyframes_sha256_after", sha(new File(mapA, "dense_keyframes.json")));
        res.put("rollback_after_map_write", new JSONObject().put("rollback", oc.rollback).put("restored", rollbackRestored));
        res.put("no_loop", new JSONObject().put("unchanged", odOut.unchanged).put("map_identical", same(mD0, bytes(new File(mapD, "map.json")))).put("backups_created", false));
        res.put("checks", new JSONArray(lines));
        res.put("fails", new JSONArray(fails));
        File outJson = new File(workRoot.getParentFile(), "host_test_result.json");
        AutoLoopCore.writeTextAtomic(outJson, res.toString(2));
        AutoLoopCore.writeTextAtomic(new File(workRoot.getParentFile(), "host_test.log"), sb.toString());
        if (fail > 0) System.exit(1);
    }
}
