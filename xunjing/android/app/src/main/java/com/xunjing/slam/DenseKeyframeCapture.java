package com.xunjing.slam;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * v4.0 dense-reconstruction keyframe capture (live Camera2 + EuRoC replay).
 *
 * During tracking frames it stages REAL frames as JPEG into cacheDir/dense_capture/keyframes and
 * records {frame, timestamp, Rwc, twc, K, D, width, height, calib_id, image, source}.  When the map
 * is saved, {@link #finalizeToMap} moves the real keyframes + dense_keyframes.json into
 * external-files/mono_maps/<mapid>/ so they survive force-stop/reopen.  No placeholder images.
 *
 * Replay frames are copied byte-for-byte from the real EuRoC JPEG files handed to the VO pipeline.
 * Live frames are encoded from the Camera2 YUV frame (I420→NV21 colour JPEG when available, else
 * grayscale Y JPEG) on the capture IO thread (never the VO thread).  Files/records live outside
 * the sparse v3 map and are only used by the Dense (v4) host-reconstruction export flow.
 */
public final class DenseKeyframeCapture {
    private static final String TAG = "DenseCapture";
    public static final int STRIDE_REPLAY = 3;   // 120 frames -> ~36-38 real keyframes
    public static final int STRIDE_LIVE = 6;
    public static final int MAX_PENDING = 10;  // v29: 6→10 to absorb high-res (1280×960) keyframe JPEG IO bursts
    private static final AtomicInteger skipped = new AtomicInteger(0);
    private static final Object LOCK = new Object();
    private static final ExecutorService IO = Executors.newSingleThreadExecutor();
    private static boolean active = false;
    private static String source = "";
    private static File stagingDir;
    private static JSONArray records = new JSONArray();
    private static final AtomicInteger pending = new AtomicInteger(0);
    private static final AtomicInteger written = new AtomicInteger(0);
    private static final AtomicInteger failed = new AtomicInteger(0);
    private static int seq = 0;

    private DenseKeyframeCapture() {}

    public static void begin(Context ctx, String src) {
        synchronized (LOCK) {
            active = true; source = src == null ? "live" : src;
            stagingDir = new File(ctx.getCacheDir(), "dense_capture");
            deleteTree(stagingDir);
            new File(stagingDir, "keyframes").mkdirs();
            records = new JSONArray();
            seq = 0; pending.set(0); written.set(0); failed.set(0); skipped.set(0);
        }
        Log.i(TAG, "DENSE_CAPTURE_BEGIN source=" + source + " stride=" + ("replay".equals(source) ? STRIDE_REPLAY : STRIDE_LIVE) + " staging=" + stagingDir);
    }

    public static boolean isActive() { synchronized (LOCK) { return active; } }
    public static int pendingCount() { synchronized (LOCK) { return records.length(); } }
    public static int writtenCount() { return written.get(); }
    public static int failedCount() { return failed.get(); }
    public static int skippedCount() { return skipped.get(); }
    /** v25.1 online loop: in-flight keyframe JPEG IO count (wait for it before taking a snapshot). */
    public static int inFlightCount() { return pending.get(); }
    /** v25.1 online loop: current staging dir (read-only use; copies images for a loop snapshot). */
    public static File stagingDirForLoop() { synchronized (LOCK) { return stagingDir; } }
    /**
     * v25.1 online loop: deep copy of staged keyframe records after waiting (bounded) for pending
     * image IO to drain. Does NOT mutate records/staging; safe to pass to a snapshot map.
     */
    public static JSONArray snapshotFramesForLoop(long waitMs) {
        long t0 = System.currentTimeMillis();
        while (pending.get() > 0 && System.currentTimeMillis() - t0 < waitMs) {
            try { Thread.sleep(40); } catch (InterruptedException ignored) { break; }
        }
        synchronized (LOCK) {
            try { return new JSONArray(records.toString()); } catch (Throwable t) { return new JSONArray(); }
        }
    }
    /**
     * v25.1 online loop: write corrected Rwc/twc from a snapshot dense_keyframes.json (same frame
     * numbers) back into the staged records so the eventual saved dense keyframes use the loop-
     * corrected poses. Other record fields untouched. Returns number of records updated.
     */
    public static int applyPoseCorrectionsFromDense(JSONObject dense) {
        if (dense == null) return 0;
        JSONArray fs = dense.optJSONArray("frames");
        if (fs == null) return 0;
        java.util.HashMap<Integer, JSONObject> byFrame = new java.util.HashMap<>();
        for (int i = 0; i < fs.length(); i++) {
            JSONObject o = fs.optJSONObject(i);
            if (o != null) byFrame.put(o.optInt("frame", -1), o);
        }
        int n = 0;
        synchronized (LOCK) {
            for (int i = 0; i < records.length(); i++) {
                JSONObject rec = records.optJSONObject(i);
                if (rec == null) continue;
                JSONObject c = byFrame.get(rec.optInt("frame", -2));
                if (c == null) continue;
                JSONArray r = c.optJSONArray("Rwc"), t = c.optJSONArray("twc");
                if (r == null || t == null || r.length() != 9 || t.length() != 3) continue;
                try {
                    rec.put("Rwc", new JSONArray(r.toString()));
                    rec.put("twc", new JSONArray(t.toString()));
                    n++;
                } catch (Throwable ignored) {}
            }
        }
        return n;
    }

    /** Called from the VO frame thread (never blocks on JPEG encode/copy — IO is on capture executor). */
    public static void capture(Context ctx, boolean replay, int frameIndex, long tsNs, float[] rwc, float[] twc,
                               byte[] gray, byte[] i420, int w, int h,
                               double fx, double fy, double cx, double cy, double[] dist, String calibId, String replayFilePath) {
        if (rwc == null || twc == null || w <= 0 || h <= 0) return;
        if (!isActive()) begin(ctx, replay ? "replay" : "live");
        // v21: IO backpressure on the VO thread (before any clone/encode) — bounded queue; skipped captures are counted.
        if (pending.get() >= MAX_PENDING) {
            int sk = skipped.incrementAndGet();
            if (sk == 1 || sk % 25 == 0) Log.i(TAG, "DENSE_KF_BACKPRESSURE skip source=" + (replay ? "replay" : "live") + " frame=" + frameIndex + " pending=" + pending.get() + " skipped=" + sk);
            return;
        }
        final int idx;
        synchronized (LOCK) { idx = seq++; }
        final String fileName = String.format(Locale.US, "frame_%04d.jpg", Math.max(0, frameIndex));
        final JSONObject rec = new JSONObject();
        try {
            rec.put("seq", idx);
            rec.put("frame", frameIndex);
            rec.put("timestamp_ns", tsNs);
            rec.put("ts_ns", tsNs);
            rec.put("utc_ms", System.currentTimeMillis());
            rec.put("source", replay ? "euroc_replay" : "live_camera");
            rec.put("colour_input", replay ? "euroc_source" : (i420 != null ? "i420_yuv_colour" : "gray_fallback"));
            rec.put("image_rel", "keyframes/" + fileName);
            rec.put("image", "keyframes/" + fileName);
            rec.put("width", w); rec.put("height", h);
            rec.put("calib_id", calibId == null ? "" : calibId);
            rec.put("Rwc", new JSONArray()); rec.put("twc", new JSONArray());
            for (float v : rwc) rec.getJSONArray("Rwc").put(round6(v));
            for (float v : twc) rec.getJSONArray("twc").put(round6(v));
            JSONArray K = new JSONArray();
            K.put(new JSONArray().put(round6(fx)).put(0).put(round6(cx)));
            K.put(new JSONArray().put(0).put(round6(fy)).put(round6(cy)));
            K.put(new JSONArray().put(0).put(0).put(1));
            rec.put("K", K);
            rec.put("K_row_major", new JSONArray().put(round6(fx)).put(0).put(round6(cx)).put(0).put(round6(fy)).put(round6(cy)).put(0).put(0).put(1));
            JSONArray D = new JSONArray(); for (double v : (dist == null ? new double[0] : dist)) D.put(round6(v));
            rec.put("D", D);
            rec.put("depth_status", "dense depth/reconstruction produced on host (task25/26); App v4 captures keyframes+poses+K/D only");
            rec.put("camera_model", "pinhole + EuRoC/Mi8SE D; world = VO initial frame; scale=relative_unit");
            rec.put("convention", "p_world = Rwc * p_cam + twc (row-major 3x3 / 3)");
        } catch (Throwable t) { Log.w(TAG, "rec: " + t); }
        synchronized (LOCK) { records.put(rec); pending.incrementAndGet(); }
        final byte[] grayCopy = (!replay && i420 == null && gray != null) ? gray.clone() : null;
        final byte[] i420Copy = (!replay && i420 != null) ? i420.clone() : null;
        final String replayCopy = replay ? replayFilePath : null;
        final String srcName = source;
        IO.execute(new Runnable() {
            @Override public void run() {
                try {
                    File kf = new File(stagingDir, "keyframes"); kf.mkdirs();
                    File out = new File(kf, fileName);
                    if (replay) {
                        byte[] jpg = null;
                        if (replayCopy != null) { File f = new File(replayCopy); if (f.isFile() && f.length() > 0) jpg = readAll(new FileInputStream(f)); }
                        if (jpg == null || jpg.length == 0) {
                            try (InputStream in = ctx.getAssets().open(String.format(Locale.US, "mono/replay_euroc_mh01/frame_%03d.jpg", Math.max(0, frameIndex)))) { jpg = readAll(in); }
                        }
                        if (jpg == null || jpg.length == 0) throw new IllegalStateException("no real EuRoC JPEG for frame " + frameIndex);
                        writeAll(out, jpg);
                    } else {
                        byte[] jpg = null;
                        if (i420Copy != null && i420Copy.length >= w * h * 3 / 2) {
                            byte[] nv21 = new byte[w * h * 3 / 2];
                            System.arraycopy(i420Copy, 0, nv21, 0, w * h);
                            int uv = w * h;
                            for (int i = 0; i < w * h / 4; i++) { nv21[uv + i * 2] = i420Copy[uv + w * h / 4 + i]; nv21[uv + i * 2 + 1] = i420Copy[uv + i]; }
                            ByteArrayOutputStream bos = new ByteArrayOutputStream();
                            YuvImage yi = new YuvImage(nv21, ImageFormat.NV21, w, h, null);
                            yi.compressToJpeg(new Rect(0, 0, w, h), 90, bos);   // v29 live JPEG quality 86→90
                            jpg = bos.toByteArray();
                        } else if (grayCopy != null) {
                            Bitmap b = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888);
                            int[] px = new int[w * h];
                            for (int i = 0; i < px.length; i++) { int v = grayCopy[i] & 255; px[i] = 0xFF000000 | (v << 16) | (v << 8) | v; }
                            b.setPixels(px, 0, w, 0, 0, w, h);
                            ByteArrayOutputStream bos = new ByteArrayOutputStream();
                            b.compress(Bitmap.CompressFormat.JPEG, 90, bos);    // v29 live gray fallback quality 86→90
                            b.recycle(); jpg = bos.toByteArray();
                        }
                        if (jpg == null || jpg.length == 0) throw new IllegalStateException("empty live keyframe JPEG");
                        writeAll(out, jpg);
                    }
                    written.incrementAndGet();
                    Log.i(TAG, "DENSE_KF source=" + srcName + " frame=" + frameIndex + " ts=" + tsNs + " file=" + out.getName() + " bytes=" + out.length() + " written=" + written.get() + " pending=" + pending.get());
                } catch (Throwable t) {
                    failed.incrementAndGet();
                    Log.e(TAG, "DENSE_KF_FAIL source=" + srcName + " frame=" + frameIndex + " err=" + t);
                } finally { pending.decrementAndGet(); }
            }
        });
    }

    /** Commit staged keyframes + dense_keyframes.json into mono_maps/<mapId>/ after the map is saved. */
    public static int finalizeToMap(Context ctx, String mapId) {
        if (mapId == null || mapId.isEmpty()) return 0;
        long t0 = System.currentTimeMillis();
        // v21: wait up to 22s for pending keyframe IO to drain (was 8s) so post-capture dense actually gets images.
        while (pending.get() > 0 && System.currentTimeMillis() - t0 < 22000) { try { Thread.sleep(40); } catch (InterruptedException ignored) { break; } }
        final int pendingLeft = pending.get();
        if (pendingLeft > 0) Log.w(TAG, "DENSE_KF_FINALIZE_PENDING pending=" + pendingLeft + " waited_ms=" + (System.currentTimeMillis() - t0));
        synchronized (LOCK) {
            if (!active || stagingDir == null || !stagingDir.isDirectory() || records.length() == 0) {
                Log.w(TAG, "DENSE_KF_FINALIZE_EMPTY map=" + mapId + " active=" + active + " records=" + records.length() + " pending=" + pendingLeft + " written=" + written.get() + " skipped=" + skipped.get());
                AppLog.event("KEYFRAME", "finalize_empty map=" + mapId + " active=" + active + " records=" + records.length() + " pending=" + pendingLeft + " skipped=" + skipped.get());
                return 0;
            }
            try {
                File mapDir = new File(MonoMapStore.mapsDir(ctx), mapId);
                File dstKf = new File(mapDir, "keyframes"); dstKf.mkdirs();
                File srcKf = new File(stagingDir, "keyframes");
                int copied = 0;
                File[] fs = srcKf.listFiles();
                if (fs != null) for (File f : fs) {
                    if (!f.isFile() || !f.getName().endsWith(".jpg")) continue;
                    FileInputStream in = new FileInputStream(f); FileOutputStream out = new FileOutputStream(new File(dstKf, f.getName()));
                    try { byte[] b = new byte[65536]; int n; while ((n = in.read(b)) > 0) out.write(b, 0, n); } finally { try { in.close(); } catch (Throwable ignored) {} try { out.close(); } catch (Throwable ignored) {} }
                    copied++;
                }
                JSONObject meta = new JSONObject();
                meta.put("schema", "xunjing.dense_keyframes.v1");
                meta.put("map_id", mapId);
                meta.put("source", source);
                meta.put("calib_id", records.optJSONObject(0) == null ? "" : records.optJSONObject(0).optString("calib_id", ""));
                meta.put("frames", records);
                meta.put("keyframe_count", records.length());
                meta.put("images_written", copied);
                meta.put("images_failed", failed.get());
                meta.put("capture_stride", "replay".equals(source) ? STRIDE_REPLAY : STRIDE_LIVE);
                meta.put("capture_skipped_backpressure", skipped.get());
                meta.put("pending_left_at_finalize", pendingLeft);
                meta.put("note", "Real frames captured from Camera2/EuRoC replay through the VO pipeline. Images under keyframes/, poses Rwc/twc in VO relative_unit world. Host dense reconstruction (task25 depth + task26 TSDF/Marching Cubes) consumes dense_keyframes.json; App v4 does NOT generate dense meshes on-device.");
                MonoMapStore.writeJsonAtomic(new File(mapDir, "dense_keyframes.json"), meta);
                JSONObject cm = new JSONObject();
                cm.put("schema", "xunjing.dense_capture_meta.v1"); cm.put("map_id", mapId); cm.put("source", source);
                cm.put("keyframes", records.length()); cm.put("images_written", copied); cm.put("images_failed", failed.get());
                cm.put("stride", "replay".equals(source) ? STRIDE_REPLAY : STRIDE_LIVE);
                cm.put("skipped_backpressure", skipped.get());
                cm.put("pending_left_at_finalize", pendingLeft);
                cm.put("saved_utc_ms", System.currentTimeMillis());
                MonoMapStore.writeJsonAtomic(new File(mapDir, "dense_capture_meta.json"), cm);
                Log.i(TAG, "DENSE_KF_SAVED map=" + mapId + " keyframes=" + records.length() + " images_moved=" + copied + " failed=" + failed.get() + " skipped=" + skipped.get() + " pending_left=" + pendingLeft + " waited_ms=" + (System.currentTimeMillis() - t0) + " dir=" + dstKf.getAbsolutePath());
                AppLog.event("KEYFRAME", "saved map=" + mapId + " keyframes=" + records.length() + " images_moved=" + copied + " failed=" + failed.get() + " skipped=" + skipped.get() + " pending_left=" + pendingLeft);
                if (copied == 0) { Log.w(TAG, "DENSE_KF_EMPTY_IMAGES map=" + mapId + " records=" + records.length() + " images_moved=0"); AppLog.event("KEYFRAME", "empty_images map=" + mapId + " records=" + records.length() + " images_moved=0"); }
                deleteTree(stagingDir); active = false; stagingDir = null; records = new JSONArray();
                return copied;
            } catch (Throwable t) { Log.e(TAG, "DENSE_KF_FINALIZE_FAIL map=" + mapId, t); return 0; }
        }
    }

    public static JSONObject readKeyframes(Context ctx, String mapId) {
        try {
            File f = new File(new File(MonoMapStore.mapsDir(ctx), mapId), "dense_keyframes.json");
            if (!f.isFile()) return null;
            return new JSONObject(MonoMapStore.readText(f));
        } catch (Throwable t) { return null; }
    }

    private static byte[] readAll(InputStream in) throws Exception {
        try (InputStream i = in) { ByteArrayOutputStream bos = new ByteArrayOutputStream(); byte[] b = new byte[65536]; int n; while ((n = i.read(b)) > 0) bos.write(b, 0, n); return bos.toByteArray(); }
    }
    private static void writeAll(File f, byte[] data) throws Exception { try (OutputStream o = new FileOutputStream(f)) { o.write(data); } }
    private static double round6(double v) { return Math.round(v * 1e6) / 1e6; }
    static void deleteTree(File f) { if (f == null || !f.exists()) return; if (f.isDirectory()) { File[] cs = f.listFiles(); if (cs != null) for (File c : cs) deleteTree(c); } f.delete(); }
}
