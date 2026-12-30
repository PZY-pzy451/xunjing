package com.xunjing.slam;

import android.app.Activity;
import android.content.ClipData;
import android.content.Context;
import android.content.Intent;
import android.net.Uri;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.util.Locale;

/**
 * v24 Core export helpers shared by CoreActivity (and available to other slim pages).
 *
 * <p>Latest result bundle: the newest map under {@code mono_maps/} that has real
 * {@code keyframes/*.jpg} images; {@link DenseMapStore#exportBundle(Context, String)}
 * builds {@code dense_recon_bundle.zip} from it. Sharing uses the existing read-only
 * {@link XunjingFileProvider} and a system {@link Intent#ACTION_SEND} chooser with
 * per-Intent read permission + ClipData. No storage permission, no legacy private
 * MonoSLAM methods, no upload.</p>
 */
public final class CoreExporter {
    private static final String TAG = "CoreExporter";

    private CoreExporter() {}

    /** Newest map with keyframes (the only candidates that can form a useful bundle). */
    public static final class LatestMap {
        public String dirId = "";       // on-disk directory under mono_maps/ (passed to exportBundle)
        public String id = "";          // map.json "id" (normally == dirId)
        public String name = "";
        public String createdAtIso = "";
        public long createdAtMs = 0L;
        public int keyframes = 0;       // real keyframes/*.jpg count
        public int denseKeyframeRecords = 0; // dense_keyframes.json frames count
        public int mapPoints = 0;
        public File dir;
        public File mapFile;
    }

    /**
     * Scans mono_maps/ on disk (pure file I/O; call from a background thread) and returns
     * the newest map that has at least one real keyframe JPG. Ordering: map.json
     * created_utc_ms, fallback map.json mtime. Ties: directory name.
     */
    public static LatestMap findLatestMapWithKeyframes(Context ctx) {
        if (ctx == null) return null;
        File root;
        try {
            root = MonoMapStore.mapsDir(ctx.getApplicationContext());
        } catch (Throwable t) {
            Log.w(TAG, "mapsDir: " + t);
            return null;
        }
        File[] dirs = root.listFiles();
        if (dirs == null) return null;
        LatestMap best = null;
        long bestStamp = Long.MIN_VALUE;
        for (File d : dirs) {
            if (d == null || !d.isDirectory()) continue;
            try {
                File mf = new File(d, "map.json");
                File kfd = new File(d, "keyframes");
                if (!mf.isFile() || !kfd.isDirectory()) continue;
                int jpg = countJpgs(kfd);
                if (jpg <= 0) continue;
                JSONObject m = new JSONObject(MonoMapStore.readText(mf));
                LatestMap c = new LatestMap();
                c.dir = d;
                c.mapFile = mf;
                c.dirId = d.getName();
                c.id = m.optString("id", c.dirId);
                c.name = m.optString("name", c.id);
                c.createdAtMs = m.optLong("created_utc_ms", 0L);
                if (c.createdAtMs <= 0L) c.createdAtMs = mf.lastModified();
                c.createdAtIso = m.optString("created_utc_iso", "");
                c.keyframes = jpg;
                JSONObject stats = m.optJSONObject("stats");
                if (stats != null) c.mapPoints = stats.optInt("map_points", 0);
                JSONArray mp = m.optJSONArray("map_points");
                if (c.mapPoints <= 0 && mp != null) c.mapPoints = mp.length();
                c.denseKeyframeRecords = countDenseRecords(new File(d, "dense_keyframes.json"));
                if (best == null || c.createdAtMs > bestStamp
                        || (c.createdAtMs == bestStamp && c.dirId.compareTo(best.dirId) > 0)) {
                    best = c;
                    bestStamp = c.createdAtMs;
                }
            } catch (Throwable t) {
                Log.w(TAG, "skip map dir " + d.getName() + ": " + t);
            }
        }
        return best;
    }

    /** Total map directories containing map.json (no keyframes requirement). */
    public static int countMaps(Context ctx) {
        if (ctx == null) return 0;
        try {
            File[] dirs = MonoMapStore.mapsDir(ctx.getApplicationContext()).listFiles();
            if (dirs == null) return 0;
            int n = 0;
            for (File d : dirs) {
                if (d != null && d.isDirectory() && new File(d, "map.json").isFile()) n++;
            }
            return n;
        } catch (Throwable t) {
            Log.w(TAG, "countMaps: " + t);
            return 0;
        }
    }

    private static int countJpgs(File dir) {
        File[] fs = dir == null ? null : dir.listFiles();
        if (fs == null) return 0;
        int n = 0;
        for (File f : fs) {
            if (f == null || !f.isFile()) continue;
            String name = f.getName().toLowerCase(Locale.US);
            if (name.endsWith(".jpg") || name.endsWith(".jpeg")) n++;
        }
        return n;
    }

    private static int countDenseRecords(File f) {
        if (f == null || !f.isFile()) return 0;
        try {
            JSONObject o = new JSONObject(MonoMapStore.readText(f));
            JSONArray a = o.optJSONArray("frames");
            if (a != null) return a.length();
            return o.optInt("keyframe_count", 0);
        } catch (Throwable t) {
            Log.w(TAG, "read dense_keyframes: " + t);
            return 0;
        }
    }

    public static String fmtBytes(long bytes) {
        if (bytes < 1024) return bytes + " B";
        if (bytes < 1024L * 1024L) return String.format(Locale.US, "%.1f KB", bytes / 1024.0);
        return String.format(Locale.US, "%.2f MB", bytes / (1024.0 * 1024.0));
    }

    /**
     * Opens the system share chooser for a ZIP through {@link XunjingFileProvider}
     * (ACTION_SEND, application/zip, read grant + ClipData). Must be called on the UI
     * thread; returns false when the chooser could not be launched.
     */
    public static boolean shareZip(Activity a, File zip, String subject, String chooserTitle, String extraText) {
        if (a == null || zip == null || !zip.isFile() || zip.length() <= 0L) return false;
        try {
            Uri uri = XunjingFileProvider.uriForFile(a, zip);
            Intent send = new Intent(Intent.ACTION_SEND);
            send.setType("application/zip");
            send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, subject == null ? zip.getName() : subject);
            if (extraText != null && !extraText.isEmpty()) send.putExtra(Intent.EXTRA_TEXT, extraText);
            send.setClipData(ClipData.newUri(a.getContentResolver(),
                    subject == null ? "寻径结果包" : subject, uri));
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Intent chooser = Intent.createChooser(send, chooserTitle == null ? "分享 ZIP" : chooserTitle);
            a.startActivity(chooser);
            Log.i(TAG, "SHARE_CHOOSER file=" + zip.getName() + " bytes=" + zip.length()
                    + " uri=" + uri + " subject=" + subject);
            try { AppLog.event("CORE", "share chooser opened file=" + zip.getName()
                    + " bytes=" + zip.length() + " uri=" + uri); } catch (Throwable ignored) {}
            return true;
        } catch (Throwable t) {
            Log.e(TAG, "shareZip failed: " + t);
            try { AppLog.event("CORE", "share chooser failed file=" + zip.getName() + " " + t); } catch (Throwable ignored) {}
            return false;
        }
    }
}
