package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Offline store for pure-monocular semantic maps:
 *   <external-files>/mono_maps/<map_id>/map.json
 * Schema: xunjing.mono_map.v1.  Every map embeds its own calibration (including
 * scaled K/D), scale note ("relative_unit"), device, stats, trajectory,
 * keyframes, map points, semantic points and semantic objects.  Loading a map
 * in the 3D viewer or reloading the most recent map needs no network/camera.
 */
public final class MonoMapStore {
    private static final String TAG = "MonoMapStore";
    public static final String SCHEMA = "xunjing.mono_map.v1";
    public static final String DIR_NAME = "mono_maps";

    public static final class Summary {
        public String id = "", name = "", createdAtIso = "", calibrationId = "";
        public long createdAtMs = 0, sizeBytes = 0;
        public int objectCount = 0, mapPointCount = 0, trajectoryCount = 0, frames = 0;
        public double durationS = 0;
        public String objectClasses = "";
        public JSONObject map; // full JSON (already parsed)
    }

    public static File mapsDir(Context ctx) {
        File base = ctx.getExternalFilesDir(null);
        if (base == null) base = ctx.getFilesDir();
        File d = new File(base, DIR_NAME);
        if (!d.exists()) d.mkdirs();
        return d;
    }

    public static File mapFile(Context ctx, String id) {
        return new File(new File(mapsDir(ctx), id), "map.json");
    }

    public static String newMapId(Context ctx) {
        final String base = "map_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        String id = base;
        int n = 2;
        while (new File(mapsDir(ctx), id).exists()) id = base + "_" + (n++);
        return id;
    }

    /** Writes a brand-new map (assigns id/created/updated if absent). Returns saved map JSON. */
    public static JSONObject saveNewMap(Context ctx, JSONObject map) throws Exception {
        final long now = System.currentTimeMillis();
        String id = map.optString("id", "");
        if (id.isEmpty() || new File(mapsDir(ctx), id).exists()) id = newMapId(ctx);
        map.put("id", id);
        if (!map.has("name") || map.optString("name").trim().isEmpty())
            map.put("name", "单目地图 " + new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date(now)));
        if (!map.has("created_utc_ms")) map.put("created_utc_ms", now);
        map.put("updated_utc_ms", now);
        if (!map.has("created_utc_iso")) map.put("created_utc_iso", StudioMetadata.isoUtc(map.optLong("created_utc_ms", now)));
        map.put("saved_utc_ms", now);
        map.put("saved_utc_iso", StudioMetadata.isoUtc(now));
        map.put("app_version", BuildConfig.VERSION_NAME);
        map.put("app_version_code", BuildConfig.VERSION_CODE);
        File dir = new File(mapsDir(ctx), id);
        if (!dir.exists()) dir.mkdirs();
        try { map.put("exports", writeExports(dir, map)); } catch (Throwable t) { Log.w(TAG, "exports: " + t); }
        writeJsonAtomic(new File(dir, "map.json"), map);
        JSONArray oa = map.optJSONArray("objects");
        Log.i(TAG, "MAP_SAVED id=" + id + " bytes=" + new File(dir, "map.json").length() + " objects=" + (oa == null ? 0 : oa.length()));
        return map;
    }

    /**
     * v3.0: export the FULL map point cloud as ASCII PLY (with class colours when available) and CSV.
     * Called automatically on map save and by the Spatial nav page "导出 PLY/CSV" action.
     */
    public static JSONObject writeExports(File dir, JSONObject map) throws Exception {
        if (!dir.exists()) dir.mkdirs();
        JSONArray pts = map.optJSONArray("map_points");
        int n = pts == null ? 0 : pts.length();
        StringBuilder csv = new StringBuilder("x,y,z,id,observations,created_frame,semantic_class_id,semantic_class,semantic_class_zh\n");
        StringBuilder ply = new StringBuilder();
        ply.append("ply\nformat ascii 1.0\ncomment xunjing.mono_map full point cloud (relative_unit unless spatial.scale valid)\n");
        ply.append("element vertex ").append(n).append("\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n");
        for (int i = 0; i < n; i++) {
            JSONObject p = pts.optJSONObject(i);
            if (p == null) continue;
            JSONArray xyz = p.optJSONArray("xyz");
            if (xyz == null || xyz.length() < 3) continue;
            double x = xyz.optDouble(0), y = xyz.optDouble(1), z = xyz.optDouble(2);
            int r = 255, g = 255, b = 255;
            JSONArray c = p.optJSONArray("color");
            if (c != null && c.length() >= 3) { r = c.optInt(0); g = c.optInt(1); b = c.optInt(2); }
            csv.append(x).append(',').append(y).append(',').append(z).append(',').append(p.optInt("id", -1)).append(',')
               .append(p.optInt("observations", 0)).append(',').append(p.optInt("created_frame", -1)).append(',')
               .append(p.optInt("semantic_class_id", -1)).append(',')
               .append(p.optString("semantic_class", "")).append(',').append(p.optString("semantic_class_zh", "")).append('\n');
            ply.append(String.format(Locale.US, "%.6f %.6f %.6f %d %d %d%n", x, y, z, r, g, b));
        }
        File pf = new File(dir, "map.ply"), cf = new File(dir, "map_points.csv");
        writeTextAtomic(pf, ply.toString());
        writeTextAtomic(cf, csv.toString());
        JSONObject ex = new JSONObject();
        ex.put("ply", pf.getName()); ex.put("ply_bytes", pf.length());
        ex.put("csv", cf.getName()); ex.put("csv_bytes", cf.length()); ex.put("points", n);
        Log.i(TAG, "EXPORTS dir=" + dir.getName() + " points=" + n + " ply=" + pf.length() + " csv=" + cf.length());
        return ex;
    }

    private static void writeTextAtomic(File f, String text) throws Exception {
        File tmp = new File(f.getParentFile(), f.getName() + ".tmp");
        FileOutputStream fos = new FileOutputStream(tmp);
        try { fos.write(text.getBytes(StandardCharsets.UTF_8)); fos.flush(); } finally { fos.close(); }
        if (f.exists() && !f.delete()) throw new IOException("cannot replace " + f);
        if (!tmp.renameTo(f)) throw new IOException("cannot rename " + tmp);
    }

    public static void writeJsonAtomic(File f, JSONObject o) throws Exception {
        if (f.getParentFile() != null && !f.getParentFile().exists()) f.getParentFile().mkdirs();
        File tmp = new File(f.getParentFile(), f.getName() + ".tmp");
        FileOutputStream fos = new FileOutputStream(tmp);
        try {
            fos.write((o.toString(2) + "\n").getBytes(StandardCharsets.UTF_8));
            fos.flush();
        } finally {
            fos.close();
        }
        if (f.exists() && !f.delete()) throw new IOException("cannot replace " + f);
        if (!tmp.renameTo(f)) throw new IOException("cannot rename " + tmp + " -> " + f);
    }

    public static JSONObject loadMap(Context ctx, String id) {
        if (id == null || id.isEmpty()) return null;
        File f = mapFile(ctx, id);
        if (!f.isFile()) return null;
        try {
            return new JSONObject(readText(f));
        } catch (Throwable t) {
            Log.w(TAG, "loadMap " + id + ": " + t);
            return null;
        }
    }

    public static String readText(File f) throws IOException {
        byte[] b = java.nio.file.Files.readAllBytes(f.toPath());
        return new String(b, StandardCharsets.UTF_8);
    }

    public static List<Summary> listMaps(Context ctx) {
        List<Summary> out = new ArrayList<>();
        File[] dirs = mapsDir(ctx).listFiles();
        if (dirs == null) return out;
        for (File d : dirs) {
            if (!d.isDirectory()) continue;
            File f = new File(d, "map.json");
            if (!f.isFile()) continue;
            try {
                JSONObject m = new JSONObject(readText(f));
                Summary s = summaryOf(m, d.getName(), f.length());
                out.add(s);
            } catch (Throwable t) {
                Log.w(TAG, "listMaps skip " + d.getName() + ": " + t);
            }
        }
        Collections.sort(out, new Comparator<Summary>() {
            @Override public int compare(Summary a, Summary b) { return Long.compare(b.createdAtMs, a.createdAtMs); }
        });
        return out;
    }

    public static Summary summaryOf(JSONObject m, String fallbackId, long sizeBytes) {
        Summary s = new Summary();
        s.map = m;
        s.id = m.optString("id", fallbackId);
        s.name = m.optString("name", s.id);
        s.createdAtMs = m.optLong("created_utc_ms", 0);
        s.createdAtIso = m.optString("created_utc_iso", StudioMetadata.isoUtc(s.createdAtMs));
        s.sizeBytes = sizeBytes;
        JSONObject stats = m.optJSONObject("stats");
        if (stats != null) {
            s.objectCount = stats.optInt("objects", 0);
            s.mapPointCount = stats.optInt("map_points", 0);
            s.trajectoryCount = stats.optInt("trajectory_poses", 0);
            s.frames = stats.optInt("frames_processed", 0);
            s.durationS = stats.optDouble("duration_s", 0);
        }
        JSONObject cal = m.optJSONObject("calibration");
        if (cal != null) s.calibrationId = cal.optString("calibration_id", cal.optString("profile_id", ""));
        JSONArray obj = m.optJSONArray("objects");
        if (obj != null) {
            java.util.LinkedHashSet<String> cls = new java.util.LinkedHashSet<>();
            for (int i = 0; i < obj.length(); i++) {
                JSONObject o = obj.optJSONObject(i);
                if (o != null) cls.add(o.optString("class_zh", o.optString("class_en", "?")));
            }
            StringBuilder sb = new StringBuilder();
            for (String c : cls) { if (sb.length() > 0) sb.append("、"); sb.append(c); }
            s.objectClasses = sb.toString();
        }
        return s;
    }

    public static Summary latestSummary(Context ctx) {
        List<Summary> l = listMaps(ctx);
        return l.isEmpty() ? null : l.get(0);
    }

    public static boolean deleteMap(Context ctx, String id) {
        File dir = new File(mapsDir(ctx), id);
        try {
            File canonicalBase = mapsDir(ctx).getCanonicalFile();
            if (!dir.getCanonicalFile().toPath().startsWith(canonicalBase.toPath())) return false;
            boolean ok = deleteRecursive(dir);
            Log.i(TAG, "MAP_DELETE id=" + id + " ok=" + ok);
            return ok;
        } catch (Throwable t) { Log.w(TAG, "deleteMap: " + t); return false; }
    }

    private static boolean deleteRecursive(File f) {
        if (f.isDirectory()) {
            File[] cs = f.listFiles();
            if (cs != null) for (File c : cs) deleteRecursive(c);
        }
        return f.delete();
    }

    public static boolean renameMap(Context ctx, String id, String newName) {
        try {
            JSONObject m = loadMap(ctx, id);
            if (m == null) return false;
            String nm = newName == null ? "" : newName.trim();
            if (nm.isEmpty()) return false;
            if (nm.length() > 60) nm = nm.substring(0, 60);
            m.put("name", nm);
            m.put("updated_utc_ms", System.currentTimeMillis());
            writeJsonAtomic(mapFile(ctx, id), m);
            Log.i(TAG, "MAP_RENAME id=" + id + " name=" + nm);
            return true;
        } catch (Throwable t) { Log.w(TAG, "renameMap: " + t); return false; }
    }
}
