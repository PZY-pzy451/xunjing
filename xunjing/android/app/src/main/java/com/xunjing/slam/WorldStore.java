package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/**
 * v22 unified World index (zero-copy over existing mono_maps / dense_maps).
 *
 * <pre>
 * &lt;external-files&gt;/worlds/&lt;world_id&gt;/
 *   world.json           unified index / layer state
 *   annotations.json     user goals + notes (the only new user-authored data)
 *   people_tracks.json   dynamic person observations (never used for navigation)
 *   loop.json            optional offline loop-closure DEMO summary
 *   nav.json             optional nav layer pointer (DEMO only here)
 * </pre>
 *
 * Old mono_maps and dense_maps directories are never moved or rewritten.  A World only stores
 * references to them.  If a sparse map is updated after its dense mesh was generated, the dense
 * layer is marked stale (and never silently reused).
 */
public final class WorldStore {
    private static final String TAG = "WorldStore";
    public static final String SCHEMA = "xunjing.world.v1";
    public static final String DIR = "worlds";
    public static final String WORLD_JSON = "world.json";
    public static final String ANNOTATIONS_JSON = "annotations.json";
    public static final String PEOPLE_JSON = "people_tracks.json";
    public static final String LOOP_JSON = "loop.json";
    public static final String NAV_JSON = "nav.json";
    // v25: true 3D semantic map layer (multi-view lifted; separate from legacy 2D `semantics`)
    public static final String SEMANTIC_MAP_JSON = "semantic_map.json";
    public static final String SEMANTIC_VERTICES_BIN = "semantic_vertices.bin";

    public static final String DEMO_BUILTIN = "demo_builtin_dense";
    public static final String DEMO_NEARFIELD = "demo_nearfield";
    public static final String DEMO_LOOP = "demo_loop_host600";
    public static final String NAV_DEMO_ASSET = "dense_nav_nearfield/nearfield_scene_safe_subarea.json";

    private static final Object LOCK = new Object();
    private static final List<JSONObject> PENDING_PEOPLE = new ArrayList<JSONObject>();
    private static int annSeq = 0;

    private WorldStore() {}

    // =====================================================================================
    // Paths / basic IO
    // =====================================================================================

    public static File baseDir(Context ctx) {
        File base = ctx.getExternalFilesDir(null);
        if (base == null) base = ctx.getFilesDir();
        return base;
    }

    public static File worldsRoot(Context ctx) { return new File(baseDir(ctx), DIR); }

    public static File worldDir(Context ctx, String id) { return worldDirForRoot(worldsRoot(ctx), id); }

    static File worldDirForRoot(File worldsRoot, String id) {
        if (id == null) return null;
        String s = id.trim();
        if (s.isEmpty() || s.equals(".") || s.equals("..") || s.contains("/") || s.contains("\\")) return null;
        return new File(worldsRoot, s);
    }

    public static JSONObject loadWorld(Context ctx, String id) {
        File d = worldDir(ctx, id);
        if (d == null) return null;
        return readJson(new File(d, WORLD_JSON));
    }

    // =====================================================================================
    // v25: 3D semantic map sidecar (worlds/<world_id>/semantic_map.json + semantic_vertices.bin)
    // =====================================================================================
    public static File semanticMapFile(Context ctx, String worldId) {
        File d = worldDir(ctx, worldId);
        return d == null ? null : new File(d, SEMANTIC_MAP_JSON);
    }

    public static File semanticVerticesFile(Context ctx, String worldId) {
        File d = worldDir(ctx, worldId);
        return d == null ? null : new File(d, SEMANTIC_VERTICES_BIN);
    }

    /** Full semantic_map.json (points/objects/params). Call from background thread. */
    public static JSONObject loadSemanticMap(Context ctx, String worldId) {
        File f = semanticMapFile(ctx, worldId);
        if (f == null || !f.isFile()) return null;
        return readJson(f);
    }

    /** Compact layer summary stored in world.json under layers.semantic_map. */
    private static JSONObject semanticLayerFromJson(JSONObject sm) {
        if (sm == null) return null;
        try {
            String schema = sm.optString("schema", "");
            if (!schema.startsWith("xunjing.world.semantic_map")) return null;
            JSONObject model = sm.optJSONObject("model");
            JSONObject cov = sm.optJSONObject("coverage");
            JSONArray objs = sm.optJSONArray("objects");
            JSONArray classes = sm.optJSONArray("classes");
            JSONObject l = new JSONObject();
            l.put("status", "ready"); l.put("available", true);
            l.put("model_id", model == null ? "" : model.optString("id", ""));
            l.put("model_name", model == null ? "" : model.optString("name", ""));
            l.put("domain", model == null ? "" : model.optString("domain", ""));
            l.put("quality", model == null ? "" : model.optString("quality", ""));
            if (model != null && model.has("miou_target24")) l.put("miou_target24", model.optDouble("miou_target24", 0));
            if (model != null && model.has("miou_target")) l.put("miou_target", model.optDouble("miou_target", 0));
            l.put("classes", classes == null ? 0 : classes.length());
            l.put("objects", objs == null ? 0 : objs.length());
            int cand = cov == null ? sm.optInt("candidates", 0) : cov.optInt("candidates", 0);
            int known = cov == null ? 0 : cov.optInt("known", 0);
            l.put("points", cand); l.put("known", known);
            l.put("unknown", cov == null ? 0 : cov.optInt("unknown", 0));
            l.put("known_pct", cov == null ? 0.0 : cov.optDouble("known_pct", 0.0));
            l.put("unknown_pct", cov == null ? 0.0 : cov.optDouble("unknown_pct", 0.0));
            l.put("generated_ms", sm.optLong("generated_ms", 0));
            l.put("generated_iso", sm.optString("generated_iso", ""));
            l.put("map_id", sm.optString("map_id", ""));
            l.put("semantic_map_file", "worlds/" + sm.optString("world_id", "") + "/" + SEMANTIC_MAP_JSON);
            l.put("vertices_file", SEMANTIC_VERTICES_BIN);
            l.put("note", "3D语义层（多视投影+z-buffer可见性+投票/对象）；与旧 semantics(2D对象计数) 分离；非导航/安全依据");
            return l;
        } catch (Throwable t) {
            Log.w(TAG, "semanticLayerFromJson: " + t);
            return null;
        }
    }

    /** Re-read semantic_map.json and update layers.semantic_map in world.json. Returns the layer. */
    public static JSONObject refreshSemanticLayer(Context ctx, String worldId) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null) return null;
            JSONObject w = readJson(new File(wd, WORLD_JSON));
            if (w == null) return null;
            JSONObject layer = semanticLayerFromJson(readJson(new File(wd, SEMANTIC_MAP_JSON)));
            if (layer == null) layer = new JSONObject().put("available", false).put("status", "unavailable").put("reason", "no_semantic_map");
            layers(w).put("semantic_map", layer);
            long now = System.currentTimeMillis();
            w.put("updated_ms", now); w.put("updated_iso", iso(now));
            writeJson(new File(wd, WORLD_JSON), w);
            return layer;
        } catch (Throwable t) {
            Log.w(TAG, "refreshSemanticLayer " + worldId + ": " + t);
            return null;
        }
    }

    /** Delete the semantic map sidecars and mark the layer unavailable (legacy semantics untouched). */
    public static boolean deleteSemanticMap(Context ctx, String worldId) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null) return false;
            File sm = new File(wd, SEMANTIC_MAP_JSON); if (sm.isFile()) sm.delete();
            File vb = new File(wd, SEMANTIC_VERTICES_BIN); if (vb.isFile()) vb.delete();
            JSONObject w = readJson(new File(wd, WORLD_JSON));
            if (w != null) {
                layers(w).put("semantic_map", new JSONObject().put("available", false).put("status", "unavailable").put("reason", "deleted"));
                writeJson(new File(wd, WORLD_JSON), w);
            }
            Log.i(TAG, "SEMANTIC_MAP deleted world=" + worldId);
            return true;
        } catch (Throwable t) {
            Log.w(TAG, "deleteSemanticMap " + worldId + ": " + t);
            return false;
        }
    }

    public static JSONObject reloadWorld(Context ctx, String id) {
        sync(ctx);
        return loadWorld(ctx, id);
    }

    public static JSONObject readJson(File f) {
        if (f == null || !f.isFile()) return null;
        try {
            return new JSONObject(new String(java.nio.file.Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
        } catch (Throwable t) {
            Log.w(TAG, "readJson " + f.getName() + ": " + t);
            return null;
        }
    }

    private static void writeJson(File f, JSONObject o) throws Exception {
        MonoMapStore.writeJsonAtomic(f, o);
    }

    private static JSONObject layers(JSONObject w) {
        JSONObject l = w.optJSONObject("layers");
        if (l == null) { l = new JSONObject(); try { w.put("layers", l); } catch (Throwable ignored) {} }
        return l;
    }

    private static JSONObject layer(JSONObject w, String name) {
        JSONObject l = layers(w);
        JSONObject x = l.optJSONObject(name);
        if (x == null) { x = new JSONObject(); try { l.put(name, x); } catch (Throwable ignored) {} }
        return x;
    }

    private static JSONObject newLayer(String status) {
        JSONObject o = new JSONObject();
        try { o.put("status", status); } catch (Throwable ignored) {}
        return o;
    }

    public static String iso(long ms) {
        try { return new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).format(new Date(ms)); }
        catch (Throwable t) { return ""; }
    }

    public static long parseIsoMs(String s) {
        if (s == null) return 0L;
        String v = s.trim();
        if (v.isEmpty()) return 0L;
        try { return Instant.parse(v).toEpochMilli(); } catch (Throwable ignored) {}
        try {
            if (v.length() >= 10) return Instant.parse(v.substring(0, 10) + "T" + (v.length() >= 19 ? v.substring(11, 19) : "00:00:00") + "Z").toEpochMilli();
        } catch (Throwable ignored) {}
        return 0L;
    }

    public static String fmtTime(long ms) {
        if (ms <= 0) return "—";
        return new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date(ms));
    }

    // =====================================================================================
    // Scan helpers
    // =====================================================================================

    static final class MapScan {
        String id = "", name = "", calId = "";
        long savedMs = 0, updatedMs = 0, createdMs = 0;
        int keyframes = 0, points = 0, trajectory = 0, objects = 0;
        long mapFileMs = 0;
    }

    static final class DenseScan {
        String id = "", rawId = "", name = "", sourceMapId = "", generatedUtc = "";
        boolean builtin = false, ondevice = false;
        long generatedMs = 0;
        int vertices = 0, triangles = 0, points = 0, keyframes = 0;
        JSONObject meta;
    }

    private static MapScan readMonoScan(File d) {
        File f = new File(d, "map.json");
        JSONObject m = readJson(f);
        if (m == null) return null;
        MapScan s = new MapScan();
        s.id = m.optString("id", d.getName());
        s.name = m.optString("name", s.id);
        s.createdMs = m.optLong("created_utc_ms", f.lastModified());
        s.savedMs = m.optLong("saved_utc_ms", m.optLong("updated_utc_ms", f.lastModified()));
        s.updatedMs = m.optLong("updated_utc_ms", s.savedMs);
        s.mapFileMs = f.lastModified();
        JSONArray tr = m.optJSONArray("trajectory");
        JSONArray kf = m.optJSONArray("keyframes");
        JSONArray pts = m.optJSONArray("map_points");
        JSONArray objs = m.optJSONArray("objects");
        JSONObject st = m.optJSONObject("stats");
        s.trajectory = tr == null ? 0 : tr.length();
        s.points = pts == null ? 0 : pts.length();
        s.keyframes = kf == null ? 0 : kf.length();
        if (s.points == 0 && st != null) s.points = st.optInt("map_points_saved", st.optInt("map_points", 0));
        if (s.trajectory == 0 && st != null) s.trajectory = st.optInt("trajectory_poses", 0);
        s.objects = objs == null ? 0 : objs.length();
        if (s.objects == 0 && st != null) s.objects = st.optInt("objects", 0);
        JSONObject cal = m.optJSONObject("calibration");
        if (cal != null) s.calId = cal.optString("calibration_id", cal.optString("profile_id", ""));
        return s;
    }

    private static DenseScan readDenseScan(File d, boolean builtin, String assetBase) {
        DenseScan s = new DenseScan();
        s.builtin = builtin;
        JSONObject m = null;
        long fallbackMs = 0;
        if (builtin) {
            // builtin meta is passed in through readBuiltinDenseMeta(); this branch unused
            return null;
        } else {
            File mf = new File(d, "dense_meta.json");
            m = readJson(mf);
            if (m == null) return null;
            fallbackMs = mf.lastModified();
        }
        s.meta = m;
        s.rawId = m.optString("id", m.optString("asset_id", d == null ? "" : d.getName()));
        s.id = s.rawId;
        s.name = m.optString("name", s.id);
        s.sourceMapId = m.optString("source_map_id", m.optString("map_id", ""));
        s.ondevice = m.optBoolean("ondevice", false) || s.id.startsWith("ondevice_");
        s.generatedUtc = m.optString("generated_utc", m.optString("created_utc", ""));
        JSONObject cnt = m.optJSONObject("counts");
        s.vertices = m.optInt("vertices", cnt == null ? 0 : cnt.optInt("vertices", cnt.optInt("vertex_count", 0)));
        s.triangles = m.optInt("triangles", cnt == null ? 0 : cnt.optInt("triangles", cnt.optInt("triangle_count", 0)));
        s.points = m.optInt("points", cnt == null ? 0 : cnt.optInt("point_cloud_points", cnt.optInt("points", 0)));
        s.keyframes = m.optInt("keyframes", m.optInt("keyframes_used", m.optInt("keyframe_count", 0)));
        s.generatedMs = parseIsoMs(s.generatedUtc);
        if (s.generatedMs <= 0) s.generatedMs = fallbackMs;
        return s;
    }

    private static DenseScan builtinScan(JSONObject builtinMeta) {
        if (builtinMeta == null) return null;
        DenseScan s = new DenseScan();
        s.builtin = true;
        s.meta = builtinMeta;
        // DenseMapStore.list() uses builtin:<meta.id or fallback> (the asset only has asset_id, so the fallback is the stable id)
        s.rawId = builtinMeta.optString("id", "euroc_mh01_dense");
        s.id = "builtin:" + s.rawId; // DenseMapStore.find() id used by Dense3DViewActivity
        s.name = "内置 DEMO · " + builtinMeta.optString("name", s.rawId);
        s.generatedUtc = builtinMeta.optString("generated_utc", "");
        s.generatedMs = parseIsoMs(s.generatedUtc);
        JSONObject cnt = builtinMeta.optJSONObject("counts");
        s.vertices = builtinMeta.optInt("vertices", cnt == null ? 0 : cnt.optInt("vertices", cnt.optInt("vertex_count", 0)));
        s.triangles = builtinMeta.optInt("triangles", cnt == null ? 0 : cnt.optInt("triangles", cnt.optInt("triangle_count", 0)));
        s.points = builtinMeta.optInt("points", cnt == null ? 0 : cnt.optInt("point_cloud_points", cnt.optInt("points", 0)));
        s.keyframes = builtinMeta.optInt("keyframes", builtinMeta.optInt("keyframes_used", 0));
        return s;
    }

    private static JSONObject loadAssetJson(Context ctx, String path) {
        try (InputStream in = ctx.getAssets().open(path)) {
            byte[] b = readAll(in);
            return new JSONObject(new String(b, StandardCharsets.UTF_8));
        } catch (Throwable t) { return null; }
    }

    private static boolean assetExists(Context ctx, String path) {
        try (InputStream in = ctx.getAssets().open(path)) { return in.read() >= 0; } catch (Throwable t) { return false; }
    }

    private static byte[] readAll(InputStream in) throws IOException {
        java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream();
        byte[] buf = new byte[65536]; int n;
        while ((n = in.read(buf)) > 0) bo.write(buf, 0, n);
        return bo.toByteArray();
    }

    private static String pairedMapId(DenseScan ds, Set<String> monoIds) {
        if (ds == null || ds.builtin) return null;
        String rid = ds.sourceMapId;
        if (rid != null && monoIds.contains(rid)) return rid;
        String id = ds.rawId;
        if (id != null) {
            if (monoIds.contains(id)) return id;
            if (id.startsWith("ondevice_")) {
                String sub = id.substring("ondevice_".length());
                if (monoIds.contains(sub)) return sub;
            }
        }
        // dense_maps/<mapid> directory named after map id (raw id may differ in meta)
        if (ds.meta != null) {
            // dirName is not stored on DenseScan; handled by caller via meta-specific path below
        }
        return null;
    }

    // =====================================================================================
    // Core sync (pure-ish: baseDir + two asset flags; usable from host tests)
    // =====================================================================================

    public static void sync(Context ctx) {
        try {
            File base = baseDir(ctx);
            JSONObject builtinMeta = DenseMapStore.hasBuiltin(ctx) ? loadAssetJson(ctx, DenseMapStore.ASSET_DIR + "/dense_meta.json") : null;
            boolean nearfield = assetExists(ctx, NAV_DEMO_ASSET);
            syncCore(base, builtinMeta, nearfield);
            AppLog.event("WORLD", "sync worlds=" + countWorldDirs(new File(base, DIR)) + " builtinDense=" + (builtinMeta != null) + " nearfield=" + nearfield);
        } catch (Throwable t) {
            Log.w(TAG, "sync failed: " + t);
        }
    }

    private static int countWorldDirs(File root) {
        File[] fs = root.listFiles(); int n = 0;
        if (fs != null) for (File f : fs) if (f.isDirectory() && new File(f, WORLD_JSON).isFile()) n++;
        return n;
    }

    /**
     * Scan baseDir/mono_maps + baseDir/dense_maps and synthesize worlds under baseDir/worlds.
     * Old directories are read only.  builtinDenseMeta is the builtin dense asset meta (or null);
     * nearfieldAvailable mirrors whether the nearfield DEMO asset exists.
     */
    public static void syncCore(File baseDir, JSONObject builtinDenseMeta, boolean nearfieldAvailable) {
        if (baseDir == null) return;
        File monoRoot = new File(baseDir, MonoMapStore.DIR_NAME);
        File denseRoot = new File(baseDir, DenseMapStore.DIR);
        File worldsRoot = new File(baseDir, DIR);
        if (!worldsRoot.exists()) worldsRoot.mkdirs();

        LinkedHashMap<String, JSONObject> worlds = new LinkedHashMap<String, JSONObject>();
        File[] wds = worldsRoot.listFiles();
        if (wds != null) {
            for (File d : wds) {
                if (!d.isDirectory()) continue;
                JSONObject w = readJson(new File(d, WORLD_JSON));
                if (w == null) continue;
                String id = w.optString("id", d.getName());
                if (id.isEmpty()) id = d.getName();
                worlds.put(id, w);
            }
        }

        LinkedHashMap<String, MapScan> monos = new LinkedHashMap<String, MapScan>();
        File[] mds = monoRoot.listFiles();
        if (mds != null) {
            for (File d : mds) {
                if (!d.isDirectory()) continue;
                MapScan s = readMonoScan(d);
                if (s != null && !s.id.isEmpty()) monos.put(s.id, s);
            }
        }

        List<DenseScan> denses = new ArrayList<DenseScan>();
        File[] dds = denseRoot.listFiles();
        if (dds != null) {
            for (File d : dds) {
                if (!d.isDirectory()) continue;
                DenseScan s = readDenseScan(d, false, null);
                if (s == null) continue;
                // directory name may itself be a map id (dense_maps/<mapid>)
                if (s.sourceMapId.isEmpty() && monos.containsKey(d.getName())) s.sourceMapId = d.getName();
                denses.add(s);
            }
        }

        long now = System.currentTimeMillis();
        Set<String> monoIds = monos.keySet();

        // 1) worlds for every mono map (zero-copy sparse layer)
        for (MapScan ms : monos.values()) {
            JSONObject w = worlds.get(ms.id);
            if (w == null) {
                w = new JSONObject();
                try {
                    w.put("schema", SCHEMA); w.put("id", ms.id); w.put("created_ms", ms.createdMs > 0 ? ms.createdMs : now);
                    w.put("demo", false); w.put("created_iso", iso(ms.createdMs > 0 ? ms.createdMs : now));
                } catch (Throwable ignored) {}
                worlds.put(ms.id, w);
            }
            try {
                w.put("schema", SCHEMA); w.put("id", ms.id); w.put("name", ms.name); w.put("demo", false);
                if (!w.has("created_ms") || w.optLong("created_ms", 0) <= 0) w.put("created_ms", ms.createdMs > 0 ? ms.createdMs : now);
                w.put("created_iso", iso(w.optLong("created_ms", now)));
                JSONObject sp = new JSONObject();
                sp.put("status", "ready"); sp.put("mapid", ms.id);
                sp.put("keyframes", ms.keyframes); sp.put("points", ms.points);
                sp.put("trajectory", ms.trajectory); sp.put("objects", ms.objects);
                sp.put("name", ms.name); sp.put("calibration_id", ms.calId);
                sp.put("saved_ms", ms.savedMs); sp.put("updated_ms", ms.updatedMs);
                layers(w).put("sparse", sp);
                JSONObject se = new JSONObject(); se.put("objects", ms.objects); se.put("status", ms.objects > 0 ? "ready" : "unavailable");
                layers(w).put("semantics", se);
                JSONObject ids = w.optJSONObject("source_ids"); if (ids == null) { ids = new JSONObject(); w.put("source_ids", ids); }
                ids.put("mono_map", ms.id); ids.put("mono_map_json", "mono_maps/" + ms.id + "/map.json");
            } catch (Throwable t) { Log.w(TAG, "sparse world " + ms.id + ": " + t); }
        }

        // 2) pair dense entries to mono worlds / dense-only worlds
        Map<String, List<DenseScan>> matches = new LinkedHashMap<String, List<DenseScan>>();
        List<DenseScan> orphans = new ArrayList<DenseScan>();
        Set<String> denseOnlyIds = new TreeSet<String>();
        for (DenseScan ds : denses) {
            String mid = pairedMapId(ds, monoIds);
            if (mid == null) {
                // dense_maps/<mapid>: directory name fallback is resolved via sourceMapId set above; also accept raw id == mono id
                if (ds.rawId.startsWith("ondevice_")) {
                    String sub = ds.rawId.substring("ondevice_".length());
                    if (monoIds.contains(sub)) mid = sub;
                }
            }
            if (mid != null) {
                List<DenseScan> l = matches.get(mid); if (l == null) { l = new ArrayList<DenseScan>(); matches.put(mid, l); }
                l.add(ds);
            } else orphans.add(ds);
        }

        for (DenseScan ds : orphans) {
            String wid = ds.id;
            if (worldDirForRoot(worldsRoot, wid) == null) continue;
            JSONObject w = worlds.get(wid);
            if (w == null) {
                w = new JSONObject();
                try { w.put("schema", SCHEMA); w.put("id", wid); w.put("created_ms", now); w.put("created_iso", iso(now)); w.put("demo", false); worlds.put(wid, w); } catch (Throwable ignored) {}
            }
            try {
                w.put("name", ds.name.isEmpty() ? wid : ds.name);
                JSONObject sp = new JSONObject(); sp.put("status", "unavailable");
                layers(w).put("sparse", sp);
                JSONObject se = new JSONObject(); se.put("objects", 0); se.put("status", "unavailable");
                layers(w).put("semantics", se);
                JSONObject ids = w.optJSONObject("source_ids"); if (ids == null) { ids = new JSONObject(); w.put("source_ids", ids); }
                ids.put("dense_entry", ds.id);
                applyDense(w, ds, layers(w).optJSONObject("dense"), false);
                denseOnlyIds.add(wid);
            } catch (Throwable ignored) {}
        }

        // 3) apply dense candidate to every real world (or mark unavailable)
        for (String wid : new ArrayList<String>(worlds.keySet())) {
            JSONObject w = worlds.get(wid);
            if (w.optBoolean("demo", false) || denseOnlyIds.contains(wid)) continue;
            List<DenseScan> cand = matches.get(wid);
            DenseScan chosen = null;
            JSONObject old = layers(w).optJSONObject("dense");
            String oldId = old == null ? "" : old.optString("entryId", "");
            if (cand != null && !cand.isEmpty()) {
                for (DenseScan ds : cand) if (ds.id.equals(oldId)) { chosen = ds; break; }
                if (chosen == null) chosen = cand.get(0);
            }
            if (chosen == null) {
                JSONObject d = newLayer("unavailable");
                try { d.put("entryId", ""); d.put("reason", "no_dense"); } catch (Throwable ignored) {}
                try { layers(w).put("dense", d); } catch (Throwable ignored) {}
            } else {
                applyDense(w, chosen, old, false);
                try {
                    JSONObject ids = w.optJSONObject("source_ids"); if (ids == null) { ids = new JSONObject(); w.put("source_ids", ids); }
                    ids.put("dense_entry", chosen.id);
                } catch (Throwable ignored) {}
            }
        }

        // 4) DEMO worlds
        try {
            DenseScan builtin = builtinScan(builtinDenseMeta);
            if (builtin != null) {
                JSONObject w = worlds.get(DEMO_BUILTIN);
                if (w == null) { w = new JSONObject(); w.put("schema", SCHEMA); w.put("id", DEMO_BUILTIN); w.put("created_ms", now); w.put("created_iso", iso(now)); worlds.put(DEMO_BUILTIN, w); }
                w.put("name", "内置 DEMO · EuRoC MH01 稠密");
                w.put("demo", true); w.put("demo_kind", "builtin_dense");
                w.put("note", "内置稠密 DEMO；无稀疏地图；非当前扫描");
                layers(w).put("sparse", newLayer("unavailable"));
                layers(w).put("semantics", new JSONObject().put("objects", 0).put("status", "unavailable"));
                JSONObject d = new JSONObject();
                d.put("status", "ready"); d.put("entryId", builtin.id); d.put("vertices", builtin.vertices);
                d.put("triangles", builtin.triangles); d.put("points", builtin.points); d.put("keyframes", builtin.keyframes);
                d.put("name", builtin.name); d.put("builtin", true); d.put("demo", true);
                layers(w).put("dense", d);
                JSONObject ids = w.optJSONObject("source_ids"); if (ids == null) { ids = new JSONObject(); w.put("source_ids", ids); }
                ids.put("dense_entry", builtin.id); ids.put("builtin_dense", true);
            } else if (worlds.containsKey(DEMO_BUILTIN)) {
                JSONObject d = layers(worlds.get(DEMO_BUILTIN)).optJSONObject("dense");
                if (d == null) { d = new JSONObject(); layers(worlds.get(DEMO_BUILTIN)).put("dense", d); }
                d.put("status", "unavailable"); d.put("reason", "builtin_asset_missing");
            }
        } catch (Throwable t) { Log.w(TAG, "builtin demo: " + t); }

        try {
            if (nearfieldAvailable) {
                JSONObject w = worlds.get(DEMO_NEARFIELD);
                if (w == null) { w = new JSONObject(); w.put("schema", SCHEMA); w.put("id", DEMO_NEARFIELD); w.put("created_ms", now); w.put("created_iso", iso(now)); worlds.put(DEMO_NEARFIELD, w); }
                w.put("name", "近场安全 ESDF · 导航 DEMO");
                w.put("demo", true); w.put("demo_kind", "nav");
                w.put("note", "离线静态 DEMO 栅格；不是当前地图，不驱动设备，不保证导航安全");
                layers(w).put("sparse", newLayer("unavailable"));
                layers(w).put("dense", newLayer("unavailable"));
                layers(w).put("semantics", new JSONObject().put("objects", 0).put("status", "unavailable"));
                layers(w).put("nav", new JSONObject().put("available", true).put("status", "ready").put("source", "demo")
                        .put("asset", NAV_DEMO_ASSET).put("label", "近场安全 ESDF（离线 DEMO）"));
            } else if (worlds.containsKey(DEMO_NEARFIELD)) {
                JSONObject w = worlds.get(DEMO_NEARFIELD);
                layers(w).put("nav", new JSONObject().put("available", false).put("status", "unavailable").put("source", "none"));
            }
        } catch (Throwable t) { Log.w(TAG, "nearfield demo: " + t); }

        // 5) loop DEMO: loop.json written by LoopClosureActivity.onLoopCompleted (or seeded from existing export)
        try {
            File loopWorldDir = worldDirForRoot(worldsRoot, DEMO_LOOP);
            if (loopWorldDir != null) {
                File lf = new File(loopWorldDir, LOOP_JSON);
                JSONObject lj = readJson(lf);
                // legacy/export-derived loop.json is rebuilt from the exported result; only an actual on-device run is sticky
                if (lj != null && !"activity_result".equals(lj.optString("built_from", ""))) lj = null;
                if (lj == null) {
                    // existing offline loop result already exported? build the demo layer from it once.
                    JSONObject res = readJson(new File(baseDir, "loop_closure_export/loopclosure_result.json"));
                    if (res != null) {
                        JSONObject parsed = loopLayerFromResult(res);
                        if (parsed != null && parsed.optBoolean("available", false)) {
                            if (!parsed.has("corrected_rows")) {
                                int lines = countLines(new File(baseDir, "loop_closure_out/trajectory_tum.txt"));
                                if (lines <= 0) lines = countLines(new File(baseDir, "loop_closure_export/corrected_trajectory_tum.txt"));
                                if (lines > 0) parsed.put("corrected_rows", lines);
                            }
                            try {
                                JSONObject sc = res.optJSONObject("segment_alignment_to_ref0_scale");
                                if (sc == null) sc = res.optJSONObject("segment_scale_to_ref0");
                                if (sc != null) {
                                    if (!parsed.has("scale_seg1")) parsed.put("scale_seg1", sc.optDouble("1", 0.0));
                                    if (!parsed.has("scale_seg2")) parsed.put("scale_seg2", sc.optDouble("2", 0.0));
                                }
                            } catch (Throwable ignored) {}
                            parsed.put("summary", buildLoopSummary(parsed));
                            lj = new JSONObject();
                            lj.put("schema", "xunjing.world.loop.v1"); lj.put("world_id", DEMO_LOOP);
                            lj.put("available", true); lj.put("source", "demo"); lj.put("kind", "offline_loop_closure_host600");
                            lj.put("built_from", "export_result");
                            for (String k : new String[]{"summary", "loops", "candidate_pairs", "verified_pairs", "tracked_kfs", "loop_db_kfs", "corrected_rows", "cost_before", "cost_after", "optimized", "runtime_ms", "wall_ms", "gn_iterations", "scale_seg1", "scale_seg2"}) {
                                if (parsed.has(k)) lj.put(k, parsed.get(k));
                            }
                            lj.put("generated_ms", now);
                            lj.put("note", "离线实验 DEMO（host600）；非当前地图/不在线/无 GT，不算 ATE；不更新地图点");
                            writeJson(lf, lj);
                        }
                    }
                }
                if (lj != null && lj.optBoolean("available", false)) {
                    JSONObject w = worlds.get(DEMO_LOOP);
                    if (w == null) { w = new JSONObject(); w.put("schema", SCHEMA); w.put("id", DEMO_LOOP); w.put("created_ms", now); w.put("created_iso", iso(now)); worlds.put(DEMO_LOOP, w); }
                    w.put("name", "回环优化 DEMO · host600（不是当前地图）");
                    w.put("demo", true); w.put("demo_kind", "loop");
                    w.put("note", "离线回环后处理 DEMO（host600 合成包）；非当前地图/不在线/无 GT");
                    layers(w).put("sparse", newLayer("unavailable"));
                    layers(w).put("dense", newLayer("unavailable"));
                    layers(w).put("semantics", new JSONObject().put("objects", 0).put("status", "unavailable"));
                    JSONObject lp = new JSONObject();
                    lp.put("available", true); lp.put("status", "ready"); lp.put("source", "demo");
                    lp.put("summary", lj.optString("summary", "离线回环 DEMO"));
                    for (String k : new String[]{"loops", "candidate_pairs", "verified_pairs", "cost_before", "cost_after", "corrected_rows", "tracked_kfs", "loop_db_kfs", "runtime_ms", "wall_ms", "gn_iterations", "scale_seg1", "scale_seg2"}) {
                        if (lj.has(k)) lp.put(k, lj.get(k));
                    }
                    lp.put("loop_file", "worlds/" + DEMO_LOOP + "/loop.json");
                    layers(w).put("loop", lp);
                }
            }
        } catch (Throwable t) { Log.w(TAG, "loop demo: " + t); }

        // 6) refresh per-world sidecar layers: annotations, people, nav.json, loop (real world only if file exists)
        for (Map.Entry<String, JSONObject> e : worlds.entrySet()) {
            String wid = e.getKey(); JSONObject w = e.getValue();
            File wd = worldDirForRoot(worldsRoot, wid);
            if (wd == null) continue;
            boolean demo = w.optBoolean("demo", false);
            String demoKind = w.optString("demo_kind", "");
            try {
                // annotations
                JSONArray items = readAnnotationItems(wd);
                int goals = 0, notes = 0;
                for (int i = 0; i < items.length(); i++) {
                    JSONObject a = items.optJSONObject(i); if (a == null) continue;
                    if ("goal".equals(a.optString("type"))) goals++; else if ("note".equals(a.optString("type"))) notes++;
                }
                JSONObject an = new JSONObject(); an.put("goals", goals); an.put("notes", notes); an.put("total", goals + notes);
                layers(w).put("annotations", an);
                // people
                JSONArray tracks = readPeopleTracks(wd);
                int hits = 0, demoCount = 0;
                for (int i = 0; i < tracks.length(); i++) {
                    JSONObject t = tracks.optJSONObject(i); if (t == null) continue;
                    hits += t.optInt("hits", 0);
                    if ("demo_fixture".equals(t.optString("source", ""))) demoCount++;
                }
                JSONObject pp = new JSONObject(); pp.put("count", tracks.length()); pp.put("observations", hits);
                pp.put("demo", demoCount > 0 && demoCount == tracks.length()); pp.put("demo_tracks", demoCount);
                pp.put("status", tracks.length() > 0 ? "ready" : "unavailable");
                pp.put("note", "动态观察层；仅展示，不参与导航/障碍/安全决策");
                layers(w).put("people", pp);
                // real-world optional loop/nav sidecars (only if explicitly present); DEMO layers keep what was set above
                if (!"loop".equals(demoKind)) {
                    JSONObject lj = readJson(new File(wd, LOOP_JSON));
                    if (lj != null && lj.optBoolean("available", false)) {
                        JSONObject lp = new JSONObject(); lp.put("available", true); lp.put("status", "ready");
                        lp.put("source", lj.optString("source", "local")); lp.put("summary", lj.optString("summary", ""));
                        // v25 AutoLoop: real-world loop layer must expose applied/cost/rows/online flag, not only
                        // available/source/summary; keep old loop.json values (no fabrication if absent).
                        for (String k : new String[]{"applied", "cost_before", "cost_after", "corrected_rows", "online_loop_closure"}) {
                            if (lj.has(k)) lp.put(k, lj.get(k));
                        }
                        layers(w).put("loop", lp);
                    } else if (!demo) {
                        JSONObject lp = new JSONObject(); lp.put("available", false); lp.put("status", "unavailable"); lp.put("source", "none");
                        layers(w).put("loop", lp);
                    }
                }
                if (!"nav".equals(demoKind)) {
                    JSONObject nj = readJson(new File(wd, NAV_JSON));
                    if (nj != null && nj.optBoolean("available", false)) {
                        JSONObject np = new JSONObject(); np.put("available", true); np.put("status", "ready");
                        np.put("source", nj.optString("source", "local")); np.put("summary", nj.optString("summary", nj.optString("label", "导航层")));
                        if (nj.has("asset")) np.put("asset", nj.optString("asset"));
                        layers(w).put("nav", np);
                    } else if (!demo) {
                        JSONObject np = new JSONObject(); np.put("available", false); np.put("status", "unavailable"); np.put("source", "none");
                        layers(w).put("nav", np);
                    }
                }
                // v25: true 3D semantic map sidecar is independent from legacy 2D `semantics`.
                // Always refresh from file so delete/generate is reflected on the next sync.
                {
                    JSONObject smj = readJson(new File(wd, SEMANTIC_MAP_JSON));
                    JSONObject sml = semanticLayerFromJson(smj);
                    if (sml == null) {
                        sml = new JSONObject(); sml.put("available", false); sml.put("status", "unavailable"); sml.put("reason", "no_semantic_map");
                    }
                    layers(w).put("semantic_map", sml);
                }
                if (w.optJSONObject("layers") != null) {
                    // ensure all expected layers exist
                    if (layers(w).optJSONObject("nav") == null) layers(w).put("nav", new JSONObject().put("available", false).put("status", "unavailable").put("source", "none"));
                    if (layers(w).optJSONObject("loop") == null) layers(w).put("loop", new JSONObject().put("available", false).put("status", "unavailable").put("source", "none"));
                    if (layers(w).optJSONObject("people") == null) layers(w).put("people", new JSONObject().put("count", 0).put("observations", 0).put("status", "unavailable"));
                    if (layers(w).optJSONObject("annotations") == null) layers(w).put("annotations", new JSONObject().put("goals", 0).put("notes", 0).put("total", 0));
                    if (layers(w).optJSONObject("dense") == null) layers(w).put("dense", new JSONObject().put("status", "unavailable"));
                    if (layers(w).optJSONObject("sparse") == null) layers(w).put("sparse", new JSONObject().put("status", "unavailable"));
                    if (layers(w).optJSONObject("semantics") == null) layers(w).put("semantics", new JSONObject().put("objects", 0).put("status", "unavailable"));
                    if (layers(w).optJSONObject("semantic_map") == null) layers(w).put("semantic_map", new JSONObject().put("available", false).put("status", "unavailable"));
                }
            } catch (Throwable t) { Log.w(TAG, "sidecars " + wid + ": " + t); }
        }

        // 7) write only changed worlds
        for (Map.Entry<String, JSONObject> e : worlds.entrySet()) {
            String wid = e.getKey(); JSONObject w = e.getValue();
            File wd = worldDirForRoot(worldsRoot, wid);
            if (wd == null) continue;
            try {
                JSONObject old = readJson(new File(wd, WORLD_JSON));
                long updated = w.optLong("updated_ms", 0);
                boolean changed = old == null;
                if (old != null) {
                    JSONObject a = new JSONObject(w.toString()); JSONObject b = new JSONObject(old.toString());
                    a.remove("updated_ms"); b.remove("updated_ms"); a.remove("updated_iso"); b.remove("updated_iso");
                    changed = !a.toString().equals(b.toString());
                    if (!changed) updated = b.optLong("updated_ms", old.optLong("updated_ms", now));
                }
                if (changed) updated = now;
                w.put("updated_ms", updated);
                w.put("updated_iso", iso(updated));
                if (changed) {
                    if (!wd.exists()) wd.mkdirs();
                    writeJson(new File(wd, WORLD_JSON), w);
                }
            } catch (Throwable t) { Log.w(TAG, "write world " + wid + ": " + t); }
        }
    }

    /** Marks a dense layer ready after an on-device/host registration, refreshing its sparse snapshot. */
    private static void applyDense(JSONObject w, DenseScan ds, JSONObject old, boolean forceRefresh) {
        try {
            JSONObject sp = layers(w).optJSONObject("sparse");
            boolean sparseReady = sp != null && "ready".equals(sp.optString("status"));
            boolean sameEntry = old != null && ds.id.equals(old.optString("entryId", ""));
            JSONObject d = new JSONObject();
            d.put("status", "ready"); d.put("entryId", ds.id); d.put("vertices", ds.vertices);
            d.put("triangles", ds.triangles); d.put("points", ds.points); d.put("keyframes", ds.keyframes);
            d.put("name", ds.name); d.put("generated_utc", ds.generatedUtc); d.put("generated_ms", ds.generatedMs);
            d.put("ondevice", ds.ondevice); d.put("builtin", false); d.put("stale_reason", "");
            int refKf = old == null ? -1 : old.optInt("ref_keyframes", -1);
            long refSaved = old == null ? -1L : old.optLong("ref_saved_ms", -1L);
            int refTraj = old == null ? -1 : old.optInt("ref_trajectory", -1);
            boolean haveRef = sameEntry && refKf >= 0 && refSaved >= 0;
            boolean stale = false; String why = "";
            if (sparseReady) {
                int curKf = sp.optInt("keyframes", 0);
                long curSaved = sp.optLong("saved_ms", 0);
                int curTraj = sp.optInt("trajectory", 0);
                if (forceRefresh) {
                    refKf = curKf; refSaved = curSaved; refTraj = curTraj; haveRef = true; stale = false; why = "";
                } else if (sameEntry && "stale".equals(old.optString("status", ""))) {
                    stale = true; why = old.optString("stale_reason", "稀疏层已更新，请重新生成稠密");
                    if (!haveRef) { refKf = old.optInt("ref_keyframes", curKf); refSaved = old.optLong("ref_saved_ms", curSaved); refTraj = old.optInt("ref_trajectory", curTraj); haveRef = true; }
                } else if (haveRef) {
                    if (curKf != refKf || curTraj != refTraj || curSaved > refSaved + 500L) { stale = true; why = "稀疏层已更新（关键帧/轨迹/保存时间变化），请重新生成稠密"; }
                } else {
                    // first association: dense older than the sparse map => stale
                    if (curSaved > 0 && ds.generatedMs > 0 && ds.generatedMs + 500L < curSaved) { stale = true; why = "稠密生成时间早于稀疏地图保存时间，请重新生成稠密"; }
                    refKf = curKf; refSaved = curSaved; refTraj = curTraj; haveRef = true;
                }
            }
            if (haveRef) { d.put("ref_keyframes", refKf); d.put("ref_saved_ms", refSaved); d.put("ref_trajectory", refTraj); }
            d.put("status", stale ? "stale" : "ready");
            d.put("stale_reason", stale ? why : "");
            layers(w).put("dense", d);
        } catch (Throwable t) { Log.w(TAG, "applyDense: " + t); }
    }

    // =====================================================================================
    // Public listing
    // =====================================================================================

    public static List<JSONObject> listWorlds(Context ctx) {
        sync(ctx);
        List<JSONObject> out = new ArrayList<JSONObject>();
        File[] ds = worldsRoot(ctx).listFiles();
        if (ds != null) {
            for (File d : ds) {
                if (!d.isDirectory()) continue;
                JSONObject w = readJson(new File(d, WORLD_JSON));
                if (w != null) out.add(w);
            }
        }
        Collections.sort(out, new Comparator<JSONObject>() {
            @Override public int compare(JSONObject a, JSONObject b) {
                boolean da = a.optBoolean("demo", false), db = b.optBoolean("demo", false);
                if (da != db) return da ? 1 : -1;
                if (da) {
                    String oa = demoOrder(a.optString("id", "")), ob = demoOrder(b.optString("id", ""));
                    return oa.compareTo(ob);
                }
                return Long.compare(b.optLong("updated_ms", b.optLong("created_ms", 0)), a.optLong("updated_ms", a.optLong("created_ms", 0)));
            }
        });
        return out;
    }

    private static String demoOrder(String id) {
        if (DEMO_BUILTIN.equals(id)) return "0";
        if (DEMO_NEARFIELD.equals(id)) return "1";
        if (DEMO_LOOP.equals(id)) return "2";
        return "9" + id;
    }

    // =====================================================================================
    // Dense registration / map saved callbacks
    // =====================================================================================

    public static JSONObject onDenseRegistered(Context ctx, String mapId, String entryId) {
        try {
            sync(ctx);
            File wd = worldDir(ctx, mapId);
            if (wd == null) return null;
            JSONObject w = readJson(new File(wd, WORLD_JSON));
            if (w == null) return null;
            DenseScan ds = null;
            for (DenseMapStore.Entry e : DenseMapStore.list(ctx)) {
                if (e.id.equals(entryId)) { ds = denseScanFromEntry(e); break; }
            }
            if (ds == null) ds = scanDenseDir(new File(DenseMapStore.denseRoot(ctx), entryId));
            if (ds == null) return null;
            JSONObject old = layers(w).optJSONObject("dense");
            applyDense(w, ds, old, true);
            try {
                JSONObject ids = w.optJSONObject("source_ids"); if (ids == null) { ids = new JSONObject(); w.put("source_ids", ids); }
                ids.put("dense_entry", ds.id);
            } catch (Throwable ignored) {}
            long now = System.currentTimeMillis();
            w.put("updated_ms", now); w.put("updated_iso", iso(now));
            writeJson(new File(wd, WORLD_JSON), w);
            Log.i(TAG, "WORLD_DENSE_READY world=" + mapId + " entry=" + entryId + " V=" + ds.vertices + " T=" + ds.triangles);
            AppLog.event("WORLD", "dense ready world=" + mapId + " entry=" + entryId + " V=" + ds.vertices + " T=" + ds.triangles);
            return w;
        } catch (Throwable t) { Log.w(TAG, "onDenseRegistered: " + t); return null; }
    }

    private static DenseScan denseScanFromEntry(DenseMapStore.Entry e) {
        DenseScan s = new DenseScan();
        s.builtin = e.builtin; s.rawId = e.id; s.id = e.id; s.name = e.name;
        s.vertices = e.vertices; s.triangles = e.triangles; s.points = e.points; s.keyframes = e.keyframes;
        s.ondevice = e.onDevice; s.generatedUtc = e.createdAt; s.generatedMs = parseIsoMs(e.createdAt);
        s.meta = e.meta;
        if (e.dir != null) { File mf = new File(e.dir, "dense_meta.json"); if (s.generatedMs <= 0) s.generatedMs = mf.lastModified(); }
        s.sourceMapId = e.meta == null ? "" : e.meta.optString("source_map_id", e.meta.optString("map_id", ""));
        return s;
    }

    private static DenseScan scanDenseDir(File dir) {
        DenseScan s = readDenseScan(dir, false, null);
        if (s != null && s.sourceMapId.isEmpty()) s.sourceMapId = "";
        return s;
    }

    public static JSONObject onMapSaved(Context ctx, String mapId, JSONObject map) {
        try {
            if (mapId == null || mapId.isEmpty()) return null;
            File wd = worldDir(ctx, mapId);
            if (wd == null) return null;
            if (!wd.exists()) wd.mkdirs();
            File pf = new File(wd, PEOPLE_JSON);
            JSONObject pj = readJson(pf);
            JSONArray tracks;
            if (pj == null) { pj = new JSONObject(); pj.put("schema", "xunjing.world.people.v1"); pj.put("world_id", mapId); pj.put("tracks", new JSONArray()); tracks = pj.getJSONArray("tracks"); pj.put("source", "yolo_person_observation"); }
            else {
                tracks = pj.optJSONArray("tracks"); if (tracks == null) { tracks = new JSONArray(); pj.put("tracks", tracks); }
            }
            int merged = 0;
            synchronized (LOCK) {
                for (JSONObject obs : PENDING_PEOPLE) { if (mergeObservation(tracks, obs) != null) merged++; }
                PENDING_PEOPLE.clear();
            }
            if (merged > 0 || !pf.exists()) {
                pj.put("updated_ms", System.currentTimeMillis());
                pj.put("note", "主扫描 YOLO 真实人员观察（仅当用户手动开启 YOLO）；动态观察层，不参与导航/障碍");
                writeJson(pf, pj);
            }
            sync(ctx);
            JSONObject w = loadWorld(ctx, mapId);
            Log.i(TAG, "WORLD_MAP_SAVED world=" + mapId + " mergedPeopleObs=" + merged + " tracks=" + tracks.length());
            AppLog.event("WORLD", "onMapSaved world=" + mapId + " mergedPeopleObs=" + merged + " tracks=" + tracks.length());
            return w;
        } catch (Throwable t) { Log.w(TAG, "onMapSaved: " + t); return null; }
    }

    // =====================================================================================
    // Annotations
    // =====================================================================================

    private static JSONArray readAnnotationItems(File wd) {
        JSONObject a = readJson(new File(wd, ANNOTATIONS_JSON));
        if (a == null) return new JSONArray();
        JSONArray arr = a.optJSONArray("items");
        if (arr == null) {
            // tolerate a bare array file
            try { return new JSONArray(new String(java.nio.file.Files.readAllBytes(new File(wd, ANNOTATIONS_JSON).toPath()), StandardCharsets.UTF_8)); } catch (Throwable ignored) {}
            return new JSONArray();
        }
        return arr;
    }

    public static JSONArray listAnnotations(Context ctx, String worldId) {
        File wd = worldDir(ctx, worldId);
        if (wd == null) return new JSONArray();
        return readAnnotationItems(wd);
    }

    private static void saveAnnotations(File wd, String worldId, JSONArray items) throws Exception {
        // stable sort by ts ascending
        List<JSONObject> list = new ArrayList<JSONObject>();
        for (int i = 0; i < items.length(); i++) { JSONObject o = items.optJSONObject(i); if (o != null) list.add(o); }
        Collections.sort(list, new Comparator<JSONObject>() { @Override public int compare(JSONObject a, JSONObject b) { return Long.compare(a.optLong("ts", 0), b.optLong("ts", 0)); } });
        JSONArray sorted = new JSONArray(); for (JSONObject o : list) sorted.put(o);
        JSONObject root = new JSONObject();
        root.put("schema", "xunjing.world.annotations.v1"); root.put("world_id", worldId); root.put("items", sorted);
        writeJson(new File(wd, ANNOTATIONS_JSON), root);
    }

    /** Updates layers.annotations counts in world.json without a full rescan. */
    public static void refreshCounts(Context ctx, String worldId) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null) return;
            JSONObject w = readJson(new File(wd, WORLD_JSON));
            if (w == null) return;
            JSONArray items = readAnnotationItems(wd);
            int goals = 0, notes = 0;
            for (int i = 0; i < items.length(); i++) { JSONObject a = items.optJSONObject(i); if (a == null) continue; if ("goal".equals(a.optString("type"))) goals++; else if ("note".equals(a.optString("type"))) notes++; }
            layers(w).put("annotations", new JSONObject().put("goals", goals).put("notes", notes).put("total", goals + notes));
            JSONArray tracks = readPeopleTracks(wd);
            int hits = 0, demo = 0;
            for (int i = 0; i < tracks.length(); i++) { JSONObject t = tracks.optJSONObject(i); if (t == null) continue; hits += t.optInt("hits", 0); if ("demo_fixture".equals(t.optString("source", ""))) demo++; }
            layers(w).put("people", new JSONObject().put("count", tracks.length()).put("observations", hits).put("demo", demo > 0 && demo == tracks.length()).put("demo_tracks", demo).put("status", tracks.length() > 0 ? "ready" : "unavailable"));
            long now = System.currentTimeMillis();
            w.put("updated_ms", now); w.put("updated_iso", iso(now));
            writeJson(new File(wd, WORLD_JSON), w);
        } catch (Throwable t) { Log.w(TAG, "refreshCounts: " + t); }
    }

    private static JSONObject addAnnotation(Context ctx, String worldId, String type, String targetKind, String targetId,
                                            String label, String text, double x, double y, double z) throws Exception {
        File wd = worldDir(ctx, worldId);
        if (wd == null) throw new IOException("invalid world id");
        if (!new File(wd, WORLD_JSON).isFile()) sync(ctx);
        if (!wd.exists()) wd.mkdirs();
        JSONArray items = readAnnotationItems(wd);
        String tk = targetKind == null || targetKind.trim().isEmpty() ? "position" : targetKind.trim();
        String tid = targetId == null ? "" : targetId.trim();
        long now = System.currentTimeMillis();
        JSONObject found = null;
        if ("goal".equals(type)) {
            for (int i = 0; i < items.length(); i++) {
                JSONObject a = items.optJSONObject(i); if (a == null || !"goal".equals(a.optString("type"))) continue;
                if (tk.equals(a.optString("target_kind", "")) && !tid.isEmpty() && tid.equals(a.optString("target_id", ""))) { found = a; break; }
                if (tk.equals(a.optString("target_kind", "")) && tid.isEmpty() && a.optString("target_id", "").isEmpty()) {
                    JSONArray xyz = a.optJSONArray("xyz");
                    if (xyz != null && Math.abs(xyz.optDouble(0, 1e9) - x) < 0.05 && Math.abs(xyz.optDouble(1, 1e9) - y) < 0.05 && Math.abs(xyz.optDouble(2, 1e9) - z) < 0.05) { found = a; break; }
                }
            }
        }
        JSONObject a;
        if (found != null) {
            a = found;
            a.put("ts", now);
            if (label != null && !label.trim().isEmpty()) a.put("label", label.trim());
            if (text != null && !text.trim().isEmpty()) a.put("text", text.trim());
            a.put("xyz", new JSONArray().put(x).put(y).put(z));
        } else {
            a = new JSONObject();
            if (annSeq >= 1000) annSeq = 0;
            String id = "ann_" + now + "_" + (++annSeq);
            a.put("id", id); a.put("type", type); a.put("ts", now);
            a.put("target_kind", tk); a.put("target_id", tid);
            a.put("label", label == null ? "" : label.trim());
            a.put("text", text == null ? "" : text.trim());
            a.put("xyz", new JSONArray().put(x).put(y).put(z));
            JSONObject target = new JSONObject(); target.put("kind", tk); target.put("id", tid); target.put("name", label == null ? "" : label.trim());
            a.put("target", target);
            a.put("source", "user");
            items.put(a);
        }
        saveAnnotations(wd, worldId, items);
        refreshCounts(ctx, worldId);
        Log.i(TAG, "WORLD_ANNOTATION world=" + worldId + " type=" + type + " target=" + tk + (tid.isEmpty() ? "" : ":" + tid) + " total=" + items.length());
        AppLog.event("WORLD", "annotation " + type + " world=" + worldId + " target=" + tk + (tid.isEmpty() ? "" : ":" + tid));
        return a;
    }

    public static JSONObject addGoal(Context ctx, String worldId, String targetKind, String targetId, String label, String text,
                                     double x, double y, double z) throws Exception {
        return addAnnotation(ctx, worldId, "goal", targetKind, targetId, label, text, x, y, z);
    }

    public static JSONObject addGoal(Context ctx, String worldId, String label, double x, double y, double z) throws Exception {
        return addAnnotation(ctx, worldId, "goal", "position", "", label, "", x, y, z);
    }

    public static JSONObject addNote(Context ctx, String worldId, String targetKind, String targetId, String label, String text,
                                     double x, double y, double z) throws Exception {
        return addAnnotation(ctx, worldId, "note", targetKind, targetId, label, text, x, y, z);
    }

    public static JSONObject addNote(Context ctx, String worldId, String text, double x, double y, double z) throws Exception {
        return addAnnotation(ctx, worldId, "note", "position", "", "位置备注", text, x, y, z);
    }

    public static boolean updateNote(Context ctx, String worldId, String annotationId, String newText) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null) return false;
            JSONArray items = readAnnotationItems(wd);
            for (int i = 0; i < items.length(); i++) {
                JSONObject a = items.optJSONObject(i); if (a == null || !"note".equals(a.optString("type"))) continue;
                if (annotationId.equals(a.optString("id", ""))) {
                    a.put("text", newText == null ? "" : newText.trim()); a.put("ts", System.currentTimeMillis());
                    saveAnnotations(wd, worldId, items); refreshCounts(ctx, worldId); return true;
                }
            }
        } catch (Throwable t) { Log.w(TAG, "updateNote: " + t); }
        return false;
    }

    // =====================================================================================
    // People observations / association
    // =====================================================================================

    private static JSONArray readPeopleTracks(File wd) {
        JSONObject pj = readJson(new File(wd, PEOPLE_JSON));
        if (pj == null) return new JSONArray();
        JSONArray t = pj.optJSONArray("tracks");
        return t == null ? new JSONArray() : t;
    }

    public static JSONArray listPeopleTracks(Context ctx, String worldId) {
        File wd = worldDir(ctx, worldId);
        if (wd == null) return new JSONArray();
        return readPeopleTracks(wd);
    }

    /** Stage one live-scan person observation in memory; flushed to people_tracks.json by onMapSaved. */
    public static void stagePersonObservation(Context ctx, JSONObject obs) {
        if (obs == null) return;
        synchronized (LOCK) {
            if (PENDING_PEOPLE.size() >= 4000) PENDING_PEOPLE.remove(0);
            try { PENDING_PEOPLE.add(new JSONObject(obs.toString())); } catch (Throwable ignored) {}
        }
    }

    public static int pendingPeopleCount() { synchronized (LOCK) { return PENDING_PEOPLE.size(); } }
    public static void clearPendingPeople() { synchronized (LOCK) { PENDING_PEOPLE.clear(); } }

    /** Persistent variant used by tests/debug: merges an observation straight into a world's people file. */
    public static String stagePersonObservation(Context ctx, String worldId, JSONObject obs) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null || obs == null) return null;
            if (!wd.exists()) wd.mkdirs();
            File pf = new File(wd, PEOPLE_JSON);
            JSONObject pj = readJson(pf);
            if (pj == null) { pj = new JSONObject(); pj.put("schema", "xunjing.world.people.v1"); pj.put("world_id", worldId); pj.put("tracks", new JSONArray()); }
            JSONArray tracks = pj.optJSONArray("tracks"); if (tracks == null) { tracks = new JSONArray(); pj.put("tracks", tracks); }
            String id = mergeObservation(tracks, obs);
            if (id == null) return null;
            pj.put("updated_ms", System.currentTimeMillis());
            writeJson(pf, pj);
            refreshCounts(ctx, worldId);
            return id;
        } catch (Throwable t) { Log.w(TAG, "stagePersonObservation: " + t); return null; }
    }

    /**
     * Simple nearest-neighbour association into an existing tracks array.
     * Returns the track id (new or matched) or null when the observation is unusable.
     * Threshold is in relative map units (not metric): 0.80.
     */
    public static String mergeObservation(JSONArray tracks, JSONObject obs) {
        try {
            if (tracks == null || obs == null) return null;
            JSONArray xyz = obs.optJSONArray("xyz");
            if (xyz == null || xyz.length() < 3) return null;
            double x = xyz.optDouble(0), y = xyz.optDouble(1), z = xyz.optDouble(2);
            if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(z)) return null;
            long tsNs = obs.optLong("ts_ns", obs.optLong("tsNs", 0));
            int frame = obs.optInt("frame", -1);
            JSONObject best = null; double bestD2 = 0.80 * 0.80;
            for (int i = 0; i < tracks.length(); i++) {
                JSONObject t = tracks.optJSONObject(i); if (t == null) continue;
                if ("demo_fixture".equals(t.optString("source", ""))) continue; // never mix real detections with fixture tracks
                JSONArray lx = t.optJSONArray("last_xyz");
                if (lx == null) lx = t.optJSONArray("xyz");
                if (lx == null || lx.length() < 3) continue;
                double dx = lx.optDouble(0) - x, dy = lx.optDouble(1) - y, dz = lx.optDouble(2) - z;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 <= bestD2) { bestD2 = d2; best = t; }
            }
            JSONObject pt = new JSONObject();
            pt.put("ts_ns", tsNs); pt.put("frame", frame); pt.put("xyz", new JSONArray().put(x).put(y).put(z));
            pt.put("score", obs.optDouble("score", 0.0));
            if (obs.has("bbox")) pt.put("bbox", obs.opt("bbox"));
            if (obs.has("ts_ms")) pt.put("ts_ms", obs.optLong("ts_ms", 0));
            String tid;
            if (best == null) {
                int max = 0;
                for (int i = 0; i < tracks.length(); i++) {
                    JSONObject t = tracks.optJSONObject(i); if (t == null) continue;
                    String id = t.optString("id", "");
                    if (id.startsWith("person-")) { try { max = Math.max(max, Integer.parseInt(id.substring(7))); } catch (Throwable ignored) {} }
                }
                tid = "person-" + (max + 1);
                best = new JSONObject();
                best.put("id", tid); best.put("label", "人员"); best.put("class", "person");
                best.put("source", obs.optString("source", "yolo_person_observation"));
                best.put("first_ts_ns", tsNs); best.put("last_ts_ns", tsNs);
                best.put("first_frame", frame); best.put("last_frame", frame);
                best.put("hits", 1);
                best.put("first_xyz", new JSONArray().put(x).put(y).put(z));
                best.put("last_xyz", new JSONArray().put(x).put(y).put(z));
                best.put("last_score", obs.optDouble("score", 0.0));
                JSONArray pts = new JSONArray(); pts.put(pt); best.put("points", pts);
                if (obs.has("bbox")) best.put("last_bbox", obs.opt("bbox"));
                best.put("note", "来自主扫描 YOLO person 检测（需用户手动开启 YOLO）；仅观察，不参与导航");
                tracks.put(best);
            } else {
                tid = best.optString("id", "");
                JSONArray pts = best.optJSONArray("points"); if (pts == null) { pts = new JSONArray(); best.put("points", pts); }
                if (pts.length() >= 160) pts.remove(0); // cap per-track points to keep the layer light
                pts.put(pt);
                int hits = best.optInt("hits", 0) + 1;
                best.put("hits", hits);
                best.put("last_ts_ns", tsNs); best.put("last_frame", frame);
                best.put("last_xyz", new JSONArray().put(x).put(y).put(z));
                best.put("last_score", obs.optDouble("score", 0.0));
                if (obs.has("bbox")) best.put("last_bbox", obs.opt("bbox"));
            }
            return tid;
        } catch (Throwable t) { Log.w(TAG, "mergeObservation: " + t); return null; }
    }

    /** Adds deterministic, explicitly-labelled demo_fixture person tracks for UI acceptance. */
    public static int addDemoPeopleFixture(Context ctx, String worldId) {
        try {
            File wd = worldDir(ctx, worldId);
            if (wd == null) return -1;
            if (!new File(wd, WORLD_JSON).isFile()) sync(ctx);
            JSONObject w = readJson(new File(wd, WORLD_JSON));
            if (w == null) return -1;
            if (!wd.exists()) wd.mkdirs();
            File pf = new File(wd, PEOPLE_JSON);
            JSONObject pj = readJson(pf);
            if (pj == null) { pj = new JSONObject(); pj.put("schema", "xunjing.world.people.v1"); pj.put("world_id", worldId); pj.put("tracks", new JSONArray()); }
            JSONArray tracks = pj.optJSONArray("tracks"); if (tracks == null) { tracks = new JSONArray(); pj.put("tracks", tracks); }
            for (int i = tracks.length() - 1; i >= 0; i--) {
                JSONObject t = tracks.optJSONObject(i);
                if (t != null && "demo_fixture".equals(t.optString("source", ""))) tracks.remove(i);
            }
            double[] b = worldBounds(ctx, w);
            // b = cx, cy, cz, radius
            double cx = b[0], cy = b[1], cz = b[2], r = Math.max(0.5, b[3]);
            long now = System.currentTimeMillis();
            long base = now - 45000L;
            int count = 2;
            for (int k = 0; k < count; k++) {
                JSONObject t = new JSONObject();
                String id = "demo-person-" + (k + 1);
                t.put("id", id); t.put("label", "演示人员 " + (k + 1)); t.put("class", "person");
                t.put("source", "demo_fixture"); t.put("demo", true);
                t.put("note", "合成 UI 验收轨迹，不是真实 YOLO 检测；不参与导航/障碍");
                t.put("first_frame", -1); t.put("last_frame", -1);
                t.put("first_ts_ns", base * 1000000L); t.put("last_ts_ns", now * 1000000L);
                t.put("hits", 6);
                JSONArray pts = new JSONArray();
                for (int j = 0; j < 6; j++) {
                    double u = j / 5.0;
                    double dx = (k == 0 ? -0.28 : 0.22) * r + (k == 0 ? 1.0 : -0.8) * u * 0.55 * r;
                    double dz = (k == 0 ? -0.05 : 0.35) * r + (k == 0 ? 0.35 : -0.25) * Math.sin(u * Math.PI) * r;
                    double x = cx + dx, y = cy, z = cz + dz;
                    JSONObject p = new JSONObject();
                    p.put("ts_ns", (base + j * 9000L) * 1000000L); p.put("frame", -1);
                    p.put("xyz", new JSONArray().put(x).put(y).put(z)); p.put("score", 0.0);
                    p.put("bbox", new JSONArray().put(0).put(0).put(0).put(0));
                    p.put("fixture", true);
                    pts.put(p);
                }
                t.put("points", pts);
                JSONObject last = pts.optJSONObject(pts.length() - 1);
                t.put("last_xyz", last.get("xyz")); t.put("first_xyz", pts.optJSONObject(0).get("xyz"));
                t.put("last_score", 0.0);
                tracks.put(t);
            }
            pj.put("schema", "xunjing.world.people.v1"); pj.put("world_id", worldId);
            pj.put("updated_ms", now);
            pj.put("note", "包含明确标注 source=demo_fixture 的合成 UI 验收轨迹（非真实检测）");
            writeJson(pf, pj);
            refreshCounts(ctx, worldId);
            Log.i(TAG, "WORLD_DEMO_PEOPLE world=" + worldId + " added=" + count + " source=demo_fixture");
            AppLog.event("WORLD", "demo people fixture world=" + worldId + " added=" + count + " source=demo_fixture");
            return count;
        } catch (Throwable t) { Log.w(TAG, "addDemoPeopleFixture: " + t); return -1; }
    }

    /** Builtin DEMO world: keep a fresh deterministic demo_fixture track layout (explicitly non-real). */
    public static void ensureBuiltinDemoPeople(Context ctx) {
        try {
            JSONObject w = loadWorld(ctx, DEMO_BUILTIN);
            if (w == null) sync(ctx);
            w = loadWorld(ctx, DEMO_BUILTIN);
            if (w == null) return;
            addDemoPeopleFixture(ctx, DEMO_BUILTIN);
        } catch (Throwable ignored) {}
    }

    /** Rough world bounds (center + radius) from sparse trajectory/points, dense meta, else defaults. */
    public static double[] worldBounds(Context ctx, JSONObject w) {
        double minx = 1e30, miny = 1e30, minz = 1e30, maxx = -1e30, maxy = -1e30, maxz = -1e30;
        boolean any = false;
        try {
            JSONObject sp = layers(w).optJSONObject("sparse");
            if (sp != null && "ready".equals(sp.optString("status"))) {
                JSONObject m = MonoMapStore.loadMap(ctx, sp.optString("mapid", ""));
                if (m != null) {
                    JSONArray tr = m.optJSONArray("trajectory");
                    if (tr != null) {
                        int step = Math.max(1, tr.length() / 80);
                        for (int i = 0; i < tr.length(); i += step) {
                            JSONArray t = tr.optJSONObject(i) == null ? null : tr.optJSONObject(i).optJSONArray("twc");
                            if (t == null || t.length() < 3) continue;
                            double x = t.optDouble(0), y = t.optDouble(1), z = t.optDouble(2);
                            minx = Math.min(minx, x); maxx = Math.max(maxx, x); miny = Math.min(miny, y); maxy = Math.max(maxy, y); minz = Math.min(minz, z); maxz = Math.max(maxz, z); any = true;
                        }
                    }
                    JSONArray pts = m.optJSONArray("map_points");
                    if (pts != null) {
                        int step = Math.max(1, pts.length() / 200);
                        for (int i = 0; i < pts.length(); i += step) {
                            JSONArray q = pts.optJSONObject(i) == null ? null : pts.optJSONObject(i).optJSONArray("xyz");
                            if (q == null || q.length() < 3) continue;
                            double x = q.optDouble(0), y = q.optDouble(1), z = q.optDouble(2);
                            minx = Math.min(minx, x); maxx = Math.max(maxx, x); minz = Math.min(minz, z); maxz = Math.max(maxz, z); any = true;
                        }
                    }
                }
            }
            if (!any) {
                JSONObject dp = layers(w).optJSONObject("dense");
                DenseMapStore.Entry e = dp == null || dp.optString("entryId", "").isEmpty() ? null : DenseMapStore.find(ctx, dp.optString("entryId"));
                if (e != null) {
                    for (int a = 0; a < 3; a++) { minx = Math.min(minx, e.boundsMin[a]); maxx = Math.max(maxx, e.boundsMax[a]); miny = Math.min(miny, e.boundsMin[a]); maxy = Math.max(maxy, e.boundsMax[a]); minz = Math.min(minz, e.boundsMin[a]); maxz = Math.max(maxz, e.boundsMax[a]); }
                    any = true;
                }
            }
        } catch (Throwable ignored) {}
        if (!any) return new double[]{0, 0, 0, 2.0};
        double cx = (minx + maxx) / 2.0, cy = (miny + maxy) / 2.0, cz = (minz + maxz) / 2.0;
        double r = Math.max(Math.max(maxx - minx, Math.max(maxy - miny, maxz - minz)) / 2.0, 0.5);
        return new double[]{cx, cy, cz, r};
    }

    // =====================================================================================
    // Offline loop-closure DEMO callback
    // =====================================================================================

    public static JSONObject onLoopCompleted(Context ctx, JSONObject result) {
        try {
            JSONObject lp = loopLayerFromResult(result);
            if (lp == null || !lp.optBoolean("available", false)) return null;
            File wd = worldDir(ctx, DEMO_LOOP);
            if (wd == null) return null;
            if (!wd.exists()) wd.mkdirs();
            JSONObject lj = new JSONObject();
            lj.put("schema", "xunjing.world.loop.v1"); lj.put("world_id", DEMO_LOOP);
            lj.put("available", true); lj.put("source", "demo"); lj.put("kind", "offline_loop_closure_host600");
            lj.put("built_from", "activity_result");
            for (String k : new String[]{"summary", "loops", "candidate_pairs", "verified_pairs", "tracked_kfs", "loop_db_kfs", "corrected_rows", "cost_before", "cost_after", "optimized", "runtime_ms", "wall_ms", "gn_iterations", "scale_seg1", "scale_seg2"}) {
                if (lp.has(k)) lj.put(k, lp.get(k));
            }
            lj.put("generated_ms", System.currentTimeMillis());
            lj.put("note", "离线实验 DEMO（host600）；非当前地图/不在线/无 GT，不算 ATE；不更新地图点/不回灌 VO；不写标定 profile");
            writeJson(new File(wd, LOOP_JSON), lj);
            sync(ctx);
            Log.i(TAG, "WORLD_LOOP_SAVED loops=" + lp.optInt("loops", 0) + " cost=" + lp.optDouble("cost_before", 0) + "->" + lp.optDouble("cost_after", 0) + " rows=" + lp.optInt("corrected_rows", 0));
            AppLog.event("WORLD", "loop demo saved " + lp.optString("summary", ""));
            return loadWorld(ctx, DEMO_LOOP);
        } catch (Throwable t) { Log.w(TAG, "onLoopCompleted: " + t); return null; }
    }

    private static JSONObject loopLayerFromResult(JSONObject j) {
        if (j == null) return null;
        try {
            JSONObject pg = j.optJSONObject("pose_graph");
            JSONObject inner = null;
            try { inner = new JSONObject(j.optString("result_json", "{}")); } catch (Throwable ignored) {}
            if (pg == null && inner != null) pg = inner.optJSONObject("pose_graph");
            int loops = j.optInt("accepted_loops", pg == null ? -1 : pg.optInt("loop_edges", -1));
            if (loops <= 0) return null;
            JSONObject o = new JSONObject();
            o.put("available", true); o.put("source", "demo");
            int cand = j.optInt("candidate_pairs", 0), ver = j.optInt("verified_pairs", 0);
            int tracked = j.optInt("tracked_kfs", 0), dbk = j.optInt("loop_db_kfs", 0);
            int rows = j.has("corrected_rows") ? j.optInt("corrected_rows", 0) : -1;
            boolean hasCost = j.has("graph_cost_before") || j.has("cost_before")
                    || (pg != null && (pg.has("cost_before") || pg.has("cost_after")));
            double cb = j.has("graph_cost_before") ? j.optDouble("graph_cost_before", 0)
                    : (j.has("cost_before") ? j.optDouble("cost_before", 0) : (pg == null ? 0 : pg.optDouble("cost_before", 0)));
            double ca = j.has("graph_cost_after") ? j.optDouble("graph_cost_after", 0)
                    : (j.has("cost_after") ? j.optDouble("cost_after", 0) : (pg == null ? 0 : pg.optDouble("cost_after", 0)));
            boolean opt = j.has("optimized") ? j.optBoolean("optimized", false) : (pg != null && pg.optBoolean("optimized", false));
            o.put("loops", loops); o.put("candidate_pairs", cand); o.put("verified_pairs", ver);
            o.put("tracked_kfs", tracked); o.put("loop_db_kfs", dbk);
            if (rows >= 0) o.put("corrected_rows", rows);
            if (hasCost) { o.put("cost_before", cb); o.put("cost_after", ca); }
            o.put("optimized", opt);
            if (j.has("runtime_ms")) o.put("runtime_ms", j.optDouble("runtime_ms", 0.0));
            if (j.has("wall_ms")) o.put("wall_ms", j.optDouble("wall_ms", 0.0));
            int gn = -1;
            if (pg != null) gn = pg.optInt("gn_iterations", -1);
            if (gn >= 0) o.put("gn_iterations", gn);
            try {
                JSONObject sc = j.optJSONObject("segment_alignment_to_ref0_scale");
                if (sc == null) sc = j.optJSONObject("segment_scale_to_ref0");
                if (sc != null) {
                    if (sc.has("1")) o.put("scale_seg1", sc.optDouble("1", 0.0));
                    if (sc.has("2")) o.put("scale_seg2", sc.optDouble("2", 0.0));
                }
            } catch (Throwable ignored) {}
            o.put("summary", buildLoopSummary(o));
            return o;
        } catch (Throwable t) { return null; }
    }

    private static String buildLoopSummary(JSONObject o) {
        StringBuilder sb = new StringBuilder();
        sb.append(o.optInt("loops", 0)).append(" loops");
        if (o.has("cost_before") && o.has("cost_after")) {
            sb.append(String.format(Locale.US, " · cost %.4f→%.4f", o.optDouble("cost_before", 0), o.optDouble("cost_after", 0)));
        }
        if (o.has("corrected_rows")) sb.append(" · ").append(o.optInt("corrected_rows", 0)).append(" 行");
        if (o.has("gn_iterations")) sb.append(" · GN ").append(o.optInt("gn_iterations", 0));
        int cand = o.optInt("candidate_pairs", 0), ver = o.optInt("verified_pairs", 0);
        if (cand > 0) sb.append(" · 候选 ").append(cand).append(" / 验证 ").append(ver);
        if (o.has("scale_seg1") || o.has("scale_seg2")) {
            sb.append(String.format(Locale.US, " · seg1 %.4f / seg2 %.4f", o.optDouble("scale_seg1", 0), o.optDouble("scale_seg2", 0)));
        }
        return sb.toString();
    }

    private static int countLines(File f) {
        if (f == null || !f.isFile()) return 0;
        try (java.io.BufferedReader r = new java.io.BufferedReader(new java.io.InputStreamReader(new FileInputStream(f), StandardCharsets.UTF_8))) {
            int n = 0; String line;
            while ((line = r.readLine()) != null) if (!line.trim().isEmpty()) n++;
            return n;
        } catch (Throwable t) { return 0; }
    }

    // =====================================================================================
    // Display helpers
    // =====================================================================================

    public static String chipText(JSONObject w) {
        JSONObject l = w.optJSONObject("layers"); if (l == null) return "";
        JSONObject sp = l.optJSONObject("sparse"), dp = l.optJSONObject("dense"), se = l.optJSONObject("semantics");
        JSONObject pe = l.optJSONObject("people"), an = l.optJSONObject("annotations");
        JSONObject nv = l.optJSONObject("nav"), lp = l.optJSONObject("loop");
        StringBuilder sb = new StringBuilder();
        sb.append(sp != null && "ready".equals(sp.optString("status")) ? "稀疏✓" : "稀疏—");
        sb.append("  ").append(dp != null && "ready".equals(dp.optString("status")) ? "稠密✓" : (dp != null && "stale".equals(dp.optString("status")) ? "稠密过期" : "稠密—"));
        sb.append("  语义").append(se == null ? 0 : se.optInt("objects", 0));
        int pc = pe == null ? 0 : pe.optInt("count", 0);
        sb.append("  人员").append(pc).append(pc > 0 && pe != null && pe.optBoolean("demo", false) ? "(DEMO)" : "");
        int ac = an == null ? 0 : an.optInt("total", 0);
        sb.append("  标注").append(ac);
        boolean navA = nv != null && nv.optBoolean("available", false);
        sb.append("  导航").append(navA ? ("demo".equals(nv.optString("source")) ? "DEMO" : "就绪") : "—");
        boolean loopA = lp != null && lp.optBoolean("available", false);
        sb.append("  回环").append(loopA ? ("demo".equals(lp.optString("source")) ? "DEMO" : "就绪") : "—");
        return sb.toString();
    }

    public static String layerStatusText(JSONObject w) {
        JSONObject l = w.optJSONObject("layers"); if (l == null) return "";
        JSONObject dp = l.optJSONObject("dense");
        StringBuilder sb = new StringBuilder();
        sb.append("稀疏 ").append(l.optJSONObject("sparse") != null && "ready".equals(l.optJSONObject("sparse").optString("status")) ? "就绪" : "不可用");
        String dst = dp == null ? "unavailable" : dp.optString("status", "unavailable");
        sb.append(" · 稠密 ").append("ready".equals(dst) ? "就绪" : ("stale".equals(dst) ? "过期/需重建" : "不可用"));
        JSONObject pe = l.optJSONObject("people");
        if (pe != null && pe.optInt("count", 0) > 0) sb.append(" · 人员 ").append(pe.optInt("count", 0)).append(pe.optBoolean("demo", false) ? "（演示）" : "（观察）");
        JSONObject an = l.optJSONObject("annotations");
        if (an != null && an.optInt("total", 0) > 0) sb.append(" · 标注 ").append(an.optInt("total", 0));
        return sb.toString();
    }

    public static String denseStaleReason(JSONObject w) {
        try { return layers(w).optJSONObject("dense").optString("stale_reason", ""); } catch (Throwable t) { return ""; }
    }
}
