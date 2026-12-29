package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.zip.ZipEntry;
import java.util.zip.ZipInputStream;
import java.util.zip.ZipOutputStream;

/**
 * v4.0 dense-map store + parsers + bundle export/import.
 *
 * Dense maps live in external-files/dense_maps/<id>/ with dense_meta.json + dense_mesh.ply /
 * dense_points.ply (or dense.xmesh) produced by the HOST reconstruction (task26).  A real EuRoC
 * demo can be bundled at assets/mono/dense/ (and copied to dense_maps/).  This class parses PLY
 * (ASCII / binary_little_endian, arbitrary vertex property order, fan triangulation) and the
 * XMSH v1 compact binary.  It also exports the v4 "dense reconstruction bundle" ZIP (captured
 * keyframes + poses + K/D + map PLY/CSV + instructions) for the host TSDF + Marching Cubes step.
 */
public final class DenseMapStore {
    private static final String TAG = "DenseMapStore";
    public static final String DIR = "dense_maps";
    public static final String ASSET_DIR = "mono/dense";

    private DenseMapStore() {}

    public static File denseRoot(Context ctx) {
        File base = ctx.getExternalFilesDir(null);
        if (base == null) base = ctx.getFilesDir();
        return new File(base, DIR);
    }

    public static final class Entry {
        public String id = "", name = "", method = "", source = "", createdAt = "", note = "", license = "";
        public boolean builtin = false, installedCopy = false, onDevice = false;
        public File dir;
        public long sizeBytes = 0;
        public int vertices = 0, triangles = 0, points = 0, keyframes = 0, meshFiles = 0;
        public float[] boundsMin = new float[]{-1, -1, -1}, boundsMax = new float[]{1, 1, 1};
        public String meshPath = "", pointsPath = "", xmeshPath = "", metaPath = "";
        public JSONObject meta;
        public String displayName() { return (builtin ? "内置 DEMO · " : (onDevice ? "本机重建 · " : (installedCopy ? "已安装副本 · " : "已导入 · "))) + name; }
    }

    public static final class Geometry {
        public float[] pos = new float[0], nrm = new float[0], col = new float[0];
        public int[] idx = new int[0];
        public float[] ptPos = new float[0], ptCol = new float[0];
        public int vCount = 0, tCount = 0, pCount = 0;
        public float[] boundsMin = new float[]{-1, -1, -1}, boundsMax = new float[]{1, 1, 1}, center = new float[]{0, 0, 0};
        public float radius = 1f;
        public String format = "", loadNote = "";
        public long loadMs = 0;
    }

    // ================= list / install / delete / import =================
    public static boolean hasBuiltin(Context ctx) {
        try (InputStream in = ctx.getAssets().open(ASSET_DIR + "/dense_meta.json")) { return in.read() >= 0; } catch (Throwable t) { return false; }
    }

    public static List<Entry> list(Context ctx) {
        List<Entry> out = new ArrayList<>();
        if (hasBuiltin(ctx)) {
            try {
                JSONObject m = new JSONObject(new String(readAll(ctx.getAssets().open(ASSET_DIR + "/dense_meta.json")), StandardCharsets.UTF_8));
                Entry e = fromMeta(ctx, m, null, ASSET_DIR, true);
                e.id = "builtin:" + (m.optString("id", "euroc_mh01_dense"));
                out.add(e);
            } catch (Throwable t) { Log.w(TAG, "builtin list: " + t); }
        }
        File root = denseRoot(ctx);
        File[] ds = root.listFiles();
        if (ds != null) {
            for (File d : ds) {
                if (!d.isDirectory()) continue;
                File mf = new File(d, "dense_meta.json");
                if (!mf.isFile()) continue;
                try { Entry e = fromMeta(ctx, new JSONObject(MonoMapStore.readText(mf)), d, d.getAbsolutePath(), false); out.add(e); } catch (Throwable t) { Log.w(TAG, "list " + d + ": " + t); }
            }
        }
        return out;
    }

    public static Entry find(Context ctx, String id) {
        for (Entry e : list(ctx)) if (e.id.equals(id)) return e;
        return null;
    }

    private static Entry fromMeta(Context ctx, JSONObject m, File dir, String base, boolean builtin) {
        Entry e = new Entry(); e.meta = m; e.dir = dir; e.builtin = builtin;
        e.id = m.optString("id", m.optString("asset_id", dir == null ? "euroc_mh01_dense" : dir.getName()));
        e.onDevice = !builtin && (m.optBoolean("ondevice", false) || e.id.startsWith("ondevice_"));
        e.onDevice = !builtin && (m.optBoolean("ondevice", false) || e.id.startsWith("ondevice_"));
        e.name = m.optString("name", e.id); e.method = m.optString("method", m.optString("reconstruction_method", "host TSDF + Marching Cubes (see meta)")); e.source = m.optString("source", "host dense reconstruction");
        e.createdAt = m.optString("generated_utc", m.optString("created_utc", m.optString("created", "")));
        e.note = m.optString("note", ""); e.license = m.optString("license_note", m.optString("license", ""));
        JSONObject cnt = m.optJSONObject("counts");
        e.vertices = m.optInt("vertices", cnt != null ? cnt.optInt("vertices", cnt.optInt("vertex_count", 0)) : m.optInt("vertex_count", 0));
        e.triangles = m.optInt("triangles", cnt != null ? cnt.optInt("triangles", cnt.optInt("triangle_count", 0)) : m.optInt("triangle_count", 0));
        e.points = m.optInt("points", cnt != null ? cnt.optInt("point_cloud_points", cnt.optInt("points", 0)) : m.optInt("point_count", 0));
        e.keyframes = m.optInt("keyframes", m.optInt("keyframe_count", m.optInt("keyframes_used", 0)));
        if (e.note.isEmpty()) {
            JSONArray lim = m.optJSONArray("limitations");
            if (lim != null) { StringBuilder lb = new StringBuilder(); for (int i = 0; i < lim.length() && i < 4; i++) { if (lb.length() > 0) lb.append("；"); lb.append(lim.optString(i)); } e.note = lb.toString(); }
        }
        e.meshPath = base + "/" + m.optString("mesh_file", "dense_mesh.ply"); e.pointsPath = base + "/" + m.optString("points_file", "dense_points.ply"); e.xmeshPath = base + "/" + m.optString("xmesh_file", "dense.xmesh"); e.metaPath = base + "/dense_meta.json";
        JSONArray mn = m.optJSONArray("bounds_min"), mx = m.optJSONArray("bounds_max");
        if (mn != null && mn.length() >= 3) e.boundsMin = new float[]{(float) mn.optDouble(0), (float) mn.optDouble(1), (float) mn.optDouble(2)};
        if (mx != null && mx.length() >= 3) e.boundsMax = new float[]{(float) mx.optDouble(0), (float) mx.optDouble(1), (float) mx.optDouble(2)};
        try {
            if (dir != null) {
                File[] fs = dir.listFiles(); if (fs != null) for (File f : fs) if (f.isFile()) { e.sizeBytes += f.length(); if (f.getName().contains("mesh") || f.getName().endsWith(".xmesh")) e.meshFiles++; }
            } else {
                String[] names = ctx.getAssets().list(ASSET_DIR);
                if (names != null) for (String n : names) { try { long l = ctx.getAssets().open(ASSET_DIR + "/" + n).available(); e.sizeBytes += l; if (n.contains("mesh") || n.endsWith(".xmesh")) e.meshFiles++; } catch (Throwable ignored) {} }
            }
        } catch (Throwable ignored) {}
        return e;
    }

    /** Copy bundled real EuRoC demo assets to external dense_maps/<id> (so it can be listed/deleted/reloaded). */
    public static String installDemo(Context ctx) {
        try {
            JSONObject m = new JSONObject(new String(readAll(ctx.getAssets().open(ASSET_DIR + "/dense_meta.json")), StandardCharsets.UTF_8));
            String baseId = m.optString("id", "euroc_mh01_dense");
            String id = baseId + "_installed";
            File dir = new File(denseRoot(ctx), id); dir.mkdirs();
            String[] names = ctx.getAssets().list(ASSET_DIR);
            if (names != null) for (String n : names) {
                try (InputStream in = ctx.getAssets().open(ASSET_DIR + "/" + n); FileOutputStream out = new FileOutputStream(new File(dir, n))) {
                    byte[] b = new byte[65536]; int k; while ((k = in.read(b)) > 0) out.write(b, 0, k);
                } catch (Throwable t) { Log.w(TAG, "installDemo " + n + ": " + t); }
            }
            m.put("id", id); m.put("name", m.optString("name", "EuRoC MH01 稠密重建") + "（已安装副本）"); m.put("installed_from", "builtin_demo"); m.put("installed_utc_ms", System.currentTimeMillis());
            MonoMapStore.writeJsonAtomic(new File(dir, "dense_meta.json"), m);
            Log.i(TAG, "DENSE_DEMO_INSTALLED id=" + id + " dir=" + dir.getAbsolutePath());
            AppLog.event("DENSE", "demo installed id=" + id);
            return id;
        } catch (Throwable t) { Log.e(TAG, "installDemo failed", t); return null; }
    }

    public static boolean delete(Context ctx, Entry e) {
        if (e == null || e.builtin || e.dir == null) return false;
        try {
            File root = denseRoot(ctx).getCanonicalFile(); File d = e.dir.getCanonicalFile();
            if (!d.getPath().startsWith(root.getPath() + File.separator)) return false;
            deleteTree(d); Log.i(TAG, "DENSE_MAP_DELETED id=" + e.id + " dir=" + d);
            AppLog.event("DENSE", "map deleted id=" + e.id);
            return true;
        } catch (Throwable t) { Log.w(TAG, "delete: " + t); return false; }
    }

    /** Import a dense map ZIP (must contain dense_meta.json + dense_mesh.ply or dense.xmesh) from SAF stream. */
    public static String importZip(Context ctx, InputStream in, String suggestedName) {
        String id = "import_" + (suggestedName == null ? "dense" : suggestedName.replaceAll("[^A-Za-z0-9_\\-]", "_")) + "_" + (System.currentTimeMillis() / 1000 % 100000);
        File dir = new File(denseRoot(ctx), id); dir.mkdirs();
        boolean hasMeta = false, hasMesh = false; int n = 0;
        try (ZipInputStream zis = new ZipInputStream(in)) {
            ZipEntry ze;
            while ((ze = zis.getNextEntry()) != null) {
                String nm = ze.getName().replace('\\', '/');
                if (ze.isDirectory() || nm.contains("..") || nm.startsWith("/") || nm.length() > 160) continue;
                String base = nm.substring(nm.lastIndexOf('/') + 1);
                boolean allow = base.equals("dense_meta.json") || base.equals("dense_mesh.ply") || base.equals("dense_points.ply") || base.endsWith(".xmesh") || base.equals("XMESH_FORMAT.md") || base.startsWith("preview");
                if (!allow) continue;
                File out = new File(dir, base);
                try (FileOutputStream fos = new FileOutputStream(out)) { byte[] b = new byte[65536]; int k; while ((k = zis.read(b)) > 0) fos.write(b, 0, k); }
                if (base.equals("dense_meta.json")) hasMeta = true;
                if (base.equals("dense_mesh.ply") || base.endsWith(".xmesh")) hasMesh = true;
                n++;
            }
        } catch (Throwable t) { Log.w(TAG, "importZip: " + t); }
        if (!hasMesh) { deleteTree(dir); Log.w(TAG, "DENSE_IMPORT_FAIL no mesh in zip"); return null; }
        try {
            File mf = new File(dir, "dense_meta.json");
            JSONObject m = hasMeta ? new JSONObject(MonoMapStore.readText(mf)) : new JSONObject();
            m.put("id", id); if (!m.has("name")) m.put("name", "导入稠密地图 " + id); m.put("imported_utc_ms", System.currentTimeMillis()); m.put("source", m.optString("source", "user-imported dense zip"));
            MonoMapStore.writeJsonAtomic(mf, m);
            Log.i(TAG, "DENSE_IMPORTED id=" + id + " files=" + n + " hasMeta=" + hasMeta + " dir=" + dir);
            AppLog.event("DENSE", "map imported id=" + id + " files=" + n);
            return id;
        } catch (Throwable t) { Log.w(TAG, "import meta: " + t); return id; }
    }

    // ================= geometry loading =================
    public static Geometry loadGeometry(Context ctx, Entry e) {
        long t0 = System.currentTimeMillis();
        Geometry g = new Geometry();
        try {
            byte[] meshBytes = null, ptsBytes = null;
            byte[] xmeshBytes = null;
            if (e.builtin) {
                try { meshBytes = readAll(ctx.getAssets().open(ASSET_DIR + "/dense_mesh.ply")); } catch (Throwable ignored) {}
                try { ptsBytes = readAll(ctx.getAssets().open(ASSET_DIR + "/dense_points.ply")); } catch (Throwable ignored) {}
                try { xmeshBytes = readAll(ctx.getAssets().open(ASSET_DIR + "/dense.xmesh")); } catch (Throwable ignored) {}
            } else if (e.dir != null) {
                File mf = new File(e.dir, "dense_mesh.ply"); if (mf.isFile()) meshBytes = readAll(new FileInputStream(mf));
                File pf = new File(e.dir, "dense_points.ply"); if (pf.isFile()) ptsBytes = readAll(new FileInputStream(pf));
                File xf = new File(e.dir, "dense.xmesh"); if (xf.isFile()) xmeshBytes = readAll(new FileInputStream(xf));
            }
            boolean loadedX = false;
            if (xmeshBytes != null && xmeshBytes.length > 64) {
                try { parseXmesh(xmeshBytes, g); loadedX = true; g.format = "xmesh(1)"; } catch (Throwable t) { Log.w(TAG, "xmesh parse failed, fallback PLY: " + t); loadedX = false; }
            }
            if (!loadedX) {
                if (meshBytes == null || meshBytes.length < 64) throw new IllegalStateException("dense_mesh.ply/dense.xmesh missing/empty");
                Ply mesh = parsePly(meshBytes);
                g.pos = mesh.pos; g.nrm = mesh.nrm; g.col = mesh.col; g.idx = mesh.idx; g.vCount = mesh.vCount; g.tCount = mesh.tCount;
                g.format = "ply(" + mesh.format + ")";
            }
            if (g.nrm == null || g.nrm.length != g.vCount * 3) g.nrm = computeNormals(g.pos, g.idx, g.vCount);
            if (g.col == null || g.col.length != g.vCount * 4) g.col = defaultColors(g.vCount, 0.72f, 0.76f, 0.80f);
            if (ptsBytes != null && ptsBytes.length > 64) {
                try { Ply p = parsePly(ptsBytes); g.ptPos = p.pos; g.ptCol = p.col; g.pCount = p.vCount; g.format += "+points.ply"; } catch (Throwable t) { Log.w(TAG, "points.ply parse: " + t); }
            }
            if (g.pCount == 0 && g.vCount > 0) {
                // fallback dense point rendering from mesh vertices (still real dense vertices; clearly counts vertices)
                g.ptPos = g.pos.clone(); g.ptCol = g.col.clone(); g.pCount = g.vCount; g.format += "+mesh-vertex-points";
            }
            computeBounds(g);
            g.loadMs = System.currentTimeMillis() - t0;
            Log.i(TAG, "DENSE_GEOM_LOADED id=" + e.id + " fmt=" + g.format + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " bytes=" + (loadedX ? xmeshBytes.length : (meshBytes == null ? 0 : meshBytes.length)) + "+" + (ptsBytes == null ? 0 : ptsBytes.length) + " ms=" + g.loadMs + " bounds=" + java.util.Arrays.toString(g.boundsMin) + ".." + java.util.Arrays.toString(g.boundsMax));
            AppLog.event("DENSE", "geometry loaded id=" + e.id + " fmt=" + g.format + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " load_ms=" + g.loadMs);
            return g;
        } catch (Throwable t) {
            Log.e(TAG, "DENSE_GEOM_FAIL id=" + e.id, t);
            g.loadNote = "load failed: " + t; g.loadMs = System.currentTimeMillis() - t0; return g;
        }
    }

    /**
     * v5.1 Stage C: semantic-colored overlay / dynamic-removed mesh for the BUILT-IN v4 EuRoC DEMO only
     * (42,025V / 70,735T original vertex order; task-33).  Never used for on-device / imported / other meshes:
     * their topology/vertex order differs and labels would be wrong.  Caller (Dense3DViewActivity) gates on
     * entry.builtin + V/T == 42025/70735.
     * mode 1 = dense_semantic_overlay.xmesh (same geometry, only colors changed); mode 2 = dynamic-removed xmesh.
     */
    public static Geometry loadBuiltinSemantic(Context ctx, int mode) {
        Geometry g = new Geometry(); long t0 = System.currentTimeMillis();
        try {
            String xs = mode == 2 ? "mono/dense/dense_dynamic_removed.xmesh" : "mono/dense/dense_semantic_overlay.xmesh";
            String ps = mode == 2 ? "mono/dense/dense_dynamic_removed_points.ply" : "mono/dense/dense_points.ply";
            byte[] xb = readAll(ctx.getAssets().open(xs));
            parseXmesh(xb, g);
            g.format = (mode == 2 ? "dynamic-removed(xmesh1)" : "semantic-overlay(xmesh1)");
            try { Ply p = parsePly(readAll(ctx.getAssets().open(ps))); g.ptPos = p.pos; g.ptCol = p.col; g.pCount = p.vCount; g.format += "+points.ply"; } catch (Throwable t) { Log.w(TAG, "semantic points: " + t); }
            if (g.pCount == 0 && g.vCount > 0) { g.ptPos = g.pos.clone(); g.ptCol = g.col.clone(); g.pCount = g.vCount; g.format += "+mesh-vertex-points"; }
            computeBounds(g); g.loadMs = System.currentTimeMillis() - t0;
            Log.i(TAG, "DENSE_SEMANTIC_LOADED mode=" + mode + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " fmt=" + g.format + " ms=" + g.loadMs);
            AppLog.event("SEMANTIC", "asset loaded mode=" + (mode == 2 ? "dynamic_removed" : "overlay") + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " ms=" + g.loadMs);
            return g;
        } catch (Throwable t) {
            Log.e(TAG, "DENSE_SEMANTIC_FAIL mode=" + mode, t); g.loadNote = "semantic load failed: " + t; g.loadMs = System.currentTimeMillis() - t0; return g;
        }
    }

    private static void computeBounds(Geometry g) {
        float mnx = Float.MAX_VALUE, mny = Float.MAX_VALUE, mnz = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mxy = -Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
        for (int i = 0; i < g.vCount; i++) {
            float x = g.pos[i * 3], y = g.pos[i * 3 + 1], z = g.pos[i * 3 + 2];
            if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) continue;
            mnx = Math.min(mnx, x); mny = Math.min(mny, y); mnz = Math.min(mnz, z); mxx = Math.max(mxx, x); mxy = Math.max(mxy, y); mxz = Math.max(mxz, z);
        }
        if (mnx == Float.MAX_VALUE) { g.boundsMin = new float[]{-1, -1, -1}; g.boundsMax = new float[]{1, 1, 1}; }
        else { g.boundsMin = new float[]{mnx, mny, mnz}; g.boundsMax = new float[]{mxx, mxy, mxz}; }
        g.center = new float[]{(g.boundsMin[0] + g.boundsMax[0]) * 0.5f, (g.boundsMin[1] + g.boundsMax[1]) * 0.5f, (g.boundsMin[2] + g.boundsMax[2]) * 0.5f};
        g.radius = Math.max(0.05f, 0.5f * (float) Math.sqrt((mxx - mnx) * (mxx - mnx) + (mxy - mny) * (mxy - mny) + (mxz - mnz) * (mxz - mnz)));
    }

    /** XMSH v1 compact binary (task26 XMESH_FORMAT.md): 64-byte header, float32 pos, int8 normals, RGBA8 colors, uint32 idx. */
    private static void parseXmesh(byte[] data, Geometry g) throws Exception {
        ByteBuffer b = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        byte[] magic = new byte[4]; b.get(magic);
        if (!(magic[0] == 'X' && magic[1] == 'M' && magic[2] == 'S' && magic[3] == 'H')) throw new IllegalStateException("bad XMSH magic");
        int version = b.getInt(), headerBytes = b.getInt(), V = b.getInt(), T = b.getInt();
        if (version != 1 || V <= 0 || T <= 0 || V > 3000000 || T > 5000000) throw new IllegalStateException("bad XMSH header v=" + version + " V=" + V + " T=" + T);
        for (int i = 0; i < 6; i++) b.getFloat(); // bounds (recomputed from positions)
        int posOff = b.getInt(), nrmOff = b.getInt(), colOff = b.getInt(), idxOff = b.getInt(), flags = b.getInt();
        if (posOff <= 0 || nrmOff <= 0 || colOff <= 0 || idxOff <= 0 || idxOff + T * 12 > data.length || posOff + V * 12 > data.length || nrmOff + V * 3 > data.length || colOff + V * 4 > data.length) throw new IllegalStateException("XMSH offsets out of range");
        g.vCount = V; g.tCount = T;
        g.pos = new float[V * 3]; g.nrm = new float[V * 3]; g.col = new float[V * 4]; g.idx = new int[T * 3];
        ByteBuffer pb = ByteBuffer.wrap(data, posOff, V * 12).order(ByteOrder.LITTLE_ENDIAN); for (int i = 0; i < V * 3; i++) g.pos[i] = pb.getFloat();
        for (int i = 0; i < V; i++) { int o = nrmOff + i * 3; g.nrm[i * 3] = data[o] / 127f; g.nrm[i * 3 + 1] = data[o + 1] / 127f; g.nrm[i * 3 + 2] = data[o + 2] / 127f; }
        for (int i = 0; i < V; i++) { int o = colOff + i * 4; g.col[i * 4] = (data[o] & 255) / 255f; g.col[i * 4 + 1] = (data[o + 1] & 255) / 255f; g.col[i * 4 + 2] = (data[o + 2] & 255) / 255f; g.col[i * 4 + 3] = (data[o + 3] & 255) / 255f; }
        ByteBuffer ib = ByteBuffer.wrap(data, idxOff, T * 12).order(ByteOrder.LITTLE_ENDIAN); for (int i = 0; i < T * 3; i++) { int v = ib.getInt(); g.idx[i] = (v >= 0 && v < V) ? v : 0; }
        Log.i(TAG, "XMSH parsed V=" + V + " T=" + T + " flags=0x" + Integer.toHexString(flags) + " headerBytes=" + headerBytes);
    }

    private static float[] defaultColors(int n, float r, float gg, float b) { float[] c = new float[n * 4]; for (int i = 0; i < n; i++) { c[i * 4] = r; c[i * 4 + 1] = gg; c[i * 4 + 2] = b; c[i * 4 + 3] = 1f; } return c; }

    /** Compute smooth vertex normals if PLY lacked them. */
    private static float[] computeNormals(float[] pos, int[] idx, int v) {
        float[] n = new float[v * 3];
        for (int t = 0; t + 2 < idx.length; t += 3) {
            int a = idx[t] * 3, b = idx[t + 1] * 3, c = idx[t + 2] * 3;
            if (a < 0 || b < 0 || c < 0 || a + 2 >= pos.length || b + 2 >= pos.length || c + 2 >= pos.length) continue;
            float ux = pos[b] - pos[a], uy = pos[b + 1] - pos[a + 1], uz = pos[b + 2] - pos[a + 2];
            float vx = pos[c] - pos[a], vy = pos[c + 1] - pos[a + 1], vz = pos[c + 2] - pos[a + 2];
            float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            n[a] += nx; n[a + 1] += ny; n[a + 2] += nz; n[b] += nx; n[b + 1] += ny; n[b + 2] += nz; n[c] += nx; n[c + 1] += ny; n[c + 2] += nz;
        }
        for (int i = 0; i < v; i++) { float x = n[i * 3], y = n[i * 3 + 1], z = n[i * 3 + 2]; float l = (float) Math.sqrt(x * x + y * y + z * z); if (l > 1e-12f) { n[i * 3] = x / l; n[i * 3 + 1] = y / l; n[i * 3 + 2] = z / l; } else { n[i * 3 + 1] = 1f; } }
        return n;
    }

    // ================= PLY parser (ASCII + binary_little_endian) =================
    private static final class Ply { int vCount = 0, tCount = 0; float[] pos, nrm, col; int[] idx; String format = ""; }

    private static Ply parsePly(byte[] data) throws Exception {
        int hdrEnd = -1;
        for (int i = 0; i + 10 <= data.length; i++) { if (data[i] == 'e' && data[i + 1] == 'n' && data[i + 2] == 'd' && data[i + 3] == '_' && data[i + 4] == 'h' && data[i + 5] == 'e' && data[i + 6] == 'a' && data[i + 7] == 'd' && data[i + 8] == 'e' && data[i + 9] == 'r') { hdrEnd = i + 11; break; } }
        if (hdrEnd < 0 || hdrEnd > data.length) throw new IllegalStateException("PLY header end not found");
        String header = new String(data, 0, hdrEnd, StandardCharsets.ISO_8859_1);
        Ply out = new Ply();
        String fmt = "ascii"; int vCount = 0, fCount = 0; String elem = "";
        List<String[]> vProps = new ArrayList<>(); int[] faceList = null; // {countSize, indexSize, countUnsigned, indexUnsigned}
        for (String line : header.split("\\r?\\n")) {
            String t = line.trim(); if (t.isEmpty() || t.startsWith("comment") || t.startsWith("obj_info") || t.equals("ply") || t.startsWith("end_header")) continue;
            String[] p = t.split("\\s+");
            if (p[0].equals("format")) fmt = p[1];
            else if (p[0].equals("element")) { elem = p[1]; if (elem.equals("vertex")) vCount = Integer.parseInt(p[2]); else if (elem.equals("face")) fCount = Integer.parseInt(p[2]); }
            else if (p[0].equals("property")) {
                if (elem.equals("vertex") && !p[1].equals("list")) vProps.add(new String[]{p[1], p[2]});
                else if (elem.equals("face") && p[1].equals("list")) faceList = new int[]{typeSize(p[2]), typeSize(p[4]), isUnsigned(p[2]) ? 1 : 0, isUnsigned(p[4]) ? 1 : 0};
            }
        }
        if (!vProps.isEmpty() && vCount <= 0) vCount = 0;
        out.vCount = vCount; out.format = fmt;
        int xo = -1, yo = -1, zo = -1, nxo = -1, nyo = -1, nzo = -1, ro = -1, go = -1, bo = -1, ao = -1; boolean rFloat = false;
        for (int i = 0; i < vProps.size(); i++) {
            String nm = vProps.get(i)[1].toLowerCase(Locale.US);
            if (nm.equals("x")) xo = i; else if (nm.equals("y")) yo = i; else if (nm.equals("z")) zo = i;
            else if (nm.equals("nx")) nxo = i; else if (nm.equals("ny")) nyo = i; else if (nm.equals("nz")) nzo = i;
            else if (nm.equals("red") || nm.equals("r")) { ro = i; rFloat = vProps.get(i)[0].contains("float") || vProps.get(i)[0].contains("double"); }
            else if (nm.equals("green") || nm.equals("g")) go = i; else if (nm.equals("blue") || nm.equals("b")) bo = i; else if (nm.equals("alpha") || nm.equals("a")) ao = i;
        }
        if (xo < 0 || yo < 0 || zo < 0) throw new IllegalStateException("PLY vertex lacks x/y/z: " + vProps);
        out.pos = new float[vCount * 3]; out.nrm = (nxo >= 0 && nyo >= 0 && nzo >= 0) ? new float[vCount * 3] : null; out.col = (ro >= 0 && go >= 0 && bo >= 0) ? new float[vCount * 4] : null;
        boolean ascii = fmt.equals("ascii");
        if (ascii) {
            String body = new String(data, hdrEnd, data.length - hdrEnd, StandardCharsets.ISO_8859_1);
            String[] lines = body.split("\\r?\\n"); int li = 0;
            for (int i = 0; i < vCount; i++) {
                while (li < lines.length && lines[li].trim().isEmpty()) li++;
                if (li >= lines.length) throw new IllegalStateException("PLY ascii vertex EOF");
                String[] tok = lines[li++].trim().split("\\s+");
                out.pos[i * 3] = Float.parseFloat(tok[xo]); out.pos[i * 3 + 1] = Float.parseFloat(tok[yo]); out.pos[i * 3 + 2] = Float.parseFloat(tok[zo]);
                if (out.nrm != null) { out.nrm[i * 3] = Float.parseFloat(tok[nxo]); out.nrm[i * 3 + 1] = Float.parseFloat(tok[nyo]); out.nrm[i * 3 + 2] = Float.parseFloat(tok[nzo]); }
                if (out.col != null) { float r = Float.parseFloat(tok[ro]), g = Float.parseFloat(tok[go]), b = Float.parseFloat(tok[bo]); if (r > 1.5f || g > 1.5f || b > 1.5f) { r /= 255f; g /= 255f; b /= 255f; } out.col[i * 4] = r; out.col[i * 4 + 1] = g; out.col[i * 4 + 2] = b; out.col[i * 4 + 3] = (ao >= 0 ? Float.parseFloat(tok[ao]) : 1f); }
            }
            List<Integer> tris = new ArrayList<>();
            for (int f = 0; f < fCount; f++) {
                while (li < lines.length && lines[li].trim().isEmpty()) li++;
                if (li >= lines.length) break;
                String[] tok = lines[li++].trim().split("\\s+"); int cnt = Integer.parseInt(tok[0]);
                for (int k = 1; k + 2 < cnt && k + 2 < tok.length; k++) { tris.add(Integer.parseInt(tok[k])); tris.add(Integer.parseInt(tok[k + 1])); tris.add(Integer.parseInt(tok[k + 2])); }
            }
            out.idx = toIntArray(tris); out.tCount = out.idx.length / 3;
        } else if (fmt.equals("binary_little_endian")) {
            ByteBuffer bb = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN); bb.position(hdrEnd);
            float[] tmp = new float[vProps.size()];
            for (int i = 0; i < vCount; i++) {
                for (int k = 0; k < vProps.size(); k++) tmp[k] = readProp(bb, vProps.get(k)[0], vProps.get(k)[1]);
                out.pos[i * 3] = tmp[xo]; out.pos[i * 3 + 1] = tmp[yo]; out.pos[i * 3 + 2] = tmp[zo];
                if (out.nrm != null) { out.nrm[i * 3] = tmp[nxo]; out.nrm[i * 3 + 1] = tmp[nyo]; out.nrm[i * 3 + 2] = tmp[nzo]; }
                if (out.col != null) { float r = tmp[ro], g = tmp[go], b = tmp[bo]; if (r > 1.5f || g > 1.5f || b > 1.5f) { r /= 255f; g /= 255f; b /= 255f; } out.col[i * 4] = r; out.col[i * 4 + 1] = g; out.col[i * 4 + 2] = b; out.col[i * 4 + 3] = (ao >= 0 ? tmp[ao] : 1f); }
            }
            int[] fl = faceList == null ? new int[]{1, 4, 1, 0} : faceList;
            List<Integer> tris = new ArrayList<>();
            for (int f = 0; f < fCount; f++) {
                long cnt = readInt(bb, fl[0], fl[2] == 1);
                int[] vs = new int[(int) cnt];
                for (int k = 0; k < cnt; k++) vs[k] = (int) readInt(bb, fl[1], fl[3] == 1);
                for (int k = 1; k + 1 < cnt; k++) { tris.add(vs[0]); tris.add(vs[k]); tris.add(vs[k + 1]); }
            }
            out.idx = toIntArray(tris); out.tCount = out.idx.length / 3;
        } else throw new IllegalStateException("unsupported PLY format " + fmt);
        return out;
    }

    private static int typeSize(String t) {
        t = t.toLowerCase(Locale.US);
        if (t.equals("char") || t.equals("int8") || t.equals("uchar") || t.equals("uint8")) return 1;
        if (t.equals("short") || t.equals("int16") || t.equals("ushort") || t.equals("uint16")) return 2;
        if (t.equals("int") || t.equals("int32") || t.equals("uint") || t.equals("uint32") || t.equals("float") || t.equals("float32")) return 4;
        if (t.equals("double") || t.equals("float64")) return 8;
        return 4;
    }
    private static boolean isUnsigned(String t) { t = t.toLowerCase(Locale.US); return t.startsWith("u") || t.equals("char") && false; }
    private static float readProp(ByteBuffer bb, String type, String name) {
        String t = type.toLowerCase(Locale.US);
        if (t.equals("char") || t.equals("int8")) return bb.get();
        if (t.equals("uchar") || t.equals("uint8")) return bb.get() & 0xFF;
        if (t.equals("short") || t.equals("int16")) return bb.getShort();
        if (t.equals("ushort") || t.equals("uint16")) return bb.getShort() & 0xFFFF;
        if (t.equals("int") || t.equals("int32")) return bb.getInt();
        if (t.equals("uint") || t.equals("uint32")) return bb.getInt() & 0xFFFFFFFFL;
        if (t.equals("double") || t.equals("float64")) return (float) bb.getDouble();
        return bb.getFloat();
    }
    private static long readInt(ByteBuffer bb, int size, boolean unsigned) {
        if (size == 1) return unsigned ? (bb.get() & 0xFF) : bb.get();
        if (size == 2) return unsigned ? (bb.getShort() & 0xFFFF) : bb.getShort();
        return unsigned ? (bb.getInt() & 0xFFFFFFFFL) : bb.getInt();
    }
    private static int[] toIntArray(List<Integer> l) { int[] a = new int[l.size()]; for (int i = 0; i < a.length; i++) a[i] = l.get(i); return a; }

    // ================= dense bundle ZIP (keyframes + poses + K/D + map PLY/CSV + instructions) =================
    public static File exportBundle(Context ctx, String mapId) {
        try {
            File mapDir = new File(MonoMapStore.mapsDir(ctx), mapId);
            File mapJson = new File(mapDir, "map.json");
            if (!mapJson.isFile()) return null;
            JSONObject map = new JSONObject(MonoMapStore.readText(mapJson));
            JSONObject kf = DenseKeyframeCapture.readKeyframes(ctx, mapId);
            File kfDir = new File(mapDir, "keyframes");
            File[] kfs = kfDir.listFiles();
            int kfCount = 0; if (kfs != null) for (File f : kfs) if (f.isFile() && f.getName().endsWith(".jpg")) kfCount++;
            File out = new File(mapDir, "dense_recon_bundle.zip");
            File tmp = new File(mapDir, "dense_recon_bundle.zip.tmp");
            JSONArray manifestFiles = new JSONArray(); long total = 0;
            try (ZipOutputStream z = new ZipOutputStream(new FileOutputStream(tmp))) {
                if (kfs != null) {
                    java.util.Arrays.sort(kfs, new java.util.Comparator<File>() { @Override public int compare(File a, File b) { return a.getName().compareTo(b.getName()); } });
                    for (File f : kfs) { if (!f.isFile() || !f.getName().endsWith(".jpg")) continue; addZip(z, "keyframes/" + f.getName(), f); total += f.length(); manifestFiles.put("keyframes/" + f.getName()); }
                }
                for (String n : new String[]{"dense_capture_meta.json", "map.json", "map.ply", "map_points.csv"}) {
                    File f = new File(mapDir, n); if (f.isFile()) { addZip(z, n, f); total += f.length(); manifestFiles.put(n); }
                }
                if (kf != null) addZipBytes(z, "dense_keyframes.json", kf.toString(2).getBytes(StandardCharsets.UTF_8));
                else { File kff = new File(mapDir, "dense_keyframes.json"); if (kff.isFile()) addZip(z, "dense_keyframes.json", kff); }
                // calibration: per-keyframe K/D in dense_keyframes.json + profile/copy
                try { byte[] prof = readAll(ctx.getAssets().open("mono/calibration_profile_mi8se_cam0.json")); addZipBytes(z, "calibration_profile_mi8se_cam0.json", prof); manifestFiles.put("calibration_profile_mi8se_cam0.json"); } catch (Throwable ignored) {}
                JSONObject cal = new JSONObject();
                JSONObject cam = map.optJSONObject("calibration");
                cal.put("note", "Per-keyframe K/D (3x3, 5-dist) are in dense_keyframes.json; map.json.calibration is the VO calibration snapshot. Calibration is for the capture camera (EuRoC MH01 or Mi8SE profile in app).");
                if (kf != null && kf.optJSONArray("frames") != null && kf.optJSONArray("frames").length() > 0) { JSONObject r0 = kf.optJSONArray("frames").optJSONObject(0); if (r0 != null) { cal.put("K", r0.opt("K")); cal.put("D", r0.opt("D")); cal.put("width", r0.optInt("width")); cal.put("height", r0.optInt("height")); cal.put("calib_id", r0.optString("calib_id")); } }
                addZipBytes(z, "calibration.json", cal.toString(2).getBytes(StandardCharsets.UTF_8)); manifestFiles.put("calibration.json");
                String readme = bundleReadme(map, mapId, kfCount, kf == null ? 0 : kf.optInt("keyframe_count", 0));
                addZipBytes(z, "README_DENSE_RECON.md", readme.getBytes(StandardCharsets.UTF_8)); manifestFiles.put("README_DENSE_RECON.md");
                JSONObject man = new JSONObject();
                man.put("schema", "xunjing.dense_recon_bundle.v1"); man.put("map_id", mapId); man.put("created_utc_ms", System.currentTimeMillis());
                man.put("keyframe_images", kfCount); man.put("keyframes_json_count", kf == null ? 0 : kf.optInt("keyframe_count", 0)); man.put("map_name", map.optString("name", ""));
                man.put("calibration_id", map.optString("calibration_id", "")); man.put("scale", "relative_unit (VO world = first initialized camera frame; initial baseline = 1; NOT metric)");
                man.put("pipeline", "App v4 capture keyframes+VO poses+K/D -> export this ZIP -> PC/host task25 dense depth + task26 TSDF fusion + Marching Cubes -> copy dense_maps/<id>/ {dense_meta.json,dense_mesh.ply,dense_points.ply[,dense.xmesh]} to Android -> import/open in DenseMapActivity GLES renderer.");
                man.put("files", manifestFiles);
                addZipBytes(z, "bundle_manifest.json", man.toString(2).getBytes(StandardCharsets.UTF_8)); manifestFiles.put("bundle_manifest.json");
            }
            if (out.exists()) out.delete(); tmp.renameTo(out);
            Log.i(TAG, "DENSE_BUNDLE_EXPORTED map=" + mapId + " keyframes=" + kfCount + " bytes=" + out.length() + " files=" + manifestFiles.length() + " dir=" + mapDir.getAbsolutePath());
            AppLog.event("BUNDLE", "exported map=" + mapId + " keyframes=" + kfCount + " bytes=" + out.length());
            return out;
        } catch (Throwable t) { Log.e(TAG, "exportBundle failed map=" + mapId, t); return null; }
    }

    private static String bundleReadme(JSONObject map, String mapId, int kfJpg, int kfJson) {
        return "# 寻径 v4.0 稠密重建包 (Dense Reconstruction Bundle)\n\n" +
                "map_id: " + mapId + "\nmap_name: " + map.optString("name", "") + "\nkeyframe JPGs: " + kfJpg + " · dense_keyframes records: " + kfJson + "\n\n" +
                "## 流程（v4 完整链路）\n" +
                "1. App（v4）在 live Camera2 / 内置 EuRoC 回放中，在 VO 跟踪成功帧按间隔采集真实图像（本包 keyframes/*.jpg）+ 同时刻 VO 位姿 `Rwc`/`twc` + 内参 `K`/`D` → `dense_keyframes.json`。\n" +
                "2. 导出本 ZIP（`dense_recon_bundle.zip`）。\n" +
                "3. 在 PC/host 上用稠密深度模型（Depth Anything V2 / MiDaS 等，task25）与 TSDF 体素融合 + Marching Cubes（KinectFusion/Curless-Levoy、Lorensen-Cline，task26）重建；输出 `dense_meta.json` + `dense_mesh.ply` + `dense_points.ply`（或紧凑 `dense.xmesh`）。\n" +
                "4. 把输出目录复制到手机 App 外部 `Android/data/com.xunjing.slam/files/dense_maps/<id>/`（或打成 ZIP 用「导入稠密地图」），打开 DenseMapActivity 用 GLES 渲染并统计顶点/三角/点数。\n\n" +
                "**手机端 v4 暂不实时生成稠密 mesh**；App 只做采集/导出/导入/渲染。物理 Mi 8 SE 未测；AVD 实测见 README_V4_DENSE_RECON.md。\n\n" +
                "## 数据约定 / 限制\n" +
                "- 尺度：`twc` 是 **VO 相对单位**（初始化第一参考帧为世界系，初始基线=1）；不是米制，深度模型也是相对深度，host 需用 VO 稀疏点/三角化做每帧 scale 对齐（task26），无 GT 精度不可宣称。\n" +
                "- 图像真实来源：EuRoC MH01 回放帧或 Camera2 实时帧；不是占位图。\n" +
                "- `Rwc` 行主序 3x3、`twc` 3；`p_world = Rwc * p_cam + twc`；`K` 行主序 3x3；`D` 5 参数。\n" +
                "- 深度/法线/颜色/面：`dense_mesh.ply` 采用 PLY（binary_little_endian 或 ASCII，顶点含 x,y,z,nx,ny,nz,r,g,b；面为三角形）；`dense_points.ply` 顶点 x,y,z,r,g,b。\n" +
                "- 参考方法：Curless & Levoy 1996 / Newcombe et al. KinectFusion 2011（TSDF）；Lorensen & Cline 1987（Marching Cubes）；Ranftl et al. MiDaS / Depth Anything V2。\n" +
                "- 假象：单目相对深度尺度漂移、遮挡/动态物体、稀疏纹理/反光、EuRoC 运动模糊；重建非 metric、非 CAD 精度。\n\n" +
                "生成: " + new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new java.util.Date()) + " (device local)\n";
    }

    private static void addZip(ZipOutputStream z, String name, File f) throws IOException {
        z.putNextEntry(new ZipEntry(name)); try (FileInputStream in = new FileInputStream(f)) { byte[] b = new byte[65536]; int n; while ((n = in.read(b)) > 0) z.write(b, 0, n); } z.closeEntry();
    }
    private static void addZipBytes(ZipOutputStream z, String name, byte[] d) throws IOException { z.putNextEntry(new ZipEntry(name)); z.write(d); z.closeEntry(); }

    public static JSONObject keyframeInfo(Context ctx, String mapId) {
        try {
            JSONObject k = DenseKeyframeCapture.readKeyframes(ctx, mapId);
            JSONObject o = new JSONObject();
            File mapDir = new File(MonoMapStore.mapsDir(ctx), mapId);
            File kd = new File(mapDir, "keyframes");
            File[] fs = kd.listFiles(); int imgs = 0; if (fs != null) for (File f : fs) if (f.isFile() && f.getName().endsWith(".jpg")) imgs++;
            o.put("keyframes_json", k == null ? 0 : k.optInt("keyframe_count", 0)); o.put("images_on_disk", imgs);
            o.put("source", k == null ? "" : k.optString("source", "")); o.put("calib_id", k == null ? "" : k.optString("calib_id", ""));
            o.put("has_bundle", new File(mapDir, "dense_recon_bundle.zip").isFile()); return o;
        } catch (Throwable t) { return new JSONObject(); }
    }

    private static byte[] readAll(InputStream in) throws Exception { try (InputStream i = in) { ByteArrayOutputStream bos = new ByteArrayOutputStream(); byte[] b = new byte[65536]; int n; while ((n = i.read(b)) > 0) bos.write(b, 0, n); return bos.toByteArray(); } }
    public static void deleteTree(File f) { if (f == null || !f.exists()) return; if (f.isDirectory()) { File[] cs = f.listFiles(); if (cs != null) for (File c : cs) deleteTree(c); } f.delete(); }
}
