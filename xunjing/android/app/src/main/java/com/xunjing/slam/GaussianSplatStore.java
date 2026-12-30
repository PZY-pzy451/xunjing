package com.xunjing.slam;

import android.content.Context;

import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.security.MessageDigest;

/**
 * v29-C 3DGSx v1 — DERIVED Gaussian splats (not trained 3DGS).
 *
 * <p>Files live under {@code <external-files>/worlds/<world_id>/}:
 * <ul>
 *   <li>{@code gaussians.gsx}: compact viewer/archive format. magic {@code "XGSX"}, int32 version=1,
 *       int32 count, then {@code count × 15} little-endian float32:
 *       {@code x,y,z, nx,ny,nz, r,g,b, opacity, scale, qx,qy,qz,qw}. Colors are 0..1, quaternion
 *       rotates local +Z onto the normal, scale is in VO world units.</li>
 *   <li>{@code gaussians_meta.json}: provenance + method + stats + explicit not-trained/no-PSNR limits.</li>
 *   <li>{@code gaussians_3dgs.ply}: standard 3DGS PLY (binary little endian): x,y,z,nx,ny,nz,
 *       f_dc_0..2, opacity, scale_0..2, rot_0..3. f_dc=(rgb-0.5)/0.28209479, opacity=logit, scale=log.</li>
 * </ul>
 *
 * <p><b>Honest scope:</b> these Gaussians are sampled from the reconstructed dense mesh (or dense
 * points as fallback). They are NOT optimised from multi-view photographs; there is no novel-view
 * synthesis, no PSNR/LPIPS, no anisotropic covariance learning, no spherical harmonics, and the
 * PLY has not been imported/tested in gsplat or SuperSplat. Dense holes/resolution propagate.
 */
public final class GaussianSplatStore {
    private static final String TAG = "GaussianSplatStore";

    public static final String GSX_FILE = "gaussians.gsx";
    public static final String META_FILE = "gaussians_meta.json";
    public static final String PLY_FILE = "gaussians_3dgs.ply";
    public static final String GSX_MAGIC = "XGSX";
    public static final int GSX_VERSION = 1;
    public static final int RECORD_FLOATS = 15;
    public static final int RECORD_BYTES = RECORD_FLOATS * 4;
    public static final String SCHEMA = "xunjing.gaussian_splat.gsx.v1";
    public static final String PLY_SCHEMA = "xunjing.gaussian_splat.3dgs_ply.v1";

    private GaussianSplatStore() {}

    /** In-memory splat set (count × 15 floats, SoA for convenience). */
    public static final class SplatSet {
        public int count = 0;
        public float[] xyz = new float[0];      // 3*n
        public float[] normal = new float[0];   // 3*n
        public float[] rgb = new float[0];      // 3*n, 0..1
        public float[] opacity = new float[0];  // n
        public float[] scale = new float[0];    // n (world units)
        public float[] quat = new float[0];     // 4*n (x,y,z,w)
        public float[] center = new float[]{0, 0, 0};
        public float radius = 1f;
        public float[] boundsMin = new float[]{-1, -1, -1};
        public float[] boundsMax = new float[]{1, 1, 1};
        public String source = "";              // dense_mesh.ply or dense_points.ply
        public boolean fallbackPoints = false;
    }

    /** Resolved dense input; mesh preferred, points fallback. */
    public static final class Inputs {
        public String mapId = "";
        public String worldId = "";
        public File denseDir;
        public File meshFile;
        public File pointsFile;
        public boolean hasMesh() { return meshFile != null && meshFile.isFile() && meshFile.length() > 64; }
        public boolean hasPoints() { return pointsFile != null && pointsFile.isFile() && pointsFile.length() > 32; }
        public boolean usable() { return hasMesh() || hasPoints(); }
        public String primarySource() { return hasMesh() ? "dense_mesh.ply" : (hasPoints() ? "dense_points.ply" : ""); }
    }

    public static String normalizeMapId(String s) {
        if (s == null) return "";
        s = s.trim();
        if (s.startsWith(OnDeviceDenseJob.PREFIX)) s = s.substring(OnDeviceDenseJob.PREFIX.length());
        return s;
    }

    public static File externalBase(Context ctx) {
        File b = null;
        try { b = ctx.getExternalFilesDir(null); } catch (Throwable ignored) {}
        if (b == null) b = ctx.getFilesDir();
        return b;
    }

    /** Resolve dense input directory from map id / world id. Accepts ondevice_<mapId> or <mapId>. */
    public static Inputs resolveInputs(Context ctx, String mapIdIn, String worldIdIn) {
        Inputs in = new Inputs();
        String mid = normalizeMapId(mapIdIn);
        String wid = normalizeMapId(worldIdIn);
        if (wid.isEmpty()) wid = mid;
        if (mid.isEmpty()) mid = wid;
        in.mapId = mid;
        in.worldId = wid;
        if (mid.isEmpty()) return in;
        File base = externalBase(ctx);
        File dd = new File(new File(base, "dense_maps"), "ondevice_" + mid);
        if (!dd.isDirectory()) {
            // tolerate world id != map id: look for ondevice_<worldId> / ondevice_<mapId> candidates
            File alt = new File(new File(base, "dense_maps"), "ondevice_" + wid);
            if (alt.isDirectory()) dd = alt;
        }
        in.denseDir = dd;
        in.meshFile = new File(dd, "dense_mesh.ply");
        in.pointsFile = new File(dd, "dense_points.ply");
        return in;
    }

    public static File worldDir(Context ctx, String worldId) {
        return WorldStore.worldDir(ctx, worldId);
    }

    public static File gsxFile(Context ctx, String worldId) { return new File(worldDir(ctx, worldId), GSX_FILE); }
    public static File metaFile(Context ctx, String worldId) { return new File(worldDir(ctx, worldId), META_FILE); }
    public static File plyFile(Context ctx, String worldId) { return new File(worldDir(ctx, worldId), PLY_FILE); }

    /** Standard 3DGS DC colour conversion used in the PLY export. */
    public static final double DC_FACTOR = 0.28209479177387814;
    public static float rgbToDc(float c01) {
        return (float) ((c01 - 0.5) / DC_FACTOR);
    }
    public static float logit(float p) {
        double v = Math.max(1e-4, Math.min(1.0 - 1e-4, p));
        return (float) Math.log(v / (1.0 - v));
    }
    public static float logScale(float s) {
        return (float) Math.log(Math.max(1e-6, s));
    }

    public static String sha256(File f) {
        if (f == null || !f.isFile()) return "";
        try (InputStream in = new java.io.FileInputStream(f)) {
            MessageDigest md = MessageDigest.getInstance("SHA-256");
            byte[] buf = new byte[65536]; int n;
            while ((n = in.read(buf)) > 0) md.update(buf, 0, n);
            StringBuilder sb = new StringBuilder();
            for (byte b : md.digest()) sb.append(String.format(java.util.Locale.US, "%02x", b & 0xff));
            return sb.toString();
        } catch (Throwable t) { return ""; }
    }

    public static void writeJsonAtomic(File f, JSONObject o) throws Exception {
        File dir = f.getParentFile(); if (dir != null && !dir.isDirectory()) dir.mkdirs();
        File tmp = new File(f.getAbsolutePath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(tmp)) { out.write(o.toString(2).getBytes("UTF-8")); }
        if (f.exists() && !f.delete()) { /* replace via rename below */ }
        if (!tmp.renameTo(f)) {
            try (FileOutputStream out = new FileOutputStream(f)) { out.write(o.toString(2).getBytes("UTF-8")); }
            tmp.delete();
        }
    }
}
