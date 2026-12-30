package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Locale;

/**
 * v29-C 3DGSx v1 builder — DERIVED Gaussian splats from dense mesh / point cloud.
 *
 * <p>Mesh path: area-weighted random triangles → barycentric position, RGB, normal; isotropic
 * scale = 0.4 * sqrt(triangle area) clamped; opacity 0.85–0.95; quaternion rotates local +Z onto
 * the normal. Target = min(80000, max(30000, triangles*2)); AVD map 29,115 tri → 58,230 splats.
 *
 * <p>Fallback: dense_points.ply (no faces) → per-point splats, radial-estimated normals, isotropic
 * scale = 0.0022 × scene diagonal, opacity 0.82–0.90, identity rotation. <b>This is a derived
 * visualisation/export, NOT trained 3DGS; no novel-view optimisation, no PSNR/LPIPS.</b>
 */
public final class GaussianSplatBuilder {
    private static final String TAG = "GaussianSplatBuilder";

    public interface Progress { void onProgress(String stage, int done, int total); }

    public static final class Result {
        public boolean ok = false;
        public String error = "";
        public GaussianSplatStore.SplatSet splats;
        public File gsxFile, metaFile, plyFile;
        public long buildMs = 0;
        public String source = "";
        public int targetCount = 0;
        public int sourceVertices = 0, sourceTriangles = 0, sourcePoints = 0;
        public String method = "";
        public JSONObject meta;
    }

    private GaussianSplatBuilder() {}

    // ------------------------------------------------------------------ public build
    public static Result build(Context ctx, String mapId, String worldId, Progress cb) {
        Result r = new Result();
        long t0 = System.currentTimeMillis();
        GaussianSplatStore.Inputs in = GaussianSplatStore.resolveInputs(ctx, mapId, worldId);
        final String tag = "map=" + in.mapId + " world=" + in.worldId;
        Log.i(TAG, "GS3D_BUILD start " + tag + " denseDir=" + (in.denseDir == null ? "" : in.denseDir.getAbsolutePath()) + " mesh=" + in.hasMesh() + " points=" + in.hasPoints());
        try { AppLog.event("GS3D", "build start " + tag + " mesh=" + in.hasMesh() + " points=" + in.hasPoints()); } catch (Throwable ignored) {}
        if (!in.usable()) {
            r.error = "未找到稠密结果（dense_maps/ondevice_<mapId>/dense_mesh.ply 或 dense_points.ply）；请先在「地图/结果 → 3D 查看」生成或打开稠密";
            Log.w(TAG, "GS3D_BUILD fail " + tag + " reason=no_dense");
            return r;
        }
        MeshData mesh = null;
        boolean fallback = false;
        String parseErr = "";
        try {
            if (in.hasMesh()) {
                if (cb != null) cb.onProgress("解析 dense_mesh.ply…", 0, 1);
                mesh = parsePly(in.meshFile);
                if (mesh.vCount < 3 || mesh.tCount < 1) { parseErr = "mesh has no triangles"; mesh = null; }
            }
            if (mesh == null && in.hasPoints()) {
                if (cb != null) cb.onProgress("解析 dense_points.ply…", 0, 1);
                mesh = parsePly(in.pointsFile);
                fallback = true;
                if (mesh.vCount < 1) { parseErr = "points empty"; mesh = null; }
            }
        } catch (Throwable t) {
            parseErr = "parse failed: " + t;
            mesh = null;
        }
        if (mesh == null) {
            r.error = "稠密几何解析失败：" + parseErr;
            Log.e(TAG, "GS3D_BUILD fail " + tag + " " + r.error);
            return r;
        }
        r.sourceVertices = mesh.vCount;
        r.sourceTriangles = mesh.tCount;
        r.sourcePoints = mesh.vCount;
        Log.i(TAG, "GS3D_BUILD geometry " + tag + " V=" + mesh.vCount + " T=" + mesh.tCount + " normals=" + mesh.normalsPresent + " colors=" + mesh.colorsPresent + " fallback=" + fallback);
        try { AppLog.event("GS3D", "geometry " + tag + " V=" + mesh.vCount + " T=" + mesh.tCount + " fallback=" + fallback); } catch (Throwable ignored) {}

        int target;
        if (fallback || mesh.tCount < 1) {
            target = Math.min(80000, Math.max(30000, mesh.vCount * 2));
        } else {
            target = Math.min(80000, Math.max(30000, mesh.tCount * 2));
        }
        r.targetCount = target;
        long seed = 0x9E3779B97F4A7C15L ^ ((long) (in.mapId + "|" + in.worldId).hashCode() * 0x100000001B3L) ^ 0xD1B54A32D192ED03L;
        GaussianSplatStore.SplatSet set;
        if (!fallback && mesh.tCount >= 1 && mesh.idx != null && mesh.idx.length >= 3) {
            if (cb != null) cb.onProgress("面积加权采样 " + target + " 个高斯…", 0, target);
            set = sampleMesh(mesh, target, seed, cb);
            if (set.fallbackPoints) {
                set.source = "dense_points.ply";
                r.method = "degenerate mesh → pointcloud fallback; radial normal estimate; isotropic scale=0.0022*diag; opacity 0.82–0.90; identity quaternion";
            } else {
                set.source = "dense_mesh.ply";
                r.method = "area-weighted triangle sampling → barycentric xyz/RGB/normal; isotropic scale=0.4*sqrt(triArea) clamped; opacity 0.85–0.95; z→normal quaternion";
            }
        } else {
            if (cb != null) cb.onProgress("点云采样 " + target + " 个高斯…", 0, target);
            set = samplePoints(mesh, target, seed, cb);
            set.source = "dense_points.ply";
            set.fallbackPoints = true;
            r.method = "pointcloud fallback → per-point splats; radial normal estimate; isotropic scale=0.0022*diag; opacity 0.82–0.90; identity quaternion";
        }
        r.source = set.source;
        Log.i(TAG, "GS3D_BUILD sampled " + tag + " count=" + set.count + " source=" + set.source + " target=" + target + " radius=" + set.radius);
        try { AppLog.event("GS3D", "sampled count=" + set.count + " source=" + set.source + " target=" + target); } catch (Throwable ignored) {}

        try {
            File wd = GaussianSplatStore.worldDir(ctx, in.worldId);
            if (!wd.isDirectory() && !wd.mkdirs()) throw new IllegalStateException("cannot create world dir " + wd);
            File gsx = GaussianSplatStore.gsxFile(ctx, in.worldId);
            File ply = GaussianSplatStore.plyFile(ctx, in.worldId);
            File meta = GaussianSplatStore.metaFile(ctx, in.worldId);
            if (cb != null) cb.onProgress("写入 gaussians_3dgs.ply…", 0, 1);
            writePly(ply, set);
            if (cb != null) cb.onProgress("写入 gaussians.gsx…", 0, 1);
            writeGsx(gsx, set);
            r.buildMs = System.currentTimeMillis() - t0;
            JSONObject mj = buildMeta(ctx, in, mesh, set, target, seed, r.method, fallback, r.buildMs, gsx, ply);
            GaussianSplatStore.writeJsonAtomic(meta, mj);
            r.gsxFile = gsx; r.plyFile = ply; r.metaFile = meta; r.splats = set; r.meta = mj; r.ok = true;
            r.buildMs = System.currentTimeMillis() - t0;
            Log.i(TAG, "GS3D_BUILD done " + tag + " count=" + set.count + " source=" + set.source + " gsx=" + gsx.length() + "B ply=" + ply.length() + "B meta=" + meta.length() + "B ms=" + r.buildMs);
            try { AppLog.event("GS3D", "build done " + tag + " count=" + set.count + " source=" + set.source + " ms=" + r.buildMs + " gsx=" + gsx.length() + " ply=" + ply.length()); } catch (Throwable ignored) {}
            if (cb != null) cb.onProgress("完成", 1, 1);
            return r;
        } catch (Throwable t) {
            r.ok = false;
            r.error = "写入 3DGSx 失败：" + t;
            Log.e(TAG, "GS3D_BUILD fail " + tag, t);
            return r;
        }
    }

    // ------------------------------------------------------------------ sampling
    private static float clamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
    private static float norm3(float x, float y, float z) { return (float) Math.sqrt(x * x + y * y + z * z); }

    private static final class Rng {
        long s;
        Rng(long seed) { s = seed == 0 ? 0x9E3779B97F4A7C15L : seed; }
        long nextLong() {
            long x = s;
            x ^= x << 13; x ^= x >>> 7; x ^= x << 17;
            s = x; return x;
        }
        double nextDouble() { return (nextLong() >>> 11) * (1.0 / 9007199254740992.0); }
        float nextFloat() { return (float) nextDouble(); }
    }

    private static GaussianSplatStore.SplatSet sampleMesh(MeshData m, int target, long seed, Progress cb) {
        GaussianSplatStore.SplatSet s = new GaussianSplatStore.SplatSet();
        s.count = target;
        s.xyz = new float[target * 3]; s.normal = new float[target * 3]; s.rgb = new float[target * 3];
        s.opacity = new float[target]; s.scale = new float[target]; s.quat = new float[target * 4];
        s.source = "dense_mesh.ply"; s.fallbackPoints = false;
        final int nt = m.tCount;
        double[] cum = new double[nt];
        double total = 0;
        float[] area = new float[nt];
        for (int t = 0; t < nt; t++) {
            int ia = m.idx[t * 3], ib = m.idx[t * 3 + 1], ic = m.idx[t * 3 + 2];
            int a3 = ia * 3, b3 = ib * 3, c3 = ic * 3;
            float ax = m.pos[a3], ay = m.pos[a3 + 1], az = m.pos[a3 + 2];
            float bx = m.pos[b3], by = m.pos[b3 + 1], bz = m.pos[b3 + 2];
            float cx = m.pos[c3], cy = m.pos[c3 + 1], cz = m.pos[c3 + 2];
            float ux = bx - ax, uy = by - ay, uz = bz - az;
            float vx = cx - ax, vy = cy - ay, vz = cz - az;
            float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            double a = 0.5 * Math.sqrt((double) nx * nx + (double) ny * ny + (double) nz * nz);
            if (!Double.isFinite(a) || a < 1e-12) a = 0;
            area[t] = (float) a;
            total += a; cum[t] = total;
        }
        if (total <= 0) {
            // degenerate mesh → point fallback
            GaussianSplatStore.SplatSet p = samplePoints(m, target, seed, cb);
            return p;
        }
        Rng rng = new Rng(seed);
        float diag = Math.max(1e-4f, m.diag);
        float minS = diag * 0.0008f, maxS = diag * 0.022f;
        for (int i = 0; i < target; i++) {
            double r = rng.nextDouble() * total;
            int lo = 0, hi = nt - 1;
            while (lo < hi) { int mid = (lo + hi) >>> 1; if (cum[mid] < r) lo = mid + 1; else hi = mid; }
            int t = lo;
            float r1 = rng.nextFloat(), r2 = rng.nextFloat();
            if (r1 + r2 > 1f) { r1 = 1f - r1; r2 = 1f - r2; }
            float w0 = 1f - r1 - r2, w1 = r1, w2 = r2;
            int ia = m.idx[t * 3], ib = m.idx[t * 3 + 1], ic = m.idx[t * 3 + 2];
            int a3 = ia * 3, b3 = ib * 3, c3 = ic * 3, o3 = i * 3;
            float x = w0 * m.pos[a3] + w1 * m.pos[b3] + w2 * m.pos[c3];
            float y = w0 * m.pos[a3 + 1] + w1 * m.pos[b3 + 1] + w2 * m.pos[c3 + 1];
            float z = w0 * m.pos[a3 + 2] + w1 * m.pos[b3 + 2] + w2 * m.pos[c3 + 2];
            s.xyz[o3] = x; s.xyz[o3 + 1] = y; s.xyz[o3 + 2] = z;
            float rr = w0 * m.rgb[a3] + w1 * m.rgb[b3] + w2 * m.rgb[c3];
            float gg = w0 * m.rgb[a3 + 1] + w1 * m.rgb[b3 + 1] + w2 * m.rgb[c3 + 1];
            float bb = w0 * m.rgb[a3 + 2] + w1 * m.rgb[b3 + 2] + w2 * m.rgb[c3 + 2];
            s.rgb[o3] = clamp(rr, 0f, 1f); s.rgb[o3 + 1] = clamp(gg, 0f, 1f); s.rgb[o3 + 2] = clamp(bb, 0f, 1f);
            float nx = w0 * m.nrm[a3] + w1 * m.nrm[b3] + w2 * m.nrm[c3];
            float ny = w0 * m.nrm[a3 + 1] + w1 * m.nrm[b3 + 1] + w2 * m.nrm[c3 + 1];
            float nz = w0 * m.nrm[a3 + 2] + w1 * m.nrm[b3 + 2] + w2 * m.nrm[c3 + 2];
            float nl = norm3(nx, ny, nz);
            if (nl < 1e-6f) {
                // face normal
                float ux = m.pos[b3] - m.pos[a3], uy = m.pos[b3 + 1] - m.pos[a3 + 1], uz = m.pos[b3 + 2] - m.pos[a3 + 2];
                float vx = m.pos[c3] - m.pos[a3], vy = m.pos[c3 + 1] - m.pos[a3 + 1], vz = m.pos[c3 + 2] - m.pos[a3 + 2];
                nx = uy * vz - uz * vy; ny = uz * vx - ux * vz; nz = ux * vy - uy * vx;
                nl = norm3(nx, ny, nz);
                if (nl < 1e-6f) { nx = 0; ny = 0; nz = 1; nl = 1; }
            }
            nx /= nl; ny /= nl; nz /= nl;
            s.normal[o3] = nx; s.normal[o3 + 1] = ny; s.normal[o3 + 2] = nz;
            float sc = clamp(0.4f * (float) Math.sqrt(area[t]), minS, maxS);
            s.scale[i] = sc;
            s.opacity[i] = 0.85f + 0.10f * rng.nextFloat();
            quatFromZToNormal(nx, ny, nz, s.quat, i * 4);
        }
        computeBounds(s, m.pos, m.vCount);
        if (cb != null) cb.onProgress("采样完成", target, target);
        return s;
    }

    private static void quatFromZToNormal(float nx, float ny, float nz, float[] q, int o) {
        // shortest arc from (0,0,1) to n; q=(x,y,z,w)
        float w = 1f + nz;
        float x = -ny, y = nx, z = 0f;
        if (w < 1e-5f) { // ~180° around X
            q[o] = 1f; q[o + 1] = 0f; q[o + 2] = 0f; q[o + 3] = 0f; return;
        }
        float l = (float) Math.sqrt(x * x + y * y + z * z + w * w);
        if (l < 1e-8f) { q[o] = 0; q[o + 1] = 0; q[o + 2] = 0; q[o + 3] = 1; return; }
        q[o] = x / l; q[o + 1] = y / l; q[o + 2] = z / l; q[o + 3] = w / l;
    }

    private static GaussianSplatStore.SplatSet samplePoints(MeshData m, int target, long seed, Progress cb) {
        GaussianSplatStore.SplatSet s = new GaussianSplatStore.SplatSet();
        s.count = target;
        s.xyz = new float[target * 3]; s.normal = new float[target * 3]; s.rgb = new float[target * 3];
        s.opacity = new float[target]; s.scale = new float[target]; s.quat = new float[target * 4];
        s.source = "dense_points.ply"; s.fallbackPoints = true;
        Rng rng = new Rng(seed);
        float diag = Math.max(1e-4f, m.diag);
        float sc = diag * 0.0022f;
        float cx = 0, cy = 0, cz = 0;
        for (int i = 0; i < m.vCount; i++) { cx += m.pos[i * 3]; cy += m.pos[i * 3 + 1]; cz += m.pos[i * 3 + 2]; }
        if (m.vCount > 0) { cx /= m.vCount; cy /= m.vCount; cz /= m.vCount; }
        for (int i = 0; i < target; i++) {
            int k = (int) (rng.nextDouble() * m.vCount);
            if (k >= m.vCount) k = m.vCount - 1;
            int k3 = k * 3, o3 = i * 3;
            float x = m.pos[k3], y = m.pos[k3 + 1], z = m.pos[k3 + 2];
            s.xyz[o3] = x; s.xyz[o3 + 1] = y; s.xyz[o3 + 2] = z;
            s.rgb[o3] = clamp(m.rgb[k3], 0f, 1f); s.rgb[o3 + 1] = clamp(m.rgb[k3 + 1], 0f, 1f); s.rgb[o3 + 2] = clamp(m.rgb[k3 + 2], 0f, 1f);
            float nx = x - cx, ny = y - cy, nz = z - cz;
            float nl = norm3(nx, ny, nz);
            if (nl < 1e-6f) { nx = 0; ny = 0; nz = 1; } else { nx /= nl; ny /= nl; nz /= nl; }
            s.normal[o3] = nx; s.normal[o3 + 1] = ny; s.normal[o3 + 2] = nz;
            s.scale[i] = sc;
            s.opacity[i] = 0.82f + 0.08f * rng.nextFloat();
            s.quat[i * 4] = 0f; s.quat[i * 4 + 1] = 0f; s.quat[i * 4 + 2] = 0f; s.quat[i * 4 + 3] = 1f;
        }
        computeBounds(s, m.pos, m.vCount);
        if (cb != null) cb.onProgress("点云采样完成", target, target);
        return s;
    }

    private static void computeBounds(GaussianSplatStore.SplatSet s, float[] srcPos, int srcN) {
        // bounds from sampled positions (the actual splat cloud); fall back to source bounds if empty
        float mnx = Float.MAX_VALUE, mny = Float.MAX_VALUE, mnz = Float.MAX_VALUE;
        float mxx = -Float.MAX_VALUE, mxy = -Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
        for (int i = 0; i < s.count; i++) {
            float x = s.xyz[i * 3], y = s.xyz[i * 3 + 1], z = s.xyz[i * 3 + 2];
            if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) continue;
            mnx = Math.min(mnx, x); mny = Math.min(mny, y); mnz = Math.min(mnz, z);
            mxx = Math.max(mxx, x); mxy = Math.max(mxy, y); mxz = Math.max(mxz, z);
        }
        if (mnx == Float.MAX_VALUE) { mnx = mny = mnz = -1; mxx = mxy = mxz = 1; }
        s.boundsMin = new float[]{mnx, mny, mnz}; s.boundsMax = new float[]{mxx, mxy, mxz};
        s.center = new float[]{(mnx + mxx) * 0.5f, (mny + mxy) * 0.5f, (mnz + mxz) * 0.5f};
        float rx = (mxx - mnx) * 0.5f, ry = (mxy - mny) * 0.5f, rz = (mxz - mnz) * 0.5f;
        s.radius = Math.max(0.05f, (float) Math.sqrt(rx * rx + ry * ry + rz * rz));
    }

    // ------------------------------------------------------------------ binary writers
    private static void writeGsx(File f, GaussianSplatStore.SplatSet s) throws Exception {
        File dir = f.getParentFile(); if (dir != null && !dir.isDirectory()) dir.mkdirs();
        int n = s.count;
        ByteBuffer bb = ByteBuffer.allocate(12 + n * GaussianSplatStore.RECORD_BYTES).order(ByteOrder.LITTLE_ENDIAN);
        bb.put(GaussianSplatStore.GSX_MAGIC.getBytes(StandardCharsets.US_ASCII));
        bb.putInt(GaussianSplatStore.GSX_VERSION);
        bb.putInt(n);
        for (int i = 0; i < n; i++) {
            int o3 = i * 3, o4 = i * 4;
            bb.putFloat(s.xyz[o3]); bb.putFloat(s.xyz[o3 + 1]); bb.putFloat(s.xyz[o3 + 2]);
            bb.putFloat(s.normal[o3]); bb.putFloat(s.normal[o3 + 1]); bb.putFloat(s.normal[o3 + 2]);
            bb.putFloat(s.rgb[o3]); bb.putFloat(s.rgb[o3 + 1]); bb.putFloat(s.rgb[o3 + 2]);
            bb.putFloat(s.opacity[i]); bb.putFloat(s.scale[i]);
            bb.putFloat(s.quat[o4]); bb.putFloat(s.quat[o4 + 1]); bb.putFloat(s.quat[o4 + 2]); bb.putFloat(s.quat[o4 + 3]);
        }
        try (FileOutputStream out = new FileOutputStream(f)) { out.write(bb.array()); }
    }

    private static void writePly(File f, GaussianSplatStore.SplatSet s) throws Exception {
        File dir = f.getParentFile(); if (dir != null && !dir.isDirectory()) dir.mkdirs();
        int n = s.count;
        String header = "ply\n"
                + "format binary_little_endian 1.0\n"
                + "comment Xunjing 3DGSx v1 DERIVED Gaussian splats from dense mesh/points; NOT trained 3DGS; no PSNR\n"
                + "comment standard 3DGS fields: x y z nx ny nz f_dc_0 f_dc_1 f_dc_2 opacity(logit) scale_0..2(log) rot_0..3(unit quat w,x,y,z)\n"
                + "comment f_dc=(rgb/255-0.5)/0.28209479177387814; rgb is linearised only by this affine convention\n"
                + "comment derived data; not validated in gsplat/SuperSplat; research/demo use only\n"
                + "element vertex " + n + "\n"
                + "property float x\nproperty float y\nproperty float z\n"
                + "property float nx\nproperty float ny\nproperty float nz\n"
                + "property float f_dc_0\nproperty float f_dc_1\nproperty float f_dc_2\n"
                + "property float opacity\n"
                + "property float scale_0\nproperty float scale_1\nproperty float scale_2\n"
                + "property float rot_0\nproperty float rot_1\nproperty float rot_2\nproperty float rot_3\n"
                + "end_header\n";
        try (FileOutputStream out = new FileOutputStream(f)) {
            out.write(header.getBytes(StandardCharsets.US_ASCII));
            ByteBuffer bb = ByteBuffer.allocate(n * 17 * 4).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < n; i++) {
                int o3 = i * 3, o4 = i * 4;
                bb.putFloat(s.xyz[o3]); bb.putFloat(s.xyz[o3 + 1]); bb.putFloat(s.xyz[o3 + 2]);
                bb.putFloat(s.normal[o3]); bb.putFloat(s.normal[o3 + 1]); bb.putFloat(s.normal[o3 + 2]);
                bb.putFloat(GaussianSplatStore.rgbToDc(s.rgb[o3]));
                bb.putFloat(GaussianSplatStore.rgbToDc(s.rgb[o3 + 1]));
                bb.putFloat(GaussianSplatStore.rgbToDc(s.rgb[o3 + 2]));
                bb.putFloat(GaussianSplatStore.logit(s.opacity[i]));
                float ls = GaussianSplatStore.logScale(s.scale[i]);
                bb.putFloat(ls); bb.putFloat(ls); bb.putFloat(ls);
                // GSX stores q as (x,y,z,w); standard 3DGS PLY rot_0..3 is scalar-first (w,x,y,z)
                float qx = s.quat[o4], qy = s.quat[o4 + 1], qz = s.quat[o4 + 2], qw = s.quat[o4 + 3];
                float ql = (float) Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
                if (!(ql > 1e-8f)) { qx = 0; qy = 0; qz = 0; qw = 1; ql = 1; }
                bb.putFloat(qw / ql); bb.putFloat(qx / ql); bb.putFloat(qy / ql); bb.putFloat(qz / ql);
            }
            out.write(bb.array());
        }
    }

    // ------------------------------------------------------------------ meta
    private static JSONObject buildMeta(Context ctx, GaussianSplatStore.Inputs in, MeshData mesh,
                                        GaussianSplatStore.SplatSet s, int target, long seed,
                                        String method, boolean fallback, long buildMs,
                                        File gsx, File ply) throws Exception {
        JSONObject m = new JSONObject();
        m.put("schema", GaussianSplatStore.SCHEMA);
        m.put("ply_schema", GaussianSplatStore.PLY_SCHEMA);
        m.put("version", "1.0");
        m.put("app_version", BuildConfig.VERSION_NAME);
        m.put("created_utc_ms", System.currentTimeMillis());
        m.put("world_id", in.worldId);
        m.put("map_id", in.mapId);
        m.put("count", s.count);
        m.put("target_count", target);
        m.put("source_geometry", s.source);
        m.put("source", s.source);
        m.put("derived_from", s.source);
        m.put("source_file", new File(in.denseDir, s.source).getAbsolutePath());
        m.put("source_vertices", mesh.vCount);
        m.put("source_triangles", mesh.tCount);
        m.put("source_points", mesh.vCount);
        m.put("source_diag", mesh.diag);
        m.put("method", method);
        m.put("derived", true);
        m.put("trained", false);
        m.put("not_trained_3dgs", true);
        m.put("no_psnr", true);
        m.put("novel_view_synthesis", false);
        m.put("sampling", new JSONObject()
                .put("seed", seed)
                .put("target_formula", fallback ? "min(80000,max(30000,points*2))" : "min(80000,max(30000,triangles*2))")
                .put("area_weighted", !fallback)
                .put("fallback_points", fallback)
                .put("quat", "shortest arc local +Z → vertex/face normal; (x,y,z,w)"));
        // scale/opacity stats
        float[] sorted = Arrays.copyOf(s.scale, s.count); Arrays.sort(sorted);
        float minSc = sorted[0], maxSc = sorted[s.count - 1], medSc = sorted[s.count / 2];
        double sum = 0; for (float v : sorted) sum += v;
        float meanSc = (float) (sum / Math.max(1, s.count));
        float minOp = 1f, maxOp = 0f; double opSum = 0;
        for (int i = 0; i < s.count; i++) { float o = s.opacity[i]; minOp = Math.min(minOp, o); maxOp = Math.max(maxOp, o); opSum += o; }
        m.put("scale_stats", new JSONObject().put("min", minSc).put("median", medSc).put("mean", meanSc).put("max", maxSc).put("unit", "VO relative_unit"));
        m.put("opacity_stats", new JSONObject().put("min", minOp).put("mean", opSum / Math.max(1, s.count)).put("max", maxOp));
        m.put("bounds_min", new JSONArray().put(s.boundsMin[0]).put(s.boundsMin[1]).put(s.boundsMin[2]));
        m.put("bounds_max", new JSONArray().put(s.boundsMax[0]).put(s.boundsMax[1]).put(s.boundsMax[2]));
        m.put("center", new JSONArray().put(s.center[0]).put(s.center[1]).put(s.center[2]));
        m.put("radius", s.radius);
        m.put("unit", "VO world relative_unit (non-metric)");
        m.put("gsx", new JSONObject().put("file", GaussianSplatStore.GSX_FILE).put("bytes", gsx.length()).put("sha256", GaussianSplatStore.sha256(gsx))
                .put("magic", GaussianSplatStore.GSX_MAGIC).put("version", GaussianSplatStore.GSX_VERSION).put("record_floats", GaussianSplatStore.RECORD_FLOATS)
                .put("layout", "x,y,z,nx,ny,nz,r,g,b,opacity,scale,qx,qy,qz,qw (float32 LE; rgb 0..1)"));
        m.put("ply", new JSONObject().put("file", GaussianSplatStore.PLY_FILE).put("bytes", ply.length()).put("sha256", GaussianSplatStore.sha256(ply))
                .put("format", "binary_little_endian").put("fields", "x,y,z,nx,ny,nz,f_dc_0,f_dc_1,f_dc_2,opacity,scale_0,scale_1,scale_2,rot_0,rot_1,rot_2,rot_3")
                .put("f_dc", "(rgb/255-0.5)/0.28209479177387814").put("opacity", "logit(0.85..0.95)").put("scale", "log(0.4*sqrt(triArea) clamp)")
                .put("rot", "unit quaternion scalar-first (rot_0=w, rot_1=x, rot_2=y, rot_3=z), local +Z→normal").put("f_rest", "omitted (no spherical harmonics)")
                .put("tested_in", "NONE — not imported in gsplat/SuperSplat; field layout follows common 3DGS PLY schema")
                .put("license_note", "Derived from the user's on-device dense output; no trained 3DGS weights. Research/demo; not mapping/safety."));
        m.put("build_ms", buildMs);
        m.put("build_log_tag", "GS3D_BUILD");
        m.put("limits", new JSONArray()
                .put("DERIVED splats, NOT trained 3DGS: no multi-view photometric optimisation, no densification/pruning, no anisotropic covariance, no SH")
                .put("No novel-view synthesis / PSNR / LPIPS evaluation")
                .put("Isotropic scale=0.4*sqrt(triangle area) clamped; opacity 0.85–0.95; normals from smooth vertex normals; heuristic")
                .put("Point-sprite viewer approximates Gaussians with radial alpha; no per-splat depth sorting/covariance projection")
                .put("Dense mesh holes / resolution / noise propagate; no hole filling")
                .put("3DGS PLY field layout not tested in gsplat/SuperSplat; some tools may require f_rest or different conventions")
                .put("VO relative units, non-metric; not for navigation/safety"));
        m.put("not_claimed", new JSONArray()
                .put("not trained 3DGS").put("no PSNR").put("no real-time novel view").put("no metric scale").put("not a replacement for dense mesh")
                .put("not validated in external 3DGS renderers"));
        return m;
    }

    // ------------------------------------------------------------------ PLY parser
    private static final class MeshData {
        int vCount = 0, tCount = 0;
        float[] pos = new float[0], nrm = new float[0], rgb = new float[0];
        int[] idx = new int[0];
        boolean normalsPresent = false, colorsPresent = false;
        float diag = 1f;
    }

    private static int typeSize(String t) {
        switch (t) {
            case "char": case "int8": case "uchar": case "uint8": return 1;
            case "short": case "int16": case "ushort": case "uint16": return 2;
            case "int": case "int32": case "uint": case "uint32": case "float": case "float32": return 4;
            case "double": case "float64": return 8;
            default: return 4;
        }
    }
    private static float readScalar(ByteBuffer bb, String t) {
        switch (t) {
            case "char": case "int8": return bb.get();
            case "uchar": case "uint8": return bb.get() & 0xff;
            case "short": case "int16": return bb.getShort();
            case "ushort": case "uint16": return bb.getShort() & 0xffff;
            case "int": case "int32": return bb.getInt();
            case "uint": case "uint32": return bb.getInt() & 0xffffffffL;
            case "double": case "float64": return (float) bb.getDouble();
            case "float": case "float32":
            default: return bb.getFloat();
        }
    }

    private static MeshData parsePly(File f) throws Exception {
        byte[] data = readAll(f);
        int hEnd = -1;
        for (int i = 0; i + 10 <= data.length; i++) {
            if (data[i] == 'e' && data[i + 1] == 'n' && data[i + 2] == 'd' && data[i + 3] == '_') { hEnd = i; break; }
        }
        if (hEnd < 0) throw new IllegalArgumentException("PLY header end not found");
        int body = hEnd;
        while (body < data.length && data[body] != '\n') body++;
        body++;
        String header = new String(data, 0, hEnd, StandardCharsets.ISO_8859_1);
        String[] lines = header.split("\\r?\\n");
        boolean le = false, hasFaces = false;
        int vCount = 0, fCount = 0;
        String[] vNames = new String[0], vTypes = new String[0];
        String faceCountType = "uchar", faceIdxType = "int";
        for (String raw : lines) {
            String ln = raw.trim();
            if (ln.startsWith("format ")) le = ln.contains("binary_little_endian");
            else if (ln.startsWith("element vertex ")) vCount = Integer.parseInt(ln.substring("element vertex ".length()).trim());
            else if (ln.startsWith("element face ")) { fCount = Integer.parseInt(ln.substring("element face ".length()).trim()); hasFaces = true; }
            else if (ln.startsWith("property ") && ln.contains("list ")) {
                String[] tk = ln.split("\\s+");
                if (tk.length >= 5) { faceCountType = tk[2]; faceIdxType = tk[3]; }
            }
        }
        // vertex property lines must be read in order, only under element vertex
        ArrayList<String> vn = new ArrayList<>(), vt = new ArrayList<>();
        boolean inVertex = false;
        for (String raw : lines) {
            String ln = raw.trim();
            if (ln.startsWith("element vertex ")) { inVertex = true; continue; }
            if (ln.startsWith("element ")) { inVertex = false; continue; }
            if (inVertex && ln.startsWith("property ") && !ln.contains("list ")) {
                String[] tk = ln.split("\\s+");
                if (tk.length >= 3) { vt.add(tk[1]); vn.add(tk[2]); }
            }
        }
        if (!le) throw new IllegalArgumentException("only binary_little_endian PLY is supported");
        vNames = vn.toArray(new String[0]); vTypes = vt.toArray(new String[0]);
        int stride = 0;
        for (String t : vTypes) stride += typeSize(t);
        if (vCount < 1 || stride <= 0 || body + vCount * stride > data.length) throw new IllegalArgumentException("bad vertex block v=" + vCount + " stride=" + stride + " bytes=" + data.length);
        MeshData m = new MeshData();
        m.vCount = vCount; m.pos = new float[vCount * 3]; m.nrm = new float[vCount * 3]; m.rgb = new float[vCount * 3];
        boolean hasNx = false, hasNy = false, hasNz = false, hasCol = false;
        for (int i = 0; i < vCount; i++) {
            int off = body + i * stride;
            ByteBuffer bb = ByteBuffer.wrap(data, off, stride).order(ByteOrder.LITTLE_ENDIAN);
            float r = 0.8f, g = 0.8f, b = 0.8f;
            boolean cr = false, cg = false, cb = false;
            for (int p = 0; p < vNames.length; p++) {
                float val = readScalar(bb, vTypes[p]);
                String nm = vNames[p].toLowerCase(Locale.US);
                switch (nm) {
                    case "x": m.pos[i * 3] = val; break;
                    case "y": m.pos[i * 3 + 1] = val; break;
                    case "z": m.pos[i * 3 + 2] = val; break;
                    case "nx": m.nrm[i * 3] = val; hasNx = true; break;
                    case "ny": m.nrm[i * 3 + 1] = val; hasNy = true; break;
                    case "nz": m.nrm[i * 3 + 2] = val; hasNz = true; break;
                    case "red": case "r": r = val / 255f; cr = true; break;
                    case "green": case "g": g = val / 255f; cg = true; break;
                    case "blue": case "b": b = val / 255f; cb = true; break;
                    default: break;
                }
            }
            if (cr && cg && cb) { m.rgb[i * 3] = r; m.rgb[i * 3 + 1] = g; m.rgb[i * 3 + 2] = b; hasCol = true; }
            else { m.rgb[i * 3] = 0.8f; m.rgb[i * 3 + 1] = 0.8f; m.rgb[i * 3 + 2] = 0.8f; }
            if (!Float.isFinite(m.pos[i * 3]) || !Float.isFinite(m.pos[i * 3 + 1]) || !Float.isFinite(m.pos[i * 3 + 2])) { m.pos[i * 3] = 0; m.pos[i * 3 + 1] = 0; m.pos[i * 3 + 2] = 0; }
        }
        m.normalsPresent = hasNx && hasNy && hasNz;
        m.colorsPresent = hasCol;
        // bounds/diag
        float mnx = Float.MAX_VALUE, mny = Float.MAX_VALUE, mnz = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mxy = -Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
        for (int i = 0; i < vCount; i++) {
            mnx = Math.min(mnx, m.pos[i * 3]); mny = Math.min(mny, m.pos[i * 3 + 1]); mnz = Math.min(mnz, m.pos[i * 3 + 2]);
            mxx = Math.max(mxx, m.pos[i * 3]); mxy = Math.max(mxy, m.pos[i * 3 + 1]); mxz = Math.max(mxz, m.pos[i * 3 + 2]);
        }
        m.diag = Math.max(1e-4f, norm3(mxx - mnx, mxy - mny, mxz - mnz));
        // faces
        if (hasFaces && fCount > 0) {
            int fOff = body + vCount * stride;
            ByteBuffer fb = ByteBuffer.wrap(data, fOff, data.length - fOff).order(ByteOrder.LITTLE_ENDIAN);
            ArrayList<int[]> tris = new ArrayList<>();
            for (int fi = 0; fi < fCount; fi++) {
                int n = (int) readScalar(fb, faceCountType);
                if (n < 3 || n > 16) { for (int k = 0; k < n; k++) readScalar(fb, faceIdxType); continue; }
                int[] v = new int[n];
                for (int k = 0; k < n; k++) v[k] = (int) readScalar(fb, faceIdxType);
                for (int k = 1; k + 1 < n; k++) {
                    int a = v[0], b = v[k], c = v[k + 1];
                    if (a >= 0 && b >= 0 && c >= 0 && a < vCount && b < vCount && c < vCount) tris.add(new int[]{a, b, c});
                }
            }
            m.tCount = tris.size();
            m.idx = new int[m.tCount * 3];
            for (int i = 0; i < m.tCount; i++) { int[] t = tris.get(i); m.idx[i * 3] = t[0]; m.idx[i * 3 + 1] = t[1]; m.idx[i * 3 + 2] = t[2]; }
            // compute normals if missing/zero
            if (!m.normalsPresent) {
                float[] acc = new float[vCount * 3];
                for (int t = 0; t < m.tCount; t++) {
                    int ia = m.idx[t * 3], ib = m.idx[t * 3 + 1], ic = m.idx[t * 3 + 2];
                    float ux = m.pos[ib * 3] - m.pos[ia * 3], uy = m.pos[ib * 3 + 1] - m.pos[ia * 3 + 1], uz = m.pos[ib * 3 + 2] - m.pos[ia * 3 + 2];
                    float vx = m.pos[ic * 3] - m.pos[ia * 3], vy = m.pos[ic * 3 + 1] - m.pos[ia * 3 + 1], vz = m.pos[ic * 3 + 2] - m.pos[ia * 3 + 2];
                    float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                    for (int v : new int[]{ia, ib, ic}) { acc[v * 3] += nx; acc[v * 3 + 1] += ny; acc[v * 3 + 2] += nz; }
                }
                for (int i = 0; i < vCount; i++) {
                    float l = norm3(acc[i * 3], acc[i * 3 + 1], acc[i * 3 + 2]);
                    if (l > 1e-8f) { m.nrm[i * 3] = acc[i * 3] / l; m.nrm[i * 3 + 1] = acc[i * 3 + 1] / l; m.nrm[i * 3 + 2] = acc[i * 3 + 2] / l; }
                    else { m.nrm[i * 3] = 0; m.nrm[i * 3 + 1] = 0; m.nrm[i * 3 + 2] = 1; }
                }
            }
        } else {
            m.tCount = 0; m.idx = new int[0];
            if (!m.normalsPresent) {
                float cx = 0, cy = 0, cz = 0;
                for (int i = 0; i < vCount; i++) { cx += m.pos[i * 3]; cy += m.pos[i * 3 + 1]; cz += m.pos[i * 3 + 2]; }
                cx /= vCount; cy /= vCount; cz /= vCount;
                for (int i = 0; i < vCount; i++) {
                    float nx = m.pos[i * 3] - cx, ny = m.pos[i * 3 + 1] - cy, nz = m.pos[i * 3 + 2] - cz;
                    float l = norm3(nx, ny, nz);
                    if (l > 1e-8f) { m.nrm[i * 3] = nx / l; m.nrm[i * 3 + 1] = ny / l; m.nrm[i * 3 + 2] = nz / l; }
                    else { m.nrm[i * 3] = 0; m.nrm[i * 3 + 1] = 0; m.nrm[i * 3 + 2] = 1; }
                }
            }
        }
        return m;
    }

    private static byte[] readAll(File f) throws Exception {
        try (java.io.FileInputStream in = new java.io.FileInputStream(f)) {
            long len = f.length();
            if (len > 80L * 1024 * 1024) throw new IllegalArgumentException("PLY too large: " + len);
            byte[] b = new byte[(int) len];
            int off = 0, n;
            while (off < b.length && (n = in.read(b, off, b.length - off)) > 0) off += n;
            return b;
        }
    }
}
