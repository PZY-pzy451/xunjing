package com.xunjing.slam;

import android.opengl.GLES20;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;

/**
 * Shared GLES2 drawing for the live transparent overlay and the offline 3D map
 * viewer.  Everything is drawn in "world" coordinates (monocular relative
 * units); the OrbitCamera MVP maps them to clip space.  No textures, no network.
 */
public final class MonoGLDraw {
    private static final String VS_LINE =
            "uniform mat4 uMVP; attribute vec3 aPos; attribute vec4 aColor; varying vec4 vColor;" +
            "void main(){ gl_Position = uMVP * vec4(aPos,1.0); vColor = aColor; }";
    private static final String VS_POINT3 =
            "uniform mat4 uMVP; uniform float uScale; attribute vec3 aPos; attribute vec4 aColor; attribute float aSize; varying vec4 vColor;" +
            "void main(){ gl_Position = uMVP * vec4(aPos,1.0); gl_PointSize = aSize * uScale; vColor = aColor; }";
    private static final String VS_POINT2 =
            "uniform vec2 uRes; attribute vec2 aPos; attribute vec4 aColor; attribute float aSize; varying vec4 vColor;" +
            "void main(){ vec2 n = vec2(aPos.x/uRes.x*2.0-1.0, 1.0-aPos.y/uRes.y*2.0); gl_Position = vec4(n,0.0,1.0); gl_PointSize = aSize; vColor = aColor; }";
    private static final String FS =
            "precision mediump float; varying vec4 vColor; void main(){ gl_FragColor = vColor; }";

    private final int lineProg, point3Prog, point2Prog;
    private final int lineMvp, linePos, lineCol;
    private final int p3Mvp, p3Scale, p3Pos, p3Col, p3Size;
    private final int p2Res, p2Pos, p2Col, p2Size;

    public MonoGLDraw() {
        lineProg = program(VS_LINE, FS);
        point3Prog = program(VS_POINT3, FS);
        point2Prog = program(VS_POINT2, FS);
        lineMvp = GLES20.glGetUniformLocation(lineProg, "uMVP");
        linePos = GLES20.glGetAttribLocation(lineProg, "aPos");
        lineCol = GLES20.glGetAttribLocation(lineProg, "aColor");
        p3Mvp = GLES20.glGetUniformLocation(point3Prog, "uMVP");
        p3Scale = GLES20.glGetUniformLocation(point3Prog, "uScale");
        p3Pos = GLES20.glGetAttribLocation(point3Prog, "aPos");
        p3Col = GLES20.glGetAttribLocation(point3Prog, "aColor");
        p3Size = GLES20.glGetAttribLocation(point3Prog, "aSize");
        p2Res = GLES20.glGetUniformLocation(point2Prog, "uRes");
        p2Pos = GLES20.glGetAttribLocation(point2Prog, "aPos");
        p2Col = GLES20.glGetAttribLocation(point2Prog, "aColor");
        p2Size = GLES20.glGetAttribLocation(point2Prog, "aSize");
    }

    private static int shader(int type, String src) {
        int s = GLES20.glCreateShader(type);
        GLES20.glShaderSource(s, src);
        GLES20.glCompileShader(s);
        int[] ok = new int[1];
        GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) {
            String log = GLES20.glGetShaderInfoLog(s);
            GLES20.glDeleteShader(s);
            throw new RuntimeException("shader compile failed: " + log);
        }
        return s;
    }

    private static int program(String vs, String fs) {
        int v = shader(GLES20.GL_VERTEX_SHADER, vs), f = shader(GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v); GLES20.glAttachShader(p, f); GLES20.glLinkProgram(p);
        int[] ok = new int[1];
        GLES20.glGetProgramiv(p, GLES20.GL_LINK_STATUS, ok, 0);
        if (ok[0] == 0) {
            String log = GLES20.glGetProgramInfoLog(p);
            GLES20.glDeleteProgram(p);
            throw new RuntimeException("program link failed: " + log);
        }
        GLES20.glDeleteShader(v); GLES20.glDeleteShader(f);
        return p;
    }

    private static FloatBuffer buf(float[] a) {
        FloatBuffer b = ByteBuffer.allocateDirect(a.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer();
        b.put(a); b.position(0); return b;
    }

    private static float[] rgba(int packed, float a) {
        return new float[]{((packed >> 16) & 0xff) / 255f, ((packed >> 8) & 0xff) / 255f, (packed & 0xff) / 255f, a};
    }

    // ---- primitive batches ----
    private void lines(float[] data, float[] mvp, int count) {
        if (count <= 0 || data.length < count * 7) return;
        GLES20.glUseProgram(lineProg);
        GLES20.glUniformMatrix4fv(lineMvp, 1, false, mvp, 0);
        FloatBuffer b = buf(data);
        GLES20.glEnableVertexAttribArray(linePos);
        GLES20.glVertexAttribPointer(linePos, 3, GLES20.GL_FLOAT, false, 28, b);
        b.position(3);
        GLES20.glEnableVertexAttribArray(lineCol);
        GLES20.glVertexAttribPointer(lineCol, 4, GLES20.GL_FLOAT, false, 28, b);
        GLES20.glDrawArrays(GLES20.GL_LINES, 0, count);
        GLES20.glDisableVertexAttribArray(linePos);
        GLES20.glDisableVertexAttribArray(lineCol);
    }

    /** Draw a scene (map points, semantic points, trajectory, object boxes, world axes, frustum) into the current viewport. */
    public void drawScene(Mono3DScene s, float[] mvp, int vx, int vy, int vw, int vh, float pointScale, boolean full) {
        if (s == null) return;
        GLES20.glViewport(vx, vy, vw, vh);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST);
        GLES20.glDepthMask(true);
        GLES20.glClear(GLES20.GL_DEPTH_BUFFER_BIT);
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        // ---- v3.0 planes: translucent fill + outlines + wire grid (drawn first, depth-write off) ----
        if (s.showPlanes && s.planeCount > 0) drawPlaneLayers(s, mvp);

        final float limit2 = s.radius * s.radius * 4.6f;
        // ---- 3D point cloud + semantic points + object centres ----
        int maxPts = s.pts.length / 3, maxSem = s.semPts.length / 3, objs = s.objLabels.length;
        int est = maxPts + maxSem + objs + 3 * 9 + (s.trajectoryPoses / 6 + 2);
        float[] pdata = new float[Math.max(1, est) * 8];
        int n = 0;
        if (s.showPoints) for (int i = 0; i < maxPts; i++) {
            float x = s.pts[3 * i], y = s.pts[3 * i + 1], z = s.pts[3 * i + 2];
            float dx = x - s.center[0], dy = y - s.center[1], dz = z - s.center[2];
            if (dx * dx + dy * dy + dz * dz > limit2) continue;
            int o = n * 8;
            pdata[o] = x; pdata[o + 1] = y; pdata[o + 2] = z; pdata[o + 3] = 0.93f; pdata[o + 4] = 0.96f; pdata[o + 5] = 1f; pdata[o + 6] = 0.78f; pdata[o + 7] = full ? 3.2f : 2.2f;
            n++;
        }
        if (s.showSemantics) for (int i = 0; i < maxSem; i++) {
            float x = s.semPts[3 * i], y = s.semPts[3 * i + 1], z = s.semPts[3 * i + 2];
            float dx = x - s.center[0], dy = y - s.center[1], dz = z - s.center[2];
            if (dx * dx + dy * dy + dz * dz > limit2) continue;
            int c = i < s.semColors.length ? s.semColors[i] : 0x34D399;
            float[] col = rgba(c, 1f);
            int o = n * 8;
            pdata[o] = x; pdata[o + 1] = y; pdata[o + 2] = z;
            pdata[o + 3] = col[0]; pdata[o + 4] = col[1]; pdata[o + 5] = col[2]; pdata[o + 6] = 1f; pdata[o + 7] = full ? 5.5f : 3.6f;
            n++;
        }
        if (s.showSemantics) for (int i = 0; i < objs; i++) {
            int c = i < s.objColors.length ? s.objColors[i] : 0xF3B54A;
            float[] col = rgba(c, 1f);
            // object centre as a bright diamond-ish blob (large point) ringed by a box wireframe below
            int o = n * 8;
            pdata[o] = s.objCenters[3 * i]; pdata[o + 1] = s.objCenters[3 * i + 1]; pdata[o + 2] = s.objCenters[3 * i + 2];
            pdata[o + 3] = col[0]; pdata[o + 4] = col[1]; pdata[o + 5] = col[2]; pdata[o + 6] = 1f; pdata[o + 7] = full ? 13f : 7f;
            n++;
        }
        // Dotted world axes (X red / Y green / Z blue) + trajectory samples: guaranteed visible
        // even on GLES implementations that clamp glLineWidth to 1px.
        final float axLen = s.radius * 0.5f;
        for (int k = 0; k < 3; k++) {
            for (int j = 1; j <= 9; j++) {
                float t = j / 9f;
                int o = n * 8;
                pdata[o] = k == 0 ? axLen * t : 0f; pdata[o + 1] = k == 1 ? axLen * t : 0f; pdata[o + 2] = k == 2 ? axLen * t : 0f;
                pdata[o + 3] = k == 0 ? 1f : (k == 1 ? 0.32f : 0.32f);
                pdata[o + 4] = k == 1 ? 1f : (k == 0 ? 0.32f : 0.55f);
                pdata[o + 5] = k == 2 ? 1f : (k == 0 ? 0.32f : 0.45f);
                pdata[o + 6] = 1f; pdata[o + 7] = full ? (5.2f + j * 0.35f) : 3.2f;
                n++;
            }
        }
        if (s.showTraj) for (int i = 0; i < s.trajectoryPoses; i += 6) {
            int o = n * 8;
            pdata[o] = s.traj[3 * i]; pdata[o + 1] = s.traj[3 * i + 1]; pdata[o + 2] = s.traj[3 * i + 2];
            pdata[o + 3] = 0.18f; pdata[o + 4] = 0.90f; pdata[o + 5] = 0.80f; pdata[o + 6] = 1f; pdata[o + 7] = full ? 6.5f : 3.4f;
            n++;
        }
        if (n > 0) {
            GLES20.glUseProgram(point3Prog);
            GLES20.glUniformMatrix4fv(p3Mvp, 1, false, mvp, 0);
            GLES20.glUniform1f(p3Scale, pointScale);
            int count = n;
            FloatBuffer b = buf(pdata);
            GLES20.glEnableVertexAttribArray(p3Pos);
            GLES20.glVertexAttribPointer(p3Pos, 3, GLES20.GL_FLOAT, false, 32, b);
            b.position(3); GLES20.glEnableVertexAttribArray(p3Col);
            GLES20.glVertexAttribPointer(p3Col, 4, GLES20.GL_FLOAT, false, 32, b);
            b.position(7); GLES20.glEnableVertexAttribArray(p3Size);
            GLES20.glVertexAttribPointer(p3Size, 1, GLES20.GL_FLOAT, false, 32, b);
            GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
            GLES20.glDisableVertexAttribArray(p3Pos); GLES20.glDisableVertexAttribArray(p3Col); GLES20.glDisableVertexAttribArray(p3Size);
        }

        // ---- line batches: trajectory (teal), axes (RGB), object boxes, camera frustum (amber) ----
        int estL = Math.max(1, (s.trajectoryPoses > 1 ? s.trajectoryPoses - 1 : 0) + 3 + objs * 12 + 9);
        float[] ldata = new float[estL * 14];
        int ln = 0;
        // trajectory as GL_LINES pairs
        if (s.showTraj) for (int i = 0; i + 1 < s.trajectoryPoses; i++) {
            int o = ln * 14;
            ldata[o] = s.traj[3 * i]; ldata[o + 1] = s.traj[3 * i + 1]; ldata[o + 2] = s.traj[3 * i + 2]; ldata[o + 3] = 0.18f; ldata[o + 4] = 0.90f; ldata[o + 5] = 0.80f; ldata[o + 6] = 1f;
            ldata[o + 7] = s.traj[3 * i + 3]; ldata[o + 8] = s.traj[3 * i + 4]; ldata[o + 9] = s.traj[3 * i + 5]; ldata[o + 10] = 0.18f; ldata[o + 11] = 0.90f; ldata[o + 12] = 0.80f; ldata[o + 13] = 1f;
            ln++;
        }
        // world axes: X red, Y green, Z blue
        final float ax = s.radius * 0.5f;
        float[][] axes = {{ax, 0, 0, 1f, 0.32f, 0.32f}, {0, ax, 0, 0.32f, 1f, 0.45f}, {0, 0, ax, 0.32f, 0.55f, 1f}};
        for (float[] a : axes) {
            int o = ln * 14;
            ldata[o] = 0; ldata[o + 1] = 0; ldata[o + 2] = 0; ldata[o + 3] = a[3]; ldata[o + 4] = a[4]; ldata[o + 5] = a[5]; ldata[o + 6] = 1f;
            ldata[o + 7] = a[0]; ldata[o + 8] = a[1]; ldata[o + 9] = a[2]; ldata[o + 10] = a[3]; ldata[o + 11] = a[4]; ldata[o + 12] = a[5]; ldata[o + 13] = 1f;
            ln++;
        }
        // object wireframe boxes (from bbox_min/bbox_max)
        if (s.showSemantics) for (int i = 0; i < objs; i++) {
            int c = i < s.objColors.length ? s.objColors[i] : 0xF3B54A;
            float[] col = rgba(c, 0.95f);
            float[] b = new float[6];
            System.arraycopy(s.objBounds, i * 6, b, 0, 6);
            // clamp exaggerated extents so boxes stay readable
            float[] ctr = {s.objCenters[3 * i], s.objCenters[3 * i + 1], s.objCenters[3 * i + 2]};
            for (int k = 0; k < 3; k++) {
                float lim = Math.max(s.radius * 0.35f, 0.2f);
                b[k] = Math.max(b[k], ctr[k] - lim); b[3 + k] = Math.min(b[3 + k], ctr[k] + lim);
            }
            float[][] corners = {{b[0], b[1], b[2]}, {b[3], b[1], b[2]}, {b[3], b[4], b[2]}, {b[0], b[4], b[2]},
                    {b[0], b[1], b[5]}, {b[3], b[1], b[5]}, {b[3], b[4], b[5]}, {b[0], b[4], b[5]}};
            int[][] edges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
            for (int[] e : edges) {
                int o = ln * 14;
                float[] p = corners[e[0]], q = corners[e[1]];
                ldata[o] = p[0]; ldata[o + 1] = p[1]; ldata[o + 2] = p[2]; ldata[o + 3] = col[0]; ldata[o + 4] = col[1]; ldata[o + 5] = col[2]; ldata[o + 6] = col[3];
                ldata[o + 7] = q[0]; ldata[o + 8] = q[1]; ldata[o + 9] = q[2]; ldata[o + 10] = col[0]; ldata[o + 11] = col[1]; ldata[o + 12] = col[2]; ldata[o + 13] = col[3];
                ln++;
            }
        }
        // camera frustum at last pose (amber)
        if (s.hasPose) {
            float[] R = s.lastRwc, t = s.lastTwc;
            float fwdX = R[2], fwdY = R[5], fwdZ = R[8];
            float rightX = R[0], rightY = R[3], rightZ = R[6];
            float downX = R[1], downY = R[4], downZ = R[7];
            float d = Math.max(0.08f, s.radius * 0.22f);
            float hw = d * 0.42f, hh = d * 0.32f;
            float[][] C = new float[4][3];
            float[] sx = {-1, 1, 1, -1}, sy = {-1, -1, 1, 1};
            for (int i = 0; i < 4; i++) {
                C[i][0] = t[0] + fwdX * d + rightX * hw * sx[i] + downX * hh * sy[i];
                C[i][1] = t[1] + fwdY * d + rightY * hw * sx[i] + downY * hh * sy[i];
                C[i][2] = t[2] + fwdZ * d + rightZ * hw * sx[i] + downZ * hh * sy[i];
            }
            float[] fc = {0.98f, 0.72f, 0.28f, 1f};
            for (int i = 0; i < 4; i++) {
                int o = ln * 14;
                ldata[o] = t[0]; ldata[o + 1] = t[1]; ldata[o + 2] = t[2]; ldata[o + 3] = fc[0]; ldata[o + 4] = fc[1]; ldata[o + 5] = fc[2]; ldata[o + 6] = 1f;
                ldata[o + 7] = C[i][0]; ldata[o + 8] = C[i][1]; ldata[o + 9] = C[i][2]; ldata[o + 10] = fc[0]; ldata[o + 11] = fc[1]; ldata[o + 12] = fc[2]; ldata[o + 13] = 1f;
                ln++;
                int j = (i + 1) % 4;
                int o2 = ln * 14;
                ldata[o2] = C[i][0]; ldata[o2 + 1] = C[i][1]; ldata[o2 + 2] = C[i][2]; ldata[o2 + 3] = fc[0]; ldata[o2 + 4] = fc[1]; ldata[o2 + 5] = fc[2]; ldata[o2 + 6] = 1f;
                ldata[o2 + 7] = C[j][0]; ldata[o2 + 8] = C[j][1]; ldata[o2 + 9] = C[j][2]; ldata[o2 + 10] = fc[0]; ldata[o2 + 11] = fc[1]; ldata[o2 + 12] = fc[2]; ldata[o2 + 13] = 1f;
                ln++;
            }
        }
        GLES20.glLineWidth(full ? 2.6f : 1.4f);
        lines(ldata, mvp, ln);
        try { drawSpatialLayers(s, mvp, full, pointScale); } catch (Throwable ignored) {}
        if (s.hasPose) {
            // amber frustum corner dots (apex + 4 corners) so the camera frustum is visually obvious
            float[] R = s.lastRwc, t = s.lastTwc;
            float fwdX = R[2], fwdY = R[5], fwdZ = R[8];
            float rightX = R[0], rightY = R[3], rightZ = R[6];
            float downX = R[1], downY = R[4], downZ = R[7];
            float d = Math.max(0.08f, s.radius * 0.22f);
            float hw = d * 0.42f, hh = d * 0.32f;
            float[] fp = new float[5 * 3];
            fp[0] = t[0]; fp[1] = t[1]; fp[2] = t[2];
            float[] sx = {-1, 1, 1, -1}, sy = {-1, -1, 1, 1};
            for (int i = 0; i < 4; i++) {
                fp[(i + 1) * 3] = t[0] + fwdX * d + rightX * hw * sx[i] + downX * hh * sy[i];
                fp[(i + 1) * 3 + 1] = t[1] + fwdY * d + rightY * hw * sx[i] + downY * hh * sy[i];
                fp[(i + 1) * 3 + 2] = t[2] + fwdZ * d + rightZ * hw * sx[i] + downZ * hh * sy[i];
            }
            int[] fc = {0xFFF3B54A, 0xFFF3B54A, 0xFFF3B54A, 0xFFF3B54A, 0xFFF3B54A};
            drawColoredPoints(fp, fc, full ? 9f : 5f, mvp, pointScale);
        }
        GLES20.glDepthMask(true);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
    }

    private void drawColoredPoints(float[] xyz, int[] cols, float size, float[] mvp, float pointScale) {
        int cnt = xyz.length / 3;
        if (cnt <= 0) return;
        float[] d = new float[cnt * 8];
        for (int i = 0; i < cnt; i++) {
            float[] col = rgba(i < cols.length ? cols[i] : 0xFFFFFFFF, 1f);
            int o = i * 8;
            d[o] = xyz[3 * i]; d[o + 1] = xyz[3 * i + 1]; d[o + 2] = xyz[3 * i + 2];
            d[o + 3] = col[0]; d[o + 4] = col[1]; d[o + 5] = col[2]; d[o + 6] = 1f; d[o + 7] = size;
        }
        GLES20.glUseProgram(point3Prog);
        GLES20.glUniformMatrix4fv(p3Mvp, 1, false, mvp, 0);
        GLES20.glUniform1f(p3Scale, pointScale);
        FloatBuffer b = buf(d);
        GLES20.glEnableVertexAttribArray(p3Pos);
        GLES20.glVertexAttribPointer(p3Pos, 3, GLES20.GL_FLOAT, false, 32, b);
        b.position(3); GLES20.glEnableVertexAttribArray(p3Col);
        GLES20.glVertexAttribPointer(p3Col, 4, GLES20.GL_FLOAT, false, 32, b);
        b.position(7); GLES20.glEnableVertexAttribArray(p3Size);
        GLES20.glVertexAttribPointer(p3Size, 1, GLES20.GL_FLOAT, false, 32, b);
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, cnt);
        GLES20.glDisableVertexAttribArray(p3Pos); GLES20.glDisableVertexAttribArray(p3Col); GLES20.glDisableVertexAttribArray(p3Size);
    }

    // ================= v3.0 spatial layers: planes / lines / grid / path =================
    private void triangles(float[] data, float[] mvp, int vCount) {
        if (vCount <= 0 || data.length < vCount * 7) return;
        GLES20.glUseProgram(lineProg);
        GLES20.glUniformMatrix4fv(lineMvp, 1, false, mvp, 0);
        FloatBuffer b = buf(data);
        GLES20.glEnableVertexAttribArray(linePos); GLES20.glVertexAttribPointer(linePos, 3, GLES20.GL_FLOAT, false, 28, b);
        b.position(3); GLES20.glEnableVertexAttribArray(lineCol); GLES20.glVertexAttribPointer(lineCol, 4, GLES20.GL_FLOAT, false, 28, b);
        GLES20.glDrawArrays(GLES20.GL_TRIANGLES, 0, vCount);
        GLES20.glDisableVertexAttribArray(linePos); GLES20.glDisableVertexAttribArray(lineCol);
    }

    private void drawPlaneLayers(Mono3DScene s, float[] mvp) {
        int pc = s.planeCount;
        float[] tri = new float[pc * 6 * 7];
        float[] ol = new float[pc * 12 * 2 * 7]; // 4 edges + 8 midline segments = 12 segments per plane
        int vt = 0, vlo = 0;
        for (int i = 0; i < pc; i++) {
            float[] c = new float[12]; System.arraycopy(s.planeCorners, i * 12, c, 0, 12);
            int rgb = i < s.planeColors.length ? s.planeColors[i] : 0x34D399;
            float r = ((rgb >> 16) & 255) / 255f, g = ((rgb >> 8) & 255) / 255f, bl = (rgb & 255) / 255f;
            int[][] tris = {{0, 1, 2}, {0, 2, 3}};
            for (int[] t : tris) for (int k : t) {
                int o = vt * 7;
                tri[o] = c[3 * k]; tri[o + 1] = c[3 * k + 1]; tri[o + 2] = c[3 * k + 2]; tri[o + 3] = r; tri[o + 4] = g; tri[o + 5] = bl; tri[o + 6] = 0.16f; vt++;
            }
            int[][] edges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
            for (int[] e : edges) {
                int o = vlo * 7;
                triLine(ol, o, c, e[0], r, g, bl, 0.72f); o += 7; triLine(ol, o, c, e[1], r, g, bl, 0.72f); vlo += 2;
            }
            for (float t : new float[]{0.33f, 0.66f}) {
                float[] a = lerp3(c, 0, 3, t), b = lerp3(c, 1, 2, t); int o = vlo * 7;
                pt7(ol, o, a, r, g, bl, 0.32f); o += 7; pt7(ol, o, b, r, g, bl, 0.32f); vlo += 2;
                float[] a2 = lerp3(c, 0, 1, t), b2 = lerp3(c, 3, 2, t); int o2 = vlo * 7;
                pt7(ol, o2, a2, r, g, bl, 0.32f); o2 += 7; pt7(ol, o2, b2, r, g, bl, 0.32f); vlo += 2;
            }
        }
        GLES20.glDepthMask(false);
        triangles(tri, mvp, vt);
        GLES20.glDepthMask(true);
        GLES20.glLineWidth(2.2f);
        lines(ol, mvp, vlo);
    }

    private static float[] lerp3(float[] c, int a, int b, float t) {
        return new float[]{c[3 * a] + (c[3 * b] - c[3 * a]) * t, c[3 * a + 1] + (c[3 * b + 1] - c[3 * a + 1]) * t, c[3 * a + 2] + (c[3 * b + 2] - c[3 * a + 2]) * t};
    }
    private static void pt7(float[] a, int o, float[] p, float r, float g, float b, float al) { a[o] = p[0]; a[o + 1] = p[1]; a[o + 2] = p[2]; a[o + 3] = r; a[o + 4] = g; a[o + 5] = b; a[o + 6] = al; }
    private static void triLine(float[] a, int o, float[] c, int k, float r, float g, float b, float al) { pt7(a, o, new float[]{c[3 * k], c[3 * k + 1], c[3 * k + 2]}, r, g, b, al); }

    private void drawSpatialLayers(Mono3DScene s, float[] mvp, boolean full, float pointScale) {
        // ---- 3D line segments: colored, thick via point sampling ----
        if (s.showLines && s.lineCount > 0) {
            int lc = s.lineCount;
            float[] ld = new float[lc * 2 * 7];
            int n = 0;
            java.util.List<Float> sp = new java.util.ArrayList<>(); java.util.List<Integer> sc = new java.util.ArrayList<>();
            for (int i = 0; i < lc; i++) {
                int rgb = i < s.lineColors.length ? s.lineColors[i] : 0xFFD93D;
                float r = ((rgb >> 16) & 255) / 255f, g = ((rgb >> 8) & 255) / 255f, b = (rgb & 255) / 255f;
                float[] a = {s.lineSegs[i * 6], s.lineSegs[i * 6 + 1], s.lineSegs[i * 6 + 2]}, e = {s.lineSegs[i * 6 + 3], s.lineSegs[i * 6 + 4], s.lineSegs[i * 6 + 5]};
                pt7(ld, n * 7, a, r, g, b, 1f); n++; pt7(ld, n * 7, e, r, g, b, 1f); n++;
                for (int k = 0; k <= 8; k++) {
                    float t = k / 8f; sp.add(a[0] + (e[0] - a[0]) * t); sp.add(a[1] + (e[1] - a[1]) * t); sp.add(a[2] + (e[2] - a[2]) * t); sc.add(rgb);
                }
            }
            GLES20.glLineWidth(full ? 5f : 2.2f); lines(ld, mvp, n);
            float[] pa = new float[sp.size()]; for (int i = 0; i < pa.length; i++) pa[i] = sp.get(i); int[] ca = new int[sc.size()]; for (int i = 0; i < ca.length; i++) ca[i] = sc.get(i);
            drawColoredPoints(pa, ca, full ? 7.5f : 4.5f, mvp, pointScale);
        }
        // ---- ground grid + occupancy markers ----
        if (s.showGrid && s.hasGrid) {
            int C = s.gridCols, R = s.gridRows; float cu = s.gridCellUnits;
            float[] o = s.gridOrigin, u = s.gridU, v = s.gridV, up = s.gridUp;
            int step = Math.max(1, Math.max(C, R) / 24);
            int maxLines = (C / step + 1 + R / step + 1) * 2 + 4;
            float[] gd = new float[maxLines * 14]; int gn = 0;
            for (int i = 0; i <= C; i += step) {
                int ii = Math.min(C, i); float[] a = gp(o, u, v, ii * cu, 0), b = gp(o, u, v, ii * cu, R * cu);
                gLine(gd, gn++, a, b, 0.20f, 0.78f, 0.70f, 0.42f);
            }
            for (int j = 0; j <= R; j += step) {
                int jj = Math.min(R, j); float[] a = gp(o, u, v, 0, jj * cu), b = gp(o, u, v, C * cu, jj * cu);
                gLine(gd, gn++, a, b, 0.20f, 0.78f, 0.70f, 0.42f);
            }
            float[] border = {0, 0, C * cu, 0, C * cu, R * cu, 0, R * cu, 0, 0};
            for (int k = 0; k < 4; k++) { float[] a = gp(o, u, v, border[2 * k], border[2 * k + 1]), b = gp(o, u, v, border[2 * k + 2], border[2 * k + 3]); gLine(gd, gn++, a, b, 0.35f, 1f, 0.9f, 0.85f); }
            GLES20.glLineWidth(1.8f); lines(gd, mvp, gn);
            // occupied cells: base points + short vertical sticks
            java.util.List<Float> pp = new java.util.ArrayList<>(); java.util.List<Integer> pc = new java.util.ArrayList<>();
            float[] vd = new float[Math.min(400, C * R) * 14]; int vn = 0, shown = 0;
            float hgt = Math.max(0.22f, cu * 0.9f);
            for (int j = 0; j < R && shown < 400; j++) for (int i = 0; i < C && shown < 400; i++) {
                int val = s.gridOcc[j * C + i]; if (val != 2 && val != 3) continue;
                float[] a = gp(o, u, v, (i + 0.5f) * cu, (j + 0.5f) * cu);
                float[] b = {a[0] + up[0] * hgt, a[1] + up[1] * hgt, a[2] + up[2] * hgt};
                int col = val == 2 ? 0xFFB45309 : 0xFF7A2A2A;
                gLine(vd, vn++, a, b, val == 2 ? 0.95f : 0.55f, val == 2 ? 0.48f : 0.22f, val == 2 ? 0.16f : 0.2f, 0.85f);
                pp.add(a[0]); pp.add(a[1]); pp.add(a[2]); pc.add(col); shown++;
            }
            GLES20.glLineWidth(3.2f); lines(vd, mvp, vn);
            if (!pp.isEmpty()) { float[] pa = new float[pp.size()]; for (int i = 0; i < pa.length; i++) pa[i] = pp.get(i); int[] ca = new int[pc.size()]; for (int i = 0; i < ca.length; i++) ca[i] = pc.get(i); drawColoredPoints(pa, ca, full ? 6.5f : 4f, mvp, pointScale); }
        }
        // ---- A* path (bright yellow) + goal marker (cyan) ----
        if (s.showPath && s.hasPath && s.path.length >= 6) {
            int np = s.path.length / 3;
            float[] pd = new float[(np - 1) * 14]; int pn = 0;
            for (int i = 0; i + 1 < np; i++) {
                float[] a = {s.path[3 * i], s.path[3 * i + 1] + 0.03f, s.path[3 * i + 2]}, b = {s.path[3 * i + 3], s.path[3 * i + 4] + 0.03f, s.path[3 * i + 5]};
                gLine(pd, pn++, a, b, 1f, 0.88f, 0.35f, 1f);
            }
            GLES20.glLineWidth(full ? 6f : 2.6f); lines(pd, mvp, pn);
            float[] pa = new float[np * 3]; int[] ca = new int[np];
            for (int i = 0; i < np; i++) { pa[3 * i] = s.path[3 * i]; pa[3 * i + 1] = s.path[3 * i + 1] + 0.03f; pa[3 * i + 2] = s.path[3 * i + 2]; ca[i] = 0xFFFFE066; }
            drawColoredPoints(pa, ca, full ? 7.5f : 4f, mvp, pointScale);
            drawColoredPoints(new float[]{s.path[0], s.path[1] + 0.05f, s.path[2]}, new int[]{0xFFF3B54A}, full ? 14f : 8f, mvp, pointScale);
            drawColoredPoints(new float[]{s.path[3 * (np - 1)], s.path[3 * (np - 1) + 1] + 0.05f, s.path[3 * (np - 1) + 2]}, new int[]{0xFF22D3EE}, full ? 15f : 9f, mvp, pointScale);
        }
    }
    private static float[] gp(float[] o, float[] u, float[] v, float uu, float vv) { return new float[]{o[0] + u[0] * uu + v[0] * vv, o[1] + u[1] * uu + v[1] * vv, o[2] + u[2] * uu + v[2] * vv}; }
    private static void gLine(float[] d, int n, float[] a, float[] b, float r, float g, float bl, float al) {
        int o = n * 14; pt7(d, o, a, r, g, bl, al); pt7(d, o + 7, b, r, g, bl, al);
    }

    /** Draw 2D screen-space point overlay (x,y px; colors packed; fixed pixel size). */
    public void drawPoints2D(float[] xyPx, int[] colors, float[] sizes, int viewW, int viewH) {
        if (xyPx == null || xyPx.length < 2) return;
        int count = Math.min(xyPx.length / 2, colors == null ? xyPx.length / 2 : colors.length);
        if (count <= 0) return;
        float[] d = new float[count * 5];
        for (int i = 0; i < count; i++) {
            int c = colors == null ? 0x2DD4BF : colors[Math.min(i, colors.length - 1)];
            float[] col = rgba(c, 1f);
            int o = i * 5;
            d[o] = xyPx[2 * i]; d[o + 1] = xyPx[2 * i + 1]; d[o + 2] = col[0]; d[o + 3] = col[1]; d[o + 4] = col[2];
        }
        // pack alpha & size separately via different layout: use 7 floats/point for simplicity
        float[] data = new float[count * 7];
        for (int i = 0; i < count; i++) {
            int c = colors == null ? 0x2DD4BF : colors[Math.min(i, colors.length - 1)];
            float[] col = rgba(c, 1f);
            float sz = sizes == null ? 5f : sizes[Math.min(i, sizes.length - 1)];
            int o = i * 7;
            data[o] = xyPx[2 * i]; data[o + 1] = xyPx[2 * i + 1];
            data[o + 2] = col[0]; data[o + 3] = col[1]; data[o + 4] = col[2]; data[o + 5] = col[3]; data[o + 6] = sz;
        }
        GLES20.glViewport(0, 0, viewW, viewH);
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA);
        GLES20.glUseProgram(point2Prog);
        GLES20.glUniform2f(p2Res, viewW, viewH);
        FloatBuffer b = buf(data);
        GLES20.glEnableVertexAttribArray(p2Pos);
        GLES20.glVertexAttribPointer(p2Pos, 2, GLES20.GL_FLOAT, false, 28, b);
        b.position(2); GLES20.glEnableVertexAttribArray(p2Col);
        GLES20.glVertexAttribPointer(p2Col, 4, GLES20.GL_FLOAT, false, 28, b);
        b.position(6); GLES20.glEnableVertexAttribArray(p2Size);
        GLES20.glVertexAttribPointer(p2Size, 1, GLES20.GL_FLOAT, false, 28, b);
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
        GLES20.glDisableVertexAttribArray(p2Pos); GLES20.glDisableVertexAttribArray(p2Col); GLES20.glDisableVertexAttribArray(p2Size);
    }
}
