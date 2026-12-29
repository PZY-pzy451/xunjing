package com.xunjing.slam;

import android.opengl.Matrix;

/** Small orbit camera used by the 3D map viewer (and the live PiP). */
public final class OrbitCamera {
    public float yaw = 0.65f, pitch = 0.42f;
    public float dist = 3.2f;
    public float targetX = 0, targetY = 0, targetZ = 0;
    public float fovDeg = 48f;
    public float radius = 1f;
    public final float[] view = new float[16];
    public final float[] proj = new float[16];
    public final float[] vp = new float[16];
    public int viewportW = 1, viewportH = 1;

    public void setViewport(int w, int h) {
        viewportW = Math.max(1, w); viewportH = Math.max(1, h);
        Matrix.perspectiveM(proj, 0, fovDeg, viewportW / (float) viewportH, 0.05f, 500f);
    }

    public void frame(Mono3DScene s) {
        if (s == null) return;
        targetX = s.center[0]; targetY = s.center[1]; targetZ = s.center[2];
        radius = Math.max(0.05f, s.radius);
        // Fit in BOTH axes: portrait screens are narrow, so fitting only the vertical FOV would
        // push semantic objects off-screen horizontally (they sit beside the trajectory).
        final float aspect = Math.max(0.25f, viewportW / (float) Math.max(1, viewportH));
        final float halfTan = (float) Math.tan(Math.toRadians(fovDeg * 0.5));
        final float fitW = radius / (halfTan * aspect);
        final float fitH = radius / halfTan;
        dist = Math.max(fitW, fitH) * 1.06f;
    }

    public void orbit(float dxPx, float dyPx) {
        yaw -= dxPx * 0.0085f;
        pitch = clamp(pitch + dyPx * 0.0065f, -1.45f, 1.45f);
    }

    public void zoomBy(float factor) {
        dist = clamp(dist * factor, Math.max(0.05f, radius * 0.35f), Math.max(2f, radius * 18f));
    }

    public static float clamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

    public void update() {
        final float cp = (float) Math.cos(pitch), sp = (float) Math.sin(pitch);
        final float cy = (float) Math.cos(yaw), sy = (float) Math.sin(yaw);
        final float ex = targetX + dist * cp * sy;
        final float ey = targetY + dist * sp;
        final float ez = targetZ + dist * cp * cy;
        Matrix.setLookAtM(view, 0, ex, ey, ez, targetX, targetY, targetZ, 0f, 1f, 0f);
        Matrix.multiplyMM(vp, 0, proj, 0, view, 0);
    }

    /** Project world point to viewport pixels. out = {x,y,depth}; returns true if in front & inside. */
    public boolean project(float wx, float wy, float wz, float[] out) {
        final float x = vp[0] * wx + vp[4] * wy + vp[8] * wz + vp[12];
        final float y = vp[1] * wx + vp[5] * wy + vp[9] * wz + vp[13];
        final float w = vp[3] * wx + vp[7] * wy + vp[11] * wz + vp[15];
        if (w <= 1e-5f) return false;
        final float ndcX = x / w, ndcY = y / w;
        out[0] = (ndcX * 0.5f + 0.5f) * viewportW;
        out[1] = (1f - (ndcY * 0.5f + 0.5f)) * viewportH;
        out[2] = w;
        return true;
    }
}
