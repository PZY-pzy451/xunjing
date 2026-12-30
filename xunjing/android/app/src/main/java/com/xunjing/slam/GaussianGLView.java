package com.xunjing.slam;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.util.Log;
import android.view.MotionEvent;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.util.Locale;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * v29-C 3DGSx — GLES2 point-sprite Gaussian splat viewer (approximate, derived splats).
 *
 * <p>Vertex: {@code gl_PointSize = clamp(2*focalPx*scale/viewZ, 1, maxPoint)}. Fragment:
 * radial Gaussian alpha {@code exp(-r²*sharp)} from {@code gl_PointCoord}; additive blend
 * ({@code SRC_ALPHA, ONE}) so ordering is not needed. Dark background. Single-finger orbit,
 * pinch zoom, auto-rotate, reset, FPS. No depth sorting/anisotropic covariance projection —
 * this is a fast approximate viewer for derived isotropic splats, not a trained 3DGS renderer.
 */
public final class GaussianGLView extends GLSurfaceView implements GLSurfaceView.Renderer {
    private static final String TAG = "GaussianGL";
    public final OrbitCamera camera = new OrbitCamera();
    private volatile GaussianSplatStore.SplatSet pending;
    private volatile boolean dirty = true;
    public volatile boolean autoRotate = true;
    private int vw = 1, vh = 1;
    private float focalPx = 1000f, maxPoint = 64f;
    private long fpsWin = 0; private int fpsCount = 0; private int fpsTotal = 0;
    private volatile float fps = 0;
    private float lastX, lastY, lastSpan = 0;
    private long lastTapMs = 0;
    private int vbo = 0, prog = 0, count = 0;
    private int uVP = -1, uV = -1, uPointScale = -1, uMaxPoint = -1, uSharp = -1, uIntensity = -1;
    private int aPos = -1, aColor = -1, aOpacity = -1, aScale = -1;
    private volatile long glBytes = 0;
    private volatile String glNote = "";
    // tunables: additive brightness and gaussian sharpness (tuned for 60k derived splats)
    // v29.1: 0.62 over-saturated when 58k–74k additive splats overlap (AVD screenshot looked white);
    // lower per-splat additive weight preserves hue/detail, still accumulates to a readable surface.
    private static final float INTENSITY = 0.30f;
    private static final float SHARP = 2.8f;

    public GaussianGLView(Context c) {
        super(c);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
    }

    public void setSplats(GaussianSplatStore.SplatSet s) {
        pending = s;
        dirty = true;
        count = s == null ? 0 : s.count;
        if (s != null) {
            camera.targetX = s.center[0]; camera.targetY = s.center[1]; camera.targetZ = s.center[2];
            camera.radius = Math.max(0.05f, s.radius);
            frameCamera();
        }
        requestRender();
    }

    public int getCount() { return count; }
    public float getFps() { return fps; }
    public int getFpsTotal() { return fpsTotal; }
    public long getGlBytes() { return glBytes; }
    public String getGlNote() { return glNote; }
    public void setAutoRotate(boolean on) { autoRotate = on; }
    public void zoomBy(float f) { camera.zoomBy(f); requestRender(); }
    public void resetView() { camera.yaw = 0.65f; camera.pitch = 0.42f; frameCamera(); requestRender(); }

    private void frameCamera() {
        camera.targetX = pending != null ? pending.center[0] : 0;
        camera.targetY = pending != null ? pending.center[1] : 0;
        camera.targetZ = pending != null ? pending.center[2] : 0;
        camera.radius = pending != null ? Math.max(0.05f, pending.radius) : 1f;
        float aspect = Math.max(0.25f, vw / (float) Math.max(1, vh));
        float halfTan = (float) Math.tan(Math.toRadians(camera.fovDeg * 0.5));
        float fitW = camera.radius / (halfTan * aspect);
        float fitH = camera.radius / halfTan;
        camera.dist = Math.max(fitW, fitH) * 1.08f;
    }

    private static int compile(int type, String src) {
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

    private static int link(String vs, String fs) {
        int v = compile(GLES20.GL_VERTEX_SHADER, vs);
        int f = compile(GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram();
        GLES20.glAttachShader(p, v); GLES20.glAttachShader(p, f); GLES20.glLinkProgram(p);
        int[] ok = new int[1];
        GLES20.glGetProgramiv(p, GLES20.GL_LINK_STATUS, ok, 0);
        GLES20.glDeleteShader(v); GLES20.glDeleteShader(f);
        if (ok[0] == 0) {
            String log = GLES20.glGetProgramInfoLog(p);
            GLES20.glDeleteProgram(p);
            throw new RuntimeException("program link failed: " + log);
        }
        return p;
    }

    private static final String VS =
            "attribute vec3 aPos;\n" +
            "attribute vec3 aColor;\n" +
            "attribute float aOpacity;\n" +
            "attribute float aScale;\n" +
            "uniform mat4 uVP;\n" +
            "uniform mat4 uV;\n" +
            "uniform float uPointScale;\n" +
            "uniform float uMaxPoint;\n" +
            "varying vec3 vColor;\n" +
            "varying float vAlpha;\n" +
            "void main() {\n" +
            "  gl_Position = uVP * vec4(aPos, 1.0);\n" +
            "  vec4 posV = uV * vec4(aPos, 1.0);\n" +
            "  float viewZ = max(0.001, -posV.z);\n" +
            "  gl_PointSize = clamp(uPointScale * aScale / viewZ, 1.0, uMaxPoint);\n" +
            "  vColor = aColor;\n" +
            "  vAlpha = aOpacity;\n" +
            "}\n";
    private static final String FS =
            "precision mediump float;\n" +
            "varying vec3 vColor;\n" +
            "varying float vAlpha;\n" +
            "uniform float uSharp;\n" +
            "uniform float uIntensity;\n" +
            "void main() {\n" +
            "  vec2 p = gl_PointCoord * 2.0 - 1.0;\n" +
            "  float r2 = dot(p, p);\n" +
            "  if (r2 > 1.0) discard;\n" +
            "  float g = exp(-r2 * uSharp);\n" +
            "  float a = clamp(vAlpha * g, 0.0, 1.0);\n" +
            "  gl_FragColor = vec4(vColor * uIntensity, a);\n" +
            "}\n";

    @Override public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        GLES20.glClearColor(0.027f, 0.055f, 0.078f, 1f); // #071219, dark studio background
        try {
            prog = link(VS, FS);
            aPos = GLES20.glGetAttribLocation(prog, "aPos");
            aColor = GLES20.glGetAttribLocation(prog, "aColor");
            aOpacity = GLES20.glGetAttribLocation(prog, "aOpacity");
            aScale = GLES20.glGetAttribLocation(prog, "aScale");
            uVP = GLES20.glGetUniformLocation(prog, "uVP");
            uV = GLES20.glGetUniformLocation(prog, "uV");
            uPointScale = GLES20.glGetUniformLocation(prog, "uPointScale");
            uMaxPoint = GLES20.glGetUniformLocation(prog, "uMaxPoint");
            uSharp = GLES20.glGetUniformLocation(prog, "uSharp");
            uIntensity = GLES20.glGetUniformLocation(prog, "uIntensity");
            float[] range = new float[2];
            try { GLES20.glGetFloatv(0x846D, range, 0); } catch (Throwable ignored) {}
            maxPoint = 96f;
            if (range[1] > 1f) maxPoint = Math.min(96f, Math.max(16f, range[1]));
            glNote = "point sprites; maxPoint=" + maxPoint + " range=" + (range[1] > 0 ? range[1] : -1) + " sharp=" + SHARP + " intensity=" + INTENSITY;
            Log.i(TAG, "GS3D_GL_INIT " + glNote);
            dirty = true;
        } catch (Throwable t) {
            glNote = "GL init failed: " + t;
            Log.e(TAG, "GS3D_GL_INIT_FAIL", t);
        }
    }

    @Override public void onSurfaceChanged(GL10 gl, int w, int h) {
        vw = Math.max(1, w); vh = Math.max(1, h);
        GLES20.glViewport(0, 0, vw, vh);
        camera.setViewport(vw, vh);
        focalPx = (vh * 0.5f) / (float) Math.tan(Math.toRadians(camera.fovDeg * 0.5f));
        if (pending != null && count == 0) count = pending.count;
        frameCamera();
    }

    private void upload(GaussianSplatStore.SplatSet s) {
        if (s == null || s.count <= 0 || aPos < 0) return;
        int n = s.count;
        FloatBuffer fb = ByteBuffer.allocateDirect(n * 8 * 4).order(ByteOrder.LITTLE_ENDIAN).asFloatBuffer();
        for (int i = 0; i < n; i++) {
            int o3 = i * 3;
            fb.put(s.xyz[o3]).put(s.xyz[o3 + 1]).put(s.xyz[o3 + 2]);
            fb.put(s.rgb[o3]).put(s.rgb[o3 + 1]).put(s.rgb[o3 + 2]);
            fb.put(s.opacity[i]).put(s.scale[i]);
        }
        fb.position(0);
        int[] vb = new int[1];
        GLES20.glGenBuffers(1, vb, 0);
        vbo = vb[0];
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo);
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, n * 8 * 4, fb, GLES20.GL_STATIC_DRAW);
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
        count = n;
        glBytes = (long) n * 8 * 4;
        Log.i(TAG, "GS3D_GL_UPLOAD count=" + n + " vbo_bytes=" + glBytes + " " + glNote);
    }

    @Override public void onDrawFrame(GL10 gl) {
        GLES20.glViewport(0, 0, vw, vh);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT);
        if (prog == 0) return;
        if (dirty && pending != null) {
            if (vbo != 0) { int[] old = {vbo}; GLES20.glDeleteBuffers(1, old, 0); vbo = 0; }
            upload(pending);
            dirty = false;
        }
        if (count <= 0 || vbo == 0) return;
        if (autoRotate) camera.yaw += 0.0045f;
        camera.update();
        GLES20.glEnable(GLES20.GL_BLEND);
        GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE); // additive; order-independent
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        GLES20.glUseProgram(prog);
        GLES20.glUniformMatrix4fv(uVP, 1, false, camera.vp, 0);
        GLES20.glUniformMatrix4fv(uV, 1, false, camera.view, 0);
        GLES20.glUniform1f(uPointScale, 2f * focalPx);
        GLES20.glUniform1f(uMaxPoint, maxPoint);
        GLES20.glUniform1f(uSharp, SHARP);
        GLES20.glUniform1f(uIntensity, INTENSITY);
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, vbo);
        GLES20.glEnableVertexAttribArray(aPos);
        GLES20.glVertexAttribPointer(aPos, 3, GLES20.GL_FLOAT, false, 32, 0);
        GLES20.glEnableVertexAttribArray(aColor);
        GLES20.glVertexAttribPointer(aColor, 3, GLES20.GL_FLOAT, false, 32, 12);
        GLES20.glEnableVertexAttribArray(aOpacity);
        GLES20.glVertexAttribPointer(aOpacity, 1, GLES20.GL_FLOAT, false, 32, 24);
        GLES20.glEnableVertexAttribArray(aScale);
        GLES20.glVertexAttribPointer(aScale, 1, GLES20.GL_FLOAT, false, 32, 28);
        GLES20.glDrawArrays(GLES20.GL_POINTS, 0, count);
        GLES20.glDisableVertexAttribArray(aPos);
        GLES20.glDisableVertexAttribArray(aColor);
        GLES20.glDisableVertexAttribArray(aOpacity);
        GLES20.glDisableVertexAttribArray(aScale);
        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
        GLES20.glDisable(GLES20.GL_BLEND);
        int err = GLES20.glGetError();
        if (err != 0 && (fpsTotal % 120 == 0)) Log.w(TAG, "GS3D_GL_ERROR 0x" + Integer.toHexString(err));
        long now = System.nanoTime();
        if (fpsWin == 0) { fpsWin = now; fpsCount = 0; }
        fpsCount++; fpsTotal++;
        if (now - fpsWin > 800_000_000L) { fps = fpsCount * 1e9f / (now - fpsWin); fpsWin = now; fpsCount = 0; }
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                lastX = e.getX(); lastY = e.getY(); lastSpan = 0;
                break;
            case MotionEvent.ACTION_MOVE:
                if (e.getPointerCount() >= 2) {
                    float span = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1));
                    if (lastSpan > 0) camera.zoomBy(lastSpan / Math.max(1f, span));
                    lastSpan = span;
                } else {
                    float x = e.getX(), y = e.getY();
                    camera.orbit(x - lastX, y - lastY);
                    lastX = x; lastY = y;
                }
                break;
            case MotionEvent.ACTION_POINTER_DOWN:
                if (e.getPointerCount() >= 2) lastSpan = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1));
                break;
            case MotionEvent.ACTION_UP:
                long now = System.currentTimeMillis();
                if (now - lastTapMs < 280) resetView();
                lastTapMs = now;
                performClick();
                break;
            default: break;
        }
        return true;
    }

    @Override public boolean performClick() { super.performClick(); return true; }
}
