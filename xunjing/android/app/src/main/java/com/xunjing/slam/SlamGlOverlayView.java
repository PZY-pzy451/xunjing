package com.xunjing.slam;

import android.content.Context;
import android.graphics.PixelFormat;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.util.AttributeSet;
import android.view.MotionEvent;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Transparent GLES overlay drawn on top of the Camera2 TextureView:
 *  - green/amber 2D tracked features, white/semantic-coloured projected map points
 *  - bottom-right PiP world view: trajectory, map points, semantic points, object
 *    centres/boxes, world XYZ axes and the current camera frustum.
 * The underlying real camera preview remains visible through alpha=0 clear.
 * Touch events are passed through so the surrounding ScrollView can scroll;
 * the full interactive 3D view is Map3DViewActivity.
 */
public final class SlamGlOverlayView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public final OrbitCamera pipCamera = new OrbitCamera();
    private MonoGLDraw draw;
    private volatile float[] pts2d = new float[0];
    private volatile int[] colors = new int[0];
    private volatile float[] sizes = new float[0];
    private volatile Mono3DScene scene;
    private volatile boolean showPip = true;
    private int vw = 1, vh = 1, pipX, pipY, pipSize;
    private long fpsWin; private int fpsCount; private volatile float fps;
    private final PerfStats glPerf = new PerfStats();
    private volatile int glFrames;

    public SlamGlOverlayView(Context c) { this(c, null); }

    public SlamGlOverlayView(Context c, AttributeSet attrs) {
        super(c, attrs);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        getHolder().setFormat(PixelFormat.TRANSLUCENT);
        setZOrderOnTop(true);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(GLSurfaceView.RENDERMODE_WHEN_DIRTY);
        setClickable(false);
        setFocusable(false);
    }

    public void setPoints(float[] xyPx, int[] cols, float[] pointSizes) {
        pts2d = xyPx == null ? new float[0] : xyPx;
        colors = cols == null ? new int[0] : cols;
        sizes = pointSizes == null ? new float[0] : pointSizes;
        requestRender();
    }

    public void setScene(Mono3DScene s) { scene = s; if (s != null && vw > 1) pipCamera.frame(s); requestRender(); }
    public void setShowPip(boolean b) { showPip = b; requestRender(); }
    public float getFps() { return fps; }
    public String getPerfSummary() { return glPerf.summary(); }
    public int getGlFrames() { return glFrames; }
    /** PiP rectangle in view pixels (top-left origin). */
    public int[] getPipRect() { return new int[]{pipX, vh - pipY - pipSize, pipSize, pipSize}; }

    @Override public boolean onTouchEvent(MotionEvent e) { return false; }

    @Override public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        draw = new MonoGLDraw();
        GLES20.glDisable(GLES20.GL_CULL_FACE);
    }

    @Override public void onSurfaceChanged(GL10 gl, int width, int height) {
        vw = Math.max(1, width); vh = Math.max(1, height);
        pipSize = Math.round(Math.min(vw * 0.36f, vh * 0.30f));
        pipX = vw - pipSize - Math.round(vw * 0.025f);
        pipY = Math.round(vw * 0.025f);
        pipCamera.setViewport(pipSize, pipSize);
        pipCamera.yaw = 0.72f; pipCamera.pitch = 0.48f;
        if (scene != null) pipCamera.frame(scene);
        requestRender();
    }

    @Override public void onDrawFrame(GL10 gl) {
        final long drawT0 = System.nanoTime();
        GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
        GLES20.glViewport(0, 0, vw, vh);
        GLES20.glClearColor(0f, 0f, 0f, 0f);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        Mono3DScene s = scene;
        if (draw != null && showPip && s != null && s.trajectoryPoses > 0) {
            GLES20.glEnable(GLES20.GL_SCISSOR_TEST);
            GLES20.glScissor(pipX, pipY, pipSize, pipSize);
            GLES20.glClearColor(0.02f, 0.05f, 0.08f, 0.78f);
            GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
            GLES20.glDisable(GLES20.GL_SCISSOR_TEST);
            pipCamera.yaw += 0.003f;
            pipCamera.setViewport(pipSize, pipSize);
            pipCamera.update();
            try { draw.drawScene(s, pipCamera.vp, pipX, pipY, pipSize, pipSize, 0.68f, false); } catch (Throwable ignored) {}
        }
        if (draw != null) {
            try { draw.drawPoints2D(pts2d, colors, sizes, vw, vh); } catch (Throwable ignored) {}
        }
        glFrames++;
        long now = System.nanoTime();
        if (fpsWin == 0) { fpsWin = now; fpsCount = 0; }
        fpsCount++;
        if (now - fpsWin > 800_000_000L) { fps = fpsCount * 1e9f / (now - fpsWin); fpsWin = now; fpsCount = 0; }
        glPerf.add("gl_draw", (System.nanoTime() - drawT0) / 1e6);
    }
}
