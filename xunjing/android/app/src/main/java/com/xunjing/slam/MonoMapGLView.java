package com.xunjing.slam;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.util.AttributeSet;
import android.view.MotionEvent;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * Opaque full-screen 3D map viewer: trajectory, map points, semantic points,
 * object 3D boxes/centres, world XYZ axes and the final camera frustum.
 * One-finger drag = orbit, pinch = zoom, optional auto rotation.
 */
public final class MonoMapGLView extends GLSurfaceView implements GLSurfaceView.Renderer {
    public final OrbitCamera camera = new OrbitCamera();
    private volatile Mono3DScene scene;
    private MonoGLDraw draw;
    private int vw = 1, vh = 1;
    public volatile boolean autoRotate = true;
    private long fpsWin = 0; private int fpsCount = 0; private volatile float fps = 0;
    private float lastX, lastY, lastSpan = 0;

    public MonoMapGLView(Context c) { this(c, null); }

    public MonoMapGLView(Context c, AttributeSet attrs) {
        super(c, attrs);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
    }

    public void setScene(Mono3DScene s) {
        this.scene = s;
        if (s != null) camera.frame(s);
        requestRender();
    }

    public Mono3DScene getScene() { return scene; }
    public float getFps() { return fps; }
    public int getViewW() { return vw; }
    public int getViewH() { return vh; }

    public void resetView() {
        camera.yaw = 0.65f; camera.pitch = 0.42f;
        if (scene != null) camera.frame(scene);
    }

    public void zoomBy(float f) { camera.zoomBy(f); }

    @Override public void onSurfaceCreated(GL10 gl, EGLConfig config) {
        draw = new MonoGLDraw();
        GLES20.glClearColor(0.027f, 0.047f, 0.070f, 1f);
    }

    @Override public void onSurfaceChanged(GL10 gl, int width, int height) {
        vw = width; vh = height;
        camera.setViewport(width, height);
        Mono3DScene s = scene;
        if (s != null) camera.frame(s);
    }

    @Override public void onDrawFrame(GL10 gl) {
        if (autoRotate) camera.yaw += 0.0022f;
        camera.setViewport(vw, vh);
        camera.update();
        GLES20.glClearColor(0.027f, 0.047f, 0.070f, 1f);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        Mono3DScene s = scene;
        if (draw != null && s != null) {
            try { draw.drawScene(s, camera.vp, 0, 0, vw, vh, 1f, true); } catch (Throwable t) { /* keep rendering */ }
        }
        long now = System.nanoTime();
        if (fpsWin == 0) { fpsWin = now; fpsCount = 0; }
        fpsCount++;
        if (now - fpsWin > 800_000_000L) { fps = fpsCount * 1e9f / (now - fpsWin); fpsWin = now; fpsCount = 0; }
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                lastX = e.getX(); lastY = e.getY(); lastSpan = 0; break;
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
                performClick();
                break;
            default: break;
        }
        return true;
    }

    @Override public boolean performClick() { super.performClick(); return true; }
}
