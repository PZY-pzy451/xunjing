package com.xunjing.slam;

import android.content.Context;
import android.opengl.GLES20;
import android.opengl.GLSurfaceView;
import android.util.Log;
import android.view.MotionEvent;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.FloatBuffer;
import java.nio.ShortBuffer;
import java.util.Locale;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/**
 * v4.0 GLES2 dense-mesh renderer (indexed VBO, uint16 indices): shaded solid triangles
 * (vertex colour + two-sided Lambert, depth tested), wireframe edges and dense coloured point
 * cloud. Real host-built dense maps only (42k vertices / 71k triangles asset), never the sparse
 * 780-point map.  Memory-lean: ONE interleaved vertex VBO (pos3+normal3+color4), one uint16 index
 * buffer for triangles, one uint16 line-index buffer for wireframe; no de-indexed float expansion
 * (de-indexed 212k/424k vertex arrays caused native OOM on low-RAM API29 AVD).
 * Supports up to 65,535 vertices (asset: 42,025). Drag = orbit, pinch = zoom, auto-rotate, FPS.
 */
public final class DenseGLView extends GLSurfaceView implements GLSurfaceView.Renderer {
    private static final String TAG = "DenseGL";
    public static final int MODE_SOLID = 0, MODE_POINTS = 1, MODE_WIRE = 2;
    public final OrbitCamera camera = new OrbitCamera();
    private volatile DenseMapStore.Geometry pendingGeom;
    private volatile boolean geomDirty = false;
    private volatile int mode = MODE_SOLID;
    public volatile boolean autoRotate = true;
    private int vw = 1, vh = 1;
    private long fpsWin = 0; private int fpsCount = 0; private volatile float fps = 0;
    private float lastX, lastY, lastSpan = 0;
    private int meshVbo = 0, solidIdxVbo = 0, wireIdxVbo = 0, pointVbo = 0;
    private int solidIndexCount = 0, wireIndexCount = 0, wireTriStep = 1;
    private int vCount = 0, tCount = 0, pCount = 0;
    private int meshProg = 0, lineProg = 0, pointProg = 0;
    private int mMvp, mMv, mLight, mPos, mNrm, mCol;
    private int lMvp, lPos, lCol, pMvp, pPos, pCol, pSize;
    private volatile float[] center = {0, 0, 0}; private volatile float radius = 1f;
    private volatile long glBytes = 0;
    private volatile String glNote = "";

    public DenseGLView(Context c) {
        super(c);
        setEGLContextClientVersion(2);
        setEGLConfigChooser(8, 8, 8, 8, 16, 0);
        setPreserveEGLContextOnPause(true);
        setRenderer(this);
        setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
    }

    public void setGeometry(DenseMapStore.Geometry g) {
        pendingGeom = g; geomDirty = true;
        if (g != null) { center = g.center.clone(); radius = Math.max(0.05f, g.radius); vCount = g.vCount; tCount = g.tCount; pCount = g.pCount; frameCamera(); }
        else { vCount = tCount = pCount = 0; }
        requestRender();
    }
    public void setMode(int m) { mode = m; requestRender(); }
    public int getMode() { return mode; }
    public float getFps() { return fps; }
    public int getVCount() { return vCount; } public int getTCount() { return tCount; } public int getPCount() { return pCount; }
    public long getGlBytes() { return glBytes; } public String getGlNote() { return glNote; }
    public void setAutoRotate(boolean on) { autoRotate = on; }
    public void zoomBy(float f) { camera.zoomBy(f); }
    public void resetView() { camera.yaw = 0.65f; camera.pitch = 0.42f; frameCamera(); }

    private void frameCamera() {
        camera.targetX = center[0]; camera.targetY = center[1]; camera.targetZ = center[2]; camera.radius = Math.max(0.05f, radius);
        float aspect = Math.max(0.25f, vw / (float) Math.max(1, vh));
        float halfTan = (float) Math.tan(Math.toRadians(camera.fovDeg * 0.5));
        float fitW = radius / (halfTan * aspect), fitH = radius / halfTan;
        camera.dist = Math.max(fitW, fitH) * 1.04f;
    }

    private static int compile(int type, String src) {
        int s = GLES20.glCreateShader(type); GLES20.glShaderSource(s, src); GLES20.glCompileShader(s);
        int[] ok = new int[1]; GLES20.glGetShaderiv(s, GLES20.GL_COMPILE_STATUS, ok, 0);
        if (ok[0] == 0) { String l = GLES20.glGetShaderInfoLog(s); GLES20.glDeleteShader(s); throw new RuntimeException("dense shader compile: " + l); }
        return s;
    }
    private static int link(String vs, String fs) {
        int v = compile(GLES20.GL_VERTEX_SHADER, vs), f = compile(GLES20.GL_FRAGMENT_SHADER, fs);
        int p = GLES20.glCreateProgram(); GLES20.glAttachShader(p, v); GLES20.glAttachShader(p, f); GLES20.glLinkProgram(p);
        int[] ok = new int[1]; GLES20.glGetProgramiv(p, GLES20.GL_LINK_STATUS, ok, 0);
        if (ok[0] == 0) { String l = GLES20.glGetProgramInfoLog(p); throw new RuntimeException("dense program link: " + l); }
        GLES20.glDeleteShader(v); GLES20.glDeleteShader(f); return p;
    }

    @Override public void onSurfaceCreated(GL10 gl, EGLConfig cfg) {
        GLES20.glClearColor(0.026f, 0.044f, 0.064f, 1f);
        try {
            String vsMesh = "uniform mat4 uMVP; uniform mat4 uMV; uniform vec3 uLight; attribute vec3 aPos; attribute vec3 aNormal; attribute vec4 aColor; varying vec4 vColor;" +
                    "void main(){ gl_Position=uMVP*vec4(aPos,1.0); vec3 n=normalize(aNormal); vec3 l=normalize(uLight); float d=max(dot(n,l),0.0); float b=max(dot(-n,l),0.0)*0.45; float lum=0.36+0.64*max(d,b); vColor=vec4(aColor.rgb*lum,aColor.a); }";
            String vsLine = "uniform mat4 uMVP; attribute vec3 aPos; attribute vec4 aColor; varying vec4 vColor; void main(){ gl_Position=uMVP*vec4(aPos,1.0); vColor=aColor; }";
            String vsPoint = "uniform mat4 uMVP; uniform float uSize; attribute vec3 aPos; attribute vec4 aColor; varying vec4 vColor; void main(){ gl_Position=uMVP*vec4(aPos,1.0); gl_PointSize=uSize; vColor=aColor; }";
            String fs = "precision mediump float; varying vec4 vColor; void main(){ gl_FragColor=vColor; }";
            meshProg = link(vsMesh, fs); lineProg = link(vsLine, fs); pointProg = link(vsPoint, fs);
            mMvp = GLES20.glGetUniformLocation(meshProg, "uMVP"); mMv = GLES20.glGetUniformLocation(meshProg, "uMV"); mLight = GLES20.glGetUniformLocation(meshProg, "uLight");
            mPos = GLES20.glGetAttribLocation(meshProg, "aPos"); mNrm = GLES20.glGetAttribLocation(meshProg, "aNormal"); mCol = GLES20.glGetAttribLocation(meshProg, "aColor");
            lMvp = GLES20.glGetUniformLocation(lineProg, "uMVP"); lPos = GLES20.glGetAttribLocation(lineProg, "aPos"); lCol = GLES20.glGetAttribLocation(lineProg, "aColor");
            pMvp = GLES20.glGetUniformLocation(pointProg, "uMVP"); pSize = GLES20.glGetUniformLocation(pointProg, "uSize"); pPos = GLES20.glGetAttribLocation(pointProg, "aPos"); pCol = GLES20.glGetAttribLocation(pointProg, "aColor");
            Log.i(TAG, "DENSE_GL_INIT meshProg=" + meshProg + " locPos=" + mPos + " locNrm=" + mNrm + " locCol=" + mCol + " lineProg=" + lineProg + " pointProg=" + pointProg + " ext=" + (GLES20.glGetString(GLES20.GL_EXTENSIONS) == null ? "?" : "ok"));
        } catch (Throwable t) { Log.e(TAG, "shader init failed", t); glNote = "shader init failed: " + t; }
    }

    @Override public void onSurfaceChanged(GL10 gl, int w, int h) {
        vw = Math.max(1, w); vh = Math.max(1, h); camera.setViewport(vw, vh); frameCamera();
    }

    private void rebuild() {
        DenseMapStore.Geometry g = pendingGeom; geomDirty = false;
        if (g == null || g.vCount <= 0) { deleteBuffers(); return; }
        try {
            deleteBuffers();
            final int V = g.vCount, T = g.tCount;
            if (V > 65535) { glNote = "vertex count " + V + " > 65535 (uint16 index limit); offline downsample required"; Log.e(TAG, "DENSE_VBO_FAIL " + glNote); return; }
            // 1) ONE interleaved vertex VBO: pos3 + normal3 + color4 (10 floats, 40 bytes). ~1.7 MB for 42k V.
            float[] verts = new float[V * 10];
            for (int i = 0; i < V; i++) {
                int p = i * 3, c = i * 4, o = i * 10;
                verts[o] = g.pos[p]; verts[o + 1] = g.pos[p + 1]; verts[o + 2] = g.pos[p + 2];
                verts[o + 3] = g.nrm[p]; verts[o + 4] = g.nrm[p + 1]; verts[o + 5] = g.nrm[p + 2];
                verts[o + 6] = g.col[c]; verts[o + 7] = g.col[c + 1]; verts[o + 8] = g.col[c + 2]; verts[o + 9] = g.col[c + 3];
            }
            meshVbo = makeFloatVbo(verts);
            // 2) triangle index buffer (uint16; 3 per triangle). ~0.42 MB for 70k T.
            short[] solidIdx = new short[T * 3];
            for (int i = 0; i < T * 3; i++) { int vi = g.idx[i]; solidIdx[i] = (short) (vi >= 0 && vi < V ? vi : 0); }
            solidIdxVbo = makeShortVbo(solidIdx); solidIndexCount = T * 3;
            // 3) wireframe edge index buffer (uint16; 6 per triangle; >120k T -> every 2nd T). ~0.85 MB for 70k T.
            wireTriStep = T > 120000 ? 2 : 1;
            int wt = (T + wireTriStep - 1) / wireTriStep;
            short[] wireIdx = new short[wt * 6]; int wo = 0;
            for (int ti = 0; ti < T; ti += wireTriStep) {
                int a = solidIdx[ti * 3], b = solidIdx[ti * 3 + 1], c = solidIdx[ti * 3 + 2];
                wireIdx[wo++] = (short) a; wireIdx[wo++] = (short) b;
                wireIdx[wo++] = (short) b; wireIdx[wo++] = (short) c;
                wireIdx[wo++] = (short) c; wireIdx[wo++] = (short) a;
            }
            wireIdxVbo = makeShortVbo(wireIdx); wireIndexCount = wo;
            // 4) point cloud: if dense_points are same count/colors as mesh vertices reuse mesh VBO; else extra VBO (pos3+color4).
            if (g.pCount == V && g.ptPos != null && g.ptCol != null && g.ptPos.length >= V * 3 && g.ptCol.length >= V * 4) {
                pointVbo = 0; // reuse meshVbo for glDrawArrays(GL_POINTS, 0, V)
            } else if (g.pCount > 0 && g.ptPos != null && g.ptCol != null) {
                int P = Math.min(g.pCount, 65535); float[] pv = new float[P * 7];
                for (int i = 0; i < P; i++) { int p = i * 3, c = i * 4, o = i * 7; pv[o] = g.ptPos[p]; pv[o + 1] = g.ptPos[p + 1]; pv[o + 2] = g.ptPos[p + 2]; pv[o + 3] = g.ptCol[c]; pv[o + 4] = g.ptCol[c + 1]; pv[o + 5] = g.ptCol[c + 2]; pv[o + 6] = g.ptCol[c + 3]; }
                pointVbo = makeFloatVbo(pv); pCount = P;
            } else { pointVbo = -1; pCount = 0; }
            glBytes = verts.length * 4L + solidIdx.length * 2L + wireIdx.length * 2L + (pointVbo > 0 ? pCount * 28L : 0);
            glNote = "indexed VBO: V=" + V + " T=" + T + " solidIdx=" + solidIdx.length + " wireIdx(step=" + wireTriStep + ")=" + wireIdx.length + " points=" + g.pCount + (pointVbo == 0 ? " (reuse mesh VBO)" : "");
            Log.i(TAG, "DENSE_VBO_READY " + glNote + " gpuBytes=" + glBytes + " = " + String.format(Locale.US, "%.2f", glBytes / 1048576.0) + " MB");
        } catch (Throwable e) {
            glNote = "VBO build failed: " + e; Log.e(TAG, "DENSE_VBO_FAIL", e); deleteBuffers();
        }
    }

    private static int makeFloatVbo(float[] data) {
        int[] b = new int[1]; GLES20.glGenBuffers(1, b, 0); GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, b[0]);
        FloatBuffer fb = ByteBuffer.allocateDirect(data.length * 4).order(ByteOrder.nativeOrder()).asFloatBuffer(); fb.put(data); fb.position(0);
        GLES20.glBufferData(GLES20.GL_ARRAY_BUFFER, data.length * 4, fb, GLES20.GL_STATIC_DRAW); GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0);
        return b[0];
    }
    private static int makeShortVbo(short[] data) {
        int[] b = new int[1]; GLES20.glGenBuffers(1, b, 0); GLES20.glBindBuffer(GLES20.GL_ELEMENT_ARRAY_BUFFER, b[0]);
        ShortBuffer sb = ByteBuffer.allocateDirect(data.length * 2).order(ByteOrder.nativeOrder()).asShortBuffer(); sb.put(data); sb.position(0);
        GLES20.glBufferData(GLES20.GL_ELEMENT_ARRAY_BUFFER, data.length * 2, sb, GLES20.GL_STATIC_DRAW); GLES20.glBindBuffer(GLES20.GL_ELEMENT_ARRAY_BUFFER, 0);
        return b[0];
    }
    private void deleteBuffers() {
        if (meshVbo != 0 || solidIdxVbo != 0 || wireIdxVbo != 0 || pointVbo > 0) {
            int[] bs = {meshVbo, solidIdxVbo, wireIdxVbo, pointVbo > 0 ? pointVbo : 0};
            GLES20.glDeleteBuffers(4, bs, 0);
        }
        meshVbo = solidIdxVbo = wireIdxVbo = pointVbo = 0; solidIndexCount = wireIndexCount = 0; glBytes = 0;
    }

    @Override public void onDrawFrame(GL10 gl) {
        if (autoRotate) camera.yaw += 0.0024f;
        camera.setViewport(vw, vh); camera.update();
        if (geomDirty) rebuild();
        GLES20.glClearColor(0.026f, 0.044f, 0.064f, 1f);
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT | GLES20.GL_DEPTH_BUFFER_BIT);
        GLES20.glEnable(GLES20.GL_DEPTH_TEST); GLES20.glDepthMask(true); GLES20.glDisable(GLES20.GL_BLEND); GLES20.glDisable(GLES20.GL_CULL_FACE);
        try {
            int m = mode;
            if (meshProg != 0 && meshVbo != 0) {
                if (m == MODE_SOLID && solidIdxVbo != 0) {
                    GLES20.glUseProgram(meshProg);
                    GLES20.glUniformMatrix4fv(mMvp, 1, false, camera.vp, 0);
                    GLES20.glUniform3f(mLight, 0.35f, 0.82f, 0.45f);
                    GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, meshVbo);
                    GLES20.glBindBuffer(GLES20.GL_ELEMENT_ARRAY_BUFFER, solidIdxVbo);
                    int stride = 40;
                    GLES20.glEnableVertexAttribArray(mPos); GLES20.glVertexAttribPointer(mPos, 3, GLES20.GL_FLOAT, false, stride, 0);
                    GLES20.glEnableVertexAttribArray(mNrm); GLES20.glVertexAttribPointer(mNrm, 3, GLES20.GL_FLOAT, false, stride, 12);
                    GLES20.glEnableVertexAttribArray(mCol); GLES20.glVertexAttribPointer(mCol, 4, GLES20.GL_FLOAT, false, stride, 24);
                    GLES20.glDrawElements(GLES20.GL_TRIANGLES, solidIndexCount, GLES20.GL_UNSIGNED_SHORT, 0);
                    GLES20.glDisableVertexAttribArray(mPos); GLES20.glDisableVertexAttribArray(mNrm); GLES20.glDisableVertexAttribArray(mCol);
                } else if (m == MODE_WIRE && wireIdxVbo != 0 && lineProg != 0) {
                    GLES20.glUseProgram(lineProg); GLES20.glUniformMatrix4fv(lMvp, 1, false, camera.vp, 0);
                    GLES20.glLineWidth(1.4f);
                    GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, meshVbo);
                    GLES20.glBindBuffer(GLES20.GL_ELEMENT_ARRAY_BUFFER, wireIdxVbo);
                    GLES20.glEnableVertexAttribArray(lPos); GLES20.glVertexAttribPointer(lPos, 3, GLES20.GL_FLOAT, false, 40, 0);
                    GLES20.glEnableVertexAttribArray(lCol); GLES20.glVertexAttribPointer(lCol, 4, GLES20.GL_FLOAT, false, 40, 24);
                    GLES20.glDrawElements(GLES20.GL_LINES, wireIndexCount, GLES20.GL_UNSIGNED_SHORT, 0);
                    GLES20.glDisableVertexAttribArray(lPos); GLES20.glDisableVertexAttribArray(lCol);
                } else if (m == MODE_POINTS && pointProg != 0 && pCount > 0) {
                    GLES20.glUseProgram(pointProg); GLES20.glUniformMatrix4fv(pMvp, 1, false, camera.vp, 0);
                    float ps = Math.max(1.8f, Math.min(6.5f, vw / 200f)) * getResources().getDisplayMetrics().density;
                    GLES20.glUniform1f(pSize, ps);
                    if (pointVbo > 0) {
                        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, pointVbo);
                        GLES20.glEnableVertexAttribArray(pPos); GLES20.glVertexAttribPointer(pPos, 3, GLES20.GL_FLOAT, false, 28, 0);
                        GLES20.glEnableVertexAttribArray(pCol); GLES20.glVertexAttribPointer(pCol, 4, GLES20.GL_FLOAT, false, 28, 12);
                    } else {
                        GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, meshVbo);
                        GLES20.glEnableVertexAttribArray(pPos); GLES20.glVertexAttribPointer(pPos, 3, GLES20.GL_FLOAT, false, 40, 0);
                        GLES20.glEnableVertexAttribArray(pCol); GLES20.glVertexAttribPointer(pCol, 4, GLES20.GL_FLOAT, false, 40, 24);
                    }
                    GLES20.glDrawArrays(GLES20.GL_POINTS, 0, pCount);
                    GLES20.glDisableVertexAttribArray(pPos); GLES20.glDisableVertexAttribArray(pCol);
                }
                GLES20.glBindBuffer(GLES20.GL_ARRAY_BUFFER, 0); GLES20.glBindBuffer(GLES20.GL_ELEMENT_ARRAY_BUFFER, 0);
            }
            int err = GLES20.glGetError();
            if (err != 0 && (fpsCount % 120 == 0)) Log.w(TAG, "DENSE_GL_ERROR 0x" + Integer.toHexString(err) + " mode=" + m + " vbo=" + meshVbo + " note=" + glNote);
        } catch (Throwable t) { if (fpsCount % 120 == 0) Log.w(TAG, "dense draw: " + t); }
        GLES20.glDisable(GLES20.GL_DEPTH_TEST);
        long now = System.nanoTime();
        if (fpsWin == 0) { fpsWin = now; fpsCount = 0; }
        fpsCount++;
        if (now - fpsWin > 800_000_000L) { fps = fpsCount * 1e9f / (now - fpsWin); fpsWin = now; fpsCount = 0; }
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN: lastX = e.getX(); lastY = e.getY(); lastSpan = 0; break;
            case MotionEvent.ACTION_MOVE:
                if (e.getPointerCount() >= 2) {
                    float span = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1));
                    if (lastSpan > 0) camera.zoomBy(lastSpan / Math.max(1f, span)); lastSpan = span;
                } else { float x = e.getX(), y = e.getY(); camera.orbit(x - lastX, y - lastY); lastX = x; lastY = y; }
                break;
            case MotionEvent.ACTION_POINTER_DOWN: if (e.getPointerCount() >= 2) lastSpan = (float) Math.hypot(e.getX(0) - e.getX(1), e.getY(0) - e.getY(1)); break;
            case MotionEvent.ACTION_UP: performClick(); break;
            default: break;
        }
        return true;
    }
    @Override public boolean performClick() { super.performClick(); return true; }
}
