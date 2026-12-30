package com.xunjing.slam;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.os.Handler;
import android.os.Looper;
import android.view.MotionEvent;
import android.view.View;

import org.json.JSONArray;
import org.json.JSONObject;

/**
 * v25 top-down 3D semantic view: semantic points colored by class, object boxes/centroids,
 * optional plain geometry; tap to pick an object or a semantic point.
 * Projection is X→right, Y→down in the model coordinate frame (Isaac: Z-up; no claim of gravity
 * alignment for monocular maps). Not a 2D segmentation overlay.
 */
public final class SemanticMapView extends View {
    public interface OnPick { void onPick(int objectIndex, int pointIndex); }
    public static final int MODE_POINTS = 0, MODE_OBJECTS = 1, MODE_GEOMETRY = 2;

    private SemanticMapEngine.VertexData v;
    private JSONArray classes, objects;
    private int[] classColors = new int[0];
    private int mode = MODE_POINTS, selected = -1;
    private OnPick listener;
    private float minX = -1, maxX = 1, minY = -1, maxY = 1;
    private float scale = 1, ox = 0, oy = 0;
    private float[] objCx = new float[0], objCy = new float[0], objSx = new float[0], objSy = new float[0];
    private float[] objBx1 = new float[0], objBy1 = new float[0], objBx2 = new float[0], objBy2 = new float[0];
    private float[] sx = new float[0], sy = new float[0];
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint txt = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Handler h = new Handler(Looper.getMainLooper());
    private float density;

    public SemanticMapView(Context c) {
        super(c);
        density = c.getResources().getDisplayMetrics().density;
        setBackgroundColor(Color.parseColor("#08131F"));
        txt.setColor(Color.parseColor("#E6F1F7")); txt.setTextSize(9.5f * density); txt.setFakeBoldText(true);
        setLayerType(View.LAYER_TYPE_HARDWARE, null);
        setClickable(true);
    }

    public void setOnPick(OnPick l) { listener = l; }
    public void setMode(int m) { mode = m; invalidate(); }
    public int getMode() { return mode; }
    public void setSelectedObject(int idx) { selected = idx; invalidate(); }
    public int getSelectedObject() { return selected; }
    public void resetFit() { computeFit(getWidth(), getHeight()); invalidate(); }

    private int parseColor(String s, int fallback) {
        try { return Color.parseColor(s); } catch (Throwable t) { return fallback; }
    }

    public void setData(SemanticMapEngine.VertexData data, JSONArray cls, JSONArray objs) {
        v = data; classes = cls; objects = objs; selected = -1;
        int nc = cls == null ? 0 : cls.length();
        classColors = new int[Math.max(nc, 1)];
        for (int i = 0; i < nc; i++) {
            JSONObject o = cls.optJSONObject(i);
            classColors[i] = parseColor(o == null ? "" : o.optString("color", ""), 0xFF8AA0B2);
        }
        // projection cache for taps
        int n = data == null ? 0 : data.n;
        sx = new float[n]; sy = new float[n];
        int no = objs == null ? 0 : objs.length();
        objCx = new float[no]; objCy = new float[no]; objSx = new float[no]; objSy = new float[no];
        objBx1 = new float[no]; objBy1 = new float[no]; objBx2 = new float[no]; objBy2 = new float[no];
        computeFit(getWidth() > 0 ? getWidth() : 900, getHeight() > 0 ? getHeight() : 900);
        invalidate();
    }

    private void computeFit(int w, int h) {
        if (v == null || v.n == 0 || w <= 0 || h <= 0) return;
        minX = Float.MAX_VALUE; maxX = -Float.MAX_VALUE; minY = Float.MAX_VALUE; maxY = -Float.MAX_VALUE;
        for (int i = 0; i < v.n; i++) {
            if (v.flags[i] == 0 && v.x[i] >= 0 && (i % 7 != 0)) continue; // unknown points only sparsely affect fit
            if (v.x[i] < minX) minX = v.x[i]; if (v.x[i] > maxX) maxX = v.x[i];
            if (v.y[i] < minY) minY = v.y[i]; if (v.y[i] > maxY) maxY = v.y[i];
        }
        if (!(maxX > minX)) { minX -= 1; maxX += 1; } if (!(maxY > minY)) { minY -= 1; maxY += 1; }
        float pad = 16 * density;
        float dx = maxX - minX, dy = maxY - minY;
        scale = Math.min((w - 2 * pad) / dx, (h - 2 * pad) / dy);
        ox = (w - dx * scale) / 2f - minX * scale;
        oy = (h - dy * scale) / 2f - minY * scale;
        for (int i = 0; i < v.n; i++) { sx[i] = v.x[i] * scale + ox; sy[i] = v.y[i] * scale + oy; }
        if (objects != null) for (int j = 0; j < objects.length(); j++) {
            JSONObject o = objects.optJSONObject(j); if (o == null) continue;
            JSONArray c = o.optJSONArray("centroid"); JSONArray bmin = o.optJSONArray("bbox_min"), bmax = o.optJSONArray("bbox_max");
            if (c != null && c.length() >= 2) { objCx[j] = (float) c.optDouble(0) * scale + ox; objCy[j] = (float) c.optDouble(1) * scale + oy; objSx[j] = objCx[j]; objSy[j] = objCy[j]; }
            if (bmin != null && bmax != null && bmin.length() >= 2 && bmax.length() >= 2) {
                float x1 = (float) bmin.optDouble(0) * scale + ox, y1 = (float) bmin.optDouble(1) * scale + oy;
                float x2 = (float) bmax.optDouble(0) * scale + ox, y2 = (float) bmax.optDouble(1) * scale + oy;
                objBx1[j] = Math.min(x1, x2); objBx2[j] = Math.max(x1, x2); objBy1[j] = Math.min(y1, y2); objBy2[j] = Math.max(y1, y2);
            }
        }
    }

    @Override protected void onSizeChanged(int w, int h, int oldw, int oldh) { super.onSizeChanged(w, h, oldw, oldh); computeFit(w, h); }

    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        int w = getWidth(), h = getHeight();
        p.setStyle(Paint.Style.STROKE); p.setStrokeWidth(1); p.setColor(Color.parseColor("#122A3B"));
        for (int i = 1; i < 5; i++) { c.drawLine(w * i / 5f, 0, w * i / 5f, h, p); c.drawLine(0, h * i / 5f, w, h * i / 5f, p); }
        if (v == null || v.n == 0) {
            p.setStyle(Paint.Style.FILL); p.setColor(Color.parseColor("#8398A8")); p.setTextSize(12 * density);
            c.drawText("还没有语义数据 · 选择模型后点「生成语义地图」", 18 * density, h / 2f, p); return;
        }
        // points
        if (mode != MODE_OBJECTS) {
            p.setStyle(Paint.Style.FILL);
            int stride = Math.max(1, v.n / 10000);
            for (int i = 0; i < v.n; i += stride) {
                int f = v.flags[i] & 255;
                int col;
                if (mode == MODE_GEOMETRY) col = 0x668FA6B8;
                else if (f == 0) col = 0x304B6478;
                else col = (classColors.length > (v.cls[i] & 255) ? classColors[v.cls[i] & 255] : 0xFF9BB1C2);
                p.setColor(col); p.setAlpha(mode == MODE_GEOMETRY ? 120 : (f == 0 ? 55 : (f == 2 ? 235 : 150)));
                c.drawCircle(sx[i], sy[i], (f == 2 ? 2.2f : 1.6f) * density, p);
            }
            if (mode == MODE_POINTS) {
                for (int j = 0; j < objCx.length; j++) {
                    p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((j == selected ? 2.2f : 1.1f) * density);
                    p.setColor(Color.parseColor(j == selected ? "#FFFFFF" : "#7FE7D8")); p.setAlpha(j == selected ? 255 : 160);
                    c.drawRect(objBx1[j], objBy1[j], objBx2[j], objBy2[j], p);
                }
            }
        }
        if (mode == MODE_OBJECTS || selected >= 0) {
            for (int j = 0; j < objCx.length; j++) {
                JSONObject o = objects.optJSONObject(j); if (o == null) continue;
                int col = parseColor(o.optString("color", ""), 0xFF7FE7D8);
                boolean sel = j == selected;
                p.setStyle(Paint.Style.STROKE); p.setStrokeWidth((sel ? 2.4f : 1.3f) * density); p.setColor(col); p.setAlpha(sel ? 255 : 200);
                if (mode == MODE_OBJECTS || sel) c.drawRect(objBx1[j], objBy1[j], objBx2[j], objBy2[j], p);
                if (mode == MODE_OBJECTS) {
                    p.setStyle(Paint.Style.FILL); p.setColor(col); p.setAlpha(sel ? 255 : 220);
                    c.drawCircle(objCx[j], objCy[j], (sel ? 4f : 2.8f) * density, p);
                    if (j < 16 || sel) {
                        String en = o.optString("class_en", "?");
                        String label = "#" + (j + 1) + " " + en;
                        txt.setColor(sel ? Color.WHITE : Color.parseColor("#DCEAF3"));
                        c.drawText(label, objCx[j] + 5 * density, objCy[j] - 4 * density, txt);
                    }
                }
            }
        }
        p.setStyle(Paint.Style.FILL); p.setColor(Color.parseColor("#8FA6B7")); p.setTextSize(8.5f * density);
        c.drawText("俯视 X→ / Y↓ · 相对/模型坐标（未重力对齐）", 10 * density, h - 8 * density, p);
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        if (e.getAction() == MotionEvent.ACTION_UP && v != null) {
            float x = e.getX(), y = e.getY();
            // object pick: centroid proximity or inside bbox
            int best = -1; float bd = 34 * density;
            for (int j = 0; j < objCx.length; j++) {
                float d = (float) Math.hypot(x - objCx[j], y - objCy[j]);
                if (d < bd) { bd = d; best = j; }
                if (x >= objBx1[j] - 4 * density && x <= objBx2[j] + 4 * density && y >= objBy1[j] - 4 * density && y <= objBy2[j] + 4 * density) {
                    if (mode == MODE_OBJECTS || best < 0 || d < 26 * density) { best = j; break; }
                }
            }
            if (best >= 0) {
                selected = best; invalidate();
                if (listener != null) listener.onPick(best, -1);
                return true;
            }
            // point pick: nearest projected point
            int pi = -1; float pd = 22 * density;
            for (int i = 0; i < v.n; i += 2) {
                float d = (float) Math.hypot(x - sx[i], y - sy[i]); if (d < pd) { pd = d; pi = i; }
            }
            if (pi >= 0) { selected = -1; invalidate(); if (listener != null) listener.onPick(-1, pi); return true; }
        }
        return true;
    }
}
