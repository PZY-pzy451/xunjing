package com.xunjing.slam;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.view.MotionEvent;
import android.view.View;

import java.util.List;

/**
 * Canvas HUD over the preview: YOLO 2D boxes + Chinese/English labels + score,
 * PiP 3D frame outline.  Feature points / map points / world 3D are drawn by
 * SlamGlOverlayView (GLES) underneath this view.  Coordinates in YOLO boxes are
 * raw analysis-frame pixels (landscape, no rotation); they are mapped through
 * the same sensor-orientation transform used for GL features so they line up
 * with the upright TextureView preview.
 */
public final class SlamHudView extends View {
    private volatile List<MonoYolo.Detection> dets;
    private volatile int rawW = 640, rawH = 480, sensorOrient = 90;
    private volatile int[] pipRect = null;
    private final Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG), stroke = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint text = new Paint(Paint.ANTI_ALIAS_FLAG), labelBg = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path path = new Path();
    private final RectF rf = new RectF();
    private float density;

    public SlamHudView(Context c) {
        super(c);
        density = c.getResources().getDisplayMetrics().density;
        stroke.setStyle(Paint.Style.STROKE);
        stroke.setStrokeWidth(2.2f * density);
        text.setTypeface(Typeface.DEFAULT_BOLD);
        text.setTextSize(10.5f * density);
        labelBg.setColor(Color.parseColor("#D907121A"));
        setClickable(false);
        setFocusable(false);
    }

    @Override public boolean onTouchEvent(MotionEvent e) { return false; }

    public void setDetections(List<MonoYolo.Detection> list, int w, int h, int orient) {
        dets = list; rawW = Math.max(1, w); rawH = Math.max(1, h); sensorOrient = orient; postInvalidateOnAnimation();
    }

    public void setPipRect(int[] r) { pipRect = r; postInvalidateOnAnimation(); }

    /** Raw analysis pixel -> upright preview view pixel, for the camera sensor orientation. */
    public static void rawToView(float x, float y, int rawW, int rawH, int orient, int vw, int vh, float[] out) {
        switch (orient) {
            case -1: // offline replay: raw landscape frame shown directly (aspect-matched preview)
                out[0] = (x / rawW) * vw; out[1] = (y / rawH) * vh; break;
            case 270:
                out[0] = (y / rawH) * vw; out[1] = ((rawW - 1 - x) / rawW) * vh; break;
            case 180:
                out[0] = ((rawW - 1 - x) / rawW) * vw; out[1] = ((rawH - 1 - y) / rawH) * vh; break;
            case 0:
                out[0] = (x / rawW) * vw; out[1] = (y / rawH) * vh; break;
            case 90:
            default:
                out[0] = ((rawH - 1 - y) / rawH) * vw; out[1] = (x / rawW) * vh; break;
        }
    }

    public static int classColor(int classId) {
        // v3.0: one fixed unique colour per semantic class (same source as 3D points/objects/legend)
        return 0xff000000 | IndoorSemantics.colorForClass(classId);
    }

    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        final int W = getWidth(), H = getHeight();
        if (W <= 0 || H <= 0) return;
        // ---- PiP frame ----
        int[] pr = pipRect;
        if (pr != null && pr[2] > 10) {
            rf.set(pr[0], pr[1], pr[0] + pr[2], pr[1] + pr[3]);
            stroke.setColor(Color.parseColor("#992DD4BF"));
            c.drawRoundRect(rf, 10 * density, 10 * density, stroke);
            labelBg.setColor(Color.parseColor("#CC07121A"));
            String lab = "3D · 轨迹/点云/对象";
            float labX = Math.max(4 * density, Math.min(getWidth() - text.measureText(lab) - 8 * density, pr[0] + 4 * density));
            c.drawRoundRect(new RectF(labX, pr[1] + pr[3] - 16 * density, labX + text.measureText(lab) + 10 * density, pr[1] + pr[3] - 3 * density), 5 * density, 5 * density, labelBg);
            text.setColor(Color.parseColor("#B7F5EC"));
            c.drawText(lab, labX + 5 * density, pr[1] + pr[3] - 6 * density, text);
        }
        // ---- YOLO boxes ----
        List<MonoYolo.Detection> list = dets;
        if (list == null || list.isEmpty()) return;
        final float[] q = new float[2];
        for (MonoYolo.Detection d : list) {
            int col = (d.colorRgb & 0xFFFFFF) | 0xFF000000; // canonical fixed class colour (2D/3D/object/legend/map same source)
            fill.setColor((col & 0x00ffffff) | 0x22000000);
            stroke.setColor(col);
            // four corners in view space
            float[][] raw = {{d.x1, d.y1}, {d.x2, d.y1}, {d.x2, d.y2}, {d.x1, d.y2}};
            float[] vx = new float[4], vy = new float[4];
            for (int i = 0; i < 4; i++) { rawToView(raw[i][0], raw[i][1], rawW, rawH, sensorOrient, W, H, q); vx[i] = q[0]; vy[i] = q[1]; }
            path.reset(); path.moveTo(vx[0], vy[0]); for (int i = 1; i < 4; i++) path.lineTo(vx[i], vy[i]); path.close();
            c.drawPath(path, fill);
            c.drawPath(path, stroke);
            float minX = Math.min(Math.min(vx[0], vx[1]), Math.min(vx[2], vx[3]));
            float maxY = Math.max(Math.max(vy[0], vy[1]), Math.max(vy[2], vy[3]));
            float minY = Math.min(Math.min(vy[0], vy[1]), Math.min(vy[2], vy[3]));
            String lab = d.labelZh + " · " + d.labelEn + String.format(java.util.Locale.US, "  %.2f", d.score);
            float tw = text.measureText(lab);
            float lx = Math.max(4 * density, Math.min(W - tw - 15 * density, minX));
            float ly = maxY + 17 * density;
            if (ly > H - 4 * density) ly = minY + 17 * density;
            labelBg.setColor((col & 0x00ffffff) | 0xD9000000);
            c.drawRoundRect(new RectF(lx - 4 * density, ly - 12 * density, lx + tw + 8 * density, ly + 5 * density), 5 * density, 5 * density, labelBg);
            text.setColor(0xffffffff);
            c.drawText(lab, lx + 2 * density, ly, text);
        }
    }
}
