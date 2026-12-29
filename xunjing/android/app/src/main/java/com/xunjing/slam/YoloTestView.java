package com.xunjing.slam;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.view.View;

import java.util.List;

/** Annotated bitmap view for the YOLO test-image dialog (real detections on COCO samples). */
public final class YoloTestView extends View {
    private Bitmap bmp;
    private List<MonoYolo.Detection> dets;
    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG), tx = new Paint(Paint.ANTI_ALIAS_FLAG), bg = new Paint(Paint.ANTI_ALIAS_FLAG);

    public YoloTestView(Context c) {
        super(c);
        tx.setTypeface(Typeface.DEFAULT_BOLD);
        tx.setTextSize(10f * c.getResources().getDisplayMetrics().density);
        bg.setColor(Color.parseColor("#D907121A"));
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(2.2f * c.getResources().getDisplayMetrics().density);
    }

    public void setData(Bitmap b, List<MonoYolo.Detection> d) { bmp = b; dets = d; invalidate(); }

    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        c.drawColor(Color.parseColor("#07101A"));
        if (bmp == null) return;
        final int W = getWidth(), H = getHeight();
        float s = Math.min(W / (float) bmp.getWidth(), H / (float) bmp.getHeight());
        float dw = bmp.getWidth() * s, dh = bmp.getHeight() * s;
        float ox = (W - dw) / 2f, oy = (H - dh) / 2f;
        c.drawBitmap(bmp, null, new RectF(ox, oy, ox + dw, oy + dh), null);
        if (dets == null) return;
        for (MonoYolo.Detection d : dets) {
            int col = (d.colorRgb & 0xFFFFFF) | 0xFF000000;
            p.setColor(col);
            float l = ox + d.x1 * s, t = oy + d.y1 * s, r = ox + d.x2 * s, b = oy + d.y2 * s;
            c.drawRect(l, t, r, b, p);
            String lab = d.labelZh + " · " + d.labelEn + String.format(java.util.Locale.US, "  %.2f", d.score);
            float tw = tx.measureText(lab);
            float lx = Math.max(2, Math.min(W - tw - 10, l));
            float ly = Math.max(tx.getTextSize() + 2, t - 4);
            c.drawRoundRect(new RectF(lx - 3, ly - tx.getTextSize() - 1, lx + tw + 5, ly + 4), 5, 5, bg);
            tx.setColor(0xffffffff);
            c.drawText(lab, lx, ly, tx);
        }
    }
}
