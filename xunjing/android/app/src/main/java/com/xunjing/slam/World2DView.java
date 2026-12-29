package com.xunjing.slam;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.util.AttributeSet;
import android.util.TypedValue;
import android.view.MotionEvent;
import android.view.View;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.Locale;

/**
 * v22 lightweight 2D top-down World view (Canvas, no GL / no AndroidX).
 * World plane: X horizontal, Z vertical (Y is the camera-down axis; info cards show full XYZ).
 * Layers are plain JSON/float arrays handed over by WorldDetailActivity; dense point load is
 * optional and failure of that layer never affects the other layers.
 */
public final class World2DView extends View {

    public interface OnTapListener { void onTap(double wx, double wz, Hit hit); }

    public static final class Hit {
        public String kind = "position", id = "", name = "", sub = "";
        public double x = 0, y = 0, z = 0;
        public float pxDist = 0f;
        public JSONObject ref;
    }

    private float[] traj3 = new float[0];      // x,y,z triplets
    private float[] sparse3 = new float[0];
    private float[] dense3 = new float[0];
    private JSONArray objects = new JSONArray();
    private JSONArray people = new JSONArray();
    private JSONArray annotations = new JSONArray();

    private boolean showTraj = true, showSparse = true, showDense = true, showObjects = true;
    private boolean showPeople = true, showAnnotations = true, showNav = true;
    private String navLabel = "";
    private String emptyText = "暂无可绘制的 2D 几何";

    private float minX = -1, maxX = 1, minZ = -1, maxZ = 1;
    private boolean hasGeometry = false;
    private float viewCx = 0, viewCz = 0, viewScale = 1f;
    private boolean fitPending = true;

    private String selKind = "", selId = "";
    private boolean hasTapPoint = false;
    private float tapWx = 0, tapWz = 0;
    private OnTapListener tapListener;

    private final Paint pPoint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pLine = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pText = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pFill = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pStroke = new Paint(Paint.ANTI_ALIAS_FLAG);
    private Path path = new Path();
    private float[] buf = new float[0];

    private float downX, downY, lastX, lastY, pinchDist, pinchCx, pinchCy, pinchScale;
    private boolean dragging = false;
    private long downTime = 0;
    private int touchSlop;

    public World2DView(Context c) { super(c); init(c); }
    public World2DView(Context c, AttributeSet a) { super(c, a); init(c); }

    private void init(Context c) {
        setBackground(MonoUi.rounded(Color.parseColor("#08141E"), (int) dp(16), (int) dp(1), Color.parseColor("#1E3A4C")));
        setClickable(true);
        setContentDescription("世界 2D 地图（轨迹/稀疏/稠密/语义/人员/标注）");
        touchSlop = android.view.ViewConfiguration.get(c).getScaledTouchSlop();
        pPoint.setStyle(Paint.Style.FILL);
        pLine.setStyle(Paint.Style.STROKE);
        pLine.setStrokeCap(Paint.Cap.ROUND);
        pLine.setStrokeJoin(Paint.Join.ROUND);
        pText.setTextSize(sp(9.5f));
        pText.setColor(Color.parseColor("#D7E8F2"));
        pStroke.setStyle(Paint.Style.STROKE);
        pFill.setStyle(Paint.Style.FILL);
    }

    private float dp(float v) { return TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v, getResources().getDisplayMetrics()); }
    private float sp(float v) { return TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, v, getResources().getDisplayMetrics()); }

    public void setTapListener(OnTapListener l) { tapListener = l; }
    public void setNavLabel(String label) { navLabel = label == null ? "" : label; invalidate(); }
    public void setEmptyText(String t) { emptyText = t == null ? "" : t; invalidate(); }

    public void setData(float[] traj, float[] sparse, JSONArray objects, JSONArray people, JSONArray annotations) {
        boolean wasEmpty = !hasGeometry;
        this.traj3 = traj == null ? new float[0] : traj;
        this.sparse3 = sparse == null ? new float[0] : sparse;
        this.objects = objects == null ? new JSONArray() : objects;
        this.people = people == null ? new JSONArray() : people;
        this.annotations = annotations == null ? new JSONArray() : annotations;
        recomputeBounds();
        if (fitPending || wasEmpty) { resetFit(); }
        invalidate();
    }

    public void setDense(float[] dense) {
        boolean wasEmpty = !hasGeometry;
        this.dense3 = dense == null ? new float[0] : dense;
        recomputeBounds();
        // when the optional dense cloud arrives it may enlarge the world bounds (e.g. DEMO worlds with only a fixture)
        if (this.dense3.length > 0 || fitPending || wasEmpty) resetFit();
        invalidate();
    }

    public void setLayers(boolean traj, boolean sparse, boolean dense, boolean obj, boolean peopleL, boolean ann, boolean nav) {
        showTraj = traj; showSparse = sparse; showDense = dense; showObjects = obj; showPeople = peopleL; showAnnotations = ann; showNav = nav;
        invalidate();
    }

    public void setSelection(String kind, String id) { selKind = kind == null ? "" : kind; selId = id == null ? "" : id; hasTapPoint = false; invalidate(); }
    public void setTapMarker(double wx, double wz) { tapWx = (float) wx; tapWz = (float) wz; hasTapPoint = true; selKind = ""; selId = ""; invalidate(); }
    public int densePointCount() { return dense3.length / 3; }
    public int sparsePointCount() { return sparse3.length / 3; }
    public int trajectoryCount() { return traj3.length / 3; }

    // ----- screen transform -----
    private float sx(float x) { return getWidth() * 0.5f + (x - viewCx) * viewScale; }
    private float sz(float z) { return getHeight() * 0.5f + (z - viewCz) * viewScale; }
    private float worldX(float px) { return (px - getWidth() * 0.5f) / viewScale + viewCx; }
    private float worldZ(float py) { return (py - getHeight() * 0.5f) / viewScale + viewCz; }

    private void recomputeBounds() {
        float mnx = Float.MAX_VALUE, mxx = -Float.MAX_VALUE, mnz = Float.MAX_VALUE, mxz = -Float.MAX_VALUE;
        boolean any = false;
        if (traj3.length >= 3) { for (int i = 0; i + 2 < traj3.length; i += 3) { float x = traj3[i], z = traj3[i + 2]; if (Float.isFinite(x) && Float.isFinite(z)) { mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); any = true; } } }
        if (sparse3.length >= 3) { for (int i = 0; i + 2 < sparse3.length; i += 3) { float x = sparse3[i], z = sparse3[i + 2]; if (Float.isFinite(x) && Float.isFinite(z)) { mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); any = true; } } }
        if (dense3.length >= 3) {
            // dense can be much larger than sparse (host demo). Only use it for bounds when it is the only data,
            // or when its extent is comparable so a mismatched scale does not squash the sparse view.
            float dmnx = Float.MAX_VALUE, dmxx = -Float.MAX_VALUE, dmnz = Float.MAX_VALUE, dmxz = -Float.MAX_VALUE;
            for (int i = 0; i + 2 < dense3.length; i += 3) { float x = dense3[i], z = dense3[i + 2]; if (!Float.isFinite(x) || !Float.isFinite(z)) continue; dmnx = Math.min(dmnx, x); dmxx = Math.max(dmxx, x); dmnz = Math.min(dmnz, z); dmxz = Math.max(dmxz, z); }
            boolean comparable = !any || (Math.max(dmxx - dmnx, dmxz - dmnz) < 3.5f * Math.max(0.001f, Math.max(mxx - mnx, mxz - mnz))) || (dmxx >= mnx && dmnx <= mxx && dmxz >= mnz && dmnz <= mxz);
            if (comparable && dmnx < dmxx) { mnx = Math.min(mnx, dmnx); mxx = Math.max(mxx, dmxx); mnz = Math.min(mnz, dmnz); mxz = Math.max(mxz, dmxz); any = true; }
        }
        for (int i = 0; i < objects.length(); i++) { JSONObject o = objects.optJSONObject(i); if (o == null) continue; JSONArray c = o.optJSONArray("center"); if (c == null || c.length() < 3) continue; float x = (float) c.optDouble(0), z = (float) c.optDouble(2); mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); any = true; }
        for (int i = 0; i < people.length(); i++) {
            JSONObject t = people.optJSONObject(i); if (t == null) continue;
            JSONArray pts = t.optJSONArray("points");
            if (pts != null) for (int j = 0; j < pts.length(); j++) { JSONObject p = pts.optJSONObject(j); if (p == null) continue; JSONArray c = p.optJSONArray("xyz"); if (c == null || c.length() < 3) continue; float x = (float) c.optDouble(0), z = (float) c.optDouble(2); mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); any = true; }
        }
        for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a == null) continue; JSONArray c = a.optJSONArray("xyz"); if (c == null || c.length() < 3) continue; float x = (float) c.optDouble(0), z = (float) c.optDouble(2); mnx = Math.min(mnx, x); mxx = Math.max(mxx, x); mnz = Math.min(mnz, z); mxz = Math.max(mxz, z); any = true; }
        if (!any) { hasGeometry = false; minX = -1; maxX = 1; minZ = -1; maxZ = 1; return; }
        hasGeometry = true;
        float spanX = Math.max(mxx - mnx, 0.5f), spanZ = Math.max(mxz - mnz, 0.5f);
        float margin = Math.max(spanX, spanZ) * 0.08f;
        minX = mnx - margin; maxX = mxx + margin; minZ = mnz - margin; maxZ = mxz + margin;
    }

    /** Fit all loaded geometry into the view with padding. */
    public void resetFit() {
        fitPending = false;
        int w = getWidth(), h = getHeight();
        if (w <= 0 || h <= 0) { fitPending = true; return; }
        float pad = dp(18);
        float availW = Math.max(1, w - 2 * pad), availH = Math.max(1, h - 2 * pad);
        float spanX = Math.max(0.5f, maxX - minX), spanZ = Math.max(0.5f, maxZ - minZ);
        viewScale = Math.min(availW / spanX, availH / spanZ);
        viewCx = (minX + maxX) * 0.5f;
        viewCz = (minZ + maxZ) * 0.5f;
        invalidate();
    }

    @Override protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        resetFit();
    }

    // ----- rendering -----
    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        int w = getWidth(), h = getHeight();
        if (w <= 0 || h <= 0) return;

        pPoint.setColor(Color.parseColor("#38546A")); pPoint.setAlpha(70);
        pPoint.setStrokeWidth(dp(1));
        for (int gx = -2; gx <= 2; gx++) canvas.drawLine(w * 0.5f + gx * w * 0.2f, 0, w * 0.5f + gx * w * 0.2f, h, pPoint);
        for (int gy = -2; gy <= 2; gy++) canvas.drawLine(0, h * 0.5f + gy * h * 0.2f, w, h * 0.5f + gy * h * 0.2f, pPoint);
        pPoint.setAlpha(255);

        if (!hasGeometry) {
            pText.setTextAlign(Paint.Align.CENTER);
            pText.setColor(Color.parseColor("#7D9AAE"));
            pText.setTextSize(sp(11f));
            canvas.drawText(emptyText, w * 0.5f, h * 0.5f, pText);
            pText.setTextAlign(Paint.Align.LEFT);
            return;
        }

        // dense points (optional layer) – draw first (background)
        if (showDense && dense3.length >= 3) {
            int n = dense3.length / 3;
            if (buf.length < n * 2) buf = new float[n * 2];
            for (int i = 0; i < n; i++) { buf[i * 2] = sx(dense3[i * 3]); buf[i * 2 + 1] = sz(dense3[i * 3 + 2]); }
            pPoint.setColor(Color.parseColor("#708C9F")); pPoint.setAlpha(150); pPoint.setStrokeWidth(dp(1.8f));
            canvas.drawPoints(buf, 0, n * 2, pPoint); pPoint.setAlpha(255);
        }
        // sparse points
        if (showSparse && sparse3.length >= 3) {
            int n = sparse3.length / 3;
            if (buf.length < n * 2) buf = new float[n * 2];
            for (int i = 0; i < n; i++) { buf[i * 2] = sx(sparse3[i * 3]); buf[i * 2 + 1] = sz(sparse3[i * 3 + 2]); }
            pPoint.setColor(Color.parseColor("#63B6DE")); pPoint.setAlpha(225); pPoint.setStrokeWidth(dp(2.4f));
            canvas.drawPoints(buf, 0, n * 2, pPoint); pPoint.setAlpha(255);
        }
        // trajectory polyline
        if (showTraj && traj3.length >= 3) {
            path.reset();
            boolean first = true;
            for (int i = 0; i + 2 < traj3.length; i += 3) {
                float x = sx(traj3[i]), y = sz(traj3[i + 2]);
                if (!Float.isFinite(x) || !Float.isFinite(y)) continue;
                if (first) { path.moveTo(x, y); first = false; } else path.lineTo(x, y);
            }
            if (!first) {
                pLine.setColor(Color.parseColor("#2DD4BF")); pLine.setAlpha(235); pLine.setStrokeWidth(dp(2.2f));
                canvas.drawPath(path, pLine); pLine.setAlpha(255);
                // start / latest markers
                pFill.setColor(Color.parseColor("#A7F3D0")); canvas.drawCircle(sx(traj3[0]), sz(traj3[2]), dp(3.2f), pFill);
                int li = traj3.length - 3;
                pFill.setColor(Color.parseColor("#FBBF24")); canvas.drawCircle(sx(traj3[li]), sz(traj3[li + 2]), dp(3.8f), pFill);
            }
        }
        // semantic objects
        if (showObjects) {
            for (int i = 0; i < objects.length() && i < 120; i++) {
                JSONObject o = objects.optJSONObject(i); if (o == null) continue;
                JSONArray c = o.optJSONArray("center"); if (c == null || c.length() < 3) continue;
                float x = sx((float) c.optDouble(0)), y = sz((float) c.optDouble(2));
                int col = Color.parseColor("#F472B6");
                JSONArray ca = o.optJSONArray("color"); if (ca != null && ca.length() >= 3) col = Color.rgb(ca.optInt(0, 244), ca.optInt(1, 114), ca.optInt(2, 182));
                pFill.setColor(col); pFill.setAlpha(215); canvas.drawCircle(x, y, dp(5.5f), pFill); pFill.setAlpha(255);
                pStroke.setColor(Color.parseColor("#F4FAFF")); pStroke.setStrokeWidth(dp(1f)); canvas.drawCircle(x, y, dp(5.5f), pStroke);
                String label = o.optString("class_zh", o.optString("class_en", o.optString("label", "对象")));
                if (label.length() > 8) label = label.substring(0, 8);
                pText.setColor(Color.parseColor("#FFE4F2")); pText.setTextSize(sp(8.5f)); pText.setTextAlign(Paint.Align.LEFT);
                canvas.drawText(label, x + dp(7), y - dp(4), pText);
            }
        }
        // people tracks
        if (showPeople) {
            for (int i = 0; i < people.length(); i++) {
                JSONObject t = people.optJSONObject(i); if (t == null) continue;
                JSONArray pts = t.optJSONArray("points"); if (pts == null) continue;
                boolean fixture = "demo_fixture".equals(t.optString("source", ""));
                path.reset(); boolean first = true; float lx = 0, ly = 0;
                for (int j = 0; j < pts.length(); j++) {
                    JSONObject p = pts.optJSONObject(j); if (p == null) continue;
                    JSONArray c = p.optJSONArray("xyz"); if (c == null || c.length() < 3) continue;
                    float x = sx((float) c.optDouble(0)), y = sz((float) c.optDouble(2));
                    if (first) { path.moveTo(x, y); first = false; } else path.lineTo(x, y);
                    lx = x; ly = y;
                    pFill.setColor(fixture ? Color.parseColor("#FB923C") : Color.parseColor("#F59E0B"));
                    canvas.drawCircle(x, y, dp(2.8f), pFill);
                    pFill.setColor(Color.parseColor("#08141E")); canvas.drawCircle(x, y, dp(1.1f), pFill);
                }
                if (!first) {
                    pLine.setColor(fixture ? Color.parseColor("#FB923C") : Color.parseColor("#F59E0B")); pLine.setStrokeWidth(dp(2.1f));
                    canvas.drawPath(path, pLine);
                    pStroke.setColor(Color.parseColor("#FFF2D6")); pStroke.setStrokeWidth(dp(1.6f)); canvas.drawCircle(lx, ly, dp(7f), pStroke);
                }
                String id = t.optString("id", "P" + (i + 1));
                String shortId = id.replace("demo-person-", "P").replace("person-", "P");
                String label = (fixture ? "DEMO " : "") + "人员 " + shortId;
                pText.setColor(fixture ? Color.parseColor("#FDBA74") : Color.parseColor("#FCD34D")); pText.setTextSize(sp(9f));
                canvas.drawText(label, lx + dp(9), ly + dp(4), pText);
            }
        }
        // annotations (goals = flags, notes = stars/diamonds)
        if (showAnnotations) {
            for (int i = 0; i < annotations.length(); i++) {
                JSONObject a = annotations.optJSONObject(i); if (a == null) continue;
                JSONArray c = a.optJSONArray("xyz"); if (c == null || c.length() < 3) continue;
                float x = sx((float) c.optDouble(0)), y = sz((float) c.optDouble(2));
                boolean goal = "goal".equals(a.optString("type", ""));
                if (goal) {
                    pLine.setColor(Color.parseColor("#F97316")); pLine.setStrokeWidth(dp(2.2f));
                    canvas.drawLine(x, y, x, y - dp(16), pLine);
                    path.reset(); path.moveTo(x, y - dp(16)); path.lineTo(x + dp(12), y - dp(11)); path.lineTo(x, y - dp(6)); path.close();
                    pFill.setColor(Color.parseColor("#FB923C")); canvas.drawPath(path, pFill);
                } else {
                    // four-point star in blue
                    path.reset();
                    float r1 = dp(8), r2 = dp(3.2f);
                    for (int k = 0; k < 8; k++) { double ang = -Math.PI / 2 + k * Math.PI / 4; float rr = (k % 2 == 0) ? r1 : r2; float px = x + (float) Math.cos(ang) * rr, py = y + (float) Math.sin(ang) * rr; if (k == 0) path.moveTo(px, py); else path.lineTo(px, py); }
                    path.close(); pFill.setColor(Color.parseColor("#93C5FD")); canvas.drawPath(path, pFill);
                }
                String label = a.optString(goal ? "label" : "text", "");
                if (label.isEmpty()) label = goal ? "目标" : "备注";
                if (label.length() > 10) label = label.substring(0, 10) + "…";
                pText.setColor(goal ? Color.parseColor("#FDBA74") : Color.parseColor("#BFDBFE")); pText.setTextSize(sp(8.5f));
                canvas.drawText((goal ? "⚑ " : "★ ") + label, x + dp(6), y - (goal ? dp(18) : dp(9)), pText);
            }
        }

        // selection ring
        if (!selKind.isEmpty()) {
            float cx = Float.NaN, cy = Float.NaN;
            if ("annotation".equals(selKind)) { JSONObject a = findAnnotation(selId); JSONArray c = a == null ? null : a.optJSONArray("xyz"); if (c != null && c.length() >= 3) { cx = sx((float) c.optDouble(0)); cy = sz((float) c.optDouble(2)); } }
            else if ("object".equals(selKind)) { JSONObject o = findObject(selId); JSONArray c = o == null ? null : o.optJSONArray("center"); if (c != null && c.length() >= 3) { cx = sx((float) c.optDouble(0)); cy = sz((float) c.optDouble(2)); } }
            if (!Float.isNaN(cx)) {
                pStroke.setColor(Color.parseColor("#FDE047")); pStroke.setStrokeWidth(dp(2.2f));
                canvas.drawCircle(cx, cy, dp(16), pStroke);
            }
        }
        if (hasTapPoint) {
            float x = sx(tapWx), y = sz(tapWz);
            pStroke.setColor(Color.parseColor("#FDE047")); pStroke.setStrokeWidth(dp(2f));
            canvas.drawCircle(x, y, dp(9), pStroke);
            canvas.drawLine(x - dp(14), y, x + dp(14), y, pStroke);
            canvas.drawLine(x, y - dp(14), x, y + dp(14), pStroke);
        }

        // nav DEMO badge
        if (showNav && navLabel != null && !navLabel.isEmpty()) {
            pFill.setColor(Color.parseColor("#3B2A63")); pFill.setAlpha(225);
            RectF r = new RectF(dp(10), dp(10), Math.min(w - dp(10), dp(10) + dp(220)), dp(32));
            canvas.drawRoundRect(r, dp(8), dp(8), pFill); pFill.setAlpha(255);
            pText.setColor(Color.parseColor("#D8C7FF")); pText.setTextSize(sp(8.5f));
            canvas.save(); canvas.clipRect(r); canvas.drawText("导航层 · " + navLabel + "（DEMO）", dp(16), dp(25), pText); canvas.restore();
        }

        // legend / hint
        pText.setColor(Color.parseColor("#7D9AAE")); pText.setTextSize(sp(8f)); pText.setTextAlign(Paint.Align.RIGHT);
        canvas.drawText("X→  Z↓ · 相对单位（非米制）· 双指缩放/拖动", w - dp(10), h - dp(8), pText);
        pText.setTextAlign(Paint.Align.LEFT);
    }

    private JSONObject findAnnotation(String id) { for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a != null && id.equals(a.optString("id", ""))) return a; } return null; }
    private JSONObject findObject(String id) { for (int i = 0; i < objects.length(); i++) { JSONObject a = objects.optJSONObject(i); if (a != null && id.equals(String.valueOf(a.opt("id")))) return a; } return null; }

    // ----- touch -----
    @Override public boolean onTouchEvent(MotionEvent e) {
        if (!hasGeometry) return super.onTouchEvent(e);
        int action = e.getActionMasked();
        switch (action) {
            case MotionEvent.ACTION_DOWN:
                downX = lastX = e.getX(); downY = lastY = e.getY(); downTime = System.currentTimeMillis(); dragging = false;
                if (getParent() != null) getParent().requestDisallowInterceptTouchEvent(true);
                return true;
            case MotionEvent.ACTION_POINTER_DOWN:
                if (e.getPointerCount() >= 2) {
                    pinchDist = distance(e, 0, 1); pinchCx = (e.getX(0) + e.getX(1)) * 0.5f; pinchCy = (e.getY(0) + e.getY(1)) * 0.5f; pinchScale = viewScale; dragging = true;
                }
                return true;
            case MotionEvent.ACTION_MOVE:
                if (e.getPointerCount() >= 2) {
                    float d = distance(e, 0, 1);
                    if (pinchDist > 1f && d > 1f) {
                        float wx = worldX(pinchCx), wz = worldZ(pinchCy);
                        float ns = pinchScale * (d / pinchDist);
                        float maxS = Math.max(getWidth(), getHeight()) * 10f, minS = Math.min(getWidth(), getHeight()) / Math.max(1f, Math.max(maxX - minX, maxZ - minZ)) * 0.2f;
                        ns = Math.max(minS, Math.min(maxS, ns));
                        viewScale = ns; viewCx = wx - (pinchCx - getWidth() * 0.5f) / viewScale; viewCz = wz - (pinchCy - getHeight() * 0.5f) / viewScale;
                        invalidate();
                    }
                    return true;
                }
                float x = e.getX(), y = e.getY();
                if (!dragging && Math.abs(x - downX) + Math.abs(y - downY) > touchSlop) dragging = true;
                if (dragging) {
                    viewCx -= (x - lastX) / viewScale; viewCz -= (y - lastY) / viewScale; invalidate();
                }
                lastX = x; lastY = y;
                return true;
            case MotionEvent.ACTION_POINTER_UP:
                // reset drag anchor to the remaining pointer to avoid a jump
                if (e.getPointerCount() >= 2) { lastX = e.getX(); lastY = e.getY(); }
                return true;
            case MotionEvent.ACTION_UP:
                if (getParent() != null) getParent().requestDisallowInterceptTouchEvent(false);
                if (!dragging && System.currentTimeMillis() - downTime < 600) {
                    performClick();
                    handleTap(e.getX(), e.getY());
                }
                return true;
            case MotionEvent.ACTION_CANCEL:
                if (getParent() != null) getParent().requestDisallowInterceptTouchEvent(false);
                return true;
        }
        return super.onTouchEvent(e);
    }

    @Override public boolean performClick() { super.performClick(); return true; }

    private static float distance(MotionEvent e, int a, int b) {
        float dx = e.getX(a) - e.getX(b), dy = e.getY(a) - e.getY(b);
        return (float) Math.sqrt(dx * dx + dy * dy);
    }

    private void handleTap(float px, float py) {
        double wx = worldX(px), wz = worldZ(py);
        double maxR = dp(30);
        Hit best = null; double bestScore = Double.MAX_VALUE;
        // annotations
        if (showAnnotations) {
            for (int i = 0; i < annotations.length(); i++) {
                JSONObject a = annotations.optJSONObject(i); if (a == null) continue;
                JSONArray c = a.optJSONArray("xyz"); if (c == null || c.length() < 3) continue;
                double d = distPx(sx((float) c.optDouble(0)), sz((float) c.optDouble(2)), px, py) - dp(10);
                if (d <= maxR && d < bestScore) { Hit h = new Hit(); h.kind = "annotation"; h.id = a.optString("id", ""); h.ref = a; h.x = c.optDouble(0); h.y = c.optDouble(1); h.z = c.optDouble(2); h.pxDist = (float) d; best = h; bestScore = d; }
            }
        }
        // objects
        if (showObjects) {
            for (int i = 0; i < objects.length(); i++) {
                JSONObject o = objects.optJSONObject(i); if (o == null) continue;
                JSONArray c = o.optJSONArray("center"); if (c == null || c.length() < 3) continue;
                double d = distPx(sx((float) c.optDouble(0)), sz((float) c.optDouble(2)), px, py) - dp(8);
                if (d <= maxR && d < bestScore) { Hit h = new Hit(); h.kind = "object"; h.id = String.valueOf(o.opt("id")); h.ref = o; h.x = c.optDouble(0); h.y = c.optDouble(1); h.z = c.optDouble(2); h.pxDist = (float) d; best = h; bestScore = d; }
            }
        }
        // person track points
        if (showPeople) {
            for (int i = 0; i < people.length(); i++) {
                JSONObject t = people.optJSONObject(i); if (t == null) continue;
                JSONArray pts = t.optJSONArray("points"); if (pts == null) continue;
                for (int j = 0; j < pts.length(); j++) {
                    JSONObject p = pts.optJSONObject(j); if (p == null) continue;
                    JSONArray c = p.optJSONArray("xyz"); if (c == null || c.length() < 3) continue;
                    double d = distPx(sx((float) c.optDouble(0)), sz((float) c.optDouble(2)), px, py) - dp(6);
                    if (d <= maxR && d < bestScore) { Hit h = new Hit(); h.kind = "person"; h.id = t.optString("id", ""); h.ref = t; h.x = c.optDouble(0); h.y = c.optDouble(1); h.z = c.optDouble(2); h.pxDist = (float) d; best = h; bestScore = d; }
                }
            }
        }
        // sparse points
        if (showSparse) {
            for (int i = 0; i + 2 < sparse3.length; i += 3) {
                double d = distPx(sx(sparse3[i]), sz(sparse3[i + 2]), px, py) - dp(2);
                if (d <= dp(20) && d < bestScore) { Hit h = new Hit(); h.kind = "sparse"; h.id = "s" + (i / 3); h.x = sparse3[i]; h.y = sparse3[i + 1]; h.z = sparse3[i + 2]; h.pxDist = (float) d; best = h; bestScore = d; }
            }
        }
        // trajectory points
        if (showTraj) {
            for (int i = 0; i + 2 < traj3.length; i += 3) {
                double d = distPx(sx(traj3[i]), sz(traj3[i + 2]), px, py) - dp(2);
                if (d <= dp(22) && d < bestScore) { Hit h = new Hit(); h.kind = "trajectory"; h.id = "t" + (i / 3); h.x = traj3[i]; h.y = traj3[i + 1]; h.z = traj3[i + 2]; h.pxDist = (float) d; best = h; bestScore = d; }
            }
        }
        if (best == null) {
            best = new Hit(); best.kind = "position"; best.id = ""; best.x = wx; best.y = 0; best.z = wz; best.name = String.format(Locale.US, "位置 %.2f, %.2f", wx, wz);
        }
        if (tapListener != null) tapListener.onTap(wx, wz, best);
    }

    private static double distPx(float x1, float y1, float x2, float y2) {
        double dx = x1 - x2, dy = y1 - y2; return Math.sqrt(dx * dx + dy * dy);
    }
}
