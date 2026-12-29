package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import org.json.JSONObject;

/**
 * Offline 3D map viewer: loads mono_maps/<id>/map.json (or the most recent map)
 * and renders trajectory, white map points, semantic-coloured points, object 3D
 * wireframe boxes + labels, world XYZ axes and the last camera frustum.
 */
public final class MonoMapViewActivity extends Activity {
    public static final String EXTRA_MAP_ID = "map_id";
    public static final String EXTRA_MAP_FILE = "map_file";
    private MonoMapGLView gl;
    private LabelOverlay labels;
    private Mono3DScene scene;
    private JSONObject map;
    private Button autoBtn;
    private TextView fpsText;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (fpsText != null && gl != null) fpsText.setText(String.format(java.util.Locale.US, "3D 渲染 %.1f FPS · 拖拽旋转 / 双指缩放", gl.getFps()));
            if (labels != null) labels.invalidate();
            ui.postDelayed(this, 250);
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        final Window w = getWindow();
        w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);

        String id = getIntent() == null ? null : getIntent().getStringExtra(EXTRA_MAP_ID);
        String mapFile = getIntent() == null ? null : getIntent().getStringExtra(EXTRA_MAP_FILE);
        if (mapFile != null && !mapFile.isEmpty()) {
            java.io.File lf = new java.io.File(mapFile);
            if (lf.isFile()) {
                try { map = new JSONObject(MonoMapStore.readText(lf)); id = "live_snapshot"; } catch (Throwable t) { android.util.Log.w("MonoMapView", "read live map: " + t); }
            }
        }
        if (map == null && id != null && !id.isEmpty()) map = MonoMapStore.loadMap(this, id);
        if (map == null) {
            MonoMapStore.Summary s = MonoMapStore.latestSummary(this);
            if (s != null) { map = s.map; id = s.id; }
        }
        if (map == null) { finish(); return; }
        scene = Mono3DScene.fromMapJson(map);

        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(Color.parseColor("#07101A"));
        gl = new MonoMapGLView(this);
        root.addView(gl, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        labels = new LabelOverlay();
        root.addView(labels, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        gl.setScene(scene);
        labels.setData(scene, gl);

        // top bar
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.VERTICAL);
        top.setPadding(MonoUi.dp(this, 16), MonoUi.dp(this, 8), MonoUi.dp(this, 16), MonoUi.dp(this, 8));
        top.setBackground(new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[]{0xE607101A, 0x0007101A}));
        LinearLayout titleRow = new LinearLayout(this); titleRow.setOrientation(LinearLayout.HORIZONTAL); titleRow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        titleRow.addView(back);
        Button denseBtn = MonoUi.small(this, "稠密3D");
        denseBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new android.content.Intent(MonoMapViewActivity.this, DenseMapActivity.class)); } });
        titleRow.addView(denseBtn);
        TextView title = MonoUi.title(this, "  " + map.optString("name", "单目地图") + "  ·  3D", 16, getColor(R.color.studio_text));
        titleRow.addView(title, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        top.addView(titleRow);
        TextView info = MonoUi.text(this, sceneInfo(), 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        info.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, top, info, 4);
        fpsText = MonoUi.mono(this, "", 9, getColor(R.color.studio_dim));
        MonoUi.addTop(this, top, fpsText, 2);
        root.addView(top, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.TOP));

        // legend row near bottom above controls
        LinearLayout legend = new LinearLayout(this); legend.setOrientation(LinearLayout.HORIZONTAL); legend.setGravity(Gravity.CENTER);
        legend.addView(MonoUi.chip(this, "● 轨迹", Color.parseColor("#2DE6CC"), Color.parseColor("#CC0B1622"), 0));
        legend.addView(MonoUi.chip(this, " ● 地图点", Color.parseColor("#EAF3F8"), Color.parseColor("#CC0B1622"), 0));
        legend.addView(MonoUi.chip(this, " ● 语义点/对象", Color.parseColor("#F3B54A"), Color.parseColor("#CC0B1622"), 0));
        legend.addView(MonoUi.chip(this, " ━ XYZ / 视锥", Color.parseColor("#93C5FD"), Color.parseColor("#CC0B1622"), 0));

        LinearLayout bottom = new LinearLayout(this); bottom.setOrientation(LinearLayout.VERTICAL);
        bottom.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 4), MonoUi.dp(this, 12), MonoUi.dp(this, 8));
        bottom.setBackground(new GradientDrawable(GradientDrawable.Orientation.BOTTOM_TOP, new int[]{0xF207101A, 0x0007101A}));
        if (scene.planeCount + scene.lineCount + (scene.hasGrid ? 1 : 0) + (scene.hasPath ? 1 : 0) > 0) {
            android.widget.HorizontalScrollView hs = new android.widget.HorizontalScrollView(this);
            hs.setHorizontalScrollBarEnabled(false);
            LinearLayout lrow = new LinearLayout(this); lrow.setOrientation(LinearLayout.HORIZONTAL);
            final String[] lnm = {"点", "线", "面", "语义", "网格", "轨迹", "路径"};
            final Button[] lbs = new Button[7];
            for (int i = 0; i < 7; i++) {
                final int idx = i;
                lbs[i] = MonoUi.small(this, "● " + lnm[i]);
                lbs[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                    switch (idx) {
                        case 0: scene.showPoints = !scene.showPoints; break;
                        case 1: scene.showLines = !scene.showLines; break;
                        case 2: scene.showPlanes = !scene.showPlanes; break;
                        case 3: scene.showSemantics = !scene.showSemantics; break;
                        case 4: scene.showGrid = !scene.showGrid; break;
                        case 5: scene.showTraj = !scene.showTraj; break;
                        case 6: scene.showPath = !scene.showPath; break;
                    }
                    boolean on = idx == 0 ? scene.showPoints : idx == 1 ? scene.showLines : idx == 2 ? scene.showPlanes : idx == 3 ? scene.showSemantics : idx == 4 ? scene.showGrid : idx == 5 ? scene.showTraj : scene.showPath;
                    lbs[idx].setText((on ? "● " : "○ ") + lnm[idx]);
                    gl.requestRender(); labels.invalidate();
                    android.util.Log.i("MonoMapView", "LAYER_TOGGLE " + lnm[idx] + "=" + on);
                } });
                LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT);
                lp.rightMargin = MonoUi.dp(this, 4); lrow.addView(lbs[i], lp);
            }
            hs.addView(lrow); bottom.addView(hs);
        }
        bottom.addView(legend);
        LinearLayout ctl = new LinearLayout(this); ctl.setOrientation(LinearLayout.HORIZONTAL);
        autoBtn = MonoUi.small(this, "自动旋转：开"); autoBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.autoRotate = !gl.autoRotate; autoBtn.setText(gl.autoRotate ? "自动旋转：开" : "自动旋转：关"); } });
        Button rst = MonoUi.small(this, "重置视角"); rst.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.resetView(); } });
        Button zin = MonoUi.small(this, "放大 ＋"); zin.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.zoomBy(0.78f); } });
        Button zout = MonoUi.small(this, "缩小 －"); zout.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.zoomBy(1.28f); } });
        for (Button bb : new Button[]{autoBtn, rst, zin, zout}) {
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f); lp.leftMargin = MonoUi.dp(this, 5); lp.rightMargin = MonoUi.dp(this, 1); ctl.addView(bb, lp);
        }
        bottom.addView(ctl);
        root.addView(bottom, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM));

        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                int t = in.getSystemWindowInsetTop(), bt = in.getSystemWindowInsetBottom();
                top.setPadding(MonoUi.dp(MonoMapViewActivity.this, 16), t + MonoUi.dp(MonoMapViewActivity.this, 6), MonoUi.dp(MonoMapViewActivity.this, 16), MonoUi.dp(MonoMapViewActivity.this, 6));
                bottom.setPadding(MonoUi.dp(MonoMapViewActivity.this, 12), MonoUi.dp(MonoMapViewActivity.this, 4), MonoUi.dp(MonoMapViewActivity.this, 12), bt + MonoUi.dp(MonoMapViewActivity.this, 8));
                return in;
            }
        });
        setContentView(root);
        android.util.Log.i("MonoMapView", "OPEN_MAP id=" + id + " objects=" + scene.objectCount + " points=" + scene.mapPointCount + " poses=" + scene.trajectoryPoses + " semantic=" + scene.semanticPointCount);
    }

    private String sceneInfo() {
        JSONObject cal = map.optJSONObject("calibration");
        String cid = cal == null ? "?" : cal.optString("calibration_id", cal.optString("profile_id", "?"));
        JSONObject st = map.optJSONObject("stats");
        String spInfo = "";
        JSONObject sp = map.optJSONObject("spatial");
        if (sp != null) {
            JSONObject an = sp.optJSONObject("anchor"); JSONObject sc = an == null ? null : an.optJSONObject("scale");
            spInfo = "\n点-线-面 " + scene.planeCount + " 面 / " + scene.lineCount + " 线"
                    + (scene.hasGrid ? " · 栅格 " + scene.gridCols + "×" + scene.gridRows + (scene.gridMetric ? " (metric)" : " (relative)") : "")
                    + (scene.hasPath ? " · 路径 " + scene.pathPointCount + " 点" : "")
                    + (sc != null && sc.optBoolean("valid", false) ? String.format(java.util.Locale.US, " · scale %.4f m/unit", sc.optDouble("m_per_unit")) : " · scale relative_unit");
        }
        return "对象 " + scene.objectCount + " · 地图点 " + scene.mapPointCount + " · 语义点 " + scene.semanticPointCount
                + " · 轨迹 " + scene.trajectoryPoses + " 位姿" + (st != null ? " · 时长 " + String.format(java.util.Locale.US, "%.1f s", st.optDouble("duration_s", 0)) : "")
                + "\n标定 " + cid + " · 单目相对尺度（非米） · 离线加载自 mono_maps/" + map.optString("id", "") + "/map.json" + spInfo + "\n拖动旋转 · 双指缩放 · 切换自动旋转 · 图层按钮 点/线/面/语义/网格/轨迹/路径";
    }

    @Override protected void onResume() { super.onResume(); gl.onResume(); ui.post(tick); }
    @Override protected void onPause() { ui.removeCallbacks(tick); gl.onPause(); super.onPause(); }
    @Override protected void onDestroy() { ui.removeCallbacks(tick); super.onDestroy(); }

    private final class LabelOverlay extends View {
        private Mono3DScene s; private MonoMapGLView v;
        private final float density = getResources().getDisplayMetrics().density;
        private final Paint bg = new Paint(Paint.ANTI_ALIAS_FLAG), tx = new Paint(Paint.ANTI_ALIAS_FLAG), dot = new Paint(Paint.ANTI_ALIAS_FLAG);
        LabelOverlay() {
            super(MonoMapViewActivity.this);
            bg.setColor(Color.parseColor("#CC07121A")); tx.setColor(Color.parseColor("#EAF3F8")); tx.setTextSize(MonoUi.dp(MonoMapViewActivity.this, 10));
            tx.setTypeface(Typeface.DEFAULT_BOLD); dot.setStyle(Paint.Style.FILL);
        }
        void setData(Mono3DScene s, MonoMapGLView v) { this.s = s; this.v = v; invalidate(); }
        @Override protected void onDraw(Canvas c) {
            super.onDraw(c);
            if (s == null || v == null) return;
            OrbitCamera cam = v.camera;
            final float[] out = new float[3];
            // world axes labels
            float ax = s.radius * 0.5f;
            String[] names = {"X", "Y", "Z"}; int[] cols = {0xF87171, 0x4ADE80, 0x60A5FA};
            float[][] ends = {{ax, 0, 0}, {0, ax, 0}, {0, 0, ax}};
            for (int i = 0; i < 3; i++) {
                if (cam.project(ends[i][0], ends[i][1], ends[i][2], out) && out[0] > 0 && out[0] < getWidth() && out[1] > 0 && out[1] < getHeight()) {
                    tx.setColor(cols[i]); c.drawText(names[i], out[0] + 5, out[1] - 4, tx);
                }
            }
            // object labels
            tx.setColor(Color.parseColor("#EAF3F8"));
            java.util.ArrayList<RectF> placed = new java.util.ArrayList<>();
            float lh = tx.getTextSize() + 10 * density;
            for (int i = 0; i < s.objLabels.length; i++) {
                if (!cam.project(s.objCenters[3 * i], s.objCenters[3 * i + 1], s.objCenters[3 * i + 2], out)) continue;
                if (out[0] < -50 || out[0] > getWidth() + 50 || out[1] < 0 || out[1] > getHeight() + 20) continue;
                String lab = s.objLabels[i];
                float tw = tx.measureText(lab);
                float x = Math.max(4, Math.min(getWidth() - tw - 20, out[0] + 8));
                float y = Math.max(60, Math.min(getHeight() - 120, out[1] - 8));
                RectF r = new RectF(x - 6, y - tx.getTextSize() - 3, x + tw + 8, y + 6);
                for (int tries = 0; tries < 10; tries++) {
                    boolean hit = false;
                    for (RectF p : placed) if (RectF.intersects(p, r)) { hit = true; break; }
                    if (!hit) break;
                    y += lh; r.offset(0, lh);
                    if (y > getHeight() - 140) { y = Math.max(60, out[1] - 8); r.set(x - 6, y - tx.getTextSize() - 3, x + tw + 8, y + 6); break; }
                }
                placed.add(r);
                c.drawRoundRect(r, 8, 8, bg);
                dot.setColor(i < s.objColors.length ? (0xff000000 | s.objColors[i]) : 0xffF3B54A);
                c.drawCircle(x + 1, y - tx.getTextSize() * 0.35f, 3.2f, dot);
                c.drawText(lab, x + 7, y, tx);
            }
        }
    }

    static void setInsets(View root) { /* insets handled by activity's listener */ }
}
