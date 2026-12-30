package com.xunjing.slam;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.ScrollView;
import android.widget.Toast;

import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v4.0 full-screen dense 3D viewer (dedicated Activity, like MonoMapViewActivity): real host-built
 * dense mesh/point cloud rendered by {@link DenseGLView} with solid Lambert / point-cloud / wireframe
 * modes, orbit/pinch/zoom/auto-rotate/reset, FPS + counts.  Full-screen surface avoids embedding a
 * GLSurfaceView inside a ScrollView (which produced a blank surface in early v4 testing).
 */
public final class Dense3DViewActivity extends Activity {
    private static final String TAG = "Dense3DView";
    public static final String EXTRA_ENTRY_ID = "entry_id";
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private DenseGLView gl;
    private DenseMapStore.Entry entry;
    private DenseMapStore.Geometry geom;
    private TextView fpsText, countsText, titleText, loadText;
    private Button bSolid, bPoints, bWire, bAuto;
    private String entryId = "";
    private boolean loading = false;
    private int logTick = 0;
    // v5.1 Stage C semantic overlay (built-in v4 42,025V DEMO only; NEVER on-device/imported)
    private DenseMapStore.Geometry baseGeom;
    private boolean semanticCapable = false;
    private int semanticMode = 0; // 0 original, 1 overlay, 2 dynamic-removed
    private Button bSemantic, bRemoved, bLegend;
    private TextView semanticNote;

    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (gl != null) {
                final float f = gl.getFps();
                // v4.1: engineering FPS is logged (DENSE_3D_FPS) but not shown on the friendly viewer.
                countsText.setText(String.format(Locale.US, "%d 顶点 · %d 三角 · %d 点  ·  单指拖拽旋转 / 双指缩放", gl.getVCount(), gl.getTCount(), gl.getPCount()));
                if (++logTick % 6 == 0 && f > 0) {
                    Log.i(TAG, "DENSE_3D_FPS fps=" + String.format(Locale.US, "%.1f", f) + " mode=" + (gl.getMode() == 0 ? "solid" : gl.getMode() == 1 ? "points" : "wire") + " V=" + gl.getVCount() + " T=" + gl.getTCount() + " P=" + gl.getPCount() + " auto=" + gl.autoRotate);
                }
            }
            ui.postDelayed(this, 350);
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        AppLog.init(this); AppLog.installCrashHandler(this);
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        entryId = getIntent() == null ? "" : getIntent().getStringExtra(EXTRA_ENTRY_ID);
        entry = DenseMapStore.find(this, entryId);
        if (entry == null) { Toast.makeText(this, "稠密地图不存在（可能已删除）", Toast.LENGTH_SHORT).show(); finish(); return; }
        setContentView(buildUi());
        Log.i(TAG, "DENSE_3D_OPEN id=" + entry.id + " name=" + entry.name + " builtin=" + entry.builtin + " metaV=" + entry.vertices + " metaT=" + entry.triangles + " metaP=" + entry.points);
        AppLog.event("DENSE", "viewer open id=" + entry.id + " V=" + entry.vertices + " T=" + entry.triangles + " P=" + entry.points + " builtin=" + entry.builtin + " ondevice=" + entry.onDevice);
        loadGeometry();
    }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackgroundColor(Color.parseColor("#071219"));
        gl = new DenseGLView(this);
        root.addView(gl, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.VERTICAL);
        top.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 8), MonoUi.dp(this, 12), MonoUi.dp(this, 8));
        top.setBackground(new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[]{0xEE071219, 0x55071219}));
        LinearLayout tr = new LinearLayout(this); tr.setOrientation(LinearLayout.HORIZONTAL); tr.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        tr.addView(back);
        titleText = MonoUi.title(this, "稠密 3D · " + entry.name, 14, getColor(R.color.studio_text));
        titleText.setSingleLine(true); titleText.setEllipsize(android.text.TextUtils.TruncateAt.END);
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 6); tr.addView(titleText, tlp);
        fpsText = MonoUi.mono(this, "GLES -- FPS", 10, getColor(R.color.studio_teal)); fpsText.setVisibility(View.GONE); tr.addView(fpsText);
        top.addView(tr);
        // v26: 3-step context + "next" actions (view full map / semantic map) on the 3D result page.
        MonoUi.addTop(this, top, UiFlow.stepLabel(this, 2), 4);
        LinearLayout flow = UiFlow.steps(this, 2);
        flow.setContentDescription("dense3d_steps");
        MonoUi.addTop(this, top, flow, 4);
        String truthStr = entry.onDevice
                ? "本机自动重建（on-device，非电脑）· 有颜色关键帧为彩色，重放EuRoC为灰度 · 相对尺度（非米制）· 有噪声/孔洞。\n不是实时建图，也不是高精度地图；实体模式更易辨认，线框模式会透视全部三角边。"
                : "电脑离线重建的真实场景 · 相对尺度（非米制）· 有噪声/孔洞。\n不是手机实时生成，也不是高精度地图。";
        TextView truth = MonoUi.text(this, truthStr, 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        truth.setLineSpacing(MonoUi.dp(this, 1), 1.1f); MonoUi.addTop(this, top, truth, 3);
        LinearLayout nextRow = new LinearLayout(this); nextRow.setOrientation(LinearLayout.HORIZONTAL);
        Button btnWorld = MonoUi.small(this, "查看地图结果");
        btnWorld.setContentDescription("dense3d_open_world");
        btnWorld.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openMapResult(); } });
        Button btnSem = MonoUi.small(this, "语义地图");
        btnSem.setContentDescription("dense3d_open_semantic");
        btnSem.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openSemantic(); } });
        // v29-C: derived Gaussian-splat viewer (3DGSx) next to the existing result actions.
        Button btnGs = MonoUi.small(this, "3DGSx");
        btnGs.setContentDescription("dense3d_3dgs");
        btnGs.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { open3DGSx(); } });
        LinearLayout.LayoutParams wlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.15f);
        nextRow.addView(btnWorld, wlp);
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        slp.leftMargin = MonoUi.dp(this, 6); nextRow.addView(btnSem, slp);
        LinearLayout.LayoutParams glp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 0.9f);
        glp.leftMargin = MonoUi.dp(this, 6); nextRow.addView(btnGs, glp);
        MonoUi.addTop(this, top, nextRow, 5);
        root.addView(top, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP));

        LinearLayout bottom = new LinearLayout(this); bottom.setOrientation(LinearLayout.VERTICAL);
        bottom.setPadding(MonoUi.dp(this, 10), MonoUi.dp(this, 4), MonoUi.dp(this, 10), MonoUi.dp(this, 10));
        bottom.setBackground(new GradientDrawable(GradientDrawable.Orientation.BOTTOM_TOP, new int[]{0xF2071219, 0x00071219}));
        countsText = MonoUi.mono(this, "加载中…", 9, getColor(R.color.studio_text)); bottom.addView(countsText);
        semanticCapable = entry.builtin && entry.vertices == 42025 && entry.triangles == 70735;
        if (semanticCapable) {
            semanticNote = MonoUi.text(this, "", 8.5f, getColor(R.color.studio_text), Typeface.DEFAULT); semanticNote.setLineSpacing(MonoUi.dp(this, 1), 1.12f); semanticNote.setVisibility(View.GONE); bottom.addView(semanticNote);
            bSemantic = MonoUi.small(this, "语义着色：关"); bSemantic.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setSemanticMode(semanticMode == 1 ? 0 : 1); } });
            bRemoved = MonoUi.small(this, "静态去人"); bRemoved.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setSemanticMode(semanticMode == 2 ? 0 : 2); } });
            bLegend = MonoUi.small(this, "语义图例/限制"); bLegend.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { showSemanticLegend(); } });
            MonoUi.addRow(this, bottom, 4, bSemantic, bRemoved, bLegend);
        }
        bSolid = MonoUi.pill(this, "● 实体", true); bSolid.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode(DenseGLView.MODE_SOLID); } });
        bPoints = MonoUi.pill(this, "点云", false); bPoints.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode(DenseGLView.MODE_POINTS); } });
        bWire = MonoUi.pill(this, "线框", false); bWire.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setMode(DenseGLView.MODE_WIRE); } });
        MonoUi.addRow(this, bottom, 4, bSolid, bPoints, bWire);
        bAuto = MonoUi.small(this, "自动旋转：开"); bAuto.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.setAutoRotate(!gl.autoRotate); bAuto.setText("自动旋转：" + (gl.autoRotate ? "开" : "关")); } });
        Button reset = MonoUi.small(this, "重置视角"); reset.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.resetView(); } });
        Button zin = MonoUi.small(this, "放大 +"); zin.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.zoomBy(0.8f); } });
        Button zout = MonoUi.small(this, "缩小 −"); zout.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.zoomBy(1.25f); } });
        MonoUi.addRow(this, bottom, 6, bAuto, reset, zin, zout);
        loadText = MonoUi.mono(this, "", 8.5f, getColor(R.color.studio_dim)); bottom.addView(loadText);
        root.addView(bottom, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM));

        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                top.setPadding(MonoUi.dp(Dense3DViewActivity.this, 12), in.getSystemWindowInsetTop() + MonoUi.dp(Dense3DViewActivity.this, 6), MonoUi.dp(Dense3DViewActivity.this, 12), MonoUi.dp(Dense3DViewActivity.this, 8));
                bottom.setPadding(MonoUi.dp(Dense3DViewActivity.this, 10), MonoUi.dp(Dense3DViewActivity.this, 4), MonoUi.dp(Dense3DViewActivity.this, 10), in.getSystemWindowInsetBottom() + MonoUi.dp(Dense3DViewActivity.this, 10));
                return in;
            }
        });
        return root;
    }

    /** v26: on-device dense entry id is ondevice_<mapId>; other entries have no associated World. */
    private String worldIdFromEntry() {
        if (entry == null || !entry.onDevice) return "";
        String id = entry.id == null ? "" : entry.id;
        if (id.startsWith(OnDeviceDenseJob.PREFIX)) return id.substring(OnDeviceDenseJob.PREFIX.length());
        return id;
    }

    private void openMapResult() {
        String wid = worldIdFromEntry();
        try {
            // v26 flow: 查看地图结果 → 地图结果页（最新结果/历史）→「打开地图」→ WorldDetail.
            AppLog.event("DENSE", "viewer open world map library entry=" + (entry == null ? "" : entry.id) + " world=" + wid);
            startActivity(new Intent(this, WorldMapActivity.class));
        } catch (Throwable t) { Toast.makeText(this, "无法打开地图结果：" + t, Toast.LENGTH_SHORT).show(); }
    }

    private void openSemantic() {
        String wid = worldIdFromEntry();
        if (wid.isEmpty()) { Toast.makeText(this, "仅本机重建的 3D 结果可关联到地图语义入口", Toast.LENGTH_SHORT).show(); return; }
        try {
            AppLog.event("DENSE", "viewer open semantic map=" + wid);
            SemanticMapActivity.launch(this, wid, wid);
        } catch (Throwable t) { Toast.makeText(this, "无法打开语义地图：" + t, Toast.LENGTH_SHORT).show(); }
    }

    /** v29-C: 3DGSx (derived Gaussian splats) shares the same ondevice_<mapId> → world/map mapping as semantic. */
    private void open3DGSx() {
        String wid = worldIdFromEntry();
        if (wid.isEmpty()) { Toast.makeText(this, "仅本机重建的 3D 结果可关联到 3DGSx 入口", Toast.LENGTH_SHORT).show(); return; }
        try {
            AppLog.event("DENSE", "viewer open 3dgsx map=" + wid + " world=" + wid);
            Gaussian3DViewActivity.launch(this, wid, wid);
        } catch (Throwable t) { Toast.makeText(this, "无法打开 3DGSx：" + t, Toast.LENGTH_SHORT).show(); }
    }

    private void setMode(int m) {
        gl.setMode(m);
        bSolid.setText(m == DenseGLView.MODE_SOLID ? "● 实体" : "实体");
        bPoints.setText(m == DenseGLView.MODE_POINTS ? "● 点云" : "点云");
        bWire.setText(m == DenseGLView.MODE_WIRE ? "● 线框" : "线框");
        Log.i(TAG, "DENSE_3D_MODE mode=" + (m == 0 ? "solid" : m == 1 ? "points" : "wire") + " id=" + entryId);
        AppLog.event("DENSE", "viewer mode=" + (m == 0 ? "solid" : m == 1 ? "points" : "wire") + " id=" + entryId);
    }

    /** v5.1: load semantic-colored overlay / dynamic-removed mesh for builtin v4 DEMO only. */
    private void setSemanticMode(final int m) {
        if (!semanticCapable) return;
        semanticMode = m; updateSemanticUi();
        if (m == 0) {
            if (baseGeom != null && baseGeom.vCount > 0) { gl.setGeometry(baseGeom); AppLog.event("SEMANTIC", "mode=original id=" + entry.id + " V=" + baseGeom.vCount); }
            else loadGeometry();
            return;
        }
        if (loading) return; loading = true;
        countsText.setText(m == 2 ? "加载静态去人网格（39,476V/65,665T）…" : "加载语义着色网格（42,025V/70,735T）…");
        io.execute(new Runnable() { @Override public void run() {
            final DenseMapStore.Geometry g = DenseMapStore.loadBuiltinSemantic(getApplicationContext(), m);
            runOnUiThread(new Runnable() { @Override public void run() {
                loading = false;
                if (g == null || g.vCount <= 0) { countsText.setText("语义网格加载失败：" + (g == null ? "null" : g.loadNote)); AppLog.event("SEMANTIC", "load failed mode=" + m); return; }
                gl.setGeometry(g);
                AppLog.event("SEMANTIC", "mode=" + (m == 2 ? "dynamic_removed" : "overlay") + " id=" + entry.id + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " (builtin-only; no on-device/imported labels)");
                AppLog.metric("semantic", "mode=" + (m == 2 ? "dynamic_removed" : "overlay") + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " · builtin-only");
                updateSemanticUi();
            } });
        } });
    }

    private void updateSemanticUi() {
        if (bSemantic == null) return;
        bSemantic.setText(semanticMode == 1 ? "● 语义着色" : "语义着色");
        bRemoved.setText(semanticMode == 2 ? "● 静态去人" : "静态去人");
        semanticNote.setVisibility(semanticMode == 0 ? View.GONE : View.VISIBLE);
        if (semanticMode == 1) semanticNote.setText("仅内置 v4 42,025V DEMO 的语义色：Person 2,531V(6.02%)·floor/wall/ceiling 57.37% 结构启发式·未标注 36.61% 原灰。非学习分割/无 GT；on-device 与导入网格不使用。");
        else if (semanticMode == 2) semanticNote.setText("仅内置 DEMO 的静态去人版：39,476V / 65,665T（移除 Person 2,531V / 5,070T，无补洞，人区留缺口）。无 GT；on-device 与导入网格不使用。");
    }

    private void showSemanticLegend() {
        if (!semanticCapable) { Toast.makeText(this, "仅内置 v4 42,025V DEMO 有语义标签；on-device/导入网格无标签", Toast.LENGTH_LONG).show(); return; }
        String s = "语义着色仅用于内置 v4 DEMO（42,025 顶点 / 70,735 三角；顶点序固定）。\n\n"
                + "图例（物体类仅 Person）：\n• Person  #EF7150  — 2,531 顶点 / 6.02%（YOLO hybrid 检测 + 57 关键帧多视图投票 + 深度一致性；非逐像素分割）\n• 地面 floor  #C9B18A — 2,365 / 5.63%（高度+法向几何启发式）\n• 竖直墙 wall  #7FA3C4 — 11,997 / 28.55%（几何启发式）\n• 顶部 ceiling  #B2A1D6 — 9,746 / 23.19%（几何启发式）\n• 未标注  #4B5560 / 保留原灰度 — 15,386 / 36.61%\n\n"
                + "关键限制：物体级语义只有 Person；floor/wall/ceiling 是几何启发式（合计 57.37%），不是学习分割/不是物体类；无 GT、无精度/召回/IoU；不能称为多类语义分割。\n\n"
                + "静态去人：移除 Person 2,531 顶点 / 5,070 三角 → 39,476 顶点 / 65,665 三角；无 inpaint，人区会留下缺口/新边界；不是补洞/水密模型。\n\n"
                + "绝不套用到 on-device（24,681V，新几何/新顶点序）、导入网格或其他资产；这些网格没有预计算语义标签。";
        TextView tv = MonoUi.text(this, s, 10, getColor(R.color.studio_text), Typeface.DEFAULT); tv.setLineSpacing(MonoUi.dp(this, 3), 1.15f);
        ScrollView sv = new ScrollView(this); LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(MonoUi.dp(this, 18), MonoUi.dp(this, 8), MonoUi.dp(this, 18), MonoUi.dp(this, 4)); box.addView(tv); sv.addView(box);
        new android.app.AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert).setTitle("语义图例与限制（仅内置 DEMO）").setView(sv).setNegativeButton("关闭", null).show();
        AppLog.event("SEMANTIC", "legend dialog opened (builtin-only)");
    }

    private void loadGeometry() {
        if (loading) return; loading = true;
        countsText.setText("解析稠密资产并构建 GLES VBO…");
        io.execute(new Runnable() { @Override public void run() {
            final DenseMapStore.Geometry g = DenseMapStore.loadGeometry(getApplicationContext(), entry);
            runOnUiThread(new Runnable() { @Override public void run() {
                loading = false; geom = g;
                if (g == null || g.vCount <= 0) { countsText.setText("加载失败：" + (g == null ? "null" : g.loadNote)); loadText.setText("DENSE LOAD FAILED"); Log.e(TAG, "DENSE_3D_LOAD_FAIL id=" + entry.id + " " + (g == null ? "null" : g.loadNote)); return; }
                baseGeom = g;
                gl.setGeometry(g);
                String detail = String.format(Locale.US, "%s · V=%d · T=%d · P=%d · 解析+VBO %.0f ms · bounds [%.1f,%.1f,%.1f]..[%.1f,%.1f,%.1f] · 半径 %.1f（VO relative_unit）", g.format, g.vCount, g.tCount, g.pCount, (double) g.loadMs, g.boundsMin[0], g.boundsMin[1], g.boundsMin[2], g.boundsMax[0], g.boundsMax[1], g.boundsMax[2], g.radius);
                loadText.setText("技术详情已记录到日志。");
                Log.i(TAG, "DENSE_3D_LOADED id=" + entry.id + " fmt=" + g.format + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " load_ms=" + g.loadMs + " bounds_r=" + String.format(Locale.US, "%.2f", g.radius) + " detail=" + detail);
                AppLog.event("DENSE", "viewer loaded id=" + entry.id + " fmt=" + g.format + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " load_ms=" + g.loadMs + " bounds_r=" + String.format(Locale.US, "%.2f", g.radius));
                AppLog.metric("dense_loaded", g.format + " V=" + g.vCount + " T=" + g.tCount + " P=" + g.pCount + " load_ms=" + g.loadMs);
            } });
        } });
    }

    @Override protected void onResume() { super.onResume(); if (gl != null) { try { gl.onResume(); } catch (Throwable ignored) {} } ui.post(tick); }
    @Override protected void onPause() { ui.removeCallbacks(tick); if (gl != null) { try { gl.onPause(); } catch (Throwable ignored) {} } super.onPause(); }
    @Override protected void onDestroy() { ui.removeCallbacks(tick); try { io.shutdownNow(); } catch (Throwable ignored) {} super.onDestroy(); }
}
