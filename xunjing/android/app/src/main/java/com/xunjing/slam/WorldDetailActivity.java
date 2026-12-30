package com.xunjing.slam;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.text.InputType;
import android.util.Log;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * v22 World detail: one map page with 2D top-down layers, hit-test info card, persistent goal/note
 * annotations, recent people/object list, and DEMO bridges (nav / loop / 3D / on-device dense).
 */
public final class WorldDetailActivity extends Activity implements World2DView.OnTapListener {
    private static final String TAG = "WorldDetail";
    public static final String EXTRA_WORLD_ID = "world_id";

    private String worldId = "";
    private JSONObject world;
    private World2DView mapView;
    private TextView titleText, statusText, noteText, infoTitle, infoLines, infoDetail, recentEmpty, denseInfoText, staleText, stepLabelView;
    private LinearLayout infoPanel, recentList, demoRow;
    private Button goalBtn, noteBtn, editNoteBtn, btn3D, btnDense, btnDemoPeople, btnNav, btnLoop;
    private Button btnLoopPost;
    private Button btnSemanticMap;
    private Button btn3Dgs;
    private final Button[] layerBtns = new Button[7];
    // v26: short layer labels (same seven layers, same defaults; technical names stay in logs/contentDescription)
    private static final String[] LAYER_LABELS = {"轨迹", "稀疏", "稠密", "语义", "人员", "标注", "导航"};
    private static final String DEFAULT_INFO_TITLE = "点地图上的点查看详情";
    private static final String DEFAULT_INFO_LINE = "点空白处可设为目标；仅保存标注，不驱动设备。";
    private static final String DEFAULT_INFO_DETAIL = "相对尺度、非米制；未做 GT/精度评估。\n目标/备注只保存在本 World 的 annotations.json，不绕过安全门控、不驱动设备。\n目标门控使用 ikd 稀疏点间隙 + 直线通道采样；不是路径规划、A*/ESDF 或安全导航；pass 不代表可通行/安全。";
    private boolean showTraj = true, showSparse = true, showDense = true, showObjects = true, showPeople = true, showAnn = true, showNav = true;

    private float[] traj3 = new float[0];
    private float[] sparse3 = new float[0];
    private float[] dense3 = new float[0];
    private JSONArray objects = new JSONArray();
    private JSONArray people = new JSONArray();
    private JSONArray annotations = new JSONArray();
    private String loadedSparseMapId = "";
    private String denseAttemptedEntry = "";
    private boolean sparseLoading = false, denseLoading = false;
    private volatile int loadToken = 0;

    private World2DView.Hit selected;
    private long lastLoadedWorldUpdated = -1;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        worldId = getIntent() == null ? "" : getIntent().getStringExtra(EXTRA_WORLD_ID);
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (android.os.Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        if (worldId == null || worldId.isEmpty()) { toast("缺少世界 ID"); finish(); return; }
        setContentView(buildUi());
        WorldStore.sync(this);
        world = WorldStore.loadWorld(this, worldId);
        if (world == null) { toast("世界不存在（可能已删除）"); finish(); return; }
        AppLog.event("WORLD", "detail_open world=" + worldId);
        Log.i(TAG, "WORLD_DETAIL_OPEN id=" + worldId + " demo=" + world.optBoolean("demo", false));
        reloadWorldState(true);
    }

    @Override protected void onResume() {
        super.onResume();
        if (world != null) reloadWorldState(false);
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    // =====================================================================================
    // UI
    // =====================================================================================

    private View buildUi() {
        FrameLayout root = new FrameLayout(this);
        root.setBackground(MonoUi.gradientBg());
        ScrollView sv = new ScrollView(this);
        sv.setFillViewport(true); sv.setVerticalScrollBarEnabled(false);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(14), dp(8), dp(14), dp(28));

        // v26 top: back + "第 3 步 · 查看结果" + refresh; then 3-step strip; then map name.
        LinearLayout hrow = new LinearLayout(this); hrow.setOrientation(LinearLayout.HORIZONTAL); hrow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回");
        back.setContentDescription("worlddetail_back");
        back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        hrow.addView(back);
        stepLabelView = UiFlow.stepLabel(this, 2);
        stepLabelView.setContentDescription("worlddetail_step_label");
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        slp.leftMargin = dp(8); slp.rightMargin = dp(6);
        hrow.addView(stepLabelView, slp);
        Button refresh = MonoUi.small(this, "刷新");
        refresh.setContentDescription("worlddetail_refresh");
        refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { reloadWorldState(true); WorldStore.sync(WorldDetailActivity.this); toast("已刷新"); } });
        hrow.addView(refresh);
        c.addView(hrow);
        MonoUi.addTop(this, c, UiFlow.steps(this, 2), 6);

        titleText = MonoUi.title(this, "地图详情", 20, getColor(R.color.studio_text));
        titleText.setSingleLine(true); titleText.setEllipsize(android.text.TextUtils.TruncateAt.END);
        titleText.setContentDescription("worlddetail_title");
        MonoUi.addTop(this, c, titleText, 8);
        // v26: one-line summary replaces the old "稀疏 就绪 · 稠密 就绪" + "统一 World …" header noise.
        statusText = MonoUi.text(this, "", 11, getColor(R.color.studio_teal), Typeface.DEFAULT_BOLD);
        statusText.setSingleLine(true); statusText.setEllipsize(android.text.TextUtils.TruncateAt.END);
        statusText.setContentDescription("worlddetail_summary");
        MonoUi.addTop(this, c, statusText, 5);
        // stale warning stays VISIBLE outside the collapsible (never hidden by v26 declutter).
        staleText = MonoUi.text(this, "", 9.5f, Color.parseColor("#FDBA74"), Typeface.DEFAULT_BOLD);
        staleText.setLineSpacing(dp(1), 1.12f);
        staleText.setSingleLine(true); staleText.setEllipsize(android.text.TextUtils.TruncateAt.END);
        staleText.setVisibility(View.GONE);
        staleText.setContentDescription("worlddetail_stale");
        MonoUi.addTop(this, c, staleText, 4);

        // honest boundaries + technical details, collapsed by default
        LinearLayout tech = new LinearLayout(this); tech.setOrientation(LinearLayout.VERTICAL);
        noteText = MonoUi.text(this, "", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        noteText.setLineSpacing(dp(2), 1.12f); tech.addView(noteText);
        denseInfoText = MonoUi.text(this, "", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        denseInfoText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, tech, denseInfoText, 4);
        TextView foot = MonoUi.text(this, "相对尺度（非米制）· 未做 GT/精度评估；人员仅观察，不参与导航/障碍；目标/备注只存于本 World 的 annotations.json，不绕过安全门控、不驱动设备。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, tech, foot, 4);
        MonoUi.addTop(this, c, UiFlow.collapsible(this, "说明与技术详情", tech, false), 4);

        // layer toggles: seven same layers/defaults, short labels in two compact rows (4 + 3, all visible)
        LinearLayout lwrap = new LinearLayout(this); lwrap.setOrientation(LinearLayout.VERTICAL);
        lwrap.setContentDescription("worlddetail_layers");
        LinearLayout lrow = new LinearLayout(this); lrow.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout lrow2 = new LinearLayout(this); lrow2.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < layerBtns.length; i++) {
            final int idx = i;
            layerBtns[i] = MonoUi.small(this, "● " + LAYER_LABELS[i]);
            layerBtns[i].setSingleLine(true);
            layerBtns[i].setContentDescription("worlddetail_layer_" + i + "_" + LAYER_LABELS[i]);
            addFlex(i < 4 ? lrow : lrow2, layerBtns[i], 1f);
            layerBtns[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleLayer(idx); } });
        }
        lwrap.addView(lrow);
        LinearLayout.LayoutParams lp2 = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp2.topMargin = dp(5);
        lwrap.addView(lrow2, lp2);
        MonoUi.addTop(this, c, lwrap, 8);

        mapView = new World2DView(this);
        mapView.setTapListener(this);
        LinearLayout.LayoutParams mlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(345));
        mlp.topMargin = dp(8);
        c.addView(mapView, mlp);

        // v26 primary actions: 3D 查看 (primary) + 语义地图 (secondary but prominent)
        LinearLayout primaryRow = new LinearLayout(this); primaryRow.setOrientation(LinearLayout.HORIZONTAL);
        btn3D = MonoUi.pill(this, "3D 查看", true);
        btn3D.setContentDescription("worlddetail_btn_3d");
        btn3D.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { open3D(); } });
        btnSemanticMap = MonoUi.pill(this, "语义地图", false);
        btnSemanticMap.setContentDescription("worlddetail_btn_semantic");
        btnSemanticMap.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            try { startActivity(new Intent(WorldDetailActivity.this, SemanticMapActivity.class).putExtra("world_id", worldId)); }
            catch (Throwable t) { toast("无法打开语义地图页：" + t); }
        } });
        // v29-C: 3DGSx (derived Gaussian-splat view/export) is a primary action beside 3D / semantic.
        btn3Dgs = MonoUi.pill(this, "3DGSx", false);
        btn3Dgs.setContentDescription("worlddetail_btn_3dgs");
        btn3Dgs.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { open3DGSx(); } });
        addFlex(primaryRow, btn3D, 1.15f); addFlex(primaryRow, btnSemanticMap, 0.95f); addFlex(primaryRow, btn3Dgs, 0.95f);
        MonoUi.addTop(this, c, primaryRow, 7);

        // contextual map tools: reset view + generate dense (only when sparse exists and no dense yet)
        LinearLayout toolRow = new LinearLayout(this); toolRow.setOrientation(LinearLayout.HORIZONTAL);
        Button reset = MonoUi.small(this, "重置视图");
        reset.setContentDescription("worlddetail_reset_view");
        reset.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.resetFit(); } });
        btnDense = MonoUi.small(this, "生成稠密");
        btnDense.setContentDescription("worlddetail_btn_dense");
        btnDense.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { generateDense(); } });
        addFlex(toolRow, reset, 1f); addFlex(toolRow, btnDense, 1f);
        MonoUi.addTop(this, c, toolRow, 5);

        // info card: default one sentence; selected -> 3-4 core lines + concise plan_gate; long text folded
        infoPanel = MonoUi.card(this);
        infoTitle = MonoUi.title(this, DEFAULT_INFO_TITLE, 13.5f, getColor(R.color.studio_text));
        infoPanel.addView(infoTitle);
        infoLines = MonoUi.text(this, DEFAULT_INFO_LINE, 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        infoLines.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, infoPanel, infoLines, 4);
        LinearLayout detailContent = new LinearLayout(this); detailContent.setOrientation(LinearLayout.VERTICAL);
        infoDetail = MonoUi.text(this, DEFAULT_INFO_DETAIL, 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        infoDetail.setLineSpacing(dp(2), 1.14f); detailContent.addView(infoDetail);
        MonoUi.addTop(this, infoPanel, UiFlow.collapsible(this, "详情与边界", detailContent, false), 4);
        LinearLayout brow = new LinearLayout(this); brow.setOrientation(LinearLayout.HORIZONTAL);
        goalBtn = MonoUi.pill(this, "设为目标", true);
        goalBtn.setContentDescription("worlddetail_btn_goal");
        goalBtn.setEnabled(false); goalBtn.setAlpha(0.45f);
        goalBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setTargetFromSelection(); } });
        noteBtn = MonoUi.pill(this, "加备注", false);
        noteBtn.setContentDescription("worlddetail_btn_note");
        noteBtn.setEnabled(false); noteBtn.setAlpha(0.45f);
        noteBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { addNoteForSelection(); } });
        editNoteBtn = MonoUi.small(this, "编辑备注");
        editNoteBtn.setVisibility(View.GONE);
        editNoteBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { editSelectedNote(); } });
        addFlex(brow, goalBtn, 1.1f); addFlex(brow, noteBtn, 1f); addFlex(brow, editNoteBtn, 0.9f);
        MonoUi.addTop(this, infoPanel, brow, 8);
        MonoUi.addTop(this, c, infoPanel, 8);

        // recent seen card (viewing; demo people action moved into "实验与兼容")
        LinearLayout rcard = MonoUi.card(this);
        LinearLayout rhead = new LinearLayout(this); rhead.setOrientation(LinearLayout.HORIZONTAL); rhead.setGravity(Gravity.CENTER_VERTICAL);
        TextView rt = MonoUi.title(this, "最近看到", 14, getColor(R.color.studio_text));
        rhead.addView(rt, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        rcard.addView(rhead);
        recentEmpty = MonoUi.text(this, "无人员观察。DEMO 人员轨迹在「实验与兼容」里加入；YOLO 默认关闭。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        recentEmpty.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, rcard, recentEmpty, 4);
        recentList = new LinearLayout(this); recentList.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, rcard, recentList, 4);
        MonoUi.addTop(this, c, rcard, 8);

        // v26 experimental / compatibility tools: collapsed by default (manual loop post, offline DEMOs, fixture people)
        LinearLayout ex = new LinearLayout(this); ex.setOrientation(LinearLayout.VERTICAL);
        btnLoopPost = MonoUi.small(this, "回环后处理（保存地图 · 离线实验）");
        btnLoopPost.setContentDescription("worlddetail_btn_loop_post");
        btnLoopPost.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runMapLoopPost(); } });
        ex.addView(btnLoopPost);
        demoRow = new LinearLayout(this); demoRow.setOrientation(LinearLayout.HORIZONTAL);
        btnNav = MonoUi.pill(this, "● 打开导航 DEMO（离线近场 ESDF）", true);
        btnNav.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            try {
                startActivity(new Intent(WorldDetailActivity.this, SpatialMapActivity.class)
                        .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV, true)
                        .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV_ASSET, WorldStore.NAV_DEMO_ASSET));
            } catch (Throwable t) { toast("无法打开导航 DEMO 页：" + t); }
        } });
        btnLoop = MonoUi.pill(this, "● 打开回环 DEMO（离线 host600）", true);
        btnLoop.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            try { startActivity(new Intent(WorldDetailActivity.this, LoopClosureActivity.class)); }
            catch (Throwable t) { toast("无法打开回环 DEMO 页：" + t); }
        } });
        addFlex(demoRow, btnNav, 1f); addFlex(demoRow, btnLoop, 1f);
        MonoUi.addTop(this, ex, demoRow, 5);
        btnDemoPeople = MonoUi.small(this, "演示人员（fixture）");
        btnDemoPeople.setContentDescription("worlddetail_btn_demo_people");
        btnDemoPeople.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { addDemoPeople(); } });
        MonoUi.addTop(this, ex, btnDemoPeople, 5);
        TextView exHint = MonoUi.text(this, "离线实验/DEMO 工具：回环后处理只写 loop_out，不改当前地图；DEMO 页不参与主流程。自动回环结果见上方摘要/说明与技术详情。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        exHint.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, ex, exHint, 4);
        MonoUi.addTop(this, c, UiFlow.collapsible(this, "实验与兼容（回环后处理 / DEMO）", ex, false), 6);

        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });
        return root;
    }

    private void addFlex(LinearLayout row, View view, float weight) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, weight);
        if (row.getChildCount() > 0) lp.leftMargin = dp(5);
        row.addView(view, lp);
    }

    private void toggleLayer(int idx) {
        switch (idx) {
            case 0: showTraj = !showTraj; break;
            case 1: showSparse = !showSparse; break;
            case 2: showDense = !showDense; break;
            case 3: showObjects = !showObjects; break;
            case 4: showPeople = !showPeople; break;
            case 5: showAnn = !showAnn; break;
            case 6: showNav = !showNav; break;
        }
        boolean[] on = {showTraj, showSparse, showDense, showObjects, showPeople, showAnn, showNav};
        for (int i = 0; i < layerBtns.length; i++) layerBtns[i].setText((on[i] ? "● " : "○ ") + LAYER_LABELS[i]);
        mapView.setLayers(showTraj, showSparse, showDense, showObjects, showPeople, showAnn, showNav);
        AppLog.event("WORLD", "layer_toggle world=" + worldId + " " + LAYER_LABELS[idx] + "=" + on[idx]);
        Log.i(TAG, "WORLD_LAYER world=" + worldId + " " + LAYER_LABELS[idx] + "=" + on[idx]);
    }

    // =====================================================================================
    // Data loading
    // =====================================================================================

    private JSONObject layer(String name) {
        if (world == null) return null;
        JSONObject l = world.optJSONObject("layers");
        return l == null ? null : l.optJSONObject(name);
    }

    private boolean layerReady(String name) {
        JSONObject l = layer(name);
        return l != null && "ready".equals(l.optString("status", "")) && l.optBoolean("available", true);
    }

    private void reloadWorldState(boolean reloadSparseGeometry) {
        if (worldId == null || worldId.isEmpty()) return;
        try { WorldStore.sync(this); } catch (Throwable ignored) {}
        JSONObject nw = WorldStore.loadWorld(this, worldId);
        if (nw == null) { toast("世界不存在"); if (!isFinishing()) finish(); return; }
        world = nw;
        lastLoadedWorldUpdated = world.optLong("updated_ms", 0);
        annotations = WorldStore.listAnnotations(this, worldId);
        people = WorldStore.listPeopleTracks(this, worldId);
        renderHeader();

        JSONObject sp = layer("sparse");
        String spId = sp != null && "ready".equals(sp.optString("status")) ? sp.optString("mapid", "") : "";
        if (spId.isEmpty()) {
            if (!loadedSparseMapId.isEmpty() || !sparseLoading) {
                boolean wasLoading = sparseLoading;
                traj3 = new float[0]; sparse3 = new float[0]; objects = new JSONArray(); loadedSparseMapId = ""; sparseLoading = false;
                // only cancel an in-flight sparse load; do NOT invalidate a dense-only world's in-flight dense 2D load
                if (wasLoading) loadToken++;
            }
        } else if (reloadSparseGeometry || !spId.equals(loadedSparseMapId)) {
            loadedSparseMapId = spId;
            loadSparseAsync(spId);
        }

        JSONObject dp = layer("dense");
        String denseId = dp == null ? "" : dp.optString("entryId", "");
        String denseStatus = dp == null ? "unavailable" : dp.optString("status", "unavailable");
        if (denseId.isEmpty() || "unavailable".equals(denseStatus)) {
            dense3 = new float[0]; denseAttemptedEntry = ""; denseLoading = false;
        } else if (!denseId.equals(denseAttemptedEntry)) {
            denseAttemptedEntry = denseId;
            loadDenseAsync(denseId);
        }

        JSONObject nv = layer("nav");
        String navLabel = nv != null && nv.optBoolean("available", false) ? nv.optString("label", nv.optString("summary", "导航层")) : "";
        mapView.setNavLabel(showNav ? navLabel : "");
        boolean anyGeo = traj3.length > 0 || sparse3.length > 0 || dense3.length > 0 || objects.length() > 0 || people.length() > 0 || annotations.length() > 0;
        mapView.setData(traj3, sparse3, objects, people, annotations);
        mapView.setDense(dense3);
        mapView.setLayers(showTraj, showSparse, showDense, showObjects, showPeople, showAnn, showNav);
        if (!anyGeo && !sparseLoading) {
            String dk = world.optString("demo_kind", "");
            if ("nav".equals(dk)) mapView.setEmptyText("导航 DEMO · 无 2D 场景几何\n点上方按钮打开旧离线栅格页");
            else if ("loop".equals(dk)) mapView.setEmptyText("回环 DEMO · 无 2D 场景几何\n回环摘要见下方");
            else mapView.setEmptyText("暂无可绘制的 2D 几何");
        }
        reselect();
        rebuildRecent();
        updateActionButtons();
    }

    private void renderHeader() {
        titleText.setText(world.optString("name", worldId));
        JSONObject dp = layer("dense"), sp = layer("sparse"), lp = layer("loop"), sm = layer("semantic_map");
        String denseStatus = dp == null ? "unavailable" : dp.optString("status", "unavailable");
        boolean denseOk = dp != null && !"unavailable".equals(denseStatus) && !dp.optString("entryId", "").isEmpty();
        boolean stale = "stale".equals(denseStatus);
        boolean sparseOk = sp != null && "ready".equals(sp.optString("status")) && !sp.optString("mapid", "").isEmpty();
        boolean loopAvailable = lp != null && lp.optBoolean("available", false);
        boolean loopApplied = loopAvailable && lp.optBoolean("applied", false);
        int trajCount = sp == null ? 0 : sp.optInt("trajectory", 0);
        // v26: one concise summary line (replaces "稀疏 就绪 · 稠密 就绪" + "统一 World..." header).
        StringBuilder s = new StringBuilder();
        if (world.optBoolean("demo", false)) s.append("DEMO · ");
        if (denseOk) s.append(stale ? "稠密 ⚠" : "稠密 ✓");
        else if (sparseOk) s.append("稀疏 ✓ · 稠密未生成");
        else s.append("稠密 —");
        if (trajCount > 0) s.append(" · 轨迹 ").append(trajCount);
        if (loopAvailable) s.append(loopApplied ? " · 回环已应用" : " · 回环未应用");
        if (sm != null && "ready".equals(sm.optString("status", ""))) {
            int objs = sm.optInt("objects", 0);
            s.append(objs > 0 ? " · 语义 " + objs + " 对象" : " · 语义已生成");
        }
        statusText.setText(s.toString());
        // stale warning: always outside the collapsible and visible when relevant
        if (stale) {
            staleText.setText("⚠ 稠密层已过期：" + WorldStore.denseStaleReason(world) + "（请重新生成；不会静默复用）");
            staleText.setVisibility(View.VISIBLE);
        } else {
            staleText.setVisibility(View.GONE); staleText.setText("");
        }
        // long "统一 World" description + technical/boundary details live in the collapsed "说明与技术详情"
        StringBuilder n = new StringBuilder();
        if (world.optBoolean("demo", false)) {
            n.append("DEMO 世界：").append(world.optString("note", "离线演示；非当前扫描地图"));
        } else {
            n.append("统一 World · 稀疏/稠密/语义/人员/标注/导航/回环 · 旧数据零拷贝");
        }
        n.append("\n").append(WorldStore.layerStatusText(world));
        if (stale) n.append("\n稠密层已过期：").append(WorldStore.denseStaleReason(world)).append("。请重新生成稠密；不会静默复用。");
        JSONObject nv = layer("nav");
        if (nv != null && nv.optBoolean("available", false)) n.append("\n导航层：").append(nv.optString("label", nv.optString("summary", "导航"))).append("（离线 DEMO，非当前地图）");
        if (loopAvailable) {
            n.append("\n回环层：").append(lp.optString("summary", "回环摘要"));
            if (world.optBoolean("demo", false)) n.append("（离线 DEMO，非当前地图）");
            else if (!loopApplied) n.append("（已生成；未应用）");
        }
        if (sm != null && "ready".equals(sm.optString("status", ""))) {
            n.append("\n语义层：").append(sm.optInt("objects", 0)).append(" 对象 · ").append(sm.optInt("points", 0)).append(" 点");
            String mdl = sm.optString("model_id", sm.optString("model", ""));
            if (!mdl.isEmpty()) n.append(" · ").append(mdl);
        }
        noteText.setText(n.toString());
    }

    private void updateActionButtons() {
        JSONObject dp = layer("dense"), sp = layer("sparse");
        String dst = dp == null ? "unavailable" : dp.optString("status", "unavailable");
        boolean denseOk = dp != null && !"unavailable".equals(dst) && !dp.optString("entryId", "").isEmpty();
        boolean sparseOk = sp != null && "ready".equals(sp.optString("status")) && !sp.optString("mapid", "").isEmpty();
        StringBuilder di = new StringBuilder();
        if (dp != null && dp.optBoolean("builtin", false)) di.append("稠密：内置 DEMO · ").append(dp.optInt("vertices", 0)).append(" 顶点 / ").append(dp.optInt("triangles", 0)).append(" 三角 / ").append(dp.optInt("points", 0)).append(" 点");
        else if (denseOk) di.append("稠密：").append(dp.optString("entryId", "")).append(" · ").append(dp.optInt("vertices", 0)).append(" 顶点 / ").append(dp.optInt("triangles", 0)).append(" 三角 · ").append("stale".equals(dst) ? "已过期" : "就绪");
        else if (sparseOk) di.append("稠密：不可用（可点「生成稠密」基于本机关键帧重建）");
        else di.append("稠密：不可用");
        if (denseLoading) di.append(" · 正在加载 2D 稠密点…");
        else if (!denseOk && dense3.length == 0 && denseAttemptedEntry.isEmpty() && denseInfoText != null && denseAttemptedEntry.isEmpty()) { /* keep */ }
        denseInfoText.setText(di.toString());
        btn3D.setText("3D 查看");
        btnSemanticMap.setText("语义地图");
        btnDense.setVisibility(sparseOk && !denseOk && !sparseLoading ? View.VISIBLE : View.GONE);
        JSONObject nv = layer("nav"), lp = layer("loop");
        boolean navOk = nv != null && nv.optBoolean("available", false);
        boolean loopOk = lp != null && lp.optBoolean("available", false);
        btnNav.setVisibility(navOk ? View.VISIBLE : View.GONE);
        btnLoop.setVisibility(loopOk ? View.VISIBLE : View.GONE);
        demoRow.setVisibility(navOk || loopOk ? View.VISIBLE : View.GONE);
    }

    private void loadSparseAsync(final String mapId) {
        sparseLoading = true;
        final int token = ++loadToken;
        final android.content.Context app = getApplicationContext();
        new Thread(new Runnable() { @Override public void run() {
            final JSONObject m = MonoMapStore.loadMap(app, mapId);
            final float[] tr, sp; final JSONArray objs;
            if (m == null) { tr = new float[0]; sp = new float[0]; objs = new JSONArray(); }
            else {
                JSONArray ta = m.optJSONArray("trajectory");
                int tn = ta == null ? 0 : ta.length();
                tr = new float[tn * 3];
                for (int i = 0; i < tn; i++) {
                    JSONObject p = ta.optJSONObject(i); JSONArray t = p == null ? null : p.optJSONArray("twc");
                    if (t != null && t.length() >= 3) { tr[i * 3] = (float) t.optDouble(0); tr[i * 3 + 1] = (float) t.optDouble(1); tr[i * 3 + 2] = (float) t.optDouble(2); }
                }
                JSONArray pa = m.optJSONArray("map_points");
                int pn = pa == null ? 0 : pa.length();
                int stride = Math.max(1, (int) Math.ceil(pn / 4000.0));
                java.util.ArrayList<Float> list = new java.util.ArrayList<Float>();
                for (int i = 0; i < pn; i += stride) {
                    JSONObject p = pa.optJSONObject(i); JSONArray q = p == null ? null : p.optJSONArray("xyz");
                    if (q == null || q.length() < 3) continue;
                    list.add((float) q.optDouble(0)); list.add((float) q.optDouble(1)); list.add((float) q.optDouble(2));
                }
                sp = new float[list.size()]; for (int i = 0; i < sp.length; i++) sp[i] = list.get(i);
                JSONArray oa = m.optJSONArray("objects"); objs = oa == null ? new JSONArray() : oa;
            }
            runOnUiThread(new Runnable() { @Override public void run() {
                if (token != loadToken || isFinishing()) return;
                traj3 = tr; sparse3 = sp; objects = objs; sparseLoading = false;
                mapView.setEmptyText("暂无可绘制的 2D 几何");
                mapView.setData(traj3, sparse3, objects, people, annotations);
                mapView.setDense(dense3);
                mapView.setLayers(showTraj, showSparse, showDense, showObjects, showPeople, showAnn, showNav);
                updateActionButtons();
                rebuildRecent();
                Log.i(TAG, "WORLD_SPARSE_LOADED world=" + worldId + " map=" + mapId + " poses=" + traj3.length / 3 + " points=" + sparse3.length / 3 + " objects=" + objects.length());
            } });
        } }).start();
    }

    private void loadDenseAsync(final String entryId) {
        denseLoading = true;
        final int token = loadToken;
        final android.content.Context app = getApplicationContext();
        final boolean[] finished = {false};
        new Thread(new Runnable() { @Override public void run() {
            String err = "";
            float[] sample = new float[0];
            try {
                DenseMapStore.Entry e = DenseMapStore.find(app, entryId);
                if (e == null) err = "稠密条目未找到";
                else {
                    DenseMapStore.Geometry g = DenseMapStore.loadGeometry(app, e);
                    int n = Math.min(g.pCount, g.ptPos == null ? 0 : g.ptPos.length / 3);
                    if (n <= 0) err = "无稠密点云";
                    else {
                        int stride = Math.max(1, (int) Math.ceil(n / 5000.0));
                        int cnt = (n + stride - 1) / stride;
                        sample = new float[cnt * 3];
                        int k = 0;
                        for (int i = 0; i < n && k < cnt; i += stride) { sample[k * 3] = g.ptPos[i * 3]; sample[k * 3 + 1] = g.ptPos[i * 3 + 1]; sample[k * 3 + 2] = g.ptPos[i * 3 + 2]; k++; }
                        if (k < cnt) { float[] t = new float[k * 3]; System.arraycopy(sample, 0, t, 0, k * 3); sample = t; }
                    }
                    Log.i(TAG, "WORLD_DENSE_2D world=" + worldId + " entry=" + entryId + " sampled=" + sample.length / 3 + " total=" + g.pCount + " ms=" + g.loadMs + (err.isEmpty() ? "" : " err=" + err));
                }
            } catch (Throwable t) { err = t.toString(); }
            final float[] fs = sample; final String fe = err;
            runOnUiThread(new Runnable() { @Override public void run() {
                if (token != loadToken || isFinishing()) return;
                denseLoading = false; finished[0] = true;
                if (fe.isEmpty()) {
                    dense3 = fs; mapView.setDense(dense3);
                    if (dense3.length == 0) denseInfoText.setText((denseInfoText.getText() == null ? "" : denseInfoText.getText()) + "（无稠密点）");
                    updateActionButtons();
                } else {
                    // dense layer load failure must not affect other layers
                    Log.w(TAG, "WORLD_DENSE_2D_FAIL world=" + worldId + " " + fe);
                    dense3 = new float[0]; mapView.setDense(dense3);
                    denseInfoText.setText("稠密点云加载失败（不影响其它图层）：" + fe);
                }
            } });
        } }).start();
    }

    // =====================================================================================
    // Selection / info card
    // =====================================================================================

    private static String fmtNs(long ns) {
        if (ns <= 0) return "—";
        try { return new SimpleDateFormat("MM-dd HH:mm:ss", Locale.US).format(new Date(ns / 1000000L)); } catch (Throwable t) { return "—"; }
    }

    private static String fmtMs(long ms) {
        if (ms <= 0) return "—";
        try { return new SimpleDateFormat("MM-dd HH:mm:ss", Locale.US).format(new Date(ms)); } catch (Throwable t) { return "—"; }
    }

    private static String xyzText(double x, double y, double z) {
        return String.format(Locale.US, "X %.2f / Y %.2f / Z %.2f（相对单位，非米制）", x, y, z);
    }

    @Override public void onTap(double wx, double wz, World2DView.Hit hit) {
        if (hit == null) return;
        showInfo(hit);
        AppLog.event("WORLD", "tap world=" + worldId + " kind=" + hit.kind + " id=" + hit.id);
    }

    private void showInfo(World2DView.Hit h) {
        selected = h;
        infoTitle.setText(infoTitleFor(h));
        infoLines.setText(infoCoreFor(h));
        infoDetail.setText(infoDetailFor(h));
        boolean canAct = !"annotation".equals(h.kind) || (h.ref != null && "note".equals(h.ref.optString("type")));
        goalBtn.setEnabled(true); goalBtn.setAlpha(1f);
        noteBtn.setEnabled(true); noteBtn.setAlpha(1f);
        boolean isNote = "annotation".equals(h.kind) && h.ref != null && "note".equals(h.ref.optString("type"));
        editNoteBtn.setVisibility(isNote ? View.VISIBLE : View.GONE);
        editNoteBtn.setEnabled(isNote);
        goalBtn.setText(isGoalExisting(h) ? "更新目标" : "设为目标");
        if ("annotation".equals(h.kind) && h.ref != null) {
            mapView.setSelection("annotation", h.ref.optString("id", ""));
        } else if ("object".equals(h.kind)) {
            mapView.setSelection("object", h.id);
        } else {
            mapView.setTapMarker(h.x, h.z);
        }
    }

    private boolean isGoalExisting(World2DView.Hit h) {
        if ("annotation".equals(h.kind) && h.ref != null && "goal".equals(h.ref.optString("type", ""))) return true;
        if (h.id == null || h.id.isEmpty()) return false;
        for (int i = 0; i < annotations.length(); i++) {
            JSONObject a = annotations.optJSONObject(i); if (a == null || !"goal".equals(a.optString("type", ""))) continue;
            if (h.kind.equals(a.optString("target_kind", "")) && h.id.equals(a.optString("target_id", ""))) return true;
        }
        return false;
    }

    private String infoTitleFor(World2DView.Hit h) {
        if ("object".equals(h.kind) && h.ref != null) {
            String zh = h.ref.optString("class_zh", h.ref.optString("class_en", "对象"));
            String en = h.ref.optString("class_en", "");
            return zh + (en.isEmpty() ? "" : " · " + en);
        }
        if ("person".equals(h.kind) && h.ref != null) {
            boolean fixture = "demo_fixture".equals(h.ref.optString("source", ""));
            return "人员 " + h.ref.optString("id", "") + (fixture ? " · DEMO 合成" : " · 观察");
        }
        if ("annotation".equals(h.kind) && h.ref != null) {
            boolean goal = "goal".equals(h.ref.optString("type", ""));
            String label = h.ref.optString(goal ? "label" : "text", "");
            if (label.length() > 28) label = label.substring(0, 28) + "…";
            return (goal ? "目标 · " : "备注 · ") + label;
        }
        if ("sparse".equals(h.kind)) return "稀疏地图点";
        if ("trajectory".equals(h.kind)) return "轨迹位置";
        return h.name == null || h.name.isEmpty() ? "位置" : h.name;
    }

    private static String clip(String s, int n) {
        if (s == null) return "";
        s = s.replace('\n', ' ').trim();
        return s.length() <= n ? s : s.substring(0, n) + "…";
    }

    private static String xyzShort(double x, double y, double z) {
        return String.format(Locale.US, "X %.2f / Y %.2f / Z %.2f", x, y, z);
    }

    /** v26: compact core lines for the info card (3-4 lines; goal adds the 1-2 line ikd gate summary). */
    private String infoCoreFor(World2DView.Hit h) {
        JSONObject r = h.ref;
        StringBuilder sb = new StringBuilder();
        if ("object".equals(h.kind) && r != null) {
            String zh = r.optString("class_zh", r.optString("class_en", "对象"));
            String en = r.optString("class_en", "");
            sb.append("语义物体 #").append(r.opt("id")).append(" · 置信度 ")
                    .append(String.format(Locale.US, "%.2f", r.optDouble("confidence", 0)));
            sb.append("\n类别：").append(zh).append(en.isEmpty() ? "" : " / " + en);
            sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
            sb.append("\n命中 ").append(r.optInt("hits", 0)).append(" · 点 ").append(r.optInt("num_points", 0))
                    .append(" · 帧 ").append(r.optInt("first_frame", -1)).append("–").append(r.optInt("last_frame", -1));
        } else if ("person".equals(h.kind) && r != null) {
            boolean fixture = "demo_fixture".equals(r.optString("source", ""));
            sb.append("人员 ").append(r.optString("id", "")).append(fixture ? " · DEMO 合成" : " · 动态观察");
            sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
            sb.append("\n命中 ").append(r.optInt("hits", 0)).append(" 次 · 帧 ")
                    .append(r.optInt("first_frame", -1)).append("–").append(r.optInt("last_frame", -1));
            sb.append("\n仅观察：不参与导航/障碍/安全决策");
        } else if ("annotation".equals(h.kind) && r != null) {
            boolean goal = "goal".equals(r.optString("type", ""));
            if (goal) {
                sb.append("目标 #").append(r.optString("id", "")).append(" · 用户标注");
                String tk = r.optString("target_kind", "position"), tid = r.optString("target_id", "");
                String note = r.optString("text", "");
                sb.append("\n对象：").append("position".equals(tk) ? "位置" : tk);
                if (!tid.isEmpty()) sb.append(" #").append(tid);
                if (!note.isEmpty()) sb.append(" · 备注：").append(clip(note, 28));
                sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
                sb.append("\n时间：").append(fmtMs(r.optLong("ts", 0)));
                JSONObject pg = r.optJSONObject("plan_gate");
                if (pg != null) sb.append("\n").append(IkdPlanGate.describe(pg));
            } else {
                sb.append("备注 #").append(r.optString("id", "")).append(" · 用户标注");
                sb.append("\n内容：").append(r.optString("text", ""));
                sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
                sb.append("\n时间：").append(fmtMs(r.optLong("ts", 0)));
            }
        } else if ("sparse".equals(h.kind)) {
            sb.append("稀疏地图点 #").append(h.id);
            sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
        } else if ("trajectory".equals(h.kind)) {
            sb.append("轨迹位姿 #").append(h.id);
            sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
        } else {
            sb.append("位置");
            sb.append("\n坐标：").append(xyzShort(h.x, h.y, h.z));
            sb.append("\n点空白处可设为目标或加备注；仅保存标注，不驱动设备。");
        }
        return sb.toString();
    }

    /** v26: long explanation / provenance / boundaries — shown only when "详情与边界" is expanded. */
    private String infoDetailFor(World2DView.Hit h) {
        JSONObject r = h.ref;
        StringBuilder sb = new StringBuilder();
        if ("object".equals(h.kind) && r != null) {
            sb.append("语义物体 #").append(r.opt("id")).append(" · 来源：YOLO 3D 关联（2D 检测 → 3D；旧 semantics 层）");
            sb.append(String.format(Locale.US, "\n置信度 %.2f（score %.2f） · 命中 %d · 点 %d", r.optDouble("confidence", 0), r.optDouble("score", 0), r.optInt("hits", 0), r.optInt("num_points", 0)));
            sb.append("\n首次 ").append(fmtNs(r.optLong("first_ts_ns", 0))).append(" → 最近 ").append(fmtNs(r.optLong("last_ts_ns", 0)))
                    .append("（帧 ").append(r.optInt("first_frame", -1)).append("–").append(r.optInt("last_frame", -1)).append("）");
            sb.append("\n").append(xyzText(h.x, h.y, h.z));
            sb.append("\n边界：对象为 2D 检测/3D 关联结果，不是实例分割；置信度不是安全保证；v25 3D 语义层见「语义地图」。");
        } else if ("person".equals(h.kind) && r != null) {
            boolean fixture = "demo_fixture".equals(r.optString("source", ""));
            sb.append("动态观察 · 命中 ").append(r.optInt("hits", 0)).append(" 次 · 帧 ").append(r.optInt("first_frame", -1)).append("–").append(r.optInt("last_frame", -1));
            sb.append("\n首次 ").append(fmtNs(r.optLong("first_ts_ns", 0))).append(" → 最近 ").append(fmtNs(r.optLong("last_ts_ns", 0)));
            sb.append("\n").append(xyzText(h.x, h.y, h.z));
            sb.append("\n来源：").append(fixture ? "demo_fixture（合成 UI 验收轨迹，不是真实检测）" : "主扫描 YOLO person 观察（需手动开启 YOLO）");
            if (r.optDouble("last_score", 0) > 0) sb.append(String.format(Locale.US, " · score %.2f", r.optDouble("last_score", 0)));
            sb.append("\n仅观察：不参与导航、不自动进障碍/安全决策。");
        } else if ("annotation".equals(h.kind) && r != null) {
            boolean goal = "goal".equals(r.optString("type", ""));
            sb.append("标注 #").append(r.optString("id", "")).append(" · ").append(goal ? "目标" : "备注").append(" · 仅用户标注");
            if (!goal) sb.append("\n内容：").append(r.optString("text", ""));
            else if (!r.optString("text", "").isEmpty()) sb.append("\n备注：").append(r.optString("text", ""));
            sb.append("\n目标对象：").append(r.optString("target_kind", "position"));
            if (!r.optString("target_id", "").isEmpty()) sb.append(" #").append(r.optString("target_id", ""));
            sb.append("\n").append(xyzText(h.x, h.y, h.z));
            sb.append("\n时间：").append(fmtMs(r.optLong("ts", 0)));
            if (goal) {
                JSONObject pg = r.optJSONObject("plan_gate");
                if (pg != null) {
                    sb.append("\n").append(IkdPlanGate.describeDetail(pg));
                } else {
                    sb.append("\n未记录 ikd plan_gate（旧数据/门控未执行）；不表示已通过门控。");
                }
            }
            sb.append("\n只保存标注，不驱动设备、不绕过安全门控。");
        } else if ("sparse".equals(h.kind)) {
            sb.append("稀疏地图点 #").append(h.id).append(" · mono map.json（零拷贝引用）");
            sb.append("\n").append(xyzText(h.x, h.y, h.z));
            sb.append("\n相对尺度、非米制；未做 GT/精度评估。");
        } else if ("trajectory".equals(h.kind)) {
            sb.append("轨迹位姿 #").append(h.id).append(" · T_wc（单目相对尺度）");
            sb.append("\n").append(xyzText(h.x, h.y, h.z));
            sb.append("\n相对尺度、非米制；未做 GT/精度评估。");
        } else {
            sb.append(xyzText(h.x, h.y, h.z));
            sb.append("\n空地/空白点击：可设为目标或加备注；只保存标注，不驱动设备、不绕过安全门控。");
            sb.append("\n相对尺度、非米制；未做 GT/精度评估。");
            sb.append("\n目标门控只做 ikd 稀疏点间隙 + 直线通道采样：不是路径规划、A*/ESDF 或安全导航；pass 不代表可通行/安全。");
        }
        return sb.toString();
    }

    private void reselect() {
        if (selected == null) return;
        if ("annotation".equals(selected.kind) && selected.id != null) {
            JSONObject fresh = null;
            for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a != null && selected.id.equals(a.optString("id", ""))) { fresh = a; break; } }
            if (fresh == null) { clearSelection(); return; }
            selected.ref = fresh;
            JSONArray c = fresh.optJSONArray("xyz"); if (c != null && c.length() >= 3) { selected.x = c.optDouble(0); selected.y = c.optDouble(1); selected.z = c.optDouble(2); }
            showInfo(selected);
        } else {
            showInfo(selected);
        }
    }

    private void clearSelection() {
        selected = null;
        infoTitle.setText(DEFAULT_INFO_TITLE);
        infoLines.setText(DEFAULT_INFO_LINE);
        infoDetail.setText(DEFAULT_INFO_DETAIL);
        goalBtn.setEnabled(false); goalBtn.setAlpha(0.45f); goalBtn.setText("设为目标");
        noteBtn.setEnabled(false); noteBtn.setAlpha(0.45f);
        editNoteBtn.setVisibility(View.GONE);
        mapView.setTapMarker(0, 0);
    }

    // =====================================================================================
    // Goal / note actions
    // =====================================================================================

    private void setTargetFromSelection() {
        final World2DView.Hit h = selected;
        if (h == null) { toast("请先点选地图上的对象、人或位置"); return; }
        String tk = "position", tid = "", label = "位置";
        if ("object".equals(h.kind) && h.ref != null) {
            tk = "object"; tid = String.valueOf(h.ref.opt("id"));
            label = h.ref.optString("class_zh", h.ref.optString("class_en", "对象")) + " #" + tid;
        } else if ("person".equals(h.kind) && h.ref != null) {
            tk = "person"; tid = h.ref.optString("id", "");
            label = "人员 " + tid;
        } else if ("annotation".equals(h.kind) && h.ref != null) {
            tk = "annotation"; tid = h.ref.optString("id", "");
            String from = h.ref.optString("label", h.ref.optString("text", ""));
            label = from.isEmpty() ? tid : from;
            if (label.length() > 34) label = label.substring(0, 34) + "…";
        }
        final String ftk = tk, ftid = tid, flabel = label;
        final double gx = h.x, gy = h.y, gz = h.z;
        goalBtn.setEnabled(false); goalBtn.setAlpha(0.45f);
        AppLog.event("WORLD", "goal_gate_start world=" + worldId + " target=" + ftk + (ftid.isEmpty() ? "" : ":" + ftid));
        new Thread(new Runnable() { @Override public void run() {
            final JSONObject gate = IkdPlanGate.evaluateForWorld(getApplicationContext(), worldId, (float) gx, (float) gy, (float) gz);
            runOnUiThread(new Runnable() { @Override public void run() {
                onGoalGateResult(h, ftk, ftid, flabel, gx, gy, gz, gate);
            } });
        } }, "world-goal-gate").start();
    }

    /** v25.0: apply the ikd goal-gap gate result, then save the goal annotation + plan_gate evidence. */
    private void onGoalGateResult(final World2DView.Hit h, final String tk, final String tid, final String label,
                                  final double x, final double y, final double z, final JSONObject gate) {
        goalBtn.setEnabled(selected != null); goalBtn.setAlpha(selected != null ? 1f : 0.45f);
        final boolean blocked = IkdPlanGate.isBlocked(gate);
        final String gateSummary = IkdPlanGate.describe(gate);
        if (blocked) {
            final String reason = gate.optString("reason", "goal_too_close_to_ikd_obstacle");
            String msg = "目标离 ikd 稀疏障碍点太近，未保存。\n\n" + gateSummary
                    + "\n\n请重新点选更开阔的位置再设目标。\n（这是 ikd 目标间隙门控：相对单位/非米制；不是路径规划、A*/ESDF 或安全导航。）";
            AppLog.event("WORLD", "IKD_PLAN_GATE ok=false reason=" + reason + " world=" + worldId
                    + " nearest_dist=" + gate.optDouble("nearest_dist", -1) + " radius=" + gate.optDouble("radius", 0)
                    + " n_points=" + gate.optInt("n_points", 0) + " query_ms=" + gate.optDouble("query_ms", 0));
            Log.i(TAG, "IKD_PLAN_GATE ok=false reason=" + reason + " world=" + worldId
                    + " nearest_dist=" + gate.optDouble("nearest_dist", -1) + " radius=" + gate.optDouble("radius", 0)
                    + " inside=" + gate.optInt("inside_count", 0) + " n_points=" + gate.optInt("n_points", 0)
                    + " query_ms=" + gate.optDouble("query_ms", 0));
            toast("目标太近 ikd 障碍点：未保存；请换更开阔的位置重试");
            try {
                new AlertDialog.Builder(WorldDetailActivity.this, android.R.style.Theme_Material_Dialog_Alert)
                        .setTitle("目标间隙不足（ikd 门控）").setMessage(msg).setPositiveButton("知道了", null).show();
            } catch (Throwable ignored) {}
            return;
        }
        try {
            JSONObject a = WorldStore.addGoal(this, worldId, tk, tid, label, "", h.x, h.y, h.z);
            boolean attached = IkdPlanGate.attachPlanGate(this, worldId, a.optString("id", ""), gate);
            annotations = WorldStore.listAnnotations(this, worldId);
            world = WorldStore.loadWorld(this, worldId);
            renderHeader(); rebuildRecent(); updateActionButtons();
            JSONObject fresh = a;
            for (int i = 0; i < annotations.length(); i++) {
                JSONObject cand = annotations.optJSONObject(i);
                if (cand != null && a.optString("id", "").equals(cand.optString("id", ""))) { fresh = cand; break; }
            }
            World2DView.Hit nh = new World2DView.Hit();
            nh.kind = "annotation"; nh.id = a.optString("id", ""); nh.ref = fresh; nh.x = h.x; nh.y = h.y; nh.z = h.z;
            showInfo(nh);
            mapView.setData(traj3, sparse3, objects, people, annotations);
            boolean skipped = gate == null || gate.optBoolean("skipped", true);
            boolean routeBlocked = IkdPlanGate.isRouteBlocked(gate);
            toast(skipped ? "已设为目标（ikd门控未执行：" + (gate == null ? "no_result" : gate.optString("reason", "skipped")) + "）"
                    : (routeBlocked ? "已设为目标（目标间隙通过；直线通道被ikd障碍阻挡，建议绕行）"
                    : "已设为目标（ikd间隙+直线通道通过；仅保存标注，不驱动设备）"));
            AppLog.event("WORLD", "goal_set world=" + worldId + " target=" + tk + ":" + tid + " ann=" + a.optString("id")
                    + " plan_gate_ok=" + (gate != null && gate.optBoolean("ok", false)) + " skipped=" + skipped + " plan_gate_attached=" + attached
                    + " route_blocked=" + routeBlocked);
            Log.i(TAG, "WORLD_GOAL_SET world=" + worldId + " target=" + tk + ":" + tid + " ann=" + a.optString("id")
                    + " plan_gate_ok=" + (gate != null && gate.optBoolean("ok", false)) + " skipped=" + skipped + " attached=" + attached
                    + " route_blocked=" + routeBlocked);
            Log.i(TAG, "IKD_PLAN_GATE ok=" + (gate != null && gate.optBoolean("ok", false)) + " skipped=" + skipped
                    + " pass=" + (gate == null || gate.optBoolean("pass", true)) + " world=" + worldId + " ann=" + a.optString("id")
                    + " nearest_dist=" + (gate == null ? -1 : gate.optDouble("nearest_dist", -1))
                    + " radius=" + (gate == null ? 0 : gate.optDouble("radius", 0))
                    + " inside=" + (gate == null ? 0 : gate.optInt("inside_count", 0))
                    + " n_points=" + (gate == null ? 0 : gate.optInt("n_points", 0))
                    + " query_ms=" + (gate == null ? 0 : gate.optDouble("query_ms", 0)));
        } catch (Throwable t) { Log.w(TAG, "setTarget: " + t); toast("设为目标失败：" + t.getMessage()); }
    }

    private void addNoteForSelection() {
        World2DView.Hit h = selected;
        if (h == null) { toast("请先点选地图上的对象、人或位置"); return; }
        if ("annotation".equals(h.kind) && h.ref != null && "note".equals(h.ref.optString("type", ""))) { editSelectedNote(); return; }
        String tk = "position", tid = "", label = "位置备注";
        if ("object".equals(h.kind) && h.ref != null) { tk = "object"; tid = String.valueOf(h.ref.opt("id")); label = "备注 · " + h.ref.optString("class_zh", "对象") + " #" + tid; }
        else if ("person".equals(h.kind) && h.ref != null) { tk = "person"; tid = h.ref.optString("id", ""); label = "备注 · 人员 " + tid; }
        else if ("annotation".equals(h.kind) && h.ref != null) { tk = "annotation"; tid = h.ref.optString("id", ""); label = "备注 · " + h.ref.optString("label", "标注"); }
        showNoteDialog(null, tk, tid, label, h.x, h.y, h.z);
    }

    private void editSelectedNote() {
        if (selected == null || selected.ref == null || !"annotation".equals(selected.kind) || !"note".equals(selected.ref.optString("type", ""))) {
            toast("请先点选一条备注"); return;
        }
        showNoteDialog(selected.ref.optString("id", ""), selected.ref.optString("target_kind", "position"), selected.ref.optString("target_id", ""),
                selected.ref.optString("label", "备注"), selected.x, selected.y, selected.z);
    }

    private void showNoteDialog(final String editId, final String tk, final String tid, final String label, final double x, final double y, final double z) {
        final EditText ed = new EditText(this);
        ed.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_MULTI_LINE);
        ed.setHint("输入备注（例如：货架A / 待复核）");
        ed.setMinLines(2); ed.setMaxLines(4);
        ed.setTextColor(Color.parseColor("#EAF3F8")); ed.setHintTextColor(Color.parseColor("#6E8598"));
        ed.setBackground(MonoUi.rounded(Color.parseColor("#142534"), dp(10), dp(1), Color.parseColor("#223A4C")));
        ed.setPadding(dp(10), dp(8), dp(10), dp(8));
        if (editId != null) {
            for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a != null && editId.equals(a.optString("id", ""))) { ed.setText(a.optString("text", "")); ed.setSelection(ed.getText().length()); break; } }
        }
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(dp(18), dp(8), dp(18), 0);
        box.addView(ed, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle(editId != null ? "编辑备注" : "加备注")
                .setView(box)
                .setPositiveButton("保存", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) {
                        String text = ed.getText().toString().trim();
                        if (text.isEmpty()) { toast("备注不能为空"); return; }
                        try {
                            JSONObject saved;
                            if (editId != null) {
                                boolean ok = WorldStore.updateNote(WorldDetailActivity.this, worldId, editId, text);
                                if (!ok) { toast("编辑备注失败"); return; }
                                saved = null;
                                for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a != null && editId.equals(a.optString("id", ""))) saved = a; }
                                AppLog.event("WORLD", "note_edited world=" + worldId + " ann=" + editId);
                                toast("备注已更新");
                            } else {
                                saved = WorldStore.addNote(WorldDetailActivity.this, worldId, tk, tid, label, text, x, y, z);
                                AppLog.event("WORLD", "note_added world=" + worldId + " ann=" + saved.optString("id", ""));
                                toast("备注已保存（仅标注）");
                            }
                            annotations = WorldStore.listAnnotations(WorldDetailActivity.this, worldId);
                            world = WorldStore.loadWorld(WorldDetailActivity.this, worldId);
                            renderHeader(); rebuildRecent(); updateActionButtons();
                            mapView.setData(traj3, sparse3, objects, people, annotations);
                            World2DView.Hit nh = new World2DView.Hit();
                            nh.kind = "annotation"; nh.id = editId != null ? editId : saved.optString("id", "");
                            JSONObject fresh = null;
                            for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a != null && nh.id.equals(a.optString("id", ""))) { fresh = a; break; } }
                            if (fresh != null) { nh.ref = fresh; JSONArray c = fresh.optJSONArray("xyz"); if (c != null && c.length() >= 3) { nh.x = c.optDouble(0); nh.y = c.optDouble(1); nh.z = c.optDouble(2); } else { nh.x = x; nh.y = y; nh.z = z; } }
                            if (nh.ref != null) showInfo(nh);
                            Log.i(TAG, "WORLD_NOTE_SAVED world=" + worldId + " ann=" + nh.id + " edit=" + (editId != null) + " total=" + annotations.length());
                        } catch (Throwable t) { Log.w(TAG, "saveNote: " + t); toast("保存备注失败：" + t.getMessage()); }
                    }
                })
                .setNegativeButton("取消", null).show();
    }

    // =====================================================================================
    // Recent seen list
    // =====================================================================================

    private void rebuildRecent() {
        if (recentList == null) return;
        recentList.removeAllViews();
        // People tracks
        if (people.length() > 0) {
            recentList.addView(MonoUi.bold(this, "人员观察 · " + people.length() + " 条轨迹", 11, getColor(R.color.studio_teal)));
            JSONArray lastPose = null;
            for (int i = 0; i < people.length(); i++) {
                JSONObject t = people.optJSONObject(i); if (t == null) continue;
                boolean fixture = "demo_fixture".equals(t.optString("source", ""));
                JSONArray lx = t.optJSONArray("last_xyz"); if (lx == null) lx = t.optJSONArray("xyz");
                if (lx == null || lx.length() < 3) { JSONArray pts = t.optJSONArray("points"); if (pts != null && pts.length() > 0) { JSONObject p = pts.optJSONObject(pts.length() - 1); lx = p == null ? null : p.optJSONArray("xyz"); } }
                double dist = -1;
                if (lx != null && lx.length() >= 3 && traj3.length >= 3) {
                    int li = traj3.length - 3;
                    double dx = traj3[li] - lx.optDouble(0), dy = traj3[li + 1] - lx.optDouble(1), dz = traj3[li + 2] - lx.optDouble(2);
                    dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
                }
                String line1 = "人员 " + t.optString("id", "") + " · " + t.optInt("hits", 0) + " hits" + (fixture ? " · DEMO 合成" : " · YOLO 观察");
                String line2 = "首次 " + fmtNs(t.optLong("first_ts_ns", 0)) + " → 最近 " + fmtNs(t.optLong("last_ts_ns", 0))
                        + (dist >= 0 ? String.format(Locale.US, " · 距末位姿约 %.2f（相对单位）", dist) : " · 距末位姿 —")
                        + (lx != null && lx.length() >= 3 ? String.format(Locale.US, "\n最后位置 X %.2f / Y %.2f / Z %.2f", lx.optDouble(0), lx.optDouble(1), lx.optDouble(2)) : "");
                final JSONObject ft = t; final JSONArray flx = lx;
                TextView row = recentRow(line1, line2, fixture ? "#FDBA74" : "#FCD34D");
                row.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                    if (flx == null || flx.length() < 3) return;
                    World2DView.Hit h = new World2DView.Hit(); h.kind = "person"; h.id = ft.optString("id", ""); h.ref = ft;
                    h.x = flx.optDouble(0); h.y = flx.optDouble(1); h.z = flx.optDouble(2);
                    showInfo(h);
                    AppLog.event("WORLD", "recent_person tapped world=" + worldId + " id=" + h.id);
                } });
                recentList.addView(row);
            }
        } else {
            recentEmpty.setVisibility(View.VISIBLE);
        }
        if (people.length() > 0) recentEmpty.setVisibility(View.GONE);
        // Semantic objects
        if (objects.length() > 0) {
            TextView ot = MonoUi.bold(this, "语义对象 · " + objects.length() + " 个", 11, getColor(R.color.studio_teal));
            MonoUi.addTop(this, recentList, ot, 8);
            for (int i = 0; i < objects.length() && i < 12; i++) {
                JSONObject o = objects.optJSONObject(i); if (o == null) continue;
                JSONArray c = o.optJSONArray("center"); if (c == null || c.length() < 3) continue;
                final JSONObject fo = o; final JSONArray fc = c;
                String l1 = o.optString("class_zh", o.optString("class_en", "对象")) + " · " + o.optString("class_en", "") + " #" + o.opt("id");
                String l2 = String.format(Locale.US, "置信度 %.2f · 命中 %d · 首次 %s → 最近 %s", o.optDouble("confidence", 0), o.optInt("hits", 0), fmtNs(o.optLong("first_ts_ns", 0)), fmtNs(o.optLong("last_ts_ns", 0)));
                TextView row = recentRow(l1, l2, "#F9A8D4");
                row.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                    World2DView.Hit h = new World2DView.Hit(); h.kind = "object"; h.id = String.valueOf(fo.opt("id")); h.ref = fo;
                    h.x = fc.optDouble(0); h.y = fc.optDouble(1); h.z = fc.optDouble(2);
                    showInfo(h);
                    AppLog.event("WORLD", "recent_object tapped world=" + worldId + " id=" + h.id);
                } });
                recentList.addView(row);
            }
            if (objects.length() > 12) {
                TextView more = MonoUi.text(this, "… 共 " + objects.length() + " 个语义对象", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
                MonoUi.addTop(this, recentList, more, 3);
            }
        } else if (people.length() > 0) {
            TextView ot = MonoUi.text(this, "语义对象：无（YOLO 默认关闭；需手动开启后扫描/回放才有关联对象）", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
            MonoUi.addTop(this, recentList, ot, 8);
        }
        // Annotations summary line
        if (annotations.length() > 0) {
            int goals = 0, notes = 0;
            for (int i = 0; i < annotations.length(); i++) { JSONObject a = annotations.optJSONObject(i); if (a == null) continue; if ("goal".equals(a.optString("type", ""))) goals++; else notes++; }
            TextView at = MonoUi.text(this, "标注：目标 " + goals + " · 备注 " + notes + "（保存在本 World 的 annotations.json）", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
            MonoUi.addTop(this, recentList, at, 8);
        }
    }

    private TextView recentRow(String l1, String l2, String color) {
        TextView v = MonoUi.text(this, l1 + "\n" + l2, 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        v.setLineSpacing(dp(2), 1.12f);
        v.setPadding(dp(8), dp(6), dp(8), dp(6));
        v.setBackground(MonoUi.rounded(Color.parseColor("#0F2232"), dp(10), dp(1), Color.parseColor("#1C3447")));
        v.setClickable(true); v.setFocusable(true);
        v.setContentDescription(l1.replace("\n", " "));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(5);
        v.setLayoutParams(lp);
        return v;
    }

    private void addDemoPeople() {
        int n = WorldStore.addDemoPeopleFixture(this, worldId);
        if (n > 0) {
            toast("已加入 " + n + " 条 DEMO 人员轨迹（source=demo_fixture，非真实检测）");
            reloadWorldState(false);
        } else toast("加入演示人员失败");
    }

    // =====================================================================================
    // Bridges: 3D / dense / legacy pages
    // =====================================================================================

    private void open3D() {
        JSONObject dp = layer("dense");
        String eid = dp == null ? "" : dp.optString("entryId", "");
        if (eid.isEmpty() || "unavailable".equals(dp.optString("status", "unavailable"))) { toast("暂无稠密可看；请先「生成稠密」"); return; }
        if ("stale".equals(dp.optString("status", ""))) {
            new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                    .setTitle("稠密层已过期")
                    .setMessage("该稠密层可能不对应当前稀疏地图（原因：" + WorldStore.denseStaleReason(world) + "）。\n仍要打开旧稠密 3D 吗？建议先重新生成稠密。")
                    .setPositiveButton("仍要打开旧稠密", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) { startDense3D(); } })
                    .setNegativeButton("取消", null).show();
        } else startDense3D();
    }

    private void startDense3D() {
        JSONObject dp = layer("dense");
        String eid = dp == null ? "" : dp.optString("entryId", "");
        try {
            AppLog.event("WORLD", "open dense3d world=" + worldId + " entry=" + eid);
            startActivity(new Intent(this, Dense3DViewActivity.class).putExtra(Dense3DViewActivity.EXTRA_ENTRY_ID, eid));
        } catch (Throwable t) { toast("无法打开 3D 视图：" + t); }
    }

    /** v29-C: open 3DGSx derived Gaussian splats for this world's dense output. */
    private void open3DGSx() {
        JSONObject dp = layer("dense");
        String eid = dp == null ? "" : dp.optString("entryId", "");
        if (eid.isEmpty() || "unavailable".equals(dp.optString("status", "unavailable"))) {
            toast("暂无稠密可建 3DGSx；请先「生成稠密」");
            return;
        }
        JSONObject sp = layer("sparse");
        String mid = sp == null ? "" : sp.optString("mapid", "");
        // prefer the dense entry's ondevice_<mapId> so the builder finds the exact dense dir
        String eidNorm = GaussianSplatStore.normalizeMapId(eid);
        if (!eidNorm.isEmpty()) mid = eidNorm;
        if (mid.isEmpty()) mid = worldId;
        try {
            AppLog.event("WORLD", "open 3dgsx world=" + worldId + " map=" + mid + " entry=" + eid);
            Gaussian3DViewActivity.launch(this, mid, worldId);
        } catch (Throwable t) { toast("无法打开 3DGSx：" + t); }
    }

    private void generateDense() {
        JSONObject sp = layer("sparse");
        String mid = sp == null ? "" : sp.optString("mapid", "");
        if (mid.isEmpty()) { toast("没有稀疏地图，无法生成稠密"); return; }
        try {
            AppLog.event("WORLD", "generate dense world=" + worldId + " map=" + mid);
            startActivity(new Intent(this, OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID, mid).putExtra(OnDeviceDenseActivity.EXTRA_AUTO, true));
        } catch (Throwable t) { toast("无法启动稠密生成：" + t); }
    }

    /** v24: run MapLoopPost (ORB loops + Sim3 + pose graph) on the SAVED sparse map. Offline only. */
    private void runMapLoopPost() {
        if (world == null || world.optBoolean("demo", false)) { toast("回环后处理只用于真实保存地图；DEMO 请用回环 DEMO 页"); return; }
        JSONObject sp = layer("sparse");
        final String mid = sp == null ? "" : sp.optString("mapid", "");
        if (mid.isEmpty()) { toast("没有稀疏地图，无法回环后处理"); return; }
        final File mapDir = new File(MonoMapStore.mapsDir(getApplicationContext()), mid);
        final File outDir = new File(getExternalFilesDir(null) == null ? getFilesDir() : getExternalFilesDir(null), "loop_out/" + mid);
        if (!new File(mapDir, "map.json").isFile() || !new File(mapDir, "dense_keyframes.json").isFile()) {
            toast("此地图缺少 map.json / dense_keyframes.json，无法回环后处理"); return;
        }
        final File kfDir = new File(mapDir, "keyframes");
        if (!kfDir.isDirectory() || kfDir.list() == null || kfDir.list().length == 0) {
            toast("此地图没有保存关键帧图片（keyframes/），无法做 ORB 回环；仅支持含关键帧的新地图"); return;
        }
        btnLoopPost.setEnabled(false);
        AppLog.event("WORLD", "maploop start world=" + worldId + " map=" + mid);
        new Thread(new Runnable() { @Override public void run() {
            String raw = null; String err = null;
            try { raw = MapLoopPost.runOnSavedMap(mapDir.getAbsolutePath(), outDir.getAbsolutePath(), MapLoopPost.DEFAULT_MIN_FRAME_GAP); }
            catch (Throwable t) { err = t.toString(); }
            final String fraw = raw, ferr = err;
            runOnUiThread(new Runnable() { @Override public void run() {
                btnLoopPost.setEnabled(true);
                JSONObject r = null;
                try { if (fraw != null) r = new JSONObject(fraw); } catch (Throwable ignored) {}
                String msg;
                if (r != null && r.optBoolean("ok", false)) {
                    msg = "候选 " + r.optInt("candidate_pairs", 0) + " · 验证 " + r.optInt("verified_pairs", 0)
                            + " · 接受回环 " + r.optInt("accepted_loops", 0) + " · 优化 " + (r.optBoolean("optimized", false) ? "是" : "否（无可用回环）")
                            + "\ncost " + String.format(Locale.US, "%.6f → %.6f", r.optDouble("cost_before", 0), r.optDouble("cost_after", 0))
                            + " · GN " + r.optInt("gn_iterations", 0) + " · 修正轨迹行 " + r.optInt("corrected_rows", 0)
                            + "\n输出（未改当前地图/实时）：\n" + outDir.getAbsolutePath()
                            + "\n\n仅离线后处理：非在线回环、不自动应用、无 GT/无米制；并非所有前向地图都有回环。";
                    AppLog.event("WORLD", "maploop done map=" + mid + " loops=" + r.optInt("accepted_loops", 0) + " optimized=" + r.optBoolean("optimized", false));
                } else {
                    msg = "回环后处理失败：" + (r != null ? r.optString("error", "unknown") : (ferr != null ? ferr : (fraw == null ? "no result" : fraw.substring(0, Math.min(160, fraw.length())))));
                    AppLog.event("WORLD", "maploop failed map=" + mid + " " + msg);
                }
                try { new AlertDialog.Builder(WorldDetailActivity.this, android.R.style.Theme_Material_Dialog_Alert)
                        .setTitle("回环后处理（离线实验）").setMessage(msg).setPositiveButton("关闭", null).show(); }
                catch (Throwable t) { toast(msg); }
            } });
        } }, "world-maploop").start();
    }

    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {} }
}
