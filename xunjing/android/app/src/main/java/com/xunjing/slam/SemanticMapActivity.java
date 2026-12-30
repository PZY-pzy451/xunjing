package com.xunjing.slam;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Build;
import android.os.Bundle;
import android.text.TextUtils;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * v26 standalone 3D semantic map page (step 3 · 查看结果).
 *
 * Extras: {@link #EXTRA_MAP_ID} ("map_id", empty = newest map with keyframes),
 *         {@link #EXTRA_WORLD_ID} ("world_id", optional).
 *
 * v26 UI: one short flow — 1 选择地图 → 2 选择模型 → 生成语义地图 → big summary
 * ("43 个物体" + known/candidates/percentage/seconds) + compact legend/chips + map +
 * objects. All honest model/domain/mIoU/unknown/parameter boundaries are kept, but moved
 * into the collapsible "说明与限制" / "技术详情" sections instead of filling the first screen.
 * The algorithm/storage/Intent extras/WorldStore layer logic are unchanged from v25.
 */
public final class SemanticMapActivity extends Activity implements SemanticMapView.OnPick {
    private static final String TAG = "SemanticMap";
    public static final String EXTRA_MAP_ID = "map_id";
    public static final String EXTRA_WORLD_ID = "world_id";

    private final List<MonoMapStore.Summary> maps = new ArrayList<>();
    private int mapIdx = 0;
    private String modelKey = SemanticMapEngine.MODEL_HOME;
    private String worldId = "";
    private JSONObject semanticMap;          // full semantic_map.json
    private SemanticMapEngine.VertexData vertices;
    private JSONArray classesArr = new JSONArray(), objectsArr = new JSONArray();
    private volatile boolean busy = false, destroyed = false;
    private volatile int genPct = -1;        // -1 unknown, else 0..100
    private String lastError = "";

    // v26: compact flow + result hierarchy. All v25 data fields still rendered (some in 技术详情).
    private TextView limitsText, statusText, errorText, step3Label, summaryObjects, summaryCoverage, legendTitle, objTitle, infoText, emptyText, coverageText;
    private Button btnMap, btnMapSwitch, btnModelHome, btnModelWarehouse, btnGen, btnRegen, btnDelete, btnRefresh, btnModePts, btnModeObj, btnModeGeo;
    // v28: visible inference-acceleration chips right on this page (sync with Core's selector).
    private Button btnInferCpu, btnInferNnapi, btnInferOrt;
    private TextView inferNote;
    // v29: home24 scene prior chips (bedroom default / all 24 classes). Warehouse hides them.
    private Button btnSceneBed, btnSceneAll;
    private TextView sceneNote;
    private LinearLayout sceneWrap;
    private String sceneMode = SemanticMapEngine.SCENE_BEDROOM;
    private SemanticMapView mapView;
    private LinearLayout legendBox, objBox, resultCard, emptyCard;

    public static void launch(Context c, String mapId, String worldId) {
        Intent i = new Intent(c, SemanticMapActivity.class);
        if (mapId != null && !mapId.trim().isEmpty()) i.putExtra(EXTRA_MAP_ID, mapId.trim());
        if (worldId != null && !worldId.trim().isEmpty()) i.putExtra(EXTRA_WORLD_ID, worldId.trim());
        c.startActivity(i);
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this);
        AppLog.installCrashHandler(this);
        Window w = getWindow();
        w.setStatusBarColor(Color.TRANSPARENT);
        w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);

        String argMap = getIntent() == null ? "" : getIntent().getStringExtra(EXTRA_MAP_ID);
        String argWorld = getIntent() == null ? "" : getIntent().getStringExtra(EXTRA_WORLD_ID);
        if (argWorld != null && !argWorld.trim().isEmpty()) worldId = argWorld.trim();
        sceneMode = SemanticMapEngine.getScene(getApplicationContext());
        try { WorldStore.sync(getApplicationContext()); } catch (Throwable ignored) {}
        rebuildMapList(argMap);
        setContentView(buildUi());
        selectMap(mapIdx, false);
        AppLog.event("SEMANTIC", "open activity map=" + currentMapId() + " world=" + worldId + " model=" + modelKey);
        Log.i(TAG, "SEMANTIC_ACTIVITY open map=" + currentMapId() + " world=" + worldId);
    }

    private String currentMapId() {
        if (maps.isEmpty()) return "";
        return maps.get(mapIdx).id;
    }

    private void rebuildMapList(String wanted) {
        maps.clear();
        try {
            for (MonoMapStore.Summary s : MonoMapStore.listMaps(getApplicationContext())) {
                File d = new File(MonoMapStore.mapsDir(getApplicationContext()), s.id);
                if (new File(d, "dense_keyframes.json").isFile()) maps.add(s);
            }
            if (maps.isEmpty()) maps.addAll(MonoMapStore.listMaps(getApplicationContext()));
        } catch (Throwable t) { Log.w(TAG, "listMaps: " + t); }
        if (!maps.isEmpty()) {
            String want = wanted == null ? "" : wanted.trim();
            if (want.isEmpty()) {
                try { CoreExporter.LatestMap lm = CoreExporter.findLatestMapWithKeyframes(getApplicationContext()); if (lm != null) want = lm.dirId; } catch (Throwable ignored) {}
            }
            mapIdx = 0;
            for (int i = 0; i < maps.size(); i++) if (maps.get(i).id.equals(want)) { mapIdx = i; break; }
        }
    }

    private void selectMap(int idx, boolean reload) {
        lastError = ""; genPct = -1;
        if (statusText != null) statusText.setText("就绪");
        if (maps.isEmpty()) { mapIdx = 0; worldId = ""; refreshUi(); loadExisting(); return; }
        mapIdx = Math.max(0, Math.min(maps.size() - 1, idx));
        String id = currentMapId(); String name = maps.get(mapIdx).name == null ? id : maps.get(mapIdx).name;
        String low = (id + " " + name).toLowerCase(Locale.US);
        modelKey = (low.contains("isaac") || low.contains("warehouse") || low.contains("semfb") || low.contains("仓库")) ? SemanticMapEngine.MODEL_WAREHOUSE : SemanticMapEngine.MODEL_HOME;
        worldId = "";
        try { worldId = SemanticMapEngine.findWorldForMap(getApplicationContext(), id); } catch (Throwable ignored) {}
        if (worldId.isEmpty()) worldId = id;
        refreshUi();
        loadExisting();
    }

    /** v26: readable map summary for the picker row: `地图：12-30 03:59 回放 · 235帧（切换 1/21）`. */
    private String readableMapLine() {
        if (maps.isEmpty()) return "地图：无已保存地图";
        MonoMapStore.Summary s = maps.get(mapIdx);
        String sid = s.id == null ? "" : s.id;
        String sname = s.name == null ? "" : s.name;
        String low = (sid + " " + sname).toLowerCase(Locale.US);
        String kind;
        if (low.contains("回放")) kind = "回放";
        else if (low.contains("相机") || low.contains("live")) kind = "相机";
        else if (low.contains("isaac") || low.contains("warehouse") || low.contains("semfb") || low.contains("仓库")) kind = "仓库（合成）";
        else kind = (sname.length() > 9 ? sname.substring(0, 9) + "…" : (sname.isEmpty() ? "地图" : sname));
        String time = "";
        if (s.createdAtMs > 0) {
            try { time = new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date(s.createdAtMs)); } catch (Throwable ignored) {}
        }
        int frames = s.trajectoryCount > 0 ? s.trajectoryCount : s.frames;
        StringBuilder b = new StringBuilder("地图：");
        if (!time.isEmpty()) b.append(time).append(" ").append(kind); else b.append(kind);
        if (frames > 0) b.append(" · ").append(frames).append("帧");
        return b.toString();
    }

    private TextView stepTitle(String s) {
        return MonoUi.bold(this, s, 10.5f, getColor(R.color.studio_teal));
    }

    private View buildUi() {
        ScrollView sv = new ScrollView(this);
        sv.setFillViewport(true);
        sv.setBackground(MonoUi.gradientBg());
        sv.setClipToPadding(false);
        sv.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(16), dp(10), dp(16), dp(22));
        sv.addView(c, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        // ---- top: back / refresh, step label, title, one-line intro, 3-step strip ----
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(back);
        View spacer = new View(this); top.addView(spacer, new LinearLayout.LayoutParams(0, 1, 1f));
        btnRefresh = MonoUi.small(this, "刷新");
        btnRefresh.setContentDescription("semantic_refresh");
        btnRefresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!busy) { rebuildMapList(currentMapId()); selectMap(mapIdx, true); toast("已刷新"); } } });
        top.addView(btnRefresh);
        c.addView(top);

        MonoUi.addTop(this, c, UiFlow.stepLabel(this, 2), 10);
        TextView title = MonoUi.title(this, "语义地图", 22, getColor(R.color.studio_text));
        title.setContentDescription("semantic_title");
        MonoUi.addTop(this, c, title, 3);
        TextView intro = MonoUi.text(this, "给 3D 地图上的点标上物体类别，可按物体查看", 10.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(dp(1), 1.12f);
        MonoUi.addTop(this, c, intro, 4);
        MonoUi.addTop(this, c, UiFlow.steps(this, 2), 8);

        // ---- one-line amber warning; all full honesty notes stay in "说明与限制" ----
        TextView warn = MonoUi.text(this, "⚠ 实验模型 · 家居 mIoU 0.16（中低）｜仓库仅合成域｜3D 无 GT", 9.6f, getColor(R.color.studio_amber), Typeface.DEFAULT_BOLD);
        warn.setPadding(dp(10), dp(8), dp(10), dp(8));
        warn.setLineSpacing(dp(1), 1.12f);
        warn.setBackground(MonoUi.rounded(getColor(R.color.studio_amber_soft), dp(14), dp(1), getColor(R.color.studio_amber)));
        warn.setContentDescription("semantic_warning_short");
        MonoUi.addTop(this, c, warn, 10);

        limitsText = MonoUi.text(this, "", 9f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        limitsText.setLineSpacing(dp(2), 1.16f);
        limitsText.setPadding(dp(2), dp(2), dp(2), dp(2));
        LinearLayout limitsBox = UiFlow.collapsible(this, "说明与限制", limitsText, false);
        LinearLayout.LayoutParams lbp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lbp.topMargin = dp(2); c.addView(limitsBox, lbp);

        // ---- the 3-step flow card: 1 选择地图 → 2 选择模型 → 3 生成 ----
        LinearLayout flow = MonoUi.card(this);
        MonoUi.addTop(this, flow, stepTitle("1 选择地图"), 2);
        LinearLayout mapRow = new LinearLayout(this); mapRow.setOrientation(LinearLayout.HORIZONTAL); mapRow.setGravity(Gravity.CENTER_VERTICAL);
        btnMap = MonoUi.small(this, "地图");
        btnMap.setAllCaps(false);
        btnMap.setGravity(Gravity.CENTER_VERTICAL | Gravity.START);
        btnMap.setSingleLine(true);
        btnMap.setEllipsize(TextUtils.TruncateAt.END);
        btnMap.setPadding(dp(10), dp(6), dp(10), dp(6));
        btnMap.setContentDescription("semantic_pick_map");
        btnMap.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (busy || maps.isEmpty()) return; selectMap((mapIdx + 1) % maps.size(), true); } });
        mapRow.addView(btnMap, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        btnMapSwitch = MonoUi.small(this, "切换 ›");
        btnMapSwitch.setContentDescription("semantic_switch_map");
        btnMapSwitch.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (busy || maps.isEmpty()) return; selectMap((mapIdx + 1) % maps.size(), true); } });
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        slp.leftMargin = dp(5);
        mapRow.addView(btnMapSwitch, slp);
        MonoUi.addTop(this, flow, mapRow, 4);

        MonoUi.addTop(this, flow, stepTitle("2 选择模型"), 10);
        LinearLayout mr = new LinearLayout(this); mr.setOrientation(LinearLayout.HORIZONTAL);
        btnModelHome = MonoUi.small(this, "家居（实验）");
        btnModelWarehouse = MonoUi.small(this, "仓库（合成）");
        btnModelHome.setContentDescription("semantic_model_home");
        btnModelWarehouse.setContentDescription("semantic_model_warehouse");
        btnModelHome.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (busy) return; if (!SemanticMapEngine.MODEL_HOME.equals(modelKey)) { modelKey = SemanticMapEngine.MODEL_HOME; refreshUi(); } } });
        btnModelWarehouse.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (busy) return; if (!SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey)) { modelKey = SemanticMapEngine.MODEL_WAREHOUSE; refreshUi(); } } });
        addFlex(mr, btnModelHome, 1f); addFlex(mr, btnModelWarehouse, 1f);
        MonoUi.addTop(this, flow, mr, 4);

        // v29: bedroom scene prior (home24 only; warehouse hides this whole block and ignores scene).
        sceneWrap = new LinearLayout(this);
        sceneWrap.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, sceneWrap, stepTitle("场景（仅家居模型）"), 0);
        LinearLayout sr = new LinearLayout(this); sr.setOrientation(LinearLayout.HORIZONTAL);
        btnSceneBed = MonoUi.small(this, "卧室（推荐）");
        btnSceneAll = MonoUi.small(this, "全部家居");
        btnSceneBed.setContentDescription("semantic_scene_bedroom");
        btnSceneAll.setContentDescription("semantic_scene_all");
        btnSceneBed.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickScene(SemanticMapEngine.SCENE_BEDROOM); } });
        btnSceneAll.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickScene(SemanticMapEngine.SCENE_ALL); } });
        addFlex(sr, btnSceneBed, 1f); addFlex(sr, btnSceneAll, 1f);
        MonoUi.addTop(this, sceneWrap, sr, 4);
        sceneNote = MonoUi.text(this, "", 8.7f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        sceneNote.setLineSpacing(dp(2), 1.14f);
        sceneNote.setContentDescription("semantic_scene_note");
        MonoUi.addTop(this, sceneWrap, sceneNote, 4);
        MonoUi.addTop(this, flow, sceneWrap, 10);

        // v28: GPU/NNAPI option directly on the semantic page (same pref as Core tools).
        // CPU = default OpenCV; GPU (NNAPI) = ONNX Runtime + Android NNAPI EP (experimental,
        // auto-fallback to ORT CPU → OpenCV CPU); ORT CPU = comparison. Applies to next generate.
        MonoUi.addTop(this, flow, stepTitle("推理加速（GPU 可选）"), 10);
        LinearLayout ir = new LinearLayout(this); ir.setOrientation(LinearLayout.HORIZONTAL);
        btnInferCpu = MonoUi.small(this, "CPU");
        btnInferNnapi = MonoUi.small(this, "GPU（NNAPI）");
        btnInferOrt = MonoUi.small(this, "ORT CPU");
        btnInferCpu.setContentDescription("semantic_infer_cpu");
        btnInferNnapi.setContentDescription("semantic_infer_nnapi");
        btnInferOrt.setContentDescription("semantic_infer_ortcpu");
        btnInferCpu.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickInferBackend(InferenceBackend.CPU); } });
        btnInferNnapi.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickInferBackend(InferenceBackend.NNAPI); } });
        btnInferOrt.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickInferBackend(InferenceBackend.ORT_CPU); } });
        addFlex(ir, btnInferCpu, 1f); addFlex(ir, btnInferNnapi, 1.35f); addFlex(ir, btnInferOrt, 1f);
        MonoUi.addTop(this, flow, ir, 4);
        inferNote = MonoUi.text(this, "", 8.6f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        inferNote.setLineSpacing(dp(1), 1.12f);
        inferNote.setContentDescription("semantic_infer_note");
        MonoUi.addTop(this, flow, inferNote, 4);

        step3Label = stepTitle("3 生成");
        MonoUi.addTop(this, flow, step3Label, 10);
        btnGen = MonoUi.pill(this, "生成语义地图", true);
        btnGen.setContentDescription("semantic_generate");
        btnGen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startGenerate(); } });
        MonoUi.addTop(this, flow, btnGen, 4);

        statusText = MonoUi.text(this, "就绪", 9f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        statusText.setLineSpacing(dp(1), 1.14f);
        MonoUi.addTop(this, flow, statusText, 6);
        errorText = MonoUi.text(this, "", 9f, getColor(R.color.studio_red), Typeface.DEFAULT);
        errorText.setLineSpacing(dp(1), 1.14f);
        errorText.setVisibility(View.GONE);
        MonoUi.addTop(this, flow, errorText, 3);
        MonoUi.addTop(this, c, flow, 10);

        // ---- empty state (short): 还没有语义地图 / 选地图 → 选模型 → 生成 ----
        emptyCard = MonoUi.card(this);
        TextView eh = MonoUi.bold(this, "还没有语义地图", 14, getColor(R.color.studio_text));
        emptyCard.addView(eh);
        TextView ef = MonoUi.title(this, "选地图 → 选模型 → 生成", 12, getColor(R.color.studio_teal));
        MonoUi.addTop(this, emptyCard, ef, 5);
        TextView es = MonoUi.text(this, "生成后先看物体数量和类别，再点地图/列表看物体。", 9.2f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        es.setLineSpacing(dp(1), 1.12f);
        MonoUi.addTop(this, emptyCard, es, 3);
        MonoUi.addTop(this, c, emptyCard, 10);

        // ---- result: big numbers → legend → map/modes → info → object list → 技术详情 ----
        resultCard = MonoUi.card(this);
        resultCard.setVisibility(View.GONE);
        summaryObjects = MonoUi.title(this, "—", 27, getColor(R.color.studio_text));
        summaryObjects.setContentDescription("semantic_summary_objects");
        resultCard.addView(summaryObjects);
        summaryCoverage = MonoUi.text(this, "", 10.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        summaryCoverage.setLineSpacing(dp(2), 1.14f);
        summaryCoverage.setContentDescription("semantic_summary_coverage");
        MonoUi.addTop(this, resultCard, summaryCoverage, 3);

        LinearLayout actions = new LinearLayout(this); actions.setOrientation(LinearLayout.HORIZONTAL);
        btnRegen = MonoUi.small(this, "重新生成");
        btnRegen.setContentDescription("semantic_regenerate");
        btnRegen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startGenerate(); } });
        btnDelete = MonoUi.danger(this, "删除语义层");
        btnDelete.setContentDescription("semantic_delete");
        btnDelete.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmDelete(); } });
        addFlex(actions, btnRegen, 0.85f); addFlex(actions, btnDelete, 1.15f);
        MonoUi.addTop(this, resultCard, actions, 8);

        legendTitle = MonoUi.bold(this, "类别", 10.5f, getColor(R.color.studio_teal));
        MonoUi.addTop(this, resultCard, legendTitle, 12);
        legendBox = new LinearLayout(this); legendBox.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, resultCard, legendBox, 4);

        LinearLayout modes = new LinearLayout(this); modes.setOrientation(LinearLayout.HORIZONTAL);
        btnModePts = MonoUi.small(this, "● 语义点"); btnModeObj = MonoUi.small(this, "对象框"); btnModeGeo = MonoUi.small(this, "原图");
        btnModePts.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_POINTS); highlightMode(); } });
        btnModeObj.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_OBJECTS); highlightMode(); } });
        btnModeGeo.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_GEOMETRY); highlightMode(); } });
        addFlex(modes, btnModePts, 1f); addFlex(modes, btnModeObj, 1f); addFlex(modes, btnModeGeo, 1f);
        MonoUi.addTop(this, resultCard, modes, 10);

        mapView = new SemanticMapView(this); mapView.setOnPick(this);
        LinearLayout.LayoutParams vlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(360));
        vlp.topMargin = dp(6);
        resultCard.addView(mapView, vlp);
        infoText = MonoUi.text(this, "点物体或语义点查看类别/置信度/支持帧。", 9.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        infoText.setLineSpacing(dp(1), 1.15f);
        MonoUi.addTop(this, resultCard, infoText, 6);
        emptyText = MonoUi.text(this, "技术参数、unknown 原因与模型全名见「技术详情」；对象是聚类，无 3D GT，非导航依据。", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        emptyText.setLineSpacing(dp(1), 1.13f);
        MonoUi.addTop(this, resultCard, emptyText, 3);

        objTitle = MonoUi.bold(this, "物体列表", 10.5f, getColor(R.color.studio_teal));
        MonoUi.addTop(this, resultCard, objTitle, 12);
        objBox = new LinearLayout(this); objBox.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, resultCard, objBox, 4);

        coverageText = MonoUi.text(this, "", 9f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        coverageText.setLineSpacing(dp(2), 1.16f);
        coverageText.setPadding(dp(2), dp(2), dp(2), dp(2));
        LinearLayout techBox = UiFlow.collapsible(this, "技术详情", coverageText, false);
        LinearLayout.LayoutParams tbp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        tbp.topMargin = dp(10);
        resultCard.addView(techBox, tbp);

        MonoUi.addTop(this, c, resultCard, 10);
        return sv;
    }

    private void addFlex(LinearLayout row, View v, float w) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, w);
        if (row.getChildCount() > 0) lp.leftMargin = dp(5);
        row.addView(v, lp);
    }

    private void highlightMode() {
        if (mapView == null) return;
        int m = mapView.getMode();
        btnModePts.setText((m == SemanticMapView.MODE_POINTS ? "● " : "") + "语义点");
        btnModeObj.setText((m == SemanticMapView.MODE_OBJECTS ? "● " : "") + "对象框");
        btnModeGeo.setText((m == SemanticMapView.MODE_GEOMETRY ? "● " : "") + "原图");
    }

    // =====================================================================================
    // State / rendering
    // =====================================================================================
    private void styleModelChip(Button b, boolean selected, boolean enabled) {
        if (b == null) return;
        b.setEnabled(enabled);
        b.setTextColor(selected ? getColor(R.color.studio_teal) : getColor(R.color.studio_muted));
        b.setBackground(MonoUi.rounded(selected ? getColor(R.color.studio_teal_soft) : getColor(R.color.studio_chip),
                dp(16), dp(1), selected ? getColor(R.color.studio_teal) : getColor(R.color.studio_border)));
    }

    /** v28: refresh CPU / GPU（NNAPI）/ ORT CPU chips from the shared InferenceBackend pref. */
    private void refreshInferChips() {
        if (btnInferCpu == null) return;
        int cur = InferenceBackend.get(getApplicationContext());
        styleModelChip(btnInferCpu, cur == InferenceBackend.CPU, !busy);
        styleModelChip(btnInferNnapi, cur == InferenceBackend.NNAPI, !busy);
        styleModelChip(btnInferOrt, cur == InferenceBackend.ORT_CPU, !busy);
        if (inferNote != null) {
            inferNote.setText("当前：" + InferenceBackend.label(cur) + "。" + InferenceBackend.noteFor(cur)
                    + " 与 Core 首屏「推理加速」同步；切换后下一次生成生效。");
        }
    }

    private void pickInferBackend(int v) {
        if (busy) { toast("正在生成，请等本次完成后再切换推理加速"); return; }
        InferenceBackend.set(getApplicationContext(), v);
        refreshInferChips();
        String extra = (v == InferenceBackend.NNAPI) ? "（尝试手机 GPU/NPU；不可用/异常自动回退 CPU；不一定更快，实际看技术详情）" : "";
        toast("推理加速：" + InferenceBackend.label(v) + extra + " · 下次生成生效");
        AppLog.event("SEMANTIC", "infer_backend selected=" + InferenceBackend.key(v) + " next_generate=" + InferenceBackend.key(v));
    }

    /** v29: refresh scene chips + the visible bedroom/24-class honesty note. */
    private void refreshSceneChips() {
        if (sceneWrap == null || btnSceneBed == null) return;
        boolean home = !SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey);
        sceneWrap.setVisibility(home ? View.VISIBLE : View.GONE);
        boolean bed = !SemanticMapEngine.SCENE_ALL.equals(sceneMode);
        styleModelChip(btnSceneBed, bed, !busy);
        styleModelChip(btnSceneAll, !bed, !busy);
        if (sceneNote != null) {
            sceneNote.setText(bed
                    ? "卧室模式：只保留卧室常见类，抑制沙发/马桶/微波炉/烤箱/烤面包机/水槽/冰箱；床检测阈值更低（score≥0.20/外扩8%）、椅子≥0.25/6%。⚠ 模型仅 COCO 24 类：没有衣柜、床头柜、台灯、枕头、被子、窗帘、镜子；书桌无专类（仅 dining table 近似）；YOLO 没检出→不标，小物体/遮挡可能漏；真实卧室精度/召回未测，3D 无 GT，非导航/安全。"
                    : "全部家居：24 类全部允许、无场景抑制；门控 score≥0.30/4px+4%（v28 行为）。仍可能误检/漏检；真实家居未测，3D 无 GT，非导航/安全。");
        }
    }

    private void pickScene(String s) {
        if (busy) { toast("正在生成，请等本次完成后再切换场景"); return; }
        String ns = SemanticMapEngine.normalizeScene(s);
        if (ns.equals(sceneMode)) { toast("场景已是：" + SemanticMapEngine.sceneLabel(ns)); return; }
        sceneMode = ns;
        SemanticMapEngine.setScene(getApplicationContext(), ns);
        refreshSceneChips();
        boolean has = semanticMap != null;
        toast("场景：" + SemanticMapEngine.sceneLabel(ns) + " · 下次生成生效" + (has ? "；当前显示仍为旧结果，请重新生成" : ""));
        AppLog.event("SEMANTIC_SCENE", "ui scene=" + ns + " next_generate=" + ns);
    }

    private String buildLimitsText() {
        String homeName = "home24 DeepLab", whName = "warehouse7 UNet";
        try {
            SemanticMapEngine.ModelSpec h = SemanticMapEngine.modelSpec(getApplicationContext(), SemanticMapEngine.MODEL_HOME);
            SemanticMapEngine.ModelSpec w = SemanticMapEngine.modelSpec(getApplicationContext(), SemanticMapEngine.MODEL_WAREHOUSE);
            if (h != null && !TextUtils.isEmpty(h.name)) homeName = h.name;
            if (w != null && !TextUtils.isEmpty(w.name)) whName = w.name;
        } catch (Throwable ignored) {}
        boolean home = !SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey);
        return "当前选择：" + (home ? "家居（实验）" : "仓库（合成）") + "\n\n"
                + "⚠ 实验 · 中低 mIoU 0.1623 · 仅 2D COCO 家庭图\n"
                + "home24：host 2D test mIoU_target24 0.1623 / all25 0.1835 / pixel acc 0.6871（真实 COCO val2017 家庭 24 类子集，实验/中低精度）。不是高精度，3D 语义层无 GT 评估；仓库/户外/其他域不适用。\n"
                + "模型：" + homeName + " · 24 类 + background(24)\n\n"
                + "⚠ 仅 Isaac 合成域 · 真实仓库/家庭未验证\n"
                + "warehouse7：host held-out Isaac 合成仓库 mIoU 0.9372 / pixel acc 97.86% —— 仅合成域；不是真实域精度，3D 语义层无 GT 评估。\n"
                + "模型：" + whName + " · 7 类（floor/wall/ceiling/shelf/pallet/carton/other）\n\n"
                + "读法 / 边界：\n"
                + "• 本页是 3D 语义层（semantic_map.json + semantic_vertices.bin），不是 2D 分割截图；旧 semantics(2D对象) 保留且不混用。\n"
                + "• 2D 模型只在关键帧推理；3D 点依赖投影+z-buffer+多视票；遮挡/无视角/票不足→unknown；background/unknown 不是空，不可当可通行。\n"
                + "• home24 是实验/中低（2D mIoU 0.1623，仅 COCO 家庭图）；warehouse7 仅 Isaac 合成域；3D 语义层没有 GT 精度评估。\n"
                + "• 不是导航/安全/障碍判定依据；不是实时语义 SLAM；不是完整实例标注。\n\n"
                + "v28 家居检测门控 + 严格阈值（v29 继续保留；warehouse7 不适用）：\n"
                + "• 检测框门控：2D 分割像素只有在同一关键帧存在同类别 YOLOv8n 检测（v28 统一 score≥0.30；v29 卧室按类阈值见下）且落入该类别检测框（320×240 网格按类外扩见下；全屋 4px+4%）内才计票；无检测/框外/分数不足的像素不计票（unknown 原因 rejected_by_detection）。显著减少误检，但可能漏检真实物体（宁缺勿滥）；YOLO 为 COCO val2017 家庭 24 类 allowlist（AGPL-3.0），非新采集家庭、非实例分割、仍可能误检；检测器不可用时整轮回退原 ungated 多视投票（detection_gate.fallback=true，不阻断生成）。\n"
                + "• 更严格多视/对象：minVotes 3、minConf 0.40、minShare 0.60；对象最少 60 点且平均支持帧≥2（会过滤小/不稳的假对象，也可能漏掉真实小物体）；warehouse7 保持 v25 阈值。\n"
                + "• 3D 语义层仍无 GT 精度评估；非导航/安全依据。\n\n"
                + "v29 卧室场景先验（家居模型默认；warehouse7 不套）：\n"
                + "• 场景：卧室（推荐，默认）只允许 17 类：bed、chair、book、laptop、tv、potted plant、clock、vase、teddy bear、cup、bottle、bowl、cell phone、remote、keyboard、mouse、dining table；抑制 7 类：couch、toilet、microwave、oven、toaster、sink、refrigerator——抑制类像素不计票（unknown=suppressed_by_scene，即 not_in_bedroom_prior）。全部家居=24 类全部允许、无抑制。\n"
                + "• 卧室门控（按类）：床检测 score≥0.20、框外扩 8%；椅子≥0.25、外扩 6%；其余允许类≥0.30、4px+4%。仍要求同一关键帧存在同类别 YOLOv8n 检测且像素在框内；没检出→不标；床/椅优先排序；对象仍 ≥60 点、平均支持≥2。\n"
                + "• ⚠ 卧室先验不新增类别：home24 只有 COCO 24 类，没有 wardrobe（衣柜）、nightstand（床头柜）、lamp（台灯）、pillow（枕头）、blanket（被子）、curtain（窗帘）、mirror（镜子）、desk 专类——dining table 仅近似书桌。卧室常见能识别的只有 bed/chair/book/laptop/tv/potted plant/clock/vase/teddy bear/bottle/cup/bowl/cell phone/remote/keyboard/mouse；YOLO 没检出→不会标；小物体/遮挡可能漏；真实卧室精度/召回未测；3D 无 GT；非导航/安全。";
    }

    private void refreshUi() {
        if (btnGen == null) return;
        btnMap.setText(readableMapLine());
        btnMap.setEnabled(!busy && !maps.isEmpty());
        btnMapSwitch.setText("切换 " + (maps.isEmpty() ? 0 : (mapIdx + 1)) + "/" + maps.size() + " ›");
        btnMapSwitch.setEnabled(!busy && !maps.isEmpty());
        boolean home = !SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey);
        styleModelChip(btnModelHome, home, !busy);
        styleModelChip(btnModelWarehouse, !home, !busy);
        refreshInferChips();
        refreshSceneChips();
        limitsText.setText(buildLimitsText());

        if (busy) {
            step3Label.setVisibility(View.VISIBLE);
            btnGen.setVisibility(View.VISIBLE);
            btnGen.setEnabled(false);
            btnGen.setText(genPct >= 0 ? "生成中… " + genPct + "%" : "生成中…");
            resultCard.setVisibility(View.GONE);
            emptyCard.setVisibility(View.GONE);
        } else {
            boolean has = semanticMap != null;
            btnGen.setEnabled(!maps.isEmpty());
            if (has) {
                step3Label.setVisibility(View.GONE);
                btnGen.setVisibility(View.GONE);
                resultCard.setVisibility(View.VISIBLE);
                emptyCard.setVisibility(View.GONE);
            } else {
                step3Label.setVisibility(View.VISIBLE);
                btnGen.setVisibility(View.VISIBLE);
                btnGen.setText("生成语义地图");
                resultCard.setVisibility(View.GONE);
                emptyCard.setVisibility(View.VISIBLE);
            }
            btnRegen.setEnabled(true);
            btnDelete.setEnabled(has);
        }
        errorText.setText(lastError.isEmpty() ? "" : "上次生成失败：" + lastError);
        errorText.setVisibility(lastError.isEmpty() ? View.GONE : View.VISIBLE);
        highlightMode();
    }

    private void clearView() {
        semanticMap = null; vertices = null; classesArr = new JSONArray(); objectsArr = new JSONArray();
        if (mapView != null) mapView.setData(null, new JSONArray(), new JSONArray());
        if (legendBox != null) legendBox.removeAllViews();
        if (objBox != null) objBox.removeAllViews();
        if (summaryObjects != null) summaryObjects.setText("—");
        if (summaryCoverage != null) summaryCoverage.setText("");
        if (coverageText != null) coverageText.setText("");
        if (objTitle != null) objTitle.setText("物体列表");
        if (legendTitle != null) legendTitle.setText("类别");
        if (infoText != null) infoText.setText("点物体或语义点查看类别/置信度/支持帧。");
        if (emptyText != null) emptyText.setText("技术参数、unknown 原因与模型全名见「技术详情」；对象是聚类，无 3D GT，非导航依据。");
    }

    private void loadExisting() {
        if (semanticMap != null || vertices != null) clearView();
        try {
            JSONObject sm = WorldStore.loadSemanticMap(getApplicationContext(), worldId);
            if (sm == null) { clearView(); if (statusText != null) statusText.setText("就绪"); refreshUi(); return; }
            if (!sm.optString("schema", "").startsWith("xunjing.world.semantic_map")) { clearView(); if (statusText != null) statusText.setText("就绪"); refreshUi(); return; }
            semanticMap = sm;
            classesArr = sm.optJSONArray("classes"); if (classesArr == null) classesArr = new JSONArray();
            objectsArr = sm.optJSONArray("objects"); if (objectsArr == null) objectsArr = new JSONArray();
            vertices = SemanticMapEngine.loadVertices(getApplicationContext(), worldId);
            mapView.setData(vertices, classesArr, objectsArr);
            if (statusText != null) statusText.setText("已加载语义层 · 可查看物体");
            renderSemantic();
        } catch (Throwable t) { Log.w(TAG, "loadExisting: " + t); clearView(); if (statusText != null) statusText.setText("就绪"); }
        refreshUi();
    }

    private static String fmtCount(long n) { return String.format(Locale.US, "%,d", n); }

    /** v29: join a JSONArray of names for technical details (null-safe). */
    private static String joinNames(JSONArray a) {
        if (a == null || a.length() == 0) return "（无）";
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < a.length(); i++) {
            if (i > 0) b.append("、");
            b.append(a.optString(i, ""));
        }
        return b.toString();
    }

    /**
     * v29: display order for legend/technical details. `classes` stays in class-id order (the map view
     * indexes colors by class id); new results also carry classes_display (bedroom priority order).
     * Old results without it fall back to classes (id order).
     */
    private JSONArray orderedClasses() {
        try {
            if (semanticMap != null) {
                JSONArray d = semanticMap.optJSONArray("classes_display");
                if (d != null && d.length() > 0) return d;
            }
        } catch (Throwable ignored) {}
        return classesArr == null ? new JSONArray() : classesArr;
    }

    private void renderSemantic() {
        if (semanticMap == null) { clearView(); refreshUi(); return; }
        JSONObject model = semanticMap.optJSONObject("model");
        JSONObject cov = semanticMap.optJSONObject("coverage");
        JSONObject ev = semanticMap.optJSONObject("evidence");
        JSONObject par = semanticMap.optJSONObject("params");

        int candidates = cov == null ? 0 : cov.optInt("candidates", 0);
        int known = cov == null ? 0 : cov.optInt("known", 0);
        int unknown = cov == null ? 0 : cov.optInt("unknown", 0);
        double knownPct = cov == null ? 0 : cov.optDouble("known_pct", 0);
        if (knownPct == 0 && candidates > 0 && known > 0) knownPct = 100.0 * known / candidates;
        long durationMs = semanticMap.optLong("duration_ms", 0);

        // ---- big-number summary: "43 个物体" + "43,258 / 44,631 个 3D 点已标注（96.9%） · 4.99 秒" ----
        summaryObjects.setText(fmtCount(objectsArr.length()) + " 个物体");
        StringBuilder sum = new StringBuilder();
        sum.append(fmtCount(known)).append(" / ").append(fmtCount(candidates)).append(" 个 3D 点已标注（")
                .append(String.format(Locale.US, "%.1f%%", knownPct)).append("）");
        if (durationMs > 0) sum.append(" · ").append(String.format(Locale.US, "%.2f", Math.round(durationMs / 10.0) / 100.0)).append(" 秒");
        summaryCoverage.setText(sum.toString());

        // ---- compact class legend chips (2 per row; bedroom priority order from classes_display) ----
        legendBox.removeAllViews();
        LinearLayout row = null;
        int shown = 0, zero = 0;
        JSONArray dispClasses = orderedClasses();
        for (int i = 0; i < dispClasses.length(); i++) {
            JSONObject o = dispClasses.optJSONObject(i); if (o == null) continue;
            // v29 bedroom: suppressed classes are hidden from the legend (count 0; full list in 技术详情).
            if (o.optBoolean("hidden", false) || o.optBoolean("suppressed_by_scene", false)) { zero++; continue; }
            int cnt = o.optInt("count", 0);
            if (cnt <= 0) { zero++; continue; }
            int objCount = o.optInt("obj_count", 0);
            String colorHex = o.optString("color", "#8AA0B2");
            int color = parseColor(colorHex, getColor(R.color.studio_teal));
            String zh = o.optString("zh", o.optString("en", "类别" + i));
            String label = "● " + zh + " " + fmtCount(cnt) + (objCount > 0 ? " · " + objCount + "物" : "");
            TextView chip = MonoUi.text(this, label, 8.8f, color, Typeface.DEFAULT_BOLD);
            chip.setSingleLine(true);
            chip.setGravity(Gravity.CENTER_VERTICAL | Gravity.START);
            chip.setPadding(dp(7), dp(4), dp(7), dp(4));
            chip.setBackground(MonoUi.rounded(getColor(R.color.studio_chip), dp(12), dp(1), getColor(R.color.studio_border)));
            chip.setContentDescription("semantic_legend_" + o.optString("en", String.valueOf(i)) + "_" + cnt + "_pct" + o.optDouble("pct", 0) + "_obj" + objCount);
            if (row == null || row.getChildCount() >= 2) {
                row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL);
                MonoUi.addTop(this, legendBox, row, 4);
            }
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (row.getChildCount() > 0) lp.leftMargin = dp(5);
            row.addView(chip, lp);
            shown++;
        }
        if (shown == 0) {
            TextView none = MonoUi.text(this, "没有达到阈值的已知类别（见技术详情/unknown 原因）。", 9f, getColor(R.color.studio_dim), Typeface.DEFAULT);
            MonoUi.addTop(this, legendBox, none, 2);
        }

        // ---- object list (kept; wording simplified, data unchanged) ----
        objBox.removeAllViews();
        boolean bedObjOrder = false;
        try { JSONObject bp0 = semanticMap.optJSONObject("bedroom_prior"); bedObjOrder = bp0 != null && bp0.optBoolean("applied", false); } catch (Throwable ignored) {}
        objTitle.setText("物体列表 · " + objectsArr.length() + " 个" + (semanticMap.optBoolean("objects_truncated", false) ? "（已截断）" : "") + (bedObjOrder ? "（床/椅优先，其后按点数）" : "（按点数排序）"));
        int lim = Math.min(objectsArr.length(), 40);
        for (int j = 0; j < lim; j++) {
            JSONObject o = objectsArr.optJSONObject(j); if (o == null) continue;
            final int objIdx = j;
            TextView orow = MonoUi.text(this, "#" + (j + 1) + "  " + o.optString("class_zh", "") + " / " + o.optString("class_en", "") + "  ·  " + fmtCount(o.optInt("n_points", 0)) + " 点  ·  conf " + String.format(Locale.US, "%.2f", o.optDouble("confidence", 0)) + "  ·  支持 " + String.format(Locale.US, "%.1f", o.optDouble("support_views", 0)), 9.2f, getColor(R.color.studio_text), Typeface.DEFAULT);
            orow.setPadding(dp(8), dp(7), dp(8), dp(7)); orow.setClickable(true); orow.setBackground(MonoUi.rounded(getColor(R.color.studio_chip), dp(10), 0, 0));
            orow.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { selectObject(objIdx); } });
            MonoUi.addTop(this, objBox, orow, 4);
        }
        if (objectsArr.length() > lim) {
            TextView more = MonoUi.text(this, "仅列出前 " + lim + " 个（其余 " + (objectsArr.length() - lim) + " 个在同文件 semantic_map.json）", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
            MonoUi.addTop(this, objBox, more, 4);
        }
        if (objectsArr.length() == 0) {
            TextView no = MonoUi.text(this, "本次没有达到 min_object_points 的 thing 对象；可看语义点/unknown，或调低阈值（host 脚本参数）。", 9.2f, getColor(R.color.studio_dim), Typeface.DEFAULT);
            MonoUi.addTop(this, objBox, no, 4);
        }

        infoText.setText("点物体或语义点查看类别/置信度/支持帧。");
        emptyText.setText("技术参数、unknown 原因与模型全名见「技术详情」；对象是聚类，无 3D GT，非导航依据。");

        // ---- technical details folded by default (all v25 numbers/reasons/params/model kept) ----
        StringBuilder sb = new StringBuilder();
        sb.append("3D 语义地图 · ").append(ev == null ? 0 : ev.optInt("keyframes_used", 0)).append(" 关键帧 / ").append(ev == null ? 0 : ev.optInt("views", 0)).append(" 视角");
        if (ev != null) sb.append(" · 几何源 ").append(ev.optString("points_source", "?"));
        // v29 scene / bedroom prior details (honest 24-class limits; per-class gate thresholds).
        JSONObject bp = semanticMap.optJSONObject("bedroom_prior");
        String scMode = semanticMap.optString("scene_mode", "");
        if (bp != null) {
            sb.append("\n场景：").append(bp.optString("scene_label", scMode)).append("（scene_mode=").append(scMode)
                    .append(" · applied=").append(bp.optBoolean("applied", false)).append("）");
            if (bp.optBoolean("applied", false)) {
                JSONArray an = bp.optJSONArray("allowed_names"), sn = bp.optJSONArray("suppressed_names");
                sb.append("\n  允许类（").append(an == null ? 0 : an.length()).append("）：").append(joinNames(an));
                sb.append("\n  抑制类（").append(sn == null ? 0 : sn.length()).append("）：").append(joinNames(sn)).append(" → unknown suppressed_by_scene");
                sb.append("\n  门控阈值：床 ≥0.20/外扩8%；椅子 ≥0.25/6%；其余允许类 ≥0.30/4px+4%；仍要求同帧同类 YOLOv8n 检测；没检出→不标。对象仍≥60点/平均支持≥2；床/椅优先排序。");
                sb.append("\n  模型限制：").append(joinNames(bp.optJSONArray("missing_from_home24")));
                sb.append("\n  可识别仅：").append(joinNames(bp.optJSONArray("recognizable_only")));
            } else if (semanticMap.optBoolean("scene_applicable", false)) {
                sb.append("\n  全部家居：24 类全部允许、无场景抑制；门控 score≥0.30/4px+4%；仍可能误检/漏检；真实家居未测。");
            } else {
                sb.append("\n  warehouse7：不套卧室先验 / 不套家居 YOLO 门控（保持 v25）。");
            }
        } else {
            sb.append("\n场景：旧结果未记录 scene_mode/bedroom_prior；重新生成后按卧室（默认）或所选场景写入。");
        }
        // v27: requested vs actual 2D inference backend (and explicit fallback; never silent)
        JSONObject ib = semanticMap.optJSONObject("inference_backend");
        if (ib != null) {
            sb.append("\n推理后端：请求 ").append(ib.optString("requested_label", ib.optString("requested", "CPU")))
                    .append(" · 实际 ").append(ib.optString("actual_label", ib.optString("actual", "?")));
            JSONObject cnt = ib.optJSONObject("counts");
            if (cnt != null) {
                sb.append(" · 计数 ");
                boolean first = true;
                for (java.util.Iterator<String> it = cnt.keys(); it.hasNext(); ) {
                    String k = it.next();
                    if (!first) sb.append(" / ");
                    first = false;
                    sb.append(k).append("×").append(cnt.optInt(k, 0));
                }
            }
            if (ib.optBoolean("fallback", false)) {
                sb.append(" · ⚠ 已回退（").append(ib.optString("fallback_reason", "NNAPI 不可用/失败")).append("）");
            }
            String note = ib.optString("note", "");
            if (!note.isEmpty()) sb.append("\n").append(note);
        } else {
            sb.append("\n推理后端：旧结果未记录（旧版本仅 OpenCV CPU）；重新生成后显示请求/实际后端。");
        }
        sb.append("\n候选 3D 点 ").append(fmtCount(candidates))
                .append(" · known ").append(fmtCount(known)).append("（").append(String.format(Locale.US, "%.1f%%", knownPct)).append("）")
                .append(" · unknown ").append(fmtCount(unknown)).append("（").append(cov == null ? "0" : String.format(Locale.US, "%.1f%%", cov.optDouble("unknown_pct", 0))).append("）")
                .append(" · 对象 ").append(objectsArr.length()).append(" · 对象点 ").append(cov == null ? 0 : cov.optInt("object_points", 0));
        if (cov != null && cov.optJSONObject("unknown_reasons") != null) {
            JSONObject rr = cov.optJSONObject("unknown_reasons");
            sb.append("\nunknown 原因：无投影 ").append(rr.optInt("no_projection", 0)).append(" · 遮挡/z-buffer ").append(rr.optInt("occluded_or_zbuffer", 0))
                    .append(" · 背景/低conf ").append(rr.optInt("background_or_low_conf", 0)).append(" · 票不足 ").append(rr.optInt("insufficient_votes", 0))
                    .append(" · 票一致低 ").append(rr.optInt("low_consistency", 0))
                    .append(" · 检测门控拒绝 ").append(rr.optInt("rejected_by_detection", 0))
                    .append(" · 场景抑制 ").append(rr.optInt("suppressed_by_scene", 0)).append("（suppressed_by_scene/not_in_bedroom_prior）");
        }
        if (par != null) sb.append("\n参数：minVotes ").append(par.optInt("min_votes", 0)).append(" · minConf ").append(par.optDouble("min_conf_per_view", 0)).append(" · minShare ").append(par.optDouble("min_vote_share", 0)).append(" · minObjPoints ").append(par.optInt("min_object_points", 0)).append(" · minObjMeanSupport ").append(par.optDouble("min_object_mean_support", 0)).append(" · voxel ").append(par.optDouble("cluster_voxel", 0)).append("（模型单位）· z-buffer ").append(par.optInt("z_visibility_rel_tol", 0) == 0 ? "" : "320x240/3x3").append(" · zrel ").append(par.optDouble("z_visibility_rel_tol", 0));
        if (durationMs > 0) sb.append("\n生成耗时 ").append(durationMs).append(" ms");
        sb.append("\n").append(semanticMap.optString("generated_iso", ""));
        if (model != null) {
            sb.append("\n模型全名：").append(model.optString("name", "")).append(" · id=").append(model.optString("id", "")).append(" · key=").append(model.optString("key", "")).append(" · 域=").append(model.optString("domain", ""));
            if (model.has("miou_target")) sb.append(" · mIoU ").append(model.optDouble("miou_target", 0)).append(" / acc ").append(model.optDouble("pixel_accuracy", 0));
        }
        if (ev != null && ev.optJSONObject("two_d") != null) {
            JSONObject td = ev.optJSONObject("two_d");
            sb.append("\n2D 分割（AVD）：").append(td.optInt("frames", 0)).append(" 帧 · 平均 ").append(td.optDouble("mean_total_ms", 0)).append(" ms · mean_conf ").append(td.optDouble("mean_conf", 0));
        }
        JSONObject dg = semanticMap.optJSONObject("detection_gate");
        if (dg != null) {
            sb.append("\n检测门控：适用 ").append(dg.optBoolean("applicable", false) ? "是" : "否")
                    .append(" · 启用 ").append(dg.optBoolean("enabled", false) ? "是" : "否")
                    .append(" · 门控帧 ").append(dg.optInt("frames", 0))
                    .append(" · 检测 ").append(dg.optInt("detections_total", 0)).append("（raw ").append(dg.optInt("raw_detections_total", 0)).append("）")
                    .append(" · 零检测帧 ").append(dg.optInt("frames_with_zero_det", 0))
                    .append(" · 拒绝像素票 ").append(dg.optInt("pixels_rejected", 0))
                    .append(" · det ").append(dg.optDouble("det_ms", 0)).append(" ms")
                    .append(" · 回退 ").append(dg.optBoolean("fallback", false) ? "是" : "否");
            if (!dg.optString("reason", "").isEmpty()) sb.append("（").append(dg.optString("reason", "")).append("）");
            sb.append("\n  模型：").append(dg.optString("model", "")).append(" · 默认 score≥").append(dg.optDouble("min_score", 0))
                    .append(" · 默认框外扩 ").append(dg.optInt("expand_px", 0)).append("px+").append(dg.optDouble("expand_frac", 0))
                    .append(" · 场景 ").append(dg.optString("scene_mode", ""))
                    .append(" · 抑制类检测忽略 ").append(dg.optInt("suppressed_detections_ignored", 0))
                    .append(" · 抑制2D像素 ").append(dg.optInt("suppressed_pixels_2d", 0))
                    .append(" · 场景抑制票 ").append(dg.optInt("suppressed_by_scene_votes", 0));
            if (dg.optJSONObject("min_score_by_class") != null && dg.optJSONObject("min_score_by_class").length() > 0) {
                sb.append("\n  按类阈值：").append(dg.optJSONObject("min_score_by_class").toString());
                sb.append("\n  按类外扩：").append(dg.optJSONObject("expand_by_class").toString());
            }
            JSONArray csn = dg.optJSONArray("classes_seen_names");
            if (csn != null) sb.append(" · 检出类 ").append(csn.toString());
            sb.append("\n  ").append(dg.optString("note", ""));
        }
        JSONObject of = semanticMap.optJSONObject("object_filtering");
        if (of != null) {
            sb.append("\n对象过滤：minPoints ").append(of.optInt("min_points", 0)).append(" · minMeanSupport ").append(of.optDouble("min_mean_support", 0))
                    .append(" · 小分量拒绝 ").append(of.optInt("rejected_small_components", 0)).append(" · 低支持拒绝 ").append(of.optInt("rejected_low_support_components", 0));
        }
        sb.append("\n3D 点：").append(vertices == null ? "（未找到 semantic_vertices.bin）" : (fmtCount(vertices.n) + " 个（semantic_vertices.bin）"));
        sb.append("\n类别明细（点数 · 占比 · 对象数）：");
        int zeroCls = 0;
        JSONArray dispDetail = orderedClasses();
        for (int i = 0; i < dispDetail.length(); i++) {
            JSONObject o = dispDetail.optJSONObject(i); if (o == null) continue;
            int cnt = o.optInt("count", 0);
            if (cnt <= 0) { zeroCls++; continue; }
            sb.append("\n  · ").append(o.optString("zh", "")).append(" / ").append(o.optString("en", "")).append(" · ").append(fmtCount(cnt)).append(" 点 · ").append(String.format(Locale.US, "%.2f%%", o.optDouble("pct", 0))).append(" · 对象 ").append(o.optInt("obj_count", 0)).append(" · ").append(o.optString("kind", "thing"));
        }
        if (zeroCls > 0) sb.append("\n  · 其余 ").append(zeroCls).append(" 个类别为 0 点（完整标签见模型 labels）");
        sb.append("\n对象 = 同类 3D 体素连通聚类（thing），不是人工标注实例；无 3D GT 精度评估；background/unknown 不是空/可通行，非导航/安全依据。");
        if (semanticMap.optJSONArray("not_claimed") != null && semanticMap.optJSONArray("not_claimed").length() > 0) {
            sb.append("\nnot_claimed: ").append(semanticMap.optJSONArray("not_claimed").toString());
        }
        coverageText.setText(sb.toString());
    }

    private int parseColor(String s, int fallback) { try { return Color.parseColor(s); } catch (Throwable t) { return fallback; } }

    /** v27: short backend suffix for the status line; explicitly says when a fallback happened. */
    private String backendStatusShort(JSONObject sm) {
        try {
            JSONObject ib = sm == null ? null : sm.optJSONObject("inference_backend");
            if (ib == null) return "";
            String actual = ib.optString("actual_label", ib.optString("actual", ""));
            if (ib.optBoolean("fallback", false)) {
                return " · 推理 " + actual + "（请求 " + ib.optString("requested_label", ib.optString("requested", "")) + "，已自动回退）";
            }
            return " · 推理 " + actual;
        } catch (Throwable t) { return ""; }
    }

    private void selectObject(int idx) {
        if (idx < 0 || idx >= objectsArr.length()) return;
        mapView.setMode(SemanticMapView.MODE_OBJECTS); highlightMode();
        mapView.setSelectedObject(idx);
        showObjectInfo(idx);
    }

    private void showObjectInfo(int idx) {
        JSONObject o = objectsArr.optJSONObject(idx); if (o == null) return;
        StringBuilder b = new StringBuilder();
        b.append("对象 #").append(idx + 1).append(" · ").append(o.optString("class_zh", "")).append(" / ").append(o.optString("class_en", ""))
         .append("  [").append(o.optString("instance_id", "")).append("]\n")
         .append("点数 ").append(o.optInt("n_points", 0)).append(" · 置信度(票一致) ").append(String.format(Locale.US, "%.3f", o.optDouble("confidence", 0)))
         .append(" · 平均支持 ").append(String.format(Locale.US, "%.1f", o.optDouble("support_views", 0))).append(" 视角\n")
         .append("centroid ").append(fmt(o.optJSONArray("centroid"))).append("\nbbox ").append(fmt(o.optJSONArray("bbox_min"))).append(" → ").append(fmt(o.optJSONArray("bbox_max"))).append("\n")
         .append("source frames ").append(fmtInt(o.optJSONArray("source_frame_ids"))).append("\n")
         .append("同类 3D 体素连通聚类，非人工标注实例；坐标单位=模型单位（Isaac 米；单目为相对单位）；无 3D GT 精度评估。");
        infoText.setText(b.toString());
        AppLog.event("SEMANTIC", "pick object=" + (idx + 1) + " class=" + o.optString("class_en", ""));
    }

    private String fmt(JSONArray a) {
        if (a == null) return "—";
        StringBuilder b = new StringBuilder("["); for (int i = 0; i < a.length(); i++) { if (i > 0) b.append(", "); b.append(String.format(Locale.US, "%.3f", a.optDouble(i))); } return b.append("]").toString();
    }
    private String fmtInt(JSONArray a) {
        if (a == null || a.length() == 0) return "—";
        StringBuilder b = new StringBuilder(); for (int i = 0; i < a.length() && i < 12; i++) { if (i > 0) b.append(","); b.append(a.optInt(i)); } return b.toString();
    }

    @Override public void onPick(int objectIndex, int pointIndex) {
        if (objectIndex >= 0 && objectIndex < objectsArr.length()) { showObjectInfo(objectIndex); return; }
        if (vertices == null || pointIndex < 0 || pointIndex >= vertices.n) return;
        int c = vertices.cls[pointIndex] & 255; int f = vertices.flags[pointIndex] & 255;
        StringBuilder b = new StringBuilder();
        if (f == 0 || c == 255) b.append("语义点 #").append(pointIndex).append(" · 未知（unknown）\n票不足/遮挡/背景/低一致；unknown 不是空/可通行。\n");
        else {
            JSONObject cl = classesArr.optJSONObject(c);
            String en = cl == null ? ("class" + c) : cl.optString("en", "class" + c), zh = cl == null ? "" : cl.optString("zh", "");
            b.append("语义点 #").append(pointIndex).append(" · ").append(zh).append(" / ").append(en).append("  (class ").append(c).append(")\n")
             .append("置信度(票一致) ").append(String.format(Locale.US, "%.2f", vertices.conf[pointIndex])).append(" · 支持视角 ").append(vertices.support[pointIndex] & 255)
             .append(" · ").append(f == 2 ? "属于语义对象 #" + (vertices.obj[pointIndex] & 0xffff) : "known 但未成对象").append("\n");
        }
        b.append("坐标：").append(String.format(Locale.US, "%.3f, %.3f, %.3f", vertices.x[pointIndex], vertices.y[pointIndex], vertices.z[pointIndex])).append("（模型单位）\n")
         .append("支持帧 mask 0x").append(Long.toHexString(vertices.mask[pointIndex])).append(" · 3D 多视投影+z-buffer；无 3D GT。");
        infoText.setText(b.toString());
    }

    @Override protected void onResume() {
        super.onResume();
        if (!busy) {
            sceneMode = SemanticMapEngine.getScene(getApplicationContext());
            loadExisting();
        }
    }

    // =====================================================================================
    // Generate / delete
    // =====================================================================================
    private void startGenerate() {
        if (busy) return;
        if (maps.isEmpty()) { toast("没有已保存地图；请先采集建图/保存"); return; }
        final String mapId = currentMapId(); final String model = modelKey; final String wid = worldId;
        final int inferBackend = InferenceBackend.get(getApplicationContext());
        final String scene = SemanticMapEngine.MODEL_HOME.equals(model) ? sceneMode : SemanticMapEngine.SCENE_ALL;
        busy = true; genPct = 0; lastError = "";
        refreshUi();
        infoText.setText("生成中…"); AppLog.event("SEMANTIC", "start map=" + mapId + " world=" + wid + " model=" + model + " backend=" + InferenceBackend.key(inferBackend) + " scene=" + scene);
        statusText.setText("准备…");
        new Thread(new Runnable() { @Override public void run() {
            final SemanticMapEngine.Result r = SemanticMapEngine.generate(getApplicationContext(), mapId, wid, model, new SemanticMapEngine.Progress() {
                @Override public void onProgress(final String stage, final int done, final int total) {
                    if (destroyed) return;
                    runOnUiThread(new Runnable() { @Override public void run() {
                        if (destroyed) return;
                        int pct = total > 0 ? Math.max(0, Math.min(100, Math.round(done * 100f / total))) : -1;
                        genPct = pct;
                        if (btnGen != null) btnGen.setText(pct >= 0 ? "生成中… " + pct + "%" : "生成中…");
                        statusText.setText(stage + (total > 0 ? "  (" + done + "/" + total + ")" : ""));
                    } });
                }
            }, inferBackend, scene);
            if (destroyed) return;
            runOnUiThread(new Runnable() { @Override public void run() {
                busy = false; genPct = -1;
                if (r.ok) {
                    worldId = r.worldId; semanticMap = r.semanticMap;
                    if (semanticMap == null) semanticMap = WorldStore.loadSemanticMap(getApplicationContext(), worldId);
                    if (semanticMap != null) {
                        classesArr = semanticMap.optJSONArray("classes");
                        objectsArr = semanticMap.optJSONArray("objects");
                        if (classesArr == null) classesArr = new JSONArray(); if (objectsArr == null) objectsArr = new JSONArray();
                        vertices = SemanticMapEngine.loadVertices(getApplicationContext(), worldId);
                        mapView.setData(vertices, classesArr, objectsArr);
                        lastError = "";
                        statusText.setText("完成 · 已写入 semantic_map.json + semantic_vertices.bin" + backendStatusShort(semanticMap));
                        renderSemantic(); refreshUi();
                        AppLog.event("SEMANTIC", "ui done world=" + worldId + " known=" + r.known + " unknown=" + r.unknown + " objects=" + r.objects);
                    } else {
                        lastError = "语义结果读取失败（semantic_map.json 为空）";
                        statusText.setText("失败：" + lastError); refreshUi();
                    }
                } else {
                    lastError = r.error == null ? "未知错误" : r.error;
                    statusText.setText("失败：" + lastError);
                    refreshUi();
                    try { new AlertDialog.Builder(SemanticMapActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("生成语义地图失败").setMessage(lastError + "\n\n没有修改旧语义层/地图。").setPositiveButton("关闭", null).show(); } catch (Throwable ignored) {}
                    AppLog.event("SEMANTIC", "ui fail " + lastError);
                }
            } });
        } }, "semantic-map").start();
    }

    private void confirmDelete() {
        if (busy) return;
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("删除 3D 语义层？")
                .setMessage("将删除 worlds/" + worldId + "/semantic_map.json 和 semantic_vertices.bin；旧 2D semantics、几何层、地图/关键帧不受影响。可重新生成。")
                .setNegativeButton("取消", null)
                .setPositiveButton("删除", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) {
                    boolean ok = WorldStore.deleteSemanticMap(getApplicationContext(), worldId);
                    AppLog.event("SEMANTIC", "delete world=" + worldId + " ok=" + ok);
                    if (ok) lastError = "";
                    clearView(); refreshUi();
                    statusText.setText(ok ? "已删除语义层（几何/关键帧/旧 semantics 未动）" : "删除失败/无世界");
                    if (ok) toast("语义层已删除");
                } }).show();
    }

    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {} }

    @Override protected void onDestroy() { destroyed = true; super.onDestroy(); }
}
