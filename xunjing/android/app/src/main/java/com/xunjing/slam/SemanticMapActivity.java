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
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * v25 standalone 3D semantic map page.
 *
 * Extras: {@link #EXTRA_MAP_ID} ("map_id", empty = newest map with keyframes),
 *         {@link #EXTRA_WORLD_ID} ("world_id", optional).
 *
 * Shows: model/domain/mIoU warning, candidate/known/unknown coverage, 2D top-down semantic
 * points + object boxes (new SemanticMapView), class legend, object list with tap info,
 * generate/re-generate/delete. Input is a SAVED map; this is NOT a 2D segmentation demo:
 * each 3D point was projected into keyframes with z-buffer visibility and multi-view votes.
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

    private TextView bannerTitle, bannerText, statusText, coverageText, infoText, legendTitle, objTitle, emptyText;
    private Button btnMap, btnModel, btnGen, btnDelete, btnRefresh, btnModePts, btnModeObj, btnModeGeo;
    private SemanticMapView mapView;
    private LinearLayout legendBox, objBox;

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
        if (maps.isEmpty()) { mapIdx = 0; worldId = ""; refreshUi(); loadExisting(); return; }
        mapIdx = Math.max(0, Math.min(maps.size() - 1, idx));
        String id = currentMapId(); String name = maps.get(mapIdx).name == null ? id : maps.get(mapIdx).name;
        String low = (id + " " + name).toLowerCase(Locale.US);
        modelKey = (low.contains("isaac") || low.contains("warehouse") || low.contains("semfb") || low.contains("仓库")) ? SemanticMapEngine.MODEL_WAREHOUSE : SemanticMapEngine.MODEL_HOME;
        worldId = "";
        try { worldId = SemanticMapEngine.findWorldForMap(getApplicationContext(), id); } catch (Throwable ignored) {}
        if (worldId.isEmpty()) worldId = id;
        refreshUi();
        if (reload) loadExisting(); else loadExisting();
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

        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(back);
        TextView title = MonoUi.title(this, "语义地图 · 3D 多视提升", 18, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = dp(8);
        top.addView(title, tlp);
        btnRefresh = MonoUi.small(this, "刷新");
        btnRefresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!busy) { rebuildMapList(currentMapId()); selectMap(mapIdx, true); toast("已刷新"); } } });
        top.addView(btnRefresh);
        c.addView(top);

        TextView tag = MonoUi.text(this, "几何 World + 每 3D 点的语义状态/证据/对象 · 先 2D 分割→投影→z-buffer 可见性→多视概率投票", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        tag.setLineSpacing(dp(1), 1.12f); MonoUi.addTop(this, c, tag, 7);

        // ---- prominent model/domain warning ----
        LinearLayout banner = new LinearLayout(this); banner.setOrientation(LinearLayout.VERTICAL);
        banner.setPadding(dp(12), dp(10), dp(12), dp(10));
        banner.setBackground(MonoUi.rounded(getColor(R.color.studio_amber_soft), dp(16), dp(1), getColor(R.color.studio_amber)));
        bannerTitle = MonoUi.bold(this, "", 11.5f, getColor(R.color.studio_amber)); banner.addView(bannerTitle);
        bannerText = MonoUi.text(this, "", 9.5f, getColor(R.color.studio_text), Typeface.DEFAULT); bannerText.setLineSpacing(dp(1), 1.15f);
        MonoUi.addTop(this, banner, bannerText, 3);
        MonoUi.addTop(this, c, banner, 9);

        // ---- controls ----
        LinearLayout ctl = MonoUi.card(this);
        btnMap = MonoUi.small(this, "地图"); btnMap.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (busy || maps.isEmpty()) return; selectMap((mapIdx + 1) % maps.size(), true);
        } });
        btnModel = MonoUi.small(this, "模型"); btnModel.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (busy) return; modelKey = SemanticMapEngine.MODEL_HOME.equals(modelKey) ? SemanticMapEngine.MODEL_WAREHOUSE : SemanticMapEngine.MODEL_HOME; refreshUi();
        } });
        MonoUi.addTop(this, ctl, btnMap, 2);
        MonoUi.addTop(this, ctl, btnModel, 4);
        LinearLayout grow = new LinearLayout(this); grow.setOrientation(LinearLayout.HORIZONTAL);
        btnGen = MonoUi.pill(this, "生成语义地图", true); btnGen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startGenerate(); } });
        btnDelete = MonoUi.danger(this, "删除语义层"); btnDelete.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmDelete(); } });
        LinearLayout.LayoutParams g1 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.7f); grow.addView(btnGen, g1);
        LinearLayout.LayoutParams g2 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); g2.leftMargin = dp(6); grow.addView(btnDelete, g2);
        MonoUi.addTop(this, ctl, grow, 8);
        statusText = MonoUi.text(this, "就绪", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT); statusText.setLineSpacing(dp(1), 1.14f);
        MonoUi.addTop(this, ctl, statusText, 5);
        MonoUi.addTop(this, c, ctl, 8);

        // ---- coverage + view ----
        LinearLayout vc = MonoUi.card(this);
        coverageText = MonoUi.text(this, "尚未生成语义地图", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        coverageText.setLineSpacing(dp(1), 1.15f); vc.addView(coverageText);
        LinearLayout modes = new LinearLayout(this); modes.setOrientation(LinearLayout.HORIZONTAL);
        btnModePts = MonoUi.small(this, "● 语义点"); btnModeObj = MonoUi.small(this, "对象框"); btnModeGeo = MonoUi.small(this, "原几何");
        btnModePts.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_POINTS); highlightMode(); } });
        btnModeObj.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_OBJECTS); highlightMode(); } });
        btnModeGeo.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mapView.setMode(SemanticMapView.MODE_GEOMETRY); highlightMode(); } });
        addFlex(modes, btnModePts, 1f); addFlex(modes, btnModeObj, 1f); addFlex(modes, btnModeGeo, 1f);
        MonoUi.addTop(this, vc, modes, 8);
        mapView = new SemanticMapView(this); mapView.setOnPick(this);
        LinearLayout.LayoutParams vlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(370)); vlp.topMargin = dp(8);
        vc.addView(mapView, vlp);
        infoText = MonoUi.text(this, "点选语义对象或语义点查看类别/置信度/支持帧/坐标。对象=同类 3D 体素连通聚类，不是人工标注实例。", 9.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        infoText.setLineSpacing(dp(1), 1.15f); MonoUi.addTop(this, vc, infoText, 6);
        emptyText = MonoUi.text(this, "", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT); emptyText.setLineSpacing(dp(1), 1.15f);
        MonoUi.addTop(this, vc, emptyText, 4);
        MonoUi.addTop(this, c, vc, 8);

        // ---- legend ----
        LinearLayout lg = MonoUi.card(this);
        legendTitle = MonoUi.bold(this, "类别 / 3D 点数占比（unknown 明确列出）", 11, getColor(R.color.studio_teal)); lg.addView(legendTitle);
        legendBox = new LinearLayout(this); legendBox.setOrientation(LinearLayout.VERTICAL); MonoUi.addTop(this, lg, legendBox, 5);
        MonoUi.addTop(this, c, lg, 8);

        // ---- objects ----
        LinearLayout oc = MonoUi.card(this);
        objTitle = MonoUi.bold(this, "语义对象（同类 3D 连通体，按点数排序）", 11, getColor(R.color.studio_teal)); oc.addView(objTitle);
        objBox = new LinearLayout(this); objBox.setOrientation(LinearLayout.VERTICAL); MonoUi.addTop(this, oc, objBox, 4);
        MonoUi.addTop(this, c, oc, 8);

        TextView notes = MonoUi.text(this,
                "读法 / 边界：\n• 本页是 3D 语义层（semantic_map.json + semantic_vertices.bin），不是 2D 分割截图；旧 semantics(2D对象) 保留且不混用。\n"
                + "• 2D 模型只在关键帧推理；3D 点依赖投影+z-buffer+多视票；遮挡/无视角/票不足→unknown；background/unknown 不是空，不可当可通行。\n"
                + "• home24 是实验/中低（2D mIoU 0.1623，仅 COCO 家庭图）；warehouse7 仅 Isaac 合成域；3D 语义层没有 GT 精度评估。\n"
                + "• 不是导航/安全/障碍判定依据；不是实时语义 SLAM；不是完整实例标注。",
                9f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        notes.setLineSpacing(dp(1), 1.15f); MonoUi.addTop(this, c, notes, 10);
        return sv;
    }

    private void addFlex(LinearLayout row, View v, float w) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, w);
        if (row.getChildCount() > 0) lp.leftMargin = dp(5);
        row.addView(v, lp);
    }

    private void highlightMode() {
        int m = mapView.getMode();
        btnModePts.setText((m == SemanticMapView.MODE_POINTS ? "● " : "") + "语义点");
        btnModeObj.setText((m == SemanticMapView.MODE_OBJECTS ? "● " : "") + "对象框");
        btnModeGeo.setText((m == SemanticMapView.MODE_GEOMETRY ? "● " : "") + "原几何");
    }

    // =====================================================================================
    // State / rendering
    // =====================================================================================
    private void refreshUi() {
        if (btnMap == null) return;
        String mid = currentMapId();
        String mname = maps.isEmpty() ? "（无已保存地图）" : (TextUtils.isEmpty(maps.get(mapIdx).name) ? mid : maps.get(mapIdx).name);
        btnMap.setText("地图：" + (mname.length() > 20 ? mname.substring(0, 20) + "…" : mname) + " · " + mid + "（点击切换 " + (mapIdx + 1) + "/" + maps.size() + "）");
        SemanticMapEngine.ModelSpec ms = SemanticMapEngine.modelSpec(getApplicationContext(), modelKey);
        String mlabel = SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey) ? "warehouse7 合成域（UNet 7类）" : "home24 实验（DeepLab 25类含bg）";
        btnModel.setText("模型：" + mlabel + "（点击切换）");
        if (SemanticMapEngine.MODEL_WAREHOUSE.equals(modelKey)) {
            bannerTitle.setText("⚠ 仅 Isaac 合成域 · 真实仓库/家庭未验证");
            bannerText.setText("warehouse7：host held-out Isaac 合成仓库 mIoU 0.9372 / pixel acc 97.86% —— 仅合成域；不是真实域精度，3D 语义层无 GT 评估。\n模型：" + ms.name + " · 7 类（floor/wall/ceiling/shelf/pallet/carton/other）");
        } else {
            bannerTitle.setText("⚠ 实验 · 中低 mIoU 0.1623 · 仅 2D COCO 家庭图");
            bannerText.setText("home24：host 2D test mIoU_target24 0.1623 / all25 0.1835 / pixel acc 0.6871（真实 COCO val2017 家庭 24 类子集，实验/中低精度）。不是高精度，3D 语义层无 GT 评估；仓库/户外/其他域不适用。\n模型：" + ms.name + " · 24 类 + background(24)");
        }
        btnGen.setText(busy ? "生成中…" : (semanticMap != null ? "重新生成语义地图" : "生成语义地图"));
        btnGen.setEnabled(!busy && !maps.isEmpty());
        btnDelete.setEnabled(!busy && semanticMap != null);
        btnModel.setEnabled(!busy);
        btnMap.setEnabled(!busy && maps.size() > 0);
        highlightMode();
    }

    private void clearView() {
        semanticMap = null; vertices = null; classesArr = new JSONArray(); objectsArr = new JSONArray();
        if (mapView != null) mapView.setData(null, new JSONArray(), new JSONArray());
        if (legendBox != null) legendBox.removeAllViews();
        if (objBox != null) objBox.removeAllViews();
        if (coverageText != null) coverageText.setText("尚未生成 3D 语义地图。\n选择地图/模型 → 生成；输出写入 worlds/" + worldId + "/semantic_map.json + semantic_vertices.bin");
        if (objTitle != null) objTitle.setText("语义对象（同类 3D 连通体，按点数排序）");
        if (legendTitle != null) legendTitle.setText("类别 / 3D 点数占比（unknown 明确列出）");
        if (infoText != null) infoText.setText("点选语义对象或语义点查看类别/置信度/支持帧/坐标。对象=同类 3D 体素连通聚类，不是人工标注实例。");
        if (emptyText != null) emptyText.setText("还没有语义层。点「生成语义地图」开始：2D 分割逐关键帧 → 3D 投影+z-buffer → 多视投票 → 连通对象。");
    }

    private void loadExisting() {
        if (semanticMap != null || vertices != null) clearView();
        try {
            JSONObject sm = WorldStore.loadSemanticMap(getApplicationContext(), worldId);
            if (sm == null) { clearView(); refreshUi(); return; }
            if (!sm.optString("schema", "").startsWith("xunjing.world.semantic_map")) { clearView(); refreshUi(); return; }
            semanticMap = sm;
            classesArr = sm.optJSONArray("classes"); if (classesArr == null) classesArr = new JSONArray();
            objectsArr = sm.optJSONArray("objects"); if (objectsArr == null) objectsArr = new JSONArray();
            vertices = SemanticMapEngine.loadVertices(getApplicationContext(), worldId);
            mapView.setData(vertices, classesArr, objectsArr);
            renderSemantic();
        } catch (Throwable t) { Log.w(TAG, "loadExisting: " + t); clearView(); }
        refreshUi();
    }

    private void renderSemantic() {
        if (semanticMap == null) { clearView(); refreshUi(); return; }
        JSONObject model = semanticMap.optJSONObject("model"); JSONObject cov = semanticMap.optJSONObject("coverage"); JSONObject ev = semanticMap.optJSONObject("evidence"); JSONObject par = semanticMap.optJSONObject("params");
        StringBuilder sb = new StringBuilder();
        sb.append("3D 语义地图 · ").append(ev == null ? 0 : ev.optInt("keyframes_used", 0)).append(" 关键帧 / ").append(ev == null ? 0 : ev.optInt("views", 0)).append(" 视角");
        if (ev != null) sb.append(" · 几何源 ").append(ev.optString("points_source", "?"));
        sb.append("\n候选 3D 点 ").append(cov == null ? 0 : cov.optInt("candidates", 0))
          .append(" · known ").append(cov == null ? 0 : cov.optInt("known", 0)).append("（").append(cov == null ? "0" : String.format(Locale.US, "%.1f%%", cov.optDouble("known_pct", 0))).append("）")
          .append(" · unknown ").append(cov == null ? 0 : cov.optInt("unknown", 0)).append("（").append(cov == null ? "0" : String.format(Locale.US, "%.1f%%", cov.optDouble("unknown_pct", 0))).append("）")
          .append(" · 对象 ").append(objectsArr.length()).append(" · 对象点 ").append(cov == null ? 0 : cov.optInt("object_points", 0));
        if (cov != null && cov.optJSONObject("unknown_reasons") != null) {
            JSONObject rr = cov.optJSONObject("unknown_reasons");
            sb.append("\nunknown 原因：无投影 ").append(rr.optInt("no_projection", 0)).append(" · 遮挡/z-buffer ").append(rr.optInt("occluded_or_zbuffer", 0))
              .append(" · 背景/低conf ").append(rr.optInt("background_or_low_conf", 0)).append(" · 票不足 ").append(rr.optInt("insufficient_votes", 0))
              .append(" · 票一致低 ").append(rr.optInt("low_consistency", 0));
        }
        if (par != null) sb.append("\n参数：minVotes ").append(par.optInt("min_votes", 0)).append(" · minConf ").append(par.optDouble("min_conf_per_view", 0)).append(" · minShare ").append(par.optDouble("min_vote_share", 0)).append(" · voxel ").append(par.optDouble("cluster_voxel", 0)).append("（模型单位）· z-buffer ").append(par.optInt("z_visibility_rel_tol", 0) == 0 ? "" : "320x240/3x3").append(" · zrel ").append(par.optDouble("z_visibility_rel_tol", 0));
        if (semanticMap.optLong("duration_ms", 0) > 0) sb.append("\n生成耗时 ").append(semanticMap.optLong("duration_ms", 0)).append(" ms");
        sb.append("\n").append(semanticMap.optString("generated_iso", ""));
        coverageText.setText(sb.toString());

        // legend
        legendBox.removeAllViews();
        int shown = 0, zero = 0;
        for (int i = 0; i < classesArr.length(); i++) {
            JSONObject o = classesArr.optJSONObject(i); if (o == null) continue;
            int cnt = o.optInt("count", 0);
            String kind = o.optString("kind", "thing");
            boolean bg = "background".equals(kind);
            if (cnt <= 0 && !bg && SemanticMapEngine.MODEL_HOME.equals(modelKey)) { zero++; continue; }
            if (cnt <= 0 && !bg && shown > 0) { zero++; continue; }
            TextView row = MonoUi.text(this, "● " + o.optString("zh", "") + "  " + o.optString("en", "") + "  ·  " + cnt + " 点  " + String.format(Locale.US, "%.2f%%", o.optDouble("pct", 0)) + (o.optInt("obj_count", 0) > 0 ? "  · 对象 " + o.optInt("obj_count", 0) : "") + (bg ? "  （未标注/墙地/未知，不是空）" : ""), 9.5f, parseColor(o.optString("color", ""), getColor(R.color.studio_text)), Typeface.DEFAULT);
            MonoUi.addTop(this, legendBox, row, 3); shown++;
        }
        if (zero > 0) { TextView z = MonoUi.text(this, "其余 " + zero + " 个类别为 0 点（完整标签见模型 labels）", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT); MonoUi.addTop(this, legendBox, z, 3); }

        // objects list
        objBox.removeAllViews();
        objTitle.setText("语义对象（同类 3D 连通体，按点数排序） · " + objectsArr.length() + " 个" + (semanticMap.optBoolean("objects_truncated", false) ? "（已截断）" : ""));
        int lim = Math.min(objectsArr.length(), 40);
        for (int j = 0; j < lim; j++) {
            JSONObject o = objectsArr.optJSONObject(j); if (o == null) continue;
            final int objIdx = j;
            TextView row = MonoUi.text(this, "#" + (j + 1) + "  " + o.optString("class_zh", "") + " / " + o.optString("class_en", "") + "  ·  " + o.optInt("n_points", 0) + " 点  ·  conf " + String.format(Locale.US, "%.2f", o.optDouble("confidence", 0)) + "  ·  " + String.format(Locale.US, "%.0f", o.optDouble("support_views", 0)) + " 视角", 9.5f, parseColor(o.optString("color", ""), getColor(R.color.studio_text)), Typeface.DEFAULT);
            row.setPadding(dp(2), dp(6), dp(2), dp(6)); row.setClickable(true); row.setBackground(MonoUi.rounded(getColor(R.color.studio_chip), dp(10), 0, 0));
            row.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { selectObject(objIdx); } });
            MonoUi.addTop(this, objBox, row, 4);
        }
        if (objectsArr.length() > lim) { TextView more = MonoUi.text(this, "仅列出前 " + lim + " 个（其余 " + (objectsArr.length() - lim) + " 个在同文件 semantic_map.json）", 8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT); MonoUi.addTop(this, objBox, more, 4); }
        if (objectsArr.length() == 0) { TextView none = MonoUi.text(this, "本次没有达到 min_object_points 的 thing 对象；可看语义点/unknown，或调低阈值（host 脚本参数）。", 9.2f, getColor(R.color.studio_dim), Typeface.DEFAULT); MonoUi.addTop(this, objBox, none, 4); }
        emptyText.setText("模型域/指标/参数/unknown 均写入 semantic_map.json；" + (vertices == null ? "（未找到 semantic_vertices.bin）" : ("3D 点 " + vertices.n + " 个（bin）")) + "。对象非人工标注；无 3D GT。");
        infoText.setText("点选语义对象或语义点查看信息；点对象列表可高亮 bbox。");
    }

    private int parseColor(String s, int fallback) { try { return Color.parseColor(s); } catch (Throwable t) { return fallback; } }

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
        if (!busy) { loadExisting(); }
    }

    // =====================================================================================
    // Generate / delete
    // =====================================================================================
    private void startGenerate() {
        if (busy) return;
        if (maps.isEmpty()) { toast("没有已保存地图；请先采集建图/保存"); return; }
        final String mapId = currentMapId(); final String model = modelKey; final String wid = worldId;
        busy = true; refreshUi(); infoText.setText("生成中…"); AppLog.event("SEMANTIC", "start map=" + mapId + " world=" + wid + " model=" + model);
        statusText.setText("准备…");
        new Thread(new Runnable() { @Override public void run() {
            final SemanticMapEngine.Result r = SemanticMapEngine.generate(getApplicationContext(), mapId, wid, model, new SemanticMapEngine.Progress() {
                @Override public void onProgress(final String stage, final int done, final int total) {
                    if (destroyed) return;
                    runOnUiThread(new Runnable() { @Override public void run() { if (!destroyed) statusText.setText(stage + (total > 0 ? "  (" + done + "/" + total + ")" : "")); } });
                }
            });
            if (destroyed) return;
            runOnUiThread(new Runnable() { @Override public void run() {
                busy = false;
                if (r.ok) {
                    worldId = r.worldId; semanticMap = r.semanticMap;
                    if (semanticMap == null || r.semanticMap == null) semanticMap = WorldStore.loadSemanticMap(getApplicationContext(), worldId);
                    classesArr = semanticMap == null ? new JSONArray() : semanticMap.optJSONArray("classes");
                    objectsArr = semanticMap == null ? new JSONArray() : semanticMap.optJSONArray("objects");
                    if (classesArr == null) classesArr = new JSONArray(); if (objectsArr == null) objectsArr = new JSONArray();
                    vertices = SemanticMapEngine.loadVertices(getApplicationContext(), worldId);
                    mapView.setData(vertices, classesArr, objectsArr);
                    statusText.setText("完成：" + r.candidates + " 候选 → known " + r.known + " / unknown " + r.unknown + " · 对象 " + r.objects + " · " + r.durationMs + " ms；已写 worlds/" + worldId + "/semantic_map.json + semantic_vertices.bin");
                    renderSemantic(); refreshUi();
                    AppLog.event("SEMANTIC", "ui done world=" + worldId + " known=" + r.known + " unknown=" + r.unknown + " objects=" + r.objects);
                } else {
                    statusText.setText("失败：" + r.error);
                    refreshUi();
                    try { new AlertDialog.Builder(SemanticMapActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("生成语义地图失败").setMessage(r.error + "\n\n没有修改旧语义层/地图。").setPositiveButton("关闭", null).show(); } catch (Throwable ignored) { toast(r.error); }
                    AppLog.event("SEMANTIC", "ui fail " + r.error);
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
                    clearView(); refreshUi();
                    statusText.setText(ok ? "已删除语义层（几何/关键帧/旧 semantics 未动）" : "删除失败/无世界");
                    if (ok) toast("语义层已删除");
                } }).show();
    }

    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {} }

    @Override protected void onDestroy() { destroyed = true; super.onDestroy(); }
}
