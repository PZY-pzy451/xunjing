package com.xunjing.slam;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Typeface;
import android.os.Bundle;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * v26 — "第 3 步 · 查看结果 / 地图结果": one big "最新结果" card + compact history.
 *
 * <p>Pure UI re-layout of the v22 library: same WorldStore data, same openDetail / semantic
 * launch / retry-dense / legacy libraries / empty / refresh paths. 7 technical layer chips and
 * point/triangle counters are replaced by 3 simple statuses (稠密 / 回环 / 语义) + one summary
 * line; old libraries and total count are folded into "兼容与旧库"; honest notes into
 * "说明与限制". Nothing is deleted from the data/DB/Intent contract.</p>
 */
public final class WorldMapActivity extends Activity {
    private static final String TAG = "WorldMap";
    private LinearLayout list;
    private TextView countText, empty;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        IndoorSemantics.load(this);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL);
        root.setBackground(MonoUi.gradientBg());
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true); sv.setVerticalScrollBarEnabled(false);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(MonoUi.dp(this, 16), MonoUi.dp(this, 8), MonoUi.dp(this, 16), MonoUi.dp(this, 28));
        sv.addView(c, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        root.addView(sv, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        LinearLayout hrow = new LinearLayout(this); hrow.setOrientation(LinearLayout.HORIZONTAL); hrow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回");
        back.setContentDescription("world_back");
        back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        hrow.addView(back);
        hrow.addView(MonoUi.title(this, "  地图结果", 21, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button refresh = MonoUi.small(this, "刷新");
        refresh.setContentDescription("world_refresh");
        refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rebuild(); AppLog.event("WORLD", "library_refresh"); } });
        hrow.addView(refresh);
        c.addView(hrow);

        LinearLayout flow = UiFlow.steps(this, 2);
        flow.setContentDescription("world_steps");
        MonoUi.addTop(this, c, flow, 10);
        TextView sub = MonoUi.text(this, "打开最新一次采集，或从历史记录选择", 10.2f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, c, sub, 7);

        list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, c, list, 4);
        empty = MonoUi.text(this, "还没有地图结果。\n\n回到首页点「开始采集」，完成一次采集并保存；\n保存后会自动生成稠密 3D，结果会出现在这里。\n旧 mono_maps / dense_maps 会自动索引（不移动原文件）。", 11.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        empty.setGravity(Gravity.CENTER); empty.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 40), MonoUi.dp(this, 12), MonoUi.dp(this, 40));
        empty.setContentDescription("world_empty");
        MonoUi.addTop(this, c, empty, 10);

        // ---- folded "兼容与旧库" (old libraries + total count) ----
        LinearLayout legacy = new LinearLayout(this); legacy.setOrientation(LinearLayout.VERTICAL);
        TextView legacyNote = MonoUi.text(this, "旧 mono_maps / dense_maps 零拷贝索引，不移动不改写；旧库页面仅供兼容查看。", 9.2f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        legacyNote.setLineSpacing(MonoUi.dp(this, 2), 1.13f);
        legacy.addView(legacyNote);
        Button oldMaps = MonoUi.small(this, "旧地图库（兼容）");
        oldMaps.setContentDescription("world_old_map_library");
        oldMaps.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(WorldMapActivity.this, MonoMapLibraryActivity.class)); } });
        Button oldDense = MonoUi.small(this, "旧稠密库（兼容）");
        oldDense.setContentDescription("world_old_dense_library");
        oldDense.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(WorldMapActivity.this, DenseMapActivity.class)); } });
        MonoUi.addRow(this, legacy, 8, oldMaps, oldDense);
        countText = MonoUi.text(this, "", 10.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        countText.setContentDescription("world_count");
        MonoUi.addTop(this, legacy, countText, 8);
        MonoUi.addTop(this, c, UiFlow.collapsible(this, "兼容与旧库", legacy, false), 10);

        // ---- folded honest notes ----
        TextView foot = MonoUi.text(this, "相对单位、非米制；研究与演示用途，不是导航/安全系统，结果需人工复核。旧 mono_maps/dense_maps 零拷贝索引，不移动不改写；DEMO 世界/层在卡片与详情页明确标注。人员仅观察，不参与导航/障碍；目标/备注只保存标注，不驱动设备。", 9.2f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        MonoUi.addTop(this, c, UiFlow.collapsible(this, "说明与限制", foot, false), 8);

        setContentView(root);
        rebuild();
    }

    @Override protected void onResume() { super.onResume(); rebuild(); }

    private int dp(int v) { return MonoUi.dp(this, v); }

    /** Real save time from the sparse layer (stable across sync/annotation updates); fallback world times. */
    private long savedMs(JSONObject w) {
        JSONObject layers = w.optJSONObject("layers");
        JSONObject sp = layers == null ? null : layers.optJSONObject("sparse");
        long t = sp == null ? 0L : sp.optLong("saved_ms", 0L);
        if (t <= 0L && sp != null) t = sp.optLong("updated_ms", 0L);
        if (t <= 0L) t = w.optLong("updated_ms", w.optLong("created_ms", 0L));
        return t;
    }

    private static long layerLong(JSONObject o, String k, long fb) { return o == null ? fb : o.optLong(k, fb); }

    private void rebuild() {
        if (list == null) return;
        try { WorldStore.ensureBuiltinDemoPeople(this); } catch (Throwable ignored) {}
        list.removeAllViews();
        List<JSONObject> worlds = WorldStore.listWorlds(this);
        int reals = 0, demos = 0;
        final List<JSONObject> realList = new ArrayList<JSONObject>();
        final List<JSONObject> demoList = new ArrayList<JSONObject>();
        for (JSONObject w : worlds) {
            if (w.optBoolean("demo", false)) { demos++; demoList.add(w); }
            else { reals++; realList.add(w); }
        }
        // v26: sort history / latest by real SAVE time (sparse.saved_ms), not world updated_ms
        // (which changes on annotation edits/sync) and not map created_utc_ms (synthetic test maps).
        Collections.sort(realList, new Comparator<JSONObject>() {
            @Override public int compare(JSONObject a, JSONObject b) {
                int c = Long.compare(savedMs(b), savedMs(a));
                return c != 0 ? c : a.optString("id", "").compareTo(b.optString("id", ""));
            }
        });
        countText.setText("共 " + worlds.size() + " 个世界 · 真实 " + reals + " · DEMO " + demos + "（真实在前）");
        empty.setVisibility(worlds.isEmpty() ? View.VISIBLE : View.GONE);
        Log.i(TAG, "WORLD_LIBRARY_OPEN count=" + worlds.size() + " real=" + reals + " demo=" + demos);

        if (worlds.isEmpty()) return;
        JSONObject latest = null;
        List<JSONObject> rest = new ArrayList<JSONObject>();
        if (!realList.isEmpty()) latest = realList.get(0);
        else if (!demoList.isEmpty()) latest = demoList.get(0);
        for (JSONObject w : realList) if (w != latest) rest.add(w);
        for (JSONObject w : demoList) if (w != latest) rest.add(w);

        if (latest != null) {
            list.addView(sectionTitle("最新结果", true));
            list.addView(buildLatestCard(latest));
        }
        if (!rest.isEmpty()) {
            list.addView(sectionTitle("历史记录", false));
            for (final JSONObject w : rest) list.addView(buildHistoryCard(w));
        }
    }

    private TextView sectionTitle(String text, boolean first) {
        TextView tv = MonoUi.bold(this, text, 11, getColor(R.color.studio_teal));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(first ? 14 : 18);
        lp.bottomMargin = dp(2);
        tv.setLayoutParams(lp);
        return tv;
    }

    private static boolean isDenseReady(JSONObject dp) { return dp != null && "ready".equals(dp.optString("status", "")); }
    private static boolean isDenseStale(JSONObject dp) { return dp != null && "stale".equals(dp.optString("status", "")); }
    private static boolean isSparseReady(JSONObject sp) { return sp != null && "ready".equals(sp.optString("status", "")); }
    private static boolean isLoopReady(JSONObject lp) { return lp != null && lp.optBoolean("available", false); }
    private static boolean isSemanticReady(JSONObject sm) {
        return sm != null && sm.optBoolean("available", false) && "ready".equals(sm.optString("status", "ready"));
    }

    private TextView statusChip(String text, boolean on) {
        return MonoUi.chip(this, text, on ? getColor(R.color.studio_teal) : getColor(R.color.studio_dim),
                on ? getColor(R.color.studio_teal_soft) : getColor(R.color.studio_chip),
                on ? getColor(R.color.studio_teal) : getColor(R.color.studio_border));
    }

    private LinearLayout statusRow(JSONObject layers) {
        JSONObject dp = layers == null ? null : layers.optJSONObject("dense");
        JSONObject lp = layers == null ? null : layers.optJSONObject("loop");
        JSONObject sm = layers == null ? null : layers.optJSONObject("semantic_map");
        boolean denseOk = isDenseReady(dp), denseStale = isDenseStale(dp);
        LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL); row.setGravity(Gravity.CENTER_VERTICAL);
        row.addView(statusChip(denseOk ? "稠密 ✓" : (denseStale ? "稠密 过期" : "稠密 —"), denseOk));
        addChipSpaced(row, statusChip(isLoopReady(lp) ? "回环 ✓" : "回环 —", isLoopReady(lp)));
        addChipSpaced(row, statusChip(isSemanticReady(sm) ? "语义 ✓" : "语义 —", isSemanticReady(sm)));
        return row;
    }

    private void addChipSpaced(LinearLayout row, TextView chip) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.leftMargin = dp(6);
        row.addView(chip, lp);
    }

    private String timeText(JSONObject w, boolean demo) {
        long t = savedMs(w);
        String s;
        try { s = t > 0 ? new SimpleDateFormat("MM-dd HH:mm", Locale.getDefault()).format(new Date(t)) : "时间未知"; }
        catch (Throwable e) { s = "时间未知"; }
        return demo ? "DEMO 世界 · " + s : "保存 " + s;
    }

    private String summaryLine(JSONObject w, JSONObject layers) {
        final String id = w.optString("id", "");
        boolean demo = w.optBoolean("demo", false);
        JSONObject sp = layers == null ? null : layers.optJSONObject("sparse");
        JSONObject dp = layers == null ? null : layers.optJSONObject("dense");
        if (demo) {
            String dk = w.optString("demo_kind", "");
            if ("builtin_dense".equals(dk)) return "内置稠密 DEMO · " + (dp == null ? 0 : dp.optInt("vertices", 0)) + " 顶点";
            if ("nav".equals(dk)) return "导航 DEMO · 加载体内的近场 ESDF 实验栅格（非当前地图）";
            if ("loop".equals(dk)) return "回环 DEMO · 离线 host600 示例（非当前地图）";
            return w.optString("note", "DEMO 世界");
        }
        StringBuilder sb = new StringBuilder();
        if (isSparseReady(sp)) {
            sb.append(sp.optInt("trajectory", 0)).append(" 轨迹 · ")
              .append(sp.optInt("keyframes", 0)).append(" 关键帧 · ");
            if (isDenseReady(dp)) sb.append(String.format(Locale.US, "%,d", dp.optInt("vertices", 0))).append(" 稠密点");
            else if (isDenseStale(dp)) sb.append("稠密已过期（打开后可重新生成）");
            else sb.append("稠密未生成（打开后可生成）");
        } else if (isDenseReady(dp) || isDenseStale(dp)) {
            sb.append("仅稠密事件（无稀疏地图）· ").append(String.format(Locale.US, "%,d", dp.optInt("vertices", 0))).append(" 稠密点");
        } else {
            sb.append(w.optString("note", "无稀疏/稠密层"));
        }
        return sb.toString();
    }

    private View buildLatestCard(final JSONObject w) {
        final String id = w.optString("id", "");
        final boolean demo = w.optBoolean("demo", false);
        JSONObject layers = w.optJSONObject("layers");
        LinearLayout card = MonoUi.card(this);
        card.setContentDescription("world_latest_card");
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        TextView name = MonoUi.title(this, w.optString("name", id), 17, getColor(R.color.studio_text));
        name.setSingleLine(true); name.setEllipsize(android.text.TextUtils.TruncateAt.END);
        name.setContentDescription("world_latest_name");
        top.addView(name, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        TextView badge = MonoUi.chip(this, demo ? "DEMO" : "最新", demo ? getColor(R.color.studio_amber) : getColor(R.color.studio_teal),
                demo ? getColor(R.color.studio_amber_soft) : getColor(R.color.studio_teal_soft),
                demo ? getColor(R.color.studio_amber) : getColor(R.color.studio_teal));
        top.addView(badge);
        card.addView(top);
        TextView meta = MonoUi.text(this, timeText(w, demo), 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, card, meta, 3);
        MonoUi.addTop(this, card, statusRow(layers), 8);
        TextView facts = MonoUi.text(this, summaryLine(w, layers), 10.2f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        facts.setLineSpacing(dp(2), 1.13f);
        facts.setContentDescription("world_latest_summary");
        MonoUi.addTop(this, card, facts, 6);
        Button open = MonoUi.pill(this, "打开地图", true);
        open.setContentDescription("world_latest_open");
        open.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        Button sem = MonoUi.pill(this, "语义地图", false);
        sem.setContentDescription("world_latest_semantic");
        sem.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openSemantic(id); } });
        MonoUi.addRow(this, card, 10, open, sem);
        LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        clp.topMargin = dp(8);
        card.setLayoutParams(clp);
        return card;
    }

    private View buildHistoryCard(final JSONObject w) {
        final String id = w.optString("id", "");
        final boolean demo = w.optBoolean("demo", false);
        JSONObject layers = w.optJSONObject("layers");
        JSONObject sp = layers == null ? null : layers.optJSONObject("sparse");
        JSONObject dp = layers == null ? null : layers.optJSONObject("dense");
        LinearLayout card = MonoUi.card(this);
        card.setContentDescription("world_history_card_" + id);
        card.setClickable(true);
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        TextView name = MonoUi.bold(this, w.optString("name", id), 13.8f, getColor(R.color.studio_text));
        name.setSingleLine(true); name.setEllipsize(android.text.TextUtils.TruncateAt.END);
        top.addView(name, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        TextView when = MonoUi.mono(this, timeText(w, demo), 9, getColor(R.color.studio_dim));
        top.addView(when);
        card.addView(top);
        MonoUi.addTop(this, card, statusRow(layers), 6);
        TextView facts = MonoUi.text(this, summaryLine(w, layers), 9.8f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        facts.setLineSpacing(dp(2), 1.12f);
        MonoUi.addTop(this, card, facts, 5);
        // preserve direct "generate dense" affordance for sparse maps lacking dense (old card had it)
        if (!demo && isSparseReady(sp) && !isDenseReady(dp)) {
            Button gen = MonoUi.small(this, isDenseStale(dp) ? "重新生成稠密" : "生成稠密");
            gen.setContentDescription("world_history_generate_dense");
            gen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                try {
                    startActivity(new Intent(WorldMapActivity.this, OnDeviceDenseActivity.class)
                            .putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID, sp.optString("mapid", id))
                            .putExtra(OnDeviceDenseActivity.EXTRA_AUTO, true));
                } catch (Throwable t) { AppLog.event("WORLD", "generate dense failed " + t); }
            } });
            MonoUi.addTop(this, card, gen, 7);
        }
        card.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        clp.topMargin = dp(7);
        card.setLayoutParams(clp);
        return card;
    }

    private void openSemantic(String id) {
        Log.i(TAG, "WORLD_OPEN_SEMANTIC id=" + id);
        AppLog.event("WORLD", "library_open_semantic id=" + id);
        try { SemanticMapActivity.launch(this, id, id); }
        catch (Throwable t) { Log.w(TAG, "open semantic failed: " + t); }
    }

    private void openDetail(String id) {
        Log.i(TAG, "WORLD_OPEN_DETAIL id=" + id);
        AppLog.event("WORLD", "library_open_detail id=" + id);
        startActivity(new Intent(this, WorldDetailActivity.class).putExtra(WorldDetailActivity.EXTRA_WORLD_ID, id));
    }
}
