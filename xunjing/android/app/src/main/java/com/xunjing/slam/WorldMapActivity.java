package com.xunjing.slam;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.HorizontalScrollView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONObject;

import java.util.List;
import java.util.Locale;

/** v22 unified World library: one card per World (sparse+dense+semantics+people+annotations+nav+loop). */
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
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        hrow.addView(back);
        hrow.addView(MonoUi.title(this, "  世界地图", 21, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button refresh = MonoUi.small(this, "刷新");
        refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rebuild(); AppLog.event("WORLD", "library_refresh"); } });
        hrow.addView(refresh);
        c.addView(hrow);
        TextView sub = MonoUi.text(this, "一张扫描 = 一个 World · 稀疏/稠密/语义/人员/标注/导航/回环", 10, getColor(R.color.studio_dim), Typeface.DEFAULT);
        MonoUi.addTop(this, c, sub, 4);

        Button legacy = MonoUi.small(this, "旧地图库（兼容）");
        legacy.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(WorldMapActivity.this, MonoMapLibraryActivity.class)); } });
        Button legacyDense = MonoUi.small(this, "旧稠密库（兼容）");
        legacyDense.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(WorldMapActivity.this, DenseMapActivity.class)); } });
        MonoUi.addRow(this, c, 8, legacy, legacyDense);

        countText = MonoUi.text(this, "", 11, getColor(R.color.studio_muted), Typeface.DEFAULT);
        countText.setContentDescription("world_count");
        MonoUi.addTop(this, c, countText, 8);

        list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, c, list, 4);
        empty = MonoUi.text(this, "还没有 World。\n\n回到首页扫描并保存地图，或运行内置 DEMO；\n旧 mono_maps / dense_maps 会被自动索引到这里（不移动原文件）。", 12, getColor(R.color.studio_dim), Typeface.DEFAULT);
        empty.setGravity(Gravity.CENTER); empty.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 40), MonoUi.dp(this, 12), MonoUi.dp(this, 40));
        MonoUi.addTop(this, c, empty, 12);

        TextView foot = MonoUi.text(this, "旧 mono_maps/dense_maps 零拷贝索引，不移动不改写；DEMO 世界/层在卡片与详情页明确标注。人员仅观察，不参与导航/障碍；目标/备注只保存标注，不驱动设备。相对单位、非米制。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        MonoUi.addTop(this, c, foot, 14);

        setContentView(root);
        rebuild();
    }

    @Override protected void onResume() { super.onResume(); rebuild(); }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private void rebuild() {
        if (list == null) return;
        try { WorldStore.ensureBuiltinDemoPeople(this); } catch (Throwable ignored) {}
        list.removeAllViews();
        List<JSONObject> worlds = WorldStore.listWorlds(this);
        int reals = 0, demos = 0;
        for (JSONObject w : worlds) { if (w.optBoolean("demo", false)) demos++; else reals++; }
        countText.setText("共 " + worlds.size() + " 个世界 · 真实 " + reals + " · DEMO " + demos + "（真实在前）");
        empty.setVisibility(worlds.isEmpty() ? View.VISIBLE : View.GONE);
        Log.i(TAG, "WORLD_LIBRARY_OPEN count=" + worlds.size() + " real=" + reals + " demo=" + demos);
        for (final JSONObject w : worlds) list.addView(buildCard(w));
    }

    private View buildCard(final JSONObject w) {
        final String id = w.optString("id", "");
        boolean demo = w.optBoolean("demo", false);
        LinearLayout card = MonoUi.card(this);
        JSONObject layers = w.optJSONObject("layers");
        JSONObject sp = layers == null ? null : layers.optJSONObject("sparse");
        JSONObject dp = layers == null ? null : layers.optJSONObject("dense");
        JSONObject se = layers == null ? null : layers.optJSONObject("semantics");
        JSONObject pe = layers == null ? null : layers.optJSONObject("people");
        JSONObject an = layers == null ? null : layers.optJSONObject("annotations");
        JSONObject nv = layers == null ? null : layers.optJSONObject("nav");
        JSONObject lp = layers == null ? null : layers.optJSONObject("loop");

        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        TextView name = MonoUi.title(this, w.optString("name", id), 16, getColor(R.color.studio_text));
        name.setSingleLine(true); name.setEllipsize(android.text.TextUtils.TruncateAt.END);
        top.addView(name, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        TextView idv = MonoUi.mono(this, demo ? "DEMO" : id, 9, demo ? getColor(R.color.studio_amber) : getColor(R.color.studio_dim));
        top.addView(idv);
        card.addView(top);

        long t = w.optLong("updated_ms", w.optLong("created_ms", 0));
        String time = WorldStore.fmtTime(t);
        TextView meta = MonoUi.text(this, (demo ? "DEMO 世界" : "保存 " + time) + (demo ? " · " + time : ""), 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, card, meta, 3);

        // layer chips (horizontal scroll)
        HorizontalScrollView hsv = new HorizontalScrollView(this); hsv.setHorizontalScrollBarEnabled(false);
        LinearLayout chips = new LinearLayout(this); chips.setOrientation(LinearLayout.HORIZONTAL);
        boolean sparseOk = sp != null && "ready".equals(sp.optString("status"));
        String denseStatus = dp == null ? "unavailable" : dp.optString("status", "unavailable");
        boolean denseOk = "ready".equals(denseStatus), denseStale = "stale".equals(denseStatus);
        int objN = se == null ? 0 : se.optInt("objects", 0);
        int perN = pe == null ? 0 : pe.optInt("count", 0);
        int annN = an == null ? 0 : an.optInt("total", 0);
        boolean navOk = nv != null && nv.optBoolean("available", false);
        boolean loopOk = lp != null && lp.optBoolean("available", false);
        addChip(chips, sparseOk ? "稀疏✓" : "稀疏—", sparseOk ? "#2DD4BF" : "#617C90", sparseOk ? "#0F2E2B" : "#122130", sparseOk ? "#1E5A52" : "#223A4C");
        addChip(chips, denseOk ? "稠密✓" : (denseStale ? "稠密过期" : "稠密—"), denseOk ? "#2DD4BF" : (denseStale ? "#FBBF24" : "#617C90"), denseOk ? "#0F2E2B" : (denseStale ? "#3A2B10" : "#122130"), denseOk ? "#1E5A52" : (denseStale ? "#6B4D12" : "#223A4C"));
        addChip(chips, "语义" + objN, objN > 0 ? "#EAF3F8" : "#617C90", "#122130", "#223A4C");
        addChip(chips, "人员" + perN, perN > 0 ? "#EAF3F8" : "#617C90", "#122130", "#223A4C");
        addChip(chips, "标注" + annN, annN > 0 ? "#EAF3F8" : "#617C90", "#122130", "#223A4C");
        addChip(chips, navOk ? ("导航" + ("demo".equals(nv.optString("source", "")) ? "DEMO" : "✓")) : "导航—", navOk ? "#D8C7FF" : "#617C90", navOk ? "#30224F" : "#122130", navOk ? "#5A3E99" : "#223A4C");
        addChip(chips, loopOk ? ("回环" + ("demo".equals(lp.optString("source", "")) ? "DEMO" : "✓")) : "回环—", loopOk ? "#D8C7FF" : "#617C90", loopOk ? "#30224F" : "#122130", loopOk ? "#5A3E99" : "#223A4C");
        hsv.addView(chips);
        MonoUi.addTop(this, card, hsv, 7);

        // concise facts
        StringBuilder facts = new StringBuilder();
        if (!demo && sparseOk) {
            facts.append("关键帧 ").append(sp.optInt("keyframes", 0)).append(" · 点 ").append(sp.optInt("points", 0))
                    .append(" · 轨迹 ").append(sp.optInt("trajectory", 0)).append(" · 对象 ").append(sp.optInt("objects", 0));
            if (denseOk || denseStale) facts.append("\n稠密 ").append(dp.optInt("vertices", 0)).append(" 顶点 / ").append(dp.optInt("triangles", 0)).append(" 三角").append(denseStale ? "（已过期）" : "");
            else facts.append("\n稠密不可用（生成后自动配对；旧数据零拷贝）");
        } else if (demo) {
            String dk = w.optString("demo_kind", "");
            if ("builtin_dense".equals(dk)) facts.append("内置稠密 DEMO · ").append(dp == null ? 0 : dp.optInt("vertices", 0)).append(" 顶点 / ").append(dp == null ? 0 : dp.optInt("triangles", 0)).append(" 三角 / ").append(dp == null ? 0 : dp.optInt("points", 0)).append(" 点");
            else if ("nav".equals(dk)) facts.append("导航 DEMO · 近场安全 ESDF（离线静态栅格，非当前地图）");
            else if ("loop".equals(dk)) facts.append("回环 DEMO · ").append(lp == null ? "" : lp.optString("summary", ""));
            else facts.append(w.optString("note", "DEMO 世界"));
        } else {
            facts.append("仅稠密事件（无稀疏地图）");
        }
        if (pe != null && pe.optBoolean("demo", false) && perN > 0) facts.append("\n人员为 demo_fixture（合成 UI 验收，非真实检测）");
        TextView factsV = MonoUi.text(this, facts.toString(), 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        factsV.setLineSpacing(dp(2), 1.13f);
        MonoUi.addTop(this, card, factsV, 6);

        // actions
        LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL);
        Button open = MonoUi.pill(this, demo ? "打开 DEMO 世界" : "打开世界", true);
        open.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        LinearLayout.LayoutParams lp0 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        row.addView(open, lp0);
        if (sparseOk && !denseOk) {
            Button gen = MonoUi.pill(this, denseStale ? "重新生成稠密" : "生成稠密", false);
            gen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                try { startActivity(new Intent(WorldMapActivity.this, OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID, sp.optString("mapid", "")).putExtra(OnDeviceDenseActivity.EXTRA_AUTO, true)); }
                catch (Throwable t) { AppLog.event("WORLD", "generate dense failed " + t); }
            } });
            LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); lp1.leftMargin = dp(6);
            row.addView(gen, lp1);
        } else if (demo && ("nav".equals(w.optString("demo_kind", "")))) {
            Button nav = MonoUi.pill(this, "导航 DEMO 页", false);
            nav.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                try {
                    startActivity(new Intent(WorldMapActivity.this, SpatialMapActivity.class)
                            .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV, true)
                            .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV_ASSET, WorldStore.NAV_DEMO_ASSET));
                } catch (Throwable ignored) {}
            } });
            LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); lp1.leftMargin = dp(6);
            row.addView(nav, lp1);
        } else if (demo && ("loop".equals(w.optString("demo_kind", "")))) {
            Button lpBtn = MonoUi.pill(this, "回环 DEMO 页", false);
            lpBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(WorldMapActivity.this, LoopClosureActivity.class)); } });
            LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); lp1.leftMargin = dp(6);
            row.addView(lpBtn, lp1);
        }
        MonoUi.addTop(this, card, row, 8);
        card.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        name.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        factsV.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDetail(id); } });
        LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        clp.topMargin = dp(8);
        card.setLayoutParams(clp);
        return card;
    }

    private void addChip(LinearLayout row, String text, String color, String bg, String stroke) {
        TextView tv = MonoUi.chip(this, text, Color.parseColor(color), Color.parseColor(bg), Color.parseColor(stroke));
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        if (row.getChildCount() > 0) lp.leftMargin = dp(5);
        row.addView(tv, lp);
    }

    private void openDetail(String id) {
        Log.i(TAG, "WORLD_OPEN_DETAIL id=" + id);
        AppLog.event("WORLD", "library_open_detail id=" + id);
        startActivity(new Intent(this, WorldDetailActivity.class).putExtra(WorldDetailActivity.EXTRA_WORLD_ID, id));
    }
}
