package com.xunjing.slam;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.util.List;

/** Offline map library: list, open 3D, rename, delete, reload most recent. */
public final class MonoMapLibraryActivity extends Activity {
    private LinearLayout list;
    private TextView empty;
    private TextView pathText;
    private TextView countText;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackground(MonoUi.gradientBg());
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });

        ScrollView sv = new ScrollView(this); sv.setFillViewport(true); sv.setVerticalScrollBarEnabled(false);
        LinearLayout content = new LinearLayout(this); content.setOrientation(LinearLayout.VERTICAL);
        content.setPadding(MonoUi.dp(this, 16), MonoUi.dp(this, 8), MonoUi.dp(this, 16), MonoUi.dp(this, 26));
        sv.addView(content, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        root.addView(sv, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        // header
        LinearLayout hrow = new LinearLayout(this); hrow.setOrientation(LinearLayout.HORIZONTAL); hrow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        hrow.addView(back);
        TextView title = MonoUi.title(this, "  地图库 · MONO MAPS", 21, getColor(R.color.studio_text));
        hrow.addView(title, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        content.addView(hrow);
        TextView sub = MonoUi.text(this, "离线 3D 地图 · 纯单目相对尺度 · 不存在任何 IMU/真值依赖", 10, getColor(R.color.studio_dim), Typeface.DEFAULT);
        MonoUi.addTop(this, content, sub, 4);

        Button recent = MonoUi.pill(this, "重新加载最近地图", true);
        recent.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLatest(); } });
        Button refresh = MonoUi.pill(this, "刷新列表", false);
        refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rebuild(); } });
        MonoUi.addRow(this, content, 10, recent, refresh);
        Button denseBtn = MonoUi.pill(this, "● 稠密地图 / 稠密重建（v4）", true);
        denseBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new android.content.Intent(MonoMapLibraryActivity.this, DenseMapActivity.class)); } });
        MonoUi.addTop(this, content, denseBtn, 6);

        countText = MonoUi.text(this, "", 11, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, content, countText, 8);
        pathText = MonoUi.text(this, "目录：" + MonoMapStore.mapsDir(this).getAbsolutePath(), 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        MonoUi.addTop(this, content, pathText, 2);

        list = new LinearLayout(this); list.setOrientation(LinearLayout.VERTICAL);
        MonoUi.addTop(this, content, list, 6);
        empty = MonoUi.text(this, "还没有保存过地图\n\n回到首页开始单目 SLAM，跟踪后按「保存地图」；\n地图 JSON（轨迹 / 地图点 / 语义对象 / 关键帧）会出现在这里，可离线打开 3D。", 13, getColor(R.color.studio_dim), Typeface.DEFAULT);
        empty.setGravity(Gravity.CENTER); empty.setLineSpacing(MonoUi.dp(this, 4), 1.2f);
        empty.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 48), MonoUi.dp(this, 12), MonoUi.dp(this, 48));
        MonoUi.addTop(this, content, empty, 16);

        TextView foot = MonoUi.text(this, "保存内容：schema / device / calibration_id / scale=relative_unit / stats / timestamp / 轨迹 Twc / 关键帧 / 地图点 / 语义点云 / 对象 3D 框（bbox、center、首末帧、置信度、关联方式）。\n删除/重命名仅作用于本机应用专属目录。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        MonoUi.addTop(this, content, foot, 14);

        setContentView(root);
        rebuild();
    }

    @Override protected void onResume() { super.onResume(); rebuild(); }

    private void rebuild() {
        if (list == null) return;
        list.removeAllViews();
        List<MonoMapStore.Summary> maps = MonoMapStore.listMaps(this);
        countText.setText("已保存 " + maps.size() + " 张地图 · 最新在前");
        empty.setVisibility(maps.isEmpty() ? View.VISIBLE : View.GONE);
        for (final MonoMapStore.Summary s : maps) {
            LinearLayout card = MonoUi.card(this);
            LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
            TextView name = MonoUi.title(this, s.name, 16, getColor(R.color.studio_text));
            top.addView(name, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
            TextView idv = MonoUi.mono(this, s.id, 9, getColor(R.color.studio_dim));
            top.addView(idv);
            card.addView(top);
            TextView meta = MonoUi.text(this, "保存 " + s.createdAtIso.replace("T", " ").replace("Z", " UTC")
                    + "\n对象 " + s.objectCount + " · 地图点 " + s.mapPointCount + " · 轨迹 " + s.trajectoryCount + " 位姿 · 帧 " + s.frames
                    + " · 时长 " + String.format(java.util.Locale.US, "%.1f s", s.durationS) + " · 文件 " + String.format(java.util.Locale.US, "%.1f KB", s.sizeBytes / 1024.0)
                    + (s.objectClasses.isEmpty() ? "" : "\n识别到：" + s.objectClasses)
                    + "\n标定：" + (s.calibrationId.isEmpty() ? "?" : s.calibrationId), 11, getColor(R.color.studio_muted), Typeface.DEFAULT);
            meta.setLineSpacing(MonoUi.dp(this, 2), 1.13f);
            MonoUi.addTop(this, card, meta, 5);
            Button open = MonoUi.pill(this, "打开 3D 地图", true);
            open.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openMap(s.id); } });
            Button nav = MonoUi.pill(this, "空间导航 · A*", false);
            nav.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
                startActivity(new Intent(MonoMapLibraryActivity.this, SpatialMapActivity.class).putExtra(SpatialMapActivity.EXTRA_MAP_ID, s.id));
            } });
            Button ren = MonoUi.small(this, "重命名");
            ren.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { renameDialog(s.id, s.name); } });
            Button del = MonoUi.danger(this, "删除");
            del.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { deleteDialog(s.id, s.name); } });
            LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL);
            LinearLayout.LayoutParams lp0 = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.25f);
            row.addView(open, lp0);
            LinearLayout.LayoutParams lpn = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.25f); lpn.leftMargin = MonoUi.dp(this, 6);
            row.addView(nav, lpn);
            LinearLayout row2 = new LinearLayout(this); row2.setOrientation(LinearLayout.HORIZONTAL);
            LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f); lp1.leftMargin = MonoUi.dp(this, 6);
            row2.addView(ren, lp1);
            LinearLayout.LayoutParams lp2 = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.8f); lp2.leftMargin = MonoUi.dp(this, 6);
            row2.addView(del, lp2);
            MonoUi.addTop(this, card, row, 8);
            MonoUi.addTop(this, card, row2, 6);
            Button expKf = MonoUi.small(this, "导出稠密重建包 ZIP（关键帧+位姿+K/D+点云→PC/host）");
            expKf.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportDenseBundle(s.id); } });
            MonoUi.addTop(this, card, expKf, 4);
            // tap card title also opens
            View.OnClickListener oc = new View.OnClickListener() { @Override public void onClick(View v) { openMap(s.id); } };
            top.setOnClickListener(oc); meta.setOnClickListener(oc);
            MonoUi.addTop(this, list, card, 8);
        }
    }

    private void exportDenseBundle(final String id) {
        new Thread(new Runnable() { @Override public void run() {
            final java.io.File zip = DenseMapStore.exportBundle(getApplicationContext(), id);
            final org.json.JSONObject ki = DenseMapStore.keyframeInfo(getApplicationContext(), id);
            runOnUiThread(new Runnable() { @Override public void run() {
                if (zip == null) { toast("导出失败：地图目录无 keyframes/（请先用 v4 回放或 live 采集并保存地图）"); return; }
                try {
                    final java.io.File zf = zip;
                    LinearLayout box = new LinearLayout(MonoMapLibraryActivity.this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(MonoUi.dp(MonoMapLibraryActivity.this, 16), MonoUi.dp(MonoMapLibraryActivity.this, 8), MonoUi.dp(MonoMapLibraryActivity.this, 16), 0);
                    TextView tv = MonoUi.text(MonoMapLibraryActivity.this, "稠密重建包 ZIP 已生成：\n" + zip.getAbsolutePath() + "\n\n" + String.format(java.util.Locale.US, "%.2f MB", zip.length() / 1048576.0) + " · 关键帧 " + ki.optInt("images_on_disk", 0) + " 张 + dense_keyframes.json + map.json + map.ply + map_points.csv + calibration.json + README_DENSE_RECON.md\n\n下一步：分享/Pull 到 PC 跑 host TSDF + Marching Cubes（task25/26），再把 dense_maps/<id>/ 导入「稠密地图」。手机端不实时生成 mesh。", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
                    tv.setLineSpacing(MonoUi.dp(MonoMapLibraryActivity.this, 2), 1.13f); box.addView(tv);
                    new AlertDialog.Builder(MonoMapLibraryActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("导出成功 · 稠密重建包").setView(box).setNegativeButton("关闭", null)
                            .setPositiveButton("分享 ZIP", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) {
                                try {
                                    android.net.Uri uri = XunjingFileProvider.uriForFile(MonoMapLibraryActivity.this, zf);
                                    android.content.Intent send = new android.content.Intent(android.content.Intent.ACTION_SEND); send.setType("application/zip"); send.putExtra(android.content.Intent.EXTRA_STREAM, uri);
                                    send.setClipData(android.content.ClipData.newUri(getContentResolver(), "稠密重建包", uri)); send.addFlags(android.content.Intent.FLAG_GRANT_READ_URI_PERMISSION);
                                    startActivity(android.content.Intent.createChooser(send, "分享稠密重建包 ZIP"));
                                } catch (Throwable t) { toast("分享失败：" + t); }
                            } }).show();
                } catch (Throwable t) { toast("导出成功但弹窗失败：" + zip.getAbsolutePath()); }
                android.util.Log.i("MonoMapLibrary", "OPEN_DENSE_BUNDLE id=" + id + " bytes=" + zip.length() + " kf=" + ki.optInt("images_on_disk", 0));
            } });
        } }).start();
    }

    private void openLatest() {
        List<MonoMapStore.Summary> maps = MonoMapStore.listMaps(this);
        if (maps.isEmpty()) { toast("还没有已保存的地图，请先保存地图"); return; }
        openMap(maps.get(0).id);
    }

    private void openMap(String id) {
        android.util.Log.i("MonoMapLibrary", "OPEN_MAP id=" + id);
        startActivity(new Intent(this, MonoMapViewActivity.class).putExtra(MonoMapViewActivity.EXTRA_MAP_ID, id));
    }

    private void renameDialog(final String id, String old) {
        final EditText ed = new EditText(this);
        ed.setText(old); ed.setSingleLine(true); ed.setTextColor(Color.parseColor("#EAF3F8")); ed.setHintTextColor(Color.parseColor("#6E8598"));
        ed.setBackground(MonoUi.rounded(Color.parseColor("#142534"), MonoUi.dp(this, 10), MonoUi.dp(this, 1), Color.parseColor("#223A4C")));
        ed.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 8), MonoUi.dp(this, 12), MonoUi.dp(this, 8));
        LinearLayout box = new LinearLayout(this); box.setPadding(MonoUi.dp(this, 18), MonoUi.dp(this, 8), MonoUi.dp(this, 18), 0); box.addView(ed, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert).setTitle("重命名地图")
                .setView(box).setPositiveButton("保存", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int w) {
                        if (MonoMapStore.renameMap(MonoMapLibraryActivity.this, id, ed.getText().toString())) { toast("已重命名"); rebuild(); }
                        else toast("重命名失败（名称不能为空）");
                    }
                }).setNegativeButton("取消", null).show();
    }

    private void deleteDialog(final String id, String name) {
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert).setTitle("删除地图？")
                .setMessage("将删除 mono_maps/" + id + "/map.json（" + name + "）。此操作不可撤销；不影响已导出的文件。")
                .setPositiveButton("删除", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int w) {
                        boolean ok = MonoMapStore.deleteMap(MonoMapLibraryActivity.this, id);
                        toast(ok ? "已删除地图" : "删除失败"); rebuild();
                    }
                }).setNegativeButton("取消", null).show();
    }

    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {} }
}
