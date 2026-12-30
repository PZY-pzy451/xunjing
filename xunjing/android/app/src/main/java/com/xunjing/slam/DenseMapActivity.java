package com.xunjing.slam;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.ClipData;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.net.Uri;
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
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.File;
import java.io.InputStream;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v4.0 Dense page: dense reconstruction bundle export (captured keyframes + VO poses + K/D + map),
 * dense_maps library (builtin real EuRoC demo / external dense_maps/<id> / ZIP import / delete /
 * reload), stats and a clear pipeline explanation.  The actual GLES rendering lives in the
 * dedicated full-screen {@link Dense3DViewActivity} (avoids SurfaceView-in-ScrollView issues).
 */
public final class DenseMapActivity extends Activity {
    private static final String TAG = "DenseMapActivity";
    private static final int REQ_DENSE_ZIP = 4107;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private TextView stats, bundleInfo, listInfo, status, empty;
    private LinearLayout mapList;
    private Button btnBundle, btnOpen, btnModeHint, onDeviceBtn, onAutoBtn;
    private TextView onDeviceInfo;
    private List<DenseMapStore.Entry> entries;
    private String selectedId = null;
    private DenseMapStore.Entry current;
    private boolean busy = false;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        AppLog.init(this); AppLog.installCrashHandler(this);
        AppLog.event("DENSE", "open dense page");
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        setContentView(buildUi());
        Log.i(TAG, "DENSE_UI_OPEN builtin=" + DenseMapStore.hasBuiltin(this) + " root=" + DenseMapStore.denseRoot(this).getAbsolutePath());
        refreshList(true);
        refreshOnDeviceUi();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackground(MonoUi.gradientBg());
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setPadding(dp(12), dp(10), dp(12), dp(26));
        LinearLayout topRow = new LinearLayout(this); topRow.setOrientation(LinearLayout.HORIZONTAL); topRow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        topRow.addView(back);
        topRow.addView(MonoUi.title(this, "稠密重建", 19, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        btnBundle = MonoUi.small(this, "导出重建包"); btnBundle.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportLatestBundle(); } });
        topRow.addView(btnBundle);
        c.addView(topRow);

        TextView flow = MonoUi.text(this, "v5.0：手机可在本机全自动生成稠密地图（较慢、非实时，无需电脑与网络）；也可以导入电脑重建包或内置示例查看。选一个地图，点「打开三维地图」即可看真实网格。", 10.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        flow.setLineSpacing(dp(2), 1.15f); MonoUi.addTop(this, c, flow, 4);
        LinearLayout infoRow = new LinearLayout(this); infoRow.setOrientation(LinearLayout.HORIZONTAL);
        Button bHelp = MonoUi.pill(this, "了解重建与限制", false); bHelp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { showDenseHelp(); } });
        Button bUse = MonoUi.pill(this, "使用帮助", false); bUse.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(DenseMapActivity.this, HelpActivity.class)); } });
        MonoUi.addRow(this, c, 5, bHelp, bUse);
        Button bDenseNav = MonoUi.pill(this, "● 稠密地图路线（内置 DEMO · ESDF 路径演示）", false);
        bDenseNav.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            AppLog.event("NAV", "open builtin dense ESDF demo from dense page");
            try {
                startActivity(new Intent(DenseMapActivity.this, SpatialMapActivity.class).putExtra(SpatialMapActivity.EXTRA_DENSE_NAV, true));
            } catch (Throwable t) { toast("打开稠密路线演示失败：" + t); }
        } });
        MonoUi.addTop(this, c, bDenseNav, 4);
        TextView navNote = MonoUi.text(this, "仅演示内置稠密 DEMO 的已观测地面块 ESDF 路径；真实相机起点附近无网格（unknown），不能当当前相机导航；非米制/静态 2D。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        navNote.setLineSpacing(dp(2), 1.1f); MonoUi.addTop(this, c, navNote, 3);

        // ---- v6.0 nearfield safe ESDF demo (camera-start refused / safe subarea / v3 unsafe comparison) ----
        TextView nfTitle = MonoUi.text(this, "近场安全 ESDF（内置 DEMO）· on-device EDT/ESDF+A*（v16 实时计算）· 相机起点 / 安全子区 / v3 对比", 10.5f, getColor(R.color.studio_text), Typeface.DEFAULT_BOLD);
        MonoUi.addTop(this, c, nfTitle, 8);
        Button bNearSafe = MonoUi.small(this, "安全子区（S0）");
        bNearSafe.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openNearfield("dense_nav_nearfield/nearfield_scene_safe_subarea.json"); } });
        Button bNearRefused = MonoUi.small(this, "相机起点（拒绝）");
        bNearRefused.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openNearfield("dense_nav_nearfield/nearfield_scene_camera_start_refused.json"); } });
        Button bNearUnsafe = MonoUi.small(this, "v3 不安全对比");
        bNearUnsafe.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openNearfield("dense_nav_nearfield/nearfield_scene_camera_v3_unsafe.json"); } });
        MonoUi.addRow(this, c, 4, bNearSafe, bNearRefused, bNearUnsafe);
        TextView nfNote = MonoUi.text(this, "相机悬在托盘/金属格栅上方、近场被障碍包围：相机起点 clearance 0.113 m < 0.30 m → 不能从相机起点安全规划（拒绝）；安全路线仅从已观测安全子区 S0（距相机 1.615 m）起步；v16/v18：进入场景后在手机端用 occupancy 真实重算 EDT/clearance + A*（r=0.30m，8邻接不切角），不再只显示资产 current_path；**v18 支持点 2D 地图选 goal 与预设目标（可达/不安全 goal_not_passable/异comp unreachable；相机起点 start_not_passable 优先；可选 clearance-preserving 平滑开关）**；重力/米制由 EuRoC GT 锚定，仅离线 DEMO、非自动米制；静态 2D；不读实时相机/不驱动设备。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        nfNote.setLineSpacing(dp(2), 1.1f); MonoUi.addTop(this, c, nfNote, 4);

        // ---- v5.0 on-device automatic generation card ----
        LinearLayout ocard = MonoUi.card(this);
        ocard.addView(MonoUi.bold(this, "本机自动生成（无需电脑）", 12, getColor(R.color.studio_teal)));
        TextView onote = MonoUi.text(this, "用扫描/回放保存的关键帧，在本机完成 MiDaS 深度 → 对齐 → TSDF → Marching Cubes。首次准备 66.8 MB 模型，生成需数十秒；请保持前台。结果有噪声/孔洞、非米制、非水密。", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        onote.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, ocard, onote, 4);
        onDeviceBtn = MonoUi.pill(this, "● 在本机自动生成稠密地图（用最新的关键帧地图）", true);
        onDeviceBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startOnDevice(); } });
        MonoUi.addTop(this, ocard, onDeviceBtn, 7);
        onAutoBtn = MonoUi.small(this, ""); onAutoBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { OnDeviceDenseJob.setAutoEnabled(DenseMapActivity.this, !OnDeviceDenseJob.autoEnabled(DenseMapActivity.this)); refreshOnDeviceUi(); } });
        MonoUi.addTop(this, ocard, onAutoBtn, 4);
        onDeviceInfo = MonoUi.text(this, "", 9, getColor(R.color.studio_dim), Typeface.DEFAULT); onDeviceInfo.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, ocard, onDeviceInfo, 4);
        MonoUi.addTop(this, c, ocard, 8);

        // ---- selected dense map stats card ----
        LinearLayout vcard = MonoUi.card(this);
        vcard.addView(MonoUi.bold(this, "当前稠密地图", 12, getColor(R.color.studio_teal)));
        stats = MonoUi.text(this, "尚未选择稠密地图", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        stats.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, vcard, stats, 4);
        btnOpen = MonoUi.pill(this, "● 打开三维地图（大预览 · 实体 / 点云 / 线框）", true);
        btnOpen.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openViewer(); } });
        MonoUi.addTop(this, vcard, btnOpen, 8);
        btnModeHint = MonoUi.small(this, "实体 / 点云 / 线框 · 单指拖拽旋转 · 双指缩放 · 自动旋转");
        btnModeHint.setEnabled(false); MonoUi.addTop(this, vcard, btnModeHint, 4);
        status = MonoUi.text(this, "", 9.5f, getColor(R.color.studio_teal), Typeface.MONOSPACE); status.setLineSpacing(dp(1), 1.1f); MonoUi.addTop(this, vcard, status, 4);
        MonoUi.addTop(this, c, vcard, 8);

        // ---- dense map library ----
        LinearLayout lcard = MonoUi.card(this);
        LinearLayout lr = new LinearLayout(this); lr.setOrientation(LinearLayout.HORIZONTAL); lr.setGravity(Gravity.CENTER_VERTICAL);
        lr.addView(MonoUi.bold(this, "选择 / 导入地图", 12, getColor(R.color.studio_teal)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        Button refresh = MonoUi.small(this, "刷新"); refresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshList(false); } });
        lr.addView(refresh); lcard.addView(lr);
        listInfo = MonoUi.text(this, "", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT); listInfo.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, lcard, listInfo, 4);
        Button install = MonoUi.pill(this, "安装内置 DEMO 副本", true); install.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { installDemo(); } });
        Button importZip = MonoUi.pill(this, "导入地图 ZIP", false); importZip.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { pickZip(); } });
        MonoUi.addRow(this, lcard, 6, install, importZip);
        mapList = new LinearLayout(this); mapList.setOrientation(LinearLayout.VERTICAL); MonoUi.addTop(this, lcard, mapList, 6);
        empty = MonoUi.text(this, "", 10, getColor(R.color.studio_muted), Typeface.DEFAULT); empty.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, lcard, empty, 4);
        TextView path = MonoUi.text(this, "内置示例可随时恢复；导入的地图保存在手机里，重启后仍在。格式与目录说明在「了解重建与限制」。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        path.setLineSpacing(dp(2), 1.1f); MonoUi.addTop(this, lcard, path, 6);
        MonoUi.addTop(this, c, lcard, 8);

        // ---- bundle / keyframes ----
        LinearLayout bcard = MonoUi.card(this);
        bcard.addView(MonoUi.bold(this, "把扫描数据带到电脑重建", 12, getColor(R.color.studio_teal)));
        bundleInfo = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT); bundleInfo.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, bcard, bundleInfo, 4);
        Button exp = MonoUi.pill(this, "导出 / 分享重建包 ZIP（关键帧 + 位姿 + 点云）", true); exp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportLatestBundle(); } });
        MonoUi.addTop(this, bcard, exp, 6);
        TextView bnote = MonoUi.text(this, "扫描或回放时会自动采集关键帧；保存地图后，这里可把关键帧、位姿和地图一起打包分享给电脑。旧地图若没有关键帧，重新回放一次即可。", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        bnote.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, bcard, bnote, 4);
        MonoUi.addTop(this, c, bcard, 8);

        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) { sv.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom()); return in; }
        });
        return root;
    }

    private void refreshList(boolean autoSelect) {
        entries = DenseMapStore.list(this);
        StringBuilder b = new StringBuilder();
        int ext = 0, ondev = 0; for (DenseMapStore.Entry e : entries) if (!e.builtin) { ext++; if (e.onDevice) ondev++; }
        b.append("可用地图 ").append(entries.size()).append(" 个 · 内置示例 ").append(DenseMapStore.hasBuiltin(this) ? "可用" : "无").append(" · 本机重建 ").append(ondev).append(" 个 · 其他导入 ").append(ext - ondev).append(" 个");
        listInfo.setText(b.toString());
        empty.setVisibility(entries.isEmpty() ? View.VISIBLE : View.GONE);
        if (entries.isEmpty()) empty.setText("还没有稠密地图。请点「导入地图 ZIP」，或把电脑重建好的 dense_maps 文件夹放到手机后点「刷新」。");
        mapList.removeAllViews();
        for (final DenseMapStore.Entry e : entries) {
            LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL); row.setGravity(Gravity.CENTER_VERTICAL);
            Button b1 = MonoUi.small(this, (e.id.equals(selectedId) ? "● " : "○ ") + e.displayName());
            b1.setSingleLine(true); b1.setEllipsize(android.text.TextUtils.TruncateAt.END);
            b1.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { selectEntry(e); } });
            row.addView(b1, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
            row.addView(MonoUi.mono(this, String.format(Locale.US, "V %d · T %d · P %d · %.1f KB", e.vertices, e.triangles, e.points, e.sizeBytes / 1024.0), 8.5f, getColor(R.color.studio_muted)));
            if (!e.builtin) {
                Button del = MonoUi.danger(this, "删除");
                del.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { deleteEntry(e); } });
                row.addView(del);
            }
            MonoUi.addTop(this, mapList, row, 4);
        }
        String prefer = null;
        if (!autoSelect && selectedId != null) { for (DenseMapStore.Entry e : entries) if (e.id.equals(selectedId)) prefer = selectedId; }
        if (prefer == null) { for (DenseMapStore.Entry e : entries) if (!e.builtin) { prefer = e.id; break; } }
        if (prefer == null && !entries.isEmpty()) prefer = entries.get(0).id;
        if (prefer != null) { for (DenseMapStore.Entry e : entries) if (e.id.equals(prefer)) { selectEntry(e); break; } }
        else { selectedId = null; current = null; stats.setText("尚未选择稠密地图"); }
        updateBundleInfo();
    }

    private void selectEntry(DenseMapStore.Entry e) {
        if (e == null) return;
        selectedId = e.id; current = e;
        for (int i = 0; i < mapList.getChildCount() && entries != null && i < entries.size(); i++) {
            View v = mapList.getChildAt(i);
            if (v instanceof LinearLayout && ((LinearLayout) v).getChildAt(0) instanceof Button) {
                DenseMapStore.Entry ee = entries.get(i); ((Button) ((LinearLayout) v).getChildAt(0)).setText((ee.id.equals(selectedId) ? "● " : "○ ") + ee.displayName());
            }
        }
        StringBuilder b = new StringBuilder();
        b.append(e.name).append(e.builtin ? "（内置示例，真实 EuRoC 场景）" : (e.onDevice ? "（本机自动生成）" : "（已导入）")).append("\n");
        b.append(String.format(Locale.US, "%d 顶点 · %d 三角 · %d 点", e.vertices, e.triangles, e.points)).append("\n");
        b.append("重建关键帧 ").append(e.keyframes).append(" 张 · 来源：").append(e.source).append("\n");
        b.append("这是独立的稠密地图（对比稀疏地图的 780 个点），不是把稀疏点放大。");
        stats.setText(b.toString());
        status.setText("已选择。点「打开三维地图」进入大预览：实体 / 点云 / 线框，可旋转缩放。");
        AppLog.event("DENSE", "select id=" + e.id + " V=" + e.vertices + " T=" + e.triangles + " P=" + e.points + " builtin=" + e.builtin + " keyframes=" + e.keyframes);
        AppLog.metric("dense", e.name + " · V=" + e.vertices + " T=" + e.triangles + " P=" + e.points + " · keyframes=" + e.keyframes + " · builtin=" + e.builtin);
        Log.i(TAG, "DENSE_UI_SELECT id=" + e.id + " V=" + e.vertices + " T=" + e.triangles + " P=" + e.points + " builtin=" + e.builtin);
    }

    /** "了解重建与限制" dialog: methods/papers/limits/format details moved off the main dense page (v4.1). */
    private void showDenseHelp() {
        AppLog.event("DENSE", "open help & limits dialog");
        StringBuilder b = new StringBuilder();
        b.append("这是什么\n").append("稠密网格来自真实相机画面：先用单目深度模型估计每帧深度，再与扫描位姿对齐，做体素融合（TSDF）和曲面提取（Marching Cubes）。\n\n");
        b.append("在哪生成\n").append("v5.0 支持手机本机全自动生成（MiDaS small + 对齐 + TSDF + Marching Cubes，需要数十秒，首次准备 66.8 MB 模型）——不用电脑、不联网；“本机重建 · …”就是本机结果。也可以把关键帧导出给电脑重建后导入（“已导入/内置 DEMO”），或在电脑/手机比较结果。它不是实时建图；手机端不做实时 TSDF。\n\n");
        b.append("真不真\n").append("这是真实相机画面 + 真实重建算法产出的网格（当前示例约 42,025 顶点 / 70,735 三角 / 42,025 点），不是占位模型，也不是把 780 点稀疏地图放大。\n\n");
        b.append("要了解的限制\n").append("• 单目相对尺度，非米制；距离不能当测量值。\n• 颜色来自 EuRoC 灰度相机，只有灰度，没有照片纹理。\n• 网格有噪声、孔洞、断裂与浮片，不是水密模型，不是测绘级；场景中有动态物体时更明显。\n• 深度是模型估计，不是真值；没有精度真值评测。\n• 物理 Mi 8 SE 未实测；本项目在 Android 10 / Android 15 模拟器上验证。\n\n");
        b.append("方法参考\n").append("TSDF / KinectFusion（Curless & Levoy 1996；Newcombe et al. 2011）；Marching Cubes（Lorensen & Cline 1987）；单目深度 Depth Anything V2 / MiDaS（仅电脑端，用于离线重建）。\n\n");
        b.append("文件与格式\n").append("手机外部目录：" + DenseMapStore.denseRoot(this).getAbsolutePath() + "\n每个地图：dense_meta.json + dense.xmesh（XMSH v1，优先）或 dense_mesh.ply（binary LE，x y z nx ny nz r g b）+ dense_points.ply（x y z r g b）。最大支持 65,535 顶点（当前 42,025）。\n\n");
        b.append("本示例来源（技术信息）\n").append(current == null ? "-" : current.source + "\n" + current.method + "\n" + (current.note.isEmpty() ? "" : current.note));
        TextView tv = MonoUi.text(this, b.toString(), 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        tv.setLineSpacing(dp(3), 1.15f);
        ScrollView sv = new ScrollView(this); LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(dp(18), dp(8), dp(18), dp(4)); box.addView(tv); sv.addView(box);
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert).setTitle("了解重建与限制").setView(sv)
                .setNegativeButton("关闭", null).setPositiveButton("使用帮助", new android.content.DialogInterface.OnClickListener() { @Override public void onClick(android.content.DialogInterface d, int w) { startActivity(new Intent(DenseMapActivity.this, HelpActivity.class)); } }).show();
    }

    /** v5.0: start on-device generation for the latest saved map that has captured keyframes. */
    private void openNearfield(String asset) {
        try {
            AppLog.event("NAV", "open nearfield demo from dense page asset=" + asset);
            startActivity(new Intent(DenseMapActivity.this, SpatialMapActivity.class)
                    .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV, true)
                    .putExtra(SpatialMapActivity.EXTRA_DENSE_NAV_ASSET, asset));
        } catch (Throwable t) { toast("打开近场安全路线失败：" + t); }
    }

    private void startOnDevice() {
        if (OnDeviceDenseJob.isRunning()) { toast("已有本机重建任务进行中，请稍候…"); startActivity(new Intent(this, OnDeviceDenseActivity.class)); return; }
        if (!OnDeviceDense.isAvailable()) { toast("本机重建库不可用：" + OnDeviceDense.loadErrorText()); AppLog.event("ONDEVICE", "start clicked but native unavailable"); return; }
        String mid = OnDeviceDenseJob.latestMapIdWithKeyframes(this);
        if (mid == null) { toast("还没有带关键帧的地图（v21：请先回放/扫描并保存成功，且关键帧≥2；若保存提示关键帧不足，请重试回放）"); AppLog.event("ONDEVICE","manual start: no map with keyframes (need >=2)"); return; }
        AppLog.event("ONDEVICE", "manual start from dense page map=" + mid);
        try { startActivity(new Intent(this, OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID, mid).putExtra(OnDeviceDenseActivity.EXTRA_AUTO, false)); }
        catch (Throwable t) { toast("打开本机生成失败：" + t); }
    }

    private void refreshOnDeviceUi() {
        if (onAutoBtn == null) return;
        boolean avail = OnDeviceDense.isAvailable();
        boolean auto = OnDeviceDenseJob.autoEnabled(this);
        onAutoBtn.setText("保存地图后自动本机生成：" + (auto ? "开" : "关") + "（点此切换）");
        StringBuilder b = new StringBuilder();
        if (!avail) b.append("⚠ 本机重建库不可用：").append(OnDeviceDense.loadErrorText()).append("（仍可用电脑重建包导入）\n");
        else b.append("本机重建库：").append(OnDeviceDense.friendlyVersion()).append(" · 体素网格 maxDim ").append(OnDeviceDenseJob.getMaxDim(this)).append("\n");
        if (OnDeviceDenseJob.isRunning()) { OnDeviceDenseJob.Snapshot s = OnDeviceDenseJob.snapshot(); b.append("● 正在本机生成：").append(s.stage == null ? "" : s.stage).append("（点上方按钮查看进度）\n"); }
        else { OnDeviceDenseJob.Snapshot s = OnDeviceDenseJob.snapshot(); if (s.state == OnDeviceDenseJob.SUCCESS || s.state == OnDeviceDenseJob.FAILED || s.state == OnDeviceDenseJob.CANCELLED) b.append("上次：").append(OnDeviceDenseJob.stateName(s.state)).append(s.message == null || s.message.isEmpty() ? "" : " · " + s.message).append("\n"); }
        b.append("模型：").append(OnDeviceDenseJob.modelFile(this).isFile() ? "已准备" : "首次生成时自动复制（66.8 MB）");
        onDeviceInfo.setText(b.toString());
    }

    private void openViewer() {
        if (current == null) { toast("请先选择一个稠密地图"); return; }
        try { AppLog.event("DENSE", "open 3D viewer id=" + current.id); startActivity(new Intent(this, Dense3DViewActivity.class).putExtra(Dense3DViewActivity.EXTRA_ENTRY_ID, current.id)); Log.i(TAG, "DENSE_UI_OPEN_VIEWER id=" + current.id); }
        catch (Throwable t) { toast("打开稠密 3D 失败：" + t); }
    }

    private void installDemo() {
        if (!DenseMapStore.hasBuiltin(this)) { toast("APK 未内置 dense demo 资产"); return; }
        if (busy) return; busy = true; status.setText("安装内置 DEMO 到外部 dense_maps/…");
        io.execute(new Runnable() { @Override public void run() {
            final String id = DenseMapStore.installDemo(getApplicationContext());
            runOnUiThread(new Runnable() { @Override public void run() { busy = false; if (id == null) { toast("安装 DEMO 失败"); return; } selectedId = id; toast("已安装内置 DEMO → dense_maps/" + id); refreshList(false); } });
        } });
    }

    private void deleteEntry(final DenseMapStore.Entry e) {
        if (e.builtin) { toast("内置 DEMO 不可删除；可安装副本后再删除副本"); return; }
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert).setTitle("删除稠密地图")
                .setMessage("删除外部 dense_maps/" + (e.dir == null ? e.id : e.dir.getName()) + "（" + e.vertices + " 顶点 / " + e.triangles + " 三角 / " + e.points + " 点）？\n仅删除外部稠密地图目录，不影响 mono_maps 稀疏地图与关键帧。")
                .setNegativeButton("取消", null).setPositiveButton("删除", new android.content.DialogInterface.OnClickListener() { @Override public void onClick(android.content.DialogInterface d, int w) {
                    boolean ok = DenseMapStore.delete(getApplicationContext(), e);
                    Log.i(TAG, "DENSE_UI_DELETE id=" + e.id + " ok=" + ok);
                    if (e.id.equals(selectedId)) { selectedId = null; current = null; }
                    toast(ok ? "已删除稠密地图（内置 DEMO 仍在）" : "删除失败"); refreshList(true);
                } }).show();
    }

    private void pickZip() {
        try {
            Intent i = new Intent(Intent.ACTION_OPEN_DOCUMENT); i.addCategory(Intent.CATEGORY_OPENABLE); i.setType("*/*");
            i.putExtra(Intent.EXTRA_MIME_TYPES, new String[]{"application/zip", "application/octet-stream"}); i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            startActivityForResult(i, REQ_DENSE_ZIP);
        } catch (Throwable t) { toast("无法打开文件选择器：" + t); }
    }

    @Override protected void onActivityResult(int req, int res, Intent data) {
        super.onActivityResult(req, res, data);
        if (req != REQ_DENSE_ZIP || res != RESULT_OK || data == null || data.getData() == null) return;
        final Uri uri = data.getData();
        status.setText("导入稠密地图 ZIP…（需含 dense_meta.json + dense_mesh.ply 或 dense.xmesh）");
        io.execute(new Runnable() { @Override public void run() {
            String id = null;
            try { InputStream in = getContentResolver().openInputStream(uri); if (in != null) id = DenseMapStore.importZip(getApplicationContext(), in, "zip"); } catch (Throwable t) { Log.w(TAG, "import: " + t); }
            final String fid = id;
            runOnUiThread(new Runnable() { @Override public void run() {
                if (fid == null) { toast("导入失败：ZIP 内未找到 dense_mesh.ply/dense.xmesh"); status.setText("导入失败（无 dense mesh）"); return; }
                selectedId = fid; toast("已导入稠密地图 → dense_maps/" + fid); refreshList(false); Log.i(TAG, "DENSE_UI_IMPORTED id=" + fid);
            } });
        } });
    }

    private void updateBundleInfo() {
        try {
            List<MonoMapStore.Summary> maps = MonoMapStore.listMaps(this);
            StringBuilder sb = new StringBuilder(); int withKf = 0, totalKf = 0;
            for (MonoMapStore.Summary s : maps) {
                JSONObject k = DenseMapStore.keyframeInfo(this, s.id);
                int n = k.optInt("images_on_disk", 0);
                if (n > 0) { withKf++; totalKf += n; if (withKf <= 4) sb.append("· ").append(s.id).append(" — ").append(n).append(" 张真实关键帧 · ").append(k.optInt("keyframes_json", 0)).append(" 条记录 · ").append(k.optString("source", "?")).append(k.optBoolean("has_bundle", false) ? " · 已导出 ZIP" : "").append("\n"); }
            }
            if (withKf == 0) sb.append("尚无已保存地图带关键帧：请先跑一次 v4 的离线回放（每 3 帧采集）或 live 跟踪并保存地图；保存时自动写入 mono_maps/<mapid>/keyframes/*.jpg + dense_keyframes.json。");
            else sb.append("共 ").append(withKf).append(" 张地图带关键帧 · 合计 ").append(totalKf).append(" 张真实图像；最近优先。\n");
            sb.append("导出目标：mono_maps/<mapid>/dense_recon_bundle.zip → 分享/Pull 到 PC/host；重建产物放入 dense_maps/<id>/ 或「导入稠密地图 ZIP」。");
            bundleInfo.setText(sb.toString());
        } catch (Throwable t) { bundleInfo.setText("关键帧信息读取失败：" + t); }
    }

    private void exportLatestBundle() {
        String mapId = null;
        try { for (MonoMapStore.Summary s : MonoMapStore.listMaps(this)) { JSONObject k = DenseMapStore.keyframeInfo(this, s.id); if (k.optInt("images_on_disk", 0) > 0) { mapId = s.id; break; } } } catch (Throwable ignored) {}
        if (mapId == null) { toast("还没有带关键帧的地图：请先跑 EuRoC 回放或 live 跟踪并保存地图（v4 自动采集）"); return; }
        final String id = mapId;
        status.setText("打包稠密重建包 ZIP · " + id + " …"); btnBundle.setEnabled(false);
        AppLog.event("DENSE", "export bundle requested map=" + id);
        io.execute(new Runnable() { @Override public void run() {
            final File zip = DenseMapStore.exportBundle(getApplicationContext(), id);
            final JSONObject ki = DenseMapStore.keyframeInfo(getApplicationContext(), id);
            runOnUiThread(new Runnable() { @Override public void run() {
                btnBundle.setEnabled(true);
                if (zip == null) { toast("导出失败：请确认地图目录有 keyframes 与 map.json"); status.setText("导出失败"); return; }
                status.setText("已导出：" + zip.getAbsolutePath() + " · " + String.format(Locale.US, "%.2f MB", zip.length() / 1048576.0) + " · 关键帧 " + ki.optInt("images_on_disk", 0));
                updateBundleInfo();
                Log.i(TAG, "DENSE_UI_BUNDLE_EXPORTED map=" + id + " path=" + zip.getAbsolutePath() + " bytes=" + zip.length() + " kf=" + ki.optInt("images_on_disk", 0));
                AppLog.event("DENSE", "bundle exported map=" + id + " bytes=" + zip.length() + " keyframes=" + ki.optInt("images_on_disk", 0));
                try {
                    LinearLayout box = new LinearLayout(DenseMapActivity.this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(dp(16), dp(8), dp(16), 0);
                    TextView tv = MonoUi.text(DenseMapActivity.this, "稠密重建包 ZIP 已生成：\n" + zip.getAbsolutePath() + "\n\n" + String.format(Locale.US, "%.2f MB", zip.length() / 1048576.0) + " · 真实关键帧 " + ki.optInt("images_on_disk", 0) + " 张 + dense_keyframes.json + map.json + map.ply + map_points.csv + calibration.json + README_DENSE_RECON.md\n\n下一步：分享/Pull 到 PC 跑 host TSDF + Marching Cubes（task25/26），再把 dense_maps/<id>/ 导入本页「稠密地图库」；也可回到「稠密重建」→「在本机自动生成稠密地图」在手机本机生成（较慢、非实时）。", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
                    tv.setLineSpacing(dp(2), 1.13f); box.addView(tv);
                    new AlertDialog.Builder(DenseMapActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("导出成功 · 稠密重建包").setView(box).setNegativeButton("关闭", null)
                            .setPositiveButton("分享 ZIP", new android.content.DialogInterface.OnClickListener() { @Override public void onClick(android.content.DialogInterface d, int w) { shareZip(zip); } }).show();
                } catch (Throwable t) { Log.w(TAG, "dialog: " + t); }
            } });
        } });
    }

    private void shareZip(File zip) {
        try {
            Uri uri = XunjingFileProvider.uriForFile(this, zip);
            Intent send = new Intent(Intent.ACTION_SEND); send.setType("application/zip"); send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, "稠密重建包 · " + zip.getParentFile().getName());
            send.setClipData(ClipData.newUri(getContentResolver(), "稠密重建包", uri)); send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Log.i(TAG, "DENSE_BUNDLE_SHARE uri=" + uri);
            startActivity(Intent.createChooser(send, "分享稠密重建包 ZIP"));
        } catch (Throwable t) { Log.w(TAG, "shareZip: " + t); toast("分享失败：" + t); }
    }

    private void toast(final String s) { runOnUiThread(new Runnable() { @Override public void run() { Toast.makeText(DenseMapActivity.this, s, Toast.LENGTH_SHORT).show(); } }); }
    @Override protected void onResume() { super.onResume(); try { refreshList(false); } catch (Throwable ignored) {} try { refreshOnDeviceUi(); } catch (Throwable ignored) {} }
    @Override protected void onDestroy() { try { io.shutdownNow(); } catch (Throwable ignored) {} super.onDestroy(); }
}
