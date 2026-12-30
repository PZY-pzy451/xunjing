package com.xunjing.slam;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ProgressBar;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.File;
import java.util.Locale;

/**
 * v5.0 on-device dense generation page: shows real preparation/native stage progress, elapsed
 * time, cancel/stop, error + retry, and on success auto-opens the dense 3D viewer
 * (Dense3DViewActivity).  All numbers come from the native JSON / progress.txt; nothing is faked.
 */
public final class OnDeviceDenseActivity extends Activity implements OnDeviceDenseJob.Listener {
    private static final String TAG = "OnDeviceDense";
    public static final String EXTRA_MAP_ID = "map_id";
    public static final String EXTRA_AUTO = "auto_open";
    private final Handler ui = new Handler(Looper.getMainLooper());
    private TextView big, stageTv, detailTv, elapsedTv, errTv, noteTv;
    private ProgressBar bar;
    private Button cancelBtn, retryBtn, openBtn, backBtn, mapBtn, semBtn;
    private String mapId = "";
    private boolean autoOpen = true, autoOpened = false;
    private int lastState = -2;
    private String lastEntry = "";

    private final Runnable tick = new Runnable() {
        @Override public void run() {
            render();
            ui.postDelayed(this, 300);
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        mapId = getIntent() == null ? "" : getIntent().getStringExtra(EXTRA_MAP_ID);
        autoOpen = getIntent() == null || getIntent().getBooleanExtra(EXTRA_AUTO, true);
        AppLog.event("ONDEVICE", "open generation page map=" + mapId + " autoOpen=" + autoOpen + " native=" + OnDeviceDense.version() + " available=" + OnDeviceDense.isAvailable());
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        setContentView(buildUi());
        startOrBind();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackground(MonoUi.gradientBg());
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setPadding(dp(12), dp(10), dp(12), dp(28));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        backBtn = MonoUi.small(this, "‹ 返回"); backBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(backBtn);
        top.addView(MonoUi.title(this, "本机生成稠密地图", 19, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        c.addView(top);
        // v26: step 2 context + next-step buttons to the result pages on success.
        MonoUi.addTop(this, c, UiFlow.stepLabel(this, 1), 8);
        LinearLayout flow = UiFlow.steps(this, 1);
        flow.setContentDescription("ondevice_steps");
        MonoUi.addTop(this, c, flow, 4);
        TextView intro = MonoUi.text(this, "不用电脑：手机在本机完成 深度估计 → 对齐 → TSDF 融合 → 三维网格，然后自动打开 3D。首次会准备约 66.8 MB 的深度模型（只需一次）。生成期间请保持 App 在前台，不要锁屏。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(dp(2), 1.15f); MonoUi.addTop(this, c, intro, 4);

        LinearLayout card = MonoUi.card(this);
        big = MonoUi.title(this, "准备中…", 22, getColor(R.color.studio_text));
        MonoUi.addTop(this, card, big, 4);
        stageTv = MonoUi.bold(this, "", 13, getColor(R.color.studio_teal)); stageTv.setLineSpacing(dp(2), 1.14f);
        MonoUi.addTop(this, card, stageTv, 8);
        bar = new ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal); bar.setIndeterminate(true); bar.setIndeterminateTintList(android.content.res.ColorStateList.valueOf(getColor(R.color.studio_teal)));
        LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(8)); blp.topMargin = dp(10); blp.bottomMargin = dp(6); card.addView(bar, blp);
        elapsedTv = MonoUi.mono(this, "", 10, getColor(R.color.studio_muted)); MonoUi.addTop(this, card, elapsedTv, 2);
        detailTv = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT); detailTv.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, card, detailTv, 8);
        errTv = MonoUi.text(this, "", 10.5f, getColor(R.color.studio_red), Typeface.DEFAULT); errTv.setLineSpacing(dp(2), 1.15f); MonoUi.addTop(this, card, errTv, 6);
        noteTv = MonoUi.text(this, "进度来自本机重建引擎的真实阶段；耗时/顶点/三角/点数均为本机实测。结果有噪声/孔洞、非米制、非水密；不会用内置或电脑模型冒充本机生成。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT); noteTv.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, card, noteTv, 8);
        MonoUi.addTop(this, c, card, 8);

        LinearLayout btns = new LinearLayout(this); btns.setOrientation(LinearLayout.HORIZONTAL);
        cancelBtn = MonoUi.pill(this, "停止本机生成", false); cancelBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { cancelJob(); } });
        retryBtn = MonoUi.pill(this, "重试", true); retryBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { retry(); } });
        openBtn = MonoUi.pill(this, "打开三维地图", true); openBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openViewer(); } });
        MonoUi.addRow(this, c, 6, cancelBtn, retryBtn, openBtn);
        mapBtn = MonoUi.small(this, "查看地图结果"); mapBtn.setContentDescription("ondevice_open_world");
        mapBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openMapResult(); } });
        semBtn = MonoUi.small(this, "语义地图"); semBtn.setContentDescription("ondevice_open_semantic");
        semBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openSemantic(); } });
        MonoUi.addRow(this, c, 5, mapBtn, semBtn);
        mapBtn.setVisibility(View.GONE); semBtn.setVisibility(View.GONE);
        TextView steps = MonoUi.text(this, "流程：① 准备模型与关键帧 → ② 本机深度/对齐/TSDF/网格 → ③ 保存到稠密地图库 → ④ 打开 3D（实体/点云/线框）\n返回：本机重建会在后台继续；完成后在「稠密重建」列表出现。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT); steps.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, c, steps, 8);

        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) { sv.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom()); return in; }
        });
        return root;
    }

    private void startOrBind() {
        if (mapId == null || mapId.isEmpty()) mapId = OnDeviceDenseJob.latestMapIdWithKeyframes(this);
        if (OnDeviceDenseJob.isRunning()) {
            AppLog.event("ONDEVICE", "bind to running job state=" + OnDeviceDenseJob.stateName(OnDeviceDenseJob.snapshot().state) + " map=" + OnDeviceDenseJob.snapshot().mapId);
            OnDeviceDenseJob.setListener(this); render(); return;
        }
        if (mapId == null || mapId.isEmpty()) {
            lastState = OnDeviceDenseJob.FAILED; big.setText("还没有可用的地图"); stageTv.setText("请先完成一次扫描/回放并保存地图（会自动采集关键帧）"); errTv.setText("没有找到带关键帧的地图。返回主界面 → 更多 → 离线回放演示（EuRoC），结束后会自动保存 37 张关键帧。"); render(); return;
        }
        if (!OnDeviceDense.isAvailable()) {
            lastState = OnDeviceDenseJob.FAILED; big.setText("本机重建库未就绪"); stageTv.setText("libdense_ondevice.so 不可用"); errTv.setText("原因：" + OnDeviceDense.loadErrorText() + "\n请确认 APK 含本机重建库；原地图与关键帧不受影响。也可仍用「导出重建包」在电脑重建。"); render(); return;
        }
        OnDeviceDenseJob.setListener(this);
        OnDeviceDenseJob.start(this, mapId, autoOpen);
        render();
    }

    @Override public void onOnDeviceState() { runOnUiThread(new Runnable() { @Override public void run() { render(); } }); }

    private void render() {
        if (big == null) return;
        OnDeviceDenseJob.Snapshot s = OnDeviceDenseJob.snapshot();
        boolean active = s.state == OnDeviceDenseJob.PREPARING || s.state == OnDeviceDenseJob.RUNNING || s.state == OnDeviceDenseJob.REGISTERING;
        long now = SystemClock.elapsedRealtime();
        long elapsed = s.startedAtMs > 0 ? ((s.finishedAtMs > 0 ? s.finishedAtMs : now) - s.startedAtMs) : 0;
        String elapsedStr = String.format(Locale.US, "已用 %.1f s", elapsed / 1000.0);
        if (active) elapsedTv.setText(elapsedStr + (s.state == OnDeviceDenseJob.RUNNING ? " · 本机重建运行中…" : "")); else elapsedTv.setText(s.startedAtMs > 0 ? ("总耗时 " + String.format(Locale.US, "%.1f s", elapsed / 1000.0)) : "");
        bar.setVisibility(active ? View.VISIBLE : View.GONE);
        errTv.setVisibility(View.GONE); errTv.setText("");
        retryBtn.setVisibility(View.GONE); openBtn.setVisibility(View.GONE);
        if (mapBtn != null) mapBtn.setVisibility(View.GONE);
        if (semBtn != null) semBtn.setVisibility(View.GONE);
        cancelBtn.setVisibility(active ? View.VISIBLE : View.GONE);
        cancelBtn.setEnabled(active && !s.cancelRequested);
        cancelBtn.setText(s.cancelRequested ? "正在停止…" : "停止本机生成");
        String st = s.stage == null ? "" : s.stage;
        switch (s.state) {
            case OnDeviceDenseJob.PREPARING:
                big.setText("正在准备…"); big.setTextColor(getColor(R.color.studio_teal));
                stageTv.setText(st.isEmpty() ? "准备模型与关键帧…" : st);
                if (st.contains("模型") && s.modelTotal > 0) stageTv.setText(String.format(Locale.US, "准备深度模型：%.1f / 63.7 MB（仅首次）…", s.modelDone / 1048576.0));
                detailTv.setText("在地图上：" + s.mapId + "\n关键帧会在后台复制到临时数据集；深度模型只复制一次，以后直接复用。\nTSDF 分辨率 " + s.maxDim + "（128/160/192；在 Stream 高级选项切换）" + (s.framesRequested > 0 ? " · 稠密输入 " + s.framesUsed + "/" + s.framesRequested + " 帧（" + s.framesSource + "）" : ""));
                break;
            case OnDeviceDenseJob.RUNNING:
                big.setText("正在本机生成…"); big.setTextColor(getColor(R.color.studio_teal));
                stageTv.setText(st.isEmpty() ? "本机重建中：深度推理 → 对齐 → TSDF → 网格…" : st);
                detailTv.setText("无需电脑、无需上传。原生引擎在同一进程内运行（MiDaS small → 对齐 → TSDF → Marching Cubes）。\nTSDF 分辨率 " + s.maxDim + " · 稠密输入 " + s.framesUsed + "/" + s.framesRequested + " 帧（" + (s.framesSource == null || s.framesSource.isEmpty() ? "…" : s.framesSource) + "；原地图保留全部关键帧）。\n请保持前台；结果会自动保存并打开 3D。");
                break;
            case OnDeviceDenseJob.REGISTERING:
                big.setText("正在保存…"); big.setTextColor(getColor(R.color.studio_teal));
                stageTv.setText(st.isEmpty() ? "保存稠密地图并注册…" : st);
                detailTv.setText("写入 dense_maps/ondevice_" + s.mapId + " 并更新元数据。");
                break;
            case OnDeviceDenseJob.SUCCESS:
                big.setText("本机生成成功"); big.setTextColor(getColor(R.color.studio_green));
                stageTv.setText(st.isEmpty() ? "完成" : st);
                JSONObject r = s.result;
                StringBuilder d = new StringBuilder();
                d.append(s.message == null ? "" : s.message).append("\n");
                if (r != null) {
                    long ms = r.optLong("ms", 0), dm = r.optLong("depth_ms", 0), am = r.optLong("align_ms", 0), tm = r.optLong("tsdf_ms", 0), mm = r.optLong("mc_ms", 0);
                    d.append("关键帧 ").append(r.optInt("used_frames", r.optInt("keyframes", 0))).append(" 张");
                    if (s.framesRequested > s.framesUsed) d.append("（输入 ").append(s.framesRequested).append(" 帧，稠密均匀抽样 ").append(s.framesUsed).append(" 帧；原地图保留全部，语义/3DGS 仍用全部）");
                    d.append(" · TSDF ").append(s.maxDim);
                    if (r.has("voxel_size_units")) d.append(" · voxel ").append(String.format(Locale.US, "%.4f", r.optDouble("voxel_size_units"))).append(" units");
                    d.append("\n真实分阶段：深度 ").append(dm).append(" ms · 对齐 ").append(am).append(" ms · TSDF ").append(tm).append(" ms · 网格 ").append(mm).append(" ms · 总计 ").append(ms > 0 ? ms : elapsed).append(" ms\n");
                }
                d.append("来源：本机自动重建（on-device）· 已保存到稠密地图库；可随时删除/重开。\n生成结果有噪声/孔洞、灰度、相对尺度（非米制）、非水密；不是电脑重建或内置示例资产。");
                detailTv.setText(d.toString());
                retryBtn.setVisibility(View.VISIBLE); retryBtn.setText("重新生成");
                openBtn.setVisibility(View.VISIBLE);
                if (mapBtn != null) mapBtn.setVisibility(View.VISIBLE);
                if (semBtn != null) semBtn.setVisibility(View.VISIBLE);
                if (autoOpen && !s.cancelRequested && !autoOpened && s.entryId != null && !s.entryId.isEmpty()) {
                    autoOpened = true;
                    AppLog.event("ONDEVICE", "auto open 3D viewer entry=" + s.entryId);
                    openViewerFor(s.entryId);
                }
                break;
            case OnDeviceDenseJob.FAILED:
                big.setText("生成失败"); big.setTextColor(getColor(R.color.studio_red));
                stageTv.setText(st.isEmpty() ? "未生成" : st);
                errTv.setVisibility(View.VISIBLE); errTv.setText((s.error == null || s.error.isEmpty() ? "未知错误" : s.error) + "\n\n原地图与关键帧已保留；可点「重试」，或回到稠密重建用「导出重建包」在电脑重建。");
                detailTv.setText("地图：" + s.mapId + "\n" + (s.error != null && s.error.contains("不可用") ? "" : "失败不会删除原地图；也不会把内置/电脑资产显示成本机结果。"));
                retryBtn.setVisibility(View.VISIBLE); retryBtn.setText("重试");
                break;
            case OnDeviceDenseJob.CANCELLED:
                big.setText("已停止"); big.setTextColor(getColor(R.color.studio_muted));
                stageTv.setText("本机重建未开始（已取消）");
                errTv.setVisibility(View.VISIBLE); errTv.setText((s.message == null ? "" : s.message));
                retryBtn.setVisibility(View.VISIBLE); retryBtn.setText("重新生成");
                detailTv.setText("地图：" + s.mapId);
                break;
            default:
                big.setText("准备中…"); stageTv.setText("等待开始…");
                detailTv.setText("地图：" + mapId);
                break;
        }
        if (s.state != lastState) { lastState = s.state; AppLog.event("ONDEVICE", "ui state=" + OnDeviceDenseJob.stateName(s.state) + " map=" + s.mapId + " stage=" + s.stage + " entry=" + s.entryId); }
    }

    private void openViewer() {
        OnDeviceDenseJob.Snapshot s = OnDeviceDenseJob.snapshot();
        if (s.entryId == null || s.entryId.isEmpty()) { toast("还没有生成结果"); return; }
        openViewerFor(s.entryId);
    }
    private void openViewerFor(String entry) {
        try { startActivity(new Intent(this, Dense3DViewActivity.class).putExtra(Dense3DViewActivity.EXTRA_ENTRY_ID, entry)); }
        catch (Throwable t) { toast("打开 3D 失败：" + t); }
    }
    private String worldIdForResult() {
        OnDeviceDenseJob.Snapshot s = OnDeviceDenseJob.snapshot();
        if (s != null && s.mapId != null && !s.mapId.isEmpty()) return s.mapId;
        return mapId == null ? "" : mapId;
    }
    private void openMapResult() {
        String wid = worldIdForResult();
        try {
            // v26 flow: 查看地图结果 → 地图结果页（最新结果/历史）→「打开地图」→ WorldDetail.
            AppLog.event("ONDEVICE", "ui open map result page map=" + wid);
            startActivity(new Intent(this, WorldMapActivity.class));
        } catch (Throwable t) { toast("无法打开地图结果：" + t); }
    }
    private void openSemantic() {
        String wid = worldIdForResult();
        if (wid.isEmpty()) { toast("尚无可关联的地图；生成成功后再试"); return; }
        try { SemanticMapActivity.launch(this, wid, wid); }
        catch (Throwable t) { toast("无法打开语义地图：" + t); }
    }

    private void cancelJob() {
        OnDeviceDenseJob.requestCancel(this);
        AppLog.event("ONDEVICE", "ui cancel clicked");
        render();
    }
    private void retry() {
        autoOpened = false; lastState = -2;
        AppLog.event("ONDEVICE", "ui retry map=" + mapId);
        if (OnDeviceDenseJob.isRunning()) { render(); return; }
        if (!OnDeviceDense.isAvailable()) { render(); return; }
        if (mapId == null || mapId.isEmpty()) mapId = OnDeviceDenseJob.latestMapIdWithKeyframes(this);
        OnDeviceDenseJob.start(this, mapId, autoOpen);
        render();
    }

    private void toast(final String s) { runOnUiThread(new Runnable() { @Override public void run() { Toast.makeText(OnDeviceDenseActivity.this, s, Toast.LENGTH_SHORT).show(); } }); }

    @Override public void onBackPressed() {
        if (OnDeviceDenseJob.isRunning()) toast("本机重建会在后台继续；完成后可在「稠密重建」列表查看");
        AppLog.event("ONDEVICE", "back from generation page running=" + OnDeviceDenseJob.isRunning());
        super.onBackPressed();
    }
    @Override protected void onResume() { super.onResume(); OnDeviceDenseJob.setListener(this); ui.removeCallbacks(tick); ui.post(tick); }
    @Override protected void onPause() { ui.removeCallbacks(tick); OnDeviceDenseJob.clearListener(this); super.onPause(); }
    @Override protected void onDestroy() { ui.removeCallbacks(tick); OnDeviceDenseJob.clearListener(this); super.onDestroy(); }
}
