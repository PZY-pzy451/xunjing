package com.xunjing.slam;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.ClipData;
import android.content.Context;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.TextUtils;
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

import java.io.File;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v29-C 3DGSx v1 — derived Gaussian splat builder + GLES point-sprite viewer.
 *
 * <p>Entry: {@link #launch(Context, String, String)} or extras {@link #EXTRA_MAP_ID} /
 * {@link #EXTRA_WORLD_ID}. Locates dense output under dense_maps/ondevice_&lt;mapId&gt;, builds
 * gaussians.gsx + gaussians_meta.json + standard 3DGS PLY into worlds/&lt;worldId&gt;/ on a
 * background thread, then displays the splats in {@link GaussianGLView}.
 *
 * <p><b>This is a DERIVED splat visualisation, NOT trained 3DGS; no PSNR/novel-view claim.</b>
 */
public final class Gaussian3DViewActivity extends Activity {
    private static final String TAG = "Gaussian3DView";
    public static final String EXTRA_MAP_ID = "map_id";
    public static final String EXTRA_WORLD_ID = "world_id";

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private GaussianGLView gl;
    private TextView infoText, stateText, countsText, fpsText, helpContent;
    private Button rebuildBtn, exportBtn, autoBtn, helpToggle;
    private ScrollView helpScroll;
    private String mapId = "", worldId = "";
    private boolean building = false;
    private boolean helpOpen = false;
    private GaussianSplatBuilder.Result lastResult;
    private int tickCount = 0;

    /** Launch 3DGSx for a map/world. mapId may be ondevice_<id> or <id>; worldId defaults to mapId. */
    public static void launch(Context ctx, String mapId, String worldId) {
        Intent i = new Intent(ctx, Gaussian3DViewActivity.class);
        i.putExtra(EXTRA_MAP_ID, mapId == null ? "" : mapId);
        i.putExtra(EXTRA_WORLD_ID, worldId == null ? "" : worldId);
        if (!(ctx instanceof Activity)) i.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
        ctx.startActivity(i);
    }

    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (gl != null) {
                float f = gl.getFps();
                fpsText.setText(String.format(Locale.US, "GLES %.1f FPS", f));
                if (++tickCount % 4 == 0 && f > 0) {
                    Log.i(TAG, String.format(Locale.US, "GS3D_FPS fps=%.1f count=%d glBytes=%d note=%s", f, gl.getCount(), gl.getGlBytes(), gl.getGlNote()));
                }
            }
            ui.postDelayed(this, 500);
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        Intent it = getIntent();
        mapId = it == null ? "" : it.getStringExtra(EXTRA_MAP_ID);
        worldId = it == null ? "" : it.getStringExtra(EXTRA_WORLD_ID);
        if (mapId == null) mapId = "";
        if (worldId == null) worldId = "";
        mapId = GaussianSplatStore.normalizeMapId(mapId);
        worldId = GaussianSplatStore.normalizeMapId(worldId);
        if (worldId.isEmpty()) worldId = mapId;
        if (mapId.isEmpty()) mapId = worldId;
        setContentView(buildUi());
        Log.i(TAG, "GS3D_VIEW open map=" + mapId + " world=" + worldId);
        try { AppLog.event("GS3D", "view open map=" + mapId + " world=" + worldId); } catch (Throwable ignored) {}
        GaussianSplatStore.Inputs in = GaussianSplatStore.resolveInputs(this, mapId, worldId);
        if (!in.usable()) {
            onNoDense(in);
        } else {
            startBuild();
        }
    }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackgroundColor(Color.parseColor("#071219"));
        gl = new GaussianGLView(this);
        root.addView(gl, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        // -------- top overlay: back / title / FPS / info / counts
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.VERTICAL);
        top.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 8), MonoUi.dp(this, 12), MonoUi.dp(this, 8));
        top.setBackground(new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[]{0xF2071219, 0x66071219}));
        LinearLayout tr = new LinearLayout(this); tr.setOrientation(LinearLayout.HORIZONTAL); tr.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回");
        back.setContentDescription("gs3d_back");
        back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        tr.addView(back);
        TextView title = MonoUi.title(this, "3DGSx · 高斯泼溅", 15, getColor(R.color.studio_text));
        title.setSingleLine(true); title.setEllipsize(TextUtils.TruncateAt.END);
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 7);
        tr.addView(title, tlp);
        fpsText = MonoUi.mono(this, "GLES -- FPS", 9.5f, getColor(R.color.studio_teal));
        tr.addView(fpsText);
        top.addView(tr);
        infoText = MonoUi.text(this, "派生式 3DGSx · 尚未构建 · 非训练型3DGS / 无PSNR", 9.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        infoText.setLineSpacing(MonoUi.dp(this, 1), 1.12f);
        infoText.setContentDescription("gs3d_info");
        MonoUi.addTop(this, top, infoText, 5);
        countsText = MonoUi.mono(this, "非训练型 3DGS · 由稠密几何派生 · VO 相对单位（非米制）", 8.4f, getColor(R.color.studio_muted));
        countsText.setLineSpacing(MonoUi.dp(this, 1), 1.12f);
        MonoUi.addTop(this, top, countsText, 2);
        root.addView(top, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP));

        // -------- bottom overlay: state, actions, help (collapsible)
        LinearLayout bottom = new LinearLayout(this); bottom.setOrientation(LinearLayout.VERTICAL);
        bottom.setPadding(MonoUi.dp(this, 10), MonoUi.dp(this, 5), MonoUi.dp(this, 10), MonoUi.dp(this, 10));
        bottom.setBackground(new GradientDrawable(GradientDrawable.Orientation.BOTTOM_TOP, new int[]{0xF2071219, 0x00071219}));
        stateText = MonoUi.mono(this, "准备构建…", 8.8f, getColor(R.color.studio_teal));
        stateText.setLineSpacing(MonoUi.dp(this, 1), 1.1f);
        stateText.setContentDescription("gs3d_state");
        bottom.addView(stateText);
        rebuildBtn = MonoUi.pill(this, "重建 3DGSx", true);
        rebuildBtn.setContentDescription("gs3d_rebuild");
        rebuildBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startBuild(); } });
        exportBtn = MonoUi.small(this, "导出/转发 3DGS PLY");
        exportBtn.setContentDescription("gs3d_export_ply");
        exportBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportPly(); } });
        LinearLayout row1 = new LinearLayout(this); row1.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams r1a = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        LinearLayout.LayoutParams r1b = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.25f); r1b.leftMargin = MonoUi.dp(this, 6);
        row1.addView(rebuildBtn, r1a); row1.addView(exportBtn, r1b);
        MonoUi.addTop(this, bottom, row1, 4);
        Button reset = MonoUi.small(this, "重置视角");
        reset.setContentDescription("gs3d_reset_view");
        reset.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gl.resetView(); } });
        autoBtn = MonoUi.small(this, "自动旋转：开");
        autoBtn.setContentDescription("gs3d_auto_rotate");
        autoBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            gl.setAutoRotate(!gl.autoRotate);
            autoBtn.setText("自动旋转：" + (gl.autoRotate ? "开" : "关"));
        } });
        LinearLayout row2 = new LinearLayout(this); row2.setOrientation(LinearLayout.HORIZONTAL);
        LinearLayout.LayoutParams r2a = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        LinearLayout.LayoutParams r2b = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); r2b.leftMargin = MonoUi.dp(this, 6);
        row2.addView(reset, r2a); row2.addView(autoBtn, r2b);
        MonoUi.addTop(this, bottom, row2, 4);
        helpToggle = MonoUi.small(this, "▸ 说明与限制");
        helpToggle.setContentDescription("gs3d_help_toggle");
        helpToggle.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setHelpOpen(!helpOpen); } });
        MonoUi.addTop(this, bottom, helpToggle, 4);
        helpContent = MonoUi.text(this, helpText(), 8.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        helpContent.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        helpScroll = new ScrollView(this);
        helpScroll.addView(helpContent, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        helpScroll.setVisibility(View.GONE);
        LinearLayout.LayoutParams hlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, MonoUi.dp(this, 210)); hlp.topMargin = MonoUi.dp(this, 4);
        bottom.addView(helpScroll, hlp);
        root.addView(bottom, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM));

        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                top.setPadding(MonoUi.dp(Gaussian3DViewActivity.this, 12), in.getSystemWindowInsetTop() + MonoUi.dp(Gaussian3DViewActivity.this, 6), MonoUi.dp(Gaussian3DViewActivity.this, 12), MonoUi.dp(Gaussian3DViewActivity.this, 8));
                bottom.setPadding(MonoUi.dp(Gaussian3DViewActivity.this, 10), MonoUi.dp(Gaussian3DViewActivity.this, 4), MonoUi.dp(Gaussian3DViewActivity.this, 10), in.getSystemWindowInsetBottom() + MonoUi.dp(Gaussian3DViewActivity.this, 10));
                return in;
            }
        });
        return root;
    }

    private String helpText() {
        return "3DGSx v1 是【派生式高斯泼溅】，不是训练型 3DGS。\n"
                + "• 来源：优先 dense_mesh.ply，按三角形面积加权采样（位置/RGB/法线重心插值）；无 mesh 时退回 dense_points.ply。目标数 min(80,000, max(30,000, 三角数×2))（AVD 29,115 三角→58,230）。\n"
                + "• 每 splat：单尺度各向同性 0.4×sqrt(局部三角面积)（按场景包围盒对角 clamp）；不透明度 0.85–0.95；四元数把本地 +Z 对齐法线；点云 fallback 用径向法线/固定尺度/identity 旋转。\n"
                + "• 没有做：多视角照片优化、致密化/剪枝、各向异性协方差学习、球谐 SH、新视角合成；没有 PSNR/LPIPS 评估。查看器是 GLES2 point sprite + 径向高斯 alpha 的近似泼溅（加性混合，不做协方差投影/深度排序），不是训练型 3DGS 渲染器。\n"
                + "• 稠密网格的空洞、分辨率、噪声会原样继承，不补洞；VO 相对单位（非米制）；不可用于测绘/导航安全。\n"
                + "• 导出：gaussians_3dgs.ply（binary_little_endian 标准 3DGS 字段 x,y,z,nx,ny,nz,f_dc_0..2,opacity=logit,scale_0..2=log,rot_0..3 单位四元数；无 f_rest/SH）。f_dc=(rgb/255−0.5)/0.28209479；未在 gsplat/SuperSplat 实测导入，外部工具兼容性未验证。\n"
                + "• 文件：worlds/<worldId>/gaussians.gsx、gaussians_3dgs.ply、gaussians_meta.json。派生自本机稠密输出，无训练权重；研究/演示用途。\n"
                + "• 未验证：arm64/真机性能；PLY 外部导入；新视角质量。";
    }

    private void setHelpOpen(boolean open) {
        helpOpen = open;
        helpScroll.setVisibility(open ? View.VISIBLE : View.GONE);
        helpToggle.setText(open ? "▾ 说明与限制" : "▸ 说明与限制");
    }

    private void onNoDense(GaussianSplatStore.Inputs in) {
        String msg = "未找到稠密结果。请先到「地图结果 → 3D 查看」生成或打开稠密（需要 dense_mesh.ply 或 dense_points.ply），再回来建 3DGSx。";
        infoText.setText("派生式 3DGSx · 暂无稠密 · 非训练型3DGS / 无PSNR");
        stateText.setText("暂无稠密结果：请先生成稠密，再重建 3DGSx");
        countsText.setText((in.denseDir == null ? "dense_maps/ondevice_" + mapId : in.denseDir.getAbsolutePath()));
        exportBtn.setEnabled(false);
        Log.w(TAG, "GS3D_VIEW no_dense map=" + mapId + " world=" + worldId + " denseDir=" + (in.denseDir == null ? "" : in.denseDir.getAbsolutePath()));
        try { AppLog.event("GS3D", "view no_dense map=" + mapId + " world=" + worldId); } catch (Throwable ignored) {}
        Toast.makeText(this, "暂无稠密结果：请先生成稠密", Toast.LENGTH_LONG).show();
    }

    private void startBuild() {
        if (building) { Toast.makeText(this, "正在构建 3DGSx…", Toast.LENGTH_SHORT).show(); return; }
        building = true;
        setBusy(true);
        stateText.setText("正在构建 3DGSx…");
        Log.i(TAG, "GS3D_VIEW rebuild map=" + mapId + " world=" + worldId);
        try { AppLog.event("GS3D", "ui rebuild map=" + mapId + " world=" + worldId); } catch (Throwable ignored) {}
        final Context app = getApplicationContext();
        io.execute(new Runnable() {
            @Override public void run() {
                GaussianSplatBuilder.Result r;
                try {
                    r = GaussianSplatBuilder.build(app, mapId, worldId, new GaussianSplatBuilder.Progress() {
                        @Override public void onProgress(final String stage, final int done, final int total) {
                            ui.post(new Runnable() { @Override public void run() {
                                if (isFinishing() || isDestroyed()) return;
                                if (stage == null) return;
                                stateText.setText(total > 0 ? ("正在构建 3DGSx… " + stage + (done > 0 ? "  " + done + "/" + total : "")) : ("正在构建 3DGSx… " + stage));
                            } });
                        }
                    });
                } catch (Throwable t) {
                    r = new GaussianSplatBuilder.Result();
                    r.error = "构建异常：" + t;
                    Log.e(TAG, "GS3D_BUILD exception", t);
                }
                final GaussianSplatBuilder.Result fr = r;
                runOnUiThread(new Runnable() { @Override public void run() {
                    if (isFinishing() || isDestroyed()) return;
                    onBuilt(fr);
                } });
            }
        });
    }

    private void onBuilt(GaussianSplatBuilder.Result r) {
        building = false;
        lastResult = r;
        if (!r.ok) {
            setBusy(false);
            exportBtn.setEnabled(false);
            stateText.setText("构建失败：" + (r.error == null ? "未知错误" : r.error));
            infoText.setText("派生式 3DGSx · 构建失败 · 非训练型3DGS / 无PSNR");
            Log.e(TAG, "GS3D_BUILD ui fail: " + r.error);
            Toast.makeText(this, "3DGSx 构建失败：" + r.error, Toast.LENGTH_LONG).show();
            return;
        }
        gl.setSplats(r.splats);
        String src = r.source == null ? "" : r.source;
        infoText.setText("派生式 3DGSx · " + String.format(Locale.US, "%,d", r.splats.count) + " 个高斯 · 来源 " + src + " · 非训练型3DGS / 无PSNR");
        long gsxB = r.gsxFile == null ? 0 : r.gsxFile.length();
        long plyB = r.plyFile == null ? 0 : r.plyFile.length();
        countsText.setText(String.format(Locale.US, "派生式 · %s · 目标 %,d · %d 顶点 / %d 三角%s · 构建 %d ms", src, r.targetCount, r.sourceVertices, r.sourceTriangles, r.splats.fallbackPoints ? "（点云 fallback）" : "", r.buildMs));
        stateText.setText(String.format(Locale.US, "就绪 · 构建 %d ms · gsx %.2f MB · PLY %.2f MB · 单指旋转 / 双指缩放 / 双击重置", r.buildMs, gsxB / 1048576.0, plyB / 1048576.0));
        setBusy(false);
        Log.i(TAG, "GS3D_BUILD ui done count=" + r.splats.count + " source=" + src + " gsx=" + gsxB + "B ply=" + plyB + "B ms=" + r.buildMs);
        try { AppLog.event("GS3D", "ui built count=" + r.splats.count + " source=" + src + " ms=" + r.buildMs); } catch (Throwable ignored) {}
        Toast.makeText(this, "3DGSx 已构建：" + String.format(Locale.US, "%,d", r.splats.count) + " 个派生高斯", Toast.LENGTH_SHORT).show();
    }

    private void setBusy(boolean busy) {
        rebuildBtn.setEnabled(!busy);
        exportBtn.setEnabled(!busy && lastResult != null && lastResult.ok && lastResult.plyFile != null && lastResult.plyFile.isFile());
        if (busy) exportBtn.setEnabled(false);
    }

    private void exportPly() {
        GaussianSplatBuilder.Result r = lastResult;
        if (r == null || !r.ok || r.plyFile == null || !r.plyFile.isFile()) {
            Toast.makeText(this, "还没有可导出的 3DGS PLY，请先构建", Toast.LENGTH_SHORT).show();
            return;
        }
        final File f = r.plyFile;
        try {
            Uri uri = XunjingFileProvider.uriForFile(this, f);
            Intent send = new Intent(Intent.ACTION_SEND);
            send.setType("application/octet-stream");
            send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, "3DGSx derived Gaussian PLY");
            send.putExtra(Intent.EXTRA_TEXT, "Xunjing 3DGSx derived Gaussian splats (NOT trained 3DGS; no PSNR). " + String.format(Locale.US, "%,d", r.splats.count) + " splats from " + r.source + ".");
            send.setClipData(ClipData.newUri(getContentResolver(), "3DGS PLY", uri));
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Log.i(TAG, "GS3D_EXPORT share ply=" + f.getName() + " bytes=" + f.length() + " uri=" + uri);
            try { AppLog.event("GS3D", "export share ply=" + f.getAbsolutePath() + " bytes=" + f.length()); } catch (Throwable ignored) {}
            startActivity(Intent.createChooser(send, "导出/转发 3DGS PLY"));
        } catch (ActivityNotFoundException anf) {
            showExportPath(f, "没有可用的分享应用；PLY 已保存在：");
        } catch (Throwable t) {
            Log.w(TAG, "GS3D_EXPORT share failed: " + t);
            showExportPath(f, "无法调起分享（" + t.getMessage() + "）；PLY 路径：");
        }
    }

    private void showExportPath(final File f, String prefix) {
        final String path = f.getAbsolutePath();
        String msg = prefix + "\n\n" + path + "\n\n" + String.format(Locale.US, "%,d", f.length()) + " bytes · 可在文件管理器/日志中取用。";
        new android.app.AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("3DGS PLY 已导出")
                .setMessage(msg)
                .setPositiveButton("知道了", null)
                .setNeutralButton("复制路径", new android.content.DialogInterface.OnClickListener() {
                    @Override public void onClick(android.content.DialogInterface d, int w) {
                        try {
                            android.content.ClipboardManager cm = (android.content.ClipboardManager) getSystemService(CLIPBOARD_SERVICE);
                            cm.setPrimaryClip(ClipData.newPlainText("3DGS PLY path", path));
                            Toast.makeText(Gaussian3DViewActivity.this, "路径已复制", Toast.LENGTH_SHORT).show();
                        } catch (Throwable ignored) {}
                    }
                }).show();
    }

    @Override protected void onResume() { super.onResume(); if (gl != null) { try { gl.onResume(); } catch (Throwable ignored) {} } tickCount = 0; ui.post(tick); }
    @Override protected void onPause() { ui.removeCallbacks(tick); if (gl != null) { try { gl.onPause(); } catch (Throwable ignored) {} } super.onPause(); }
    @Override protected void onDestroy() { ui.removeCallbacks(tick); try { io.shutdownNow(); } catch (Throwable ignored) {} super.onDestroy(); }
}
