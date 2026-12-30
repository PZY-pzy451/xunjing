package com.xunjing.slam;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.Context;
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

import org.json.JSONObject;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.TimeUnit;

/**
 * v24.0.0 CoreActivity — the only MAIN/LAUNCHER entry for the slim Core app.
 *
 * <p>Only the user's four core loops live here: ChArUco calibration (mono + IMU),
 * capture/mapping (StreamActivity VIO+IMU), map/results (WorldMapActivity), and
 * log/diagnostics (LogDiagActivity), plus two result-forwarding actions. The old
 * MonoSLAM page stays reachable only through a small "兼容：单目扫描" link; all
 * other legacy experiment pages are intentionally not linked from this page.</p>
 */
public final class CoreActivity extends Activity {
    private static final String TAG = "CoreActivity";
    private static final String CHARUCO_CLASS = "com.xunjing.slam.CharucoCalibActivity";

    private ExecutorService io;
    private volatile boolean destroyed = false;
    private volatile int refreshSeq = 0;
    private boolean exportBusy = false;

    private Button refreshBtn, btnShareMap, btnShareLog;
    private TextView calibChip, calibTitle, calibDetail;
    private TextView latestBadge, latestName, latestDetail;
    private TextView versionText, exportStatus;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this);
        AppLog.installCrashHandler(this);
        io = Executors.newSingleThreadExecutor(new ThreadFactory() {
            @Override public Thread newThread(Runnable r) {
                Thread t = new Thread(r, "CoreActivity-io");
                t.setDaemon(true);
                return t;
            }
        });

        Window w = getWindow();
        w.setStatusBarColor(Color.TRANSPARENT);
        w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) {
            w.setDecorFitsSystemWindows(false);
        } else {
            w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                    | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                    | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }

        setContentView(buildUi());
        AppLog.event("CORE", "open core version=" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE);
        Log.i(TAG, "CORE_OPEN version=" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE
                + " device=" + Build.MANUFACTURER + " " + Build.MODEL + " api=" + Build.VERSION.SDK_INT);
    }

    @Override protected void onResume() {
        super.onResume();
        refreshStatus();
    }

    @Override protected void onDestroy() {
        destroyed = true;
        if (io != null) io.shutdownNow();
        super.onDestroy();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    // =====================================================================================
    // UI
    // =====================================================================================
    private View buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackground(MonoUi.gradientBg());
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });

        ScrollView sv = new ScrollView(this);
        sv.setFillViewport(true);
        sv.setVerticalScrollBarEnabled(false);
        LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(16), dp(10), dp(16), dp(26));
        sv.addView(c, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        root.addView(sv, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        // ---- header: brand mark + name + Core chip + refresh ----
        LinearLayout head = new LinearLayout(this);
        head.setOrientation(LinearLayout.HORIZONTAL);
        head.setGravity(Gravity.CENTER_VERTICAL);
        TextView mark = MonoUi.title(this, "◎", 22, getColor(R.color.studio_teal));
        mark.setGravity(Gravity.CENTER);
        mark.setBackground(MonoUi.rounded(getColor(R.color.studio_teal_soft), dp(24), dp(1), getColor(R.color.studio_teal)));
        head.addView(mark, new LinearLayout.LayoutParams(dp(46), dp(46)));
        LinearLayout titles = new LinearLayout(this);
        titles.setOrientation(LinearLayout.VERTICAL);
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        tlp.leftMargin = dp(11);
        head.addView(titles, tlp);
        LinearLayout nameRow = new LinearLayout(this);
        nameRow.setOrientation(LinearLayout.HORIZONTAL);
        nameRow.setGravity(Gravity.CENTER_VERTICAL);
        nameRow.addView(MonoUi.title(this, "寻径", 23, getColor(R.color.studio_text)));
        TextView coreChip = MonoUi.chip(this, "CORE", getColor(R.color.studio_teal),
                getColor(R.color.studio_teal_soft), 0);
        LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        clp.leftMargin = dp(8);
        nameRow.addView(coreChip, clp);
        titles.addView(nameRow);
        titles.addView(MonoUi.text(this, "精简核心 · 只留主线", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT));
        refreshBtn = MonoUi.small(this, "刷新");
        refreshBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                AppLog.event("CORE", "refresh_status");
                refreshStatus();
            }
        });
        head.addView(refreshBtn);
        c.addView(head);

        TextView tagline = MonoUi.text(this, "标定 → 采集建图 → 地图/结果 → 日志/转发", 10.5f,
                getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, c, tagline, 9);

        // ---- status card: calibration + latest map + version/device ----
        LinearLayout sc = MonoUi.card(this);
        sc.addView(MonoUi.bold(this, "当前状态", 11, getColor(R.color.studio_teal)));

        LinearLayout cRow = new LinearLayout(this);
        cRow.setOrientation(LinearLayout.HORIZONTAL);
        cRow.setGravity(Gravity.CENTER_VERTICAL);
        cRow.addView(MonoUi.text(this, "标定档案", 10, getColor(R.color.studio_muted), Typeface.DEFAULT),
                new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        calibChip = MonoUi.chip(this, "读取中…", getColor(R.color.studio_muted),
                getColor(R.color.studio_chip), getColor(R.color.studio_border));
        calibChip.setContentDescription("core_calib_chip");
        cRow.addView(calibChip);
        MonoUi.addTop(this, sc, cRow, 8);

        calibTitle = MonoUi.bold(this, "正在读取标定档案…", 13, getColor(R.color.studio_text));
        calibTitle.setContentDescription("core_calib_state");
        MonoUi.addTop(this, sc, calibTitle, 5);
        calibDetail = MonoUi.text(this, "读取 calibration/ 档案中…", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        calibDetail.setMaxLines(3);
        calibDetail.setEllipsize(TextUtils.TruncateAt.END);
        calibDetail.setLineSpacing(dp(2), 1.13f);
        calibDetail.setContentDescription("core_calib_detail");
        MonoUi.addTop(this, sc, calibDetail, 2);

        sc.addView(divider(), topParams(11, 0));

        LinearLayout lRow = new LinearLayout(this);
        lRow.setOrientation(LinearLayout.HORIZONTAL);
        lRow.setGravity(Gravity.CENTER_VERTICAL);
        lRow.addView(MonoUi.text(this, "最新地图（含关键帧）", 10, getColor(R.color.studio_muted), Typeface.DEFAULT),
                new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        latestBadge = MonoUi.chip(this, "读取中…", getColor(R.color.studio_muted),
                getColor(R.color.studio_chip), getColor(R.color.studio_border));
        latestBadge.setContentDescription("core_latest_badge");
        lRow.addView(latestBadge);
        MonoUi.addTop(this, sc, lRow, 8);

        latestName = MonoUi.bold(this, "正在查找最新地图…", 13, getColor(R.color.studio_text));
        latestName.setMaxLines(1);
        latestName.setEllipsize(TextUtils.TruncateAt.END);
        latestName.setContentDescription("core_latest_name");
        MonoUi.addTop(this, sc, latestName, 5);
        latestDetail = MonoUi.text(this, "", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        latestDetail.setLineSpacing(dp(2), 1.13f);
        latestDetail.setContentDescription("core_latest_detail");
        MonoUi.addTop(this, sc, latestDetail, 2);

        sc.addView(divider(), topParams(10, 0));
        versionText = MonoUi.mono(this, versionLine(), 8.2f, getColor(R.color.studio_dim));
        versionText.setLineSpacing(dp(1), 1.12f);
        versionText.setContentDescription("core_version_device");
        MonoUi.addTop(this, sc, versionText, 7);

        MonoUi.addTop(this, c, sc, 10);

        // ---- core actions ----
        TextView secCore = MonoUi.bold(this, "核心入口", 10, getColor(R.color.studio_muted));
        MonoUi.addTop(this, c, secCore, 14);

        addAction(c, "01", "标定 · ChArUco 单目 + IMU",
                "K/D + 相机-IMU 旋转/时偏；保存档案后采集自动读取",
                new Runnable() { @Override public void run() { openCalibration(); } });
        addAction(c, "02", "采集建图 · VIO / IMU",
                "实时相机 + IMU 的 VIO 采集；自动读取标定档案，保存后生成稠密",
                new Runnable() { @Override public void run() { openActivity(StreamActivity.class, "open_stream"); } });
        addAction(c, "03", "地图 / 结果",
                "统一 World：稀疏 / 稠密 / 语义 / 人员 / 标注 / 导航 / 回环",
                new Runnable() { @Override public void run() { openActivity(WorldMapActivity.class, "open_world_map"); } });
        addAction(c, "04", "语义地图 · 分割 / 对象",
                "2D 分割多视提升为 3D 语义层：类别 / 置信 / 支持帧 / 对象；实验模型，mIoU/域明示",
                new Runnable() { @Override public void run() { openActivity(SemanticMapActivity.class, "open_semantic_map"); } });
        addAction(c, "05", "日志诊断",
                "运行事件、设备与诊断；导出或转发日志包，供问题排查",
                new Runnable() { @Override public void run() { openActivity(LogDiagActivity.class, "open_log_diag"); } });

        // ---- forwarding / export card ----
        LinearLayout ec = MonoUi.card(this);
        ec.addView(MonoUi.bold(this, "转发与备份", 11, getColor(R.color.studio_teal)));
        TextView enote = MonoUi.text(this,
                "经系统分享面板发给 QQ / 微信 / 文件 / 邮箱；只读 FileProvider + 临时 URI 授权，不新增权限、不联网。",
                9.3f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        enote.setLineSpacing(dp(2), 1.12f);
        MonoUi.addTop(this, ec, enote, 4);
        btnShareMap = MonoUi.pill(this, "转发最新地图包", true);
        btnShareMap.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { exportLatestMap(); }
        });
        btnShareLog = MonoUi.pill(this, "转发日志包", false);
        btnShareLog.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { exportLogPackage(); }
        });
        MonoUi.addRow(this, ec, 9, btnShareMap, btnShareLog);
        exportStatus = MonoUi.text(this,
                "最新地图包 = dense_recon_bundle.zip（关键帧 + 位姿 + K/D + map.json + calibration + README）；\n日志包 = 事件 / 诊断 / 设备 / 崩溃。",
                8.7f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        exportStatus.setLineSpacing(dp(2), 1.13f);
        exportStatus.setContentDescription("core_export_status");
        MonoUi.addTop(this, ec, exportStatus, 6);
        MonoUi.addTop(this, c, ec, 10);

        // ---- small compatibility link + footer ----
        LinearLayout compatRow = new LinearLayout(this);
        compatRow.setOrientation(LinearLayout.HORIZONTAL);
        compatRow.setGravity(Gravity.CENTER_VERTICAL);
        Button compat = MonoUi.small(this, "兼容：单目扫描");
        compat.setContentDescription("core_compat_mono_scan");
        compat.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openActivity(MonoSlamActivity.class, "open_compat_mono_scan"); }
        });
        compatRow.addView(compat);
        TextView compatNote = MonoUi.text(this, "旧入口；其余旧实验页已收起", 8.5f,
                getColor(R.color.studio_dim), Typeface.DEFAULT);
        LinearLayout.LayoutParams cnlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        cnlp.leftMargin = dp(8);
        compatRow.addView(compatNote, cnlp);
        MonoUi.addTop(this, c, compatRow, 14);

        TextView foot = MonoUi.text(this,
                "数据只保存在本机 App 私有目录；标定档案与采集自动联动。语义分割在「语义地图」统一入口；旧实验/旧检测/旧语义 DEMO 等页面不在本主页提供入口。",
                8.4f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(dp(2), 1.12f);
        MonoUi.addTop(this, c, foot, 8);

        return root;
    }

    private View divider() {
        View v = new View(this);
        v.setBackgroundColor(getColor(R.color.studio_border));
        return v;
    }

    private LinearLayout.LayoutParams topParams(int topDp, int heightDp) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, heightDp <= 0 ? dp(1) : dp(heightDp));
        lp.topMargin = dp(topDp);
        return lp;
    }

    private void addAction(LinearLayout parent, String num, final String title, String subtitle, final Runnable onClick) {
        LinearLayout card = MonoUi.card(this);
        card.setClickable(true);
        card.setFocusable(true);
        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setGravity(Gravity.CENTER_VERTICAL);
        TextView n = MonoUi.chip(this, num, getColor(R.color.studio_teal),
                getColor(R.color.studio_teal_soft), 0);
        row.addView(n);
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        clp.leftMargin = dp(11);
        clp.rightMargin = dp(6);
        row.addView(col, clp);
        col.addView(MonoUi.bold(this, title, 13.5f, getColor(R.color.studio_text)));
        TextView sub = MonoUi.text(this, subtitle, 9.6f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        sub.setLineSpacing(dp(1), 1.12f);
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        slp.topMargin = dp(3);
        col.addView(sub, slp);
        TextView arrow = MonoUi.title(this, "›", 24, getColor(R.color.studio_teal));
        row.addView(arrow);
        card.addView(row);
        card.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                try { onClick.run(); } catch (ActivityNotFoundException e) {
                    toast("页面未包含在此构建中：" + e.getMessage());
                } catch (Throwable t) {
                    Log.w(TAG, "action failed: " + t);
                    toast("无法打开：" + t.getClass().getSimpleName());
                }
            }
        });
        MonoUi.addTop(this, parent, card, 7);
    }

    // =====================================================================================
    // State refresh (background)
    // =====================================================================================
    private void refreshStatus() {
        final int seq = ++refreshSeq;
        final Context app = getApplicationContext();
        try {
            io.execute(new Runnable() {
                @Override public void run() {
                    CalibrationProfileStore.Evaluation eval = null;
                    String calibErr = null;
                    try {
                        // v24: prefer the profile for the actual back camera id (so a demo_avd or other
                        // camera's profile is not shown as the active one). Fall back to any profile only
                        // when CameraManager cannot enumerate cameras.
                        String activeCam = "";
                        try {
                            android.hardware.camera2.CameraManager cm = (android.hardware.camera2.CameraManager) app.getSystemService(Context.CAMERA_SERVICE);
                            if (cm != null) for (String cid : cm.getCameraIdList()) {
                                android.hardware.camera2.CameraCharacteristics cc = cm.getCameraCharacteristics(cid);
                                Integer face = cc.get(android.hardware.camera2.CameraCharacteristics.LENS_FACING);
                                if (face != null && face == android.hardware.camera2.CameraCharacteristics.LENS_FACING_BACK) { activeCam = cid; break; }
                            }
                        } catch (Throwable ignored) {}
                        eval = new CalibrationProfileStore(app).evaluate(activeCam);
                    } catch (Throwable t) {
                        calibErr = String.valueOf(t);
                        Log.w(TAG, "calibration status: " + t);
                    }
                    CoreExporter.LatestMap lm = null;
                    int totalMaps = 0;
                    try {
                        lm = CoreExporter.findLatestMapWithKeyframes(app);
                        totalMaps = CoreExporter.countMaps(app);
                    } catch (Throwable t) {
                        Log.w(TAG, "latest map: " + t);
                    }
                    final CalibrationProfileStore.Evaluation fe = eval;
                    final String fce = calibErr;
                    final CoreExporter.LatestMap fl = lm;
                    final int ft = totalMaps;
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            if (destroyed || seq != refreshSeq) return;
                            applyCalibration(fe, fce);
                            applyLatestMap(fl, ft);
                        }
                    });
                }
            });
        } catch (Throwable t) {
            Log.w(TAG, "refresh enqueue: " + t);
        }
    }

    private void applyCalibration(CalibrationProfileStore.Evaluation ev, String err) {
        if (ev == null) {
            styleChip(calibChip, "读取失败", getColor(R.color.studio_amber), getColor(R.color.studio_amber_soft), getColor(R.color.studio_amber));
            calibTitle.setText("标定状态读取失败");
            calibTitle.setTextColor(getColor(R.color.studio_amber));
            calibDetail.setText(err == null ? "请稍后重试" : err);
            return;
        }
        String state = ev.state == null ? CalibrationProfileStore.STATE_NONE : ev.state;
        JSONObject exRaw = ev.profile == null ? null : ev.profile.raw.optJSONObject("extrinsics");
        boolean tbcEstimated = exRaw == null || exRaw.optBoolean("translation_estimated", true);
        boolean tbcMissing = CalibrationProfileStore.STATE_FULL.equals(state) && !tbcEstimated;
        String chip;
        int fg, bg, stroke;
        if (tbcMissing) {
            // v24 ChArUco mono+IMU: K/D + R_cam_imu + td are calibrated, but t_bc is NOT observable
            // from monocular board poses + gyro alone. Do not label this "fully calibrated".
            chip = "R/td已标 · tbc未标";
            fg = getColor(R.color.studio_teal); bg = getColor(R.color.studio_teal_soft); stroke = getColor(R.color.studio_teal);
        } else if (CalibrationProfileStore.STATE_FULL.equals(state)) {
            chip = "已校准";
            fg = getColor(R.color.studio_green); bg = getColor(R.color.studio_green_soft); stroke = getColor(R.color.studio_green);
        } else if (CalibrationProfileStore.STATE_PARTIAL.equals(state)) {
            chip = "仅内参";
            fg = getColor(R.color.studio_amber); bg = getColor(R.color.studio_amber_soft); stroke = getColor(R.color.studio_amber);
        } else {
            chip = "未标定";
            fg = getColor(R.color.studio_amber); bg = getColor(R.color.studio_amber_soft); stroke = getColor(R.color.studio_amber);
        }
        styleChip(calibChip, chip, fg, bg, stroke);
        calibTitle.setText(tbcMissing ? "标定基础就绪：K/D + 旋转/时偏（平移 tbc 未标定）"
                : (CalibrationProfileStore.STATE_NONE.equals(state) ? "尚无可用标定档案" : ev.stateLabel()));
        int titleColor = getColor(R.color.studio_text);
        if (tbcMissing) titleColor = getColor(R.color.studio_teal);
        else if (CalibrationProfileStore.STATE_FULL.equals(state)) titleColor = getColor(R.color.studio_green);
        else if (CalibrationProfileStore.STATE_PARTIAL.equals(state)) titleColor = getColor(R.color.studio_amber);
        calibTitle.setTextColor(titleColor);
        String detail = ev.reason == null ? "" : ev.reason;
        if (ev.profile != null && ev.profile.cameraId != null && !ev.profile.cameraId.isEmpty()) {
            detail = detail + "\n相机 " + ev.profile.cameraId;
            if (ev.scanned.size() > 1) detail += " · 共 " + ev.scanned.size() + " 个档案";
        } else if (ev.scanned.size() > 0) {
            detail = detail + "\n共 " + ev.scanned.size() + " 个档案";
        }
        if (tbcMissing) detail += "\n采集时作为紧耦合 R/td 基础应用；tbc 置0、trusted=false（不用于导航/米制宣称）";
        calibDetail.setText(detail);
    }

    private void applyLatestMap(CoreExporter.LatestMap lm, int totalMaps) {
        if (lm == null) {
            styleChip(latestBadge, "暂无", getColor(R.color.studio_muted), getColor(R.color.studio_chip), getColor(R.color.studio_border));
            latestName.setText("还没有可转发的地图");
            latestDetail.setText(totalMaps > 0
                    ? "共 " + totalMaps + " 张地图，但没有带关键帧的地图；请先采集建图并保存（Stream 自动采集关键帧）。"
                    : "请先「采集建图」并保存；保存带关键帧的地图后即可在此一键转发。");
            return;
        }
        styleChip(latestBadge, "可转发", getColor(R.color.studio_teal), getColor(R.color.studio_teal_soft), getColor(R.color.studio_teal));
        latestName.setText(lm.name == null || lm.name.isEmpty() ? lm.dirId : lm.name);
        StringBuilder sb = new StringBuilder();
        sb.append(lm.dirId);
        if (lm.id != null && !lm.id.isEmpty() && !lm.id.equals(lm.dirId)) sb.append("（id ").append(lm.id).append("）");
        if (lm.createdAtMs > 0) {
            try {
                sb.append(" · ").append(new SimpleDateFormat("MM-dd HH:mm", Locale.getDefault()).format(new Date(lm.createdAtMs)));
            } catch (Throwable ignored) {}
        }
        sb.append(" · ").append(lm.keyframes).append(" 关键帧");
        if (lm.denseKeyframeRecords > 0) sb.append("（记录 ").append(lm.denseKeyframeRecords).append("）");
        if (lm.mapPoints > 0) sb.append(" · ").append(lm.mapPoints).append(" 稀疏点");
        if (lm.denseKeyframeRecords == 0) sb.append("\n注意：未找到 dense_keyframes.json；地图包可能缺位姿记录，转发前请确认地图来自 v21+ 采集。");
        if (totalMaps > 0) sb.append(" · 共 ").append(totalMaps).append(" 张地图");
        latestDetail.setText(sb.toString());
    }

    private void styleChip(TextView chip, String text, int fg, int bg, int stroke) {
        chip.setText(text);
        chip.setTextColor(fg);
        chip.setBackground(MonoUi.rounded(bg, dp(20), dp(1), stroke));
    }

    private String versionLine() {
        String abi = "?";
        try { if (Build.SUPPORTED_ABIS != null && Build.SUPPORTED_ABIS.length > 0) abi = Build.SUPPORTED_ABIS[0]; } catch (Throwable ignored) {}
        return "寻径 Core v" + BuildConfig.VERSION_NAME + " (" + BuildConfig.VERSION_CODE + ")\n"
                + Build.MANUFACTURER + " " + Build.MODEL + " · Android " + Build.VERSION.RELEASE
                + " (API " + Build.VERSION.SDK_INT + ") · " + abi;
    }

    // =====================================================================================
    // Navigation
    // =====================================================================================
    private void openCalibration() {
        AppLog.event("CORE", "open charuco calibration");
        try {
            Intent i = new Intent();
            i.setClassName(this, CHARUCO_CLASS);
            startActivity(i);
        } catch (ActivityNotFoundException e) {
            Log.w(TAG, "CHARUCO_MISSING " + e);
            AppLog.event("CORE", "charuco missing " + e);
            toast("标定页尚未包含在此构建中（CharucoCalibActivity）；请安装完整 v24 构建。");
        } catch (Throwable t) {
            Log.w(TAG, "open calibration failed: " + t);
            AppLog.event("CORE", "open calibration failed " + t);
            toast("无法打开标定页：" + t.getClass().getSimpleName());
        }
    }

    private void openActivity(Class<?> cls, String logEvent) {
        AppLog.event("CORE", logEvent);
        try {
            startActivity(new Intent(this, cls));
        } catch (Throwable t) {
            Log.w(TAG, "open " + cls.getSimpleName() + " failed: " + t);
            toast("无法打开 " + cls.getSimpleName() + "：" + t.getClass().getSimpleName());
        }
    }

    // =====================================================================================
    // Export / share (background work; UI share chooser; explicit failure toasts)
    // =====================================================================================
    private void setExportBusy(boolean busy, String status) {
        exportBusy = busy;
        if (btnShareMap != null) {
            btnShareMap.setEnabled(!busy);
            btnShareMap.setAlpha(busy ? 0.5f : 1f);
        }
        if (btnShareLog != null) {
            btnShareLog.setEnabled(!busy);
            btnShareLog.setAlpha(busy ? 0.5f : 1f);
        }
        if (status != null && exportStatus != null) exportStatus.setText(status);
    }

    private void exportLatestMap() {
        if (exportBusy) return;
        setExportBusy(true, "正在查找最新带关键帧地图并打包…（关键帧较多时需要几秒）");
        AppLog.event("CORE", "share_latest_map requested");
        final Context app = getApplicationContext();
        try {
            io.execute(new Runnable() {
                @Override public void run() {
                    final CoreExporter.LatestMap lm;
                    try {
                        lm = CoreExporter.findLatestMapWithKeyframes(app);
                    } catch (Throwable t) {
                        Log.w(TAG, "find latest map: " + t);
                        finishMapExport(false, null, "查找最新地图失败：" + t.getClass().getSimpleName(), null);
                        return;
                    }
                    if (lm == null) {
                        finishMapExport(false, null, "还没有带关键帧的地图；请先采集建图并保存，再转发。", null);
                        return;
                    }
                    AppLog.event("CORE", "export bundle start map=" + lm.dirId + " keyframes=" + lm.keyframes);
                    final File zip;
                    try {
                        zip = DenseMapStore.exportBundle(app, lm.dirId);
                    } catch (Throwable t) {
                        Log.w(TAG, "exportBundle: " + t);
                        finishMapExport(false, lm, "生成地图包失败：" + t.getClass().getSimpleName(), null);
                        return;
                    }
                    if (zip == null || !zip.isFile() || zip.length() <= 0L) {
                        finishMapExport(false, lm, "生成地图包失败：地图文件缺失或存储空间不足（" + lm.dirId + "）", null);
                        return;
                    }
                    finishMapExport(true, lm, null, zip);
                }
            });
        } catch (Throwable t) {
            Log.w(TAG, "export enqueue: " + t);
            finishMapExport(false, null, "无法启动导出：" + t.getClass().getSimpleName(), null);
        }
    }

    private void finishMapExport(final boolean ok, final CoreExporter.LatestMap lm, final String err, final File zip) {
        runOnUiThread(new Runnable() {
            @Override public void run() {
                if (destroyed) return;
                setExportBusy(false, null);
                if (!ok || zip == null) {
                    String msg = err == null ? "生成地图包失败" : err;
                    exportStatus.setText("地图包：失败 — " + msg);
                    AppLog.event("CORE", "share_latest_map failed " + msg);
                    toast(msg);
                    return;
                }
                long bytes = zip.length();
                exportStatus.setText("地图包已生成：" + zip.getName() + " · " + CoreExporter.fmtBytes(bytes)
                        + " · " + (lm == null ? "" : lm.keyframes + " 关键帧 · ") + lmName(lm));
                AppLog.event("CORE", "map bundle ready map=" + (lm == null ? "?" : lm.dirId)
                        + " bytes=" + bytes + " keyframes=" + (lm == null ? 0 : lm.keyframes));
                Log.i(TAG, "CORE_MAP_BUNDLE_READY map=" + (lm == null ? "?" : lm.dirId)
                        + " bytes=" + bytes + " path=" + zip.getAbsolutePath());
                boolean shared = CoreExporter.shareZip(CoreActivity.this, zip,
                        "寻径地图结果包 · " + (lm == null ? zip.getName() : lm.name),
                        "分享最新地图结果包 ZIP",
                        "寻径 v24 地图结果包 dense_recon_bundle.zip（关键帧/位姿/K·D/map.json/calibration）；非米制、仅研究用途。");
                if (!shared) {
                    toast("地图包已生成，但无法打开系统分享面板；文件在 " + zip.getAbsolutePath());
                    exportStatus.setText("地图包已生成但分享失败：" + zip.getAbsolutePath());
                }
            }
        });
    }

    private String lmName(CoreExporter.LatestMap lm) {
        return lm == null ? "" : (lm.name == null || lm.name.isEmpty() ? lm.dirId : lm.name);
    }

    private void exportLogPackage() {
        if (exportBusy) return;
        setExportBusy(true, "正在导出日志包…（事件、诊断、设备、崩溃记录）");
        AppLog.event("CORE", "share_log_package requested");
        final Context app = getApplicationContext();
        try {
            io.execute(new Runnable() {
                @Override public void run() {
                    final File zip;
                    final int entries;
                    try {
                        zip = LogExporter.exportZip(app);
                        entries = zip == null ? -1 : LogExporter.zipEntryCount(zip);
                    } catch (Throwable t) {
                        Log.w(TAG, "LogExporter.exportZip: " + t);
                        finishLogExport(null, -1, "导出日志包失败：" + t.getClass().getSimpleName());
                        return;
                    }
                    finishLogExport(zip, entries, null);
                }
            });
        } catch (Throwable t) {
            Log.w(TAG, "log export enqueue: " + t);
            finishLogExport(null, -1, "无法启动导出：" + t.getClass().getSimpleName());
        }
    }

    private void finishLogExport(final File zip, final int entries, final String err) {
        runOnUiThread(new Runnable() {
            @Override public void run() {
                if (destroyed) return;
                setExportBusy(false, null);
                if (zip == null || !zip.isFile() || zip.length() <= 0L) {
                    String msg = err == null ? "导出日志包失败：请重试或检查存储空间" : err;
                    exportStatus.setText("日志包：失败 — " + msg);
                    AppLog.event("CORE", "share_log_package failed " + msg);
                    toast(msg);
                    return;
                }
                exportStatus.setText("日志包已生成：" + zip.getName() + " · " + CoreExporter.fmtBytes(zip.length())
                        + " · " + (entries >= 0 ? entries + " 项" : "已写入"));
                AppLog.event("CORE", "log package ready bytes=" + zip.length() + " entries=" + entries);
                Log.i(TAG, "CORE_LOG_ZIP_READY bytes=" + zip.length() + " entries=" + entries + " path=" + zip.getAbsolutePath());
                try {
                    LogExporter.shareZip(CoreActivity.this, zip);
                } catch (Throwable t) {
                    Log.w(TAG, "LogExporter.shareZip: " + t);
                    exportStatus.setText("日志包已生成，但无法打开分享面板：" + zip.getAbsolutePath());
                    toast("日志包已生成，但无法打开系统分享面板；文件在 " + zip.getAbsolutePath());
                }
            }
        });
    }

    private void toast(final String msg) {
        try {
            runOnUiThread(new Runnable() { @Override public void run() { Toast.makeText(CoreActivity.this, msg, Toast.LENGTH_LONG).show(); } });
        } catch (Throwable ignored) {}
    }
}
