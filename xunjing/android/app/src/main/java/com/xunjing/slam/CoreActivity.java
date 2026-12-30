package com.xunjing.slam;

import android.app.Activity;
import android.content.ActivityNotFoundException;
import android.content.Context;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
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
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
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

    private Button refreshBtn, btnShareMap, btnShareLog, btnCalib, btnStart, btnOpenLatest, btnSemantic, btnLogs, btnCompat;
    private Button[] inferBtns;
    private TextView inferNote;
    private TextView calibChip, calibTitle, calibDetail;
    private TextView latestBadge, latestName, latestDetail;
    private TextView versionText, exportStatus;
    private boolean latestAvailable = false;
    private String latestId = "";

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
        refreshInferButtons();
    }

    @Override protected void onDestroy() {
        destroyed = true;
        if (io != null) io.shutdownNow();
        super.onDestroy();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private void refreshInferButtons() {
        if (inferBtns == null) return;
        int cur = InferenceBackend.get(this);
        int[] vals = new int[]{InferenceBackend.CPU, InferenceBackend.NNAPI, InferenceBackend.ORT_CPU};
        for (int i = 0; i < inferBtns.length && i < vals.length; i++) {
            String mark = vals[i] == cur ? "● " : "○ ";
            inferBtns[i].setText(mark + InferenceBackend.shortLabel(vals[i]));
            inferBtns[i].setTextColor(getColor(vals[i] == cur ? R.color.studio_teal : R.color.studio_muted));
        }
        if (inferNote != null) inferNote.setText("当前：" + InferenceBackend.label(cur) + "。" + InferenceBackend.noteFor(cur));
    }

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

        // ---- header: brand + "3 steps" + refresh ----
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
        titles.addView(MonoUi.text(this, "3 步完成一次采集", 9.8f, getColor(R.color.studio_muted), Typeface.DEFAULT));
        refreshBtn = MonoUi.small(this, "刷新");
        refreshBtn.setContentDescription("core_refresh");
        refreshBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                AppLog.event("CORE", "refresh_status");
                refreshStatus();
            }
        });
        head.addView(refreshBtn);
        c.addView(head);

        LinearLayout flow = UiFlow.steps(this, -1);
        flow.setContentDescription("core_steps");
        MonoUi.addTop(this, c, flow, 11);

        // ---- step 1: calibration (optional) ----
        LinearLayout s1 = MonoUi.card(this);
        calibChip = MonoUi.chip(this, "读取中…", getColor(R.color.studio_muted),
                getColor(R.color.studio_chip), getColor(R.color.studio_border));
        calibChip.setContentDescription("core_calib_chip");
        s1.addView(stepHeader("1", "标定", "可选，建议先做", calibChip));
        calibTitle = MonoUi.bold(this, "正在读取标定档案…", 12.5f, getColor(R.color.studio_text));
        calibTitle.setLineSpacing(dp(2), 1.12f);
        calibTitle.setContentDescription("core_calib_state");
        MonoUi.addTop(this, s1, calibTitle, 9);
        btnCalib = MonoUi.pill(this, "打开标定", false);
        btnCalib.setContentDescription("core_btn_calib");
        btnCalib.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openCalibration(); }
        });
        MonoUi.addTop(this, s1, btnCalib, 10);
        MonoUi.addTop(this, c, s1, 10);

        // ---- step 2: capture & mapping ----
        LinearLayout s2 = MonoUi.card(this);
        s2.addView(stepHeader("2", "采集建图", "VIO + IMU", null));
        TextView d2 = MonoUi.text(this, "采集或回放室内视频，自动保存并生成稠密 3D", 10.2f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        d2.setLineSpacing(dp(2), 1.13f);
        MonoUi.addTop(this, s2, d2, 8);
        btnStart = MonoUi.pill(this, "开始采集", true);
        btnStart.setContentDescription("core_btn_start");
        btnStart.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openActivity(StreamActivity.class, "open_stream"); }
        });
        MonoUi.addTop(this, s2, btnStart, 10);
        MonoUi.addTop(this, c, s2, 10);

        // ---- step 3: results ----
        LinearLayout s3 = MonoUi.card(this);
        latestBadge = MonoUi.chip(this, "读取中…", getColor(R.color.studio_muted),
                getColor(R.color.studio_chip), getColor(R.color.studio_border));
        latestBadge.setContentDescription("core_latest_badge");
        s3.addView(stepHeader("3", "查看结果", "最新地图", latestBadge));
        latestName = MonoUi.bold(this, "正在查找最新地图…", 13.5f, getColor(R.color.studio_text));
        latestName.setMaxLines(1);
        latestName.setEllipsize(TextUtils.TruncateAt.END);
        latestName.setContentDescription("core_latest_name");
        MonoUi.addTop(this, s3, latestName, 9);
        latestDetail = MonoUi.text(this, "", 9.8f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        latestDetail.setLineSpacing(dp(2), 1.14f);
        latestDetail.setContentDescription("core_latest_detail");
        MonoUi.addTop(this, s3, latestDetail, 3);
        btnOpenLatest = MonoUi.pill(this, "打开最新地图", true);
        btnOpenLatest.setContentDescription("core_btn_open_latest");
        btnOpenLatest.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openLatestMap(); }
        });
        btnSemantic = MonoUi.pill(this, "语义地图", false);
        btnSemantic.setContentDescription("core_btn_semantic");
        btnSemantic.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openSemanticLatest(); }
        });
        MonoUi.addRow(this, s3, 10, btnOpenLatest, btnSemantic);
        MonoUi.addTop(this, c, s3, 10);

        // v28: inference/GPU selector directly on the first screen (below the 3 steps).
        LinearLayout inferCard = MonoUi.card(this);
        inferCard.addView(MonoUi.bold(this, "推理加速 · GPU / CPU（稠密深度 / 语义 2D）", 11, getColor(R.color.studio_teal)));
        TextView inferSub = MonoUi.text(this, "默认 CPU 稳定；GPU 走 Android NNAPI（实验），失败自动回退 CPU。实际后端看日志/技术详情。", 9.0f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        inferSub.setLineSpacing(dp(2), 1.12f);
        MonoUi.addTop(this, inferCard, inferSub, 3);
        final LinearLayout inferRow = new LinearLayout(this);
        inferRow.setOrientation(LinearLayout.HORIZONTAL);
        inferBtns = new Button[3];
        final int[] vals = new int[]{InferenceBackend.CPU, InferenceBackend.NNAPI, InferenceBackend.ORT_CPU};
        for (int i = 0; i < 3; i++) {
            final int val = vals[i];
            Button b = MonoUi.small(this, "○ " + InferenceBackend.shortLabel(val));
            b.setContentDescription("core_infer_backend_" + InferenceBackend.key(val));
            b.setOnClickListener(new View.OnClickListener() {
                @Override public void onClick(View v) {
                    InferenceBackend.set(CoreActivity.this, val);
                    refreshInferButtons();
                    toast("推理后端：" + InferenceBackend.label(val) + "（下次稠密/语义生成生效；不支持时自动回退 CPU）");
                }
            });
            inferBtns[i] = b;
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = dp(5);
            inferRow.addView(b, lp);
        }
        MonoUi.addTop(this, inferCard, inferRow, 7);
        inferNote = MonoUi.text(this, "", 8.6f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        inferNote.setLineSpacing(dp(2), 1.12f);
        inferNote.setContentDescription("core_infer_backend_note");
        MonoUi.addTop(this, inferCard, inferNote, 4);
        MonoUi.addTop(this, c, inferCard, 10);

        // ---- tools / forwarding: compact, always reachable, secondary ----
        LinearLayout tools = MonoUi.card(this);
        tools.addView(MonoUi.bold(this, "工具", 11, getColor(R.color.studio_teal)));
        btnLogs = MonoUi.small(this, "日志诊断");
        btnLogs.setContentDescription("core_btn_logs");
        btnLogs.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openActivity(LogDiagActivity.class, "open_log_diag"); }
        });
        btnShareLog = MonoUi.small(this, "转发日志包");
        btnShareLog.setContentDescription("core_btn_share_log");
        btnShareLog.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { exportLogPackage(); }
        });
        MonoUi.addRow(this, tools, 8, btnLogs, btnShareLog);
        btnShareMap = MonoUi.small(this, "转发最新地图包");
        btnShareMap.setContentDescription("core_btn_share_map");
        btnShareMap.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { exportLatestMap(); }
        });
        btnCompat = MonoUi.small(this, "兼容单目扫描");
        btnCompat.setContentDescription("core_compat_mono_scan");
        btnCompat.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openActivity(MonoSlamActivity.class, "open_compat_mono_scan"); }
        });
        MonoUi.addRow(this, tools, 6, btnShareMap, btnCompat);
        exportStatus = MonoUi.text(this, "转发：日志包（事件/诊断/设备/崩溃）或最新地图包（关键帧+位姿+K/D+map.json+calibration）。",
                9.0f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        exportStatus.setLineSpacing(dp(2), 1.13f);
        exportStatus.setContentDescription("core_export_status");
        MonoUi.addTop(this, tools, exportStatus, 7);
        MonoUi.addTop(this, c, tools, 12);

        // ---- technical details (collapsed by default; all honest notes retained) ----
        LinearLayout tech = new LinearLayout(this);
        tech.setOrientation(LinearLayout.VERTICAL);
        tech.addView(MonoUi.text(this, "标定档案详情", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT));
        calibDetail = MonoUi.text(this, "读取 calibration/ 档案中…", 9.2f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        calibDetail.setLineSpacing(dp(2), 1.14f);
        calibDetail.setContentDescription("core_calib_detail");
        MonoUi.addTop(this, tech, calibDetail, 2);
        versionText = MonoUi.mono(this, versionLine(), 8.2f, getColor(R.color.studio_dim));
        versionText.setLineSpacing(dp(1), 1.12f);
        versionText.setContentDescription("core_version_device");
        MonoUi.addTop(this, tech, versionText, 9);
        TextView techNote = MonoUi.text(this,
                "转发说明：日志包 = 事件/诊断/设备/崩溃；最新地图包 = dense_recon_bundle.zip（关键帧+位姿+K/D+map.json+calibration+README），只读 FileProvider + 临时 URI，不新增权限、不联网。\n"
                + "数据只保存在本机 App 私有目录；标定档案与采集自动联动；语义分割在「查看结果 → 地图」或「语义地图」统一入口；旧实验/旧检测/旧语义 DEMO 等页面不在本主页提供入口。\n"
                + "推理后端：CPU（默认，OpenCV DNN CPU）；NNAPI（ONNX Runtime + Android NNAPI，尝试手机 GPU/NPU，实验性；不可用/异常自动回退 ORT CPU → OpenCV CPU）；ORT CPU（对比）。实际后端写入日志/稠密 meta/语义技术详情；GPU 加速未在真机验证，AVD 不能代表手机 GPU 性能。\n"
                + "相对尺度/相对单位、非米制；研究与演示用途，不是导航/安全系统；标定 tbc 未估时只作 R/td 紧耦合基础，不宣称米制。",
                8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        techNote.setLineSpacing(dp(2), 1.14f);
        MonoUi.addTop(this, tech, techNote, 8);
        MonoUi.addTop(this, c, UiFlow.collapsible(this, "技术详情", tech, false), 8);

        TextView boundary = MonoUi.text(this, "相对单位 · 非米制 · 研究/演示用途，非导航或安全系统；结果需人工复核。",
                8.8f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        boundary.setLineSpacing(dp(2), 1.12f);
        MonoUi.addTop(this, c, boundary, 6);

        // initial state (refreshStatus in onResume fills real values)
        applyPrimaryActions();
        return root;
    }

    private LinearLayout stepHeader(String num, String title, String tag, View right) {
        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setGravity(Gravity.CENTER_VERTICAL);
        row.setLayoutParams(new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        row.addView(MonoUi.chip(this, num, getColor(R.color.studio_teal), getColor(R.color.studio_teal_soft), 0));
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        lp.leftMargin = dp(10);
        row.addView(col, lp);
        col.addView(MonoUi.bold(this, title, 15.5f, getColor(R.color.studio_text)));
        if (tag != null && !tag.isEmpty()) col.addView(MonoUi.text(this, tag, 9.3f, getColor(R.color.studio_muted), Typeface.DEFAULT));
        if (right != null) row.addView(right);
        return row;
    }

    private void setPillPrimary(Button b, boolean primary) {
        if (b == null) return;
        if (primary) {
            GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.LEFT_RIGHT,
                    new int[]{Color.parseColor("#2DD4BF"), Color.parseColor("#63E6D2")});
            g.setCornerRadius(dp(16));
            b.setBackground(g);
            b.setTextColor(Color.parseColor("#04221F"));
        } else {
            b.setBackground(MonoUi.rounded(getColor(R.color.studio_surface2), dp(16), dp(1), getColor(R.color.studio_border)));
            b.setTextColor(getColor(R.color.studio_teal));
        }
        b.setStateListAnimator(null);
    }

    /** One primary action: "开始采集" when there is no result yet, otherwise "打开最新地图". */
    private void applyPrimaryActions() {
        if (btnStart == null || btnOpenLatest == null || btnSemantic == null) return;
        boolean has = latestAvailable;
        setPillPrimary(btnStart, !has);
        setPillPrimary(btnOpenLatest, has);
        btnOpenLatest.setEnabled(has);
        btnOpenLatest.setAlpha(has ? 1f : 0.45f);
        btnSemantic.setEnabled(has);
        btnSemantic.setAlpha(has ? 1f : 0.45f);
    }

    private void openLatestMap() {
        if (TextUtils.isEmpty(latestId)) { toast("还没有地图结果，请先开始采集并保存"); return; }
        // v26 flow: 打开最新地图 → 地图结果（WorldMap，最新结果大卡 + 历史）→「打开地图」→ WorldDetail.
        AppLog.event("CORE", "open_latest_map id=" + latestId);
        try {
            startActivity(new Intent(this, WorldMapActivity.class));
        } catch (Throwable t) {
            Log.w(TAG, "open latest map failed: " + t);
            toast("无法打开最新地图：" + t.getClass().getSimpleName());
        }
    }

    private void openSemanticLatest() {
        if (TextUtils.isEmpty(latestId)) { toast("还没有地图结果；请先采集并保存，再生成语义地图"); return; }
        AppLog.event("CORE", "open_semantic_map map=" + latestId);
        try {
            SemanticMapActivity.launch(this, latestId, latestId);
        } catch (Throwable t) {
            Log.w(TAG, "open semantic map failed: " + t);
            toast("无法打开语义地图：" + t.getClass().getSimpleName());
        }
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
                    LatestInfo lm = null;
                    int totalMaps = 0;
                    try {
                        lm = loadLatestInfo(app);
                        totalMaps = CoreExporter.countMaps(app);
                    } catch (Throwable t) {
                        Log.w(TAG, "latest map: " + t);
                    }
                    final CalibrationProfileStore.Evaluation fe = eval;
                    final String fce = calibErr;
                    final LatestInfo fl = lm;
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
            calibTitle.setText("标定状态读取失败，可重试或先用默认参数");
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
        calibTitle.setText(tbcMissing ? "已就绪：K/D+R/td（tbc 未标定）"
                : (CalibrationProfileStore.STATE_NONE.equals(state) ? "未标定 · 使用默认参数"
                : (CalibrationProfileStore.STATE_FULL.equals(state) ? "已就绪：完整标定" : ev.stateLabel())));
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

    private void applyLatestMap(LatestInfo lm, int totalMaps) {
        if (lm == null) {
            latestAvailable = false;
            latestId = "";
            styleChip(latestBadge, "暂无", getColor(R.color.studio_muted), getColor(R.color.studio_chip), getColor(R.color.studio_border));
            latestName.setText("还没有地图结果");
            latestDetail.setText(totalMaps > 0
                    ? "没有带关键帧的地图；请先完成一次采集建图并保存（保存后会自动生成稠密 3D）。"
                    : "点「开始采集」完成第一次采集；保存后在这里查看地图与 3D 结果。");
            applyPrimaryActions();
            return;
        }
        latestAvailable = true;
        latestId = lm.id;
        styleChip(latestBadge, "最新", getColor(R.color.studio_teal), getColor(R.color.studio_teal_soft), getColor(R.color.studio_teal));
        latestName.setText(lm.name == null || lm.name.isEmpty() ? lm.id : lm.name);
        StringBuilder sb = new StringBuilder();
        if (lm.savedMs > 0) {
            try {
                sb.append("保存 ").append(new SimpleDateFormat("MM-dd HH:mm", Locale.getDefault()).format(new Date(lm.savedMs))).append(" · ");
            } catch (Throwable ignored) {}
        }
        sb.append(lm.trajectory).append(" 轨迹 · ").append(lm.keyframes).append(" 关键帧 · ");
        if (lm.denseReady) sb.append(fmtInt(lm.denseVertices)).append(" 稠密点");
        else if (lm.denseStale) sb.append("稠密已过期（可重新生成）");
        else sb.append("稠密未生成");
        sb.append(" · ").append(lm.loopApplied ? "回环已应用" : "回环未应用");
        if (lm.semanticReady) sb.append(" · 语义已生成");
        latestDetail.setText(sb.toString());
        applyPrimaryActions();
    }

    private static String fmtInt(int n) { return String.format(Locale.US, "%,d", n); }

    /**
     * v26: "latest" must be the truly latest SAVED map. CoreExporter.findLatestMapWithKeyframes
     * orders by created_utc_ms, which is wrong for imported/test maps whose created_utc_ms is a
     * synthetic future timestamp (e.g. map_fb1 has created_utc_ms=22:00 but was saved 12-29 and
     * pushed 12-30 03:21). Prefer saved_utc_ms (real save), then updated_utc_ms / map.json mtime,
     * and only then created_utc_ms. Also attaches UI summary fields from the World layers.
     */
    private static final class LatestInfo {
        String id = "", name = "";
        long savedMs = 0L;
        int keyframes = 0, trajectory = 0, denseVertices = 0, mapPoints = 0;
        boolean denseReady = false, denseStale = false, loopApplied = false, semanticReady = false;
        CoreExporter.LatestMap exportMap;
    }

    private static int countJpgs(File dir) {
        File[] fs = dir == null ? null : dir.listFiles();
        if (fs == null) return 0;
        int n = 0;
        for (File f : fs) if (f != null && f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".jpg")) n++;
        return n;
    }

    private static JSONObject readJsonFile(File f) {
        try { if (f != null && f.isFile()) return new JSONObject(MonoMapStore.readText(f)); } catch (Throwable ignored) {}
        return null;
    }

    private LatestInfo loadLatestInfo(Context app) {
        if (app == null) return null;
        File[] dirs = MonoMapStore.mapsDir(app).listFiles();
        if (dirs == null) return null;
        LatestInfo best = null;
        long bestStamp = Long.MIN_VALUE;
        long now = System.currentTimeMillis();
        for (File d : dirs) {
            if (d == null || !d.isDirectory()) continue;
            File mf = new File(d, "map.json");
            File kfd = new File(d, "keyframes");
            if (!mf.isFile() || !kfd.isDirectory()) continue;
            int jpg = countJpgs(kfd);
            if (jpg <= 0) continue;
            JSONObject m;
            try { m = new JSONObject(MonoMapStore.readText(mf)); } catch (Throwable t) { continue; }
            long stamp = m.optLong("saved_utc_ms", 0L);
            if (stamp <= 0L) stamp = m.optLong("updated_utc_ms", 0L);
            if (stamp <= 0L) stamp = mf.lastModified();
            if (stamp <= 0L) stamp = m.optLong("created_utc_ms", 0L);
            // reject wildly future synthetic saved stamps; created_utc_ms is NOT used for ordering
            // when a real saved time exists (fixes map_fb1 created_utc_ms=22:00 winning over 03:59).
            if (stamp > now + 86400000L) stamp = mf.lastModified();
            if (best != null && (stamp < bestStamp || (stamp == bestStamp && d.getName().compareTo(best.id) <= 0))) continue;
            LatestInfo li = new LatestInfo();
            li.id = d.getName();
            li.name = m.optString("name", li.id);
            li.savedMs = stamp;
            li.keyframes = jpg;
            JSONObject st = m.optJSONObject("stats");
            li.trajectory = st == null ? 0 : st.optInt("trajectory_poses", 0);
            if (li.trajectory <= 0) { JSONArray tr = m.optJSONArray("trajectory"); if (tr != null) li.trajectory = tr.length(); }
            JSONArray mp = m.optJSONArray("map_points");
            li.mapPoints = st == null ? 0 : st.optInt("map_points", 0);
            if (li.mapPoints <= 0 && mp != null) li.mapPoints = mp.length();
            // World layer summary (read-only; WorldStore.sync already ran in WorldMap/previous flows)
            JSONObject w = readJsonFile(new File(WorldStore.worldDir(app, li.id), "world.json"));
            JSONObject layers = w == null ? null : w.optJSONObject("layers");
            if (layers != null) {
                JSONObject sp = layers.optJSONObject("sparse");
                JSONObject dp = layers.optJSONObject("dense");
                JSONObject lp = layers.optJSONObject("loop");
                JSONObject sm = layers.optJSONObject("semantic_map");
                if (sp != null) {
                    if (sp.optInt("trajectory", 0) > 0) li.trajectory = sp.optInt("trajectory", 0);
                    if (sp.optInt("keyframes", 0) > 0) li.keyframes = sp.optInt("keyframes", 0);
                    if (sp.optInt("points", 0) > 0) li.mapPoints = sp.optInt("points", 0);
                    if (sp.optLong("saved_ms", 0L) > 0L && sp.optLong("saved_ms", 0L) < now + 86400000L) {
                        // prefer the actual map save time for display/selection; world updated_ms may
                        // reflect annotation edits/sync rather than save time.
                        li.savedMs = sp.optLong("saved_ms", li.savedMs);
                    }
                }
                if (dp != null) {
                    li.denseReady = "ready".equals(dp.optString("status", ""));
                    li.denseStale = "stale".equals(dp.optString("status", ""));
                    li.denseVertices = dp.optInt("vertices", 0);
                }
                if (lp != null) li.loopApplied = lp.optBoolean("available", false) && lp.optBoolean("applied", false);
                if (sm != null) li.semanticReady = sm.optBoolean("available", false) && "ready".equals(sm.optString("status", "ready"));
            }
            if (!li.loopApplied) {
                JSONObject al = m.optJSONObject("auto_loop");
                if (al != null && al.optBoolean("applied", false)) li.loopApplied = true;
            }
            File lf = new File(WorldStore.worldDir(app, li.id), "loop.json");
            if (!li.loopApplied) {
                JSONObject lj = readJsonFile(lf);
                if (lj != null && lj.optBoolean("available", false) && lj.optBoolean("applied", false)) li.loopApplied = true;
            }
            File smf = new File(WorldStore.worldDir(app, li.id), "semantic_map.json");
            if (!li.semanticReady && smf.isFile()) li.semanticReady = true;
            // export object (used by "转发最新地图包" so export also follows the same corrected latest)
            CoreExporter.LatestMap em = new CoreExporter.LatestMap();
            em.dir = d; em.mapFile = mf; em.dirId = li.id;
            em.id = m.optString("id", li.id); em.name = li.name; em.createdAtMs = li.savedMs;
            em.createdAtIso = m.optString("saved_utc_iso", m.optString("created_utc_iso", ""));
            em.keyframes = jpg; em.mapPoints = li.mapPoints;
            em.denseKeyframeRecords = 0;
            JSONObject dk = readJsonFile(new File(d, "dense_keyframes.json"));
            if (dk != null) em.denseKeyframeRecords = dk.optInt("keyframe_count", dk.optJSONArray("frames") == null ? 0 : dk.optJSONArray("frames").length());
            li.exportMap = em;
            best = li; bestStamp = stamp;
        }
        return best;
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
                        LatestInfo li = loadLatestInfo(app);
                        lm = li == null ? null : li.exportMap;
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
