package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.text.TextUtils;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.File;
import java.util.Locale;

/**
 * Thin single-Activity Java shell for the Xunjing SLAM native library (v0.3.0).
 *
 * <p>Uses only framework views (no AndroidX/Compose/org.json beyond the platform).
 * On start it calls {@link NativeBridge#nativeInfo()} and shows the raw JNI result.
 * The "SLAM 合成闭环自测" button runs {@link NativeBridge#runSyntheticSlamSelfTest()}
 * on a background thread: JNI executes the real linked stereo-inertial-iekf C++
 * engine (synthetic ray-cast stereo depth + 200 Hz synthetic IMU + point-to-plane
 * IESKF + ikd-Tree) and returns measured metrics JSON, which is summarised here.</p>
 *
 * <p>v0.3.0 adds a second card for the self-developed feature stereo VO
 * ({@code stereo_vo}, OpenCV 4.10.0 Android SDK): it replays actual Isaac P0
 * RTX-rendered RGB image pairs offline on-device and shows VO/ATE metrics.</p>
 *
 * <p><b>Honest scope:</b> the self-test is synthetic/offline research validation.
 * There is no Android camera/IMU capture, no real-time SLAM, no loop closure and
 * no on-device acceptance yet. See README_SLAM_INTEGRATION.md.</p>
 */
public final class MainActivity extends Activity {

    private TextView statusView;
    private TextView rawInfoView;
    private TextView nativeApiValueView;
    private TextView slamCoreValueView;
    private TextView hardwareValueView;

    private TextView slamStatusView;
    private TextView slamSummaryView;
    private TextView slamJsonView;
    private Button slamButton;
    private volatile boolean slamRunning = false;

    private TextView voStatusView;
    private TextView voSummaryView;
    private TextView voJsonView;
    private Button voButton;
    private volatile boolean voRunning = false;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(buildContent());
        refreshNativeInfo();
    }

    // ---------------------------------------------------------------------
    // UI construction (programmatic; keeps the resource surface tiny)
    // ---------------------------------------------------------------------

    private View buildContent() {
        final ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        scroll.setBackgroundColor(color(R.color.xunjing_background));

        final LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        final int pad = dp(20);
        root.setPadding(pad, dp(24), pad, dp(28));
        scroll.addView(root, new ScrollView.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        final TextView eyebrow = text("寻径 · XUNJING", 12, color(R.color.xunjing_accent), Typeface.DEFAULT_BOLD);
        eyebrow.setLetterSpacing(0.14f);
        root.addView(eyebrow);

        final TextView title = text("SLAM 原生壳", 28, color(R.color.xunjing_text), Typeface.DEFAULT_BOLD);
        addTop(root, title, 6);

        final TextView subtitle = text(
                "Android 薄壳 + JNI + C++17 · 合成闭环 SLAM 引擎接入",
                13, color(R.color.xunjing_muted), Typeface.DEFAULT);
        addTop(root, subtitle, 6);

        final TextView chip = text(
                "v" + BuildConfig.VERSION_NAME + "  ·  arm64-v8a  ·  release",
                12, color(R.color.xunjing_primary_dark), Typeface.DEFAULT_BOLD);
        chip.setGravity(Gravity.CENTER);
        chip.setPadding(dp(12), dp(6), dp(12), dp(6));
        chip.setBackground(rounded(color(R.color.xunjing_chip_bg), dp(18), 0, 0));
        final LinearLayout.LayoutParams chipLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        chipLp.topMargin = dp(12);
        root.addView(chip, chipLp);

        // --- Status card -------------------------------------------------
        final LinearLayout statusCard = card();
        addTop(root, statusCard, 20);
        statusCard.addView(sectionHeading("运行状态"));

        statusView = text("正在加载 JNI 库…", 15, color(R.color.xunjing_text), Typeface.DEFAULT_BOLD);
        addTop(statusCard, statusView, 10);

        addMetaRow(statusCard, "应用版本",
                "v" + BuildConfig.VERSION_NAME + " (" + BuildConfig.VERSION_CODE + ")");
        addMetaRow(statusCard, "包名", getPackageName());
        addMetaRow(statusCard, "设备 ABI", TextUtils.join(", ", Build.SUPPORTED_ABIS));
        addMetaRow(statusCard, "设备 API", "API " + Build.VERSION.SDK_INT);
        nativeApiValueView = addMetaRow(statusCard, "native 目标 API", "读取中…");
        slamCoreValueView = addMetaRow(statusCard, "SLAM core", "读取中…");
        hardwareValueView = addMetaRow(statusCard, "硬件链路", "读取中…");

        // --- Raw JNI result card ----------------------------------------
        final LinearLayout infoCard = card();
        addTop(root, infoCard, 14);
        infoCard.addView(sectionHeading("nativeInfo() 原始返回"));
        infoCard.addView(text(
                "JNI 静态注册：Java_com_xunjing_slam_NativeBridge_nativeInfo",
                11, color(R.color.xunjing_muted), Typeface.DEFAULT));

        final LinearLayout codeBox = new LinearLayout(this);
        codeBox.setOrientation(LinearLayout.VERTICAL);
        codeBox.setBackground(rounded(color(R.color.xunjing_code_bg), dp(12), 0, 0));
        codeBox.setPadding(dp(14), dp(14), dp(14), dp(14));
        rawInfoView = text("读取中…", 12, color(R.color.xunjing_code_text), Typeface.MONOSPACE);
        rawInfoView.setTextIsSelectable(true);
        rawInfoView.setLineSpacing(dp(3), 1.15f);
        codeBox.addView(rawInfoView);
        addTop(infoCard, codeBox, 10);

        // --- Real C++ SLAM engine synthetic self-test card --------------
        final LinearLayout engineCard = card();
        addTop(root, engineCard, 14);
        engineCard.addView(sectionHeading("SLAM 引擎 · 合成闭环自测"));
        final TextView engineIntro = text(
                "已链接自研 stereo-inertial-iekf 引擎（纯 C++17 + Eigen，未启用 OpenCV）。"
                        + "点击后在后台线程运行内置 6.0 s 合成闭环：射线投射双目深度 + 200 Hz 合成 IMU "
                        + "→ 深度前端 → 点到面 IESKF + ikd-Tree，真实计算并返回 metrics。\n"
                        + "仅合成数据、离线回放；未接入真实相机/IMU，不是真机 SLAM 验收。",
                13, color(R.color.xunjing_text), Typeface.DEFAULT);
        engineIntro.setLineSpacing(dp(4), 1.18f);
        addTop(engineCard, engineIntro, 8);

        slamButton = new Button(this);
        slamButton.setText("运行 SLAM 合成自测（约数秒）");
        slamButton.setAllCaps(false);
        slamButton.setTextSize(TypedValue.COMPLEX_UNIT_SP, 15);
        slamButton.setTextColor(0xFFFFFFFF);
        slamButton.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        slamButton.setBackground(rounded(color(R.color.xunjing_accent), dp(12), 0, 0));
        slamButton.setPadding(dp(16), dp(12), dp(16), dp(12));
        slamButton.setMinHeight(dp(50));
        slamButton.setStateListAnimator(null);
        slamButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                runSlamSelfTest();
            }
        });
        addTop(engineCard, slamButton, 12);

        slamStatusView = text("● 尚未运行", 14, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(engineCard, slamStatusView, 12);

        slamSummaryView = text(
                "结果将显示：开环纯 IMU vs 闭环 IESKF 位置 RMSE、更新成功数、内点率、地图点数与耗时。",
                13, color(R.color.xunjing_muted), Typeface.DEFAULT);
        slamSummaryView.setLineSpacing(dp(4), 1.18f);
        addTop(engineCard, slamSummaryView, 6);

        final LinearLayout jsonBox = new LinearLayout(this);
        jsonBox.setOrientation(LinearLayout.VERTICAL);
        jsonBox.setBackground(rounded(color(R.color.xunjing_code_bg), dp(12), 0, 0));
        jsonBox.setPadding(dp(14), dp(14), dp(14), dp(14));
        slamJsonView = text("（运行后在此显示 JNI 返回的原始 JSON）", 11, color(R.color.xunjing_code_text), Typeface.MONOSPACE);
        slamJsonView.setTextIsSelectable(true);
        slamJsonView.setLineSpacing(dp(2), 1.12f);
        jsonBox.addView(slamJsonView);
        addTop(engineCard, jsonBox, 10);

        // --- Feature stereo VO (real image pairs, Isaac P0) card ---------
        final File voExtDir = getExternalFilesDir(null);
        final String voDataRoot = voExtDir == null ? "" : new File(voExtDir, "isaac").getAbsolutePath();
        final int voFramesAvailable = voDataRoot.isEmpty() ? 0 : countPngFiles(new File(voDataRoot, "cam0"));
        final LinearLayout voCard = card();
        addTop(root, voCard, 14);
        voCard.addView(sectionHeading("真实图像特征 VO · Isaac P0 离线回放"));
        final TextView voIntro = text(
                "已集成自研 stereo_vo（Shi-Tomasi + KLT + SGBM 深度 + PnP-RANSAC/LM；OpenCV 4.10.0 Android SDK）。"
                        + "点击后在设备端 C++ 依次读取 Isaac P0 的 640×480 双目真图（RTX 渲染 PNG），输出轨迹、帧统计与 ATE。\n"
                        + "仅离线图像回放：VO only，无 IMU/VIO；无实时相机或真实相机采集。\n"
                        + "数据目录：" + (voDataRoot.isEmpty() ? "（不可用）" : voDataRoot)
                        + (voFramesAvailable > 0 ? "（检测到 " + voFramesAvailable + " 帧）" : "（未发现 cam0 图像，请先 adb push）"),
                12, color(R.color.xunjing_text), Typeface.DEFAULT);
        voIntro.setLineSpacing(dp(4), 1.16f);
        addTop(voCard, voIntro, 8);

        voButton = new Button(this);
        voButton.setText("运行特征 VO 回放（Isaac P0 100 帧）");
        voButton.setAllCaps(false);
        voButton.setTextSize(TypedValue.COMPLEX_UNIT_SP, 15);
        voButton.setTextColor(0xFFFFFFFF);
        voButton.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        voButton.setBackground(rounded(color(R.color.xunjing_primary), dp(12), 0, 0));
        voButton.setPadding(dp(16), dp(12), dp(16), dp(12));
        voButton.setMinHeight(dp(50));
        voButton.setStateListAnimator(null);
        voButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                runFeatureVoReplay();
            }
        });
        addTop(voCard, voButton, 12);

        voStatusView = text("● 尚未运行", 14, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(voCard, voStatusView, 12);

        voSummaryView = text(
                "结果将显示：VO 成功帧数、ATE RMSE、终点误差、路径长度、耗时与地图点数。",
                13, color(R.color.xunjing_muted), Typeface.DEFAULT);
        voSummaryView.setLineSpacing(dp(4), 1.18f);
        addTop(voCard, voSummaryView, 6);

        final LinearLayout voJsonBox = new LinearLayout(this);
        voJsonBox.setOrientation(LinearLayout.VERTICAL);
        voJsonBox.setBackground(rounded(color(R.color.xunjing_code_bg), dp(12), 0, 0));
        voJsonBox.setPadding(dp(14), dp(14), dp(14), dp(14));
        voJsonView = text("（运行后在此显示 JNI 返回的原始 JSON）", 11, color(R.color.xunjing_code_text), Typeface.MONOSPACE);
        voJsonView.setTextIsSelectable(true);
        voJsonView.setLineSpacing(dp(2), 1.12f);
        voJsonBox.addView(voJsonView);
        addTop(voCard, voJsonBox, 10);

        // --- Honest scope card ------------------------------------------
        final LinearLayout scopeCard = card();
        addTop(root, scopeCard, 14);
        scopeCard.addView(sectionHeading("范围与边界（如实声明）"));
        final TextView scopeBody = text(
                "• 已接入：stereo-inertial-iekf 合成 IESKF 引擎 + 自研 stereo_vo 特征双目 VO（OpenCV 4.10.0 Android SDK）；均为离线研究回放。\n"
                        + "• 合成 IESKF 用射线投射视差 + 合成 IMU；特征 VO 用 Isaac Sim RTX 渲染真图（仿真，不是物理相机）；两者均未接入真实相机/IMU，无实时采集或驱动。\n"
                        + "• 特征 VO 为 Shi-Tomasi + KLT + SGBM 深度 + PnP-RANSAC/LM 最小原型：无 IMU/VIO、无 BA/回环；合成 IESKF 的首帧地图以真值位姿锚定，噪声压力与 12 s 全圈为 NO-GO。\n"
                        + "• 无网络/相机/存储权限；Isaac 图像数据需通过 adb push 到应用外部目录（见 README_FEATURE_VO_ANDROID.md）。不是完整 SLAM，也不是真机验收。",
                13, color(R.color.xunjing_text), Typeface.DEFAULT);
        scopeBody.setLineSpacing(dp(4), 1.18f);
        addTop(scopeCard, scopeBody, 8);

        // --- Refresh metadata button ------------------------------------
        final Button button = new Button(this);
        button.setText("重新读取 nativeInfo()");
        button.setAllCaps(false);
        button.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        button.setTextColor(color(R.color.xunjing_primary_dark));
        button.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        button.setBackground(rounded(color(R.color.xunjing_chip_bg), dp(12), dp(1), color(R.color.xunjing_border)));
        button.setPadding(dp(16), dp(12), dp(16), dp(12));
        button.setMinHeight(dp(48));
        button.setStateListAnimator(null);
        button.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                refreshNativeInfo();
            }
        });
        final LinearLayout.LayoutParams buttonLp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        buttonLp.topMargin = dp(18);
        root.addView(button, buttonLp);

        final TextView footer = text(
                "v" + BuildConfig.VERSION_NAME + " · synthetic IESKF + feature VO · 仅离线研究回放，无真实传感器",
                11, color(R.color.xunjing_muted), Typeface.DEFAULT);
        footer.setGravity(Gravity.CENTER);
        addTop(root, footer, 14);

        return scroll;
    }

    private LinearLayout card() {
        final LinearLayout card = new LinearLayout(this);
        card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(dp(18), dp(16), dp(18), dp(16));
        card.setBackground(rounded(color(R.color.xunjing_surface), dp(14),
                dp(1), color(R.color.xunjing_border)));
        return card;
    }

    private TextView sectionHeading(String value) {
        final TextView heading = text(value, 12, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        heading.setLetterSpacing(0.06f);
        return heading;
    }

    private TextView addMetaRow(LinearLayout parent, String label, String value) {
        final LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setPadding(0, dp(7), 0, dp(7));
        final TextView labelView = text(label, 13, color(R.color.xunjing_muted), Typeface.DEFAULT);
        row.addView(labelView, new LinearLayout.LayoutParams(dp(98), ViewGroup.LayoutParams.WRAP_CONTENT));
        final TextView valueView = text(value, 13, color(R.color.xunjing_text), Typeface.DEFAULT);
        row.addView(valueView, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        parent.addView(row);
        return valueView;
    }

    private TextView text(String value, float sp, int textColor, Typeface typeface) {
        final TextView view = new TextView(this);
        view.setText(value);
        view.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        view.setTextColor(textColor);
        view.setTypeface(typeface);
        return view;
    }

    private void addTop(LinearLayout parent, View child, int topDp) {
        final LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(topDp);
        parent.addView(child, lp);
    }

    private static GradientDrawable rounded(int fillColor, int radius, int strokeWidth, int strokeColor) {
        final GradientDrawable drawable = new GradientDrawable();
        drawable.setShape(GradientDrawable.RECTANGLE);
        drawable.setColor(fillColor);
        drawable.setCornerRadius(radius);
        if (strokeWidth > 0) {
            drawable.setStroke(strokeWidth, strokeColor);
        }
        return drawable;
    }

    private int color(int resourceId) {
        return getColor(resourceId);
    }

    private int dp(int value) {
        return Math.round(TypedValue.applyDimension(
                TypedValue.COMPLEX_UNIT_DIP, value, getResources().getDisplayMetrics()));
    }

    // ---------------------------------------------------------------------
    // JNI metadata + honest error handling (e.g. APK on non-arm64 device)
    // ---------------------------------------------------------------------

    private void refreshNativeInfo() {
        try {
            final String info = NativeBridge.nativeInfo();
            final int targetApi = NativeBridge.nativeTargetApi();
            final boolean slamCore = NativeBridge.slamCoreAvailable();
            final boolean hardware = NativeBridge.slamHardwareReady();

            statusView.setText("● JNI 库已加载，nativeInfo() 调用成功");
            statusView.setTextColor(color(R.color.xunjing_success));
            rawInfoView.setText(info);
            nativeApiValueView.setText("API " + targetApi);
            slamCoreValueView.setText(slamCore ? "已接入（合成回放引擎）" : "未接入");
            hardwareValueView.setText(hardware ? "已接入" : "未接入（无相机/IMU）");
        } catch (Throwable error) {
            // Most likely UnsatisfiedLinkError on x86_64/32-bit devices: the APK only ships arm64-v8a.
            statusView.setText("● JNI 库加载失败：" + error.getClass().getSimpleName()
                    + (error.getMessage() == null ? "" : " — " + error.getMessage()));
            statusView.setTextColor(color(R.color.xunjing_error));
            rawInfoView.setText("（nativeInfo() 不可用；本 APK 仅包含 arm64-v8a 的 libxunjing_slam.so）");
            nativeApiValueView.setText("不可用");
            slamCoreValueView.setText("不可用");
            hardwareValueView.setText("不可用");
            slamButton.setEnabled(false);
            slamButton.setAlpha(0.5f);
            slamStatusView.setText("● JNI 库未加载，无法运行 SLAM 自测");
        }
    }

    // ---------------------------------------------------------------------
    // Real C++ engine synthetic self-test (background thread -> JNI -> JSON)
    // ---------------------------------------------------------------------

    private void runSlamSelfTest() {
        if (slamRunning) {
            return;
        }
        slamRunning = true;
        slamButton.setEnabled(false);
        slamButton.setAlpha(0.55f);
        slamStatusView.setTextColor(color(R.color.xunjing_primary));
        slamStatusView.setText("● 正在运行合成闭环自测（1201 IMU 样本 / 121 深度帧）…");
        slamSummaryView.setTextColor(color(R.color.xunjing_muted));
        slamSummaryView.setText("真实 C++ 引擎在后台线程执行中，请稍候（主机参考耗时约 5 s，设备耗时未测）。");
        slamJsonView.setText("（运行中…）");

        new Thread(new Runnable() {
            @Override
            public void run() {
                String result = null;
                String failure = null;
                try {
                    result = NativeBridge.runSyntheticSlamSelfTest();
                } catch (Throwable error) {
                    failure = error.getClass().getSimpleName()
                            + (error.getMessage() == null ? "" : ": " + error.getMessage());
                }
                final String finalResult = result;
                final String finalFailure = failure;
                runOnUiThread(new Runnable() {
                    @Override
                    public void run() {
                        if (isFinishing() || isDestroyed()) {
                            return;
                        }
                        finishSlamSelfTest(finalResult, finalFailure);
                    }
                });
            }
        }, "xunjing-slam-selftest").start();
    }

    private void finishSlamSelfTest(String json, String failure) {
        slamRunning = false;
        slamButton.setEnabled(true);
        slamButton.setAlpha(1.0f);

        if (failure != null || json == null) {
            slamStatusView.setTextColor(color(R.color.xunjing_error));
            slamStatusView.setText("● SLAM 自测异常：" + (failure == null ? "无返回" : failure));
            slamSummaryView.setTextColor(color(R.color.xunjing_muted));
            slamSummaryView.setText("未能完成自测；请确认安装的是 arm64-v8a 设备/镜像，并查看下方返回。");
            slamJsonView.setText(json == null ? "（无返回）" : json);
            return;
        }

        try {
            final JSONObject root = new JSONObject(json);
            final String status = root.optString("status", "UNKNOWN");
            if (!"OK".equals(status)) {
                slamStatusView.setTextColor(color(R.color.xunjing_error));
                slamStatusView.setText("● SLAM 引擎返回错误：" + root.optString("error", "unknown error"));
                slamSummaryView.setTextColor(color(R.color.xunjing_muted));
                slamSummaryView.setText("引擎已执行但自测未成功（status=" + status + "），详见原始 JSON。");
                slamJsonView.setText(root.toString(2));
                return;
            }

            final JSONObject m = root.getJSONObject("metrics");
            final JSONObject cfg = root.optJSONObject("config");
            final double openRmse = m.optDouble("openRmsePosM", Double.NaN);
            final double closedRmse = m.optDouble("closedRmsePosM", Double.NaN);
            final double closedTerminal = m.optDouble("closedTerminalPosErrM", Double.NaN);
            final double closedRotRmse = m.optDouble("closedRmseRotDeg", Double.NaN);
            final double inlierRatio = m.optDouble("inlierRatioOfCandidates", Double.NaN);
            final int attempts = m.optInt("updateAttempts", 0);
            final int successes = m.optInt("updateSuccesses", 0);
            final int failures = m.optInt("updateFailures", 0);
            final int mapFirst = m.optInt("mapPointsFirstFrame", 0);
            final int mapFinal = m.optInt("mapPointsFinal", 0);
            final int treeHeight = m.optInt("treeHeight", 0);
            final boolean treeValid = m.optBoolean("treeValid", false);
            final double runtimeSec = m.optDouble("runtimeSec", Double.NaN);
            final double meanUpdateMs = m.optDouble("meanUpdateMs", Double.NaN);
            final int imuSamples = m.optInt("imuSamples", 0);
            final int depthFrames = m.optInt("depthFrames", 0);
            final double improvePct = (openRmse > 0.0 && Double.isFinite(openRmse) && Double.isFinite(closedRmse))
                    ? (100.0 * (1.0 - closedRmse / openRmse)) : Double.NaN;

            slamStatusView.setTextColor(color(R.color.xunjing_success));
            slamStatusView.setText("● SLAM 合成自测完成（真实 C++ 引擎，status=OK）");
            slamSummaryView.setTextColor(color(R.color.xunjing_text));
            slamSummaryView.setText(String.format(Locale.US,
                    "开环纯 IMU 位置 RMSE：%.4f m\n"
                            + "闭环 IESKF 位置 RMSE：%.4f m（相对开环降低 %.1f%%）\n"
                            + "闭环终点位置误差：%.4f m · 姿态 RMSE：%.3f°\n"
                            + "更新：%d/%d 成功（失败 %d）· 内点/候选：%.2f%%\n"
                            + "地图：%d → %d 点 · ikd-Tree valid=%s · 高度 %d\n"
                            + "引擎实测耗时：%.2f s（平均每次 update %.1f ms）\n"
                            + "输入：seed %d · %d IMU 样本 · %d 深度帧 · 合成/离线 · GT 首帧锚定",
                    openRmse, closedRmse, improvePct, closedTerminal, closedRotRmse,
                    successes, attempts, failures, inlierRatio * 100.0,
                    mapFirst, mapFinal, treeValid ? "true" : "false", treeHeight,
                    runtimeSec, meanUpdateMs,
                    cfg == null ? 0L : cfg.optLong("seed", 0L), imuSamples, depthFrames));
            slamJsonView.setText(root.toString(2));
        } catch (JSONException error) {
            slamStatusView.setTextColor(color(R.color.xunjing_error));
            slamStatusView.setText("● SLAM 返回解析失败：" + error.getMessage());
            slamSummaryView.setTextColor(color(R.color.xunjing_muted));
            slamSummaryView.setText("JSON 已返回但无法解析，原始内容如下。");
            slamJsonView.setText(json);
        }
    }

    // ---------------------------------------------------------------------
    // Feature stereo VO on Isaac P0 image pairs (OpenCV 4.10 Android SDK)
    // ---------------------------------------------------------------------

    private static int countPngFiles(File dir) {
        if (dir == null || !dir.isDirectory()) {
            return 0;
        }
        final File[] files = dir.listFiles();
        if (files == null) {
            return 0;
        }
        int count = 0;
        for (File file : files) {
            if (file.isFile() && file.getName().toLowerCase(Locale.US).endsWith(".png")) {
                count++;
            }
        }
        return count;
    }

    private void runFeatureVoReplay() {
        if (voRunning) {
            return;
        }
        final File extDir = getExternalFilesDir(null);
        if (extDir == null) {
            voStatusView.setTextColor(color(R.color.xunjing_error));
            voStatusView.setText("● 外部文件目录不可用，无法运行特征 VO");
            return;
        }
        final String dataRoot = new File(extDir, "isaac").getAbsolutePath();
        final String outDir = new File(extDir, "vo_isaac_out").getAbsolutePath();
        voRunning = true;
        voButton.setEnabled(false);
        voButton.setAlpha(0.55f);
        voStatusView.setTextColor(color(R.color.xunjing_primary));
        voStatusView.setText("● 正在设备端运行特征 VO（Isaac P0，100 帧）…");
        voSummaryView.setTextColor(color(R.color.xunjing_muted));
        voSummaryView.setText("OpenCV SGBM/KLT/PnP 在后台线程执行；100 帧耗时未测（主机参考约 7 s），请耐心等待。");
        voJsonView.setText("（运行中…）");

        new Thread(new Runnable() {
            @Override
            public void run() {
                String result = null;
                String failure = null;
                try {
                    result = NativeBridge.runFeatureVoIsaacReplay(dataRoot, outDir, 100);
                } catch (Throwable error) {
                    failure = error.getClass().getSimpleName()
                            + (error.getMessage() == null ? "" : ": " + error.getMessage());
                }
                final String finalResult = result;
                final String finalFailure = failure;
                runOnUiThread(new Runnable() {
                    @Override
                    public void run() {
                        if (isFinishing() || isDestroyed()) {
                            return;
                        }
                        finishFeatureVoReplay(finalResult, finalFailure);
                    }
                });
            }
        }, "xunjing-vo-replay").start();
    }

    private void finishFeatureVoReplay(String json, String failure) {
        voRunning = false;
        voButton.setEnabled(true);
        voButton.setAlpha(1.0f);

        if (failure != null || json == null) {
            voStatusView.setTextColor(color(R.color.xunjing_error));
            voStatusView.setText("● 特征 VO 调用异常：" + (failure == null ? "无返回" : failure));
            voSummaryView.setTextColor(color(R.color.xunjing_muted));
            voSummaryView.setText("未能完成；请确认安装的是 arm64-v8a 设备/镜像，并检查下方返回。");
            voJsonView.setText(json == null ? "（无返回）" : json);
            return;
        }

        try {
            final JSONObject root = new JSONObject(json);
            final String status = root.optString("status", "UNKNOWN");
            if (!"OK".equals(status)) {
                final String code = root.optString("errorCode", "ERROR");
                final String message = root.optString("error", "unknown error");
                voStatusView.setTextColor(color(R.color.xunjing_error));
                voStatusView.setText("● 特征 VO 回放失败（" + code + "）");
                voSummaryView.setTextColor(color(R.color.xunjing_muted));
                voSummaryView.setText("未完成：" + message
                        + "\n请将 Isaac 数据（cam0/ cam1/ sim_meta.csv gt.csv）用 adb push 到应用外部目录 .../files/isaac；"
                        + "详见 README_FEATURE_VO_ANDROID.md。");
                voJsonView.setText(root.toString(2));
                return;
            }

            final JSONObject vo = root.getJSONObject("vo");
            final JSONObject ev = root.getJSONObject("evaluation");
            final int frames = vo.optInt("frames", 0);
            final int poseOk = vo.optInt("poseOk", 0);
            final int poseFail = vo.optInt("poseFail", 0);
            final int resets = vo.optInt("resets", 0);
            final int mapSize = vo.optInt("mapSizeFinal", 0);
            final int minInliers = vo.optInt("minInliers", 0);
            final int maxInliers = vo.optInt("maxInliers", 0);
            final double elapsed = vo.optDouble("elapsedWallSec", Double.NaN);
            final double meanTotal = vo.optDouble("meanTotalMs", Double.NaN);
            final double meanPnp = vo.optDouble("meanPnpMs", Double.NaN);

            if (!ev.optBoolean("ok", false)) {
                voStatusView.setTextColor(color(R.color.xunjing_warning));
                voStatusView.setText("● VO 已运行，但 GT 评测失败：" + ev.optString("error", "unknown"));
                voSummaryView.setTextColor(color(R.color.xunjing_text));
                voSummaryView.setText(String.format(Locale.US,
                        "VO 帧：%d（成功 %d / 失败 %d，reset %d）· 地图点 %d\n耗时：%.2f s（平均每帧 %.1f ms，PnP %.1f ms）\n"
                                + "轨迹文件：" + root.optString("files", ""),
                        frames, poseOk, poseFail, resets, mapSize, elapsed, meanTotal, meanPnp));
                voJsonView.setText(root.toString(2));
                return;
            }

            final int nEst = ev.optInt("nEstPoses", 0);
            final int nMatched = ev.optInt("nMatched", 0);
            final double ate = ev.optDouble("ateRmseM", Double.NaN);
            final double terminal = ev.optDouble("terminalErrorM", Double.NaN);
            final double ateMax = ev.optDouble("ateMaxM", Double.NaN);
            final double rotAo = ev.optDouble("rotRmseDegOrientationAnchored", Double.NaN);
            final double rpe05 = ev.optDouble("rpe05TransRmseM", Double.NaN);
            final double rpe05Rot = ev.optDouble("rpe05RotRmseDeg", Double.NaN);
            final double rpe10 = ev.optDouble("rpe10TransRmseM", Double.NaN);
            final double rpe10Rot = ev.optDouble("rpe10RotRmseDeg", Double.NaN);
            final double gtPath = ev.optDouble("gtPathLengthM", Double.NaN);
            final double estPath = ev.optDouble("estPathLengthM", Double.NaN);
            final boolean diverged = ev.optBoolean("divergedFlag", false);

            voStatusView.setTextColor(color(R.color.xunjing_success));
            voStatusView.setText("● 特征 VO 回放完成（真图 + OpenCV + PnP，status=OK）");
            voSummaryView.setTextColor(color(R.color.xunjing_text));
            voSummaryView.setText(String.format(Locale.US,
                    "VO 帧：%d（成功 %d / 失败 %d，reset %d）· 地图点 %d · 内点 %d–%d\n"
                            + "ATE RMSE：%.4f m · 终点：%.4f m · 最大：%.4f m · 匹配 %d/%d\n"
                            + "路径：GT %.4f m / 估计 %.4f m · 姿态 RMSE(定向锚定)：%.4f°\n"
                            + "RPE 0.5s：%.4f m / %.4f°；1.0s：%.4f m / %.4f°\n"
                            + "耗时：%.2f s（平均每帧 %.1f ms，其中 PnP %.1f ms）\n"
                            + "数据：Isaac P0 100 帧 640×480 RTX 真图 · VO only（无 IMU/VIO）· 离线回放%s",
                    frames, poseOk, poseFail, resets, mapSize, minInliers, maxInliers,
                    ate, terminal, ateMax, nMatched, nEst,
                    gtPath, estPath, rotAo,
                    rpe05, rpe05Rot, rpe10, rpe10Rot,
                    elapsed, meanTotal, meanPnp, diverged ? " · diverged" : ""));
            voJsonView.setText(root.toString(2));
        } catch (JSONException error) {
            voStatusView.setTextColor(color(R.color.xunjing_error));
            voStatusView.setText("● 特征 VO 返回解析失败：" + error.getMessage());
            voSummaryView.setTextColor(color(R.color.xunjing_muted));
            voSummaryView.setText("JSON 已返回但无法解析，原始内容如下。");
            voJsonView.setText(json);
        }
    }
}
