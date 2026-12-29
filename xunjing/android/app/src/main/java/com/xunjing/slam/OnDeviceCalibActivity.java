package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import com.xunjing.slam.calib.DynCalibNative;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * v11.0.0 / code20: on-device dynamic calibration (experimental).
 *
 * Selects a saved calib_dynamic/<session>/ directory from app storage (created by DynamicCalibActivity
 * or pushed as a fixture), then on a background thread:
 *   full pipeline: parse frames.csv/imu.csv/meta.json -> decode JPEG frames -> MonoSlamEngine (mono_vo
 *                  camera trajectory, T_wc, real frame sensor timestamps) -> hand-eye R_cam_imu/td/bias/QC
 *                  -> ondevice_calibration_full.json + .txt
 *   TUM override:  if the session contains camera_trajectory_tum.txt (e.g. host ORB/mono_vo trajectory),
 *                  run ONLY the hand-eye/QC on-device, clearly labelled "host_tum_override / hand-eye only"
 *                  -> ondevice_calibration_tumoverride.json + .txt
 *
 * R/td only. t_cam_imu is NOT estimated (monocular arbitrary scale; needs VIO/body/stereo). No calibration
 * profile is written. Experimental; Mi 8 SE real device not tested; AVD/simulated fixture only validates
 * the pipeline. The hand-eye estimator is a self-contained Java port (OnDeviceHandEye.java) of the same
 * rotation-only model (see README), NOT the vio_calib C++ B10 library (not yet delivered at build time).
 * No GT is read or pushed by this activity; GT comparison is done offline only and marked simulated.
 */
public final class OnDeviceCalibActivity extends Activity {
    private static final String TAG = "OnDeviceCalib";
    private static final int MAX_VO_FRAMES = 1200;
    private static final int VO_PRESET_FIRST = 1;   // upstream EuRoC MH01 preset
    private static final int[] KLT_LAGS = {1, 2, 4};
    private static final int KLT_NFEAT = 800; private static final double KLT_FB_MAX = 2.0;
    private static final int KLT_WIN = 21, KLT_MAX_LEVEL = 4;
    private static final double KLT_RANSAC = 1.5, KLT_MIN_INL = 25, KLT_MAX_ANG = 45.0;
    private static final int KLT_SWEEPS = 300; private static final double KLT_HUBER = 1.0;
    private static final double KLT_GATE_DEG = 25.0;      // v14 gyro-magnitude gate g25 (host g25+f.002: CI 24ms best, split 1.756, p90 1.687; g10 host R_err .362/split .725 but CI 29)
    private static final double KLT_GATE_FSCALE = 0.002;  // B10 soft_l1 f_scale_rad via options JSON (B10 core unchanged)
    private static final int VO_PRESET_FALLBACK = 3; // speed-first EuRoC replay preset
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService exec = Executors.newSingleThreadExecutor();
    private final AtomicBoolean abort = new AtomicBoolean(false);
    private ScrollView scroll;
    private LinearLayout listBox;
    private TextView status, detail, resultText, noteText;
    private Button btnFull, btnOverride, btnRefresh, btnVo, btnKltV13;
    private File baseDir, resultDir;
    private final List<Session> sessions = new ArrayList<>();
    private int selected = -1;
    private volatile boolean running = false;
    private volatile long lastProgressUi = 0;

    private static final class Session {
        File dir; String name; int nFrames = 0; double fps = 0; int gyroHz = 0; String origin = "", device = "";
        boolean synthetic = false, real = false, hasOverride = false; String invalid = "";
        JSONObject meta;
    }
    private static final class FrameRef { long tsNs; String path; }
    private static final class TumRow { long tsNs; double[][] R; double[] t; }

    private static final class SessionData {
        Session s; JSONObject meta; int w = 0, h = 0; double fx, fy, cx, cy; double[] dist = new double[0]; String intrSource = "";
        List<FrameRef> frames = new ArrayList<>();
        double[] gyroT, accelT; double[][] gyro, accel;
        String parseError = "";
    }

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        baseDir = new File(getExternalFilesDir(null) != null ? getExternalFilesDir(null) : getFilesDir(), "calib_dynamic");
        resultDir = new File(baseDir, "ondevice_results");
        setContentView(buildUi());
        AppLog.event("ODC", "open on-device calibration page (experimental v11; R/td only; t not estimated; no profile write; Java hand-eye; TUM override labelled separately)");
        refreshSessions(true);
    }

    private View buildUi() {
        ScrollView sv = new ScrollView(this); scroll = sv; sv.setBackgroundColor(Color.parseColor("#071219")); sv.setFillViewport(true);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL);
        int pad = MonoUi.dp(this, 12); root.setPadding(pad, pad, pad, MonoUi.dp(this, 24));
        sv.addView(root, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        LinearLayout tr = new LinearLayout(this); tr.setOrientation(LinearLayout.HORIZONTAL); tr.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onBackPressed(); } }); tr.addView(back);
        TextView title = MonoUi.title(this, "本机标定（R/td · 实验）", 15.5f, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 8); tr.addView(title, tlp); root.addView(tr);

        TextView intro = MonoUi.text(this, "v11 实验：在手机本机对已保存的 `calib_dynamic/<session>/` 做**相机-IMU 手眼标定（仅 R_cam_imu + td + 陀螺零偏 + QC）**。\n全流程：解析 frames.csv/imu.csv/meta.json → 后台 JPEG 解码 → MonoSlamEngine（Mono VO，T_wc，真实帧时间戳）→ 手眼/QC → 页面 + 导出 JSON/TXT。\n仅手眼验证：若 session 内放了 host 相机 TUM（camera_trajectory_tum.txt），可跳过 VO 只跑手机端手眼（明确标 TUM-override / 仅手眼验证，不冒充全流程）。\n局限：单目无米制 → **t_cam_imu 不估**（需 VIO/body/立体）；不写入标定 profile；实验版；Mi 8 SE 真机未测；AVD/模拟夹具仅验证管线，不代表真机精度。", 9.6f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, intro, 6);

        TextView warn = MonoUi.text(this, "v14 新主前端：**gyro 幅值门控 KLT g25° + B10 f_scale=0.002**（对每条相对旋转边比较 |angle(R_rel)−去静偏gyro积分角|，>25° 剔除；只用旋转幅值做粗差门控，不用轴向/td；B10 f_scale_rad 经 options JSON 传，核心未改）；「▶ KLT v13 配置（对照）」保留 lags1,2,4/无门控/B10 默认 f.02；mono_vo 与 TUM override 保留；**阈值未降**，QC 不过仍 `handeye=null`+诊断值；诊断值绝不写 profile/绝不用于 SLAM。\n" + "v13 诊断透明化：QC 未通过但手眼已算出时，页面新增清晰分隔的「诊断值 · QC 未通过 · 仅供实验；不是标定 / 不写 profile / 未用于 SLAM」块：显示 C++ B10 raw R_cam_imu 矩阵/Euler、td、td CI、gyro bias、残差、split、pairs、失败原因；JSON 新增 `diagnostic_handeye`/`diagnostic_policy`，**`handeye` 仍为 null、status=failed**；TUM-override PASS 照常输出 handeye；AVD 静态 fail-fast 无诊断（无估）；不降阈值。\n" + "v12 主前端：**KLT 相对旋转**（ORB 角点检测→KLT 亚像素跟踪 lags 1,2,4→essential 相对旋转→鲁棒 SO(3) 旋转平均；纯视觉、无 GT）；mono_vo 为 v11 对照/fallback；ORB+essential 直链（iekf task-59 host 负结果 R_err≈180°/split 8–14°）不集成，仅引用。页面 QC 未降阈值：v12 起 CI>12ms、residual p90>4° 也计入 fail（此前 v11 仅检查级）。\n⚠ AVD 自带采集（静态场景、gyro≈0）预期提示「激励不足/无法标定」；EuRoC 模拟夹具（仅 frames/imu/meta/README，无 GT）用于验证全流程；若 VO 轨迹差会如实失败，不输出假 R/td。\n实现：手眼主引擎 = vio_calib C++ B10 JNI（libdyn_calib_jni.so，nativeCalibrateFromStrings；纯 Eigen/C++17）；失败/不可用时回退 Java OnDeviceHandEye（同模型自包含实现）；两者逐项对照写 handeye_engine_comparison（C++ vs Java R 差/td 差）；详见 README_V11_ONDEVICE_CALIB.md。", 8.9f, getColor(R.color.studio_teal), Typeface.DEFAULT);
        warn.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, warn, 6);

        LinearLayout hr = new LinearLayout(this); hr.setOrientation(LinearLayout.HORIZONTAL); hr.setGravity(Gravity.CENTER_VERTICAL);
        TextView sl = MonoUi.bold(this, "选择已保存 session（calib_dynamic/*）", 10.5f, getColor(R.color.studio_text)); hr.addView(sl);
        btnRefresh = MonoUi.small(this, "刷新"); btnRefresh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!running) refreshSessions(true); } });
        LinearLayout.LayoutParams rlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT); rlp.leftMargin = MonoUi.dp(this, 8); hr.addView(btnRefresh, rlp);
        MonoUi.addTop(this, root, hr, 8);
        listBox = new LinearLayout(this); listBox.setOrientation(LinearLayout.VERTICAL); MonoUi.addTop(this, root, listBox, 4);

        detail = MonoUi.text(this, "（未选择 session）", 9.2f, getColor(R.color.studio_muted), Typeface.DEFAULT); detail.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, detail, 4);

        LinearLayout br = new LinearLayout(this); br.setOrientation(LinearLayout.HORIZONTAL);
        btnFull = MonoUi.pill(this, "▶ KLT 门控+f_scale 全流程（v14 新）", true); btnFull.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startRun("klt_gate_full"); } });
        LinearLayout.LayoutParams flp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.7f); br.addView(btnFull, flp);
        btnOverride = MonoUi.small(this, "▶ 仅手眼验证（host TUM）"); btnOverride.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startRun("tum_override"); } });
        LinearLayout.LayoutParams olp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); olp.leftMargin = MonoUi.dp(this, 5); br.addView(btnOverride, olp);
        MonoUi.addTop(this, root, br, 8);
        LinearLayout vrow = new LinearLayout(this); vrow.setOrientation(LinearLayout.HORIZONTAL);
        btnKltV13 = MonoUi.small(this, "▶ KLT v13 配置（对照）"); btnKltV13.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startRun("klt_full"); } });
        vrow.addView(btnKltV13, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        btnVo = MonoUi.small(this, "▶ mono_vo（v11 对照）"); btnVo.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startRun("full"); } });
        LinearLayout.LayoutParams vlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); vlp.leftMargin = MonoUi.dp(this, 5); vrow.addView(btnVo, vlp);
        MonoUi.addTop(this, root, vrow, 5);
        TextView vhint = MonoUi.text(this, "v14: gyro幅值门控 g25°（|Δangle|>25° 剔边）+ B10 f_scale=0.002；v13 配置: lags1,2,4 无门控/默认 f.02；阈值未降；ORB+essential 直链不集成", 8.2f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        MonoUi.addTop(this, root, vhint, 4);

        status = MonoUi.text(this, "状态：待选择 session。", 9.8f, getColor(R.color.studio_teal), Typeface.DEFAULT); status.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, status, 8);
        resultText = MonoUi.text(this, "", 9.1f, getColor(R.color.studio_text), Typeface.DEFAULT); resultText.setLineSpacing(MonoUi.dp(this, 2), 1.1f); MonoUi.addTop(this, root, resultText, 4);

        noteText = MonoUi.text(this, "说明/限制：\n• 仅估计 R_cam_imu（cam←imu，p_cam=R_CI·p_imu）、Euler xyz、td（t_imu=t_cam_stamp+td，VINS 同号）、gyro bias、残差与分半 R 差、QC；**不估 t_cam_imu**（单目任意尺度；需 VIO/米制 body/立体）；不改任何标定 profile/不写外参到现有 profile。\n• 全流程轨迹来自 MonoSlamEngine（mono_vo 2.1.0，preset 1 优先，失败则 preset 3 重试；640×480 meta K/D；最多 1200 帧），T_wc + 真实 sensor_timestamp_ns；仅 TRACKING 帧导出 `camera_trajectory_tum_ondevice.txt`（标准 TUM：timestamp_sec tx ty tz qx qy qz qw，T_wc）；不会覆盖 host TUM。\n• v12 主前端 KLT 相对旋转：ORB 角点检测（仅 detect）→ KLT 直接跟踪到 i+lag（lags 1,2,4；FB≤2px）→ findEssentialMat RANSAC×2 + recoverPose → 相对旋转边 → BFS 链初始化 + 鲁棒 SO(3) 旋转平均（Huber 1° + 3 轮离群边剔除；t=0；纯视觉）→ 800 帧 R_wc → `camera_trajectory_tum_ondevice.txt`（同时保留 `camera_trajectory_tum_klt.txt`）；ORB+essential 直链 host 负结果未集成（仅引用）；mono_vo 全流程为 v11 对照/fallback。\n• TUM-override：读取 session 内 `camera_trajectory_tum.txt`（自动识别秒/ns 时间戳、标准/tqw 布局；T_wc），手机端只做手眼/QC；结果 `mode=tum_override_handeye_only`，不得当作全流程结果。\n• QC：gyro/accel 激励（轴 std/模长）、采样率、静止窗、timebase（meta.camera.timestamp_source 须=1 REALTIME）、轨迹帧数/跨度、手眼 pairs≥30、残差、分半 R 差、td 网格 CI；任一 fail → `ready_for_R_td=false` 且 handeye=null（不输出假 R/td）；warn 可继续但明确显示。\n• v14：新主前端 **gyro 幅值门控 KLT g25° + B10 f_scale_rad=0.002**：KLT JNI 新增 `nativeSetGyro(tsSec,gx,gy,gz,gateDeg)`，对每条相对旋转边用「去静偏（最静 1s 窗）gyro 积分角模长」与「essential R_rel 角」比较，|差|>25° 的边在进入旋转平均前剔除（g25；仅用旋转幅值做粗差门控，不用轴向/td，不是 VIO）；B10 现有 options JSON 传 `{\"f_scale_rad\":0.002}`（soft_l1 尺度；B10 核心/.so 未改）；`▶ KLT v13 配置（对照）` 保留 lags1,2,4/无门控/f.02；结果区分 `frontend=klt_relrot_gate` vs `klt_relrot`、`ondevice_calibration_kltgate` vs `_klt`；阈值未降/不截断；QC 不过仍 handeye=null+诊断值（非标定/不写 profile/未用于 SLAM）。\n• v13 诊断透明化：QC 失败但手眼已算出时，页面在「诊断值 · QC 未通过 · 仅供实验」分隔块显示 C++ B10 raw R_cam_imu（矩阵/Euler）、td、td CI、gyro bias、残差、分半、pairs、失败原因；JSON 增加 `diagnostic_handeye`/`diagnostic_policy`（`handeye` 仍为 null、`status=failed_no_calibration`）；TXT 增加 DIAGNOSTIC HAND-EYE 段；**诊断值不是标定结果、不写 profile、未用于 SLAM/导航、不可作为真机精度**；AVD 静态 fail-fast 无诊断；TUM override PASS 仍正常输出 handeye；QC 阈值未降。\n• 输出：`calib_dynamic/<session>/ondevice_calibration_<mode>.json` + `.txt`，并复制到 `calib_dynamic/ondevice_results/`；同时写 `camera_trajectory_tum.txt`（全流程）供复核；可 adb pull。\n• AVD 静态采集（gyro≈0）预检即失败并跳过 KLT/VO；模拟夹具（synthetic_from_EuRoC_MH01）仅验证管线；真机 Mi 8 SE 需真实 6 轴动态采集，未测。", 8.6f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        noteText.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, root, noteText, 8);
        return sv;
    }

    // ------------------------- session discovery -------------------------
    private void refreshSessions(boolean autoSelect) {
        sessions.clear();
        File[] dirs = baseDir != null ? baseDir.listFiles() : null;
        if (dirs != null) {
            Arrays.sort(dirs, new Comparator<File>() { @Override public int compare(File a, File b) { return b.getName().compareTo(a.getName()); } });
            for (File d : dirs) {
                if (!d.isDirectory() || d.getName().equals("ondevice_results")) continue;
                Session s = readSessionHeader(d);
                if (s != null) sessions.add(s);
            }
        }
        selected = -1;
        if (!sessions.isEmpty()) {
            if (autoSelect) {
                selected = 0;
                for (int i = 0; i < sessions.size(); i++) if (sessions.get(i).hasOverride && sessions.get(i).name.contains("fixture")) { selected = i; break; }
            }
        }
        rebuildListUi();
        updateButtons();
        updateDetail();
    }

    private Session readSessionHeader(File d) {
        File fc = new File(d, "frames.csv"), ic = new File(d, "imu.csv"), mj = new File(d, "meta.json");
        if (!fc.isFile() || !ic.isFile() || !mj.isFile()) return null;
        Session s = new Session(); s.dir = d; s.name = d.getName();
        try {
            s.meta = new JSONObject(readText(mj));
            JSONObject cam = s.meta.optJSONObject("camera");
            JSONObject cap = s.meta.optJSONObject("capture");
            JSONObject qc = s.meta.optJSONObject("qc");
            s.nFrames = cap != null ? cap.optInt("n_frames", 0) : 0;
            s.fps = qc != null ? qc.optDouble("fps_median", 0) : 0;
            if (s.fps <= 0 && cam != null) s.fps = cam.optDouble("actual_fps", cam.optDouble("target_fps", 0));
            s.gyroHz = (int) Math.round(qc != null ? qc.optDouble("imu_rate_gyro_hz", qc.optDouble("imu_rate_accel_hz", 0)) : 0);
            s.origin = s.meta.optString("data_origin", "");
            s.real = s.meta.optBoolean("is_real_mobile_capture", false);
            s.synthetic = s.origin.startsWith("synthetic") || s.origin.contains("EuRoC") || s.origin.contains("euroc");
            JSONObject dev = s.meta.optJSONObject("device");
            s.device = dev != null ? dev.optString("model", "") : "";
            s.hasOverride = new File(d, "camera_trajectory_tum.txt").isFile();
            if (s.nFrames <= 0) s.nFrames = countLines(fc) - 1;
            if (s.fps <= 0 && s.nFrames > 0) s.fps = s.nFrames / 40.0;
        } catch (Throwable t) { s.invalid = "meta parse: " + t; }
        return s;
    }

    private void rebuildListUi() {
        listBox.removeAllViews();
        if (sessions.isEmpty()) {
            TextView e = MonoUi.text(this, "未找到已保存 session（calib_dynamic/*/ 需含 frames.csv + imu.csv + meta.json）。请先在「动态标定采集」录一段，或用 adb push 夹具到 Android/data/com.xunjing.slam/files/calib_dynamic/<session>/。", 9f, getColor(R.color.studio_muted), Typeface.DEFAULT);
            e.setLineSpacing(MonoUi.dp(this, 2), 1.12f); listBox.addView(e); return;
        }
        for (int i = 0; i < sessions.size(); i++) {
            final int idx = i; final Session s = sessions.get(i);
            String label = (i == selected ? "● " : "○ ") + s.name + "\n" + s.nFrames + " 帧 · " + String.format(Locale.US, "%.1f", s.fps) + " fps · IMU " + s.gyroHz + " Hz · " + s.origin + (s.hasOverride ? " · [host TUM override 可用]" : "") + (s.synthetic ? " · 模拟夹具" : "") + (s.real ? " · 真机" : "");
            Button b = MonoUi.small(this, label);
            b.setGravity(Gravity.LEFT); b.setAllCaps(false);
            b.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (running) return; selected = idx; rebuildListUi(); updateButtons(); updateDetail(); } });
            MonoUi.addTop(this, listBox, b, 4);
        }
    }

    private void updateButtons() {
        boolean has = selected >= 0 && selected < sessions.size();
        btnFull.setEnabled(has && !running); btnVo.setEnabled(has && !running); btnVo.setAlpha(has && !running ? 1f : 0.45f); btnKltV13.setEnabled(has && !running); btnKltV13.setAlpha(has && !running ? 1f : 0.45f);
        btnOverride.setEnabled(has && !running && sessions.get(selected).hasOverride);
        btnRefresh.setEnabled(!running);
        btnFull.setAlpha(has && !running ? 1f : 0.45f); btnOverride.setAlpha(has && !running && sessions.get(selected).hasOverride ? 1f : 0.45f);
        btnOverride.setText(has && sessions.get(selected).hasOverride ? "▶ 仅手眼验证（host TUM）" : "▶ 仅手眼验证（无 TUM）");
    }

    private void updateDetail() {
        if (selected < 0 || selected >= sessions.size()) { detail.setText("（未选择 session）"); return; }
        Session s = sessions.get(selected);
        detail.setText("已选：" + s.name + " · " + s.nFrames + " 帧 · " + String.format(Locale.US, "%.1f", s.fps) + " fps · IMU ~" + s.gyroHz + " Hz\n数据来源：" + s.origin + "（is_real_mobile_capture=" + s.real + "；" + (s.synthetic ? "模拟夹具，仅验证管线" : (s.real ? "真机采集" : "未知来源")) + "）· 设备 " + s.device + "\n目录：" + s.dir.getAbsolutePath() + "\nhost TUM override：" + (s.hasOverride ? "camera_trajectory_tum.txt 存在 → 可仅手眼验证（明确标注 TUM-override）" : "无（仅可全流程）") + (s.invalid.isEmpty() ? "" : "\n⚠ " + s.invalid));
    }

    private void startRun(String mode) {
        if (running) return;
        if (selected < 0 || selected >= sessions.size()) { toast("请先选择一个 session"); return; }
        if (mode.equals("tum_override") && !sessions.get(selected).hasOverride) { toast("该 session 无 camera_trajectory_tum.txt，不能做 TUM-override 手眼验证"); return; }
        final Session s = sessions.get(selected); running = true; abort.set(false);
        updateButtons();
        String runDesc = "klt_gate_full".equals(mode) ? "KLT 门控+f_scale 全流程运行中（JPEG→ORB→KLT→essential→gyro门控g25→SO(3)平均→B10 f.002→QC）" : ("klt_full".equals(mode) ? "KLT v13 配置对照运行中（lags1,2,4 无门控、B10 默认 f.02）" : ("full".equals(mode) ? "mono_vo 全流程运行中（JPEG 解码 → MonoSlamEngine → 手眼/QC）" : "TUM-override 仅手眼运行中（读 host TUM → 手眼/QC）"));
        status.setText("状态：● " + runDesc + " … 请稍候，勿退出。");
        resultText.setText("");
        AppLog.event("ODC", "START mode=" + mode + " session=" + s.name + " frames=" + s.nFrames + " origin=" + s.origin);
        Log.i(TAG, "ODC_START mode=" + mode + " session=" + s.name + " frames=" + s.nFrames + " origin=" + s.origin);
        exec.execute(new Runnable() { @Override public void run() { runPipeline(s, mode); } });
    }

    private void progress(final String msg) {
        long now = SystemClock.elapsedRealtime();
        if (now - lastProgressUi < 350) return; lastProgressUi = now;
        ui.post(new Runnable() { @Override public void run() { if (running) status.setText("状态：● " + msg); } });
    }

    // ------------------------- pipeline -------------------------
    private void runPipeline(Session s, String mode) {
        long t0 = SystemClock.elapsedRealtime(); JSONObject out = new JSONObject();
        try {
            SessionData d = parseSession(s);
            JSONObject traj = new JSONObject(); JSONObject qc = new JSONObject(); Object heJson = JSONObject.NULL;
            List<String> fails = new ArrayList<>(), warns = new ArrayList<>(); JSONArray checks = new JSONArray();
            out.put("schema", "xunjing.ondevice_calibration.v1"); out.put("app", "寻径·单目SLAM"); out.put("version", "14.0.0"); out.put("version_code", 23);
            out.put("generated_at", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ssZ", Locale.US).format(new Date()));
            out.put("session", s.name); out.put("mode", mode); out.put("data_origin", s.origin); out.put("is_real_mobile_capture", s.real); out.put("is_emulator_or_synthetic", !s.real);
            out.put("capture_only", false); out.put("on_device_calibration", true);
            out.put("translation", "not_estimated: monocular arbitrary scale; t_cam_imu requires VIO/metric body/stereo (t 不估)");
            out.put("impl", "Java OnDeviceHandEye (self-contained rotation-only hand-eye; td grid + GN/soft_l1; same model as vio_calib Python); not the C++ B10 library");
            if (!d.parseError.isEmpty()) throw new IllegalStateException(d.parseError);
            // ---- trajectory ----
            String frontend = "klt_gate_full".equals(mode) ? "klt_relrot_gate" : ("klt_full".equals(mode) ? "klt_relrot" : ("full".equals(mode) ? "mono_vo" : "host_tum_override"));
            boolean gyroFail = false;
            VoResult vo = null; List<TumRow> tum = new ArrayList<>();
            if ("klt_gate_full".equals(mode) || "klt_full".equals(mode) || "full".equals(mode)) {
                // gyro excitation precheck: fail fast (and do NOT fabricate a trajectory/calibration)
                double[] pre = preqGyro(d);
                boolean gyroEx = pre[0] >= 2 && pre[1] >= 0.08;
                if (!gyroEx) {
                    gyroFail = true;
                    fails.add("excitation.gyro: 陀螺激励不足（gyro 三轴 std 最大=" + String.format(Locale.US, "%.4f", pre[2]) + " rad/s，p95|g|=" + String.format(Locale.US, "%.4f", pre[1]) + "）— AVD 虚拟传感器静态/无 6 轴运动；无法标定；已跳过 " + ("klt_full".equals(mode) || "klt_gate_full".equals(mode) ? "KLT" : "VO"));
                    traj.put("frontend", frontend); traj.put("source", "none (skipped: gyro excitation precheck failed)"); traj.put("status", "skipped_no_gyro_excitation"); traj.put("n_frames_csv", d.frames.size());
                    checks.put(new JSONObject().put("check", "excitation.gyro").put("value", pre[1]).put("level", "fail").put("msg", "gyro 激励不足（轴 std 最大 " + String.format(Locale.US, "%.4f", pre[2]) + " rad/s）"));
                } else if ("klt_gate_full".equals(mode) || "klt_full".equals(mode)) {
                    final boolean gate = "klt_gate_full".equals(mode);
                    progress(gate ? "KLT 门控+f_scale 全流程运行中：800 帧 JPEG→ORB→KLT→essential→gyro门控g25→SO(3)平均→B10 f.002 …" : "KLT v13 配置对照运行中：800 帧 JPEG→ORB→KLT lags1,2,4→SO(3)平均→B10 默认 f.02 …");
                    KltResult kr = runKltAttempt(d, s, gate);
                    tum = kr.tum;
                    traj.put("frontend", gate ? "klt_relrot_gate" : "klt_relrot");
                    traj.put("klt_variant", gate ? "gyro_gated_klt_g25" : "v13_klt_ungated");
                    traj.put("source", gate ? "xunjing KLT+essential relative rotations + v14 gyro-magnitude gate g25deg (reject edges with |angle(R_rel) - bias-corrected gyro integral angle| > 25deg; static bias = quietest 1s window; magnitude-only gross-outlier gating, no axis/td used; not a VIO) + robust SO(3) averaging; B10 hand-eye with f_scale_rad=0.002; t=0; ORB corner detect + KLT lags 1,2,4; on-device OpenCV C++ JNI" : "xunjing KLT+essential relative-rotation frontend v13 config (on-device OpenCV C++ JNI; pure vision, no IMU; ORB corner detect + KLT subpixel tracking lags 1,2,4 + robust SO(3) rotation averaging; no gate; B10 default f_scale_rad=0.02; t=0)");
                    traj.put("status", kr.tum.size() >= 30 ? "ok" : "failed");
                    traj.put("n_frames_csv", d.frames.size()); traj.put("n_processed", kr.processed); traj.put("n_tracking_poses", kr.tum.size());
                    traj.put("tracking_fraction", kr.processed > 0 ? Math.round(kr.tum.size() * 10000.0 / kr.processed) / 10000.0 : 0);
                    traj.put("elapsed_ms", kr.elapsedMs); traj.put("avg_ms", kr.avgMs); traj.put("decode_fail", kr.decodeFail);
                    traj.put("klt_stats", kr.stats); traj.put("config", new JSONObject().put("width", d.w).put("height", d.h).put("fx", d.fx).put("fy", d.fy).put("cx", d.cx).put("cy", d.cy).put("dist", new JSONArray(d.dist)).put("lags", new JSONArray().put(1).put(2).put(4)).put("nfeat", KLT_NFEAT).put("fb_max", KLT_FB_MAX).put("win", KLT_WIN).put("max_level", KLT_MAX_LEVEL).put("ransac_px", KLT_RANSAC).put("min_inliers", KLT_MIN_INL).put("max_angle_deg", KLT_MAX_ANG).put("sweeps", KLT_SWEEPS).put("huber_deg", KLT_HUBER).put("gate_deg", gate ? KLT_GATE_DEG : 0.0).put("gate_applied", gate).put("f_scale_rad", gate ? KLT_GATE_FSCALE : 0.02).put("klt_variant", gate ? "gyro_gated_klt_g25" : "v13_klt_ungated").put("max_frames", MAX_VO_FRAMES));
                    traj.put("tum_file", "camera_trajectory_tum_ondevice.txt"); traj.put("tum_layout", "standard TUM: timestamp_sec tx ty tz qx qy qz qw (T_wc); t=0; seconds absolute elapsedRealtime"); traj.put("tum_copy", gate ? "camera_trajectory_tum_klt_gate.txt" : "camera_trajectory_tum_klt.txt");
                    if (kr.tum.size() < 30) fails.add("camera_trajectory_insufficient: KLT rows=" + kr.tum.size() + "（processed " + kr.processed + "）— 无法标定");
                    else if (kr.tum.size() < Math.max(60, (int) (0.5 * kr.processed))) warns.add("camera_trajectory_low_coverage: KLT rows " + kr.tum.size() + "/" + kr.processed);
                } else {
                    progress("VO 运行中：preset " + VO_PRESET_FIRST + "，0/" + d.frames.size());
                    int maxFrames = Math.min(d.frames.size(), MAX_VO_FRAMES);
                    vo = runVoAttempt(d, VO_PRESET_FIRST, maxFrames, s);
                    if (vo.trackingPoses < Math.max(40, (int) (0.35 * vo.processed))) {
                        progress("preset " + VO_PRESET_FIRST + " 跟踪不足（" + vo.trackingPoses + "/" + vo.processed + "），重试 preset " + VO_PRESET_FALLBACK + " …");
                        VoResult firstVo = vo;
                        VoResult v2 = runVoAttempt(d, VO_PRESET_FALLBACK, maxFrames, s);
                        v2.attempts.put(firstVo.attempt);
                        if (v2.trackingPoses > firstVo.trackingPoses) { vo = v2; } else { firstVo.attempts.put(v2.attempt); vo = firstVo; }
                    }
                    writeTumFile(s.dir, vo, d);
                    tum = vo.tum;
                    traj.put("frontend", "mono_vo");
                    traj.put("source", "xunjing MonoSlamEngine (mono_vo 2.1.0, pure vision, no IMU) on-device JPEG decode — v11 fallback/对照");
                    traj.put("status", vo.trackingPoses >= 30 ? "ok" : "failed");
                    traj.put("n_frames_csv", d.frames.size()); traj.put("n_processed", vo.processed); traj.put("n_frames_cap", maxFrames); traj.put("n_tracking_poses", vo.trackingPoses);
                    traj.put("tracking_fraction", vo.processed > 0 ? Math.round(vo.trackingPoses * 10000.0 / vo.processed) / 10000.0 : 0);
                    traj.put("first_tracking_frame", vo.firstTrack); traj.put("resets", vo.resets); traj.put("init_restarts", vo.initRestarts); traj.put("decode_fail", vo.decodeFail);
                    traj.put("elapsed_ms", vo.elapsedMs); traj.put("avg_vo_ms", vo.avgVoMs); traj.put("preset_attempts", vo.attempts);
                    traj.put("engine_info", vo.engineInfo); traj.put("config", new JSONObject().put("width", d.w).put("height", d.h).put("fx", d.fx).put("fy", d.fy).put("cx", d.cx).put("cy", d.cy).put("dist", new JSONArray(d.dist)).put("preset_first", VO_PRESET_FIRST).put("preset_fallback", VO_PRESET_FALLBACK).put("max_frames", MAX_VO_FRAMES));
                    traj.put("tum_file", "camera_trajectory_tum_ondevice.txt"); traj.put("tum_layout", "standard TUM: timestamp_sec tx ty tz qx qy qz qw (T_wc); seconds absolute elapsedRealtime");
                    if (vo.trackingPoses < 30) fails.add("camera_trajectory_insufficient: 仅 " + vo.trackingPoses + " 帧 TRACKING（processed " + vo.processed + "，resets " + vo.resets + "）— 低纹理/运动不足/AVD 静态场景可能导致；无法标定");
                    else if (vo.trackingPoses < Math.max(60, (int) (0.5 * vo.processed))) warns.add("camera_trajectory_low_coverage: tracking " + vo.trackingPoses + "/" + vo.processed);
                }
            } else {
                File tf = new File(s.dir, "camera_trajectory_tum.txt");
                tum = parseTum(tf); traj.put("frontend", "host_tum_override"); traj.put("source", "host_tum_override (camera_trajectory_tum.txt); hand-eye only"); traj.put("status", tum.size() >= 2 ? "ok" : "failed");
                traj.put("tum_file", tf.getAbsolutePath()); traj.put("n_poses", tum.size()); traj.put("n_frames_csv", d.frames.size()); traj.put("note", "TUM-override / 仅手眼验证：相机轨迹来自 host（非本机 KLT/mono_vo 全流程）；不能当作全流程结果，也不冒充真机标定精度");
                checks.put(new JSONObject().put("check", "trajectory.source").put("value", "host_tum_override").put("level", "warn").put("msg", "仅手眼验证：TUM override（非本机全流程）"));
                warns.add("tum_override_handeye_only: 相机轨迹来自 host TUM，非本机全流程；仅用于验证手机端手眼/QC");
                if (tum.size() < 30) fails.add("camera_trajectory_insufficient: host TUM poses=" + tum.size());
            }
            // ---- hand-eye + QC ----
            OnDeviceHandEye.Out he = null;
            for (String f : fails) if (f.startsWith("excitation.gyro")) gyroFail = true;
            boolean timebaseOk = true; int tsSrc = -1;
            if (d.meta != null && d.meta.optJSONObject("camera") != null) tsSrc = d.meta.optJSONObject("camera").optInt("timestamp_source", -1);
            timebaseOk = tsSrc == 1; if (!timebaseOk) fails.add("timebase: meta.camera.timestamp_source=" + tsSrc + "（需 1=REALTIME 才能与传感器同基）");
            boolean haveTraj = tum.size() >= 2;
            if (haveTraj && !gyroFail && !hasFail(fails, "camera_trajectory")) {
                progress("手眼标定/QC 运行中（pairs 构建 + td 网格 + GN）…");
                double[] camT = new double[tum.size()]; double[][][] camR = new double[tum.size()][][]; double[][] camP = new double[tum.size()][];
                for (int i = 0; i < tum.size(); i++) { camT[i] = tum.get(i).tsNs / 1e9; camR[i] = tum.get(i).R; camP[i] = tum.get(i).t; }
                OnDeviceHandEye.F_SCALE = "klt_gate_full".equals(mode) ? KLT_GATE_FSCALE : 0.02; // v14: align Java fallback/cross-check soft_l1 scale with B10 f_scale_rad for gated run
                OnDeviceHandEye.Out heJava = OnDeviceHandEye.estimate(camT, camR, camP, d.gyroT, d.gyro, d.accelT, d.accel);
                he = heJava;
                if (!he.ok) fails.add("handeye: " + he.fail);
                // ---- v11: vio_calib C++ B10 JNI is the primary hand-eye engine (nativeCalibrateFromStrings); Java stays as QC-stats source + fallback/cross-check ----
                String cppStatus = "not_called"; JSONObject cppJson = null; OnDeviceHandEye.Out heCpp = null; String nativeVer = "", nativeSelf = ""; JSONObject b10ci = null;
                try {
                    nativeVer = DynCalibNative.nativeVersion();
                    nativeSelf = DynCalibNative.nativeSelfTest();
                    StringBuilder tumSb = new StringBuilder();
                    for (TumRow row : tum) { double[] q = OnDeviceHandEye.matToQuat(row.R); tumSb.append(String.format(Locale.US, "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", row.tsNs / 1e9, row.t[0], row.t[1], row.t[2], q[0], q[1], q[2], q[3])); }
                    String b10opts = "klt_gate_full".equals(mode) ? new JSONObject().put("f_scale_rad", KLT_GATE_FSCALE).toString() : "{}";
                    out.put("b10_options_json", b10opts); out.put("f_scale_rad", "klt_gate_full".equals(mode) ? KLT_GATE_FSCALE : 0.02);
                    String cj = DynCalibNative.nativeCalibrateFromStrings(tumSb.toString(), readText(new File(s.dir, "imu.csv")), readText(new File(s.dir, "meta.json")), b10opts);
                    cppJson = new JSONObject(cj); cppStatus = cppJson.optString("status", "?");
                    JSONObject ch = cppJson.optJSONObject("handeye");
                    if (ch != null) {
                        // v14: new td uncertainty fields from updated libdyn_calib_jni.so (pair bootstrap 95% CI + split-half td diff); old heuristic CI retained as hard gate.
                        JSONObject ci4 = new JSONObject(); JSONArray hci = ch.optJSONArray("td_grid_heuristic_ci_ms"); JSONArray bci = ch.optJSONArray("td_bootstrap_ci_ms");
                        double hsp = (hci != null && hci.length() >= 2) ? hci.optDouble(1) - hci.optDouble(0) : Double.NaN;
                        boolean bHave = bci != null && bci.length() >= 2; double bsp = bHave ? ch.optDouble("td_bootstrap_ci_span_ms", Double.NaN) : Double.NaN; if (bHave && bsp != bsp) bsp = bci.optDouble(1) - bci.optDouble(0);
                        double sdf = ch.optDouble("td_split_half_diff_ms", Double.NaN); boolean ood = ch.optBoolean("ci_ood", false);
                        boolean tdOk = (hsp == hsp && hsp <= 12.0) && (!bHave || (bsp == bsp && bsp <= 12.0)) && ((sdf != sdf) || sdf <= 12.0) && !ood;
                        double comb = Math.max(hsp == hsp ? hsp : 0.0, Math.max(bHave && bsp == bsp ? bsp : 0.0, sdf == sdf ? sdf : 0.0));
                        ci4.put("schema", "xunjing.ondevice.td_ci_v14");
                        ci4.put("rule", "v14 conservative AND: heuristic_span<=12 AND bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood; combined=max; old heuristic remains hard gate; thresholds NOT lowered");
                        ci4.put("heuristic_ci_ms", hci != null ? hci : JSONObject.NULL); ci4.put("heuristic_span_ms", hsp == hsp ? hsp : JSONObject.NULL);
                        ci4.put("bootstrap_available", bHave); ci4.put("bootstrap_ci_ms", bci != null ? bci : JSONObject.NULL); ci4.put("bootstrap_span_ms", bsp == bsp ? bsp : JSONObject.NULL);
                        if (ch.has("td_bootstrap")) ci4.put("bootstrap", ch.optJSONObject("td_bootstrap"));
                        ci4.put("split_half_diff_ms", sdf == sdf ? sdf : JSONObject.NULL); if (ch.has("td_split_half")) ci4.put("split_half", ch.optJSONObject("td_split_half"));
                        if (ch.has("td_uncertainty")) ci4.put("td_uncertainty", ch.optJSONObject("td_uncertainty"));
                        ci4.put("ci_ood", ood); if (ch.has("ci_ood_reasons")) ci4.put("ci_ood_reasons", ch.opt("ci_ood_reasons")); ci4.put("ci_method", ch.optString("td_ci_method", "")); ci4.put("td_est_ms", ch.optDouble("td_est_ms", 0));
                        ci4.put("combined_span_ms", comb); ci4.put("pass_12ms_conservative", tdOk); ci4.put("old_heuristic_hard_gate", true);
                        b10ci = ci4;
                    }
                    if (ch != null && heJava.ok) {
                        heCpp = fromCpp(ch, heJava);
                        heCpp.stats = heJava.stats; heCpp.staticBias = heJava.staticBias; heCpp.staticWindowStart = heJava.staticWindowStart; heCpp.staticWindowIndex = heJava.staticWindowIndex;
                        he = heCpp;
                    }
                } catch (Throwable t) { cppStatus = "native_error:" + t; Log.w(TAG, "ODC_CPP_JNI_FAIL " + t); }
                out.put("cpp_b10_jni", cppJson != null ? cppJson : new JSONObject().put("status", cppStatus)); out.put("cpp_b10_ci", b10ci != null ? b10ci : JSONObject.NULL);
                out.put("cpp_b10_version", nativeVer); out.put("cpp_b10_selftest", nativeSelf);
                out.put("handeye_engine", heCpp != null ? "vio_calib C++ B10 dyn_calib_jni (nativeCalibrateFromStrings)" : (he.ok ? "java OnDeviceHandEye fallback" : "none"));
                if (heJava.ok && heCpp != null) {
                    try {
                        JSONObject cmp = new JSONObject();
                        cmp.put("java_euler_xyz_deg", new JSONArray().put(heJava.eulerDeg[0]).put(heJava.eulerDeg[1]).put(heJava.eulerDeg[2]));
                        cmp.put("cpp_euler_xyz_deg", new JSONArray().put(heCpp.eulerDeg[0]).put(heCpp.eulerDeg[1]).put(heCpp.eulerDeg[2]));
                        cmp.put("java_td_ms", heJava.tdMs); cmp.put("cpp_td_ms", heCpp.tdMs); cmp.put("td_diff_ms", heCpp.tdMs - heJava.tdMs);
                        double[][] dR = OnDeviceHandEye.mul(OnDeviceHandEye.transpose(heJava.R), heCpp.R); cmp.put("R_diff_deg", OnDeviceHandEye.angleDeg(dR));
                        cmp.put("java_split_R_diff_deg", heJava.splitRDiff); cmp.put("cpp_split_R_diff_deg", heCpp.splitRDiff);
                        cmp.put("java_residual_median_deg", heJava.resMedian); cmp.put("cpp_residual_median_deg", heCpp.resMedian);
                        cmp.put("java_pairs", heJava.nPairs); cmp.put("cpp_pairs", heCpp.nPairs);
                        out.put("handeye_engine_comparison", cmp);
                    } catch (Throwable ignored) {}
                }
                if (heJava.ok && heCpp != null && (heJava.splitRDiff > 2.0 || heJava.resMedian > 2.0)) {
                    if (!hasFail(fails, "handeye.cross_impl")) fails.add("handeye.cross_impl_qc: Java fallback also unstable (split " + String.format(Locale.US, "%.3f", heJava.splitRDiff) + "°, residual " + String.format(Locale.US, "%.3f", heJava.resMedian) + "°) — R/td not trusted");
                }
                JSONObject hs = he.stats;
                // QC checks from hand-eye stats (all real; no GT)
                double gyroRate = hs.optDouble("gyro_rate_hz", 0), gyroP95 = hs.optDouble("gyro_norm_p95", 0), gyroMax = hs.optDouble("gyro_norm_max", 0);
                JSONArray gstd = hs.optJSONArray("gyro_axis_std"); int active = 0; double maxStd = 0;
                if (gstd != null) for (int a = 0; a < gstd.length(); a++) { double v = gstd.optDouble(a, 0); if (v >= 0.05) active++; if (v > maxStd) maxStd = v; }
                checks.put(new JSONObject().put("check", "imu.gyro_rate_hz").put("value", gyroRate).put("level", gyroRate >= 40 ? "pass" : gyroRate >= 20 ? "warn" : "fail").put("msg", "gyro 采样率"));
                if (gyroRate < 20) fails.add("imu.gyro_rate_hz: " + gyroRate + " Hz（过低）"); else if (gyroRate < 40) warns.add("imu.gyro_rate_hz: " + gyroRate + " Hz（偏低，50Hz 可接受但低于推荐 100Hz）");
                double accelRate = hs.optDouble("accel_rate_hz", 0);
                checks.put(new JSONObject().put("check", "imu.accel_rate_hz").put("value", accelRate).put("level", accelRate >= 40 ? "pass" : accelRate >= 20 ? "warn" : "fail").put("msg", "accel 采样率"));
                if (accelRate < 20 && accelRate > 0) fails.add("imu.accel_rate_hz: " + accelRate + " Hz（过低）");
                checks.put(new JSONObject().put("check", "excitation.gyro_axes").put("value", active).put("level", active >= 2 ? "pass" : active >= 1 ? "warn" : "fail").put("msg", "≥2 轴旋转激励 (轴 std≥0.05 rad/s)；max std=" + String.format(Locale.US, "%.4f", maxStd) + "，p95|g|=" + String.format(Locale.US, "%.4f", gyroP95) + " rad/s，max|g|=" + String.format(Locale.US, "%.3f", gyroMax)));
                if (active == 0 || gyroP95 < 0.05) fails.add("excitation.gyro_axes: 激励不足（activeAxes=" + active + "，p95|g|=" + String.format(Locale.US, "%.4f", gyroP95) + " rad/s）— 无法标定");
                else if (active < 2) warns.add("excitation.gyro_axes: 仅 " + active + " 轴强激励（建议覆盖 ≥2 轴）");
                double aStdSum = hs.optDouble("accel_axis_std_sum", 0);
                checks.put(new JSONObject().put("check", "excitation.accel_std_sum").put("value", aStdSum).put("level", aStdSum >= 0.8 ? "pass" : aStdSum >= 0.25 ? "warn" : "fail").put("msg", "accel 轴 std 和 (m/s²)"));
                if (aStdSum < 0.25) fails.add("excitation.accel_std_sum: " + String.format(Locale.US, "%.3f", aStdSum) + "（加速度激励不足）");
                checks.put(new JSONObject().put("check", "timebase.realtime").put("value", tsSrc).put("level", timebaseOk ? "pass" : "fail").put("msg", "camera.timestamp_source 须为 1 REALTIME"));
                if (he.nPairs < 30) fails.add("handeye.pairs: " + he.nPairs + " < 30");
                checks.put(new JSONObject().put("check", "handeye.pairs").put("value", he.nPairs).put("level", he.nPairs >= 30 ? "pass" : "fail").put("msg", "camera rotation pairs (lag 0.2s, 1.5–45°)"));
                if (he.ok) {
                    checks.put(new JSONObject().put("check", "handeye.residual_median_deg").put("value", he.resMedian).put("level", he.resMedian <= 1.0 ? "pass" : he.resMedian <= 2.0 ? "warn" : "fail").put("msg", "残差中位 (deg)"));
                    checks.put(new JSONObject().put("check", "handeye.residual_p90_deg").put("value", he.resP90).put("level", he.resP90 <= 2.0 ? "pass" : he.resP90 <= 4.0 ? "warn" : "fail").put("msg", "残差 p90 (deg)"));
                    checks.put(new JSONObject().put("check", "handeye.split_half_R_diff_deg").put("value", he.splitRDiff).put("level", he.splitRDiff <= 1.0 ? "pass" : he.splitRDiff <= 2.0 ? "warn" : "fail").put("msg", "分半 R 差 (deg)"));
                    checks.put(new JSONObject().put("check", "handeye.td_ci_ms").put("value", he.tdGridSpanMs).put("level", he.tdGridSpanMs <= 6.0 ? "pass" : he.tdGridSpanMs <= 12.0 ? "warn" : "fail").put("msg", "td 网格启发式 CI 宽度 (ms)"));
                    if (he.resMedian > 2.0) fails.add("handeye.residual_median_deg: " + String.format(Locale.US, "%.3f", he.resMedian) + "°（残差过大，标定不通过）");
                    else if (he.resMedian > 1.0) warns.add("handeye.residual_median_deg: " + String.format(Locale.US, "%.3f", he.resMedian) + "°（偏大）");
                    if (he.resP90 > 4.0) fails.add("handeye.residual_p90_deg: " + String.format(Locale.US, "%.3f", he.resP90) + "°（p90 残差过大 >4°，标定不通过）");
                    else if (he.resP90 > 2.0) warns.add("handeye.residual_p90_deg: " + String.format(Locale.US, "%.3f", he.resP90) + "°（p90 偏大 >2°）");
                    if (he.splitRDiff > 2.0) fails.add("handeye.split_half_R_diff_deg: " + String.format(Locale.US, "%.3f", he.splitRDiff) + "°（分半不稳定）");
                    else if (he.splitRDiff > 1.0) warns.add("handeye.split_half_R_diff_deg: " + String.format(Locale.US, "%.3f", he.splitRDiff) + "°");
                    if (he.tdGridSpanMs > 12.0) fails.add("handeye.td_ci_ms: " + String.format(Locale.US, "%.1f", he.tdGridSpanMs) + " ms（td 网格启发式 CI 过宽 >12 ms → td 不可信，标定不通过）");
                    else if (he.tdGridSpanMs > 6.0) warns.add("handeye.td_ci_ms: " + String.format(Locale.US, "%.1f", he.tdGridSpanMs) + " ms（CI 偏宽 >6 ms）");
                    // v14 new td uncertainty (bootstrap95 + split-half): conservative AND with old heuristic hard gate; no threshold lowering
                    JSONObject ci4 = out.optJSONObject("cpp_b10_ci");
                    if (ci4 != null && ci4.optBoolean("bootstrap_available", false)) {
                        double bs = ci4.optDouble("bootstrap_span_ms", 0); double sd = ci4.optDouble("split_half_diff_ms", 0); boolean ood = ci4.optBoolean("ci_ood", false);
                        checks.put(new JSONObject().put("check", "handeye.td_bootstrap_ci_ms").put("value", bs).put("level", bs <= 6.0 ? "pass" : bs <= 12.0 ? "warn" : "fail").put("msg", "v14 pair bootstrap 95% td CI 宽度 (ms; B=200 iid pairs, 旧 heuristic 仍硬门)"));
                        checks.put(new JSONObject().put("check", "handeye.td_split_half_diff_ms").put("value", sd).put("level", sd <= 6.0 ? "pass" : sd <= 12.0 ? "warn" : "fail").put("msg", "v14 分半 td |差| (ms)"));
                        checks.put(new JSONObject().put("check", "handeye.td_ci_ood").put("value", ood ? 1 : 0).put("level", ood ? "fail" : "pass").put("msg", "v14 CI OOD/覆盖诊断标志"));
                        if (bs > 12.0) fails.add("handeye.td_bootstrap_ci: " + String.format(Locale.US, "%.2f", bs) + " ms（bootstrap95 CI 过宽 >12 ms）");
                        if (sd > 12.0) fails.add("handeye.td_split_half_diff: " + String.format(Locale.US, "%.2f", sd) + " ms（分半 td 差 >12 ms）");
                        if (ood) fails.add("handeye.td_ci_ood: " + ci4.optString("ci_ood_reasons", "CI OOD") + "（td CI 覆盖异常）");
                    }
                    if (!he.converged) warns.add("handeye.not_converged");
                }
                if (he.ok) heJson = he.toJson();
            } else {
                if (!haveTraj && !gyroFail && !hasFail(fails, "camera_trajectory")) fails.add("camera_trajectory_missing");
            }
            String overall = "pass"; if (!fails.isEmpty()) overall = "fail"; else if (!warns.isEmpty()) overall = "warn";
            boolean ready = fails.isEmpty() && he != null && he.ok;
            // ---- v13 diagnostic transparency: QC failed but hand-eye was computed -> expose raw values as clearly-labelled DIAGNOSTIC ONLY (handeye stays null; status stays failed; thresholds unchanged) ----
            JSONObject diagPolicy = new JSONObject();
            diagPolicy.put("schema", "xunjing.ondevice.diagnostic_policy.v1");
            diagPolicy.put("version", "14.0.0"); diagPolicy.put("thresholds_unchanged", true);
            diagPolicy.put("handeye_field", "null whenever QC fails / hand-eye blocked; non-null only for accepted calibration (e.g. TUM-override PASS)");
            diagPolicy.put("diagnostic_handeye_field", "raw C++ B10 hand-eye values shown for transparency/debug only when QC failed (and handeye computed); NEVER a calibration result");
            diagPolicy.put("is_calibration", false); diagPolicy.put("write_profile", false); diagPolicy.put("used_for_slam", false); diagPolicy.put("trusted_R_td", false);
            diagPolicy.put("display_banner", "诊断值 · QC 未通过 · 仅供实验；不是标定 / 不写 profile / 未用于 SLAM");
            diagPolicy.put("td_ci_rule_v14", "v14 conservative AND: heuristic_span<=12 AND bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood; combined=max; old heuristic remains hard gate; thresholds NOT lowered/truncated; new fields from updated libdyn_calib_jni.so (pair bootstrap B=200, seed 20261229, iid pairs default; bootstrap is precision/repeatability, not unbiased guarantee)");
            diagPolicy.put("trusted_rule", "trusted R/td only via handeye != null (QC pass): split<=~2°, td CI<=~12ms, residual median<=~2° (pass<=1°; <=0.3–0.4° best), p90<=~4°, pairs>=30, REALTIME timebase, gyro excitation; v14 gate/f_scale are frontend/hand-eye options only, NOT threshold changes; AVD/synthetic fixture only; real device untested");
            diagPolicy.put("note", "QC未通过时的 raw 手眼数值仅供排障/调参；不是标定结果、不写 calibration profile、未用于 SLAM/导航、不可作为可信 R/td 或真机精度；handeye=null、status=failed_no_calibration；不降阈值。");
            out.put("diagnostic_policy", diagPolicy); out.put("policy", diagPolicy);
            JSONObject diag = null;
            if (!ready && he != null && he.ok) {
                JSONObject raw = null; JSONObject cj = out.optJSONObject("cpp_b10_jni"); if (cj != null) raw = cj.optJSONObject("handeye");
                diag = new JSONObject();
                diag.put("available", true); diag.put("is_calibration", false); diag.put("should_write_profile", false); diag.put("used_for_slam", false); diag.put("trusted_for_R_td", false);
                diag.put("label", "诊断值 · QC 未通过 · 仅供实验；不是标定结果 / 不写 profile / 未用于 SLAM");
                diag.put("status", "diagnostic_only_qc_failed"); diag.put("qc_overall", overall);
                diag.put("source", raw != null ? "C++ B10 raw (cpp_b10_jni.handeye) — diagnostic only; handeye remains null" : "Java OnDeviceHandEye fallback raw — diagnostic only; handeye remains null");
                diag.put("engine", raw != null ? "vio_calib C++ B10 dyn_calib_jni (raw)" : "Java OnDeviceHandEye fallback (raw)");
                diag.put("note", "QC 未通过时的 raw 手眼数值，仅供排障/调参；不是标定结果、不写 calibration profile、未用于 SLAM/导航、不可作为可信 R/td 或真机精度；handeye=null、status=failed；阈值未降。");
                diag.put("fail_reasons", new JSONArray(fails)); diag.put("warnings", new JSONArray(warns));
                if (raw != null) {
                    for (String k : new String[]{"ok","method","n_pairs","lag_s","pair_time_range_s","R_cam_imu","R_cam_imu_euler_xyz_deg","R_cam_imu_quat_xyzw","td_est_ms","td_norm_est_ms","td_grid_heuristic_ci_ms","td_bootstrap_ci_ms","td_bootstrap_ci_span_ms","td_bootstrap","td_split_half","td_split_half_diff_ms","ci_ood","ci_ood_reasons","td_ci_method","td_uncertainty","gyro_bias_est_rad_s","static_bias_init_rad_s","residuals_deg","split_half","converged","iterations","final_robust_cost","td_convention","R_convention"}) if (raw.has(k)) diag.put(k, raw.get(k));
                } else {
                    JSONArray Rarr = new JSONArray(); for (int i = 0; i < 3; i++) Rarr.put(new JSONArray().put(he.R[i][0]).put(he.R[i][1]).put(he.R[i][2]));
                    diag.put("R_cam_imu", Rarr); diag.put("R_cam_imu_euler_xyz_deg", new JSONArray().put(he.eulerDeg[0]).put(he.eulerDeg[1]).put(he.eulerDeg[2]));
                    diag.put("td_est_ms", he.tdMs); diag.put("td_norm_est_ms", he.tdNormMs); diag.put("td_grid_heuristic_ci_ms", new JSONArray().put(he.tdCiMs[0]).put(he.tdCiMs[1]));
                    diag.put("gyro_bias_est_rad_s", new JSONArray().put(he.bias[0]).put(he.bias[1]).put(he.bias[2])); diag.put("static_bias_init_rad_s", new JSONArray().put(he.staticBias[0]).put(he.staticBias[1]).put(he.staticBias[2]));
                    diag.put("residuals_deg", new JSONObject().put("median", he.resMedian).put("mean", he.resMean).put("p90", he.resP90).put("max", he.resMax).put("frac_lt_2deg", he.resFracLt2));
                    diag.put("split_half", new JSONObject().put("R_diff_deg", he.splitRDiff).put("half_medians_deg", new JSONArray().put(he.halfMedians[0]).put(he.halfMedians[1])).put("td_grid_span_ms", he.tdGridSpanMs));
                    diag.put("n_pairs", he.nPairs); diag.put("converged", he.converged); diag.put("iterations", he.iterations);
                }
                diag.put("td_ci_span_ms", he.tdGridSpanMs);
            }
            out.put("diagnostic_handeye", diag != null ? diag : JSONObject.NULL);
            // never output trusted R/td when QC failed / handeye blocked; handeye stays null
            out.put("handeye", ready ? heJson : JSONObject.NULL);
            if (!ready && he != null && he.ok) out.put("handeye_blocked_by_qc", new JSONObject().put("note", "R/td computed but QC failed; handeye=null per policy; raw values (NOT a calibration) are shown in diagnostic_handeye for experimental transparency only").put("fail_count", fails.size()));
            JSONObject qco = new JSONObject(); qco.put("overall", overall); qco.put("ready_for_R_td", ready); qco.put("fails", new JSONArray(fails)); qco.put("warns", new JSONArray(warns)); qco.put("checks", checks);
            qco.put("n_frames_csv", d.frames.size()); qco.put("n_tracking_poses", tum.size());
            qco.put("note", "QC based on real IMU/trajectory statistics; no GT used. AVD/synthetic fixture only validates pipeline; real accuracy needs Mi 8 SE + GT/independent reference (not tested).");
            out.put("qc", qco); out.put("trajectory", traj); out.put("frontend", traj.optString("frontend")); out.put("status", ready ? ("ok" + (warns.isEmpty() ? "" : "_with_warnings")) : "failed_no_calibration");
            out.put("fail_reasons", new JSONArray(fails)); out.put("warnings", new JSONArray(warns));
            out.put("limitations", new JSONArray().put("R/td only; t_cam_imu not estimated (monocular unknown scale; requires VIO/body/stereo)").put("no GT used on device; no real-device accuracy claim").put("experimental; Mi 8 SE real device not tested; AVD/simulated fixture only").put("AVD virtual scene is static/low-texture: capture cannot calibrate; only format/pipeline validation").put("does not write/modify calibration profile; not used by SLAM live path").put("hand-eye primary = vio_calib C++ B10 JNI (nativeCalibrateFromStrings); Java OnDeviceHandEye fallback/cross-check (same model)").put("v13 diagnostic transparency: diagnostic_handeye / diagnostic_policy shows raw C++ B10 hand-eye values when QC failed, for experiment/debug only; NOT a calibration result; not written to profile; not used for SLAM; handeye stays null; status stays failed; thresholds unchanged").put("v14 primary = gyro-magnitude-gated KLT g25deg (gateDeg 25deg: reject edge if |angle(R_rel)-bias-corrected gyro integral angle|>25deg; static bias quietest 1s; magnitude-only gross-outlier gating, no axis/td; not a VIO) + B10 f_scale_rad=0.002 via options JSON; v13 KLT config (no gate, B10 default f.02) kept as comparison button; thresholds unchanged/not truncated").put("v14 td uncertainty: updated libdyn_calib_jni.so adds pair bootstrap 95% td CI (B=200, seed 20261229, iid pairs), split-half td diff, td_uncertainty/combined; old td_grid_heuristic_ci_ms kept & remains hard gate; v14 conservative AND rule: heuristic_span<=12 AND bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood (combined=max; no threshold lowered/truncated; bootstrap is precision/repeatability, may be optimistic/unbiased not guaranteed; ci_ood flags coverage anomaly)"));
            out.put("timing", new JSONObject().put("total_ms", SystemClock.elapsedRealtime() - t0).put("vo_elapsed_ms", vo != null ? vo.elapsedMs : (traj.has("elapsed_ms") ? traj.optLong("elapsed_ms") : 0)).put("handeye_ms", 0));
            out.put("files", new JSONObject().put("tum", (("klt_gate_full".equals(mode) || "klt_full".equals(mode) || "full".equals(mode)) ? "camera_trajectory_tum_ondevice.txt" : "camera_trajectory_tum.txt")).put("tum_klt_copy", "klt_gate_full".equals(mode) ? "camera_trajectory_tum_klt_gate.txt" : ("klt_full".equals(mode) ? "camera_trajectory_tum_klt.txt" : "")));
            out.put("session_dir", s.dir.getAbsolutePath());
            long totalMs = SystemClock.elapsedRealtime() - t0;
            // ---- export ----
            String base = "ondevice_calibration_" + ("klt_gate_full".equals(mode) ? "kltgate" : ("klt_full".equals(mode) ? "klt" : ("full".equals(mode) ? "full" : "tumoverride")));
            File jf = new File(s.dir, base + ".json"), tfx = new File(s.dir, base + ".txt");
            writeText(jf, out.toString(2)); writeText(tfx, buildTextReport(out, he, overall, ready, fails, warns, totalMs));
            File copy = new File(resultDir, s.name + "_" + base + ".json"); File copyT = new File(resultDir, s.name + "_" + base + ".txt");
            try { if (!resultDir.isDirectory()) resultDir.mkdirs(); writeText(copy, out.toString(2)); writeText(copyT, readText(tfx)); } catch (Throwable ignored) {}
            out.put("exported", new JSONObject().put("json", jf.getAbsolutePath()).put("txt", tfx.getAbsolutePath()).put("copy_json", copy.getAbsolutePath()).put("copy_txt", copyT.getAbsolutePath()));
            writeText(jf, out.toString(2)); writeText(copy, out.toString(2));
            String sum = "ODC_" + ("klt_gate_full".equals(mode) ? "KLTGATE" : ("klt_full".equals(mode) ? "KLT" : ("full".equals(mode) ? "FULL" : "TUMOVR"))) + " status=" + out.optString("status") + " ready=" + ready + " overall=" + overall + " session=" + s.name + " mode=" + mode + " poses=" + (vo != null ? vo.trackingPoses : tum.size()) + " pairs=" + (he != null ? he.nPairs : -1) + " total_ms=" + totalMs + (ready && he != null ? (" R_euler=" + String.format(Locale.US, "%.3f,%.3f,%.3f", he.eulerDeg[0], he.eulerDeg[1], he.eulerDeg[2]) + " td_ms=" + String.format(Locale.US, "%.3f", he.tdMs) + " res_med=" + String.format(Locale.US, "%.3f", he.resMedian) + " split_R=" + String.format(Locale.US, "%.3f", he.splitRDiff)) : ("") ) + (!ready && he != null && he.ok ? (" diag_only=1 diag_euler=" + String.format(Locale.US, "%.3f,%.3f,%.3f", he.eulerDeg[0], he.eulerDeg[1], he.eulerDeg[2]) + " diag_td_ms=" + String.format(Locale.US, "%.3f", he.tdMs) + " diag_ci_ms=" + String.format(Locale.US, "%.1f", he.tdGridSpanMs) + " diag_res_med=" + String.format(Locale.US, "%.3f", he.resMedian) + " diag_split_R=" + String.format(Locale.US, "%.3f", he.splitRDiff) + " (DIAGNOSTIC ONLY; not calibration; handeye=null)") : "") + " fails=" + fails.size();
            Log.i(TAG, sum); AppLog.event("ODC", sum);
            AppLog.metric("ondevice_calib", "mode=" + mode + " ready=" + ready + " total_ms=" + totalMs + " pairs=" + (he != null ? he.nPairs : -1) + (ready && he != null ? (" td_ms=" + String.format(Locale.US, "%.3f", he.tdMs)) : ""));
            final String finalSum = sum; final boolean fReady = ready; final String fOverall = overall; final boolean fDiag = !ready && he != null && he.ok;
            final String display = buildUiSummary(out, he, ready, overall, fails, warns, totalMs, vo, tum.size());
            ui.post(new Runnable() { @Override public void run() {
                running = false; updateButtons();
                status.setText("状态：● " + (fReady ? "完成（R/td 有输出；实验；未真机）" : (fDiag ? "完成：QC 未通过 / 不可标定；下方仅显示诊断值（非标定/未写 profile）" : "完成：不可标定 / 未输出 R/td（见失败原因）")) + " · overall=" + fOverall + " · " + finalSum);
                resultText.setText(display);
                scroll.post(new Runnable() { @Override public void run() { scroll.smoothScrollTo(0, Math.max(0, status.getTop() - MonoUi.dp(OnDeviceCalibActivity.this, 8))); } });
            } });
        } catch (Throwable t) {
            Log.e(TAG, "ODC_PIPELINE_FAIL", t); AppLog.event("ODC", "FAILED session=" + s.name + " mode=" + mode + " " + t);
            final String em = t.toString();
            ui.post(new Runnable() { @Override public void run() { running = false; updateButtons(); status.setText("状态：运行失败：" + em); resultText.setText(""); } });
        }
    }

    private static boolean hasFail(List<String> fails, String prefix) { for (String f : fails) if (f.startsWith(prefix)) return true; return false; }

    /** gyro excitation precheck: [activeAxes, p95 norm, max axis std, n] */
    private static double[] preqGyro(SessionData d) {
        if (d.gyroT == null || d.gyroT.length < 10) return new double[]{0, 0, 0, 0};
        double[] norm = new double[d.gyroT.length]; double[] mean = new double[3];
        for (int i = 0; i < d.gyroT.length; i++) { norm[i] = Math.sqrt(d.gyro[i][0] * d.gyro[i][0] + d.gyro[i][1] * d.gyro[i][1] + d.gyro[i][2] * d.gyro[i][2]); for (int a = 0; a < 3; a++) mean[a] += d.gyro[i][a]; }
        for (int a = 0; a < 3; a++) mean[a] /= d.gyroT.length;
        double[] std = new double[3]; for (int i = 0; i < d.gyroT.length; i++) for (int a = 0; a < 3; a++) { double v = d.gyro[i][a] - mean[a]; std[a] += v * v; }
        for (int a = 0; a < 3; a++) std[a] = Math.sqrt(std[a] / d.gyroT.length);
        double[] ns = norm.clone(); Arrays.sort(ns);
        double p95 = ns[(int) Math.min(ns.length - 1, Math.ceil(0.95 * ns.length) - 1)];
        int active = 0; double mx = 0; for (double s : std) { if (s >= 0.05) active++; if (s > mx) mx = s; }
        return new double[]{active, p95, mx, d.gyroT.length};
    }

    // ------------------------- session parsing -------------------------
    private SessionData parseSession(Session s) throws Exception {
        SessionData d = new SessionData(); d.s = s; d.meta = new JSONObject(readText(new File(s.dir, "meta.json")));
        JSONObject cam = d.meta.optJSONObject("camera");
        if (cam == null) throw new IllegalStateException("meta.json 缺 camera");
        d.w = cam.optInt("width", 0); d.h = cam.optInt("height", 0);
        JSONObject inr = cam.optJSONObject("intrinsics");
        if (inr != null) {
            d.fx = inr.optDouble("fx", 0); d.fy = inr.optDouble("fy", 0); d.cx = inr.optDouble("cx", 0); d.cy = inr.optDouble("cy", 0); d.intrSource = inr.optString("source", "");
            JSONArray dc = inr.optJSONArray("distortion_coeffs");
            if (dc != null) { d.dist = new double[dc.length()]; for (int i = 0; i < d.dist.length; i++) d.dist[i] = dc.optDouble(i, 0); }
        }
        if (d.w <= 0 || d.h <= 0 || d.fx <= 0 || d.fy <= 0) throw new IllegalStateException("meta.json camera/intrinsics 缺失或无效 (w=" + d.w + ",h=" + d.h + ",fx=" + d.fx + ")");
        // frames.csv
        List<String> fl = readLines(new File(s.dir, "frames.csv"));
        if (fl.isEmpty()) throw new IllegalStateException("frames.csv 为空");
        String[] fh = splitCsv(fl.get(0)); int iFile = idx(fh, "filename", "file"), iTs = idx(fh, "sensor_timestamp_ns", "image_timestamp_ns", "timestamp_ns", "timestamp"), iIdx = idx(fh, "frame_index", "seq");
        if (iFile < 0 || iTs < 0) throw new IllegalStateException("frames.csv 缺 filename/sensor_timestamp_ns 列");
        for (int i = 1; i < fl.size(); i++) { if (fl.get(i).trim().isEmpty()) continue; String[] c = splitCsv(fl.get(i)); if (c.length <= Math.max(iFile, iTs)) continue; FrameRef f = new FrameRef(); try { f.tsNs = Long.parseLong(c[iTs].trim()); } catch (Throwable t) { continue; } String fn = c[iFile].trim(); File jf = new File(s.dir, fn); if (!jf.isFile()) jf = new File(new File(s.dir, "frames"), new File(fn).getName()); if (!jf.isFile()) continue; f.path = jf.getAbsolutePath(); d.frames.add(f); }
        if (d.frames.isEmpty()) throw new IllegalStateException("frames.csv 指向的 JPEG 均不存在（检查 pushed session 是否含 frames/）");
        // imu.csv
        List<String> il = readLines(new File(s.dir, "imu.csv"));
        if (il.isEmpty()) throw new IllegalStateException("imu.csv 为空");
        String[] ih = splitCsv(il.get(0)); int iIt = idx(ih, "timestamp_ns", "timestamp", "ts_ns"), iS = idx(ih, "sensor", "type"), ix = idx(ih, "x", "wx", "gx", "ax"), iy = idx(ih, "y", "wy", "gy", "ay"), iz = idx(ih, "z", "wz", "gz", "az"), iAcc = idx(ih, "accuracy");
        if (iIt < 0 || ix < 0 || iy < 0 || iz < 0) throw new IllegalStateException("imu.csv 缺 timestamp_ns/x/y/z 列");
        List<double[]> gs = new ArrayList<>(), as = new ArrayList<>(); List<Double> at = new ArrayList<>(), gt = new ArrayList<>();
        boolean wide = iS < 0 && idx(ih, "ax") >= 0 && idx(ih, "gx") >= 0;
        for (int i = 1; i < il.size(); i++) { if (il.get(i).trim().isEmpty()) continue; String[] c = splitCsv(il.get(i)); if (c.length <= Math.max(iIt, Math.max(ix, Math.max(iy, iz)))) continue; try { long ts = Long.parseLong(c[iIt].trim()); double x = Double.parseDouble(c[ix].trim()), y = Double.parseDouble(c[iy].trim()), z = Double.parseDouble(c[iz].trim()); String sen = wide ? "" : c[iS].trim().toLowerCase(Locale.US); if (sen.contains("gyro") || sen.equals("gyr") || sen.equals("g") || sen.equals("w")) { gt.add(ts / 1e9); gs.add(new double[]{x, y, z}); } else if (sen.contains("accel") || sen.equals("acc") || sen.equals("a")) { at.add(ts / 1e9); as.add(new double[]{x, y, z}); } } catch (Throwable ignored) {} }
        if (gt.isEmpty()) throw new IllegalStateException("imu.csv 无 gyro 行（sensor=gyro/gyroscope）");
        d.gyroT = toD(gt); d.gyro = to2(gs); d.accelT = toD(at); d.accel = to2(as);
        return d;
    }

    private static final class KltResult {
        int processed, decodeFail; long elapsedMs; double avgMs; JSONObject stats = new JSONObject(); List<TumRow> tum = new ArrayList<>(); float[] raw;
    }

    /** v12 primary on-device frontend: KLT + essential relative rotations (lags 1,2,4) + robust SO(3) averaging, all in native JNI. */
    private KltResult runKltAttempt(SessionData d, Session s, boolean gate) throws Exception {
        long t0 = SystemClock.elapsedRealtime(); KltResult r = new KltResult();
        int frames = Math.min(d.frames.size(), MAX_VO_FRAMES); r.processed = frames;
        long h = KltRelRotNative.nativeCreate(d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.dist, KLT_LAGS, KLT_NFEAT, KLT_FB_MAX, KLT_WIN, KLT_MAX_LEVEL, KLT_RANSAC, KLT_MIN_INL, KLT_MAX_ANG, KLT_SWEEPS, KLT_HUBER);
        if (h == 0) throw new IllegalStateException("KLT nativeCreate failed (invalid args)");
        if (gate) {
            int gn = d.gyroT == null ? 0 : d.gyroT.length; float[] gx = new float[gn], gy = new float[gn], gz = new float[gn];
            for (int k = 0; k < gn; k++) { gx[k] = (float) d.gyro[k][0]; gy[k] = (float) d.gyro[k][1]; gz[k] = (float) d.gyro[k][2]; }
            KltRelRotNative.nativeSetGyro(h, d.gyroT, gx, gy, gz, KLT_GATE_DEG);
        }
        BitmapFactory.Options bo = new BitmapFactory.Options(); bo.inPreferredConfig = Bitmap.Config.RGB_565;
        int[] px = null; byte[] gray = new byte[d.w * d.h]; long[] ts = new long[frames]; int accepted = 0;
        try {
            for (int i = 0; i < frames; i++) {
                if (abort.get()) break;
                FrameRef fr = d.frames.get(i); ts[i] = fr.tsNs;
                Bitmap bmp = BitmapFactory.decodeFile(fr.path, bo);
                if (bmp == null) { r.decodeFail++; continue; }
                Bitmap use = bmp; if (bmp.getWidth() != d.w || bmp.getHeight() != d.h) { use = Bitmap.createScaledBitmap(bmp, d.w, d.h, true); bmp.recycle(); }
                if (px == null || px.length != d.w * d.h) px = new int[d.w * d.h];
                use.getPixels(px, 0, d.w, 0, 0, d.w, d.h); if (use != bmp) use.recycle();
                for (int k = 0; k < px.length; k++) { int p = px[k]; gray[k] = (byte) (((((p >> 16) & 255) * 77) + (((p >> 8) & 255) * 150) + ((p & 255) * 29)) >> 8); }
                float[] st = KltRelRotNative.nativeStep(h, gray, i, ts[i]);
                if (st != null && st.length >= 2 && st[1] > 0.5f) accepted++;
                if ((i & 31) == 0) progress("KLT 相对旋转：" + (i + 1) + "/" + frames + " 帧，已接受相对旋转 " + accepted + "（已 " + ((SystemClock.elapsedRealtime() - t0) / 1000) + " s）");
                if ((i & 15) == 0) { try { Thread.sleep(0); } catch (Throwable ignored) {} }
            }
            r.raw = KltRelRotNative.nativeFinish(h);
            try { r.stats = new JSONObject(KltRelRotNative.nativeStats(h)); } catch (Throwable ignored) {}
        } finally { try { KltRelRotNative.nativeDestroy(h); } catch (Throwable ignored) {} }
        if (r.raw == null || r.raw.length < 3) throw new IllegalStateException("KLT nativeFinish returned empty");
        int n = (int) r.raw[0];
        for (int i = 0; i < n && i < frames; i++) {
            int base = 3 + i * 10; if (r.raw[base] < 0.5f) continue;
            double[][] R = new double[3][3]; boolean fin = true;
            for (int k = 0; k < 9; k++) { double v = r.raw[base + 1 + k]; if (!Double.isFinite(v)) fin = false; R[k / 3][k % 3] = v; }
            if (!fin) continue;
            TumRow row = new TumRow(); row.tsNs = ts[i]; row.R = R; row.t = new double[]{0, 0, 0}; r.tum.add(row);
        }
        r.elapsedMs = SystemClock.elapsedRealtime() - t0; r.avgMs = frames > 0 ? r.elapsedMs / (double) frames : 0;
        if (gate) { writeTumKlt(s.dir, r.tum, "camera_trajectory_tum_ondevice.txt", true); writeTumKlt(s.dir, r.tum, "camera_trajectory_tum_klt_gate.txt", true); } else { writeTumKlt(s.dir, r.tum, "camera_trajectory_tum_ondevice.txt", false); writeTumKlt(s.dir, r.tum, "camera_trajectory_tum_klt.txt", false); }
        Log.i(TAG, "ODC_KLT_DONE processed=" + frames + " poses=" + r.tum.size() + " decode_fail=" + r.decodeFail + " gate=" + gate + " elapsed_ms=" + r.elapsedMs + " avg_ms=" + String.format(Locale.US, "%.1f", r.avgMs) + " stats=" + r.stats);
        AppLog.event("ODC", "KLT processed=" + frames + " poses=" + r.tum.size() + " edges=" + r.stats.optInt("edges") + " active=" + r.stats.optInt("active_edges") + " avg_inl=" + String.format(Locale.US, "%.0f", r.stats.optDouble("avg_inliers")) + " edgeRes=" + String.format(Locale.US, "%.3f", r.stats.optDouble("edge_residual_final_deg")) + " avgMS=" + String.format(Locale.US, "%.1f", r.avgMs) + " elapsedMs=" + r.elapsedMs);
        return r;
    }

    private void writeTumKlt(File dir, List<TumRow> tum, String fname, boolean gate) throws Exception {
        File tf = new File(dir, fname), tmp = new File(dir, "." + fname + ".tmp");
        StringBuilder sb = new StringBuilder(gate ? "# xunjing v14 on-device KLT relative-rotation trajectory (v14 primary: gyro-magnitude-gated KLT g25deg + B10 f_scale_rad=0.002)\n# frontend=klt_relrot_gate (ORB corner detect -> KLT subpixel tracking lags 1,2,4 -> essential relative rotation -> gyro-magnitude gate g25deg on edge angle vs bias-corrected gyro integral angle (magnitude only; no axis/td; not a VIO) -> robust SO(3) rotation averaging); t=0; no GT\n" : "# xunjing v14 on-device KLT relative-rotation trajectory (v13 config comparison: no gate, B10 default f_scale_rad=0.02)\n# frontend=klt_relrot (ORB corner detect -> KLT subpixel tracking lags 1,2,4 -> essential relative rotation -> robust SO(3) rotation averaging); pure vision, no IMU, no GT\n");
        sb.append("# standard TUM: timestamp_sec tx ty tz qx qy qz qw; T_wc; t=0 (rotation-only); seconds absolute elapsedRealtime\n");
        for (TumRow row : tum) { double[] q = OnDeviceHandEye.matToQuat(row.R); sb.append(String.format(Locale.US, "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", row.tsNs / 1e9, row.t[0], row.t[1], row.t[2], q[0], q[1], q[2], q[3])); }
        writeText(tmp, sb.toString()); if (tf.exists()) tf.delete(); if (!tmp.renameTo(tf)) { writeText(tf, sb.toString()); tmp.delete(); }
    }

    // ------------------------- VO attempt -------------------------
    private static final class VoResult {
        int preset, processed, trackingPoses, firstTrack = -1, resets = 0, initRestarts = 0, decodeFail = 0; long elapsedMs = 0; double avgVoMs = 0; String engineInfo = "";
        List<TumRow> tum = new ArrayList<>(); JSONArray attempts = new JSONArray(); JSONObject attempt;
    }
    private VoResult runVoAttempt(SessionData d, final int preset, int maxFrames, final Session s) throws Exception {
        long t0 = SystemClock.elapsedRealtime(); VoResult r = new VoResult(); r.preset = preset;
        MonoCalibration cal = MonoCalibration.forReplay(d.w, d.h, d.fx, d.fy, d.cx, d.cy, d.dist, "dyncap_" + s.name, "capture meta intrinsics: " + d.intrSource);
        Log.i(TAG, "ODC_VO_START preset=" + preset + " w=" + d.w + " h=" + d.h + " fx=" + d.fx + " fy=" + d.fy + " cx=" + d.cx + " cy=" + d.cy + " D=" + Arrays.toString(d.dist) + " maxFrames=" + maxFrames);
        MonoSlamEngine eng = null; BitmapFactory.Options bo = new BitmapFactory.Options(); bo.inPreferredConfig = Bitmap.Config.RGB_565;
        int[] px = null; byte[] gray = new byte[d.w * d.h]; long voNs = 0; int voCount = 0; int frames = Math.min(d.frames.size(), maxFrames);
        try {
            eng = new MonoSlamEngine(d.w, d.h, cal, preset, 0); r.engineInfo = eng.info();
            for (int i = 0; i < frames; i++) {
                if (abort.get()) break;
                FrameRef fr = d.frames.get(i);
                Bitmap bmp = BitmapFactory.decodeFile(fr.path, bo);
                if (bmp == null) { r.decodeFail++; continue; }
                Bitmap use = bmp; if (bmp.getWidth() != d.w || bmp.getHeight() != d.h) { use = Bitmap.createScaledBitmap(bmp, d.w, d.h, true); bmp.recycle(); }
                if (px == null || px.length != d.w * d.h) px = new int[d.w * d.h];
                use.getPixels(px, 0, d.w, 0, 0, d.w, d.h);
                if (use != bmp) use.recycle();
                for (int k = 0; k < px.length; k++) { int p = px[k]; gray[k] = (byte) ((((p >> 16) & 255) * 77 + ((p >> 8) & 255) * 150 + (p & 255) * 29) >> 8); }
                long f0 = SystemClock.elapsedRealtimeNanos();
                MonoSlamEngine.Frame f = eng.process(gray, fr.tsNs);
                long f1 = SystemClock.elapsedRealtimeNanos(); voNs += (f1 - f0); voCount++;
                r.processed++;
                if (f.firstTrackingFrame >= 0 && r.firstTrack < 0) r.firstTrack = f.firstTrackingFrame;
                if (f.resetsTotal > r.resets) r.resets = f.resetsTotal;
                if (f.initRestarts > r.initRestarts) r.initRestarts = f.initRestarts;
                if (f.poseValid) {
                    TumRow row = new TumRow(); row.tsNs = fr.tsNs;
                    row.R = new double[][]{{f.Rwc[0], f.Rwc[1], f.Rwc[2]}, {f.Rwc[3], f.Rwc[4], f.Rwc[5]}, {f.Rwc[6], f.Rwc[7], f.Rwc[8]}};
                    row.t = new double[]{f.twc[0], f.twc[1], f.twc[2]}; r.tum.add(row); r.trackingPoses++;
                }
                if ((i & 31) == 0) progress("VO preset " + preset + "：" + (i + 1) + "/" + frames + " 帧，TRACKING " + r.trackingPoses + "，resets " + r.resets + "（已 " + ((SystemClock.elapsedRealtime() - t0) / 1000) + " s）");
                if ((i & 15) == 0) { try { Thread.sleep(0); } catch (Throwable ignored) {} }
            }
        } finally { try { if (eng != null) eng.close(); } catch (Throwable ignored) {} }
        r.elapsedMs = SystemClock.elapsedRealtime() - t0; r.avgVoMs = voCount > 0 ? voNs / 1e6 / voCount : 0;
        r.attempt = new JSONObject().put("preset", preset).put("processed", r.processed).put("tracking_poses", r.trackingPoses).put("first_tracking_frame", r.firstTrack).put("resets", r.resets).put("init_restarts", r.initRestarts).put("decode_fail", r.decodeFail).put("elapsed_ms", r.elapsedMs).put("avg_vo_ms", r.avgVoMs).put("engine_info", r.engineInfo);
        r.attempts.put(r.attempt);
        Log.i(TAG, "ODC_VO_DONE preset=" + preset + " processed=" + r.processed + " tracking=" + r.trackingPoses + " first=" + r.firstTrack + " resets=" + r.resets + " decode_fail=" + r.decodeFail + " elapsed_ms=" + r.elapsedMs + " avg_vo_ms=" + String.format(Locale.US, "%.2f", r.avgVoMs));
        AppLog.event("ODC", "VO preset=" + preset + " processed=" + r.processed + " tracking=" + r.trackingPoses + " first=" + r.firstTrack + " resets=" + r.resets + " avg_vo_ms=" + String.format(Locale.US, "%.2f", r.avgVoMs) + " elapsed_ms=" + r.elapsedMs);
        return r;
    }

    /** Map vio_calib C++ B10 handeye JSON into the page's Out structure (R/td/bias/residuals/split from C++; stats/staticBias kept from Java for QC). */
    private static OnDeviceHandEye.Out fromCpp(JSONObject ch, OnDeviceHandEye.Out statsSrc) {
        OnDeviceHandEye.Out o = new OnDeviceHandEye.Out();
        try {
            o.ok = true; o.fail = "";
            JSONArray ra = ch.getJSONArray("R_cam_imu"); o.R = new double[3][3];
            for (int i = 0; i < 3; i++) { JSONArray rr = ra.getJSONArray(i); for (int j = 0; j < 3; j++) o.R[i][j] = rr.getDouble(j); }
            JSONArray ea = ch.getJSONArray("R_cam_imu_euler_xyz_deg"); o.eulerDeg = new double[]{ea.getDouble(0), ea.getDouble(1), ea.getDouble(2)};
            o.tdMs = ch.getDouble("td_est_ms"); o.tdNormMs = ch.optDouble("td_norm_est_ms", Double.NaN);
            JSONArray ci = ch.optJSONArray("td_grid_heuristic_ci_ms");
            if (ci != null && ci.length() >= 2) { o.tdCiMs = new double[]{ci.getDouble(0), ci.getDouble(1)}; o.tdGridSpanMs = o.tdCiMs[1] - o.tdCiMs[0]; } else { o.tdCiMs = new double[]{0, 0}; o.tdGridSpanMs = 0; }
            JSONArray b = ch.getJSONArray("gyro_bias_est_rad_s"); o.bias = new double[]{b.getDouble(0), b.getDouble(1), b.getDouble(2)};
            o.staticBias = statsSrc != null ? statsSrc.staticBias.clone() : o.bias.clone();
            JSONObject r = ch.optJSONObject("residuals_deg");
            if (r != null) { o.resMedian = r.optDouble("median", 0); o.resMean = r.optDouble("mean", 0); o.resP90 = r.optDouble("p90", 0); o.resMax = r.optDouble("max", 0); o.resFracLt2 = r.optDouble("frac_lt_2deg", 0); }
            JSONObject sh = ch.optJSONObject("split_half");
            if (sh != null) { o.splitRDiff = sh.optDouble("R_diff_deg", 0); JSONArray hm = sh.optJSONArray("half_medians_deg"); if (hm != null && hm.length() >= 2) o.halfMedians = new double[]{hm.getDouble(0), hm.getDouble(1)}; if (o.tdGridSpanMs <= 0) o.tdGridSpanMs = sh.optDouble("td_grid_span_ms", 0); }
            o.nPairs = ch.optInt("n_pairs", 0); o.nPoses = ch.optInt("n_cam_poses_used", 0);
            o.converged = ch.optBoolean("converged", true); o.iterations = ch.optInt("iterations", 0); o.cost = ch.optDouble("cost", 0);
            o.impl = "vio_calib C++ B10 dyn_calib_jni (nativeCalibrateFromStrings); R/td/bias/residuals/split from C++; QC stats/staticBias from Java";
            if (statsSrc != null) { o.stats = statsSrc.stats; o.staticBias = statsSrc.staticBias; o.staticWindowStart = statsSrc.staticWindowStart; o.staticWindowIndex = statsSrc.staticWindowIndex; }
        } catch (Throwable t) { o.ok = false; o.fail = "cpp_json_map:" + t; }
        return o;
    }

    private void writeTumFile(File dir, VoResult r, SessionData d) throws Exception {
        File tf = new File(dir, "camera_trajectory_tum_ondevice.txt"), tmp = new File(dir, ".camera_trajectory_tum_ondevice.tmp");
        StringBuilder sb = new StringBuilder("# xunjing v11 on-device MonoSlamEngine trajectory\n# source=ondevice_vo preset=" + r.preset + " w=" + d.w + " h=" + d.h + " fx=" + d.fx + " fy=" + d.fy + " cx=" + d.cx + " cy=" + d.cy + " n_tracking=" + r.trackingPoses + "\n# standard TUM: timestamp_sec tx ty tz qx qy qz qw; T_wc (camera->world); seconds absolute elapsedRealtime\n");
        for (TumRow row : r.tum) { double[] q = OnDeviceHandEye.matToQuat(row.R); sb.append(String.format(Locale.US, "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", row.tsNs / 1e9, row.t[0], row.t[1], row.t[2], q[0], q[1], q[2], q[3])); }
        writeText(tmp, sb.toString()); if (tf.exists()) tf.delete(); if (!tmp.renameTo(tf)) { writeText(tf, sb.toString()); tmp.delete(); }
    }

    // ------------------------- TUM parser / format -------------------------
    private List<TumRow> parseTum(File f) throws Exception {
        List<TumRow> rows = new ArrayList<>(); if (!f.isFile()) return rows;
        for (String line : readLines(f)) {
            String t = line.trim(); if (t.isEmpty() || t.startsWith("#")) continue; String[] c = t.split("\\s+"); if (c.length < 8) continue;
            try {
                double tv = Double.parseDouble(c[0]); double[] v = new double[7]; for (int i = 0; i < 7; i++) v[i] = Double.parseDouble(c[i + 1]);
                double qn1 = Math.sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6]); double qn2 = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3]);
                boolean standard = Math.abs(qn1 - 1) < Math.abs(qn2 - 1);
                double tx, ty, tz, qx, qy, qz, qw;
                if (standard) { tx = v[0]; ty = v[1]; tz = v[2]; qx = v[3]; qy = v[4]; qz = v[5]; qw = v[6]; }
                else { qx = v[0]; qy = v[1]; qz = v[2]; qw = v[3]; tx = v[4]; ty = v[5]; tz = v[6]; }
                long tsNs = tv > 1e12 ? (long) tv : (long) (tv * 1e9);
                TumRow r = new TumRow(); r.tsNs = tsNs; r.R = OnDeviceHandEye.quatToMat(qx, qy, qz, qw); r.t = new double[]{tx, ty, tz}; rows.add(r);
            } catch (Throwable ignored) {}
        }
        Collections.sort(rows, new Comparator<TumRow>() { @Override public int compare(TumRow a, TumRow b) { return Long.compare(a.tsNs, b.tsNs); } });
        return rows;
    }
    private static String buildTumHeader() { return "# standard TUM: timestamp_sec tx ty tz qx qy qz qw; T_wc (camera->world)\n"; }

    // ------------------------- summaries -------------------------
    private String ciLine(JSONObject out) {
        JSONObject c = out.optJSONObject("cpp_b10_ci"); if (c == null) return "";
        JSONArray h = c.optJSONArray("heuristic_ci_ms"); JSONArray b = c.optJSONArray("bootstrap_ci_ms");
        try {
            return String.format(Locale.US, "td CI（v14 保守 AND：旧 heuristic≤12 且 bootstrap95≤12 且 split-half≤12 且 !ci_ood；combined=max；旧 heuristic 仍硬门）：旧 heuristic span %s ms%s；bootstrap95 span %s ms%s；split-half |diff| %s ms；combined %s ms；ci_ood=%s；td_ci_pass=%s\n",
                c.optDouble("heuristic_span_ms", 0), h != null && h.length() >= 2 ? String.format(Locale.US, " [%.1f, %.1f]", h.optDouble(0), h.optDouble(1)) : "",
                c.optBoolean("bootstrap_available", false) ? String.format(Locale.US, "%.2f", c.optDouble("bootstrap_span_ms", 0)) : "n/a", b != null && b.length() >= 2 ? String.format(Locale.US, " [%.2f, %.2f]", b.optDouble(0), b.optDouble(1)) : "",
                c.optDouble("split_half_diff_ms", 0), c.optDouble("combined_span_ms", 0), c.optBoolean("ci_ood", false), c.optBoolean("pass_12ms_conservative", false));
        } catch (Throwable t) { return ""; }
    }

    private String buildUiSummary(JSONObject out, OnDeviceHandEye.Out he, boolean ready, String overall, List<String> fails, List<String> warns, long totalMs, VoResult vo, int nTum) {
        StringBuilder sb = new StringBuilder();
        sb.append("模式：").append(out.optString("mode")).append(" · frontend=").append(out.optString("frontend", "")).append(" · session ").append(out.optString("session")).append(" · 数据 ").append(out.optString("data_origin")).append("\n");
        sb.append("状态：").append(out.optString("status")).append(" · QC overall=").append(overall).append(" · ready_for_R_td=").append(ready).append("\n");
        String heEng = out.optString("handeye_engine", "");
        if (!heEng.isEmpty()) {
            sb.append("手眼引擎：").append(heEng);
            String nv = out.optString("cpp_b10_version", ""); if (!nv.isEmpty()) sb.append(" · C++ ").append(nv.length() > 70 ? nv.substring(0, 70) + "…" : nv);
            String ns = out.optString("cpp_b10_selftest", ""); if (!ns.isEmpty()) sb.append(" · selftest=").append(ns.length() > 60 ? ns.substring(0, 60) + "…" : ns);
            sb.append("\n");
        }
        JSONObject cmp = out.optJSONObject("handeye_engine_comparison");
        if (cmp != null) sb.append(String.format(Locale.US, "C++ B10 vs Java 手眼一致性：R 差 %.4f° · td 差 %+.4f ms · pairs %d/%d · split %.4f/%.4f°\n", cmp.optDouble("R_diff_deg", 0), cmp.optDouble("td_diff_ms", 0), cmp.optInt("cpp_pairs", 0), cmp.optInt("java_pairs", 0), cmp.optDouble("cpp_split_R_diff_deg", 0), cmp.optDouble("java_split_R_diff_deg", 0)));
        JSONObject tr = out.optJSONObject("trajectory");
        if (tr != null) {
            sb.append("轨迹：").append(tr.optString("source")).append("\n");
            if (vo != null) sb.append("  ").append(vo.processed).append(" 帧处理 · ").append(vo.trackingPoses).append(" 帧 TRACKING（").append(String.format(Locale.US, "%.1f%%", 100.0 * vo.trackingPoses / Math.max(1, vo.processed))).append("）· firstTrack=").append(vo.firstTrack).append(" · resets=").append(vo.resets).append(" · decodeFail=").append(vo.decodeFail).append("\n");
            else if ("klt_full".equals(out.optString("mode")) || "klt_gate_full".equals(out.optString("mode"))) {
                JSONObject ks = tr.optJSONObject("klt_stats"); JSONObject cfg = tr.optJSONObject("config");
                sb.append("  ").append(tr.optInt("n_processed")).append(" 帧处理 · ").append(tr.optInt("n_tracking_poses")).append(" poses（").append(String.format(Locale.US, "%.1f%%", 100.0 * tr.optDouble("tracking_fraction", 0))).append("）· lags ").append(ks != null ? ks.optString("lags") : "?").append(" · gate ").append(cfg != null && cfg.optBoolean("gate_applied", false) ? (String.format(Locale.US, "g%.0f°(rejected %d)", cfg.optDouble("gate_deg", 0), ks != null ? ks.optInt("gate_rejected") : 0)) : "off").append(" · f_scale ").append(cfg != null ? cfg.optDouble("f_scale_rad", 0.02) : 0.02).append(" · edges ").append(ks != null ? ks.optInt("edges") : 0).append("（active ").append(ks != null ? ks.optInt("active_edges") : 0).append("）· avgInl ").append(ks != null ? String.format(Locale.US, "%.0f", ks.optDouble("avg_inliers")) : "?").append(" · edgeRes ").append(ks != null ? String.format(Locale.US, "%.3f", ks.optDouble("edge_residual_final_deg")) : "?").append("° · elapsed ").append(tr.optInt("elapsed_ms")).append(" ms · avg ").append(String.format(Locale.US, "%.1f", tr.optDouble("avg_ms"))).append(" ms/帧\n");
            } else sb.append("  TUM poses=").append(nTum).append("（host override，仅手眼验证；非本机全流程）\n");
        }
        if (ready && he != null) {
            sb.append("R_cam_imu（cam←imu, p_cam=R_CI·p_imu）Euler xyz (deg)：[").append(String.format(Locale.US, "%.3f", he.eulerDeg[0])).append(", ").append(String.format(Locale.US, "%.3f", he.eulerDeg[1])).append(", ").append(String.format(Locale.US, "%.3f", he.eulerDeg[2])).append("]\n");
            for (int i = 0; i < 3; i++) sb.append("  [").append(String.format(Locale.US, "%9.6f %9.6f %9.6f", he.R[i][0], he.R[i][1], he.R[i][2])).append("]\n");
            sb.append("td = ").append(String.format(Locale.US, "%.3f", he.tdMs)).append(" ms（t_imu=t_cam+td；角速度模长交叉检查 ").append(String.format(Locale.US, "%.2f", he.tdNormMs)).append(" ms；网格 CI ").append(String.format(Locale.US, "%.0f–%.0f", he.tdCiMs[0], he.tdCiMs[1])).append(" ms）\n");
            sb.append(ciLine(out));
            sb.append("gyro bias = [").append(String.format(Locale.US, "%.5f, %.5f, %.5f", he.bias[0], he.bias[1], he.bias[2])).append("] rad/s（静止窗初值 [").append(String.format(Locale.US, "%.5f, %.5f, %.5f", he.staticBias[0], he.staticBias[1], he.staticBias[2])).append("]）\n");
            sb.append("pairs=").append(he.nPairs).append(" · 残差中位/均值/p90/max = ").append(String.format(Locale.US, "%.3f / %.3f / %.3f / %.3f°", he.resMedian, he.resMean, he.resP90, he.resMax)).append(" · <2°=").append(String.format(Locale.US, "%.1f%%", 100 * he.resFracLt2)).append("\n");
            sb.append("分半 R 差 = ").append(String.format(Locale.US, "%.3f°", he.splitRDiff)).append("（half medians ").append(String.format(Locale.US, "%.3f / %.3f°", he.halfMedians[0], he.halfMedians[1])).append("）· converged=").append(he.converged).append(" · iters=").append(he.iterations).append("\n");
            sb.append("⚠ 仅 R/td/QC；t_cam_imu 不估（单目无米制）。实验版；无 GT 在设备上；未真机（Mi 8 SE 未测）；AVD/模拟夹具仅验证管线。\n");
        } else if (he != null && he.ok && !ready) {
            JSONObject dg = out.optJSONObject("diagnostic_handeye");
            if (dg != null) {
                JSONArray eu = dg.optJSONArray("R_cam_imu_euler_xyz_deg"); JSONArray ci = dg.optJSONArray("td_grid_heuristic_ci_ms"); JSONObject rs = dg.optJSONObject("residuals_deg"); JSONObject sp = dg.optJSONObject("split_half"); JSONArray bias = dg.optJSONArray("gyro_bias_est_rad_s"); JSONArray sb0 = dg.optJSONArray("static_bias_init_rad_s"); JSONArray Rm = dg.optJSONArray("R_cam_imu"); JSONArray hm = sp != null ? sp.optJSONArray("half_medians_deg") : null;
                sb.append("\n════════════════ 诊断值 · QC 未通过 · 仅供实验 ════════════════\n");
                sb.append("⚠ 这不是标定结果：QC 未通过；未写 calibration profile；未用于 SLAM/导航；不可作为可信 R/td 或真机精度。handeye=null、status=failed；阈值未降。以下 C++ B10 raw 数值仅用于排障/调参。\n");
                if (eu != null) sb.append("R_cam_imu（cam←imu, p_cam=R_CI·p_imu）Euler xyz (deg)：[").append(String.format(Locale.US, "%.3f", eu.optDouble(0))).append(", ").append(String.format(Locale.US, "%.3f", eu.optDouble(1))).append(", ").append(String.format(Locale.US, "%.3f", eu.optDouble(2))).append("]\n");
                if (Rm != null) for (int i = 0; i < 3; i++) { JSONArray rr = Rm.optJSONArray(i); if (rr != null) sb.append("  [").append(String.format(Locale.US, "%9.6f %9.6f %9.6f", rr.optDouble(0), rr.optDouble(1), rr.optDouble(2))).append("]\n"); }
                if (ci != null) sb.append("td = ").append(String.format(Locale.US, "%.3f", dg.optDouble("td_est_ms"))).append(" ms（t_imu=t_cam+td；角速度模长交叉检查 ").append(String.format(Locale.US, "%.2f", dg.optDouble("td_norm_est_ms"))).append(" ms；td 网格启发式 CI [").append(String.format(Locale.US, "%.0f", ci.optDouble(0))).append(", ").append(String.format(Locale.US, "%.0f", ci.optDouble(1))).append("] → span ").append(String.format(Locale.US, "%.1f", dg.optDouble("td_ci_span_ms"))).append(" ms）\n");
                sb.append(ciLine(out));
                if (bias != null) { sb.append("gyro bias = [").append(String.format(Locale.US, "%.5f, %.5f, %.5f", bias.optDouble(0), bias.optDouble(1), bias.optDouble(2))).append("] rad/s"); if (sb0 != null) sb.append("（静止窗初值 [").append(String.format(Locale.US, "%.5f, %.5f, %.5f", sb0.optDouble(0), sb0.optDouble(1), sb0.optDouble(2))).append("]）"); sb.append("\n"); }
                if (rs != null) sb.append("pairs=").append(dg.optInt("n_pairs")).append(" · 残差中位/均值/p90/max = ").append(String.format(Locale.US, "%.3f / %.3f / %.3f / %.3f°", rs.optDouble("median"), rs.optDouble("mean"), rs.optDouble("p90"), rs.optDouble("max"))).append(" · <2°=").append(String.format(Locale.US, "%.1f%%", 100 * rs.optDouble("frac_lt_2deg"))).append("\n");
                if (sp != null) { sb.append("分半 R 差 = ").append(String.format(Locale.US, "%.3f°", sp.optDouble("R_diff_deg"))); if (hm != null) sb.append("（half medians ").append(String.format(Locale.US, "%.3f / %.3f°", hm.optDouble(0), hm.optDouble(1))).append("）"); sb.append(" · converged=").append(dg.optBoolean("converged")).append(" · iters=").append(dg.optInt("iterations")).append(" · lag_s=").append(dg.optDouble("lag_s")).append("\n"); }
                sb.append("失败原因见下；诊断值不是标定结果、不写 profile、未用于 SLAM；仅 TUM-override PASS 才输出正常 handeye。\n");
                sb.append("════════════════ 诊断值结束（非标定；不写 profile）════════════════\n");
            } else sb.append("手眼计算完成但因 QC 失败被隐藏（handeye=null；不输出假 R/td）；见失败原因。\n");
        }
        if (!fails.isEmpty()) { sb.append("失败原因：\n"); for (String f : fails) sb.append("  ✗ ").append(f).append("\n"); }
        if (!warns.isEmpty()) { sb.append("警告：\n"); for (String w : warns) sb.append("  ! ").append(w).append("\n"); }
        JSONObject tm = out.optJSONObject("timing");
        sb.append("耗时：total ").append(totalMs).append(" ms"); if (vo != null) sb.append("（VO ").append(vo.elapsedMs).append(" ms，avg ").append(String.format(Locale.US, "%.1f", vo.avgVoMs)).append(" ms/帧）"); else if ("klt_full".equals(out.optString("mode")) || "klt_gate_full".equals(out.optString("mode"))) { JSONObject tr0 = out.optJSONObject("trajectory"); sb.append("（KLT ").append(tr0 != null ? tr0.optInt("elapsed_ms") : 0).append(" ms，avg ").append(String.format(Locale.US, "%.1f", tr0 != null ? tr0.optDouble("avg_ms") : 0)).append(" ms/帧）"); } sb.append("\n");
        JSONObject exp = out.optJSONObject("exported");
        if (exp != null) sb.append("导出 JSON：").append(exp.optString("json")).append("\n导出 TXT：").append(exp.optString("txt")).append("\n");
        return sb.toString();
    }

    private String buildTextReport(JSONObject out, OnDeviceHandEye.Out he, String overall, boolean ready, List<String> fails, List<String> warns, long totalMs) {
        StringBuilder sb = new StringBuilder();
        sb.append("xunjing v").append(out.optString("version", "13.0.0")).append(" on-device dynamic calibration report\n");
        sb.append("session=").append(out.optString("session")).append("  mode=").append(out.optString("mode")).append("  data_origin=").append(out.optString("data_origin")).append("  is_real_mobile_capture=").append(out.optBoolean("is_real_mobile_capture")).append("\n");
        sb.append("status=").append(out.optString("status")).append("  qc_overall=").append(overall).append("  ready_for_R_td=").append(ready).append("  frontend=").append(out.optString("frontend", "")).append("\n");
        sb.append("R/td only. t_cam_imu NOT estimated (monocular unknown scale; requires VIO/body/stereo). Experimental; Mi 8 SE real device not tested; no GT used on device.\n");
        sb.append("handeye_engine=").append(out.optString("handeye_engine")).append("  cpp_b10_version=").append(out.optString("cpp_b10_version")).append("  selftest=").append(out.optString("cpp_b10_selftest")).append("\n");
        JSONObject cmp0 = out.optJSONObject("handeye_engine_comparison"); if (cmp0 != null) sb.append("cpp_vs_java: ").append(cmp0.toString()).append("\n");
        sb.append("\n");
        JSONObject tr = out.optJSONObject("trajectory");
        if (tr != null) sb.append("TRAJECTORY: ").append(tr.optString("source")).append(" | poses=").append(tr.optInt("n_tracking_poses", tr.optInt("n_poses", 0))).append(" | ").append(tr.toString()).append("\n\n");
        if (ready && he != null) {
            sb.append("R_cam_imu (cam<-imu; p_cam=R_CI*p_imu):\n"); for (int i = 0; i < 3; i++) sb.append(String.format(Locale.US, "  %.9f %.9f %.9f\n", he.R[i][0], he.R[i][1], he.R[i][2]));
            sb.append(String.format(Locale.US, "Euler xyz (deg): %.4f %.4f %.4f\ntd_est_ms: %.4f\ntd_norm_est_ms: %.4f\n", he.eulerDeg[0], he.eulerDeg[1], he.eulerDeg[2], he.tdMs, he.tdNormMs));
            sb.append(String.format(Locale.US, "td_grid_ci_ms: %.1f .. %.1f\ngyro_bias_est_rad_s: %.6f %.6f %.6f\nstatic_bias_init_rad_s: %.6f %.6f %.6f\n", he.tdCiMs[0], he.tdCiMs[1], he.bias[0], he.bias[1], he.bias[2], he.staticBias[0], he.staticBias[1], he.staticBias[2]));
            sb.append(String.format(Locale.US, "n_pairs: %d\nresiduals_deg: median %.4f mean %.4f p90 %.4f max %.4f frac<2deg %.3f\nsplit_half_R_diff_deg: %.4f\nconverged: %b iterations: %d\n", he.nPairs, he.resMedian, he.resMean, he.resP90, he.resMax, he.resFracLt2, he.splitRDiff, he.converged, he.iterations));
            sb.append("td_convention: t_imu = t_cam_stamp + td (VINS-Fusion convention)\n");
            JSONObject c4 = out.optJSONObject("cpp_b10_ci");
            if (c4 != null) { JSONArray h4 = c4.optJSONArray("heuristic_ci_ms"); JSONArray b4 = c4.optJSONArray("bootstrap_ci_ms"); sb.append(String.format(Locale.US, "td_ci_v14_conservative_AND: heuristic_span %.2f ms%s; bootstrap95_span %s ms%s; split_half_diff %.3f ms; combined_span %.2f ms; ci_ood %b; td_ci_pass %b; rule: heuristic<=12 AND bootstrap95<=12 AND split_half<=12 AND !ci_ood (old heuristic hard gate; no threshold lowering)\n", c4.optDouble("heuristic_span_ms", 0), h4 != null && h4.length() >= 2 ? String.format(Locale.US, " [%.2f,%.2f]", h4.optDouble(0), h4.optDouble(1)) : "", c4.optBoolean("bootstrap_available", false) ? String.format(Locale.US, "%.3f", c4.optDouble("bootstrap_span_ms", 0)) : "n/a", b4 != null && b4.length() >= 2 ? String.format(Locale.US, " [%.3f,%.3f]", b4.optDouble(0), b4.optDouble(1)) : "", c4.optDouble("split_half_diff_ms", 0), c4.optDouble("combined_span_ms", 0), c4.optBoolean("ci_ood", false), c4.optBoolean("pass_12ms_conservative", false))); }
        } else {
            sb.append("handeye: null (not calibrated; QC failed / blocked; see fails)\n");
            JSONObject dg = out.optJSONObject("diagnostic_handeye");
            if (dg != null) {
                JSONArray Rm = dg.optJSONArray("R_cam_imu"); JSONArray eu = dg.optJSONArray("R_cam_imu_euler_xyz_deg"); JSONArray ci = dg.optJSONArray("td_grid_heuristic_ci_ms"); JSONArray bias = dg.optJSONArray("gyro_bias_est_rad_s"); JSONArray sb0 = dg.optJSONArray("static_bias_init_rad_s"); JSONObject rs = dg.optJSONObject("residuals_deg"); JSONObject sp = dg.optJSONObject("split_half");
                sb.append("\n===== DIAGNOSTIC HAND-EYE (QC FAILED — EXPERIMENTAL DIAGNOSTIC ONLY; NOT A CALIBRATION RESULT) =====\n");
                sb.append("NOT a calibration result; NOT written to calibration profile; NOT used for SLAM/navigation; NOT trustworthy R/td or real-device accuracy; handeye=null; status=").append(out.optString("status")).append("; thresholds unchanged. Raw values are shown for transparency/debug only.\n");
                sb.append("source: ").append(dg.optString("source")).append("\nengine: ").append(dg.optString("engine")).append("\nlabel: ").append(dg.optString("label")).append("\n");
                if (Rm != null) { sb.append("R_cam_imu (cam<-imu; p_cam=R_CI*p_imu) [DIAGNOSTIC ONLY]:\n"); for (int i = 0; i < 3; i++) { JSONArray rr = Rm.optJSONArray(i); if (rr != null) sb.append(String.format(Locale.US, "  %.9f %.9f %.9f\n", rr.optDouble(0), rr.optDouble(1), rr.optDouble(2))); } }
                if (eu != null) sb.append(String.format(Locale.US, "Euler xyz (deg): %.4f %.4f %.4f\n", eu.optDouble(0), eu.optDouble(1), eu.optDouble(2)));
                sb.append(String.format(Locale.US, "td_est_ms: %.4f\ntd_norm_est_ms: %.4f\n", dg.optDouble("td_est_ms"), dg.optDouble("td_norm_est_ms")));
                if (ci != null) sb.append(String.format(Locale.US, "td_grid_ci_ms: %.1f .. %.1f (span %.1f ms)\n", ci.optDouble(0), ci.optDouble(1), dg.optDouble("td_ci_span_ms")));
                { JSONObject c4 = out.optJSONObject("cpp_b10_ci"); if (c4 != null) { JSONArray h4 = c4.optJSONArray("heuristic_ci_ms"); JSONArray b4 = c4.optJSONArray("bootstrap_ci_ms"); sb.append(String.format(Locale.US, "td_ci_v14_conservative_AND: heuristic_span %.2f ms%s; bootstrap95_span %s ms%s; split_half_diff %.3f ms; combined_span %.2f ms; ci_ood %b; td_ci_pass %b; rule: heuristic<=12 AND bootstrap95<=12 AND split_half<=12 AND !ci_ood (old heuristic hard gate; no threshold lowering)\n", c4.optDouble("heuristic_span_ms", 0), h4 != null && h4.length() >= 2 ? String.format(Locale.US, " [%.2f,%.2f]", h4.optDouble(0), h4.optDouble(1)) : "", c4.optBoolean("bootstrap_available", false) ? String.format(Locale.US, "%.3f", c4.optDouble("bootstrap_span_ms", 0)) : "n/a", b4 != null && b4.length() >= 2 ? String.format(Locale.US, " [%.3f,%.3f]", b4.optDouble(0), b4.optDouble(1)) : "", c4.optDouble("split_half_diff_ms", 0), c4.optDouble("combined_span_ms", 0), c4.optBoolean("ci_ood", false), c4.optBoolean("pass_12ms_conservative", false))); } }
                if (bias != null) sb.append(String.format(Locale.US, "gyro_bias_est_rad_s: %.6f %.6f %.6f\n", bias.optDouble(0), bias.optDouble(1), bias.optDouble(2)));
                if (sb0 != null) sb.append(String.format(Locale.US, "static_bias_init_rad_s: %.6f %.6f %.6f\n", sb0.optDouble(0), sb0.optDouble(1), sb0.optDouble(2)));
                sb.append("n_pairs: ").append(dg.optInt("n_pairs")).append("\n");
                if (rs != null) sb.append(String.format(Locale.US, "residuals_deg: median %.4f mean %.4f p90 %.4f max %.4f frac<2deg %.3f\n", rs.optDouble("median"), rs.optDouble("mean"), rs.optDouble("p90"), rs.optDouble("max"), rs.optDouble("frac_lt_2deg")));
                if (sp != null) sb.append(String.format(Locale.US, "split_half_R_diff_deg: %.4f\n", sp.optDouble("R_diff_deg")));
                sb.append("converged: ").append(dg.optBoolean("converged")).append(" iterations: ").append(dg.optInt("iterations")).append(" lag_s: ").append(dg.optDouble("lag_s")).append("\n");
                sb.append("fail_reasons: ").append(dg.optJSONArray("fail_reasons")).append("\n");
                sb.append("===== END DIAGNOSTIC HAND-EYE (not a calibration result; no profile written; not used for SLAM; handeye=null) =====\n");
            }
        }
        sb.append("\nfails=").append(fails).append("\nwarns=").append(warns).append("\ntotal_ms=").append(totalMs).append("\n");
        return sb.toString();
    }

    // ------------------------- helpers -------------------------
    private static void writeText(File f, String s) { try { FileOutputStream o = new FileOutputStream(f); try { o.write(s.getBytes("UTF-8")); o.flush(); } finally { o.close(); } } catch (Throwable ignored) {} }
    private static String readText(File f) throws Exception { return new String(java.nio.file.Files.readAllBytes(f.toPath()), "UTF-8"); }
    private static List<String> readLines(File f) { List<String> out = new ArrayList<>(); try { BufferedReader r = new BufferedReader(new InputStreamReader(new FileInputStream(f), "UTF-8")); String l; while ((l = r.readLine()) != null) out.add(l); r.close(); } catch (Throwable ignored) {} return out; }
    private static int countLines(File f) { return readLines(f).size(); }
    private static String[] splitCsv(String line) { return line.split(",", -1); }
    private static int idx(String[] h, String... names) { for (int i = 0; i < h.length; i++) { String s = h[i].trim().toLowerCase(Locale.US); for (String n : names) if (s.equals(n)) return i; } return -1; }
    private static double[] toD(List<Double> a) { double[] o = new double[a.size()]; for (int i = 0; i < o.length; i++) o[i] = a.get(i); return o; }
    private static double[][] to2(List<double[]> a) { double[][] o = new double[a.size()][]; for (int i = 0; i < o.length; i++) o[i] = a.get(i); return o; }
    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); } catch (Throwable ignored) {} }

    @Override public void onBackPressed() { if (running) { abort.set(true); toast("正在停止…"); return; } finish(); }
    @Override protected void onDestroy() { abort.set(true); try { exec.shutdownNow(); } catch (Throwable ignored) {} super.onDestroy(); }
}
