package com.xunjing.slam;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.SurfaceTexture;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.util.Size;
import android.view.Gravity;
import android.view.Surface;
import android.view.SurfaceHolder;
import android.view.TextureView;
import android.view.View;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * v24-A: in-app ChArUco monocular + IMU calibration.
 *
 * Two modes:
 *  A) LIVE: Camera2 TextureView preview + JPEG ImageReader + ImuCapture CSV (same
 *     SensorEvent/Camera SENSOR_TIMESTAMP timebase; records timestamp_source).
 *     User rotates the phone around the PC-displayed ChArUco pattern; frames are
 *     auto captured (~7 fps) for >=30 frames, then "停止并标定".
 *  B) OFFLINE DEMO: reads app external files/charuco_demo/{meta.json,frames/*.jpg,imu.csv}
 *     (pushed via adb for AVD verification; same estimator path).
 *
 * Result: CharucoCalibEngine -> CharucoNative (K/D/RMS + camera-in-board poses) ->
 * OnDeviceHandEye.estimate (rotation-only R_cam_imu, td, QC) -> calibration profile in
 * external files/calibration/. Translation t_cam_imu is NOT estimated (t=[0,0,0] + flags).
 */
public final class CharucoCalibActivity extends Activity {
    private static final String TAG = "XunjingCharuco";
    private static final int REQ_CAMERA = 0xCA24;
    private static final int MAX_FRAMES = 120;
    private static final int CAPTURE_INTERVAL_MS = 140;
    // v30: one-button auto flow — auto-open preview -> capture ~10 s -> screen/select keyframes -> calibrate -> save.
    private static final int AUTO_CAPTURE_MAX = 72;
    private static final long AUTO_CAPTURE_MS = 10000L;
    // v30.2: hand-eye pairs need a dense ~0.2 s-spaced subset (LAG_S=0.2, tolerance 0.07 s);
    // sparse 36/48-frame subsets broke temporal ranges (24/15 pairs). Keep up to 72 GOOD frames
    // (auto capture already caps at 72) so the dense temporal structure is preserved, while
    // still rejecting blurry/partial/no-board frames. Manual path remains capped at 120.
    private static final int AUTO_SELECT_MAX = 72;
    private static final long CALIB_WATCHDOG_MS = 120000L;
    private static final long CALIB_HEARTBEAT_MS = 5000L;

    private LinearLayout root;
    private ScrollView scroll;
    private View resultCardView;
    private TextView title, headStatus, boardText, cameraStatus, captureStatus, guideText, resultText, logText;
    private Button btnBack, btnBoard, btnPreview, btnCapture, btnDemo, btnPermission, btnAuto;
    private TextureView textureView;

    private int boardIndex = 0;
    private CharucoCalibEngine.BoardSpec board = new CharucoCalibEngine.BoardSpec();

    private ImuCapture imu;
    private boolean busy = false;
    private File externalRoot;

    // Camera2 state (owned by cameraThread/handler except simple UI reads).
    private HandlerThread cameraThread;
    private Handler cameraHandler;
    private CameraManager cameraManager;
    private CameraDevice cameraDevice;
    private CameraCaptureSession captureSession;
    private ImageReader jpegReader;
    private Surface previewSurface;
    private CaptureRequest.Builder jpegRequest;
    private CameraCatalog.Entry catalogEntry;
    private String cameraId = "";
    private int timestampSource = -1;
    private Size captureSize, previewSize;
    private boolean textureReady = false, wantPreview = false, opening = false;
    private boolean capturing = false;

    // Live capture session data.
    private File sessionDir;
    private final List<String> frameRels = new ArrayList<>();
    private final List<Long> frameTs = new ArrayList<>();
    private long firstCaptureNs = 0, lastCaptureNs = 0;
    private int captureRequests = 0;
    // v30: auto capture + keyframe screening + watchdog/heartbeat (all logged to XunjingCharuco/CHARUCO).
    private final Handler ui = new Handler(Looper.getMainLooper());
    private boolean autoRunRequested = false, autoCaptureMode = false, autoStopping = false;
    private long autoCaptureStartMs = 0;
    private volatile String calibStage = "idle";
    private volatile long calibStageStartMs = 0;
    private volatile int runToken = 0;
    private Runnable watchdogRunnable;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        try { externalRoot = getExternalFilesDir(null); } catch (Throwable ignored) {}
        if (externalRoot == null) externalRoot = getFilesDir();
        cameraManager = (CameraManager) getSystemService(Context.CAMERA_SERVICE);
        cameraThread = new HandlerThread("charuco-camera");
        cameraThread.start();
        cameraHandler = new Handler(cameraThread.getLooper());
        imu = new ImuCapture(getApplicationContext());
        try { imu.start(); } catch (Throwable t) { Log.w(TAG, "IMU start: " + t); }
        buildUi();
        refreshUi();
        log("CALIB_ACTIVITY_OPEN version=" + BuildConfig.VERSION_NAME + "(" + BuildConfig.VERSION_CODE + ")"
                + " external=" + externalRoot.getAbsolutePath()
                + " autoMax=" + AUTO_CAPTURE_MAX + " autoMs=" + AUTO_CAPTURE_MS
                + " selectMax=" + AUTO_SELECT_MAX + " watchdogMs=" + CALIB_WATCHDOG_MS);
        log("ChArUco v24-A ready. external=" + externalRoot.getAbsolutePath());
        log("CALIB_LOG_READY tag=XunjingCharuco; App 日志诊断→CHARUCO；完整过程会打印到手机 logcat / 本页日志");
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
        }
    }

    // ------------------------------------------------------------------ UI
    private void buildUi() {
        scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackground(MonoUi.gradientBg());
        int pad = MonoUi.dp(this, 14);
        root.setPadding(pad, MonoUi.dp(this, 34), pad, MonoUi.dp(this, 26));
        scroll.addView(root);

        LinearLayout top = new LinearLayout(this);
        top.setOrientation(LinearLayout.HORIZONTAL);
        top.setGravity(Gravity.CENTER_VERTICAL);
        btnBack = MonoUi.small(this, "‹ 返回");
        btnBack.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(btnBack);
        title = MonoUi.title(this, "ChArUco 单目+IMU 标定", 19, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        tlp.leftMargin = MonoUi.dp(this, 10);
        top.addView(title, tlp);
        root.addView(top);

        TextView stepLbl = UiFlow.stepLabel(this, 0);
        MonoUi.addTop(this, root, stepLbl, 10);
        MonoUi.addTop(this, root, UiFlow.steps(this, 0), 6);

        headStatus = MonoUi.text(this, "准备", 11, getColor(R.color.studio_teal), android.graphics.Typeface.DEFAULT);
        MonoUi.addTop(this, root, headStatus, 8);

        LinearLayout intro = MonoUi.card(this); intro.setOrientation(LinearLayout.VERTICAL);
        intro.addView(MonoUi.bold(this, "怎么拍（3 步）", 13, getColor(R.color.studio_teal)));
        intro.addView(MonoUi.text(this,
                "1. 电脑全屏显示 ChArUco 板（手机距屏 40–80cm，整板入画）\n" +
                "2. 点「自动采集关键帧并标定（推荐）」：自动开相机→采集约 10 秒→自动筛出最多 72 张好帧→自动标定并保存\n" +
                "3. 全程看下方日志或手机 logcat（标签 XunjingCharuco / 日志诊断 CHARUCO）；采集时缓慢偏航、俯仰、滚转，别只平移",
                10.5f, getColor(R.color.studio_muted), android.graphics.Typeface.DEFAULT));
        TextView introFull = MonoUi.text(this,
                "● 标定内容：单目内参 K/D + 重投影 RMS；由 ChArUco 板逐帧 PnP 相机姿态 + 手机陀螺仪估 R_cam_imu 与时间偏移 td（手眼旋转 QC）。\n" +
                "● 不估：相机-IMU 平移 t（单目不可观，t=[0,0,0] 占位并标 translation_estimated=false）；不恢复米制尺度；不是 SLAM/VIO 精度标定。\n" +
                "● 拍摄：电脑全屏显示 screen_patterns/charuco_screen_14x8_2560x1440.png（14×8，25/18.75mm，DICT_4X4_100，旧版布局）；手机距屏 40–80cm，整板在画面内；缓慢做左右偏航、俯仰、滚转，覆盖≥2轴，不要只平移。\n" +
                "● v30 自动流程：点「自动采集关键帧并标定」后自动开预览+采集约10s/最多72帧（约7fps）；随后逐帧缩略图检测（≤800px）：要求角点≥27%、marker≥6（2D-only检测不返回marker计数时只看角点/几何）、整板在画面内、清晰度Laplacian方差≥60；按几何差异选多样帧，再用清晰好帧补足到最多72张以保留手眼所需的密集时间对（≥30对），不足才用 blur/近好帧兜底；只把入选帧送内参标定。不伪造/不插帧；0 可用帧会快速失败并明确提示（不再卡住）。\n" +
                "● 标定阶段/每帧筛选/内参/手眼/心跳（每5s）/超时（120s解除UI锁定）全部写 Logcat（adb logcat -s XunjingCharuco）和 App 日志诊断 CHARUCO；页面下方显示同样日志。\n" +
                "● verified=true 仅当 RMS≤1.0px 且≥10帧、手眼 QC 全过、相机时基 REALTIME。失败会写 _unverified 档案（只保留 K/D，不写 R，避免被档案库当完整标定）。",
                10.5f, getColor(R.color.studio_muted), android.graphics.Typeface.DEFAULT);
        intro.addView(UiFlow.collapsible(this, "说明与边界（标定内容 / 不估项 / 通过条件）", introFull, false));
        MonoUi.addTop(this, root, intro, 10);

        LinearLayout boardCard = MonoUi.card(this); boardCard.setOrientation(LinearLayout.VERTICAL);
        boardCard.addView(MonoUi.bold(this, "标定板", 13, getColor(R.color.studio_teal)));
        boardText = MonoUi.mono(this, "", 10.5f, getColor(R.color.studio_text));
        boardCard.addView(boardText);
        btnBoard = MonoUi.small(this, "切换板型（屏幕14×8 / A3 10×7）");
        btnBoard.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (capturing || busy) { toast("采集中/标定中，不能切换板型"); return; }
            boardIndex = (boardIndex + 1) % CharucoNative.BOARDS.length;
            CharucoNative.BoardSpec b = CharucoNative.BOARDS[boardIndex];
            board = toEngineBoard(b);
            refreshUi();
        }});
        MonoUi.addTop(this, boardCard, btnBoard, 6);
        MonoUi.addTop(this, root, boardCard, 10);

        // -------- live camera card --------
        LinearLayout live = MonoUi.card(this); live.setOrientation(LinearLayout.VERTICAL);
        live.addView(MonoUi.bold(this, "实时相机 + IMU 采集", 13, getColor(R.color.studio_teal)));
        cameraStatus = MonoUi.text(this, "相机未开启", 10.5f, getColor(R.color.studio_muted), android.graphics.Typeface.DEFAULT);
        live.addView(cameraStatus);
        textureView = new TextureView(this);
        LinearLayout.LayoutParams tvlp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, MonoUi.dp(this, 300));
        tvlp.topMargin = MonoUi.dp(this, 7);
        textureView.setLayoutParams(tvlp);
        textureView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture surface, int width, int height) {
                textureReady = true;
                if (wantPreview) startPreviewFlow();
            }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture surface, int width, int height) {}
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture surface) { textureReady = false; return true; }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture surface) {}
        });
        live.addView(textureView);
        captureStatus = MonoUi.mono(this, "0 帧 · IMU 未记录", 10, getColor(R.color.studio_muted));
        live.addView(captureStatus);
        btnAuto = MonoUi.pill(this, "自动采集关键帧并标定（推荐）", true);
        btnAuto.setContentDescription("charuco_auto_run");
        btnAuto.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onAutoButton(); } });
        MonoUi.addTop(this, live, btnAuto, 8);
        LinearLayout row1 = new LinearLayout(this); row1.setOrientation(LinearLayout.HORIZONTAL);
        btnPreview = MonoUi.pill(this, "开启相机预览", false);
        btnPreview.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startPreviewFlow(); } });
        btnCapture = MonoUi.pill(this, "手动采集（IMU+帧）", false);
        btnCapture.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onCaptureButton(); } });
        LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        LinearLayout.LayoutParams lp2 = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.25f);
        lp1.rightMargin = MonoUi.dp(this, 6); lp2.leftMargin = MonoUi.dp(this, 6);
        row1.addView(btnPreview, lp1); row1.addView(btnCapture, lp2);
        MonoUi.addTop(this, live, row1, 8);
        btnPermission = MonoUi.small(this, "授予相机权限 / 重试");
        btnPermission.setVisibility(View.GONE);
        btnPermission.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) { startPreviewFlow(); }
            else requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
        }});
        MonoUi.addTop(this, live, btnPermission, 6);
        MonoUi.addTop(this, root, live, 10);

        // -------- offline demo card --------
        LinearLayout demoCard = MonoUi.card(this); demoCard.setOrientation(LinearLayout.VERTICAL);
        demoCard.addView(MonoUi.bold(this, "离线 / 演示模式（AVD 可验）", 13, getColor(R.color.studio_teal)));
        guideText = MonoUi.mono(this, "", 10, getColor(R.color.studio_muted));
        demoCard.addView(guideText);
        btnDemo = MonoUi.pill(this, "读取 charuco_demo 并标定", true);
        btnDemo.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runDemo(); } });
        MonoUi.addTop(this, demoCard, btnDemo, 8);
        MonoUi.addTop(this, root, demoCard, 10);

        // -------- result card --------
        LinearLayout res = MonoUi.card(this); res.setOrientation(LinearLayout.VERTICAL);
        resultCardView = res;
        res.addView(MonoUi.bold(this, "标定结果 / 证据", 13, getColor(R.color.studio_teal)));
        resultText = MonoUi.mono(this, "尚未运行", 9.5f, getColor(R.color.studio_text));
        resultText.setTextIsSelectable(true);
        res.addView(resultText);
        logText = MonoUi.mono(this, "", 8.5f, getColor(R.color.studio_dim));
        MonoUi.addTop(this, res, logText, 7);
        MonoUi.addTop(this, root, res, 10);

        setContentView(scroll);
        applyInsetPadding();
    }

    private void applyInsetPadding() {
        try {
            scroll.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
                @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets insets) {
                    int top = insets.getSystemWindowInsetTop();
                    int bottom = insets.getSystemWindowInsetBottom();
                    v.setPadding(0, top, 0, bottom);
                    return insets;
                }
            });
        } catch (Throwable ignored) {}
    }

    private static CharucoCalibEngine.BoardSpec toEngineBoard(CharucoNative.BoardSpec b) {
        CharucoCalibEngine.BoardSpec s = new CharucoCalibEngine.BoardSpec();
        s.id = b.id; s.label = b.label; s.sx = b.sx; s.sy = b.sy;
        s.squareM = b.squareM; s.markerM = b.markerM; s.dictionary = b.dictionary; s.legacy = b.legacy;
        return s;
    }

    private void refreshUi() {
        boardText.setText("当前板型：" + board.label + "\n"
                + String.format(Locale.US, "%d×%d 格 · square %.3f mm / marker %.3f mm · %s · legacy=%s",
                board.sx, board.sy, board.squareM * 1000f, board.markerM * 1000f, board.dictionary, board.legacy)
                + "\n屏幕图案：D:\\视觉仓储\\xunjing\\calibration\\screen_patterns\\charuco_screen_14x8_2560x1440.png\n"
                + "屏幕物理方格假设 25mm；显示器缩放/像素密度不同或反光会影响精度；最稳仍是 A3 哑光板实测。");
        guideText.setText("目录（需 adb push）：\n" + new File(externalRoot, "charuco_demo").getAbsolutePath()
                + "\n内容：meta.json + frames/*.jpg + imu.csv（ImuCapture 格式）；\n"
                + "离线 Demo 使用 camera_id=1（AVD 后摄 id；profile 带 demo=true / source=demo），用于验证自动读取；真机请用实时采集生成自己的档案。\n"
                + "也可直接点上面「开始采集」用真实相机录制。");
        if (cameraStatus != null && cameraId.isEmpty()) cameraStatus.setText("相机未开启 · 点「开启相机预览」；首次会请求 CAMERA 权限");
        updateButtons();
    }

    private void updateButtons() {
        if (btnCapture != null) btnCapture.setText(capturing ? "停止并标定" : "手动采集（IMU+帧）");
        if (btnAuto != null) {
            btnAuto.setEnabled(!capturing && !busy);
            btnAuto.setText(busy ? "标定运行中…" : (capturing ? "采集中…" : "自动采集关键帧并标定（推荐）"));
        }
        if (btnPreview != null) btnPreview.setEnabled(!capturing && !busy);
        if (btnDemo != null) btnDemo.setEnabled(!capturing && !busy);
        if (btnBoard != null) btnBoard.setEnabled(!capturing && !busy);
        if (btnBack != null) btnBack.setEnabled(!busy);
    }

    private void log(String s) {
        Log.i(TAG, s);
        try { AppLog.event("CHARUCO", s); } catch (Throwable ignored) {}
        final String msg = s;
        try {
            runOnUiThread(new Runnable() { @Override public void run() { appendLogUi(msg); } });
        } catch (Throwable t) { appendLogUi(msg); }
    }

    private void appendLogUi(String s) {
        if (logText == null) return;
        String cur = logText.getText().toString();
        if (cur.length() > 14000) cur = cur.substring(cur.length() - 10000);
        logText.setText(cur + (cur.isEmpty() ? "" : "\n") + s);
    }

    private void toast(String s) {
        try { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); } catch (Throwable ignored) {}
    }

    // ------------------------------------------------------------------ permissions
    @Override public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != REQ_CAMERA) return;
        boolean ok = grantResults != null && grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
        if (ok) {
            cameraStatus.setText("相机权限已授予");
            btnPermission.setVisibility(View.GONE);
            log("CALIB_PERMISSION granted autoPending=" + autoRunRequested);
            if (autoRunRequested) startPreviewFlow();
        }
        else {
            cameraStatus.setText("缺少 CAMERA 权限：实时采集不可用；仍可用离线 Demo。");
            btnPermission.setVisibility(View.VISIBLE);
            autoRunRequested = false;
            log("CALIB_PERMISSION denied");
        }
    }

    // ------------------------------------------------------------------ Camera2 preview/capture
    private void startPreviewFlow() {
        if (busy || capturing) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            btnPermission.setVisibility(View.VISIBLE);
            log("CALIB_PERMISSION request autoPending=" + autoRunRequested);
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return;
        }
        wantPreview = true;
        if (cameraDevice != null) {
            cameraStatus.setText("相机预览已开启");
            if (autoRunRequested && captureSession != null && jpegReader != null && !busy) {
                autoRunRequested = false; autoCaptureMode = true;
                log("CALIB_AUTO preview_already_ready -> begin capture");
                beginCapture(true);
            } else if (autoRunRequested) {
                cameraStatus.setText("等待预览会话就绪，随后自动开始采集…");
            }
            return;
        }
        if (!textureReady) { cameraStatus.setText("等待预览控件就绪…"); return; }
        if (opening) return;
        opening = true;
        cameraStatus.setText("正在枚举相机并选择后置主摄…");
        new Thread(new Runnable() { @Override public void run() {
            CameraCatalog.Catalog cat = CameraCatalog.enumerate(getApplicationContext());
            CameraCatalog.Entry chosen = null;
            for (CameraCatalog.Entry e : cat.usable) if (e.candidate.recommended) { chosen = e; break; }
            if (chosen == null && !cat.usable.isEmpty()) chosen = cat.usable.get(0);
            final CameraCatalog.Entry fc = chosen;
            final String err = chosen == null ? ("没有可用 Camera2 相机" + (cat.errors.isEmpty() ? "" : "：" + cat.errors.get(0))) : "";
            runOnUiThread(new Runnable() { @Override public void run() {
                opening = false;
                if (fc == null) { cameraStatus.setText(err); autoRunRequested = false; log("CALIB_AUTO fail no_camera " + err); return; }
                catalogEntry = fc; cameraId = fc.cameraId; timestampSource = fc.timestampSource;
                captureSize = chooseJpegSize(fc.jpegSizes);
                previewSize = fc.previewSize != null ? fc.previewSize : new Size(1280, 720);
                if (previewSize.getWidth() > 1920) previewSize = new Size(1280, 720);
                try { openCameraNow(); } catch (Throwable t) { cameraStatus.setText("打开相机失败: " + t); }
            }});
        }}).start();
    }

    private static Size chooseJpegSize(Size[] sizes) {
        if (sizes == null || sizes.length == 0) return new Size(1280, 720);
        Size best = null; double bestCost = 1e18;
        for (Size s : sizes) {
            if (s == null || s.getWidth() <= 0 || s.getHeight() <= 0) continue;
            double mp = s.getWidth() * (double) s.getHeight() / 1e6;
            // v24: STRONGLY prefer 4:3 JPEG so the resulting profile image_size
            // matches StreamActivity's live 640x480 (4:3) check.  A 16:9 still
            // would make the profile unusable for auto-apply even with camera_id 1.
            double aspectErr = Math.abs(s.getWidth() / (double) s.getHeight() - 4.0 / 3.0);
            double cost = Math.abs(mp - 1.8) + (aspectErr > 0.025 ? 100.0 : 0.0)
                    + (mp > 2.9 ? 30 : 0) + (mp < 0.25 ? 10 : 0);
            if (cost < bestCost) { bestCost = cost; best = s; }
        }
        return best == null ? new Size(1280, 720) : best;
    }

    @SuppressLint("MissingPermission")
    private void openCameraNow() {
        if (cameraManager == null || cameraId.isEmpty()) return;
        cameraStatus.setText("正在打开相机 " + cameraId + " …（时基 source=" + timestampSource + "）");
        try {
            cameraManager.openCamera(cameraId, new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice camera) {
                    cameraDevice = camera;
                    cameraHandler.post(new Runnable() { @Override public void run() { createPreviewSession(); } });
                }
                @Override public void onDisconnected(CameraDevice camera) {
                    runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("相机已断开"); } });
                    closeCamera();
                }
                @Override public void onError(CameraDevice camera, int error) {
                    runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("相机错误 code=" + error); } });
                    closeCamera();
                }
            }, cameraHandler);
        } catch (CameraAccessException e) {
            cameraStatus.setText("打开相机被拒: " + e);
        } catch (Throwable t) {
            cameraStatus.setText("打开相机异常: " + t);
        }
    }

    private void createPreviewSession() {
        try {
            if (cameraDevice == null || textureView == null || textureView.getSurfaceTexture() == null) return;
            if (previewSurface != null) { try { previewSurface.release(); } catch (Throwable ignored) {} }
            SurfaceTexture st = textureView.getSurfaceTexture();
            st.setDefaultBufferSize(previewSize.getWidth(), previewSize.getHeight());
            previewSurface = new Surface(st);
            if (jpegReader != null) { try { jpegReader.close(); } catch (Throwable ignored) {} }
            jpegReader = ImageReader.newInstance(captureSize.getWidth(), captureSize.getHeight(), android.graphics.ImageFormat.JPEG, 4);
            jpegReader.setOnImageAvailableListener(new ImageReader.OnImageAvailableListener() {
                @Override public void onImageAvailable(ImageReader reader) { onJpegAvailable(reader); }
            }, cameraHandler);
            List<Surface> surfaces = Arrays.asList(previewSurface, jpegReader.getSurface());
            cameraDevice.createCaptureSession(surfaces, new CameraCaptureSession.StateCallback() {
                @Override public void onConfigured(CameraCaptureSession session) {
                    captureSession = session;
                    try {
                        CaptureRequest.Builder pv = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                        pv.addTarget(previewSurface);
                        pv.set(CaptureRequest.CONTROL_MODE, CameraCharacteristics.CONTROL_MODE_AUTO);
                        session.setRepeatingRequest(pv.build(), null, cameraHandler);
                        jpegRequest = cameraDevice.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
                        jpegRequest.addTarget(jpegReader.getSurface());
                        jpegRequest.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
                        jpegRequest.set(CaptureRequest.CONTROL_MODE, CameraCharacteristics.CONTROL_MODE_AUTO);
                        runOnUiThread(new Runnable() { @Override public void run() {
                            cameraStatus.setText("预览中 · camera " + cameraId + " · " + previewSize.getWidth() + "×" + previewSize.getHeight()
                                    + " · JPEG " + captureSize.getWidth() + "×" + captureSize.getHeight()
                                    + " · timestamp_source=" + timestampSource + (timestampSource == 1 ? " REALTIME" : " (非REALTIME→手眼QC不过)"));
                            btnPermission.setVisibility(View.GONE);
                            log("CALIB_PREVIEW_READY camera=" + cameraId + " jpeg=" + captureSize.getWidth() + "x" + captureSize.getHeight()
                                    + " preview=" + previewSize.getWidth() + "x" + previewSize.getHeight()
                                    + " timestamp_source=" + timestampSource + " autoPending=" + autoRunRequested);
                            if (autoRunRequested && !busy && !capturing) {
                                autoRunRequested = false; autoCaptureMode = true;
                                log("CALIB_AUTO preview_ready -> begin capture");
                                beginCapture(true);
                            }
                        }});
                    } catch (Throwable t) {
                        runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("预览请求失败: " + t); } });
                    }
                }
                @Override public void onConfigureFailed(CameraCaptureSession session) {
                    autoRunRequested = false;
                    runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("预览会话配置失败"); log("CALIB_AUTO fail preview_configure_failed"); } });
                }
            }, cameraHandler);
        } catch (Throwable t) {
            runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("创建预览会话失败: " + t); } });
        }
    }

    private final Runnable captureTick = new Runnable() {
        @Override public void run() {
            if (!capturing || captureSession == null || jpegRequest == null) return;
            if (autoCaptureMode && !autoStopping
                    && SystemClock.elapsedRealtime() - autoCaptureStartMs >= AUTO_CAPTURE_MS) {
                autoStopping = true;
                log("CALIB_AUTO time_limit elapsedMs=" + (SystemClock.elapsedRealtime() - autoCaptureStartMs)
                        + " frames=" + frameRels.size() + " -> auto stop + screen + calibrate");
                runOnUiThread(new Runnable() { @Override public void run() {
                    if (capturing && autoCaptureMode) stopCapture(true);
                }});
                return;
            }
            try {
                captureSession.capture(jpegRequest.build(), null, cameraHandler);
                captureRequests++;
            } catch (Throwable t) {
                log("capture request failed: " + t);
            }
            cameraHandler.postDelayed(this, CAPTURE_INTERVAL_MS);
        }
    };

    private void onJpegAvailable(ImageReader reader) {
        Image img = null;
        try {
            img = reader.acquireLatestImage();
            if (img == null) return;
            long ts = img.getTimestamp();
            if (ts <= 0) ts = SystemClock.elapsedRealtimeNanos();
            ByteBuffer buf = img.getPlanes()[0].getBuffer();
            byte[] data = new byte[buf.remaining()];
            buf.get(data);
            final int idx = frameRels.size();
            final String rel = "frames/frame_" + String.format(Locale.US, "%03d", idx) + ".jpg";
            File f = new File(sessionDir, rel);
            if (f.getParentFile() != null) f.getParentFile().mkdirs();
            try (FileOutputStream o = new FileOutputStream(f)) { o.write(data); o.flush(); }
            frameRels.add(rel);
            frameTs.add(ts);
            if (firstCaptureNs == 0) firstCaptureNs = ts;
            lastCaptureNs = ts;
            final int n = frameRels.size();
            runOnUiThread(new Runnable() { @Override public void run() {
                if (capturing) {
                    if (autoCaptureMode && autoCaptureStartMs > 0) {
                        long el = SystemClock.elapsedRealtime() - autoCaptureStartMs;
                        captureStatus.setText("自动采集中：已 " + n + " 帧 / " + String.format(Locale.US, "%.1f", el / 1000.0) + "s（约10s）· 请缓慢旋转手机（偏航/俯仰/滚转）· 之后自动筛关键帧 · IMU gyro=" + imu.gyroCount + " accel=" + imu.accelCount);
                    } else {
                        captureStatus.setText(n + " 帧 · 已采集 " + String.format(Locale.US, "%.1f", (lastCaptureNs - firstCaptureNs) / 1e9) + "s · IMU gyro=" + imu.gyroCount + " accel=" + imu.accelCount);
                    }
                }
            }});
            log("CALIB_CAPTURE frame=" + n + " bytes=" + data.length + " auto=" + autoCaptureMode
                    + " t_ms=" + (autoCaptureMode && autoCaptureStartMs > 0 ? SystemClock.elapsedRealtime() - autoCaptureStartMs : 0));
            final int maxFrames = autoCaptureMode ? AUTO_CAPTURE_MAX : MAX_FRAMES;
            if (n >= maxFrames) {
                if (autoCaptureMode) autoStopping = true;
                log("CALIB_CAPTURE limit reached n=" + n + " max=" + maxFrames + " auto=" + autoCaptureMode + " -> stop + calibrate");
                cameraHandler.post(new Runnable() { @Override public void run() { runOnUiThread(new Runnable() { @Override public void run() { stopCapture(true); } }); } });
            }
        } catch (Throwable t) {
            Log.w(TAG, "onJpegAvailable: " + t);
        } finally {
            if (img != null) try { img.close(); } catch (Throwable ignored) {}
        }
    }

    private void onCaptureButton() {
        if (busy) return;
        if (capturing) { stopCapture(true); } else { beginCapture(); }
    }

    /** v30 primary flow: auto camera/preview -> auto capture ~10s -> screen keyframes -> calibrate -> finish. */
    private void onAutoButton() {
        if (busy) { toast("标定运行中，请稍候…"); return; }
        if (capturing) { toast("正在采集中…"); return; }
        log("CALIB_AUTO button pressed");
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            autoRunRequested = true;
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return;
        }
        if (cameraDevice != null && captureSession != null && jpegReader != null) {
            autoCaptureMode = true;
            beginCapture(true);
            return;
        }
        autoRunRequested = true;
        startPreviewFlow();
    }

    private void beginCapture() {
        beginCapture(false);
    }

    private void beginCapture(boolean auto) {
        if (captureSession == null || cameraDevice == null || jpegReader == null) { toast("请先点「开启相机预览」，等预览出现再采集"); return; }
        autoCaptureMode = auto;
        autoStopping = false;
        if (imu == null || !imu.hasGyro()) {
            cameraStatus.setText("未检测到陀螺仪：无法估计相机-IMU 旋转（仍可离线 Demo 验证内参流程）");
            // allow capture for intrinsics only; hand-eye QC will fail -> unverified
        }
        try {
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            sessionDir = new File(new File(externalRoot, "charuco_sessions"), "session_" + stamp);
            if (!sessionDir.exists()) sessionDir.mkdirs();
            frameRels.clear(); frameTs.clear(); firstCaptureNs = 0; lastCaptureNs = 0; captureRequests = 0;
            File csv = imu != null ? imu.startCsv(sessionDir) : null;
            capturing = true;
            autoCaptureStartMs = SystemClock.elapsedRealtime();
            captureStatus.setText(auto
                    ? "自动采集中（约 10 秒）：缓慢做偏航/俯仰/滚转，保持整板在画面内… IMU CSV=" + (csv == null ? "none" : csv.getName())
                    : "采集中：缓慢转动手机（≥2轴），保持整板在画面内… IMU CSV=" + (csv == null ? "none" : csv.getName()));
            updateButtons();
            cameraHandler.post(captureTick);
            log((auto ? "CALIB_AUTO capture_start" : "CALIB_MANUAL capture_start")
                    + " dir=" + sessionDir.getAbsolutePath() + " imuCsv=" + (csv == null ? "none" : csv.getName())
                    + " auto=" + auto + " intervalMs=" + CAPTURE_INTERVAL_MS
                    + " maxFrames=" + (auto ? AUTO_CAPTURE_MAX : MAX_FRAMES)
                    + (auto ? " timeMs=" + AUTO_CAPTURE_MS : ""));
            log("LIVE_CAPTURE_START dir=" + sessionDir.getAbsolutePath() + " imuCsv=" + (csv == null ? "none" : csv.getName()));
        } catch (Throwable t) {
            capturing = false;
            autoCaptureMode = false;
            autoStopping = false;
            autoRunRequested = false;
            toast("启动采集失败: " + t);
            log("CALIB_CAPTURE start_failed: " + t);
            updateButtons();
        }
    }

    private void stopCapture(boolean calibrate) {
        if (!capturing) return;
        final boolean wasAuto = autoCaptureMode;
        final long authElapsed = autoCaptureStartMs > 0 ? SystemClock.elapsedRealtime() - autoCaptureStartMs : 0;
        capturing = false;
        autoCaptureMode = false;
        autoStopping = false;
        autoCaptureStartMs = 0;
        if (cameraHandler != null) cameraHandler.removeCallbacks(captureTick);
        File imuFile = null;
        try { if (imu != null && imu.isRecording()) imuFile = imu.stopCsv(); } catch (Throwable t) { log("stopCsv: " + t); }
        try {
            if (sessionDir != null && !frameRels.isEmpty()) {
                JSONObject meta = new JSONObject();
                meta.put("schema", "xunjing.charuco_session.v1");
                meta.put("demo", false);
                meta.put("created_at", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).format(new Date()));
                meta.put("board", new JSONObject().put("squares_x", board.sx).put("squares_y", board.sy)
                        .put("square_length_m", board.squareM).put("marker_length_m", board.markerM)
                        .put("dictionary", board.dictionary).put("legacy_pattern", board.legacy));
                meta.put("camera", new JSONObject().put("id", cameraId).put("width", captureSize.getWidth()).put("height", captureSize.getHeight())
                        .put("preview_width", previewSize.getWidth()).put("preview_height", previewSize.getHeight())
                        .put("timestamp_source", timestampSource).put("facing", "back/recommended")
                        .put("capture_requests", captureRequests));
                meta.put("imu_csv", imuFile == null ? "imu.csv" : imuFile.getName());
                meta.put("imu_rows", imu != null ? imu.getCsvRows() : 0);
                meta.put("imu_first_timestamp_ns", imu != null ? imu.getCsvFirstTimestampNs() : 0);
                meta.put("imu_last_timestamp_ns", imu != null ? imu.getCsvLastTimestampNs() : 0);
                JSONArray fa = new JSONArray();
                for (int i = 0; i < frameRels.size(); i++) fa.put(new JSONObject().put("file", frameRels.get(i)).put("timestamp_ns", frameTs.get(i)));
                meta.put("frames", fa);
                meta.put("note", "Camera2 JPEG Image.getTimestamp() (SENSOR_TIMESTAMP domain) + ImuCapture SensorEvent.timestamp; both ns same monotonic clock; timestamp_source from CameraCharacteristics; no truth/GT used.");
                CharucoCalibEngine.writeText(new File(sessionDir, "meta.json"), meta.toString(2));
                log("LIVE_CAPTURE_STOP frames=" + frameRels.size() + " imuRows=" + (imu != null ? imu.getCsvRows() : 0) + " imuCsv=" + (imuFile == null ? "none" : imuFile.getName()));
            }
        } catch (Throwable t) { log("write session meta failed: " + t); }
        log("CALIB_CAPTURE_STOP frames=" + frameRels.size() + " imuRows=" + (imu != null ? imu.getCsvRows() : 0)
                + " auto=" + wasAuto + " elapsedMs=" + authElapsed + " calibrate=" + calibrate);
        captureStatus.setText("已停止：本次 " + frameRels.size() + " 帧；"
                + (calibrate ? (wasAuto ? "自动筛关键帧→标定…" : "自动筛关键帧→标定…") : "未运行标定"));
        updateButtons();
        if (calibrate) {
            if (sessionDir != null && frameRels.size() >= 3) {
                if (wasAuto) log("CALIB_AUTO capture_done frames=" + frameRels.size() + " -> screening");
                runSession(sessionDir, true);
            }
            else { resultText.setText("帧数不足（" + frameRels.size() + "）；至少3帧才可标定，建议≥30帧并充分旋转。"); }
        }
    }

    private void closeCamera() {
        try { if (captureSession != null) captureSession.close(); } catch (Throwable ignored) {}
        captureSession = null; jpegRequest = null;
        try { if (cameraDevice != null) cameraDevice.close(); } catch (Throwable ignored) {}
        cameraDevice = null;
        try { if (jpegReader != null) jpegReader.close(); } catch (Throwable ignored) {}
        jpegReader = null;
        try { if (previewSurface != null) previewSurface.release(); } catch (Throwable ignored) {}
        previewSurface = null;
    }

    // ------------------------------------------------------------------ demo + estimator
    private void runDemo() {
        File demo = new File(externalRoot, "charuco_demo");
        if (!demo.isDirectory()) {
            resultText.setText("未找到离线 Demo：\n" + demo.getAbsolutePath() + "\n请先 adb push charuco_demo 到该目录（meta.json + frames/ + imu.csv），或点上面「开始采集」实时采集。");
            guideText.setText("目录（需 adb push）：\n" + demo.getAbsolutePath() + "\n当前不存在。");
            log("CALIB_DEMO missing dir=" + demo.getAbsolutePath());
            return;
        }
        log("CALIB_DEMO start dir=" + demo.getAbsolutePath() + " autoSelect=true");
        runSession(demo, true);
    }

    private void setStage(String stage, String uiText) {
        calibStage = stage;
        calibStageStartMs = System.currentTimeMillis();
        try {
            runOnUiThread(new Runnable() { @Override public void run() {
                if (headStatus != null) headStatus.setText(uiText);
            }});
        } catch (Throwable ignored) {}
    }

    private void startCalibWatchdog(final int token, final long t0) {
        stopCalibWatchdog();
        watchdogRunnable = new Runnable() { @Override public void run() {
            if (!busy || token != runToken) return;
            long total = System.currentTimeMillis() - t0;
            long stageMs = calibStageStartMs > 0 ? System.currentTimeMillis() - calibStageStartMs : 0;
            log(String.format(Locale.US, "CALIB_WAIT stage=%s stageMs=%d totalMs=%d", calibStage, stageMs, total));
            if (total >= CALIB_WATCHDOG_MS) {
                log("CALIB_WATCHDOG timeout stage=" + calibStage + " totalMs=" + total
                        + " -> unblock UI; late background result will be ignored");
                runToken++;
                busy = false;
                autoRunRequested = false;
                updateButtons();
                if (headStatus != null) headStatus.setText("标定超时");
                if (captureStatus != null) captureStatus.setText("标定超时（" + (CALIB_WATCHDOG_MS / 1000) + "s）");
                if (resultText != null) resultText.setText("标定超时（" + (CALIB_WATCHDOG_MS / 1000) + "s，stage=" + calibStage
                        + "）。已解除 UI 锁定，可返回重试；请确认光线/板型/整板入画，或关闭其它占 CPU 的应用。\n"
                        + "完整日志：手机 logcat 标签 XunjingCharuco（或 App 日志诊断 CHARUCO）。");
                watchdogRunnable = null;
                return;
            }
            ui.postDelayed(this, CALIB_HEARTBEAT_MS);
        }};
        ui.postDelayed(watchdogRunnable, CALIB_HEARTBEAT_MS);
    }

    private void stopCalibWatchdog() {
        try { if (watchdogRunnable != null) ui.removeCallbacks(watchdogRunnable); } catch (Throwable ignored) {}
        watchdogRunnable = null;
    }

    private void writeLastResult(File dir, CharucoCalibEngine.Result fr, JSONObject selection) {
        try {
            File lr = new File(dir, "last_result.json");
            JSONObject o = new JSONObject();
            o.put("status", fr.status); o.put("verified", fr.verified); o.put("message", fr.message);
            o.put("qc", fr.qc); o.put("profile_file", fr.profileFile == null ? "" : fr.profileFile.getAbsolutePath());
            o.put("store_state", fr.storeState);
            if (selection != null) o.put("selection", selection);
            CharucoCalibEngine.writeText(lr, o.toString(2));
        } catch (Throwable t) { log("CALIB last_result write failed: " + t); }
    }

    /** v30: optional keyframe screening (up to 36 diverse good frames) before the unchanged calibration math. */
    private void runSession(final File dir, final boolean autoSelect) {
        if (busy) { toast("已有标定任务在运行"); log("CALIB_PIPELINE busy_skip session=" + dir.getName()); return; }
        busy = true;
        autoRunRequested = false;
        final int token = ++runToken;
        final long t0 = System.currentTimeMillis();
        calibStage = autoSelect ? "load" : "load";
        calibStageStartMs = t0;
        updateButtons();
        headStatus.setText(autoSelect ? "读取会话，准备自动筛关键帧…" : "读取会话…");
        resultText.setText("读取 " + dir.getName() + " …");
        captureStatus.setText(autoSelect ? "准备自动筛关键帧…" : "");
        startCalibWatchdog(token, t0);
        log("CALIB_PIPELINE start session=" + dir.getName() + " autoSelect=" + autoSelect
                + " watchdogMs=" + CALIB_WATCHDOG_MS + " autoSelectMax=" + AUTO_SELECT_MAX);
        new Thread(new Runnable() { @Override public void run() {
            CharucoCalibEngine.Result r = null;
            JSONObject selSummary = null;
            try {
                long ts0 = System.currentTimeMillis();
                log("CALIB_STAGE load_start dir=" + dir.getAbsolutePath());
                CharucoCalibEngine.SessionData d = CharucoCalibEngine.loadSession(dir);
                log(String.format(Locale.US, "CALIB_STAGE load_done frames=%d imuRows=%d demo=%s ms=%d",
                        d.frames.size(), d.imu.rows, d.demo, System.currentTimeMillis() - ts0));
                if (autoSelect) {
                    setStage("screen", "自动筛关键帧…");
                    log("CALIB_STAGE screen_start frames=" + d.frames.size() + " maxSelect=" + AUTO_SELECT_MAX
                            + " thumbMax=" + CharucoKeyframeSelector.THUMB_MAX_SIDE
                            + " sharpMin=" + CharucoKeyframeSelector.SHARP_MIN);
                    long tss = System.currentTimeMillis();
                    CharucoKeyframeSelector.Selection sel = CharucoKeyframeSelector.select(
                            getApplicationContext(), dir, d, AUTO_SELECT_MAX, new CharucoKeyframeSelector.Listener() {
                                @Override public void onFrame(int scanned, int total, CharucoKeyframeSelector.Metrics m) {
                                    log(String.format(Locale.US,
                                            "CALIB_SCREEN i=%d/%d corners=%d markers=%d sharp=%.0f center=(%.2f,%.2f) size=%.2f usable=%s near=%s reject=%s",
                                            scanned, total, m.corners, m.markers, m.sharp, m.cx, m.cy, m.size,
                                            m.usable, m.near, m.reject.isEmpty() ? "-" : m.reject));
                                }
                                @Override public void onProgress(final int scanned, final int total, final int usable) {
                                    if (scanned == total || scanned % 5 == 0) {
                                        final String s = "自动筛关键帧 " + scanned + "/" + total + "（可用 " + usable + "）";
                                        try { ui.post(new Runnable() { @Override public void run() {
                                            if (token == runToken && busy) {
                                                if (headStatus != null) headStatus.setText(s);
                                                if (captureStatus != null) captureStatus.setText("筛帧 " + scanned + "/" + total + " · 可用 " + usable);
                                            }
                                        }}); } catch (Throwable ignored) {}
                                    }
                                }
                            });
                    log("CALIB_STAGE screen_done " + sel.summary + " ms=" + (System.currentTimeMillis() - tss));
                    try {
                        JSONArray sf = sel.json.optJSONArray("selected_files");
                        log("CALIB_SELECT selected=" + sel.indices.size() + " files=" + (sf == null ? "[]" : sf.toString()));
                    } catch (Throwable ignored) {}
                    selSummary = new JSONObject();
                    selSummary.put("scanned", d.frames.size());
                    selSummary.put("usable", sel.usable);
                    selSummary.put("near", sel.near);
                    selSummary.put("selected", sel.indices.size());
                    selSummary.put("good_selected", sel.goodSelected);
                    selSummary.put("summary", sel.summary);
                    selSummary.put("selected_files", sel.json.optJSONArray("selected_files"));
                    if (sel.indices.size() < 3) {
                        r = new CharucoCalibEngine.Result();
                        r.ok = false; r.verified = false; r.status = "no_board_frames";
                        r.message = "自动筛帧未找到足够可用的 ChArUco 关键帧（扫描 " + d.frames.size()
                                + " 帧；整板可用 " + sel.usable + "；近好 " + sel.near + "；入选 " + sel.indices.size()
                                + "）。请确认电脑全屏显示 14×8 标定板、手机距屏 40–80cm、整板入画、屏幕够亮、对焦清晰；"
                                + "可重试自动采集，或手动采集后再点停止。";
                        log("CALIB_PIPELINE early_fail status=no_board_frames usable=" + sel.usable + " near=" + sel.near + " selected=" + sel.indices.size());
                    } else {
                        List<CharucoCalibEngine.FrameEntry> chosen = new ArrayList<>();
                        for (Integer idx : sel.indices) if (idx >= 0 && idx < d.frames.size()) chosen.add(d.frames.get(idx));
                        d.frames = chosen;
                        log("CALIB_SELECT applied frames=" + d.frames.size() + " (screen result written: auto_selection.json)");
                    }
                }
                if (r == null) {
                    setStage("calibrate", "内参+手眼标定中…（关键帧 " + d.frames.size() + "）");
                    log("CALIB_STAGE calibrate_start frames=" + d.frames.size());
                    long tc = System.currentTimeMillis();
                    r = CharucoCalibEngine.run(getApplicationContext(), d, true);
                    log(String.format(Locale.US, "CALIB_STAGE calibrate_return status=%s ok=%s verified=%s used=%d ms=%d",
                            r.status, r.ok, r.verified, r.qc == null ? 0 : r.qc.optInt("n_used", 0),
                            System.currentTimeMillis() - tc));
                }
            } catch (Throwable t) {
                r = new CharucoCalibEngine.Result();
                r.status = "error"; r.message = "读取/标定异常: " + t;
                Log.e(TAG, "CALIB_PIPELINE exception", t);
                log("CALIB_PIPELINE exception " + t);
            }
            final CharucoCalibEngine.Result fr = r;
            final JSONObject fs = selSummary;
            writeLastResult(dir, fr, fs);
            runOnUiThread(new Runnable() { @Override public void run() {
                if (token != runToken) {
                    log("CALIB_PIPELINE stale_result ignored token=" + token + " current=" + runToken + " status=" + fr.status);
                    return;
                }
                stopCalibWatchdog();
                busy = false;
                updateButtons();
                long ms = System.currentTimeMillis() - t0;
                log("CALIB_PIPELINE done status=" + fr.status + " verified=" + fr.verified + " totalMs=" + ms);
                showResult(fr);
            }});
        }}).start();
    }

    private void showResult(CharucoCalibEngine.Result r) {
        StringBuilder sb = new StringBuilder();
        headStatus.setText("标定" + (r.verified ? "通过 VERIFIED" : (r.ok ? "完成（UNVERIFIED）" : "失败")));
        if (!r.ok) {
            sb.append("✗ ").append(r.message).append("\n");
            resultText.setText(sb.toString());
            if (captureStatus != null) captureStatus.setText("标定未完成：" + r.status + "（" + (r.message.length() > 80 ? r.message.substring(0, 80) + "…" : r.message) + "）");
            log("CALIB_RESULT fail status=" + r.status + " message=" + r.message);
            log("CHARUCO " + r.status + " " + r.message);
            toast(r.message);
            scrollToResult();
            return;
        }
        JSONObject qc = r.qc;
        sb.append("状态: ").append(r.verified ? "VERIFIED ✓" : "UNVERIFIED ✗").append("   (").append(r.status).append(")\n");
        if (r.demo) sb.append("来源: 离线 Demo（合成/预录数据；camera_id 与 AVD 后摄一致以便验证自动读取；profile 带 demo=true，真机请实时采集）\n");
        sb.append("内参: RMS ").append(String.format(Locale.US, "%.3f", qc.optDouble("rms_px", 0))).append(" px · used ")
                .append(qc.optInt("n_used", 0)).append("/").append(r.calib.optInt("n_images", 0)).append(" 帧\n");
        JSONArray K = r.calib.optJSONArray("K");
        if (K != null && K.length() == 9) {
            sb.append(String.format(Locale.US, "K: [%.3f, 0, %.3f; 0, %.3f, %.3f; 0,0,1]\n", K.optDouble(0), K.optDouble(2), K.optDouble(4), K.optDouble(5)));
        }
        sb.append("D: ").append(r.calib.optJSONArray("D")).append("\n");
        JSONObject hq = qc.optJSONObject("handeye");
        if (hq != null) {
            sb.append("手眼: QC=").append(qc.optBoolean("handeye_qc_ok") ? "通过" : "未通过")
                    .append(" · pairs=").append(hq.optInt("pairs", 0))
                    .append(" · resid median/p90=").append(String.format(Locale.US, "%.2f/%.2f°", hq.optDouble("residual_median_deg", 0), hq.optDouble("residual_p90_deg", 0)))
                    .append("\n      split=").append(String.format(Locale.US, "%.2f°", hq.optDouble("split_half_R_diff_deg", 0)))
                    .append(" · td CI=").append(String.format(Locale.US, "%.1fms", hq.optDouble("td_ci_ms", 0)))
                    .append(" · td=").append(String.format(Locale.US, "%.1fms", hq.optDouble("td_ms", 0)))
                    .append(" · gyro axes=").append(hq.optInt("gyro_active_axes", 0))
                    .append(" · gyroRate=").append(String.format(Locale.US, "%.1fHz", hq.optDouble("gyro_rate_hz", 0))).append("\n");
            if (hq.has("fail")) sb.append("      fail: ").append(hq.optString("fail")).append("\n");
            JSONObject diag = r.profile.optJSONObject("handeye_diagnostic");
            if (diag != null && diag.has("euler_xyz_deg")) {
                sb.append("      R_cam_imu Euler(°): ").append(diag.optJSONArray("euler_xyz_deg")).append("\n");
            }
        }
        sb.append("时基: timestamp_source=").append(qc.optInt("timestamp_source", -1)).append(qc.optBoolean("timebase_realtime") ? " (REALTIME✓)" : " (非REALTIME✗)").append("\n");
        sb.append("平移: 未估计（t=[0,0,0] 占位；translation_estimated=false）\n");
        sb.append(r.message).append("\n");
        if (r.storeState != null && !r.storeState.isEmpty()) sb.append("CalibrationProfileStore: ").append(r.storeState).append(" — ").append(r.storeStateLabel).append("\n");
        if (r.profileFile != null) sb.append("档案: ").append(r.profileFile.getAbsolutePath()).append("\n");
        String R = r.profile.optJSONObject("extrinsics") != null ? r.profile.optJSONObject("extrinsics").optString("rotation_status", "") : "";
        sb.append("rotation_status: ").append(R).append(" · verified=").append(r.verified);
        resultText.setText(sb.toString());
        if (captureStatus != null) captureStatus.setText("标定" + (r.verified ? "通过 VERIFIED" : "完成（UNVERIFIED）") + " · RMS " + String.format(Locale.US, "%.3f", qc.optDouble("rms_px", 0)) + " px · " + qc.optInt("n_used", 0) + " 帧");
        log(String.format(Locale.US, "CALIB_RESULT ok status=%s verified=%s rms=%.3f n_used=%d/%d handeye_qc=%s pairs=%d td=%.1fms store=%s profile=%s",
                r.status, r.verified, qc.optDouble("rms_px", 0), qc.optInt("n_used", 0), r.calib.optInt("n_images", 0),
                qc.optBoolean("handeye_qc_ok"), hq == null ? 0 : hq.optInt("pairs", 0), hq == null ? 0 : hq.optDouble("td_ms", 0),
                r.storeState, r.profileFile == null ? "" : r.profileFile.getName()));
        log("CHARUCO " + r.status + " verified=" + r.verified + " rms=" + qc.optDouble("rms_px", 0) + " store=" + r.storeState + " profile=" + (r.profileFile == null ? "" : r.profileFile.getName()));
        scrollToResult();
    }

    /** v30: bring the result card into view automatically (the complete log is long). */
    private void scrollToResult() {
        try {
            if (scroll != null && resultCardView != null) {
                scroll.post(new Runnable() { @Override public void run() {
                    try { scroll.scrollTo(0, Math.max(0, resultCardView.getTop() - MonoUi.dp(CharucoCalibActivity.this, 10))); } catch (Throwable ignored) {}
                }});
            }
        } catch (Throwable ignored) {}
    }

    // ------------------------------------------------------------------ lifecycle
    @Override protected void onPause() {
        super.onPause();
        log("CALIB_PAUSE busy=" + busy + " capturing=" + capturing + " autoPending=" + autoRunRequested);
        autoRunRequested = false;
        if (capturing) stopCapture(false);
        closeCamera();
        wantPreview = false;
        if (cameraStatus != null) cameraStatus.setText("相机已释放（回到前台后点「开启相机预览」）");
    }

    @Override protected void onDestroy() {
        super.onDestroy();
        runToken++;
        stopCalibWatchdog();
        autoRunRequested = false;
        log("CALIB_DESTROY");
        try { closeCamera(); } catch (Throwable ignored) {}
        try { if (cameraThread != null) cameraThread.quitSafely(); } catch (Throwable ignored) {}
        try { if (imu != null) imu.shutdown(); } catch (Throwable ignored) {}
    }
}
