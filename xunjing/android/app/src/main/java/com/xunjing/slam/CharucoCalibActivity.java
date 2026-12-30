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

    private LinearLayout root;
    private ScrollView scroll;
    private TextView title, headStatus, boardText, cameraStatus, captureStatus, guideText, resultText, logText;
    private Button btnBack, btnBoard, btnPreview, btnCapture, btnDemo, btnPermission;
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
        log("ChArUco v24-A ready. external=" + externalRoot.getAbsolutePath());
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
                "2. 缓慢做左右偏航、俯仰、滚转，至少 30 帧（约 6–10 秒）\n" +
                "3. 点「开始标定」等待结果保存；之后采集会自动读取标定",
                10.5f, getColor(R.color.studio_muted), android.graphics.Typeface.DEFAULT));
        TextView introFull = MonoUi.text(this,
                "● 标定内容：单目内参 K/D + 重投影 RMS；由 ChArUco 板逐帧 PnP 相机姿态 + 手机陀螺仪估 R_cam_imu 与时间偏移 td（手眼旋转 QC）。\n" +
                "● 不估：相机-IMU 平移 t（单目不可观，t=[0,0,0] 占位并标 translation_estimated=false）；不恢复米制尺度；不是 SLAM/VIO 精度标定。\n" +
                "● 拍摄：电脑全屏显示 screen_patterns/charuco_screen_14x8_2560x1440.png（14×8，25/18.75mm，DICT_4X4_100，旧版布局）；手机距屏 40–80cm，整板在画面内；缓慢做左右偏航、俯仰、滚转，覆盖≥2轴，不要只平移。\n" +
                "● 采集≥30帧（自动约7fps，6–10s）；手眼需要至少30对旋转对；画面糊/反光/整板出框的帧会被丢弃。\n" +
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
        LinearLayout row1 = new LinearLayout(this); row1.setOrientation(LinearLayout.HORIZONTAL);
        btnPreview = MonoUi.pill(this, "开启相机预览", false);
        btnPreview.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startPreviewFlow(); } });
        btnCapture = MonoUi.pill(this, "开始采集（IMU+帧）", true);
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
        if (btnCapture != null) btnCapture.setText(capturing ? "停止并标定" : "开始采集（IMU+帧）");
        if (btnPreview != null) btnPreview.setEnabled(!capturing && !busy);
        if (btnDemo != null) btnDemo.setEnabled(!capturing && !busy);
        if (btnBoard != null) btnBoard.setEnabled(!capturing && !busy);
        if (btnBack != null) btnBack.setEnabled(!busy);
    }

    private void log(String s) {
        Log.i(TAG, s);
        if (logText != null) {
            String cur = logText.getText().toString();
            if (cur.length() > 3500) cur = cur.substring(cur.length() - 2500);
            logText.setText(cur + (cur.isEmpty() ? "" : "\n") + s);
        }
    }

    private void toast(String s) {
        try { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); } catch (Throwable ignored) {}
    }

    // ------------------------------------------------------------------ permissions
    @Override public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != REQ_CAMERA) return;
        boolean ok = grantResults != null && grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
        if (ok) { cameraStatus.setText("相机权限已授予；点「开启相机预览」"); btnPermission.setVisibility(View.GONE); }
        else {
            cameraStatus.setText("缺少 CAMERA 权限：实时采集不可用；仍可用离线 Demo。");
            btnPermission.setVisibility(View.VISIBLE);
        }
    }

    // ------------------------------------------------------------------ Camera2 preview/capture
    private void startPreviewFlow() {
        if (busy || capturing) return;
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            btnPermission.setVisibility(View.VISIBLE);
            requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
            return;
        }
        wantPreview = true;
        if (cameraDevice != null) { cameraStatus.setText("相机预览已开启"); return; }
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
                if (fc == null) { cameraStatus.setText(err); return; }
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
                        }});
                    } catch (Throwable t) {
                        runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("预览请求失败: " + t); } });
                    }
                }
                @Override public void onConfigureFailed(CameraCaptureSession session) {
                    runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("预览会话配置失败"); } });
                }
            }, cameraHandler);
        } catch (Throwable t) {
            runOnUiThread(new Runnable() { @Override public void run() { cameraStatus.setText("创建预览会话失败: " + t); } });
        }
    }

    private final Runnable captureTick = new Runnable() {
        @Override public void run() {
            if (!capturing || captureSession == null || jpegRequest == null) return;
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
                if (capturing) captureStatus.setText(n + " 帧 · 已采集 " + String.format(Locale.US, "%.1f", (lastCaptureNs - firstCaptureNs) / 1e9) + "s · IMU gyro=" + imu.gyroCount + " accel=" + imu.accelCount);
            }});
            if (n >= MAX_FRAMES) { cameraHandler.post(new Runnable() { @Override public void run() { runOnUiThread(new Runnable() { @Override public void run() { stopCapture(true); } }); } }); }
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

    private void beginCapture() {
        if (captureSession == null || cameraDevice == null || jpegReader == null) { toast("请先点「开启相机预览」，等预览出现再采集"); return; }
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
            captureStatus.setText("采集中：缓慢转动手机（≥2轴），保持整板在画面内… IMU CSV=" + (csv == null ? "none" : csv.getName()));
            updateButtons();
            cameraHandler.post(captureTick);
            log("LIVE_CAPTURE_START dir=" + sessionDir.getAbsolutePath() + " imuCsv=" + (csv == null ? "none" : csv.getName()));
        } catch (Throwable t) {
            capturing = false;
            toast("启动采集失败: " + t);
            updateButtons();
        }
    }

    private void stopCapture(boolean calibrate) {
        if (!capturing) return;
        capturing = false;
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
        captureStatus.setText("已停止：本次 " + frameRels.size() + " 帧；" + (calibrate ? "开始标定…" : "未运行标定"));
        updateButtons();
        if (calibrate) {
            if (sessionDir != null && frameRels.size() >= 3) runSession(sessionDir);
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
            return;
        }
        runSession(demo);
    }

    private void runSession(final File dir) {
        if (busy) { toast("已有标定任务在运行"); return; }
        busy = true; updateButtons();
        headStatus.setText("运行标定中…");
        resultText.setText("读取 " + dir.getName() + " …");
        new Thread(new Runnable() { @Override public void run() {
            CharucoCalibEngine.Result r;
            try {
                CharucoCalibEngine.SessionData d = CharucoCalibEngine.loadSession(dir);
                r = CharucoCalibEngine.run(getApplicationContext(), d, true);
            } catch (Throwable t) {
                r = new CharucoCalibEngine.Result();
                r.status = "error"; r.message = "读取/标定异常: " + t;
            }
            final CharucoCalibEngine.Result fr = r;
            try {
                File lr = new File(dir, "last_result.json");
                JSONObject o = new JSONObject();
                o.put("status", fr.status); o.put("verified", fr.verified); o.put("message", fr.message);
                o.put("qc", fr.qc); o.put("profile_file", fr.profileFile == null ? "" : fr.profileFile.getAbsolutePath());
                o.put("store_state", fr.storeState);
                CharucoCalibEngine.writeText(lr, o.toString(2));
            } catch (Throwable ignored) {}
            runOnUiThread(new Runnable() { @Override public void run() { busy = false; updateButtons(); showResult(fr); } });
        }}).start();
    }

    private void showResult(CharucoCalibEngine.Result r) {
        StringBuilder sb = new StringBuilder();
        headStatus.setText("标定" + (r.verified ? "通过 VERIFIED" : (r.ok ? "完成（UNVERIFIED）" : "失败")));
        if (!r.ok) {
            sb.append("✗ ").append(r.message).append("\n");
            resultText.setText(sb.toString());
            log("CHARUCO " + r.status + " " + r.message);
            toast(r.message);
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
        log("CHARUCO " + r.status + " verified=" + r.verified + " rms=" + qc.optDouble("rms_px", 0) + " store=" + r.storeState + " profile=" + (r.profileFile == null ? "" : r.profileFile.getName()));
    }

    // ------------------------------------------------------------------ lifecycle
    @Override protected void onPause() {
        super.onPause();
        if (capturing) stopCapture(false);
        closeCamera();
        wantPreview = false;
        if (cameraStatus != null) cameraStatus.setText("相机已释放（回到前台后点「开启相机预览」）");
    }

    @Override protected void onDestroy() {
        super.onDestroy();
        try { closeCamera(); } catch (Throwable ignored) {}
        try { if (cameraThread != null) cameraThread.quitSafely(); } catch (Throwable ignored) {}
        try { if (imu != null) imu.shutdown(); } catch (Throwable ignored) {}
    }
}
