package com.xunjing.slam;

import android.Manifest;
import android.app.Activity;
import android.content.ClipData;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.graphics.YuvImage;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CameraMetadata;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.net.Uri;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.util.Size;
import android.view.Gravity;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedOutputStream;
import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.ByteBuffer;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/**
 * v10.0.0: dynamic camera-IMU calibration DATA CAPTURE (experimental; v8 stable base).
 *
 * Captures a continuous Camera2 preview stream (YUV_420_888 -> JPEG) with per-frame SENSOR_TIMESTAMP
 * (Image.getTimestamp), elapsedRealtimeNanos & system time, while recording accelerometer + gyroscope at
 * SENSOR_DELAY_FASTEST (both SensorEvent.timestamp and elapsedRealtimeNanos at callback). Writes
 * calib_dynamic/<session>/{frames/frame_000001.jpg..., imu.csv, frames.csv, meta.json, README.txt} and a
 * pullable/shareable ZIP xunjing_dynamic_calib_<session>.zip for offline vio_calib processing.
 *
 * This page ONLY captures data. It does NOT run VIO or camera-IMU calibration itself, does not compute
 * td / t (translation), and does not produce a calibration profile. Real-device (Mi 8 SE) capture is not
 * tested; real calibration requires a physical device recording + offline VIO/camera-IMU pipeline.
 * No frames or sensor samples are synthesized; everything is written from live Camera2 / SensorManager.
 */
public final class DynamicCalibActivity extends Activity implements SensorEventListener {
    private static final String TAG = "DynamicCalib";
    private static final int REQ_CAMERA = 9410;
    private static final long[] DURATIONS_S = {30, 60, 90, 120};
    private static final int JPEG_QUALITY = 82;
    private static final int MAX_QUEUE_FRAMES = 160;

    private final Handler ui = new Handler(Looper.getMainLooper());
    private HandlerThread camThread, imuThread, writerThread;
    private Handler camHandler, imuHandler, writerHandler;
    private ThreadPoolExecutor frameExec;
    private CameraManager camMgr;
    private CameraDevice camera;
    private CameraCaptureSession session;
    private ImageReader yuvReader;
    private TextureView preview;
    private SurfaceTexture previewTexture;
    private Surface previewSurface;
    private SensorManager sensorMgr;
    private Sensor accelSensor, gyroSensor;
    private boolean pendingStart = false;
    private volatile boolean running = false;
    private volatile boolean stopRequested = false;
    private volatile boolean finishing = false;
    private volatile boolean opened = false;
    private int durationIdx = 0;
    private int jpegW = 640, jpegH = 480;
    private String cameraId = "";
    private String cameraFacing = "?";
    private int sensorOrientation = 0;
    private String tsSource = "unknown";
    private String fpsRangeChosen = "default";
    private Size previewSize = null;

    // UI
    private ScrollView scroll;
    private TextView counters, statusText, resultText, noteText;
    private Button btnStart, btnStop, btnShare;
    private final Button[] durButtons = new Button[4];

    // session files / writers
    private File baseDir, sessionDir, framesDir, zipFile;
    private String sessionId = "";
    private BufferedWriter imuWriter, framesWriter;
    private final Object imuLock = new Object(), framesLock = new Object();
    private final Object stateLock = new Object();
    // timestamps & counters
    private long startElapsedNs = -1, endElapsedNs = -1, startEpochMs = -1, plannedDurMs = 30000;
    private final AtomicInteger frameSeq = new AtomicInteger(0);
    private final AtomicInteger frameSaved = new AtomicInteger(0);
    private final AtomicInteger frameDropped = new AtomicInteger(0);
    private final AtomicInteger rawCallbacks = new AtomicInteger(0);
    private final AtomicInteger imuAccelCount = new AtomicInteger(0);
    private final AtomicInteger imuGyroCount = new AtomicInteger(0);
    private final AtomicInteger imuSeq = new AtomicInteger(0);
    private volatile long jpegBytesTotal = 0;
    private volatile long lastJpegBytes = 0;
    private volatile long lastFrameTsNs = 0, lastFrameElapsedNs = 0;
    private volatile float ax, ay, az, gx, gy, gz;
    private volatile long lastAccelElapsed = 0, lastGyroElapsed = 0;
    private volatile boolean imuActive = false;
    private volatile long firstImuTs = -1;
    private volatile int tsSourceCode = -1;
    private volatile long rollingShutterSkewNs = -1;
    private final List<long[]> pendingSensorResults = Collections.synchronizedList(new ArrayList<long[]>()); // {result sensor_ts, exposure_ns, iso}
    private final List<long[]> frameRows = Collections.synchronizedList(new ArrayList<long[]>()); // {sensorTs, elapsed, systemMs}
    private final List<long[]> imuRows = Collections.synchronizedList(new ArrayList<long[]>());     // {ts, elapsed, type}
    private final List<String> frameNames = Collections.synchronizedList(new ArrayList<String>());
    private long imuFirstElapsed = -1, imuLastElapsed = -1;
    private long imuFirstAccel = -1, imuLastAccel = -1, imuFirstGyro = -1, imuLastGyro = -1;

    private final Runnable tick = new Runnable() {
        @Override public void run() {
            if (!running) return;
            long el = SystemClock.elapsedRealtimeNanos();
            double used = Math.max(0, (el - startElapsedNs) / 1e9);
            double planned = plannedDurMs / 1000.0;
            counters.setText(String.format(Locale.US,
                    "状态：● 采集中（%.1f / %.0f s）\n已写帧：%d 张（队列丢帧 %d，回调 %d）· IMU：accel %d / gyro %d\n最新 |a| = %.2f m/s² · |g| = %.3f rad/s\n最新帧：%dx%d JPEG %d B · 最近帧龄 %.0f ms",
                    used, planned, frameSaved.get(), frameDropped.get(), rawCallbacks.get(), imuAccelCount.get(), imuGyroCount.get(),
                    Math.sqrt(ax * ax + ay * ay + az * az), Math.sqrt(gx * gx + gy * gy + gz * gz), jpegW, jpegH, lastJpegBytes,
                    lastFrameElapsedNs > 0 ? (el - lastFrameElapsedNs) / 1e6 : -1));
            ui.postDelayed(this, 250);
        }
    };

    private final Runnable autoStop = new Runnable() {
        @Override public void run() {
            if (running) { Log.i(TAG, "DYNCAL_AUTO_STOP elapsed=" + (SystemClock.elapsedRealtimeNanos() - startElapsedNs) / 1e6 + "ms"); stopCapture(); }
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        camThread = new HandlerThread("dyncal-camera"); camThread.start(); camHandler = new Handler(camThread.getLooper());
        imuThread = new HandlerThread("dyncal-imu"); imuThread.start(); imuHandler = new Handler(imuThread.getLooper());
        writerThread = new HandlerThread("dyncal-writer"); writerThread.start(); writerHandler = new Handler(writerThread.getLooper());
        frameExec = new ThreadPoolExecutor(1, 1, 0L, TimeUnit.MILLISECONDS, new ArrayBlockingQueue<Runnable>(MAX_QUEUE_FRAMES), new ThreadPoolExecutor.AbortPolicy());
        sensorMgr = (SensorManager) getSystemService(SENSOR_SERVICE);
        if (sensorMgr != null) {
            accelSensor = sensorMgr.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
            gyroSensor = sensorMgr.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        }
        camMgr = (CameraManager) getSystemService(CAMERA_SERVICE);
        setContentView(buildUi());
        AppLog.event("DYNCAL", "open dynamic camera-IMU capture page (experimental; v10.0.0; v8 stable base; capture only, no auto-calibration)");
        updateIdleUi();
    }

    private View buildUi() {
        ScrollView sv = new ScrollView(this); scroll = sv;
        sv.setBackgroundColor(Color.parseColor("#071219")); sv.setFillViewport(true);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL);
        int pad = MonoUi.dp(this, 12); root.setPadding(pad, pad, pad, MonoUi.dp(this, 20));
        sv.addView(root, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        LinearLayout tr = new LinearLayout(this); tr.setOrientation(LinearLayout.HORIZONTAL); tr.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回");
        back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onBackPressed(); } });
        tr.addView(back);
        TextView title = MonoUi.title(this, "动态标定采集（实验）", 16, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 8);
        tr.addView(title, tlp);
        root.addView(tr);

        TextView intro = MonoUi.text(this, "v10 实验：连续 Camera2 帧（YUV→JPEG，约 20–30fps 目标）+ SENSOR_DELAY_FASTEST 加速度计/陀螺（目标 ~100–200Hz），同一 elapsedRealtime 时基，30/60/90/120s → frames/*.jpg + imu.csv + frames.csv + meta.json → ZIP 供 vio_calib 离线标定。本页只采集原始数据，不运行 VIO、不自动完成标定（td/t 仍需真机动态数据+离线 VIO/标定）；Mi 8 SE 真机未测。", 9.8f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, intro, 6);

        TextView proto = MonoUi.text(this,
                "采集协议（6 轴激励）：\n① 开始前/结束后各静止 3–5 s；② 拿起手机缓慢平移 0.5–1 m + 绕 x/y/z 慢中速旋转 0.3–1.5 rad/s + 上下/左右各轴运动，覆盖各轴；③ 镜头保持看到有纹理场景、避免遮挡/强逆光；④ 建议 60–120 s（默认 30 s 便于快速验证）。\n⚠ 本页只把真实相机帧与 IMU 样本落盘；不是自动标定，不代表已获得 td/t。", 9.3f, getColor(R.color.studio_teal), Typeface.DEFAULT);
        proto.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, proto, 6);

        preview = new TextureView(this);
        preview.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture st, int w, int h) {
                previewTexture = st;
                try { previewSurface = new Surface(st); } catch (Throwable t) { previewSurface = null; }
                Log.i(TAG, "DYNCAL preview available " + w + "x" + h);
                if (pendingStart && !running) { pendingStart = false; openCameraWhenReady(); }
            }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture st, int w, int h) {}
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture st) { return false; }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture st) {}
        });
        LinearLayout.LayoutParams plp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, MonoUi.dp(this, 190));
        plp.topMargin = MonoUi.dp(this, 8);
        root.addView(preview, plp);

        counters = MonoUi.mono(this, "状态：待开始\n时长：30 s · 640×480（YUV→JPEG q" + JPEG_QUALITY + "）· 相机未开\n已写帧：0 · IMU：accel 0 / gyro 0", 9.2f, getColor(R.color.studio_text));
        counters.setLineSpacing(MonoUi.dp(this, 2), 1.1f); MonoUi.addTop(this, root, counters, 6);

        LinearLayout drow = new LinearLayout(this); drow.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < 4; i++) {
            final int idx = i;
            durButtons[i] = MonoUi.small(this, DURATIONS_S[i] + "s");
            durButtons[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!running) { durationIdx = idx; updateIdleUi(); } } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = MonoUi.dp(this, 4);
            drow.addView(durButtons[i], lp);
        }
        MonoUi.addTop(this, root, drow, 6);

        LinearLayout brow = new LinearLayout(this); brow.setOrientation(LinearLayout.HORIZONTAL);
        btnStart = MonoUi.pill(this, "● 开始采集", true);
        btnStart.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onStartClicked(); } });
        brow.addView(btnStart, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.2f));
        btnStop = MonoUi.small(this, "■ 停止并保存");
        btnStop.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (running) stopCapture(); } });
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); slp.leftMargin = MonoUi.dp(this, 5);
        brow.addView(btnStop, slp);
        MonoUi.addTop(this, root, brow, 6);

        LinearLayout srow = new LinearLayout(this); srow.setOrientation(LinearLayout.HORIZONTAL);
        btnShare = MonoUi.small(this, "分享 / 导出 ZIP");
        btnShare.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { shareZip(); } });
        srow.addView(btnShare, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        TextView pathHint = MonoUi.text(this, "ZIP 可 adb pull：Android/data/com.xunjing.slam/files/calib_dynamic/", 8.4f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        LinearLayout.LayoutParams php = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1.4f); php.leftMargin = MonoUi.dp(this, 6);
        srow.addView(pathHint, php);
        MonoUi.addTop(this, root, srow, 6);
        Button btnOnDeviceCal = MonoUi.small(this, "→ 本机标定（R/td · 实验 · 手机端）");
        btnOnDeviceCal.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { try { startActivity(new Intent(DynamicCalibActivity.this, OnDeviceCalibActivity.class)); } catch (Throwable t) { toast("无法打开本机标定页：" + t); } } });
        MonoUi.addTop(this, root, btnOnDeviceCal, 6);

        statusText = MonoUi.text(this, "状态：待开始。点「开始采集」→ 授予 CAMERA（若未授权）→ 自动打开相机并开始计时。", 10f, getColor(R.color.studio_teal), Typeface.DEFAULT);
        statusText.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, statusText, 8);
        resultText = MonoUi.text(this, "", 9.2f, getColor(R.color.studio_text), Typeface.DEFAULT);
        resultText.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, root, resultText, 4);

        noteText = MonoUi.text(this,
                "AVD 提示：模拟器虚拟场景可能大体静止、连续帧字节重复（本次实测 870 帧仅 159 unique），仅用于采集/格式/流程验证，**不能用于 td/R 标定**；真机需真实 6 轴运动 + 未旋转 K/D。\n"
                + "落盘目录（app 专属外部目录，免存储权限）：Android/data/com.xunjing.slam/files/calib_dynamic/<session>/ → frames/frame_000001.jpg…；imu.csv（timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,callback_elapsed_ns,system_time_ms；accel m/s²含重力、gyro rad/s 原始值）；frames.csv（frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns,system_time_ms,width,height,jpeg_bytes,exposure_ns,iso；sensor_timestamp_ns=image_timestamp_ns=Image.getTimestamp()=SENSOR_TIMESTAMP；exposure/iso 可选，仅 CaptureResult 精确匹配才有）；meta.json（设备/相机/IMU/时基/统计/同步偏移）；README.txt。ZIP 单根目录 xunjing_dynamic_calib_<session>/（含 frames/、frames.csv、imu.csv、meta.json、README.txt；格式对齐 vio_calib docs/DYNAMIC_CAPTURE_FORMAT.md v1；AVD 标 data_origin=emulator_api35_capture, is_real_mobile_capture=false）。\n"
                + "限制（如实）：仅采集，不自动算外参/时延；Mi 8 SE 真机未测（v10 仅在 API35 x86_64 AVD 虚拟相机实测，实际 fps/IMU Hz 以 meta/日志为准；AVD 传感器/相机行为可能与真机不同）；AE/AWB/AF 未锁定、曝光/ISO 未逐帧记录（建议真机后续版本锁定）；Camera2 时间戳源见 meta（elapsedRealtime/unknown）；未做 YUV 色彩校准；仅本地、不联网；动态标定的 td/t 需真机实拍 + vio_calib 离线流程（本页不产生标定结果，也不改现有标定 profile）。", 8.8f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        noteText.setLineSpacing(MonoUi.dp(this, 2), 1.14f); MonoUi.addTop(this, root, noteText, 8);
        return sv;
    }

    private void updateIdleUi() {
        if (running) return;
        for (int i = 0; i < 4; i++) durButtons[i].setText((i == durationIdx ? "● " : "") + DURATIONS_S[i] + "s");
        btnStart.setText("● 开始采集（" + DURATIONS_S[durationIdx] + "s）");
        btnStart.setEnabled(true); btnStop.setEnabled(false);
        if (zipFile != null && zipFile.isFile()) btnShare.setEnabled(true); else btnShare.setEnabled(false);
        if (startElapsedNs < 0) counters.setText("状态：待开始\n时长：" + DURATIONS_S[durationIdx] + " s · 目标 640×480（YUV→JPEG q" + JPEG_QUALITY + "）· 相机未开\n已写帧：0 · IMU：accel 0 / gyro 0");
    }

    private boolean hasCameraPermission() { return checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED; }

    private void onStartClicked() {
        if (running || finishing) return;
        if (!hasCameraPermission()) { pendingStart = true; statusText.setText("需要 CAMERA 权限：请在系统弹窗允许相机（仅用于本页连续采集，不联网）。"); requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA); return; }
        beginStart();
    }

    @Override public void onRequestPermissionsResult(int req, String[] perms, int[] grant) {
        super.onRequestPermissionsResult(req, perms, grant);
        if (req == REQ_CAMERA) {
            boolean ok = grant != null && grant.length > 0 && grant[0] == PackageManager.PERMISSION_GRANTED;
            Log.i(TAG, "DYNCAL_PERMISSION granted=" + ok);
            AppLog.event("DYNCAL", "camera permission result granted=" + ok);
            if (ok && pendingStart) { pendingStart = false; beginStart(); }
            else { pendingStart = false; statusText.setText("未授予 CAMERA 权限，无法采集连续帧（可重试并允许，或到系统设置授权）。"); }
        }
    }

    private void beginStart() {
        if (running || finishing) return;
        if (previewSurface == null) { pendingStart = true; statusText.setText("等待预览 Surface 就绪（TextureView 初始化）…"); return; }
        stopRequested = false; finishing = false; opened = false;
        startElapsedNs = -1; endElapsedNs = -1; startEpochMs = -1;
        frameSeq.set(0); frameSaved.set(0); frameDropped.set(0); rawCallbacks.set(0); imuAccelCount.set(0); imuGyroCount.set(0); imuSeq.set(0);
        jpegBytesTotal = 0; lastJpegBytes = 0; lastFrameTsNs = 0; lastFrameElapsedNs = 0;
        frameRows.clear(); imuRows.clear(); frameNames.clear(); imuFirstElapsed = -1; imuLastElapsed = -1; imuFirstAccel = -1; imuLastAccel = -1; imuFirstGyro = -1; imuLastGyro = -1;
        zipFile = null; sessionId = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        imuActive = false; firstImuTs = -1; pendingSensorResults.clear();
        baseDir = new File(getExternalFilesDir(null) != null ? getExternalFilesDir(null) : getFilesDir(), "calib_dynamic");
        sessionDir = new File(baseDir, sessionId); framesDir = new File(sessionDir, "frames");
        if (!framesDir.isDirectory() && !framesDir.mkdirs()) { statusText.setText("无法创建采集目录：" + framesDir); return; }
        try {
            imuWriter = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(new File(sessionDir, "imu.csv")), "UTF-8"));
            imuWriter.write("timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,callback_elapsed_ns,system_time_ms\n");
            framesWriter = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(new File(sessionDir, "frames.csv")), "UTF-8"));
            framesWriter.write("frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns,system_time_ms,width,height,jpeg_bytes,exposure_ns,iso\n");
            framesWriter.flush(); imuWriter.flush();
        } catch (Throwable t) { statusText.setText("创建 CSV 失败：" + t); return; }
        // IMU pre-roll: register FASTEST BEFORE opening camera so imu.csv starts >=0.5s before first frame (DYNAMIC_CAPTURE_FORMAT §3)
        if (sensorMgr != null) {
            if (accelSensor != null) sensorMgr.registerListener(this, accelSensor, SensorManager.SENSOR_DELAY_FASTEST, imuHandler);
            if (gyroSensor != null) sensorMgr.registerListener(this, gyroSensor, SensorManager.SENSOR_DELAY_FASTEST, imuHandler);
        }
        imuActive = true; firstImuTs = -1;
        btnStart.setEnabled(false); btnStop.setEnabled(true); btnShare.setEnabled(false); resultText.setText("");
        statusText.setText("IMU 预滚 0.7 s → 打开 Camera2 相机（连续 YUV 预览帧）… 请稍候。");
        AppLog.event("DYNCAL", "start requested duration_s=" + DURATIONS_S[durationIdx] + " session=" + sessionId + " target=640x480@20-30fps + accel/gyro FASTEST; imu pre-roll 700ms before camera open");
        ui.postDelayed(new Runnable() { @Override public void run() { if (isFinishing() || isDestroyed() || stopRequested) return; openCameraWhenReady(); } }, 700);
    }

    private void openCameraWhenReady() {
        if (camMgr == null || previewSurface == null) { statusText.setText("相机服务/Surface 不可用。"); return; }
        try {
            String[] ids = camMgr.getCameraIdList();
            if (ids == null || ids.length == 0) { failStart("没有 Camera2 相机（getCameraIdList 为空）"); return; }
            String chosen = null; CameraCharacteristics best = null; int bestScore = -1; Size chosenYuv = null; Size chosenPrev = null;
            for (String id : ids) {
                CameraCharacteristics c = camMgr.getCameraCharacteristics(id);
                Integer facing = c.get(CameraCharacteristics.LENS_FACING);
                StreamConfigurationMap map = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                if (map == null) continue;
                Size[] yuvSizes = map.getOutputSizes(ImageFormat.YUV_420_888);
                if (yuvSizes == null || yuvSizes.length == 0) continue;
                Size ys = pickYuvSize(yuvSizes);
                Size ps = pickPreviewSize(map.getOutputSizes(SurfaceTexture.class), ys);
                if (ys == null || ps == null) continue;
                int score = (facing != null && facing == CameraCharacteristics.LENS_FACING_BACK ? 100 : 0) + (ys.getWidth() == 640 ? 10 : 0);
                if (score > bestScore) { bestScore = score; chosen = id; best = c; chosenYuv = ys; chosenPrev = ps; }
            }
            if (chosen == null || best == null) { failStart("没有支持 YUV_420_888 + 预览的 Camera2 相机"); return; }
            cameraId = chosen; jpegW = chosenYuv.getWidth(); jpegH = chosenYuv.getHeight(); previewSize = chosenPrev;
            Integer facing = best.get(CameraCharacteristics.LENS_FACING);
            cameraFacing = facing == null ? "?" : (facing == CameraCharacteristics.LENS_FACING_BACK ? "back" : facing == CameraCharacteristics.LENS_FACING_FRONT ? "front" : "external");
            Integer orient = best.get(CameraCharacteristics.SENSOR_ORIENTATION); sensorOrientation = orient == null ? 0 : orient;
            Integer tsrc = best.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
            tsSourceCode = tsrc == null ? -1 : tsrc;
            tsSource = tsrc == null ? "unknown" : (tsrc == CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME ? "REALTIME" : tsrc == CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN ? "UNKNOWN" : (tsrc == 2 ? "MONOTONIC" : String.valueOf(tsrc)));
            // rolling-shutter skew key not available in this compile SDK; meta.rolling_shutter stays unknown (-1)
            camMgr.openCamera(chosen, new CameraDevice.StateCallback() {
                @Override public void onOpened(CameraDevice c) { camera = c; opened = true; Log.i(TAG, "DYNCAL_CAMERA_OPENED id=" + cameraId + " yuv=" + jpegW + "x" + jpegH + " preview=" + previewSize); openSessionOnCamera(c); }
                @Override public void onDisconnected(CameraDevice c) { Log.w(TAG, "DYNCAL_CAMERA_DISCONNECTED"); try { c.close(); } catch (Throwable ignored) {} if (running) stopCapture(); }
                @Override public void onError(CameraDevice c, int error) { Log.e(TAG, "DYNCAL_CAMERA_ERROR code=" + error); try { c.close(); } catch (Throwable ignored) {} failStart("Camera2 onError code=" + error); }
            }, camHandler);
        } catch (Throwable t) { Log.e(TAG, "DYNCAL_OPEN_FAIL", t); failStart("打开相机失败：" + t); }
    }

    private Size pickYuvSize(Size[] sizes) {
        Size s640 = null, s720 = null, best = null; long bestDiff = Long.MAX_VALUE;
        for (Size s : sizes) {
            if (s.getWidth() == 640 && s.getHeight() == 480) s640 = s;
            if (s.getWidth() == 1280 && s.getHeight() == 720) s720 = s;
            long diff = Math.abs((long) s.getWidth() * s.getHeight() - 640L * 480L);
            if (diff < bestDiff) { bestDiff = diff; best = s; }
        }
        return s640 != null ? s640 : (s720 != null ? s720 : best);
    }

    private Size pickPreviewSize(Size[] sizes, Size yuvSize) {
        if (sizes == null || sizes.length == 0) return null;
        Size best = null; double target = (double) yuvSize.getWidth() / yuvSize.getHeight(); double bestScore = 1e9;
        for (Size s : sizes) {
            if (s.getWidth() > 1920 || s.getHeight() > 1080) continue;
            double ar = Math.abs((double) s.getWidth() / s.getHeight() - target);
            double area = Math.abs((double) s.getWidth() * s.getHeight() - 1280.0 * 720.0) / (1280.0 * 720.0);
            double score = ar * 10.0 + area;
            if (score < bestScore) { bestScore = score; best = s; }
        }
        return best != null ? best : sizes[0];
    }

    private void openSessionOnCamera(final CameraDevice c) {
        try {
            yuvReader = ImageReader.newInstance(jpegW, jpegH, ImageFormat.YUV_420_888, 6);
            yuvReader.setOnImageAvailableListener(new ImageReader.OnImageAvailableListener() {
                @Override public void onImageAvailable(ImageReader r) { onYuvImage(r); }
            }, camHandler);
            List<Surface> outs = new ArrayList<>();
            outs.add(previewSurface); outs.add(yuvReader.getSurface());
            c.createCaptureSession(outs, new CameraCaptureSession.StateCallback() {
                @Override public void onConfigured(CameraCaptureSession s) {
                    session = s;
                    try {
                        CaptureRequest.Builder req = c.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                        req.addTarget(previewSurface); req.addTarget(yuvReader.getSurface());
                        req.set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO);
                        req.set(CaptureRequest.CONTROL_AE_MODE, CameraMetadata.CONTROL_AE_MODE_ON);
                        try {
                            int[] afModes = null;
                            // best-effort continuous video AF when supported
                            CameraCharacteristics cc = camMgr.getCameraCharacteristics(cameraId);
                            android.hardware.camera2.params.StreamConfigurationMap m = null;
                            try { req.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO); } catch (Throwable ignored) {}
                        } catch (Throwable ignored) {}
                        try {
                            android.util.Range<Integer>[] ranges = null;
                            android.hardware.camera2.CameraCharacteristics cc = camMgr.getCameraCharacteristics(cameraId);
                            ranges = cc.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
                            if (ranges != null && ranges.length > 0) {
                                android.util.Range<Integer> best = null;
                                for (android.util.Range<Integer> rg : ranges) {
                                    int up = rg.getUpper(), lo = rg.getLower();
                                    if (up <= 30 && up >= 20 && (best == null || (up > best.getUpper()) || (up == best.getUpper() && lo > best.getLower()))) best = rg;
                                }
                                if (best == null) for (android.util.Range<Integer> rg : ranges) if (rg.getUpper() <= 30 && (best == null || rg.getUpper() > best.getUpper())) best = rg;
                                if (best != null) { req.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, best); fpsRangeChosen = "[" + best.getLower() + "," + best.getUpper() + "]"; }
                            }
                        } catch (Throwable ignored) {}
                        s.setRepeatingRequest(req.build(), new CameraCaptureSession.CaptureCallback() {
                            @Override public void onCaptureCompleted(CameraCaptureSession ss, CaptureRequest rq, TotalCaptureResult res) {
                                try {
                                    Long st = res.get(CaptureResult.SENSOR_TIMESTAMP);
                                    Long ex = res.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                                    Integer iso = res.get(CaptureResult.SENSOR_SENSITIVITY);
                                    if (st != null) {
                                        pendingSensorResults.add(new long[]{st, ex == null ? -1L : ex, iso == null ? -1L : iso});
                                        if (pendingSensorResults.size() > 32) pendingSensorResults.remove(0);
                                    }
                                } catch (Throwable ignored) {}
                            }
                        }, camHandler);
                        Log.i(TAG, "DYNCAL_SESSION_CONFIGURED camera=" + cameraId + " yuv=" + jpegW + "x" + jpegH + " preview=" + (previewSize == null ? "?" : previewSize.getWidth() + "x" + previewSize.getHeight()) + " fpsRange=" + fpsRangeChosen);
                        startCaptureClockAndImu();
                    } catch (Throwable t) { Log.e(TAG, "DYNCAL_SESSION_REQ_FAIL", t); failStart("启动重复请求失败：" + t); }
                }
                @Override public void onConfigureFailed(CameraCaptureSession s) { Log.e(TAG, "DYNCAL_SESSION_CONFIG_FAILED"); failStart("Camera2 createCaptureSession onConfigureFailed（预览+YUV 组合不可用）"); }
            }, camHandler);
        } catch (Throwable t) { Log.e(TAG, "DYNCAL_SESSION_FAIL", t); failStart("创建采集会话失败：" + t); }
    }

    private void startCaptureClockAndImu() {
        startElapsedNs = SystemClock.elapsedRealtimeNanos(); startEpochMs = System.currentTimeMillis(); plannedDurMs = DURATIONS_S[durationIdx] * 1000L;
        running = true; stopRequested = false;
        // IMU already registered at beginStart (pre-roll before first camera frame; see DYNAMIC_CAPTURE_FORMAT §3)
        ui.post(new Runnable() { @Override public void run() {
            ui.post(tick);
            ui.postDelayed(autoStop, plannedDurMs);
            btnStart.setEnabled(false); btnStop.setEnabled(true); btnShare.setEnabled(false);
            statusText.setText("● 采集中：" + plannedDurMs / 1000 + " s · 相机 " + cameraId + "（" + cameraFacing + "）· YUV " + jpegW + "×" + jpegH + " → JPEG q" + JPEG_QUALITY + " · 目标 fps " + fpsRangeChosen + " · IMU FASTEST" + (accelSensor == null ? "（无加速度计）" : "") + (gyroSensor == null ? "（无陀螺）" : "") + "\n请开始 6 轴激励：缓慢平移 + 绕各轴旋转 + 上下左右；结尾静止 3–5 s。");
        } });
        Log.i(TAG, "DYNCAL_START camera=" + cameraId + " yuv=" + jpegW + "x" + jpegH + " fpsRange=" + fpsRangeChosen + " duration_ms=" + plannedDurMs + " accel=" + (accelSensor != null) + " gyro=" + (gyroSensor != null));
        AppLog.event("DYNCAL", "capture started camera=" + cameraId + " yuv=" + jpegW + "x" + jpegH + " fpsRange=" + fpsRangeChosen + " duration_s=" + (plannedDurMs / 1000) + " accel=" + (accelSensor != null) + " gyro=" + (gyroSensor != null) + " tsSource=" + tsSource);
    }

    private void failStart(String msg) {
        Log.e(TAG, "DYNCAL_FAIL " + msg);
        AppLog.event("DYNCAL", "FAILED " + msg);
        ui.post(new Runnable() { @Override public void run() {
            running = false; finishing = false; stopRequested = true; imuActive = false;
            ui.removeCallbacks(autoStop); ui.removeCallbacks(tick);
            statusText.setText("采集启动失败：" + msg);
            unregisterImu(); closeCameraAndSession(); closeWritersQuietly();
            btnStart.setEnabled(true); btnStop.setEnabled(false);
        } });
    }

    private void unregisterImu() { try { if (sensorMgr != null) sensorMgr.unregisterListener(this); } catch (Throwable ignored) {} }

    @Override public void onSensorChanged(SensorEvent e) {
        if (!imuActive) return;
        long ts = e.timestamp; long el = SystemClock.elapsedRealtimeNanos(); long sys = System.currentTimeMillis();
        int type = e.sensor != null ? e.sensor.getType() : -1;
        String name; int tcode;
        if (type == Sensor.TYPE_ACCELEROMETER) { name = "accel"; tcode = 1; ax = e.values[0]; ay = e.values[1]; az = e.values[2]; imuAccelCount.incrementAndGet(); lastAccelElapsed = el; if (imuFirstAccel < 0) imuFirstAccel = ts; imuLastAccel = ts; }
        else if (type == Sensor.TYPE_GYROSCOPE) { name = "gyro"; tcode = 4; gx = e.values[0]; gy = e.values[1]; gz = e.values[2]; imuGyroCount.incrementAndGet(); lastGyroElapsed = el; if (imuFirstGyro < 0) imuFirstGyro = ts; imuLastGyro = ts; }
        else return;
        if (imuFirstElapsed < 0) imuFirstElapsed = el; imuLastElapsed = el;
        imuRows.add(new long[]{ts, el, tcode});
        if (firstImuTs < 0) firstImuTs = ts;
        long relNs = ts - firstImuTs;
        synchronized (imuLock) {
            if (imuWriter == null) return;
            try { imuWriter.write(ts + "," + relNs + "," + name + "," + String.format(Locale.US, "%.6f,%.6f,%.6f", e.values[0], e.values[1], e.values[2]) + "," + e.accuracy + "," + el + "," + sys + "\n"); if ((imuSeq.incrementAndGet() & 15) == 0) imuWriter.flush(); } catch (Throwable ignored) {}
        }
    }
    @Override public void onAccuracyChanged(Sensor sensor, int accuracy) {}

    private void onYuvImage(ImageReader reader) {
        if (stopRequested || (startElapsedNs < 0)) { Image im0 = reader.acquireLatestImage(); if (im0 != null) im0.close(); return; }
        Image img = null;
        try { img = reader.acquireNextImage(); } catch (Throwable t) { Log.w(TAG, "acquire: " + t); }
        if (img == null) return;
        rawCallbacks.incrementAndGet();
        final long imageTs = img.getTimestamp(); final long el = SystemClock.elapsedRealtimeNanos(); final long sys = System.currentTimeMillis();
        long[] sr = takeSensorResult(imageTs);
        final long ts = imageTs; final long expNs = sr != null ? sr[1] : -1L; final long isoVal = sr != null ? sr[2] : -1L;   // SENSOR_TIMESTAMP of this frame = Image.getTimestamp(); CaptureResult only for optional exposure/ISO
        final int w = img.getWidth(), h = img.getHeight();
        byte[] nv21;
        try { nv21 = yuv420ToNv21(img, w, h); } catch (Throwable t) { Log.e(TAG, "YUV_CONVERT_FAIL", t); try { img.close(); } catch (Throwable ignored) {} frameDropped.incrementAndGet(); return; }
        img.close();
        final int seq = frameSeq.incrementAndGet();
        final String name = String.format(Locale.US, "frame_%06d.jpg", seq);
        lastFrameTsNs = ts; lastFrameElapsedNs = el;
        try {
            frameExec.execute(new Runnable() { @Override public void run() { writeFrame(seq, name, nv21, w, h, ts, imageTs, el, sys, expNs, isoVal); } });
        } catch (Throwable rejected) { frameDropped.incrementAndGet(); }
    }

    private void writeFrame(int seq, String name, byte[] nv21, int w, int h, long ts, long imageTs, long el, long sys, long expNs, long isoVal) {
        try {
            ByteArrayOutputStream baos = new ByteArrayOutputStream(64 * 1024);
            YuvImage yuv = new YuvImage(nv21, ImageFormat.NV21, w, h, null);
            if (!yuv.compressToJpeg(new Rect(0, 0, w, h), JPEG_QUALITY, baos)) { frameDropped.incrementAndGet(); return; }
            byte[] jpg = baos.toByteArray();
            File f = new File(framesDir, name); FileOutputStream fos = new FileOutputStream(f);
            try { fos.write(jpg); fos.flush(); } finally { fos.close(); }
            synchronized (framesLock) {
                if (framesWriter != null) { framesWriter.write(seq + ",frames/" + name + "," + ts + "," + imageTs + "," + el + "," + sys + "," + w + "," + h + "," + jpg.length + "," + expNs + "," + isoVal + "\n"); framesWriter.flush(); }
            }
            frameRows.add(new long[]{ts, el, sys, expNs, isoVal}); frameNames.add(name);
            frameSaved.incrementAndGet(); jpegBytesTotal += jpg.length; lastJpegBytes = jpg.length;
        } catch (Throwable t) { frameDropped.incrementAndGet(); Log.e(TAG, "FRAME_WRITE_FAIL seq=" + seq, t); }
    }

    /** Match a Camera2 CaptureResult.SENSOR_TIMESTAMP (plus exposure/ISO) to an Image.getTimestamp(). */
    private long[] takeSensorResult(long imageTs) {
        synchronized (pendingSensorResults) {
            int best = -1; long bestDiff = Long.MAX_VALUE;
            for (int i = 0; i < pendingSensorResults.size(); i++) {
                long[] r = pendingSensorResults.get(i); long d = Math.abs(r[0] - imageTs);
                if (d < bestDiff) { bestDiff = d; best = i; }
            }
            if (best >= 0 && bestDiff <= 2000000L) return pendingSensorResults.remove(best);   // exact-timestamp only (<=2 ms); never pair a neighbouring frame
        }
        return null;
    }

    /** YUV_420_888 (arbitrary strides) -> NV21 byte array (Y then interleaved VU). */
    private static byte[] yuv420ToNv21(Image image, int w, int h) {
        Image.Plane[] planes = image.getPlanes();
        ByteBuffer yb = planes[0].getBuffer(); int yRow = planes[0].getRowStride(), yPix = planes[0].getPixelStride();
        ByteBuffer ub = planes[1].getBuffer(); int uRow = planes[1].getRowStride(), uPix = planes[1].getPixelStride();
        ByteBuffer vb = planes[2].getBuffer(); int vRow = planes[2].getRowStride(), vPix = planes[2].getPixelStride();
        byte[] out = new byte[w * h * 3 / 2];
        int p = 0;
        for (int r = 0; r < h; r++) { int off = r * yRow; for (int c = 0; c < w; c++) out[p++] = yb.get(off + c * yPix); }
        int cw = w / 2, ch = h / 2;
        for (int r = 0; r < ch; r++) {
            int uoff = r * uRow, voff = r * vRow;
            for (int c = 0; c < cw; c++) { out[p++] = vb.get(voff + c * vPix); out[p++] = ub.get(uoff + c * uPix); }
        }
        return out;
    }

    private void stopCapture() {
        if (stopRequested) return;
        stopRequested = true; finishing = true;
        endElapsedNs = SystemClock.elapsedRealtimeNanos();
        ui.removeCallbacks(autoStop); ui.removeCallbacks(tick);
        running = false;
        closeCameraAndSession();
        btnStop.setEnabled(false); btnStart.setEnabled(false); btnShare.setEnabled(false);
        statusText.setText("正在收尾：IMU 后滚 0.65 s → 等待帧写入/落盘 → 写 meta → 打包 ZIP…（请稍候，勿退出）");
        counters.setText("状态：收尾中… 已写帧 " + frameSaved.get() + " · IMU accel " + imuAccelCount.get() + " / gyro " + imuGyroCount.get());
        Log.i(TAG, "DYNCAL_STOP elapsed_ms=" + (endElapsedNs - startElapsedNs) / 1e6 + " frames_saved=" + frameSaved.get() + " dropped=" + frameDropped.get() + " accel=" + imuAccelCount.get() + " gyro=" + imuGyroCount.get());
        // IMU post-roll: keep collecting >=0.65 s after camera stop, then unregister and finalize (DYNAMIC_CAPTURE_FORMAT §3)
        ui.postDelayed(new Runnable() { @Override public void run() {
            try { unregisterImu(); } catch (Throwable ignored) {}
            imuActive = false;
            writerHandler.post(new Runnable() { @Override public void run() { finalizeSession(); } });
        } }, 650);
    }

    private void closeCameraAndSession() {
        try { if (session != null) { try { session.stopRepeating(); } catch (Throwable ignored) {} try { session.abortCaptures(); } catch (Throwable ignored) {} try { session.close(); } catch (Throwable ignored) {} session = null; } } catch (Throwable ignored) {}
        try { if (yuvReader != null) { yuvReader.setOnImageAvailableListener(null, null); try { yuvReader.close(); } catch (Throwable ignored) {} yuvReader = null; } } catch (Throwable ignored) {}
        try { if (camera != null) { try { camera.close(); } catch (Throwable ignored) {} camera = null; } } catch (Throwable ignored) {}
        opened = false;
    }

    private void closeWritersQuietly() {
        synchronized (imuLock) { try { if (imuWriter != null) { imuWriter.flush(); imuWriter.close(); } } catch (Throwable ignored) {} imuWriter = null; }
        synchronized (framesLock) { try { if (framesWriter != null) { framesWriter.flush(); framesWriter.close(); } } catch (Throwable ignored) {} framesWriter = null; }
    }

    /** Runs on writerHandler after stop: drain frame executor, write meta/README, zip, then UI. */
    private void finalizeSession() {
        try {
            try { frameExec.submit(new Runnable() { @Override public void run() {} }).get(20, TimeUnit.SECONDS); } catch (Throwable t) { Log.w(TAG, "drain: " + t); }
            closeWritersQuietly();
            final int frames = frameSaved.get(), accel = imuAccelCount.get(), gyro = imuGyroCount.get();
            long actualNs = (endElapsedNs > 0 && startElapsedNs > 0) ? (endElapsedNs - startElapsedNs) : 0;
            List<long[]> fr = new ArrayList<>(frameRows); List<long[]> imu = new ArrayList<>(imuRows);
            // sync stats: nearest IMU sample (by SensorEvent.timestamp) & by elapsedRealtime
            long[] imuTs = new long[imu.size()], imuEl = new long[imu.size()];
            for (int i = 0; i < imu.size(); i++) { imuTs[i] = imu.get(i)[0]; imuEl[i] = imu.get(i)[1]; }
            Arrays.sort(imuTs); Arrays.sort(imuEl);
            double[] dTs = new double[fr.size()], dEl = new double[fr.size()];
            for (int i = 0; i < fr.size(); i++) { dTs[i] = Math.abs(nearest(imuTs, fr.get(i)[0])) / 1e6; dEl[i] = Math.abs(nearest(imuEl, fr.get(i)[1])) / 1e6; }
            double medTs = median(dTs), meanTs = mean(dTs), maxTs = max(dTs), p95Ts = pct(dTs, 95);
            double medEl = median(dEl), meanEl = mean(dEl), maxEl = max(dEl), p95El = pct(dEl, 95);
            double frameSpanS = 0, frameElSpanS = 0;
            if (fr.size() >= 2) { frameSpanS = (fr.get(fr.size() - 1)[0] - fr.get(0)[0]) / 1e9; frameElSpanS = (fr.get(fr.size() - 1)[1] - fr.get(0)[1]) / 1e9; }
            double fps = frameElSpanS > 0.1 ? frames / frameElSpanS : 0;
            double accelHz = (imuFirstAccel > 0 && imuLastAccel > imuFirstAccel) ? accel / ((imuLastAccel - imuFirstAccel) / 1e9) : 0;
            double gyroHz = (imuFirstGyro > 0 && imuLastGyro > imuFirstGyro) ? gyro / ((imuLastGyro - imuFirstGyro) / 1e9) : 0;
            double accelHzEl = (accel > 1 && imuLastElapsed > imuFirstElapsed) ? accel / ((imuLastElapsed - imuFirstElapsed) / 1e9) : 0;
            double gyroHzEl = (gyro > 1 && imuLastElapsed > imuFirstElapsed) ? gyro / ((imuLastElapsed - imuFirstElapsed) / 1e9) : 0;
            long dirBytes = 0; File[] fs = framesDir.listFiles(); if (fs != null) for (File f : fs) dirBytes += f.length();

            JSONObject meta = new JSONObject();
            meta.put("schema", "xunjing.dynamic_calib_capture/1");
            meta.put("app_version", "10.0.0"); meta.put("version_code", 19); meta.put("capture_only", true);
            meta.put("note", "RAW capture only. No VIO, no camera-IMU calibration, no td/t estimate, no profile update. Real-device (Mi 8 SE) capture not tested; API35 x86_64 AVD virtual camera only. See README.txt / vio_calib REPORT §4.3.");
            meta.put("session", sessionId);
            JSONObject dev = new JSONObject(); dev.put("manufacturer", android.os.Build.MANUFACTURER); dev.put("model", android.os.Build.MODEL); dev.put("device", android.os.Build.DEVICE); dev.put("android_api", android.os.Build.VERSION.SDK_INT); dev.put("android_release", android.os.Build.VERSION.RELEASE); dev.put("abi", android.os.Build.SUPPORTED_ABIS != null && android.os.Build.SUPPORTED_ABIS.length > 0 ? android.os.Build.SUPPORTED_ABIS[0] : "?"); meta.put("device", dev);
            JSONObject cam = new JSONObject(); cam.put("api", "android.hardware.camera2"); cam.put("camera_id", cameraId); cam.put("lens_facing", cameraFacing); cam.put("sensor_orientation_deg", sensorOrientation); cam.put("yuv_size", jpegW + "x" + jpegH); cam.put("preview_size", previewSize == null ? "?" : previewSize.getWidth() + "x" + previewSize.getHeight()); cam.put("output_format", "YUV_420_888 -> NV21 -> JPEG (YuvImage.compressToJpeg)"); cam.put("jpeg_quality", JPEG_QUALITY); cam.put("requested_template", "TEMPLATE_PREVIEW (preview + YUV_420_888 repeating)"); cam.put("fps_range_requested", fpsRangeChosen); cam.put("timestamp_source", tsSource); cam.put("ae_mode", "CONTROL_AE_MODE_ON (auto; NOT locked)"); cam.put("awb_af", "auto/continuous-video (best effort; NOT locked; exposure/ISO not recorded per-frame)");
            meta.put("camera", cam);
            JSONObject im = new JSONObject();
            im.put("requested_delay", "SENSOR_DELAY_FASTEST"); im.put("high_sampling_rate_permission", "declared (normal)"); im.put("units", "accel m/s^2, gyro rad/s; x/y/z sensor axes");
            JSONObject am = new JSONObject(); if (accelSensor != null) { am.put("name", accelSensor.getName()); am.put("vendor", accelSensor.getVendor()); am.put("type", accelSensor.getType()); am.put("max_range", accelSensor.getMaximumRange()); am.put("resolution", accelSensor.getResolution()); am.put("min_delay_us", accelSensor.getMinDelay()); am.put("max_delay_us", accelSensor.getMaxDelay()); } else am.put("available", false); im.put("accelerometer", am);
            JSONObject gm = new JSONObject(); if (gyroSensor != null) { gm.put("name", gyroSensor.getName()); gm.put("vendor", gyroSensor.getVendor()); gm.put("type", gyroSensor.getType()); gm.put("max_range", gyroSensor.getMaximumRange()); gm.put("resolution", gyroSensor.getResolution()); gm.put("min_delay_us", gyroSensor.getMinDelay()); gm.put("max_delay_us", gyroSensor.getMaxDelay()); } else gm.put("available", false); im.put("gyroscope", gm); meta.put("imu", im);
            JSONObject tbase = new JSONObject();
            tbase.put("frame_sensor_timestamp", "Image.getTimestamp() ns (SENSOR_TIMESTAMP; source=" + tsSource + ")");
            tbase.put("frame_elapsed_realtime_ns", "SystemClock.elapsedRealtimeNanos() at ImageReader callback (same clock family as SENSOR_TIMESTAMP when source=realtime)");
            tbase.put("imu_timestamp_ns", "SensorEvent.timestamp ns (monotonic; elapsedRealtimeNanos timebase on Android)");
            tbase.put("imu_elapsed_realtime_ns", "SystemClock.elapsedRealtimeNanos() at onSensorChanged callback");
            tbase.put("system_time_ms", "System.currentTimeMillis() at callback (wall clock; not monotonic)");
            meta.put("timebase", tbase);
            JSONObject stats = new JSONObject();
            stats.put("duration_requested_s", plannedDurMs / 1000.0); stats.put("duration_actual_s", Math.round(actualNs / 1e6) / 1000.0);
            stats.put("frames_saved", frames); stats.put("frames_dropped_queue", frameDropped.get()); stats.put("raw_frame_callbacks", rawCallbacks.get());
            stats.put("frame_sensor_timestamp_span_s", Math.round(frameSpanS * 1000) / 1000.0); stats.put("frame_elapsed_span_s", Math.round(frameElSpanS * 1000) / 1000.0);
            stats.put("actual_fps", Math.round(fps * 100) / 100.0);
            stats.put("imu_accel_count", accel); stats.put("imu_gyro_count", gyro); stats.put("imu_total_count", accel + gyro);
            stats.put("accel_hz_by_sensor_timestamp", Math.round(accelHz * 10) / 10.0); stats.put("gyro_hz_by_sensor_timestamp", Math.round(gyroHz * 10) / 10.0);
            stats.put("accel_hz_by_elapsed", Math.round(accelHzEl * 10) / 10.0); stats.put("gyro_hz_by_elapsed", Math.round(gyroHzEl * 10) / 10.0);
            stats.put("jpeg_bytes_total", dirBytes); stats.put("jpeg_bytes_mean", frames > 0 ? dirBytes / frames : 0);
            stats.put("sync_frame_sensor_ts_to_nearest_imu_ts_ms", new JSONObject().put("median", round3(medTs)).put("mean", round3(meanTs)).put("p95", round3(p95Ts)).put("max", round3(maxTs)));
            stats.put("sync_frame_elapsed_to_nearest_imu_elapsed_ms", new JSONObject().put("median", round3(medEl)).put("mean", round3(meanEl)).put("p95", round3(p95El)).put("max", round3(maxEl)));
            stats.put("start_elapsed_realtime_ns", startElapsedNs); stats.put("end_elapsed_realtime_ns", endElapsedNs); stats.put("start_epoch_ms", startEpochMs); stats.put("end_epoch_ms", System.currentTimeMillis());
            meta.put("stats", stats);
            // ---- DYNAMIC_CAPTURE_FORMAT.md v1 required/recommended fields ----
            boolean isEmu = android.os.Build.FINGERPRINT.startsWith("generic") || android.os.Build.MODEL.contains("sdk_gphone") || android.os.Build.HARDWARE.contains("goldfish") || android.os.Build.HARDWARE.contains("ranchu") || android.os.Build.PRODUCT.contains("sdk");
            meta.put("schema", "xunjing.dynamic_calib.v1");
            meta.put("data_origin", isEmu ? "emulator_api35_capture" : "real_android_capture");
            meta.put("is_real_mobile_capture", !isEmu); meta.put("is_emulator", isEmu);
            meta.put("app", new JSONObject().put("version", "10.0.0").put("version_code", 19).put("package", "com.xunjing.slam"));
            dev.put("model", android.os.Build.MODEL); dev.put("fingerprint", android.os.Build.FINGERPRINT); dev.put("is_emulator", isEmu); dev.put("sdk_int", android.os.Build.VERSION.SDK_INT);
            cam.put("camera_id", cameraId); cam.put("lens_facing", cameraFacing); cam.put("width", jpegW); cam.put("height", jpegH);
            cam.put("sensor_orientation_deg", sensorOrientation); cam.put("display_rotation_deg", 0); cam.put("rotation_applied_deg", 0);
            cam.put("timestamp_source", tsSourceCode); cam.put("timestamp_source_name", tsSource);
            double fxAssumed = 0.875 * jpegW, fyAssumed = 0.875 * jpegW;
            cam.put("intrinsics", new JSONObject().put("fx", Math.round(fxAssumed * 100) / 100.0).put("fy", Math.round(fyAssumed * 100) / 100.0).put("cx", jpegW / 2.0).put("cy", jpegH / 2.0).put("distortion_model", "pinhole_radtan").put("distortion_coeffs", new JSONArray().put(0).put(0).put(0).put(0).put(0)).put("source", "assumed"));
            cam.put("intrinsics_note", "ASSUMED pinhole (fx=fy=0.875*W, cx=W/2, cy=H/2, zero distortion) for the 640x480 stream; NOT calibrated; AVD emulated camera; for a real phone replace with calibration-profile/factory K-D consistent with saved unrotated pixels");
            cam.put("rolling_shutter_skew_ns", rollingShutterSkewNs);
            cam.put("rolling_shutter", rollingShutterSkewNs >= 0 ? "rolling_shutter (skew recorded)" : "unknown");
            cam.put("exif_orientation", 1); cam.put("frames_saved_raw", true); cam.put("ae_locked", false); cam.put("awb_locked", false); cam.put("af_locked", false);
            long[] exps = new long[fr.size()]; int exN = 0; long[] isos = new long[fr.size()]; int isoN = 0;
            for (long[] row : fr) { if (row.length > 3 && row[3] >= 0) exps[exN++] = row[3]; if (row.length > 4 && row[4] >= 0) isos[isoN++] = row[4]; }
            cam.put("exposure_ns_median", exN > 0 ? (long) medianLong(Arrays.copyOf(exps, exN)) : -1); cam.put("iso_median", isoN > 0 ? (long) medianLong(Arrays.copyOf(isos, isoN)) : -1);
            cam.put("frames_timestamp_note", "sensor_timestamp_ns = image_timestamp_ns = Image.getTimestamp() (Camera2 SENSOR_TIMESTAMP for the saved frame); CaptureResult used only for optional exposure/ISO on exact timestamp match (<=2 ms); no neighbouring-frame pairing");
            im.put("requested_delay_us", 0); im.put("actual_rate_hz", Math.round(accelHz * 10) / 10.0);
            am.put("actual_rate_hz", Math.round(accelHz * 10) / 10.0); gm.put("actual_rate_hz", Math.round(gyroHz * 10) / 10.0);
            JSONObject cap = new JSONObject();
            cap.put("duration_requested_s", plannedDurMs / 1000.0); cap.put("duration_actual_s", Math.round(actualNs / 1e6) / 1000.0);
            cap.put("n_frames", frames); cap.put("n_imu_accel", accel); cap.put("n_imu_gyro", gyro);
            cap.put("start_elapsed_ns", startElapsedNs); cap.put("end_elapsed_ns", endElapsedNs);
            cap.put("imu_first_elapsed_ns", imuFirstElapsed); cap.put("imu_last_elapsed_ns", imuLastElapsed);
            cap.put("imu_pre_roll_ms", imuFirstElapsed > 0 ? Math.round((startElapsedNs - imuFirstElapsed) / 1e5) / 10.0 : -1);
            cap.put("imu_post_roll_ms", imuLastElapsed > 0 ? Math.round((imuLastElapsed - endElapsedNs) / 1e5) / 10.0 : -1);
            cap.put("started_utc", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).format(new Date(startEpochMs))); cap.put("ended_utc", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).format(new Date()));
            meta.put("capture", cap);
            JSONObject qc = new JSONObject();
            qc.put("fps_median", Math.round(fps * 100) / 100.0); qc.put("imu_rate_accel_hz", Math.round(accelHz * 10) / 10.0); qc.put("imu_rate_gyro_hz", Math.round(gyroHz * 10) / 10.0);
            qc.put("dropped_frames_est", frameDropped.get()); qc.put("raw_frame_callbacks", rawCallbacks.get());
            qc.put("sync_frame_sensor_ts_to_nearest_imu_ts_ms_median", round3(medTs)); qc.put("sync_frame_elapsed_to_nearest_imu_elapsed_ms_median", round3(medEl));
            meta.put("qc", qc);
            meta.put("calibration_profile", new JSONObject().put("provided", false).put("note", "no Mi 8 SE profile applied on this stream; camera.intrinsics.source=assumed (AVD/640x480)")); 
            meta.put("notes", "API35 x86_64 AVD emulated camera (virtual scene) + emulator sensors. AVD has no real consistent 6-axis motion -> validates capture/format/ZIP/timestamps/parser only; NOT valid for real R/td calibration. Real Mi 8 SE capture not tested. AE/AWB/AF not locked; exposure/ISO from CaptureResult when available. See vio_calib docs/DYNAMIC_CAPTURE_FORMAT.md.");
            meta.put("intrinsics_source", "assumed");
            meta.put("files", new JSONObject().put("frames_dir", "frames/").put("frames_csv", "frames.csv").put("imu_csv", "imu.csv").put("meta_json", "meta.json").put("readme", "README.txt"));
            meta.put("pipeline_hint", "Parse frames.csv + imu.csv; run VIO/ODOM (mono_vo) on frames to obtain camera trajectory, then vio_calib/scripts/calibrate_cam_imu.py for R_cam_imu/td; t requires metric body/VIO or stereo; this package is raw data only.");
            writeText(new File(sessionDir, "meta.json"), meta.toString(2));

            String readme = "xunjing v10.0.0 dynamic camera-IMU calibration CAPTURE package\n"
                    + "session=" + sessionId + "  device=" + android.os.Build.MANUFACTURER + " " + android.os.Build.MODEL + "  android=" + android.os.Build.VERSION.RELEASE + " (API " + android.os.Build.VERSION.SDK_INT + ")\n"
                    + "CAPTURE ONLY — no VIO/calibration/td/t estimate is computed here; no profile is modified. Mi 8 SE real device not tested (API35 x86_64 AVD virtual camera only).\n\n"
                    + "ZIP root: xunjing_dynamic_calib_" + sessionId + "/ (single root; matches vio_calib docs/DYNAMIC_CAPTURE_FORMAT.md v1; meta.schema=xunjing.dynamic_calib.v1, data_origin=" + (isEmu ? "emulator_api35_capture" : "real_android_capture") + ", is_real_mobile_capture=" + (!isEmu) + ")\n"
                    + "Files:\n frames/frame_000001.jpg ... (raw camera YUV_420_888 -> NV21 -> JPEG q" + JPEG_QUALITY + ", unrotated sensor orientation; no synthetic frames)\n"
                    + " imu.csv: timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,callback_elapsed_ns,system_time_ms (sensor=accel|gyro; accel m/s^2 incl gravity, gyro rad/s, raw SensorEvent.values; timestamp_ns=SensorEvent.timestamp; elapsed_ns=timestamp_ns-first; callback_elapsed_ns=elapsedRealtimeNanos at callback; SENSOR_DELAY_FASTEST; pre-roll " + (imuFirstElapsed > 0 ? Math.round((startElapsedNs - imuFirstElapsed) / 1e5) / 10.0 : -1) + " ms, post-roll " + (imuLastElapsed > 0 ? Math.round((imuLastElapsed - endElapsedNs) / 1e5) / 10.0 : -1) + " ms)\n"
                    + " frames.csv: frame_index,filename,sensor_timestamp_ns,image_timestamp_ns,capture_elapsed_ns,system_time_ms,width,height,jpeg_bytes,exposure_ns,iso (sensor_timestamp_ns = image_timestamp_ns = Image.getTimestamp() = Camera2 SENSOR_TIMESTAMP of this frame; capture_elapsed_ns=elapsedRealtimeNanos at callback; exposure_ns/iso optional from CaptureResult only when exact timestamp match <=2ms else -1; source=" + tsSource + " code=" + tsSourceCode + ")\n"
                    + " meta.json: device/camera/IMU metadata, requested settings, counts, actual fps/Hz, timebase, nearest-IMU sync offset statistics\n\n"
                    + "Actual capture: frames=" + frames + " fps=" + (Math.round(fps * 100) / 100.0) + " accel=" + accel + " (" + (Math.round(accelHz * 10) / 10.0) + " Hz) gyro=" + gyro + " (" + (Math.round(gyroHz * 10) / 10.0) + " Hz) duration=" + (Math.round(actualNs / 1e6) / 1000.0) + " s; sync median (frame sensor ts vs nearest IMU ts)=" + round3(medTs) + " ms; JPEG total=" + dirBytes + " B\n\n"
                    + "Protocol suggested for real phone: 30-120 s; static 3-5 s at start and end; slow translation 0.5-1 m + rotations 0.3-1.5 rad/s about x/y/z + up/down/left/right excitation; keep textured scene visible; avoid occlusion/strong backlight.\n"
                    + "Limitations: AE/AWB/AF not locked; exposure/ISO not recorded per-frame; Camera2 emulated/real HAL frame rate & IMU rate vary; AVD sensors/camera differ from a real phone; timestamp source is recorded in meta (realtime/unknown); no rolling-shutter compensation done here. Offline calibration still required: vio_calib REPORT §4.3/§5 (R/td from camera trajectory + gyro; t needs metric body/VIO or stereo; Mi 8 SE still needs a real dynamic recording).\n";
            writeText(new File(sessionDir, "README.txt"), readme);

            // ZIP
            final File zf = new File(baseDir, "xunjing_dynamic_calib_" + sessionId + ".zip");
            File tmpz = new File(baseDir, zf.getName() + ".tmp");
            long zipBytes = zipSession(sessionDir, tmpz);
            if (zf.exists()) zf.delete();
            if (!tmpz.renameTo(zf)) throw new IOException("zip rename failed");
            zipFile = zf;
            final String summary = String.format(Locale.US,
                    "采集完成并落盘：%d 帧 · 实际 %.2f fps · IMU accel %d (%.1f Hz) / gyro %d (%.1f Hz) · 时长 %.1f s\n同步偏移（帧 sensor ts ↔ 最近 IMU ts）中位 %.2f ms · p95 %.2f ms · 最大 %.2f ms（elapsed 对齐中位 %.2f ms）\nJPEG 共 %.1f MB（均 %.0f KB/帧；队列丢帧 %d）· 落盘丢帧? 见 meta\nZIP：%s（%.1f MB）\n目录：%s",
                    frames, fps, accel, accelHz, gyro, gyroHz, actualNs / 1e9, medTs, p95Ts, maxTs, medEl, dirBytes / 1048576.0, frames > 0 ? dirBytes / (double) frames / 1024.0 : 0, frameDropped.get(), zf.getAbsolutePath(), zipBytes / 1048576.0, sessionDir.getAbsolutePath());
            Log.i(TAG, "DYNCAL_FINALIZED frames=" + frames + " fps=" + (Math.round(fps * 100) / 100.0) + " accel=" + accel + " accelHz=" + (Math.round(accelHz * 10) / 10.0) + " gyro=" + gyro + " gyroHz=" + (Math.round(gyroHz * 10) / 10.0) + " duration_s=" + (actualNs / 1e9) + " sync_med_ms=" + round3(medTs) + " sync_p95_ms=" + round3(p95Ts) + " jpeg_bytes=" + dirBytes + " zip=" + zf.getAbsolutePath() + " zip_bytes=" + zipBytes + " dropped=" + frameDropped.get());
            AppLog.event("DYNCAL", "capture DONE frames=" + frames + " fps=" + (Math.round(fps * 100) / 100.0) + " accel=" + accel + " gyro=" + gyro + " accelHz=" + (Math.round(accelHz * 10) / 10.0) + " gyroHz=" + (Math.round(gyroHz * 10) / 10.0) + " duration_s=" + (Math.round(actualNs / 1e6) / 1000.0) + " sync_med_ms=" + round3(medTs) + " sync_p95_ms=" + round3(p95Ts) + " jpeg_MB=" + (Math.round(dirBytes / 104857.6) / 10.0) + " dropping=" + frameDropped.get() + " zip=" + zf.getName() + " zip_bytes=" + zipBytes + " session=" + sessionId);
            AppLog.metric("dyn_calib", "frames=" + frames + " fps=" + String.format(Locale.US, "%.2f", fps) + " accel=" + accel + " gyro=" + gyro + " duration_s=" + String.format(Locale.US, "%.1f", actualNs / 1e9) + " sync_med_ms=" + round3(medTs) + " zip_MB=" + String.format(Locale.US, "%.1f", zipBytes / 1048576.0));
            final double fFps = fps, fAHz = accelHz, fGHz = gyroHz, fMedTs = medTs, fP95 = p95Ts, fMedEl = medEl; final long fBytes = dirBytes, fZip = zipBytes; final int fDropped = frameDropped.get();
            ui.post(new Runnable() { @Override public void run() {
                finishing = false; running = false;
                btnStart.setEnabled(true); btnStop.setEnabled(false); btnShare.setEnabled(zipFile != null && zipFile.isFile());
                for (int i = 0; i < 4; i++) durButtons[i].setText((i == durationIdx ? "● " : "") + DURATIONS_S[i] + "s");
                statusText.setText("● 采集完成并已保存（未自动标定）：" + frames + " 帧 / " + String.format(Locale.US, "%.1f", actualNs / 1e9) + " s → 实际 " + String.format(Locale.US, "%.2f", fFps) + " fps；IMU accel " + accel + " (" + String.format(Locale.US, "%.1f", fAHz) + " Hz) / gyro " + gyro + " (" + String.format(Locale.US, "%.1f", fGHz) + " Hz)；同步中位 " + round3(fMedTs) + " ms；ZIP " + String.format(Locale.US, "%.1f", fZip / 1048576.0) + " MB。可点「分享 / 导出 ZIP」或 adb pull。");
                resultText.setText(summary);
                counters.setText(String.format(Locale.US, "状态：完成（未标定）\n已写帧：%d（队列丢帧 %d，回调 %d）· IMU：accel %d / gyro %d\nJPEG 共 %.1f MB（均 %.0f KB）· 时长 %.1f s", frames, fDropped, rawCallbacks.get(), accel, gyro, fBytes / 1048576.0, frames > 0 ? fBytes / (double) frames / 1024.0 : 0, actualNs / 1e9));
            } });
        } catch (Throwable t) {
            Log.e(TAG, "DYNCAL_FINALIZE_FAIL", t);
            AppLog.event("DYNCAL", "finalize FAILED " + t);
            ui.post(new Runnable() { @Override public void run() {
                finishing = false; running = false;
                statusText.setText("收尾/打包失败：" + t + "（帧与 CSV 可能已落盘于 " + sessionDir + "）");
                btnStart.setEnabled(true); btnStop.setEnabled(false);
            } });
        }
    }

    private static double nearest(long[] sorted, long v) {
        if (sorted.length == 0) return Double.NaN;
        int i = Arrays.binarySearch(sorted, v);
        if (i >= 0) return 0;
        int ins = -i - 1;
        long best = Long.MAX_VALUE;
        if (ins > 0) best = Math.min(best, Math.abs(v - sorted[ins - 1]));
        if (ins < sorted.length) best = Math.min(best, Math.abs(sorted[ins] - v));
        return best;
    }
    private static double median(double[] a) { if (a.length == 0) return 0; double[] b = a.clone(); Arrays.sort(b); return b.length % 2 == 1 ? b[b.length / 2] : (b[b.length / 2 - 1] + b[b.length / 2]) / 2; }
    private static double mean(double[] a) { if (a.length == 0) return 0; double s = 0; for (double v : a) s += v; return s / a.length; }
    private static double medianLong(long[] a) { if (a.length == 0) return 0; long[] b = a.clone(); Arrays.sort(b); return b.length % 2 == 1 ? b[b.length / 2] : (b[b.length / 2 - 1] + b[b.length / 2]) / 2.0; }
    private static double max(double[] a) { double m = 0; for (double v : a) m = Math.max(m, v); return m; }
    private static double pct(double[] a, int p) { if (a.length == 0) return 0; double[] b = a.clone(); Arrays.sort(b); return b[Math.min(b.length - 1, (int) Math.ceil(p / 100.0 * b.length) - 1)]; }
    private static double round3(double v) { return Math.round(v * 1000) / 1000.0; }

    private static void writeText(File f, String s) throws IOException { FileOutputStream o = new FileOutputStream(f); try { o.write(s.getBytes("UTF-8")); o.flush(); } finally { o.close(); } }

    private long zipSession(File dir, File zip) throws IOException {
        ZipOutputStream z = new ZipOutputStream(new BufferedOutputStream(new FileOutputStream(zip), 64 * 1024));
        long[] total = {0};
        String prefix = "xunjing_dynamic_calib_" + sessionId + "/";   // single root (DYNAMIC_CAPTURE_FORMAT §1)
        try {
            addZip(z, dir, new File(dir, "README.txt"), prefix + "README.txt", total);
            addZip(z, dir, new File(dir, "meta.json"), prefix + "meta.json", total);
            addZip(z, dir, new File(dir, "frames.csv"), prefix + "frames.csv", total);
            addZip(z, dir, new File(dir, "imu.csv"), prefix + "imu.csv", total);
            File ff = new File(dir, "frames"); File[] fs = ff.listFiles();
            if (fs != null) { Arrays.sort(fs); for (File f : fs) { if (f.isFile() && f.getName().endsWith(".jpg")) addZip(z, dir, f, prefix + "frames/" + f.getName(), total); } }
        } finally { z.close(); }
        return zip.length();
    }
    private static void addZip(ZipOutputStream z, File base, File f, String name, long[] total) throws IOException {
        if (f == null || !f.isFile()) return;
        ZipEntry e = new ZipEntry(name); e.setTime(f.lastModified()); z.putNextEntry(e);
        FileInputStream in = new FileInputStream(f); byte[] buf = new byte[64 * 1024]; int n;
        try { while ((n = in.read(buf)) > 0) { z.write(buf, 0, n); total[0] += n; } } finally { in.close(); }
        z.closeEntry();
    }

    private void shareZip() {
        if (zipFile == null || !zipFile.isFile()) { toast("还没有可分享的 ZIP：请先完成一次采集"); return; }
        try {
            Uri uri = XunjingFileProvider.uriForFile(this, zipFile);
            Intent send = new Intent(Intent.ACTION_SEND); send.setType("application/zip"); send.putExtra(Intent.EXTRA_STREAM, uri);
            send.setClipData(ClipData.newUri(getContentResolver(), "动态标定采集包", uri)); send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            startActivity(Intent.createChooser(send, "分享动态标定采集包 ZIP"));
            AppLog.event("DYNCAL", "share chooser zip=" + zipFile.getName() + " bytes=" + zipFile.length());
        } catch (Throwable t) { toast("分享失败：" + t); Log.e(TAG, "share fail", t); }
    }

    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_LONG).show(); } catch (Throwable ignored) {} }

    @Override public void onBackPressed() {
        if (running) { stopCapture(); toast("已停止并开始保存；保存过程中请稍候"); return; }
        finish();
    }

    @Override protected void onDestroy() {
        try { ui.removeCallbacks(autoStop); ui.removeCallbacks(tick); } catch (Throwable ignored) {}
        try { unregisterImu(); } catch (Throwable ignored) {}
        try { closeCameraAndSession(); } catch (Throwable ignored) {}
        try { if (frameExec != null) frameExec.shutdown(); } catch (Throwable ignored) {}
        try { if (writerThread != null) writerThread.quitSafely(); } catch (Throwable ignored) {}
        try { if (camThread != null) camThread.quitSafely(); } catch (Throwable ignored) {}
        try { if (imuThread != null) imuThread.quitSafely(); } catch (Throwable ignored) {}
        super.onDestroy();
    }
}
