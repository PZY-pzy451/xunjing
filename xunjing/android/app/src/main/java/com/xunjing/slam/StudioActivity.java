package com.xunjing.slam;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.ClipData;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.Matrix;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureFailure;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.media.ExifInterface;
import android.media.Image;
import android.media.ImageReader;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.provider.Settings;
import android.util.Log;
import android.util.LruCache;
import android.util.Size;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.ViewGroup;
import android.view.ViewOutlineProvider;
import android.view.WindowInsets;
import android.view.WindowManager;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.BaseAdapter;
import android.widget.FrameLayout;
import android.widget.GridView;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * 寻径·影像实验室 v1.0.0 — dark studio launcher.
 *
 * Tabs: 采集 (capture) / 相册 (gallery) / 诊断 (diagnostics).
 *  - Calibration hero (FULL green / PARTIAL amber / NONE) strictly from CalibrationProfileStore
 *    (K/D + camera-IMU R/t); Camera2 factory estimates & LENS_POSE_* are reference only.
 *  - Camera2 TextureView preview + LIVE HUD (cam id / facing / equivalent focal / fps / session).
 *  - Shutter → JPEG + same-name sidecar JSON with real CameraCharacteristics / TotalCaptureResult /
 *    Image timestamp / timebase / nearest IMU samples / calibration snapshot.
 *  - Session auto-records IMU CSV segments; "完成整理" stops IMU, writes session_manifest.json and
 *    a shareable ZIP; "继续拍摄"/shutter after finalize resumes with a new IMU segment.
 *  - Gallery: memory-safe thumbnails, multi-select, detail dialog, delete (JPEG+sidecar+manifest+ZIP),
 *    refresh/recover, rebuild ZIP, share selected photos (ACTION_SEND_MULTIPLE image/jpeg).
 *  - Share ZIP via self-written read-only XunjingFileProvider with per-Intent URI grants + chooser.
 *  - Old CaptureActivity (v0.4 classic) and MainActivity (v0.3 SLAM) remain accessible from 诊断.
 */
public final class StudioActivity extends Activity {
    private static final String TAG = "XunjingStudio";
    private static final int REQ_CAMERA = 0xCA01;
    private static final int REQ_IMPORT_JSON = 0xCA02;
    private static final int OPEN_TIMEOUT_MS = 9000;
    private static final int CAPTURE_TIMEOUT_MS = 15000;
    private static final int RESULT_WAIT_MS = 900;
    private static final String STATE_PERM_ASKED = "perm_asked";
    private static final String STATE_PERM_DENIED = "perm_denied";

    // ---- threading / services
    private HandlerThread mCameraThread;
    private Handler mCameraHandler;
    private final Handler mMainHandler = new Handler(Looper.getMainLooper());
    private ExecutorService mIoExecutor;
    private ExecutorService mThumbExecutor;
    private CameraManager mCameraManager;
    private ImuCapture mImu;
    private CalibrationProfileStore mCalibStore;
    private StudioSessionStore mStore;
    private CalibrationProfileStore.Evaluation mCalibEval;

    // ---- root / tabs
    private LinearLayout mRoot;
    private ScrollView mCaptureScroll;
    private LinearLayout mGalleryRoot;
    private ScrollView mDiagScroll;
    private final LinearLayout[] mNavItems = new LinearLayout[3];
    private final TextView[] mNavIcons = new TextView[3];
    private final TextView[] mNavLabels = new TextView[3];
    private int mTab = 0;

    // ---- permission
    private LinearLayout mPermCard;
    private TextView mPermissionStatus;
    private TextView mPermissionHelp;
    private TextView mPermIcon;
    private android.widget.Button mRequestPermissionBtn;
    private android.widget.Button mOpenSettingsBtn;
    private boolean mPermissionAsked = false;
    private boolean mPermissionDeniedOnce = false;
    private boolean mPermissionDialogShowing = false;

    // ---- calibration hero
    private LinearLayout mHeroCard;
    private TextView mHeroChip;
    private TextView mHeroTitle;
    private TextView mHeroSub;
    private TextView mHeroMeta;
    private TextView mHeroDetails;
    private android.widget.Button mHeroToggleBtn;
    private android.widget.Button mCalibRescanBtn;
    private android.widget.Button mCalibImportBtn;
    private boolean mHeroExpanded = false;

    // ---- camera
    private TextView mCameraStatus;
    private Spinner mCameraSpinner;
    private DarkSpinnerAdapter mCameraAdapter;
    private TextView mCamSpecsText;
    private TextView mCamDetails;
    private TextView mCamFiltered;
    private android.widget.Button mCamDetailsToggleBtn;
    private boolean mCamDetailsExpanded = false;
    private android.widget.Button mRefreshCamerasBtn;
    private TextView mRebuildSuggestion;

    // ---- preview / HUD / shutter
    private FrameLayout mPreviewHero;
    private AspectTextureView mTextureView;
    private TextView mHudTopLeft;
    private TextView mHudTopRight;
    private TextView mHudBottom;
    private TextView mPreviewPlaceholder;
    private ShutterButton mShutter;
    private TextView mShutterHint;
    private TextView mCaptureStatus;
    private android.widget.Button mFinalizeBtn;
    private android.widget.Button mNewSessionBtn;
    private boolean mPreviewLive = false;

    // ---- session
    private StudioSession mCurrentSession;
    private List<StudioSession> mSessions = new ArrayList<>();
    private TextView mSessionTitle;
    private TextView mSessionChip;
    private TextView mSessionSummary;
    private TextView mSessionPath;
    private TextView mSessionZipText;
    private android.widget.Button mRebuildZipBtn;
    private android.widget.Button mShareZipBtn;
    private boolean mPhotoSaving = false;
    private boolean mZipBusy = false;

    // ---- IMU cards
    private final TextView[] mAccelAxes = new TextView[3];
    private final TextView[] mGyroAxes = new TextView[3];
    private TextView mAccelRate;
    private TextView mAccelTime;
    private TextView mGyroRate;
    private TextView mGyroTime;
    private TextView mImuChip;
    private TextView mImuNote;

    // ---- gallery
    private Spinner mGallerySessionSpinner;
    private DarkSpinnerAdapter mGallerySessionAdapter;
    private TextView mGallerySummary;
    private TextView mGalleryStatus;
    private TextView mGalleryEmpty;
    private GridView mGalleryGrid;
    private GalleryAdapter mGalleryAdapter;
    private final List<String> mGalleryPhotoFiles = new ArrayList<>();
    private final LinkedHashSet<String> mGallerySelection = new LinkedHashSet<>();
    private StudioSession mGallerySession;
    private boolean mGalleryMulti = false;
    private boolean mGalleryLoading = false;
    private android.widget.Button mGalleryMultiBtn;
    private android.widget.Button mGallerySelectAllBtn;
    private android.widget.Button mGalleryDeleteBtn;
    private android.widget.Button mGalleryShareSelBtn;
    private android.widget.Button mGalleryShareZipBtn;
    private android.widget.Button mGalleryRebuildBtn;
    private android.widget.Button mGalleryRefreshBtn;
    private LruCache<String, Bitmap> mThumbCache;
    private int mGalleryCellPx = 300;

    // ---- diagnostics
    private TextView mDiagText;

    // ---- UI-thread camera bookkeeping
    private CameraCatalog.Catalog mCatalog;
    private CameraCatalog.Entry mSelectedEntry;
    private boolean mSpinnerUpdating = false;
    private boolean mEnumerationStarted = false;
    private String mUiPendingCameraId = null;
    private boolean mSurfaceAvailable = false;
    private Size mUiPreviewSize = null;

    // ---- camera-thread state
    private CameraDevice mDevice = null;
    private CameraCaptureSession mSession = null;
    private ImageReader mJpegReader = null;
    private Surface mPreviewSurface = null;
    private int mCameraGeneration = 0;
    private boolean mOpening = false;
    private boolean mCapturing = false;
    private String mActiveCameraId = "";
    private CameraCatalog.Entry mActiveEntry = null;
    private Size mActivePreviewSize = null;
    private Size mActiveJpegSize = null;
    private int mActiveSensorOrientation = 0;
    private boolean mActiveFacingBack = false;
    private boolean mActiveHasFlash = false;
    private boolean mActiveSupportsContinuousAf = false;
    private Runnable mOpenTimeoutRunnable = null;
    private Runnable mCaptureTimeoutRunnable = null;
    private Runnable mResultWaitRunnable = null;
    private TotalCaptureResult mPendingResult = null;
    private byte[] mPendingImageBytes = null;
    private int mPendingImageW = 0, mPendingImageH = 0;
    private long mPendingImageTimestampNs = 0L;
    private long mPendingCaptureUtcMs = 0L;
    private long mPendingCaptureElapsedNs = 0L;
    private long mPendingCaptureNanoTime = 0L;
    private int mPendingJpegOrientation = 0;
    private boolean mPendingResultWaitExpired = false;

    // ---- FPS
    private int mFrameCounter = 0;
    private long mFpsWindowStartNs = 0L;
    private double mFps = 0.0;

    // =====================================================================
    // Lifecycle
    // =====================================================================

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        if (savedInstanceState != null) {
            mPermissionAsked = savedInstanceState.getBoolean(STATE_PERM_ASKED, false);
            mPermissionDeniedOnce = savedInstanceState.getBoolean(STATE_PERM_DENIED, false);
        }
        setupWindowEdgeToEdge();
        mIoExecutor = Executors.newSingleThreadExecutor();
        mThumbExecutor = Executors.newFixedThreadPool(2);
        mCameraManager = (CameraManager) getSystemService(Context.CAMERA_SERVICE);
        mCameraThread = new HandlerThread("xunjing-studio-camera");
        mCameraThread.start();
        mCameraHandler = new Handler(mCameraThread.getLooper());
        mImu = new ImuCapture(this);
        mCalibStore = new CalibrationProfileStore(this);
        mStore = new StudioSessionStore(this);
        final int cacheKb = (int) Math.min(24 * 1024, Runtime.getRuntime().maxMemory() / 1024 / 8);
        mThumbCache = new LruCache<String, Bitmap>(cacheKb) {
            @Override protected int sizeOf(String key, Bitmap value) { return Math.max(1, value.getByteCount() / 1024); }
        };
        mCalibEval = mCalibStore.evaluate("");
        initSessionOnLaunch();

        setContentView(buildUi());
        updatePermissionUi();
        updateCalibrationUi();
        updateSessionUi();
        updateImuCards();
        showTab(0, false);
        if (hasCameraPermission()) onCameraPermissionGranted();
        else if (savedInstanceState == null && !mPermissionAsked) requestCameraPermission();
        Log.i(TAG, "ON_CREATE version=" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE
                + " session=" + (mCurrentSession == null ? "null" : mCurrentSession.id)
                + " calib=" + mCalibEval.state + " permission=" + hasCameraPermission());
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (mImu != null) {
            mImu.start();
            if (mCurrentSession != null && "recording".equals(mCurrentSession.state()) && !mImu.isRecording()) {
                startImuSegment();
            }
        }
        mMainHandler.removeCallbacks(mTicker);
        mMainHandler.post(mTicker);
        if (mTextureView != null && mTextureView.isAvailable()) mSurfaceAvailable = true;
        final boolean granted = hasCameraPermission();
        updatePermissionUi();
        if (granted) {
            if (!mEnumerationStarted) onCameraPermissionGranted();
            else if (mTab == 0) startPreviewIfReady();
        } else {
            mUiPendingCameraId = null;
            closeCamera();
            mEnumerationStarted = false;
            mCatalog = null;
            mSelectedEntry = null;
            if (mCameraStatus != null) setCameraStatus("等待相机权限（CAMERA）… 授权后自动枚举 Camera2 相机。", R.color.studio_muted);
        }
        if (mTab == 1) refreshGallery();
        if (mTab == 2) refreshDiagnostics();
    }

    @Override
    protected void onPause() {
        super.onPause();
        mMainHandler.removeCallbacks(mTicker);
        if (mImu != null) {
            stopImuSegment("pause");
            mImu.stop();
        }
        closeCamera();
        mSurfaceAvailable = false;
        updateImuCards();
    }

    @Override
    protected void onDestroy() {
        mMainHandler.removeCallbacks(mTicker);
        if (mImu != null) mImu.shutdown();
        closeCamera();
        if (mCameraThread != null) mCameraThread.quitSafely();
        if (mIoExecutor != null) mIoExecutor.shutdown();
        if (mThumbExecutor != null) mThumbExecutor.shutdown();
        super.onDestroy();
    }

    @Override
    protected void onSaveInstanceState(Bundle outState) {
        super.onSaveInstanceState(outState);
        outState.putBoolean(STATE_PERM_ASKED, mPermissionAsked);
        outState.putBoolean(STATE_PERM_DENIED, mPermissionDeniedOnce);
    }

    private void setupWindowEdgeToEdge() {
        final android.view.Window w = getWindow();
        w.setStatusBarColor(Color.TRANSPARENT);
        w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) {
            w.setDecorFitsSystemWindows(false);
            try { w.setNavigationBarContrastEnforced(false); } catch (Throwable ignored) {}
        } else {
            w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                    | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }
    }

    // =====================================================================
    // Session init / IMU auto segments
    // =====================================================================

    private void initSessionOnLaunch() {
        mSessions = mStore.loadAllSessions();
        if (!mSessions.isEmpty()) {
            // Resume the newest session (recording OR completed). A completed session stays editable:
            // shutter / "继续拍摄" auto-resumes it with a new IMU segment; "新建会话" creates a new one.
            StudioSession resume = mSessions.get(0);
            mCurrentSession = resume;
            Log.i(TAG, "SESSION resume latest id=" + resume.id + " state=" + resume.state() + " photos=" + resume.photoCount());
        } else {
            createNewSessionInternal(false);
        }
    }

    private JSONObject buildInitialManifest(String sessionId, long now) {
        JSONObject m = new JSONObject();
        try {
            m.put("schema", StudioSessionStore.SCHEMA_MANIFEST);
            m.put("app_version", BuildConfig.VERSION_NAME);
            m.put("app_version_code", BuildConfig.VERSION_CODE);
            m.put("session_id", sessionId);
            m.put("state", "recording");
            m.put("created_utc_ms", now);
            m.put("created_utc_iso", StudioMetadata.isoUtc(now));
            m.put("started_utc_ms", now);
            m.put("started_elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
            m.put("updated_utc_ms", now);
            m.put("photo_count", 0);
            m.put("photos", new JSONArray());
            m.put("timeline", new JSONArray());
            m.put("device", StudioMetadata.deviceInfo(BuildConfig.VERSION_NAME, BuildConfig.VERSION_CODE));
            m.put("camera", StudioMetadata.cameraSpecs(mSelectedEntry));
            m.put("factory_estimate", StudioMetadata.factoryEstimate(mSelectedEntry));
            m.put("device_reference", StudioMetadata.deviceReference(mSelectedEntry));
            m.put("calibration_profile", StudioMetadata.calibrationInfo(mCalibEval));
            m.put("calibration_profile_snapshot_file", "calibration_profile_snapshot.json");
            JSONObject imu = new JSONObject();
            imu.put("auto_recording", true);
            imu.put("requested_delay", ImuCapture.REQUESTED_DELAY_NAME);
            imu.put("segments", new JSONArray());
            imu.put("total_rows", 0);
            m.put("imu", imu);
            m.put("notes", new JSONArray()
                    .put("JPEG + same-name sidecar JSON + IMU CSV segments + calibration_profile_snapshot.json + session_manifest.json")
                    .put("manifest inside ZIP may carry package.sha256=null; the on-disk manifest after packaging is authoritative")
                    .put("IMU CSV rows are written in arrival order; accel/gyro interleave may differ by <=10 ms; per-sensor timestamps are strictly increasing")
                    .put("calibration state comes only from imported profiles (K/D + camera-IMU R/t); factory estimate & Camera2 device_reference never count"));
        } catch (Throwable t) {
            Log.w(TAG, "buildInitialManifest: " + t);
        }
        return m;
    }

    private void writeCalibrationSnapshot() {
        if (mCurrentSession == null) return;
        try {
            JSONObject snap = StudioMetadata.sessionCalibrationSnapshot(mCalibEval, mSelectedEntry,
                    BuildConfig.VERSION_NAME, BuildConfig.VERSION_CODE);
            StudioSessionStore.writeJson(new File(mCurrentSession.dir, "calibration_profile_snapshot.json"), snap);
        } catch (Throwable t) {
            Log.w(TAG, "writeCalibrationSnapshot: " + t);
        }
    }

    private void createNewSessionInternal(boolean addTimeline) {
        final String id = StudioSessionStore.newSessionId();
        final long now = System.currentTimeMillis();
        try {
            StudioSession s = mStore.createSession(id, buildInitialManifest(id, now));
            if (addTimeline) mStore.addTimeline(s, "session_created", "new session " + s.id);
            mCurrentSession = s;
            writeCalibrationSnapshot();
            writeCalibrationSnapshot();
            if (mImu != null) mImu.start();
            startImuSegment();
            mSessions = mStore.loadAllSessions();
            // keep the live object as current
            for (StudioSession x : mSessions) if (x.id.equals(s.id)) { mCurrentSession = x; break; }
            writeCalibrationSnapshot();
            Log.i(TAG, "SESSION_CREATED id=" + s.id + " dir=" + s.dir.getAbsolutePath());
        } catch (Throwable t) {
            Log.e(TAG, "createNewSessionInternal failed", t);
            toast("创建新会话失败：" + t);
        }
    }

    private JSONObject lastImuSegment() {
        try {
            if (mCurrentSession == null) return null;
            JSONObject imu = mCurrentSession.manifest.optJSONObject("imu");
            if (imu == null) return null;
            JSONArray segs = imu.optJSONArray("segments");
            if (segs == null || segs.length() == 0) return null;
            return segs.optJSONObject(segs.length() - 1);
        } catch (Throwable t) { return null; }
    }

    private void refreshImuSummaryInManifest() {
        if (mCurrentSession == null) return;
        try {
            JSONObject imu = mCurrentSession.manifest.optJSONObject("imu");
            if (imu == null) { imu = new JSONObject(); mCurrentSession.manifest.put("imu", imu); }
            JSONArray segs = imu.optJSONArray("segments");
            if (segs == null) { segs = new JSONArray(); imu.put("segments", segs); }
            long total = 0; double span = 0;
            for (int i = 0; i < segs.length(); i++) {
                JSONObject g = segs.optJSONObject(i);
                if (g == null) continue;
                total += g.optLong("rows", 0L);
                span += g.optDouble("span_s", 0.0);
            }
            imu.put("total_rows", total);
            imu.put("total_span_s", Math.round(span * 1000.0) / 1000.0);
            imu.put("auto_recording", true);
            imu.put("requested_delay", ImuCapture.REQUESTED_DELAY_NAME);
            JSONObject sensors = new JSONObject();
            JSONObject a = new JSONObject();
            a.put("available", mImu.accelMeta.available); a.put("name", mImu.accelMeta.name); a.put("vendor", mImu.accelMeta.vendor);
            a.put("max_range", mImu.accelMeta.maxRange); a.put("resolution", mImu.accelMeta.resolution); a.put("min_delay_us", mImu.accelMeta.minDelayUs);
            sensors.put("accelerometer", a);
            JSONObject g = new JSONObject();
            g.put("available", mImu.gyroMeta.available); g.put("name", mImu.gyroMeta.name); g.put("vendor", mImu.gyroMeta.vendor);
            g.put("max_range", mImu.gyroMeta.maxRange); g.put("resolution", mImu.gyroMeta.resolution); g.put("min_delay_us", mImu.gyroMeta.minDelayUs);
            sensors.put("gyroscope", g);
            imu.put("sensors", sensors);
        } catch (Throwable t) { Log.w(TAG, "refreshImuSummary: " + t); }
    }

    private void startImuSegment() {
        if (mCurrentSession == null || mImu == null) return;
        try {
            mImu.start();
            if (mImu.isRecording()) return;
            File f = mImu.startCsv(mCurrentSession.dir);
            if (f == null) {
                Log.e(TAG, "IMU_CSV_START_FAIL " + mImu.getCsvError());
                return;
            }
            final String base = f.getName().substring(0, f.getName().length() - 4);
            JSONObject seg = new JSONObject();
            seg.put("file", f.getName());
            seg.put("meta_file", base + ".meta.json");
            seg.put("state", "recording");
            seg.put("started_utc_ms", System.currentTimeMillis());
            seg.put("started_utc_iso", StudioMetadata.isoUtc(System.currentTimeMillis()));
            seg.put("started_elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
            JSONObject imu = mCurrentSession.manifest.optJSONObject("imu");
            if (imu == null) { imu = new JSONObject(); mCurrentSession.manifest.put("imu", imu); }
            JSONArray segs = imu.optJSONArray("segments");
            if (segs == null) { segs = new JSONArray(); imu.put("segments", segs); }
            segs.put(seg);
            refreshImuSummaryInManifest();
            mStore.saveManifest(mCurrentSession);
            mStore.addTimeline(mCurrentSession, "imu_segment_started", f.getName());
            Log.i(TAG, "IMU_SEGMENT_START file=" + f.getAbsolutePath() + " segments=" + segs.length());
        } catch (Throwable t) {
            Log.e(TAG, "startImuSegment: " + t);
        }
    }

    private void stopImuSegment(String reason) {
        if (mImu == null || !mImu.isRecording()) return;
        try {
            final File f = mImu.stopCsv();
            final long rows = mImu.getCsvRows();
            final long accel = mImu.getCsvAccelRows();
            final long gyro = mImu.getCsvGyroRows();
            final long first = mImu.getCsvFirstTimestampNs();
            final long last = mImu.getCsvLastTimestampNs();
            final double span = (first > 0 && last > first) ? (last - first) / 1e9 : 0.0;
            JSONObject seg = lastImuSegment();
            if (seg != null && f != null && f.getName().equals(seg.optString("file", ""))) {
                seg.put("state", "stopped");
                seg.put("stopped_utc_ms", System.currentTimeMillis());
                seg.put("stopped_utc_iso", StudioMetadata.isoUtc(System.currentTimeMillis()));
                seg.put("stopped_elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
                seg.put("rows", rows);
                seg.put("rows_accel", accel);
                seg.put("rows_gyro", gyro);
                seg.put("span_s", Math.round(span * 1000.0) / 1000.0);
                seg.put("rate_hz_accel", span > 0 ? Math.round(accel / span * 10.0) / 10.0 : 0.0);
                seg.put("rate_hz_gyro", span > 0 ? Math.round(gyro / span * 10.0) / 10.0 : 0.0);
                seg.put("error", mImu.getCsvError());
                seg.put("stop_reason", reason == null ? "" : reason);
            }
            refreshImuSummaryInManifest();
            if (mCurrentSession != null) {
                mStore.saveManifest(mCurrentSession);
                mStore.addTimeline(mCurrentSession, "imu_segment_stopped", (f == null ? "null" : f.getName()) + " rows=" + rows + " reason=" + reason);
            }
            Log.i(TAG, "IMU_SEGMENT_STOP file=" + (f == null ? "null" : f.getName()) + " rows=" + rows + " accel=" + accel + " gyro=" + gyro + " span=" + span + " reason=" + reason);
        } catch (Throwable t) {
            Log.e(TAG, "stopImuSegment: " + t);
        }
    }

    // =====================================================================
    // Permission flow (dark themed)
    // =====================================================================

    private boolean hasCameraPermission() {
        return checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED;
    }

    private void requestCameraPermission() {
        mPermissionAsked = true;
        updatePermissionUi();
        Log.i(TAG, "PERM request CAMERA");
        requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != REQ_CAMERA) return;
        final boolean granted = grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
        Log.i(TAG, "PERM result granted=" + granted + " results=" + java.util.Arrays.toString(grantResults));
        if (granted) {
            mPermissionDeniedOnce = false;
            updatePermissionUi();
            onCameraPermissionGranted();
        } else {
            mPermissionDeniedOnce = true;
            updatePermissionUi();
            showPermissionDialog();
        }
    }

    private void updatePermissionUi() {
        if (mPermissionStatus == null) return;
        final boolean granted = hasCameraPermission();
        if (mPermCard != null) mPermCard.setVisibility(granted ? View.GONE : View.VISIBLE);
        if (granted) {
            mPermissionStatus.setTextColor(color(R.color.studio_green));
            mPermissionStatus.setText("● CAMERA 已授权");
            mPermissionHelp.setText("相机预览与 JPEG 拍照可用。IMU 无需运行时权限；无存储/网络/位置等权限。");
            mRequestPermissionBtn.setVisibility(View.GONE);
            mOpenSettingsBtn.setVisibility(View.GONE);
        } else {
            final boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
            mPermissionStatus.setTextColor(color(R.color.studio_amber));
            if (mPermissionDeniedOnce && !rationale) {
                mPermissionStatus.setText("● 相机权限被拒绝 / 永久拒绝");
                mPermissionHelp.setText("影像实验室需要 CAMERA 运行时权限来预览与拍摄。请点“打开系统设置”→ 权限 → 相机 → 允许；返回后自动继续枚举并打开相机。");
            } else if (mPermissionDeniedOnce) {
                mPermissionStatus.setText("● 尚未授予 CAMERA（已拒绝一次）");
                mPermissionHelp.setText("相机权限仅用于本机预览与拍摄，照片/元数据/CSV 只保存在应用专属目录。可点“重新请求相机权限”，或到系统设置中开启。");
            } else {
                mPermissionStatus.setText("● 等待系统相机授权");
                mPermissionHelp.setText("首次进入需要 CAMERA 运行时权限用于预览与标定采集。IMU 无需权限；本应用不联网、不申请存储/麦克风/位置/相册权限。");
            }
            mRequestPermissionBtn.setVisibility(View.VISIBLE);
            mOpenSettingsBtn.setVisibility(View.VISIBLE);
        }
    }

    private AlertDialog darkDialog(String title, String message) {
        return new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle(title).setMessage(message).create();
    }

    private void showPermissionDialog() {
        if (isFinishing() || isDestroyed() || mPermissionDialogShowing) return;
        final boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
        final String message = rationale
                ? "相机预览和 JPEG 拍照需要 CAMERA 运行时权限。本应用只在本机采集照片、标定元数据与 IMU 数据，不联网、不申请存储/麦克风/位置/相册权限。\n\n点“重新请求”再次弹出系统授权，或到系统设置允许相机权限。"
                : "相机权限已被拒绝，系统可能不再弹出授权框。\n\n请点“打开系统设置”→ 权限 → 相机 → 允许；返回影像实验室后会自动继续枚举并打开相机。也可点“重新请求”再试一次。";
        final AlertDialog dialog = new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("需要 CAMERA 相机权限")
                .setMessage(message)
                .setPositiveButton("重新请求", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) { requestCameraPermission(); }
                })
                .setNeutralButton("打开系统设置", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) { openAppSettings(); }
                })
                .setNegativeButton("暂不", null)
                .create();
        dialog.setOnDismissListener(new DialogInterface.OnDismissListener() {
            @Override public void onDismiss(DialogInterface d) { mPermissionDialogShowing = false; }
        });
        mPermissionDialogShowing = true;
        try { dialog.show(); } catch (Throwable t) { mPermissionDialogShowing = false; Log.w(TAG, "showPermissionDialog: " + t); }
    }

    private void openAppSettings() {
        try {
            final Intent intent = new Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
                    Uri.fromParts("package", getPackageName(), null));
            intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK);
            startActivity(intent);
        } catch (Throwable t) {
            Log.w(TAG, "openAppSettings: " + t);
            toast("无法打开系统设置：" + t.getClass().getSimpleName());
        }
    }

    private void onCameraPermissionGranted() {
        if (!hasCameraPermission()) return;
        updatePermissionUi();
        if (!mEnumerationStarted) startCameraEnumeration();
        else if (mTab == 0) startPreviewIfReady();
    }

    // =====================================================================
    // Calibration profile flow
    // =====================================================================

    private void reevaluateCalibration(String cameraId) {
        mCalibEval = mCalibStore.evaluate(cameraId == null ? "" : cameraId);
        updateCalibrationUi();
        syncSessionMetadata();
        if (mTab == 2) refreshDiagnostics();
    }

    private void rescanCalibration() {
        final String cid = mSelectedEntry == null ? "" : mSelectedEntry.cameraId;
        reevaluateCalibration(cid);
        toast("标定档案：" + mCalibEval.stateLabel());
        Log.i(TAG, "CALIB_RESCAN camera=" + cid + " state=" + mCalibEval.state + " reason=" + mCalibEval.reason);
    }

    private void chooseCalibrationJson() {
        try {
            final Intent i = new Intent(Intent.ACTION_OPEN_DOCUMENT);
            i.addCategory(Intent.CATEGORY_OPENABLE);
            i.setType("*/*");
            i.putExtra(Intent.EXTRA_MIME_TYPES, new String[]{"application/json", "text/plain", "application/octet-stream"});
            startActivityForResult(i, REQ_IMPORT_JSON);
        } catch (Throwable t) {
            toast("无法打开系统文件选择器：" + t.getClass().getSimpleName());
        }
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode != REQ_IMPORT_JSON) return;
        if (resultCode != RESULT_OK || data == null || data.getData() == null) {
            toast("已取消导入");
            return;
        }
        final Uri uri = data.getData();
        try {
            final InputStream in = getContentResolver().openInputStream(uri);
            if (in == null) throw new IllegalStateException("openInputStream returned null");
            final ByteArrayOutputStream bos = new ByteArrayOutputStream();
            final byte[] buf = new byte[8192];
            int n;
            while ((n = in.read(buf)) > 0) bos.write(buf, 0, n);
            in.close();
            String name = uri.getLastPathSegment();
            CalibrationProfileStore.Profile p = mCalibStore.importBytes(bos.toByteArray(), name);
            rescanCalibration();
            toast("已导入：" + p.profileId + " · " + (p.state.equals(CalibrationProfileStore.STATE_FULL) ? "完整标定档案" : "仅相机内参"));
            Log.i(TAG, "CALIB_IMPORT uri=" + uri + " profile=" + p.profileId + " state=" + p.state);
        } catch (Throwable t) {
            Log.e(TAG, "CALIB_IMPORT_FAIL " + t);
            darkDialog("导入标定档案失败", "需要有效的标定 JSON：camera_id、intrinsics K/D；完整档案还需 extrinsics R/t（或四元数）。\n\n" + t.getMessage()).show();
        }
    }

    private void updateCalibrationUi() {
        if (mHeroTitle == null || mCalibEval == null) return;
        final CalibrationProfileStore.Evaluation e = mCalibEval;
        final int accent;
        switch (e.state) {
            case CalibrationProfileStore.STATE_FULL: accent = color(R.color.studio_green); break;
            case CalibrationProfileStore.STATE_PARTIAL: accent = color(R.color.studio_amber); break;
            default: accent = color(R.color.studio_muted); break;
        }
        mHeroChip.setText(e.shortChip());
        mHeroChip.setTextColor(accent);
        mHeroChip.setBackground(roundedWithStroke(mix(accent, color(R.color.studio_surface), 0.82f), dp(20), dp(1), mix(accent, color(R.color.studio_surface), 0.45f)));
        mHeroTitle.setText(e.stateLabel());
        mHeroTitle.setTextColor(e.state.equals(CalibrationProfileStore.STATE_NONE) ? color(R.color.studio_text) : accent);
        mHeroSub.setText(e.subtitle());
        mHeroSub.setTextColor(color(R.color.studio_muted));
        mHeroCard.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(24), dp(1), mix(accent, color(R.color.studio_surface), 0.55f)));
        mHeroMeta.setText(buildCalibrationMetaLine(e));
        mHeroDetails.setText(buildCalibrationDetails(e));
        mHeroDetails.setVisibility(mHeroExpanded ? View.VISIBLE : View.GONE);
        mHeroToggleBtn.setText(mHeroExpanded ? "收起标定详情" : "展开标定详情");
        if (mDiagText != null && mTab == 2) refreshDiagnostics();
    }

    private String buildCalibrationMetaLine(CalibrationProfileStore.Evaluation e) {
        final StringBuilder sb = new StringBuilder();
        sb.append("档案目录：").append(mCalibStore.getDir().getAbsolutePath()).append('\n');
        sb.append("扫描 ").append(e.scanned.size()).append(" 个档案 · 匹配 ").append(e.matchedCount).append(" 个");
        if (e.profile != null) {
            sb.append(" · 选用 ").append(e.profile.profileId);
            sb.append(" · 校验 ").append(e.profile.verified ? "已验证" : "未验证(" + e.profile.verification + ")");
        }
        sb.append("\n").append(e.reason);
        return sb.toString();
    }

    private String buildCalibrationDetails(CalibrationProfileStore.Evaluation e) {
        final StringBuilder sb = new StringBuilder();
        sb.append("【当前档案】\n").append(e.reason).append('\n');
        if (e.profile != null) {
            CalibrationProfileStore.Profile p = e.profile;
            sb.append("profile_id: ").append(p.profileId).append('\n');
            sb.append("file: ").append(p.fileName).append('\n');
            sb.append("camera_id: ").append(p.cameraId.isEmpty() ? "（缺失）" : p.cameraId).append('\n');
            sb.append("source: ").append(p.source.isEmpty() ? "未提供" : p.source).append('\n');
            sb.append("calibrated_at: ").append(p.calibratedAt.isEmpty() ? "未提供" : p.calibratedAt).append('\n');
            sb.append("verification: ").append(p.verification).append(" / verified=").append(p.verified).append('\n');
            sb.append("K/D 有效: ").append(p.hasIntrinsics).append(" · R/t 有效: ").append(p.hasExtrinsics)
                    .append(" · timeshift: ").append(p.hasTimeshift ? String.format(Locale.US, "%.6f s", p.timeshiftS) : "未提供").append('\n');
            if (p.hasIntrinsics) {
                sb.append("K = ").append(matrixText(p.K)).append('\n');
                sb.append("D = ").append(arrayText(p.D)).append('\n');
            }
            if (p.hasExtrinsics) {
                sb.append("R = ").append(matrixText(p.R)).append('\n');
                sb.append("t = ").append(arrayText(p.t)).append('\n');
                sb.append("q_xyzw = ").append(arrayText(p.quaternionXyzw)).append('\n');
                sb.append("约定：p_imu = R · p_cam + t；timeshift_s = t_imu − t_cam（由档案提供；仅记录，不做运行时时间对齐）\n");
            }
            if (!p.invalidReason.isEmpty()) sb.append("⚠ ").append(p.invalidReason).append('\n');
        }
        sb.append("\n【Camera2 出厂估算 — 仅参考，不是标定】\n");
        final JSONObject fe = StudioMetadata.factoryEstimate(mSelectedEntry);
        sb.append("available=").append(fe.optBoolean("available", false));
        if (fe.optBoolean("available", false)) {
            sb.append(String.format(Locale.US, "\nfx≈%.1f fy≈%.1f cx≈%.1f cy≈%.1f", fe.optDouble("fx"), fe.optDouble("fy"), fe.optDouble("cx"), fe.optDouble("cy")));
            sb.append(String.format(Locale.US, "\nf=%.2f mm · sensor %.2f×%.2f mm · active %s", fe.optDouble("focal_length_mm"), fe.optDouble("sensor_width_mm"), fe.optDouble("sensor_height_mm"), fe.opt("active_array")));
        } else sb.append(" · ").append(fe.optString("reason", ""));
        sb.append("\n").append(fe.optString("caveat", "")).append('\n');
        sb.append("\n【Camera2 device_reference — 非相机-IMU联合外参】\n");
        final JSONObject dr = StudioMetadata.deviceReference(mSelectedEntry);
        sb.append("is_camera_imu_joint_calibration=").append(dr.optBoolean("is_camera_imu_joint_calibration", false)).append('\n');
        sb.append("lens_pose_rotation=").append(String.valueOf(dr.opt("lens_pose_rotation"))).append('\n');
        sb.append("lens_pose_translation_m=").append(String.valueOf(dr.opt("lens_pose_translation_m"))).append('\n');
        sb.append("lens_pose_reference=").append(dr.optInt("lens_pose_reference", -1)).append(" (").append(dr.optString("lens_pose_reference_name", "?" )).append(")\n");
        sb.append("sensor_timestamp_source=").append(dr.optInt("timestamp_source", -1)).append(" (").append(dr.optString("timestamp_source_name", "?")).append(") realtime=").append(dr.optBoolean("realtime_timebase", false)).append('\n');
        sb.append(dr.optString("note", "")).append('\n');
        sb.append("\n【扫描到的档案】\n");
        if (e.scanned.isEmpty()) sb.append("（无）\n");
        for (CalibrationProfileStore.Profile p : e.scanned) {
            sb.append("• ").append(p.fileName).append(" · camera_id=").append(p.cameraId.isEmpty() ? "缺失" : p.cameraId)
                    .append(" · state=").append(p.state).append(" · ").append(p.invalidReason.isEmpty() ? "OK" : p.invalidReason).append('\n');
        }
        return sb.toString().trim();
    }

    private void syncSessionMetadata() {
        if (mCurrentSession == null) return;
        try {
            mCurrentSession.manifest.put("camera", StudioMetadata.cameraSpecs(mSelectedEntry));
            mCurrentSession.manifest.put("factory_estimate", StudioMetadata.factoryEstimate(mSelectedEntry));
            mCurrentSession.manifest.put("device_reference", StudioMetadata.deviceReference(mSelectedEntry));
            mCurrentSession.manifest.put("calibration_profile", StudioMetadata.calibrationInfo(mCalibEval));
            mStore.saveManifest(mCurrentSession);
            writeCalibrationSnapshot();
        } catch (Throwable t) { Log.w(TAG, "syncSessionMetadata: " + t); }
    }

    // =====================================================================
    // Camera2 enumeration
    // =====================================================================

    private void startCameraEnumeration() {
        if (!hasCameraPermission() || mEnumerationStarted) return;
        mEnumerationStarted = true;
        setCameraStatus("● 正在枚举 Camera2 相机（getCameraIdList / CameraCharacteristics）…", R.color.studio_teal);
        mCamSpecsText.setText("（枚举中…）");
        final Context appContext = getApplicationContext();
        mCameraHandler.post(new Runnable() {
            @Override public void run() {
                final CameraCatalog.Catalog cat = CameraCatalog.enumerate(appContext);
                runOnUiThread(new Runnable() {
                    @Override public void run() { if (!isFinishing() && !isDestroyed()) onCatalogReady(cat); }
                });
            }
        });
    }

    private void refreshCameras() {
        if (!hasCameraPermission()) { updatePermissionUi(); toast("请先授予相机权限"); return; }
        closeCamera();
        mCatalog = null;
        mSelectedEntry = null;
        mUiPendingCameraId = null;
        mEnumerationStarted = false;
        mCameraAdapter.clear();
        mCameraAdapter.notifyDataSetChanged();
        mCamSpecsText.setText("（正在刷新相机列表…）");
        mCamDetails.setText("");
        mCamFiltered.setText("");
        onCameraPermissionGranted();
    }

    private void onCatalogReady(final CameraCatalog.Catalog cat) {
        if (isFinishing() || isDestroyed()) return;
        mCatalog = cat;
        final String summary = "枚举 " + cat.allIds.size() + " 个 ID · 可用 " + cat.usable.size()
                + " · 过滤 " + cat.filtered.size() + " · 异常 " + cat.errors.size() + " · " + cat.elapsedMs + " ms";
        Log.i(TAG, "CATALOG " + summary);
        mSpinnerUpdating = true;
        mCameraAdapter.clear();
        for (CameraCatalog.Entry e : cat.usable) mCameraAdapter.add(CameraRanking.spinnerLabel(e.candidate));
        mCameraAdapter.notifyDataSetChanged();
        if (!cat.usable.isEmpty()) mCameraSpinner.setSelection(0);
        mSpinnerUpdating = false;
        mCamDetails.setText(buildAllCamerasText(cat));
        mCamFiltered.setText(cat.filtered.isEmpty() && cat.errors.isEmpty() ? "被过滤 / 不可用：无"
                : CameraCatalog.formatFilteredList(cat));
        mCamDetails.setVisibility(mCamDetailsExpanded ? View.VISIBLE : View.GONE);
        if (cat.usable.isEmpty()) {
            mSelectedEntry = null;
            mCamSpecsText.setText("无可用相机：所有枚举到的 Camera2 ID 均无可出图 JPEG 尺寸或被过滤。\n" + CameraCatalog.formatFilteredList(cat));
            setCameraStatus("● 未发现可出图相机（" + summary + "）", R.color.studio_red);
            mShutter.setEnabled(false);
            updateCalibrationUi();
            return;
        }
        mSelectedEntry = cat.usable.get(0);
        updateCameraSpecUi();
        reevaluateCalibration(mSelectedEntry.cameraId);
        setCameraStatus("● Camera2 枚举完成：" + summary + " · 推荐 ID " + mSelectedEntry.cameraId, R.color.studio_teal);
        mUiPendingCameraId = null;
        if (mTab == 0) startPreviewIfReady();
    }

    private String buildAllCamerasText(CameraCatalog.Catalog cat) {
        final StringBuilder sb = new StringBuilder();
        for (CameraCatalog.Entry e : cat.usable) {
            CameraRanking.Candidate c = e.candidate;
            sb.append(c.recommended ? "★ 推荐  " : "•  ").append("ID ").append(c.id).append(" · ")
                    .append(CameraRanking.facingName(c.facing)).append(" · ").append(CameraRanking.levelName(c.hardwareLevel)).append('\n');
            sb.append("   最大 JPEG ").append(c.maxJpegW).append('x').append(c.maxJpegH)
                    .append(String.format(Locale.US, "（%.1f MP，%d 种）", c.maxJpegPixels() / 1_000_000.0, c.jpegSizeCount))
                    .append(" · 35mm 等效 ").append(c.equivText).append('\n');
            sb.append(String.format(Locale.US, "   传感器 %.2f×%.2f mm · active %dx%d · f=%.2f mm · f/%.1f\n",
                    c.sensorWidthMm, c.sensorHeightMm, c.pixelArrayW, c.pixelArrayH,
                    c.focalLengthsMm.length > 0 ? c.focalLengthsMm[0] : 0.0, c.aperture));
            sb.append("   AF ").append(c.hasAf ? "✓" : "✗").append(" · 闪光 ").append(c.hasFlash ? "✓" : "✗")
                    .append(" · 预览 ").append(e.previewSize.getWidth()).append('x').append(e.previewSize.getHeight())
                    .append(" → 拍照 ").append(e.captureSize.getWidth()).append('x').append(e.captureSize.getHeight())
                    .append(String.format(Locale.US, " · 评分 %.0f\n", c.score));
            sb.append("   能力 ").append(c.capabilitiesText.isEmpty() ? "（未报告）" : c.capabilitiesText);
            if (e.physicalIds != null && !e.physicalIds.isEmpty()) sb.append(" · 物理ID ").append(e.physicalIds);
            sb.append(" · sensorOrient ").append(e.sensorOrientation).append("°\n");
            if (!e.unavailableReason.isEmpty()) sb.append("   ⚠ 最近打开失败：").append(e.unavailableReason).append('\n');
        }
        for (CameraCatalog.Filtered f : cat.filtered) sb.append("• ID ").append(f.cameraId).append(" 不可用：").append(f.reason).append('\n');
        for (String err : cat.errors) sb.append("• 异常：").append(err).append('\n');
        return sb.toString().trim();
    }

    private void updateCameraSpecUi() {
        if (mSelectedEntry == null) {
            mCamSpecsText.setText("（未选择相机）");
            return;
        }
        CameraCatalog.Entry e = mSelectedEntry;
        CameraRanking.Candidate c = e.candidate;
        final StringBuilder sb = new StringBuilder();
        sb.append(c.recommended ? "★ 推荐  " : "").append("ID ").append(c.id).append(" · ")
                .append(CameraRanking.facingName(c.facing)).append(" · ").append(CameraRanking.levelName(c.hardwareLevel)).append('\n');
        sb.append("35mm 等效 ").append(c.equivText).append(" · f/").append(Double.isNaN(c.aperture) ? "?" : String.format(Locale.US, "%.1f", c.aperture))
                .append(" · 最大 JPEG ").append(c.maxJpegW).append('x').append(c.maxJpegH).append('\n');
        sb.append("预览 ").append(e.previewSize.getWidth()).append('x').append(e.previewSize.getHeight())
                .append(" → 拍照 ").append(e.captureSize.getWidth()).append('x').append(e.captureSize.getHeight())
                .append(" · JPEG方向 ").append(computeJpegOrientationUi(e.sensorOrientation, e.candidate.facing == CameraRanking.FACING_BACK)).append("°");
        mCamSpecsText.setText(sb);
        if (mTab == 2) refreshDiagnostics();
    }

    private void onCameraSpinnerSelected(int position) {
        if (mSpinnerUpdating || mCatalog == null) return;
        if (position < 0 || position >= mCatalog.usable.size()) return;
        CameraCatalog.Entry entry = mCatalog.usable.get(position);
        if (mSelectedEntry != null && entry.cameraId.equals(mSelectedEntry.cameraId)) return;
        Log.i(TAG, "SELECT camera id=" + entry.cameraId);
        mUiPendingCameraId = null;
        closeCamera();
        mSelectedEntry = entry;
        updateCameraSpecUi();
        reevaluateCalibration(entry.cameraId);
        mCaptureStatus.setText("已选择相机 ID " + entry.cameraId + "，正在重新打开预览…");
        if (mTab == 0) startPreviewIfReady();
    }

    // =====================================================================
    // TextureView / Camera2 open / preview / close (adapted from v0.4)
    // =====================================================================

    private void onSurfaceAvailable(SurfaceTexture surfaceTexture, int width, int height) {
        mSurfaceAvailable = true;
        Log.i(TAG, "SURFACE available " + width + "x" + height);
        if (mSelectedEntry != null && hasCameraPermission() && mTab == 0) startPreviewIfReady();
    }

    private void startPreviewIfReady() {
        if (mTab != 0 || !hasCameraPermission() || mSelectedEntry == null || mCameraHandler == null) return;
        if (!mSurfaceAvailable || mTextureView == null || mTextureView.getSurfaceTexture() == null) {
            setCameraStatus("● 相机已选择 ID " + (mSelectedEntry == null ? "?" : mSelectedEntry.cameraId) + "；等待 TextureView 预览 Surface…", R.color.studio_muted);
            return;
        }
        if (mUiPendingCameraId != null) return;
        final CameraCatalog.Entry entry = mSelectedEntry;
        final Size pv = entry.previewSize;
        try { mTextureView.getSurfaceTexture().setDefaultBufferSize(pv.getWidth(), pv.getHeight()); } catch (Throwable t) { Log.w(TAG, "setDefaultBufferSize: " + t); }
        mUiPreviewSize = pv;
        configurePreviewTransform();
        final Surface surface;
        try { surface = new Surface(mTextureView.getSurfaceTexture()); } catch (Throwable t) { setCameraStatus("● 创建预览 Surface 失败：" + t, R.color.studio_red); return; }
        mUiPendingCameraId = entry.cameraId;
        mShutter.setEnabled(false);
        mShutterHint.setText("打开相机中…");
        mPreviewPlaceholder.setVisibility(View.VISIBLE);
        mPreviewPlaceholder.setText("OPENING CAMERA " + entry.cameraId + " …");
        mHudTopLeft.setVisibility(View.GONE);
        mHudTopRight.setVisibility(View.GONE);
        mHudBottom.setVisibility(View.GONE);
        setCameraStatus("● 正在打开 Camera2 设备 ID " + entry.cameraId + " …", R.color.studio_teal);
        Log.i(TAG, "OPEN_REQUEST id=" + entry.cameraId + " preview=" + pv + " jpeg=" + entry.captureSize);
        mCameraHandler.post(new Runnable() { @Override public void run() { openCameraInternal(entry, surface); } });
    }

    private void configurePreviewTransform() {
        if (mTextureView == null || mUiPreviewSize == null) return;
        final int viewWidth = mTextureView.getWidth(), viewHeight = mTextureView.getHeight();
        if (viewWidth == 0 || viewHeight == 0) return;
        final int rotation = getWindowManager().getDefaultDisplay().getRotation();
        final Matrix matrix = new Matrix();
        final RectF viewRect = new RectF(0, 0, viewWidth, viewHeight);
        final RectF bufferRect = new RectF(0, 0, mUiPreviewSize.getHeight(), mUiPreviewSize.getWidth());
        final float centerX = viewRect.centerX(), centerY = viewRect.centerY();
        if (rotation == Surface.ROTATION_90 || rotation == Surface.ROTATION_270) {
            bufferRect.offset(centerX - bufferRect.centerX(), centerY - bufferRect.centerY());
            matrix.setRectToRect(viewRect, bufferRect, Matrix.ScaleToFit.FILL);
            final float scale = Math.max((float) viewHeight / mUiPreviewSize.getHeight(), (float) viewWidth / mUiPreviewSize.getWidth());
            matrix.postScale(scale, scale, centerX, centerY);
            matrix.postRotate(90 * (rotation - 2), centerX, centerY);
        } else if (rotation == Surface.ROTATION_180) {
            matrix.postRotate(180, centerX, centerY);
        }
        mTextureView.setTransform(matrix);
    }

    private void closeCamera() {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        mPreviewLive = false;
        if (mShutter != null) { mShutter.setEnabled(false); mShutterHint.setText("预览待机"); }
        if (mPreviewPlaceholder != null) { mPreviewPlaceholder.setVisibility(View.VISIBLE); mPreviewPlaceholder.setText("PREVIEW STANDBY"); }
        if (mHudTopLeft != null) { mHudTopLeft.setVisibility(View.GONE); mHudTopRight.setVisibility(View.GONE); mHudBottom.setVisibility(View.GONE); }
        if (mCameraHandler != null) mCameraHandler.post(new Runnable() { @Override public void run() { closeCameraInternal(); } });
    }

    private void closeCameraInternal() {
        mCameraGeneration++;
        cancelOpenTimeoutLocked();
        cancelCaptureTimeoutLocked();
        cancelResultWaitLocked();
        mOpening = false;
        mCapturing = false;
        mPendingResult = null;
        mPendingImageBytes = null;
        if (mSession != null) { try { mSession.close(); } catch (Throwable t) { Log.w(TAG, "session.close: " + t); } mSession = null; }
        if (mDevice != null) { try { mDevice.close(); } catch (Throwable t) { Log.w(TAG, "device.close: " + t); } mDevice = null; }
        if (mJpegReader != null) { try { mJpegReader.close(); } catch (Throwable t) { Log.w(TAG, "reader.close: " + t); } mJpegReader = null; }
        if (mPreviewSurface != null) { try { mPreviewSurface.release(); } catch (Throwable t) { Log.w(TAG, "surface.release: " + t); } mPreviewSurface = null; }
        mActiveEntry = null; mActivePreviewSize = null; mActiveJpegSize = null; mActiveCameraId = "";
        mActiveFacingBack = false; mActiveHasFlash = false; mActiveSupportsContinuousAf = false;
    }

    private void cancelOpenTimeoutLocked() { if (mOpenTimeoutRunnable != null) { mCameraHandler.removeCallbacks(mOpenTimeoutRunnable); mOpenTimeoutRunnable = null; } }
    private void cancelCaptureTimeoutLocked() { if (mCaptureTimeoutRunnable != null) { mCameraHandler.removeCallbacks(mCaptureTimeoutRunnable); mCaptureTimeoutRunnable = null; } }
    private void cancelResultWaitLocked() { if (mResultWaitRunnable != null) { mCameraHandler.removeCallbacks(mResultWaitRunnable); mResultWaitRunnable = null; } }

    private void onCameraOpenFailed(final String cameraId, final String msg) {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        mPreviewLive = false;
        mShutter.setEnabled(false);
        mShutterHint.setText("预览待机");
        mPreviewPlaceholder.setVisibility(View.VISIBLE);
        mPreviewPlaceholder.setText("CAMERA ERROR");
        mHudTopLeft.setVisibility(View.GONE); mHudTopRight.setVisibility(View.GONE); mHudBottom.setVisibility(View.GONE);
        setCameraStatus("● 相机打开失败（ID " + cameraId + "）：" + msg, R.color.studio_red);
        mCaptureStatus.setText("● 相机未就绪：" + msg);
        markCameraFailure(cameraId, msg);
    }

    private void onCameraUnexpectedlyClosed(final String cameraId, final String msg) {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        mPreviewLive = false;
        mShutter.setEnabled(false);
        mShutterHint.setText("预览待机");
        setCameraStatus("● 相机连接中断（ID " + cameraId + "）：" + msg, R.color.studio_red);
        markCameraFailure(cameraId, msg);
        Log.w(TAG, "CAMERA_CLOSED id=" + cameraId + " msg=" + msg);
    }

    private void markCameraFailure(final String cameraId, final String reason) {
        if (mCatalog == null) return;
        for (CameraCatalog.Entry e : mCatalog.usable) if (e.cameraId.equals(cameraId)) e.unavailableReason = reason;
        mCamDetails.setText(buildAllCamerasText(mCatalog));
        Log.e(TAG, "CAMERA_OPEN_FAIL id=" + cameraId + " reason=" + reason);
    }

    private void onCameraReady(final String cameraId, final Size preview, final Size jpeg, final int sensorOrientation) {
        if (mSelectedEntry == null || !mSelectedEntry.cameraId.equals(cameraId) || mTab != 0) return;
        mUiPendingCameraId = cameraId;
        mUiPreviewSize = preview;
        mPreviewLive = true;
        mFrameCounter = 0;
        mFpsWindowStartNs = SystemClock.elapsedRealtimeNanos();
        mFps = 0.0;
        mShutter.setEnabled(true);
        mShutterHint.setText("按下快门 · 采集一张");
        mCaptureStatus.setText("● 相机就绪 · 按下快门采集；JPEG + sidecar + 自动 IMU 记录");
        mPreviewPlaceholder.setVisibility(View.GONE);
        mHudTopLeft.setText("● LIVE   CAM " + cameraId + " · " + CameraRanking.facingName(mSelectedEntry.candidate.facing)
                + " · " + mSelectedEntry.candidate.equivText + " eq");
        mHudTopLeft.setVisibility(View.VISIBLE);
        mHudTopRight.setText("FPS —");
        mHudTopRight.setVisibility(View.VISIBLE);
        mHudBottom.setVisibility(View.VISIBLE);
        updateHudBottom();
        configurePreviewTransform();
        setCameraStatus("● Camera2 ID " + cameraId + " · LIVE 预览 " + preview.getWidth() + "x" + preview.getHeight()
                + " → JPEG " + jpeg.getWidth() + "x" + jpeg.getHeight() + " · sensorOrient " + sensorOrientation + "°", R.color.studio_teal);
        Log.i(TAG, "CAMERA_READY id=" + cameraId + " preview=" + preview + " jpeg=" + jpeg + " sensorOrientation=" + sensorOrientation);
    }

    private void openCameraInternal(final CameraCatalog.Entry entry, final Surface previewSurface) {
        closeCameraInternal();
        final int gen = ++mCameraGeneration;
        final String cid = entry.cameraId;
        mActiveEntry = entry; mActiveCameraId = cid;
        mActivePreviewSize = entry.previewSize; mActiveJpegSize = entry.captureSize;
        mPreviewSurface = previewSurface;
        mActiveSensorOrientation = entry.sensorOrientation;
        mActiveFacingBack = entry.candidate.facing == CameraRanking.FACING_BACK;
        mActiveHasFlash = entry.candidate.hasFlash;
        mActiveSupportsContinuousAf = false;
        try {
            final int[] af = entry.characteristics.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
            if (af != null) for (int m : af) if (m == CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE) mActiveSupportsContinuousAf = true;
        } catch (Throwable ignored) {}
        try {
            mJpegReader = ImageReader.newInstance(entry.captureSize.getWidth(), entry.captureSize.getHeight(), ImageFormat.JPEG, 2);
            mJpegReader.setOnImageAvailableListener(mJpegAvailableListener, mCameraHandler);
        } catch (Throwable t) {
            final String msg = "ImageReader 创建失败: " + describe(t);
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
            closeCameraInternal();
            return;
        }
        mOpening = true;
        mOpenTimeoutRunnable = new Runnable() {
            @Override public void run() {
                if (gen == mCameraGeneration && mOpening) {
                    final String msg = "打开相机超时（" + OPEN_TIMEOUT_MS + " ms）";
                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                    closeCameraInternal();
                }
            }
        };
        mCameraHandler.postDelayed(mOpenTimeoutRunnable, OPEN_TIMEOUT_MS);
        try {
            mCameraManager.openCamera(cid, new CameraDevice.StateCallback() {
                @Override public void onOpened(final CameraDevice camera) {
                    if (gen != mCameraGeneration) { try { camera.close(); } catch (Throwable ignored) {} return; }
                    cancelOpenTimeoutLocked();
                    mOpening = false;
                    mDevice = camera;
                    Log.i(TAG, "CAMERA_DEVICE_OPENED id=" + cid + " gen=" + gen);
                    try {
                        final List<Surface> outputs = new ArrayList<>();
                        outputs.add(mPreviewSurface);
                        outputs.add(mJpegReader.getSurface());
                        camera.createCaptureSession(outputs, new CameraCaptureSession.StateCallback() {
                            @Override public void onConfigured(final CameraCaptureSession session) {
                                if (gen != mCameraGeneration) { try { session.close(); } catch (Throwable ignored) {} return; }
                                mSession = session;
                                try {
                                    final CaptureRequest.Builder preview = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                    preview.addTarget(mPreviewSurface);
                                    preview.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                                    preview.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                                    if (mActiveSupportsContinuousAf) preview.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
                                    session.setRepeatingRequest(preview.build(), mNoopCaptureCallback, mCameraHandler);
                                    final Size pv = mActivePreviewSize, jp = mActiveJpegSize;
                                    final int so = mActiveSensorOrientation;
                                    Log.i(TAG, "CAMERA_SESSION_CONFIGURED id=" + cid + " preview=" + pv + " jpeg=" + jp);
                                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraReady(cid, pv, jp, so); } });
                                } catch (Throwable t) {
                                    final String msg = "启动预览失败: " + describe(t);
                                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                                    closeCameraInternal();
                                }
                            }
                            @Override public void onConfigureFailed(final CameraCaptureSession session) {
                                if (gen != mCameraGeneration) return;
                                final String msg = "createCaptureSession onConfigureFailed（预览+JPEG 组合）";
                                runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                                closeCameraInternal();
                            }
                            @Override public void onClosed(final CameraCaptureSession session) { }
                        }, mCameraHandler);
                    } catch (Throwable t) {
                        final String msg = "createCaptureSession: " + describe(t);
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                        closeCameraInternal();
                    }
                }
                @Override public void onDisconnected(final CameraDevice camera) {
                    try { camera.close(); } catch (Throwable ignored) {}
                    if (gen != mCameraGeneration) return;
                    cancelOpenTimeoutLocked();
                    final String msg = "相机被系统断开（onDisconnected）";
                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraUnexpectedlyClosed(cid, msg); } });
                    closeCameraInternal();
                }
                @Override public void onError(final CameraDevice camera, final int error) {
                    try { camera.close(); } catch (Throwable ignored) {}
                    if (gen != mCameraGeneration) return;
                    cancelOpenTimeoutLocked();
                    final String msg = "CameraDevice onError code=" + error;
                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                    closeCameraInternal();
                }
            }, mCameraHandler);
        } catch (SecurityException e) {
            final String msg = "SecurityException（无 CAMERA 权限或权限被撤回）: " + e.getMessage();
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
            closeCameraInternal();
        } catch (CameraAccessException e) {
            final String msg = "CameraAccessException code=" + e.getReason() + ": " + e.getMessage();
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
            closeCameraInternal();
        } catch (Throwable t) {
            final String msg = "openCamera: " + describe(t);
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
            closeCameraInternal();
        }
    }

    private final CameraCaptureSession.CaptureCallback mNoopCaptureCallback = new CameraCaptureSession.CaptureCallback() {
        @Override public void onCaptureFailed(CameraCaptureSession session, CaptureRequest request, CaptureFailure failure) {
            Log.w(TAG, "preview onCaptureFailed reason=" + failure.getReason());
        }
    };

    private int computeJpegOrientationLocked() {
        int rot = 0;
        try { rot = getWindowManager().getDefaultDisplay().getRotation(); } catch (Throwable ignored) {}
        return computeJpegOrientationUi(mActiveSensorOrientation, rot, mActiveFacingBack);
    }

    private int computeJpegOrientationUi(int sensorOrientation, boolean facingBack) {
        int rot = 0;
        try { rot = getWindowManager().getDefaultDisplay().getRotation(); } catch (Throwable ignored) {}
        return computeJpegOrientationUi(sensorOrientation, rot, facingBack);
    }

    private static int computeJpegOrientationUi(int sensorOrientation, int deviceRotation, boolean facingBack) {
        int degrees = 0;
        switch (deviceRotation) {
            case Surface.ROTATION_90: degrees = 90; break;
            case Surface.ROTATION_180: degrees = 180; break;
            case Surface.ROTATION_270: degrees = 270; break;
            default: degrees = 0; break;
        }
        return facingBack ? ((sensorOrientation - degrees + 360) % 360) : ((sensorOrientation + degrees) % 360);
    }

    // =====================================================================
    // Capture pipeline: JPEG + TotalCaptureResult + IMU + sidecar
    // =====================================================================

    private static final class PhotoCapture {
        byte[] jpeg;
        int width, height;
        long imageTimestampNs;
        long captureUtcMs;
        long captureElapsedRealtimeNs;
        long captureNanoTime;
        int requestedJpegOrientation;
        String sessionId;
        String cameraId;
        JSONObject cameraSpecs;
        JSONObject characteristicsHint;
        JSONObject factoryEstimate;
        JSONObject deviceReference;
        JSONObject captureResult;
        JSONObject calibrationSnapshot;
        JSONObject calibrationInfo;
        JSONObject imuNearest;
        long sensorTimestampNs = -1L;
        boolean cameraRealtime = false;
        int timestampSource = -1;
    }

    private void captureStill() {
        if (!hasCameraPermission()) { updatePermissionUi(); return; }
        if (mTab != 0 || mUiPendingCameraId == null) { toast("相机尚未就绪"); return; }
        if (mPhotoSaving || mCapturing) { toast("上一张正在保存"); return; }
        if (!mShutter.isEnabled()) return;
        ensureSessionRecordingForCapture();
        mPhotoSaving = true;
        mShutter.setEnabled(false);
        mShutterHint.setText("CAPTURE…");
        mCaptureStatus.setText("● 正在拍照：等待 JPEG + TotalCaptureResult + sidecar…");
        Log.i(TAG, "CAPTURE_REQUEST camera=" + mUiPendingCameraId + " session=" + (mCurrentSession == null ? "null" : mCurrentSession.id));
        mCameraHandler.post(new Runnable() { @Override public void run() { captureStillInternal(); } });
    }

    private void captureStillInternal() {
        final int gen = mCameraGeneration;
        final String cid = mActiveCameraId;
        if (mDevice == null || mSession == null || mJpegReader == null) {
            failCaptureUi("相机/会话未就绪");
            return;
        }
        if (mCapturing || mOpening) { failCaptureUi("上一次拍照尚未完成"); return; }
        mCapturing = true;
        mPendingResult = null;
        mPendingImageBytes = null;
        mPendingResultWaitExpired = false;
        mPendingCaptureUtcMs = System.currentTimeMillis();
        mPendingCaptureElapsedNs = SystemClock.elapsedRealtimeNanos();
        mPendingCaptureNanoTime = System.nanoTime();
        mPendingJpegOrientation = computeJpegOrientationLocked();
        try {
            final CaptureRequest.Builder b = mDevice.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            b.addTarget(mJpegReader.getSurface());
            b.set(CaptureRequest.JPEG_ORIENTATION, mPendingJpegOrientation);
            b.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
            b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
            b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
            if (mActiveSupportsContinuousAf) b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            if (mActiveHasFlash) b.set(CaptureRequest.FLASH_MODE, CaptureRequest.FLASH_MODE_OFF);
            mCaptureTimeoutRunnable = new Runnable() {
                @Override public void run() {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false; mPendingResult = null; mPendingImageBytes = null;
                        cancelResultWaitLocked();
                        final String msg = "拍照超时（" + CAPTURE_TIMEOUT_MS + " ms 未收齐 JPEG/result）";
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onPhotoFailed(msg); } });
                    }
                }
            };
            mCameraHandler.postDelayed(mCaptureTimeoutRunnable, CAPTURE_TIMEOUT_MS);
            Log.i(TAG, "CAPTURE_SUBMIT id=" + cid + " jpegOrientation=" + mPendingJpegOrientation + " quality=95");
            mSession.capture(b.build(), new CameraCaptureSession.CaptureCallback() {
                @Override public void onCaptureCompleted(CameraCaptureSession session, CaptureRequest request, TotalCaptureResult result) {
                    if (gen != mCameraGeneration || !mCapturing) return;
                    mPendingResult = result;
                    Log.i(TAG, "CAPTURE_RESULT_ARRIVED sensor_ts=" + (result == null ? "null" : String.valueOf(result.get(CaptureResult.SENSOR_TIMESTAMP))) + " imageArrived=" + (mPendingImageBytes != null));
                    if (mPendingImageBytes != null) finishCapture(gen);
                }
                @Override public void onCaptureFailed(CameraCaptureSession session, CaptureRequest request, CaptureFailure failure) {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false; cancelCaptureTimeoutLocked(); cancelResultWaitLocked();
                        final String msg = "CaptureFailed reason=" + failure.getReason();
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onPhotoFailed(msg); } });
                    }
                }
                @Override public void onCaptureSequenceAborted(CameraCaptureSession session, int sequenceId) {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false; cancelCaptureTimeoutLocked(); cancelResultWaitLocked();
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onPhotoFailed("CaptureSequenceAborted"); } });
                    }
                }
            }, mCameraHandler);
        } catch (Throwable t) {
            mCapturing = false; cancelCaptureTimeoutLocked(); cancelResultWaitLocked();
            failCaptureUi("capture: " + describe(t));
        }
    }

    private void failCaptureUi(final String msg) {
        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onPhotoFailed(msg); } });
    }

    private final ImageReader.OnImageAvailableListener mJpegAvailableListener = new ImageReader.OnImageAvailableListener() {
        @Override public void onImageAvailable(final ImageReader reader) { handleJpegAvailable(reader); }
    };

    private void handleJpegAvailable(final ImageReader reader) {
        Image image = null;
        byte[] data = null;
        int w = 0, h = 0;
        long imageTs = 0L;
        try {
            image = reader.acquireNextImage();
            if (image == null) return;
            w = image.getWidth(); h = image.getHeight(); imageTs = image.getTimestamp();
            final java.nio.ByteBuffer buffer = image.getPlanes()[0].getBuffer();
            data = new byte[buffer.remaining()];
            buffer.get(data);
        } catch (Throwable t) {
            Log.e(TAG, "JPEG acquire: " + t);
        } finally {
            if (image != null) { try { image.close(); } catch (Throwable ignored) {} }
        }
        if (data == null || data.length < 1024) {
            if (mCapturing) { mCapturing = false; cancelResultWaitLocked(); cancelCaptureTimeoutLocked(); failCaptureUi("JPEG 数据为空或过小"); }
            return;
        }
        if (!mCapturing) {
            Log.w(TAG, "JPEG arrived with no pending capture; ignoring bytes=" + data.length);
            return;
        }
        mPendingImageBytes = data;
        mPendingImageW = w; mPendingImageH = h; mPendingImageTimestampNs = imageTs;
        Log.i(TAG, "JPEG_RECEIVED bytes=" + data.length + " " + w + "x" + h + " imageTs=" + imageTs
                + " resultArrived=" + (mPendingResult != null));
        if (mPendingResult != null) {
            finishCapture(mCameraGeneration);
        } else {
            mResultWaitRunnable = new Runnable() {
                @Override public void run() {
                    if (mCapturing && mPendingImageBytes != null && mPendingResult == null) {
                        Log.w(TAG, "CAPTURE_RESULT_WAIT_EXPIRED after " + RESULT_WAIT_MS + " ms");
                        mPendingResultWaitExpired = true;
                        finishCapture(mCameraGeneration);
                    }
                }
            };
            mCameraHandler.postDelayed(mResultWaitRunnable, RESULT_WAIT_MS);
        }
    }

    private void finishCapture(final int gen) {
        if (gen != mCameraGeneration || !mCapturing) return;
        cancelCaptureTimeoutLocked();
        cancelResultWaitLocked();
        mCapturing = false;
        final byte[] bytes = mPendingImageBytes;
        final TotalCaptureResult result = mPendingResult;
        final long imgTs = mPendingImageTimestampNs;
        final int w = mPendingImageW, h = mPendingImageH;
        final long utc = mPendingCaptureUtcMs;
        final long elapsedNs = mPendingCaptureElapsedNs;
        final long nanoT = mPendingCaptureNanoTime;
        final int orientation = mPendingJpegOrientation;
        final boolean resultMissing = mPendingResultWaitExpired;
        mPendingImageBytes = null;
        mPendingResult = null;
        mPendingResultWaitExpired = false;
        if (bytes == null) { failCaptureUi("JPEG 数据丢失"); return; }

        final PhotoCapture pc = new PhotoCapture();
        pc.jpeg = bytes; pc.width = w; pc.height = h; pc.imageTimestampNs = imgTs;
        pc.captureUtcMs = utc; pc.captureElapsedRealtimeNs = elapsedNs; pc.captureNanoTime = nanoT;
        pc.requestedJpegOrientation = orientation;
        pc.sessionId = mCurrentSession == null ? "" : mCurrentSession.id;
        pc.cameraId = mActiveCameraId;
        pc.cameraSpecs = StudioMetadata.cameraSpecs(mActiveEntry);
        pc.factoryEstimate = StudioMetadata.factoryEstimate(mActiveEntry);
        pc.deviceReference = StudioMetadata.deviceReference(mActiveEntry);
        pc.captureResult = StudioMetadata.captureResult(resultMissing ? null : result, orientation);
        pc.sensorTimestampNs = result != null && result.get(CaptureResult.SENSOR_TIMESTAMP) != null
                ? result.get(CaptureResult.SENSOR_TIMESTAMP) : -1L;
        pc.timestampSource = mActiveEntry == null ? -1 : mActiveEntry.timestampSource;
        pc.cameraRealtime = StudioMetadata.realtimeTimebase(pc.timestampSource);
        pc.calibrationSnapshot = StudioMetadata.sessionCalibrationSnapshot(mCalibEval, mActiveEntry, BuildConfig.VERSION_NAME, BuildConfig.VERSION_CODE);
        pc.calibrationInfo = StudioMetadata.calibrationInfo(mCalibEval);
        pc.imuNearest = StudioMetadata.imuNearest(mImu.snapshot(),
                pc.sensorTimestampNs >= 0 ? pc.sensorTimestampNs : null, pc.cameraRealtime, elapsedNs);

        final StudioSession session = mCurrentSession;
        runOnUiThread(new Runnable() {
            @Override public void run() { if (!isFinishing() && !isDestroyed()) mCaptureStatus.setText("● 已捕获 JPEG + CaptureResult，正在写入 sidecar / 更新 manifest…"); }
        });
        mIoExecutor.execute(new Runnable() {
            @Override public void run() {
                try {
                    final File sessionDir = session.dir;
                    final String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date(pc.captureUtcMs));
                    final String base = "IMG_" + stamp + "_cam" + sanitize(pc.cameraId);
                    File jpg = new File(sessionDir, base + ".jpg");
                    int n = 2;
                    while (jpg.exists()) jpg = new File(sessionDir, base + "_" + (n++) + ".jpg");
                    final String photoName = jpg.getName();
                    final File sidecarFile = new File(sessionDir, StudioSessionStore.sidecarName(photoName));
                    FileOutputStream fos = new FileOutputStream(jpg);
                    try { fos.write(pc.jpeg); fos.flush(); } finally { fos.close(); }
                    final int exif = readExifOrientation(jpg);
                    final long bytes = jpg.length();
                    final String sha = StudioSessionStore.sha256(jpg);
                    final long savedUtc = System.currentTimeMillis();
                    final JSONObject sidecar = buildSidecarJson(pc, session, photoName, jpg, sidecarFile, bytes, sha, exif, savedUtc);
                    StudioSessionStore.writeJson(sidecarFile, sidecar);
                    final JSONObject entry = new JSONObject();
                    entry.put("photo_file", photoName);
                    entry.put("sidecar_file", sidecarFile.getName());
                    entry.put("bytes", bytes);
                    entry.put("sha256", sha);
                    entry.put("width", pc.width);
                    entry.put("height", pc.height);
                    entry.put("exif_orientation", exif);
                    entry.put("captured_at_utc_ms", pc.captureUtcMs);
                    entry.put("captured_at_utc_iso", StudioMetadata.isoUtc(pc.captureUtcMs));
                    entry.put("image_timestamp_ns", pc.imageTimestampNs);
                    entry.put("sensor_timestamp_ns", pc.sensorTimestampNs >= 0 ? pc.sensorTimestampNs : JSONObject.NULL);
                    entry.put("camera_id", pc.cameraId);
                    entry.put("calibration_state", mCalibEval.state);
                    entry.put("profile_id", mCalibEval.profile == null ? JSONObject.NULL : mCalibEval.profile.profileId);
                    entry.put("imu_nearest_available", pc.imuNearest.optBoolean("available", false));
                    entry.put("imu_nearest", pc.imuNearest);
                    entry.put("sidecar_schema", "xunjing.photo_sidecar.v1");
                    session.manifest.put("state", "recording");
                    mStore.addPhoto(session, entry);
                    mStore.addTimeline(session, "photo_saved", photoName + " bytes=" + bytes + " calibration=" + mCalibEval.state);
                    Log.i(TAG, "PHOTO_SAVED photo=" + jpg.getAbsolutePath() + " sidecar=" + sidecarFile.getName()
                            + " bytes=" + bytes + " exif=" + exif + " calib=" + mCalibEval.state + " sha=" + sha);
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            if (!isFinishing() && !isDestroyed()) onPhotoSaved(session, photoName, bytes, pc.width, pc.height);
                        }
                    });
                } catch (Throwable t) {
                    Log.e(TAG, "PHOTO_SAVE_FAIL", t);
                    final String msg = "保存照片/sidecar 失败: " + describe(t);
                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onPhotoFailed(msg); } });
                }
            }
        });
    }

    private static int readExifOrientation(File jpg) {
        try {
            ExifInterface ex = new ExifInterface(jpg.getAbsolutePath());
            return ex.getAttributeInt(ExifInterface.TAG_ORIENTATION, ExifInterface.ORIENTATION_NORMAL);
        } catch (Throwable t) {
            return -1;
        }
    }

    private static int exifDegrees(int exif) {
        switch (exif) {
            case ExifInterface.ORIENTATION_ROTATE_90: return 90;
            case ExifInterface.ORIENTATION_ROTATE_180: return 180;
            case ExifInterface.ORIENTATION_ROTATE_270: return 270;
            case ExifInterface.ORIENTATION_NORMAL: return 0;
            default: return -1;
        }
    }

    private JSONObject buildSidecarJson(PhotoCapture pc, StudioSession session, String photoName, File jpg,
                                        File sidecarFile, long bytes, String sha, int exif, long savedUtc) {
        JSONObject o = new JSONObject();
        try {
            o.put("schema", "xunjing.photo_sidecar.v1");
            o.put("sidecar_version", "1.0");
            o.put("session_id", session.id);
            o.put("photo_file", photoName);
            o.put("sidecar_file", sidecarFile.getName());
            o.put("saved_utc_ms", savedUtc);
            o.put("saved_utc_iso", StudioMetadata.isoUtc(savedUtc));
            JSONObject photo = new JSONObject();
            photo.put("file", photoName);
            photo.put("bytes", bytes);
            photo.put("sha256", sha);
            photo.put("width", pc.width);
            photo.put("height", pc.height);
            photo.put("exif_orientation", exif);
            photo.put("exif_orientation_degrees", exifDegrees(exif));
            photo.put("jpeg_orientation_requested", pc.requestedJpegOrientation);
            photo.put("captured_at_utc_ms", pc.captureUtcMs);
            photo.put("captured_at_utc_iso", StudioMetadata.isoUtc(pc.captureUtcMs));
            o.put("photo", photo);
            o.put("device", StudioMetadata.deviceInfo(BuildConfig.VERSION_NAME, BuildConfig.VERSION_CODE));
            o.put("camera", pc.cameraSpecs);
            o.put("camera_characteristics", pc.cameraSpecs);
            o.put("factory_estimate", pc.factoryEstimate);
            o.put("device_reference", pc.deviceReference);
            o.put("capture_result", pc.captureResult);
            JSONObject image = new JSONObject();
            image.put("timestamp_ns", pc.imageTimestampNs);
            image.put("width", pc.width);
            image.put("height", pc.height);
            image.put("exif_orientation", exif);
            image.put("exif_orientation_degrees", exifDegrees(exif));
            o.put("image", image);
            JSONObject tb = new JSONObject();
            tb.put("sensor_timestamp_source", pc.timestampSource);
            tb.put("sensor_timestamp_source_name", StudioMetadata.timestampSourceName(pc.timestampSource));
            tb.put("realtime_timebase", pc.cameraRealtime);
            tb.put("sensor_timestamp_ns", pc.sensorTimestampNs >= 0 ? pc.sensorTimestampNs : JSONObject.NULL);
            tb.put("image_timestamp_ns", pc.imageTimestampNs);
            tb.put("sensor_minus_image_timestamp_ns", pc.sensorTimestampNs >= 0 ? pc.sensorTimestampNs - pc.imageTimestampNs : JSONObject.NULL);
            tb.put("capture_utc_ms", pc.captureUtcMs);
            tb.put("capture_utc_iso", StudioMetadata.isoUtc(pc.captureUtcMs));
            tb.put("capture_elapsed_realtime_ns", pc.captureElapsedRealtimeNs);
            tb.put("capture_nano_time", pc.captureNanoTime);
            tb.put("note", "Camera SENSOR_TIMESTAMP and Image.getTimestamp are device-reported ns; realtime_timebase=true means REALTIME (SensorEvent timebase) so directly comparable to IMU timestamps. Otherwise do not subtract across timebases without alignment.");
            o.put("timebase", tb);
            JSONObject cal = new JSONObject(pc.calibrationInfo.toString());
            cal.put("profile_snapshot_file", "calibration_profile_snapshot.json");
            cal.put("snapshot_at_capture_state", mCalibEval.state);
            o.put("calibration", cal);
            o.put("calibration_profile_snapshot", pc.calibrationSnapshot);
            o.put("imu_nearest", pc.imuNearest);
            o.put("notes", new JSONArray()
                    .put("sidecar follows the JPEG; deleting the JPEG in Studio also deletes this sidecar and updates manifest/ZIP")
                    .put("factory_estimate and device_reference are reference only; calibration state comes solely from imported profiles (K/D + camera-IMU R/t)"));
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }

    private void onPhotoSaved(final StudioSession session, final String photoName, final long bytes, final int w, final int h) {
        mPhotoSaving = false;
        mShutterHint.setText(mUiPendingCameraId != null ? "按下快门 · 采集一张" : "预览待机");
        if (mUiPendingCameraId != null) mShutter.setEnabled(true);
        mCaptureStatus.setText("● 已保存：" + photoName + " · " + String.format(Locale.US, "%.1f KB", bytes / 1024.0)
                + " · " + w + "x" + h + " + sidecar · 标定状态 " + mCalibEval.state);
        updateSessionUi();
        updateHudBottom();
        if (mTab == 1) refreshGallery();
        if (mTab == 2) refreshDiagnostics();
        Log.i(TAG, "PHOTO_UI_SAVED session=" + session.id + " photo=" + photoName + " count=" + session.photoCount()
                + " bytes=" + bytes + " wh=" + w + "x" + h);
    }

    private void onPhotoFailed(final String msg) {
        mPhotoSaving = false;
        mShutterHint.setText(mUiPendingCameraId != null ? "按下快门 · 采集一张" : "预览待机");
        if (mUiPendingCameraId != null) mShutter.setEnabled(true);
        mCaptureStatus.setText("● 拍照失败：" + msg);
        Log.e(TAG, "CAPTURE_FAIL " + msg);
    }

    // =====================================================================
    // Session finalize / continue / new / zip
    // =====================================================================

    private void ensureSessionRecordingForCapture() {
        if (mCurrentSession == null) { createNewSessionInternal(true); return; }
        if ("completed".equals(mCurrentSession.state())) {
            continueSession();
        } else if (mImu != null && !mImu.isRecording()) {
            startImuSegment();
        }
    }

    private void continueSession() {
        if (mCurrentSession == null) return;
        try {
            mCurrentSession.manifest.put("state", "recording");
            mCurrentSession.manifest.put("continued_utc_ms", System.currentTimeMillis());
            mStore.addTimeline(mCurrentSession, "session_continued", "继续拍摄");
            startImuSegment();
            saveCurrentSessionQuietly();
            updateSessionUi();
            if (mTab == 2) refreshDiagnostics();
            Log.i(TAG, "SESSION_CONTINUED id=" + mCurrentSession.id);
            toast("继续拍摄 · IMU 自动记录已恢复");
        } catch (Throwable t) { Log.w(TAG, "continueSession: " + t); }
    }

    private void saveCurrentSessionQuietly() {
        if (mCurrentSession != null) {
            refreshImuSummaryInManifest();
            mStore.saveManifest(mCurrentSession);
        }
    }

    private void finalizeCurrentSession() {
        if (mCurrentSession == null) return;
        if (mPhotoSaving) { toast("正在保存照片，请稍候"); return; }
        if (mZipBusy) { toast("正在打包标定包，请稍候"); return; }
        final StudioSession s = mCurrentSession;
        if ("completed".equals(s.state())) {
            rebuildZipFor(s, "重新整理");
            return;
        }
        stopImuSegment("finalize");
        try {
            final long now = System.currentTimeMillis();
            s.manifest.put("state", "completed");
            s.manifest.put("finalized_utc_ms", now);
            s.manifest.put("finalized_utc_iso", StudioMetadata.isoUtc(now));
            s.manifest.put("finalized_elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
            mStore.addTimeline(s, "session_finalized", "完成整理：停止 IMU，写 manifest，生成 ZIP");
            mStore.saveManifest(s);
        } catch (Throwable t) { Log.w(TAG, "finalize manifest: " + t); }
        mCaptureStatus.setText("● 完成整理：已停止 IMU 自动记录，正在生成标定包 ZIP…");
        updateSessionUi();
        Log.i(TAG, "SESSION_FINALIZED id=" + s.id + " photos=" + s.photoCount());
        rebuildZipFor(s, "完成整理");
    }

    private void newSessionClicked() {
        if (mPhotoSaving) { toast("正在保存照片，请稍候"); return; }
        if (mZipBusy) { toast("正在打包，请稍候"); return; }
        final StudioSession old = mCurrentSession;
        if (old != null && "recording".equals(old.state())) {
            stopImuSegment("new_session");
            try {
                old.manifest.put("state", "completed");
                old.manifest.put("finalized_utc_ms", System.currentTimeMillis());
                old.manifest.put("finalized_utc_iso", StudioMetadata.isoUtc(System.currentTimeMillis()));
                old.manifest.put("finalized_elapsed_realtime_ns", SystemClock.elapsedRealtimeNanos());
                mStore.addTimeline(old, "session_finalized", "新建会话前自动完成整理");
                mStore.saveManifest(old);
            } catch (Throwable t) { Log.w(TAG, "auto-finalize old: " + t); }
            final StudioSession toZip = old;
            mIoExecutor.execute(new Runnable() {
                @Override public void run() {
                    try { mStore.buildZip(toZip); Log.i(TAG, "ZIP_AUTO_OLD session=" + toZip.id); } catch (Throwable t) { Log.w(TAG, "zip old: " + t); }
                }
            });
        }
        createNewSessionInternal(true);
        updateSessionUi();
        updateCalibrationUi();
        refreshGallerySessionList();
        mCaptureStatus.setText("● 已新建会话：" + mCurrentSession.id + " · IMU 自动记录中");
        toast("新会话 · " + mCurrentSession.id);
    }

    private void rebuildZipFor(final StudioSession s, final String label) {
        if (s == null || mZipBusy) return;
        mZipBusy = true;
        mSessionZipText.setText("● 正在生成标定包 ZIP（" + label + "）…");
        final String sid = s.id;
        mIoExecutor.execute(new Runnable() {
            @Override public void run() {
                File zip = null; String error = null;
                try { zip = mStore.buildZip(s); } catch (Throwable t) { error = describe(t); Log.e(TAG, "ZIP_FAIL", t); }
                final File fzip = zip; final String ferr = error;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mZipBusy = false;
                        if (ferr != null) {
                            mSessionZipText.setText("● ZIP 生成失败：" + ferr);
                            toast("ZIP 生成失败：" + ferr);
                        } else {
                            final String path = fzip == null ? "?" : fzip.getAbsolutePath();
                            mSessionZipText.setText("● 标定包 ZIP：" + path + " · " + String.format(Locale.US, "%.1f KB", fzip == null ? 0 : fzip.length() / 1024.0));
                            mCaptureStatus.setText("● " + label + "完成 · 标定包已生成：" + (fzip == null ? "?" : fzip.getName()));
                            toast("标定包已生成：" + (fzip == null ? "?" : fzip.getName()));
                            Log.i(TAG, "ZIP_READY session=" + sid + " path=" + path + " bytes=" + (fzip == null ? 0 : fzip.length()));
                            reloadSessionsKeepSelection(sid);
                            updateSessionUi();
                            if (mTab == 1) refreshGallery();
                            if (mTab == 2) refreshDiagnostics();
                        }
                    }
                });
            }
        });
    }

    private void reloadSessionsKeepSelection(final String preferSessionId) {
        final String keepId = preferSessionId != null ? preferSessionId : (mCurrentSession == null ? null : mCurrentSession.id);
        final List<StudioSession> fresh = mStore.loadAllSessions();
        StudioSession cur = null, gal = null;
        for (StudioSession s : fresh) {
            if (mCurrentSession != null && s.id.equals(mCurrentSession.id)) cur = s;
            if (keepId != null && s.id.equals(keepId)) gal = s;
        }
        if (cur == null && mCurrentSession != null) cur = mStore.loadSession(mCurrentSession.dir);
        mSessions = fresh;
        if (cur != null) mCurrentSession = cur;
        if (mGallerySession != null) {
            StudioSession g = null;
            for (StudioSession s : fresh) if (s.id.equals(mGallerySession.id)) g = s;
            if (g == null) g = gal;
            mGallerySession = g != null ? g : mCurrentSession;
        }
        syncGallerySessionSpinner();
    }

    // =====================================================================
    // Gallery
    // =====================================================================

    private void refreshGallerySessionList() {
        mSessions = mStore.loadAllSessions();
        // keep mCurrentSession as live object if present
        for (StudioSession s : mSessions) {
            if (mCurrentSession != null && s.id.equals(mCurrentSession.id)) { mCurrentSession = s; break; }
        }
        syncGallerySessionSpinner();
    }

    private void syncGallerySessionSpinner() {
        if (mGallerySessionAdapter == null) return;
        final String prev = mGallerySession == null ? null : mGallerySession.id;
        mGallerySessionSpinner.setTag("updating");
        mGallerySessionAdapter.clear();
        int selected = 0;
        for (int i = 0; i < mSessions.size(); i++) {
            StudioSession s = mSessions.get(i);
            mGallerySessionAdapter.add(s.id + "  ·  " + s.photoCount() + " 张  ·  " + s.state() + "  ·  " + String.format(Locale.US, "%.1f KB", s.photoBytesTotal() / 1024.0));
            if (prev != null && s.id.equals(prev)) selected = i;
        }
        mGallerySessionAdapter.notifyDataSetChanged();
        if (mSessions.isEmpty()) {
            mGallerySession = null;
        } else {
            mGallerySession = mSessions.get(Math.min(selected, mSessions.size() - 1));
        }
        mGallerySessionSpinner.setSelection(selected, false);
        mGallerySessionSpinner.setTag(null);
        loadGalleryPhotos();
    }

    private void refreshGallery() {
        mSessions = mStore.loadAllSessions();
        StudioSession cur = null;
        for (StudioSession s : mSessions) if (mCurrentSession != null && s.id.equals(mCurrentSession.id)) cur = s;
        if (cur == null && mCurrentSession != null) cur = mStore.loadSession(mCurrentSession.dir);
        if (cur != null) mCurrentSession = cur;
        final String keepGallery = mGallerySession == null ? (mCurrentSession == null ? null : mCurrentSession.id) : mGallerySession.id;
        mGallerySessionSpinner.setTag("updating");
        mGallerySessionAdapter.clear();
        int sel = 0;
        for (int i = 0; i < mSessions.size(); i++) {
            StudioSession s = mSessions.get(i);
            mGallerySessionAdapter.add(s.id + "  ·  " + s.photoCount() + " 张  ·  " + s.state() + "  ·  " + String.format(Locale.US, "%.1f KB", s.photoBytesTotal() / 1024.0));
            if (keepGallery != null && s.id.equals(keepGallery)) sel = i;
        }
        mGallerySessionAdapter.notifyDataSetChanged();
        if (mSessions.isEmpty()) mGallerySession = null;
        else mGallerySession = mSessions.get(Math.min(sel, mSessions.size() - 1));
        mGallerySessionSpinner.setSelection(sel, false);
        mGallerySessionSpinner.setTag(null);
        mGallerySelection.clear();
        mGalleryMulti = false;
        loadGalleryPhotos();
        Log.i(TAG, "GALLERY refresh sessions=" + mSessions.size() + " selected=" + (mGallerySession == null ? "null" : mGallerySession.id));
    }

    private void loadGalleryPhotos() {
        mGalleryPhotoFiles.clear();
        mGallerySelection.clear();
        mGalleryLoading = true;
        final StudioSession s = mGallerySession;
        if (s != null) {
            JSONArray a = s.photosArray();
            for (int i = 0; i < a.length(); i++) {
                JSONObject o = a.optJSONObject(i);
                if (o != null) {
                    String f = o.optString("photo_file", "");
                    if (!f.isEmpty() && new File(s.dir, f).isFile()) mGalleryPhotoFiles.add(f);
                }
            }
        }
        mGalleryLoading = false;
        mGalleryAdapter.notifyDataSetChanged();
        updateGalleryChrome();
        Log.i(TAG, "GALLERY load session=" + (s == null ? "null" : s.id) + " photos=" + mGalleryPhotoFiles.size());
    }

    private void updateGalleryChrome() {
        if (mGallerySummary == null) return;
        final StudioSession s = mGallerySession;
        if (s == null) {
            mGallerySummary.setText("暂无会话");
            mGalleryEmpty.setVisibility(mGalleryPhotoFiles.isEmpty() ? View.VISIBLE : View.GONE);
            mGalleryEmpty.setText("尚无可整理的影像\n\n采集页按下快门后，照片与 sidecar 会自动出现在这里");
        } else {
            long bytes = 0;
            JSONObject imu = s.manifest.optJSONObject("imu");
            long imuRows = imu == null ? 0 : imu.optLong("total_rows", 0);
            for (String f : mGalleryPhotoFiles) bytes += new File(s.dir, f).length();
            mGallerySummary.setText(s.id + "  ·  " + mGalleryPhotoFiles.size() + " 张  ·  "
                    + String.format(Locale.US, "%.1f KB", bytes / 1024.0) + "  ·  IMU " + imuRows + " 行  ·  状态 "
                    + s.state() + "  ·  " + (s.createdUtcMs() > 0 ? StudioMetadata.isoUtc(s.createdUtcMs()) : ""));
            mGalleryEmpty.setVisibility(mGalleryPhotoFiles.isEmpty() ? View.VISIBLE : View.GONE);
            mGalleryEmpty.setText("本会话还没有照片\n\n回到「采集」按下快门；或点「刷新/恢复」重新扫描磁盘\n" + s.dir.getAbsolutePath());
        }
        final int sel = mGallerySelection.size();
        mGalleryMultiBtn.setText(mGalleryMulti ? "退出多选" : "多选");
        mGallerySelectAllBtn.setEnabled(!mGalleryPhotoFiles.isEmpty());
        mGalleryDeleteBtn.setEnabled(sel > 0 && !mGalleryZipBusy());
        mGalleryDeleteBtn.setText("删除所选" + (sel > 0 ? " (" + sel + ")" : ""));
        mGalleryShareSelBtn.setEnabled(sel > 0 && !mGalleryZipBusy());
        mGalleryShareZipBtn.setEnabled(s != null && !mGalleryZipBusy());
        mGalleryRebuildBtn.setEnabled(s != null && !mGalleryZipBusy());
        final JSONObject pkg = s == null ? null : s.manifest.optJSONObject("package");
        if (mGalleryStatus != null && mGalleryStatus.getTag() == null) {
            if (pkg == null) mGalleryStatus.setText("标定包：尚未生成（点击「重建 ZIP」或到采集页「完成整理」）");
            else mGalleryStatus.setText("标定包：" + pkg.optString("file", "?") + " · " + String.format(Locale.US, "%.1f KB", pkg.optLong("bytes", 0) / 1024.0)
                    + " · " + (pkg.isNull("sha256") ? "sha256 待更新" : pkg.optString("sha256", "")) + " · 重建时间 " + StudioMetadata.isoUtc(pkg.optLong("built_utc_ms", 0)));
        }
    }

    private boolean mGalleryZipBusy() { return mZipBusy || mPhotoSaving; }

    private void galleryItemClick(int position) {
        if (position < 0 || position >= mGalleryPhotoFiles.size() || mGallerySession == null) return;
        final String file = mGalleryPhotoFiles.get(position);
        if (mGalleryMulti) {
            if (mGallerySelection.contains(file)) mGallerySelection.remove(file); else mGallerySelection.add(file);
            mGalleryAdapter.notifyDataSetChanged();
            updateGalleryChrome();
        } else {
            showPhotoDetail(mGallerySession, file);
        }
    }

    private void galleryItemLongClick(int position) {
        if (position < 0 || position >= mGalleryPhotoFiles.size() || mGallerySession == null) return;
        mGalleryMulti = true;
        mGallerySelection.add(mGalleryPhotoFiles.get(position));
        mGalleryAdapter.notifyDataSetChanged();
        updateGalleryChrome();
        toast("已进入多选 · 点选照片后可删除 / 分享");
    }

    private void galleryToggleMulti() {
        mGalleryMulti = !mGalleryMulti;
        if (!mGalleryMulti) mGallerySelection.clear();
        mGalleryAdapter.notifyDataSetChanged();
        updateGalleryChrome();
    }

    private void gallerySelectAll() {
        if (mGalleryPhotoFiles.isEmpty()) return;
        mGalleryMulti = true;
        if (mGallerySelection.size() == mGalleryPhotoFiles.size()) mGallerySelection.clear();
        else mGallerySelection.addAll(mGalleryPhotoFiles);
        mGalleryAdapter.notifyDataSetChanged();
        updateGalleryChrome();
    }

    private void galleryDeleteSelected() {
        if (mGallerySelection.isEmpty() || mGallerySession == null) return;
        final StudioSession s = mGallerySession;
        final List<String> files = new ArrayList<>(mGallerySelection);
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("删除所选 " + files.size() + " 张照片？")
                .setMessage("将真实删除 JPEG、同名 sidecar JSON，更新 session_manifest.json 并重建 ZIP。此操作不可撤销。")
                .setPositiveButton("删除并重建 ZIP", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) { doDeletePhotos(s, files); }
                })
                .setNegativeButton("取消", null).show();
    }

    private void doDeletePhotos(final StudioSession s, final List<String> files) {
        if (mZipBusy) { toast("正在打包，请稍候"); return; }
        mZipBusy = true;
        mGalleryStatus.setTag("busy");
        mGalleryStatus.setText("● 正在删除并重建标定包…");
        mIoExecutor.execute(new Runnable() {
            @Override public void run() {
                int n = 0; String err = null; File zip = null;
                try {
                    n = mStore.deletePhotos(s, files);
                    zip = mStore.buildZip(s);
                } catch (Throwable t) { err = describe(t); Log.e(TAG, "DELETE_FAIL", t); }
                final int fn = n; final String ferr = err; final File fzip = zip;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mZipBusy = false;
                        mGalleryStatus.setTag(null);
                        if (ferr != null) {
                            mGalleryStatus.setText("● 删除/重建失败：" + ferr);
                            toast("删除/重建失败：" + ferr);
                        } else {
                            Log.i(TAG, "GALLERY_DELETE session=" + s.id + " deleted=" + fn + " requested=" + files.size()
                                    + " zip=" + (fzip == null ? "null" : fzip.getName()));
                            mGallerySelection.clear();
                            mGalleryMulti = false;
                            mGalleryStatus.setText("● 已删除 " + fn + " 张并重建 ZIP：" + (fzip == null ? "?" : fzip.getName()) + " · " + String.format(Locale.US, "%.1f KB", fzip == null ? 0 : fzip.length() / 1024.0));
                            toast("已删除 " + fn + " 张，ZIP 已重建");
                            reloadSessionsKeepSelection(s.id);
                            refreshGallery();
                        }
                    }
                });
            }
        });
    }

    private void galleryRebuildZip() {
        if (mGallerySession == null) return;
        if (mGalleryZipBusy()) { toast("正在打包，请稍候"); return; }
        mZipBusy = true;
        mGalleryStatus.setTag("busy");
        mGalleryStatus.setText("● 正在重建标定包 ZIP…");
        final StudioSession s = mGallerySession;
        mIoExecutor.execute(new Runnable() {
            @Override public void run() {
                File zip = null; String err = null;
                try { zip = mStore.buildZip(s); } catch (Throwable t) { err = describe(t); Log.e(TAG, "GALLERY_ZIP_FAIL", t); }
                final File fzip = zip; final String ferr = err;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mZipBusy = false;
                        mGalleryStatus.setTag(null);
                        if (ferr != null) { mGalleryStatus.setText("● 重建 ZIP 失败：" + ferr); toast("重建失败：" + ferr); return; }
                        Log.i(TAG, "GALLERY_ZIP_REBUILT session=" + s.id + " zip=" + (fzip == null ? "null" : fzip.getAbsolutePath()));
                        mGalleryStatus.setText("● ZIP 已重建：" + (fzip == null ? "?" : fzip.getName()) + " · " + (fzip == null ? 0 : fzip.length()) + " B");
                        toast("ZIP 已重建");
                        reloadSessionsKeepSelection(s.id);
                        refreshGallery();
                    }
                });
            }
        });
    }

    private void galleryRefreshRecover() {
        if (mZipBusy) { toast("正在打包，请稍候"); return; }
        mGalleryStatus.setText("● 正在从磁盘刷新/恢复会话…");
        Log.i(TAG, "GALLERY_REFRESH_RECOVER start");
        try {
            mSessions = mStore.loadAllSessions();
            StudioSession cur = null;
            for (StudioSession s : mSessions) if (mCurrentSession != null && s.id.equals(mCurrentSession.id)) cur = s;
            if (cur == null && mCurrentSession != null) cur = mStore.loadSession(mCurrentSession.dir);
            if (cur != null) mCurrentSession = cur;
            if (mGallerySession != null) {
                StudioSession g = null;
                for (StudioSession s : mSessions) if (s.id.equals(mGallerySession.id)) g = s;
                mGallerySession = g != null ? g : mCurrentSession;
            }
            mGallerySelection.clear();
            mGalleryMulti = false;
            refreshGallery();
            mGalleryStatus.setText("● 已刷新/恢复：会话 " + mSessions.size() + " 个 · 当前 " + mGalleryPhotoFiles.size() + " 张");
            updateSessionUi();
            Log.i(TAG, "GALLERY_REFRESH_RECOVER done sessions=" + mSessions.size());
        } catch (Throwable t) {
            Log.e(TAG, "GALLERY_REFRESH_RECOVER fail", t);
            mGalleryStatus.setText("● 刷新失败：" + t);
        }
    }

    // ---- sharing
    private void shareZip(final StudioSession s) {
        if (s == null) { toast("没有可分享的会话"); return; }
        if (mZipBusy) { toast("正在打包，请稍候"); return; }
        mZipBusy = true;
        mGalleryStatus.setTag("busy");
        mGalleryStatus.setText("● 正在更新标定包并准备分享…");
        final String sid = s.id;
        mIoExecutor.execute(new Runnable() {
            @Override public void run() {
                File zip = null; String err = null;
                try { zip = mStore.buildZip(s); } catch (Throwable t) { err = describe(t); Log.e(TAG, "SHARE_ZIP_BUILD_FAIL", t); }
                final File fzip = zip; final String ferr = err;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mZipBusy = false;
                        mGalleryStatus.setTag(null);
                        if (ferr != null) { mGalleryStatus.setText("● 生成标定包失败：" + ferr); toast("生成标定包失败：" + ferr); return; }
                        reloadSessionsKeepSelection(sid);
                        if (mTab == 1) refreshGallery();
                        launchZipChooser(sid, fzip);
                    }
                });
            }
        });
    }

    private void launchZipChooser(String sessionId, File zip) {
        if (zip == null || !zip.isFile()) { toast("标定包 ZIP 不存在"); return; }
        try {
            final Uri uri = XunjingFileProvider.uriForFile(this, zip);
            final Intent send = new Intent(Intent.ACTION_SEND);
            send.setType("application/zip");
            send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, "寻径·影像实验室 标定包 · " + sessionId);
            send.putExtra(Intent.EXTRA_TEXT, "寻径·影像实验室标定包（" + zip.getName() + "）：JPEG + 同名 sidecar JSON + IMU CSV + 标定快照 + session_manifest.json。解压即可用于后续标定。");
            final ClipData clip = ClipData.newUri(getContentResolver(), "寻径标定包", uri);
            send.setClipData(clip);
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            final Intent chooser = Intent.createChooser(send, "转发标定包 · " + zip.getName());
            chooser.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Log.i(TAG, "SHARE_ZIP uri=" + uri + " type=application/zip flags=GRANT_READ_URI_PERMISSION bytes=" + zip.length());
            startActivity(chooser);
        } catch (Throwable t) {
            Log.e(TAG, "SHARE_ZIP_FAIL", t);
            toast("打开系统分享失败：" + t.getClass().getSimpleName());
        }
    }

    private void galleryShareSelected() {
        if (mGallerySession == null || mGallerySelection.isEmpty()) { toast("请先多选照片"); return; }
        sharePhotos(mGallerySession, new ArrayList<>(mGallerySelection));
    }

    private void sharePhotos(final StudioSession s, final List<String> files) {
        final List<Uri> jpegs = new ArrayList<>();
        final List<Uri> sidecars = new ArrayList<>();
        try {
            for (String f : files) {
                File jpg = new File(s.dir, f);
                if (!jpg.isFile()) continue;
                jpegs.add(XunjingFileProvider.uriForFile(this, jpg));
                File sc = new File(s.dir, StudioSessionStore.sidecarName(f));
                if (sc.isFile()) sidecars.add(XunjingFileProvider.uriForFile(this, sc));
            }
            if (jpegs.isEmpty()) { toast("所选照片不存在"); return; }
            final Intent send = new Intent(Intent.ACTION_SEND_MULTIPLE);
            send.setType("image/jpeg");
            send.putParcelableArrayListExtra(Intent.EXTRA_STREAM, new ArrayList<>(jpegs));
            send.putExtra(Intent.EXTRA_SUBJECT, "寻径·影像实验室 · " + jpegs.size() + " 张标定照片");
            send.putExtra(Intent.EXTRA_TEXT, "寻径·影像实验室：共 " + jpegs.size() + " 张 JPEG。每张照片对应同名 sidecar JSON（相机/曝光/对焦/标定状态/最近 IMU 样本）随分享 ClipData 附带；完整标定包（含 IMU CSV、manifest、ZIP）请用「转发标定包 (ZIP)」。会话 " + s.id);
            ClipData clip = ClipData.newUri(getContentResolver(), "照片", jpegs.get(0));
            for (int i = 1; i < jpegs.size(); i++) clip.addItem(new ClipData.Item(jpegs.get(i)));
            for (Uri u : sidecars) clip.addItem(new ClipData.Item(u));
            send.setClipData(clip);
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            final Intent chooser = Intent.createChooser(send, "分享所选照片 · " + jpegs.size() + " 张");
            chooser.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Log.i(TAG, "SHARE_PHOTOS action=SEND_MULTIPLE type=image/jpeg count=" + jpegs.size() + " sidecars=" + sidecars.size()
                    + " uris=" + jpegs + " flags=GRANT_READ_URI_PERMISSION");
            startActivity(chooser);
        } catch (Throwable t) {
            Log.e(TAG, "SHARE_PHOTOS_FAIL", t);
            toast("打开系统分享失败：" + t.getClass().getSimpleName());
        }
    }

    private void shareSinglePhoto(final StudioSession s, final String photo) {
        if (s == null || photo == null) return;
        try {
            File jpg = new File(s.dir, photo);
            if (!jpg.isFile()) { toast("照片不存在"); return; }
            final Uri uri = XunjingFileProvider.uriForFile(this, jpg);
            final File sc = new File(s.dir, StudioSessionStore.sidecarName(photo));
            final Intent send = new Intent(Intent.ACTION_SEND);
            send.setType("image/jpeg");
            send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, "寻径·影像实验室 · " + photo);
            send.putExtra(Intent.EXTRA_TEXT, "寻径·影像实验室照片 " + photo + "；同名 sidecar JSON 包含曝光/对焦/标定/IMU 元数据（随分享附带）。完整标定包请用「转发标定包 (ZIP)」。");
            ClipData clip = ClipData.newUri(getContentResolver(), "照片", uri);
            if (sc.isFile()) clip.addItem(new ClipData.Item(XunjingFileProvider.uriForFile(this, sc)));
            send.setClipData(clip);
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Intent chooser = Intent.createChooser(send, "分享照片 · " + photo);
            chooser.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            Log.i(TAG, "SHARE_SINGLE_PHOTO uri=" + uri + " sidecarIncluded=" + sc.isFile() + " flags=GRANT_READ_URI_PERMISSION");
            startActivity(chooser);
        } catch (Throwable t) {
            Log.e(TAG, "SHARE_SINGLE_FAIL", t);
            toast("分享失败：" + t.getClass().getSimpleName());
        }
    }

    // ---- photo detail dialog
    private Bitmap decodeSampled(String path, int reqWidth) {
        try {
            BitmapFactory.Options o = new BitmapFactory.Options();
            o.inJustDecodeBounds = true;
            BitmapFactory.decodeFile(path, o);
            int sample = 1;
            while (o.outWidth / sample > reqWidth * 2) sample *= 2;
            BitmapFactory.Options o2 = new BitmapFactory.Options();
            o2.inSampleSize = sample;
            final Bitmap decoded = BitmapFactory.decodeFile(path, o2);
            if (decoded == null) return null;
            final int exif = readExifOrientation(new File(path));
            final Matrix m = new Matrix();
            switch (exif) {
                case ExifInterface.ORIENTATION_ROTATE_90: m.postRotate(90); break;
                case ExifInterface.ORIENTATION_ROTATE_180: m.postRotate(180); break;
                case ExifInterface.ORIENTATION_ROTATE_270: m.postRotate(270); break;
                case ExifInterface.ORIENTATION_FLIP_HORIZONTAL: m.postScale(-1, 1); break;
                case ExifInterface.ORIENTATION_FLIP_VERTICAL: m.postScale(1, -1); break;
                case ExifInterface.ORIENTATION_TRANSPOSE: m.postRotate(90); m.postScale(-1, 1); break;
                case ExifInterface.ORIENTATION_TRANSVERSE: m.postRotate(270); m.postScale(-1, 1); break;
                default: break;
            }
            if (m.isIdentity()) return decoded;
            final Bitmap rotated = Bitmap.createBitmap(decoded, 0, 0, decoded.getWidth(), decoded.getHeight(), m, true);
            if (rotated != decoded) decoded.recycle();
            return rotated;
        } catch (Throwable t) { return null; }
    }

    private String photoDetailText(StudioSession s, String photo) {
        final StringBuilder sb = new StringBuilder();
        final File jpg = new File(s.dir, photo);
        final JSONObject sc = StudioSessionStore.readJson(new File(s.dir, StudioSessionStore.sidecarName(photo)));
        final JSONObject entry = s.photoEntry(photo);
        sb.append("文件 ").append(photo).append('\n');
        sb.append("大小 ").append(String.format(Locale.US, "%.1f KB", jpg.length() / 1024.0)).append(" · 会话 ").append(s.id).append('\n');
        if (entry != null) {
            sb.append("像素 ").append(entry.optInt("width", 0)).append('x').append(entry.optInt("height", 0))
                    .append(" · EXIF Orientation ").append(entry.optInt("exif_orientation", 0)).append('\n');
            sb.append("拍摄时间 ").append(entry.optString("captured_at_utc_iso", "?")).append('\n');
        }
        sb.append("路径 ").append(jpg.getAbsolutePath()).append('\n');
        if (sc == null) {
            sb.append("\n⚠ sidecar JSON 缺失（仅可查看/分享 JPEG）\n");
            return sb.toString();
        }
        try {
            JSONObject cr = sc.optJSONObject("capture_result");
            if (cr != null) {
                sb.append("\n【CaptureResult】\n");
                sb.append("available=").append(cr.optBoolean("available", false));
                if (cr.optBoolean("available", false)) {
                    sb.append(" · SENSOR_TIMESTAMP=").append(cr.opt("sensor_timestamp_ns")).append(" ns\n");
                    sb.append("exposure=").append(cr.opt("exposure_time_ns")).append(" ns · ISO=").append(cr.opt("sensitivity_iso")).append('\n');
                    sb.append("focusDistance=").append(cr.opt("focus_distance_diopters")).append(" D · focalLength=").append(cr.opt("focal_length_raw")).append(" (raw)\n");
                    sb.append("AE=").append(cr.opt("ae_mode_name")).append(" · AF=").append(cr.opt("af_mode_name")).append(" · AWB=").append(cr.opt("awb_mode_name")).append('\n');
                    sb.append("crop_region=").append(cr.opt("crop_region")).append(" · jpegOrientationReq=").append(cr.opt("jpeg_orientation_requested")).append('\n');
                } else sb.append("\nreason=").append(cr.optString("reason", "")).append('\n');
            }
            JSONObject cal = sc.optJSONObject("calibration");
            if (cal != null) {
                sb.append("\n【标定档案】\n状态 ").append(cal.optString("state", "NONE")).append(" · ").append(cal.optString("state_label", ""))
                        .append("\nprofile=").append(cal.opt("profile_id")).append(" · file=").append(cal.opt("profile_file"))
                        .append("\nK/D有效=").append(cal.optBoolean("has_intrinsics_kd", false)).append(" · R/t有效=").append(cal.optBoolean("has_camera_imu_extrinsics_rt", false)).append('\n');
            }
            JSONObject imu = sc.optJSONObject("imu_nearest");
            if (imu != null) {
                JSONObject a = imu.optJSONObject("accel"); JSONObject gg = imu.optJSONObject("gyro");
                sb.append("\n【最近 IMU 样本】\n");
                if (a != null) sb.append("accel ts=").append(a.opt("timestamp_ns")).append(" Δ=").append(a.opt("delta_vs_camera_sensor_ts_ms")).append(" ms · ").append(String.format(Locale.US, "%.4f,%.4f,%.4f", a.optDouble("x"), a.optDouble("y"), a.optDouble("z"))).append('\n');
                if (gg != null) sb.append("gyro ts=").append(gg.opt("timestamp_ns")).append(" Δ=").append(gg.opt("delta_vs_camera_sensor_ts_ms")).append(" ms · ").append(String.format(Locale.US, "%.5f,%.5f,%.5f", gg.optDouble("x"), gd(gg.optDouble("y")), gg.optDouble("z"))).append('\n');
                sb.append("comparable=").append(imu.optBoolean("comparable_to_camera_sensor_ts", false)).append(" · ").append(imu.optString("timebase_note", "")).append('\n');
            }
            JSONObject tb = sc.optJSONObject("timebase");
            if (tb != null) sb.append("\n【时基】\nsource=").append(tb.optString("sensor_timestamp_source_name")).append(" · realtime=").append(tb.optBoolean("realtime_timebase", false))
                    .append("\nimage_ts=").append(tb.opt("image_timestamp_ns")).append(" · sensor_ts=").append(tb.opt("sensor_timestamp_ns"))
                    .append(" · sensor-image Δ=").append(tb.opt("sensor_minus_image_timestamp_ns")).append(" ns\n");
            JSONObject cam = sc.optJSONObject("camera_characteristics");
            if (cam != null) sb.append("\n【CameraCharacteristics】\nID ").append(cam.optString("camera_id")).append(" · ").append(cam.optString("facing_name")).append(" · ").append(cam.optString("hardware_level_name"))
                    .append(" · ").append(cam.optString("focal_equiv_35mm_text")).append("\nJPEG 选用 ").append(cam.opt("capture_selected_jpeg_size")).append(" · 尺寸数 ").append(cam.optInt("jpeg_size_count", 0)).append('\n');
        } catch (Throwable t) { sb.append("\n(解析摘要异常: ").append(t).append(")\n"); }
        return sb.toString();
    }

    private static double gd(double v) { return v; }

    private void showPhotoDetail(final StudioSession s, final String photo) {
        final File jpg = new File(s.dir, photo);
        if (!jpg.isFile()) { toast("照片已不存在，请刷新"); return; }
        final LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setPadding(dp(18), dp(10), dp(18), dp(6));
        final ImageView iv = new ImageView(this);
        iv.setAdjustViewBounds(true);
        iv.setScaleType(ImageView.ScaleType.FIT_CENTER);
        final Bitmap bmp = decodeSampled(jpg.getAbsolutePath(), 900);
        if (bmp != null) iv.setImageBitmap(bmp);
        iv.setBackgroundColor(0xFF050A0F);
        box.addView(iv, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(280)));
        final ScrollView sv = new ScrollView(this);
        final TextView tv = text(photoDetailText(s, photo), 11, color(R.color.studio_text), Typeface.MONOSPACE);
        tv.setTextIsSelectable(true);
        tv.setLineSpacing(dp(2), 1.12f);
        sv.addView(tv);
        final LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(230));
        slp.topMargin = dp(8);
        box.addView(sv, slp);
        final AlertDialog dlg = new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("照片详情 · " + photo)
                .setView(box)
                .setPositiveButton("分享此照片", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) { shareSinglePhoto(s, photo); }
                })
                .setNeutralButton("删除这张", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int which) {
                        new AlertDialog.Builder(StudioActivity.this, android.R.style.Theme_Material_Dialog_Alert)
                                .setTitle("删除 " + photo + "？")
                                .setMessage("将同时删除同名 sidecar JSON、更新 manifest 并重建 ZIP。")
                                .setPositiveButton("删除", new DialogInterface.OnClickListener() {
                                    @Override public void onClick(DialogInterface dd, int w) { doDeletePhotos(s, java.util.Collections.singletonList(photo)); }
                                }).setNegativeButton("取消", null).show();
                    }
                })
                .setNegativeButton("关闭", null)
                .create();
        dlg.show();
    }

    // =====================================================================
    // Diagnostics
    // =====================================================================

    private void refreshDiagnostics() {
        if (mDiagText == null) return;
        final StringBuilder sb = new StringBuilder();
        sb.append("寻径·影像实验室 v").append(BuildConfig.VERSION_NAME).append(" (").append(BuildConfig.VERSION_CODE).append(")\n");
        sb.append("包名 ").append(getPackageName()).append(" · minSdk 26 · targetSdk ").append(Build.VERSION.SDK_INT).append("\n");
        sb.append("设备 ").append(Build.MANUFACTURER).append(' ').append(Build.MODEL).append(" · Android ").append(Build.VERSION.RELEASE).append(" (API ").append(Build.VERSION.SDK_INT).append(")\n");
        String nativeInfo = "";
        try { nativeInfo = NativeBridge.nativeInfo(); } catch (Throwable t) { nativeInfo = "（native 不可用: " + t + "）"; }
        sb.append("nativeInfo: ").append(nativeInfo).append("\n\n");
        sb.append("【标定状态 Hero】\n");
        sb.append("state=").append(mCalibEval.state).append(" · ").append(mCalibEval.stateLabel()).append('\n');
        sb.append("camera_id=").append(mCalibEval.cameraId).append(" · matched=").append(mCalibEval.matchedCount).append(" / scanned=").append(mCalibEval.scanned.size()).append('\n');
        sb.append("reason=").append(mCalibEval.reason).append('\n');
        if (mCalibEval.profile != null) {
            CalibrationProfileStore.Profile p = mCalibEval.profile;
            sb.append("profile_id=").append(p.profileId).append(" · file=").append(p.fileName).append(" · verified=").append(p.verified).append(" (").append(p.verification).append(")\n");
            sb.append("K/D=").append(p.hasIntrinsics).append(" · R/t=").append(p.hasExtrinsics).append(" · timeshift=").append(p.hasTimeshift ? p.timeshiftS + " s" : "null").append('\n');
            sb.append("K=").append(p.hasIntrinsics ? matrixText(p.K) : "null").append('\n');
            sb.append("D=").append(p.hasIntrinsics ? arrayText(p.D) : "null").append('\n');
            sb.append("R=").append(p.hasExtrinsics ? matrixText(p.R) : "null").append('\n');
            sb.append("t=").append(p.hasExtrinsics ? arrayText(p.t) : "null").append('\n');
        }
        sb.append("calibration dir: ").append(mCalibStore.getDir().getAbsolutePath()).append('\n');
        if (mCalibEval.profile != null && mCurrentSession != null) {
            sb.append("session profile snapshot: ").append(new File(mCurrentSession.dir, "calibration_profile_snapshot.json").getAbsolutePath()).append('\n');
        }
        sb.append("\n【当前相机 / device_reference】\n");
        if (mSelectedEntry == null) sb.append("（尚未枚举/选择相机）\n");
        else {
            sb.append(CameraCatalog.formatUsableList(mCatalog).replaceFirst("(?s)^", "")).append('\n');
            sb.append("factory_estimate=").append(StudioMetadata.factoryEstimate(mSelectedEntry)).append('\n');
            sb.append("device_reference=").append(StudioMetadata.deviceReference(mSelectedEntry)).append('\n');
        }
        sb.append("\n【当前会话】\n");
        if (mCurrentSession == null) sb.append("（无）\n");
        else {
            sb.append("id=").append(mCurrentSession.id).append(" · state=").append(mCurrentSession.state()).append(" · photos=").append(mCurrentSession.photoCount()).append('\n');
            sb.append("dir=").append(mCurrentSession.dir.getAbsolutePath()).append('\n');
            sb.append("zip=").append(mCurrentSession.zipFile == null ? "?" : mCurrentSession.zipFile.getAbsolutePath()).append('\n');
            final JSONObject pkg = mCurrentSession.manifest.optJSONObject("package");
            if (pkg != null) sb.append("package=").append(pkg.toString()).append('\n');
            final JSONObject imu = mCurrentSession.manifest.optJSONObject("imu");
            if (imu != null) sb.append("imu segments=").append(imu.optJSONArray("segments") == null ? 0 : imu.optJSONArray("segments").length()).append(" · total_rows=").append(imu.optLong("total_rows", 0)).append('\n');
            final JSONArray tl = mCurrentSession.manifest.optJSONArray("timeline");
            if (tl != null) {
                sb.append("timeline last ").append(Math.min(8, tl.length())).append(":\n");
                for (int i = Math.max(0, tl.length() - 8); i < tl.length(); i++) {
                    JSONObject e = tl.optJSONObject(i);
                    if (e != null) sb.append("  ").append(StudioMetadata.isoUtc(e.optLong("utc_ms", 0))).append(" · ").append(e.optString("type", "")).append(" · ").append(e.optString("detail", "")).append('\n');
                }
            }
        }
        sb.append("\n【IMU】\n").append(mImu.describeSensors()).append('\n');
        sb.append("\n【分享 / FileProvider】\nauthority=").append(XunjingFileProvider.AUTHORITY).append(" · exported=false · grantUriPermissions=true · read-only\n");
        sb.append("share dir=").append(mStore.shareDir().getAbsolutePath()).append('\n');
        sb.append("sessions=").append(mSessions == null ? 0 : mSessions.size()).append(" · gallery selected=").append(mGallerySession == null ? "?" : mGallerySession.id).append('\n');
        sb.append("QQ/微信：本 APK 不查询已安装应用（无 QUERY_ALL_PACKAGES）；系统分享选择器会列出已安装且接受该类型的应用。\n");
        sb.append("\n【旧入口】\n经典采集页 CaptureActivity（v0.4，手动 IMU CSV）\n旧 SLAM MainActivity（v0.3，特征 VO + 合成 IESKF）\n");
        mDiagText.setText(sb.toString());
    }

    // =====================================================================
    // IMU cards / ticker / HUD
    // =====================================================================

    private void updateImuCards() {
        if (mImu == null || mAccelAxes[0] == null) return;
        final ImuCapture.Snapshot s = mImu.snapshot();
        mAccelAxes[0].setText(String.format(Locale.US, "X  %+.4f", s.ax));
        mAccelAxes[1].setText(String.format(Locale.US, "Y  %+.4f", s.ay));
        mAccelAxes[2].setText(String.format(Locale.US, "Z  %+.4f", s.az));
        mGyroAxes[0].setText(String.format(Locale.US, "X  %+.5f", s.gx));
        mGyroAxes[1].setText(String.format(Locale.US, "Y  %+.5f", s.gy));
        mGyroAxes[2].setText(String.format(Locale.US, "Z  %+.5f", s.gz));
        mAccelRate.setText(String.format(Locale.US, "%.1f Hz · n=%d", s.accelHz, s.accelCount));
        mGyroRate.setText(String.format(Locale.US, "%.1f Hz · n=%d", s.gyroHz, s.gyroCount));
        mAccelTime.setText(s.accelTimestampNs > 0 ? String.format(Locale.US, "t=%.3f s · ts=%d ns", s.accelTimestampNs / 1e9, s.accelTimestampNs) : "t=—");
        mGyroTime.setText(s.gyroTimestampNs > 0 ? String.format(Locale.US, "t=%.3f s · ts=%d ns", s.gyroTimestampNs / 1e9, s.gyroTimestampNs) : "t=—");
        if (mImuChip != null) {
            if (mImu.isRecording()) {
                mImuChip.setText("● AUTO REC · IMU CSV");
                mImuChip.setTextColor(color(R.color.studio_teal));
            } else if (mCurrentSession != null && "completed".equals(mCurrentSession.state())) {
                mImuChip.setText("■ COMPLETED · IMU 已停止");
                mImuChip.setTextColor(color(R.color.studio_muted));
            } else {
                mImuChip.setText("○ IMU 待机");
                mImuChip.setTextColor(color(R.color.studio_muted));
            }
        }
    }

    private void updateHudBottom() {
        if (mHudBottom == null) return;
        final String sid = mCurrentSession == null ? "no_session" : mCurrentSession.id.replace("session_", "S-");
        final int n = mCurrentSession == null ? 0 : mCurrentSession.photoCount();
        final String state = mCurrentSession == null ? "—" : ("completed".equals(mCurrentSession.state()) ? "已整理" : "REC");
        mHudBottom.setText(sid + "  ·  " + n + " 张  ·  " + state);
    }

    private final Runnable mTicker = new Runnable() {
        @Override public void run() {
            try {
                updateImuCards();
                if (mPreviewLive && mTab == 0) {
                    final long now = SystemClock.elapsedRealtimeNanos();
                    if (mFpsWindowStartNs == 0) { mFpsWindowStartNs = now; mFrameCounter = 0; }
                    final double dt = (now - mFpsWindowStartNs) / 1e9;
                    if (dt >= 0.75) {
                        mFps = mFrameCounter / dt;
                        mFrameCounter = 0;
                        mFpsWindowStartNs = now;
                        mHudTopRight.setText(String.format(Locale.US, "FPS %.1f", mFps));
                    }
                    updateHudBottom();
                }
                if (mTab == 2 && (mDiagDirty)) { mDiagDirty = false; refreshDiagnostics(); }
            } catch (Throwable t) {
                Log.w(TAG, "ticker: " + t);
            }
            mMainHandler.postDelayed(this, 300);
        }
    };
    private volatile boolean mDiagDirty = false;

    // =====================================================================
    // UI construction
    // =====================================================================

    private View buildUi() {
        mRoot = new LinearLayout(this);
        mRoot.setOrientation(LinearLayout.VERTICAL);
        mRoot.setBackground(makeBackground());
        mRoot.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets insets) {
                int top, bottom;
                if (Build.VERSION.SDK_INT >= 30) {
                    android.graphics.Insets i = insets.getInsets(WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout());
                    top = i.top; bottom = i.bottom;
                } else {
                    top = insets.getSystemWindowInsetTop(); bottom = insets.getSystemWindowInsetBottom();
                }
                v.setPadding(0, top, 0, bottom);
                return insets;
            }
        });

        final FrameLayout host = new FrameLayout(this);
        final LinearLayout.LayoutParams hostLp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f);
        mRoot.addView(host, hostLp);

        mCaptureScroll = new ScrollView(this);
        mCaptureScroll.setFillViewport(true);
        mCaptureScroll.setClipToPadding(false);
        mCaptureScroll.setVerticalScrollBarEnabled(false);
        mCaptureScroll.addView(buildCaptureTab());
        host.addView(mCaptureScroll, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        mGalleryRoot = buildGalleryTab();
        mGalleryRoot.setVisibility(View.GONE);
        host.addView(mGalleryRoot, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        mDiagScroll = new ScrollView(this);
        mDiagScroll.setFillViewport(true);
        mDiagScroll.setClipToPadding(false);
        mDiagScroll.setVerticalScrollBarEnabled(false);
        mDiagScroll.addView(buildDiagnosticsTab());
        mDiagScroll.setVisibility(View.GONE);
        host.addView(mDiagScroll, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        mRoot.addView(buildBottomNav(), new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        return mRoot;
    }

    private GradientDrawable makeBackground() {
        final GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.TL_BR,
                new int[]{Color.parseColor("#07101A"), Color.parseColor("#0A1724"), Color.parseColor("#060C13")});
        g.setShape(GradientDrawable.RECTANGLE);
        return g;
    }

    private LinearLayout captureContent() {
        final LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(16), dp(6), dp(16), dp(28));
        return root;
    }

    private View buildCaptureTab() {
        final LinearLayout root = captureContent();

        // ---- brand header
        final LinearLayout brandRow = new LinearLayout(this);
        brandRow.setOrientation(LinearLayout.HORIZONTAL);
        brandRow.setGravity(Gravity.CENTER_VERTICAL);
        final ApertureMarkView mark = new ApertureMarkView(this);
        final LinearLayout.LayoutParams markLp = new LinearLayout.LayoutParams(dp(38), dp(38));
        brandRow.addView(mark, markLp);
        final LinearLayout titleBox = new LinearLayout(this);
        titleBox.setOrientation(LinearLayout.VERTICAL);
        final LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        tlp.leftMargin = dp(10);
        final TextView title = text("寻径·影像实验室", 23, color(R.color.studio_text), Typeface.create("sans-serif-medium", Typeface.NORMAL));
        title.setLetterSpacing(0.02f);
        titleBox.addView(title);
        final TextView sub = text("XUNJING IMAGE LAB  ·  v" + BuildConfig.VERSION_NAME, 9, color(R.color.studio_dim), Typeface.DEFAULT);
        sub.setLetterSpacing(0.18f);
        titleBox.addView(sub);
        brandRow.addView(titleBox, tlp);
        final TextView edition = chip("STUDIO 1.0", color(R.color.studio_teal), color(R.color.studio_teal_soft), 0);
        brandRow.addView(edition);
        root.addView(brandRow);

        // ---- permission card (visible only when CAMERA not granted)
        mPermCard = new LinearLayout(this);
        mPermCard.setOrientation(LinearLayout.VERTICAL);
        mPermCard.setPadding(dp(16), dp(14), dp(16), dp(14));
        mPermCard.setBackground(roundedWithStroke(mix(color(R.color.studio_amber), color(R.color.studio_surface), 0.88f), dp(22), dp(1), mix(color(R.color.studio_amber), color(R.color.studio_surface), 0.55f)));
        final LinearLayout permHead = new LinearLayout(this);
        permHead.setOrientation(LinearLayout.HORIZONTAL);
        permHead.setGravity(Gravity.CENTER_VERTICAL);
        mPermIcon = chip("◉", color(R.color.studio_amber), mix(color(R.color.studio_amber), color(R.color.studio_surface), 0.82f), 0);
        permHead.addView(mPermIcon);
        final TextView pt = text("  相机权限 · CAMERA", 12, color(R.color.studio_amber), Typeface.DEFAULT_BOLD);
        permHead.addView(pt);
        mPermCard.addView(permHead);
        mPermissionStatus = text("● 检查权限…", 15, color(R.color.studio_text), Typeface.DEFAULT_BOLD);
        addTop(mPermCard, mPermissionStatus, 8);
        mPermissionHelp = text("", 12, color(R.color.studio_muted), Typeface.DEFAULT);
        mPermissionHelp.setLineSpacing(dp(3), 1.14f);
        addTop(mPermCard, mPermissionHelp, 4);
        mRequestPermissionBtn = pillButton("重新请求相机权限", true);
        mRequestPermissionBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { requestCameraPermission(); } });
        mOpenSettingsBtn = pillButton("打开系统设置", false);
        mOpenSettingsBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openAppSettings(); } });
        addButtonRow(mPermCard, mRequestPermissionBtn, mOpenSettingsBtn);
        addTop(root, mPermCard, 10);

        // ---- calibration hero
        mHeroCard = new LinearLayout(this);
        mHeroCard.setOrientation(LinearLayout.VERTICAL);
        mHeroCard.setPadding(dp(16), dp(14), dp(16), dp(14));
        mHeroCard.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(24), dp(1), color(R.color.studio_border)));
        final LinearLayout heroTop = new LinearLayout(this);
        heroTop.setOrientation(LinearLayout.HORIZONTAL);
        heroTop.setGravity(Gravity.CENTER_VERTICAL);
        final TextView heroLabel = text("标定状态  ·  CALIBRATION", 10, color(R.color.studio_dim), Typeface.DEFAULT_BOLD);
        heroLabel.setLetterSpacing(0.12f);
        heroTop.addView(heroLabel, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        mHeroChip = chip("UNCALIBRATED", color(R.color.studio_muted), color(R.color.studio_chip), 0);
        heroTop.addView(mHeroChip);
        mHeroCard.addView(heroTop);
        mHeroTitle = text("未标定", 25, color(R.color.studio_text), Typeface.create("sans-serif-medium", Typeface.NORMAL));
        addTop(mHeroCard, mHeroTitle, 8);
        mHeroSub = text("", 12, color(R.color.studio_muted), Typeface.DEFAULT);
        mHeroSub.setLineSpacing(dp(3), 1.14f);
        addTop(mHeroCard, mHeroSub, 4);
        mHeroMeta = text("", 10, color(R.color.studio_dim), Typeface.DEFAULT);
        mHeroMeta.setLineSpacing(dp(3), 1.15f);
        addTop(mHeroCard, mHeroMeta, 6);
        mHeroDetails = text("", 10, color(R.color.studio_text), Typeface.MONOSPACE);
        mHeroDetails.setTextIsSelectable(true);
        mHeroDetails.setLineSpacing(dp(2), 1.12f);
        addTop(mHeroCard, mHeroDetails, 8);
        mHeroDetails.setVisibility(View.GONE);
        mHeroToggleBtn = pillButton("展开标定详情", false);
        mHeroToggleBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                mHeroExpanded = !mHeroExpanded;
                mHeroDetails.setVisibility(mHeroExpanded ? View.VISIBLE : View.GONE);
                mHeroToggleBtn.setText(mHeroExpanded ? "收起标定详情" : "展开标定详情");
            }
        });
        mCalibRescanBtn = pillButton("重新扫描档案", false);
        mCalibRescanBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rescanCalibration(); } });
        mCalibImportBtn = pillButton("选择 JSON 导入", true);
        mCalibImportBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { chooseCalibrationJson(); } });
        addButtonRow(mHeroCard, mCalibRescanBtn, mCalibImportBtn);
        addTop(mHeroCard, mHeroToggleBtn, 8);
        addTop(root, mHeroCard, 10);

        // ---- camera card
        final LinearLayout camCard = card();
        addTop(root, camCard, 10);
        final LinearLayout camHead = new LinearLayout(this);
        camHead.setOrientation(LinearLayout.HORIZONTAL);
        camHead.setGravity(Gravity.CENTER_VERTICAL);
        final TextView camTitle = text("相机", 15, color(R.color.studio_text), Typeface.DEFAULT_BOLD);
        camHead.addView(camTitle, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        mRefreshCamerasBtn = smallGhostButton("刷新");
        mRefreshCamerasBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshCameras(); } });
        camHead.addView(mRefreshCamerasBtn);
        camCard.addView(camHead);
        mCameraStatus = text("● 等待权限 / 相机枚举…", 11, color(R.color.studio_muted), Typeface.DEFAULT);
        mCameraStatus.setLineSpacing(dp(2), 1.12f);
        addTop(camCard, mCameraStatus, 4);
        mCameraAdapter = new DarkSpinnerAdapter(this, android.R.layout.simple_spinner_item);
        mCameraAdapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        mCameraSpinner = new Spinner(this);
        mCameraSpinner.setAdapter(mCameraAdapter);
        mCameraSpinner.setBackground(roundedWithStroke(color(R.color.studio_surface2), dp(12), dp(1), color(R.color.studio_border)));
        mCameraSpinner.setPadding(dp(4), dp(2), dp(4), dp(2));
        mCameraSpinner.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override public void onItemSelected(AdapterView<?> parent, View view, int position, long id) { onCameraSpinnerSelected(position); }
            @Override public void onNothingSelected(AdapterView<?> parent) { }
        });
        addTop(camCard, mCameraSpinner, 6);
        mCamSpecsText = text("（尚未枚举）", 11, color(R.color.studio_text), Typeface.DEFAULT);
        mCamSpecsText.setLineSpacing(dp(3), 1.14f);
        addTop(camCard, mCamSpecsText, 8);
        mCamDetailsToggleBtn = smallGhostButton("全部相机详情 ▾");
        mCamDetailsToggleBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                mCamDetailsExpanded = !mCamDetailsExpanded;
                mCamDetails.setVisibility(mCamDetailsExpanded ? View.VISIBLE : View.GONE);
                mCamDetailsToggleBtn.setText(mCamDetailsExpanded ? "收起详情 ▴" : "全部相机详情 ▾");
            }
        });
        addTop(camCard, mCamDetailsToggleBtn, 6);
        mCamDetails = text("", 9, color(R.color.studio_muted), Typeface.MONOSPACE);
        mCamDetails.setTextIsSelectable(true);
        mCamDetails.setLineSpacing(dp(2), 1.12f);
        mCamDetails.setVisibility(View.GONE);
        addTop(camCard, mCamDetails, 4);
        mCamFiltered = text("", 10, color(R.color.studio_amber), Typeface.DEFAULT);
        mCamFiltered.setLineSpacing(dp(2), 1.12f);
        addTop(camCard, mCamFiltered, 4);

        // ---- preview hero + LIVE HUD
        mPreviewHero = new FrameLayout(this);
        mPreviewHero.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(26), dp(1), color(R.color.studio_border)));
        mPreviewHero.setClipToOutline(true);
        mPreviewHero.setOutlineProvider(roundOutline(dp(26)));
        mTextureView = new AspectTextureView(this);
        mTextureView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture surface, int width, int height) { onSurfaceAvailable(surface, width, height); }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture surface, int width, int height) { configurePreviewTransform(); }
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture surface) { mSurfaceAvailable = false; closeCamera(); return true; }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture surface) { mFrameCounter++; }
        });
        mPreviewHero.addView(mTextureView, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        mPreviewPlaceholder = text("PREVIEW STANDBY", 12, color(R.color.studio_dim), Typeface.DEFAULT_BOLD);
        mPreviewPlaceholder.setLetterSpacing(0.14f);
        mPreviewPlaceholder.setGravity(Gravity.CENTER);
        mPreviewHero.addView(mPreviewPlaceholder, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT, Gravity.CENTER));
        mHudTopLeft = hudPill("● LIVE  CAM —");
        final FrameLayout.LayoutParams hl = new FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP | Gravity.START);
        hl.leftMargin = dp(10); hl.topMargin = dp(10);
        mPreviewHero.addView(mHudTopLeft, hl);
        mHudTopRight = hudPill("FPS —");
        final FrameLayout.LayoutParams hr = new FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP | Gravity.END);
        hr.rightMargin = dp(10); hr.topMargin = dp(10);
        mPreviewHero.addView(mHudTopRight, hr);
        mHudBottom = hudPill("SESSION —");
        final FrameLayout.LayoutParams hb = new FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM | Gravity.START);
        hb.leftMargin = dp(10); hb.bottomMargin = dp(10);
        mPreviewHero.addView(mHudBottom, hb);
        mHudTopLeft.setVisibility(View.GONE); mHudTopRight.setVisibility(View.GONE); mHudBottom.setVisibility(View.GONE);
        addTop(root, mPreviewHero, 12);

        // ---- shutter / main controls
        final LinearLayout controls = new LinearLayout(this);
        controls.setOrientation(LinearLayout.HORIZONTAL);
        controls.setGravity(Gravity.CENTER_VERTICAL);
        final LinearLayout.LayoutParams clp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        clp.topMargin = dp(10);
        mFinalizeBtn = pillButton("完成整理", false);
        mFinalizeBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                if (mCurrentSession != null && "completed".equals(mCurrentSession.state())) continueSession();
                else finalizeCurrentSession();
            }
        });
        controls.addView(mFinalizeBtn, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        mShutter = new ShutterButton(this);
        mShutter.setContentDescription("拍照快门");
        mShutter.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { captureStill(); } });
        final LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(dp(84), dp(84));
        slp.leftMargin = dp(14); slp.rightMargin = dp(14);
        controls.addView(mShutter, slp);
        mNewSessionBtn = pillButton("新建会话", false);
        mNewSessionBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { newSessionClicked(); } });
        controls.addView(mNewSessionBtn, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        root.addView(controls, clp);
        mShutterHint = text("预览待机 · 打开相机后可拍摄", 11, color(R.color.studio_muted), Typeface.DEFAULT);
        mShutterHint.setGravity(Gravity.CENTER);
        addTop(root, mShutterHint, 4);
        mCaptureStatus = text("● 等待相机就绪…", 11, color(R.color.studio_muted), Typeface.DEFAULT);
        mCaptureStatus.setLineSpacing(dp(2), 1.12f);
        addTop(root, mCaptureStatus, 6);

        // ---- session card
        final LinearLayout sessCard = card();
        addTop(root, sessCard, 10);
        final LinearLayout sessHead = new LinearLayout(this);
        sessHead.setOrientation(LinearLayout.HORIZONTAL);
        sessHead.setGravity(Gravity.CENTER_VERTICAL);
        final TextView st = text("会话 · SESSION", 12, color(R.color.studio_muted), Typeface.DEFAULT_BOLD);
        st.setLetterSpacing(0.04f);
        sessHead.addView(st, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        mSessionChip = chip("RECORDING", color(R.color.studio_teal), color(R.color.studio_teal_soft), 0);
        sessHead.addView(mSessionChip);
        sessCard.addView(sessHead);
        mSessionTitle = text("", 16, color(R.color.studio_text), Typeface.DEFAULT_BOLD);
        addTop(sessCard, mSessionTitle, 6);
        mSessionSummary = text("", 12, color(R.color.studio_text), Typeface.DEFAULT);
        mSessionSummary.setLineSpacing(dp(3), 1.14f);
        addTop(sessCard, mSessionSummary, 4);
        mSessionPath = text("", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        mSessionPath.setLineSpacing(dp(2), 1.12f);
        addTop(sessCard, mSessionPath, 4);
        mSessionZipText = text("标定包 ZIP：尚未生成", 10, color(R.color.studio_muted), Typeface.DEFAULT);
        mSessionZipText.setLineSpacing(dp(2), 1.12f);
        addTop(sessCard, mSessionZipText, 6);
        mRebuildZipBtn = pillButton("重建 ZIP", false);
        mRebuildZipBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rebuildZipFor(mCurrentSession, "重建 ZIP"); } });
        mShareZipBtn = pillButton("转发标定包 (ZIP)", true);
        mShareZipBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { shareZip(mCurrentSession); } });
        addButtonRow(sessCard, mRebuildZipBtn, mShareZipBtn);
        final TextView sessNote = text("完成整理 = 停止 IMU 自动记录 → 写 session_manifest.json → 生成 ZIP。结束后仍可再按快门或「继续拍摄」；新会话会先自动整理当前会话。",
                10, color(R.color.studio_dim), Typeface.DEFAULT);
        sessNote.setLineSpacing(dp(2), 1.14f);
        addTop(sessCard, sessNote, 8);

        // ---- IMU dual cards
        final LinearLayout imuHeadRow = new LinearLayout(this);
        imuHeadRow.setOrientation(LinearLayout.HORIZONTAL);
        imuHeadRow.setGravity(Gravity.CENTER_VERTICAL);
        final TextView ih = text("IMU · 惯性传感", 12, color(R.color.studio_muted), Typeface.DEFAULT_BOLD);
        ih.setLetterSpacing(0.04f);
        imuHeadRow.addView(ih, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        mImuChip = chip("○ IMU 待机", color(R.color.studio_muted), color(R.color.studio_chip), 0);
        imuHeadRow.addView(mImuChip);
        addTop(root, imuHeadRow, 14);
        final LinearLayout imuRow = new LinearLayout(this);
        imuRow.setOrientation(LinearLayout.HORIZONTAL);
        final LinearLayout accelCard = buildImuCard("ACC · 加速度计", "m/s²", new int[]{color(R.color.studio_teal), color(R.color.studio_amber), color(R.color.studio_violet)}, mAccelAxes, true);
        final LinearLayout gyroCard = buildImuCard("GYRO · 陀螺仪", "rad/s", new int[]{color(R.color.studio_blue), color(R.color.studio_amber), color(R.color.studio_violet)}, mGyroAxes, false);
        final LinearLayout.LayoutParams ilp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        imuRow.addView(accelCard, ilp);
        final LinearLayout.LayoutParams ilp2 = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        ilp2.leftMargin = dp(8);
        imuRow.addView(gyroCard, ilp2);
        addTop(root, imuRow, 6);
        mImuNote = text("自动记录：新会话开始即写入 IMU CSV（SENSOR_DELAY_GAME ≈50 Hz），完成整理时 flush/停止；轴色：X teal · Y amber · Z violet。原始值未标定。",
                10, color(R.color.studio_dim), Typeface.DEFAULT);
        mImuNote.setLineSpacing(dp(2), 1.14f);
        addTop(root, mImuNote, 6);

        final TextView foot = text("寻径·影像实验室 1.0 · 采集 only · 不做在线标定/VIO/SLAM · 经典采集与旧 SLAM 见「诊断」", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        foot.setGravity(Gravity.CENTER);
        addTop(root, foot, 14);
        return root;
    }

    private LinearLayout buildImuCard(String title, String unit, int[] axisColors, TextView[] axes, boolean accel) {
        final LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(12), dp(10), dp(12), dp(10));
        c.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(18), dp(1), color(R.color.studio_border)));
        final TextView t = text(title, 11, color(R.color.studio_text), Typeface.DEFAULT_BOLD);
        c.addView(t);
        final TextView u = text(unit, 9, color(R.color.studio_dim), Typeface.DEFAULT);
        c.addView(u);
        for (int i = 0; i < 3; i++) {
            final TextView ax = text("—", 11, axisColors[i], Typeface.MONOSPACE);
            ax.setTypeface(Typeface.create(Typeface.MONOSPACE, Typeface.BOLD));
            axes[i] = ax;
            addTop(c, ax, 3);
        }
        final TextView rate = text("0.0 Hz · n=0", 10, color(R.color.studio_teal), Typeface.DEFAULT_BOLD);
        if (accel) mAccelRate = rate; else mGyroRate = rate;
        addTop(c, rate, 5);
        final TextView tm = text("t=—", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        if (accel) mAccelTime = tm; else mGyroTime = tm;
        addTop(c, tm, 2);
        return c;
    }

    private LinearLayout buildGalleryTab() {
        final LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(16), dp(6), dp(16), dp(4));

        final LinearLayout brandRow = new LinearLayout(this);
        brandRow.setOrientation(LinearLayout.HORIZONTAL);
        brandRow.setGravity(Gravity.CENTER_VERTICAL);
        final ApertureMarkView mark = new ApertureMarkView(this);
        brandRow.addView(mark, new LinearLayout.LayoutParams(dp(32), dp(32)));
        final LinearLayout titleBox = new LinearLayout(this);
        titleBox.setOrientation(LinearLayout.VERTICAL);
        final LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        tlp.leftMargin = dp(9);
        titleBox.addView(text("相册 · 标定工作台", 21, color(R.color.studio_text), Typeface.create("sans-serif-medium", Typeface.NORMAL)));
        final TextView st = text("GALLERY  ·  多选整理 / 删除 / 重建 ZIP / 分享", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        st.setLetterSpacing(0.12f);
        titleBox.addView(st);
        brandRow.addView(titleBox, tlp);
        root.addView(brandRow);

        final LinearLayout sessRow = new LinearLayout(this);
        sessRow.setOrientation(LinearLayout.HORIZONTAL);
        sessRow.setGravity(Gravity.CENTER_VERTICAL);
        final TextView sl = text("会话", 11, color(R.color.studio_muted), Typeface.DEFAULT_BOLD);
        sessRow.addView(sl);
        mGallerySessionAdapter = new DarkSpinnerAdapter(this, android.R.layout.simple_spinner_item);
        mGallerySessionAdapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        mGallerySessionSpinner = new Spinner(this);
        mGallerySessionSpinner.setAdapter(mGallerySessionAdapter);
        mGallerySessionSpinner.setBackground(roundedWithStroke(color(R.color.studio_surface2), dp(12), dp(1), color(R.color.studio_border)));
        mGallerySessionSpinner.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                if ("updating".equals(mGallerySessionSpinner.getTag())) return;
                if (position >= 0 && position < mSessions.size()) {
                    mGallerySession = mSessions.get(position);
                    mGallerySelection.clear();
                    mGalleryMulti = false;
                    mGalleryStatus.setTag(null);
                    loadGalleryPhotos();
                }
            }
            @Override public void onNothingSelected(AdapterView<?> parent) { }
        });
        final LinearLayout.LayoutParams glp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        glp.leftMargin = dp(8);
        sessRow.addView(mGallerySessionSpinner, glp);
        addTop(root, sessRow, 10);

        mGallerySummary = text("", 11, color(R.color.studio_text), Typeface.DEFAULT);
        mGallerySummary.setLineSpacing(dp(2), 1.12f);
        addTop(root, mGallerySummary, 6);

        final LinearLayout ctl1 = new LinearLayout(this);
        ctl1.setOrientation(LinearLayout.HORIZONTAL);
        mGalleryMultiBtn = smallPill("多选");
        mGalleryMultiBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { galleryToggleMulti(); } });
        mGallerySelectAllBtn = smallPill("全选");
        mGallerySelectAllBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { gallerySelectAll(); } });
        mGalleryDeleteBtn = smallPillDanger("删除所选");
        mGalleryDeleteBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { galleryDeleteSelected(); } });
        mGalleryShareSelBtn = smallPill("分享所选照片");
        mGalleryShareSelBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { galleryShareSelected(); } });
        addSmallCtlRow(ctl1, mGalleryMultiBtn, mGallerySelectAllBtn, mGalleryDeleteBtn, mGalleryShareSelBtn);
        addTop(root, ctl1, 8);

        final LinearLayout ctl2 = new LinearLayout(this);
        ctl2.setOrientation(LinearLayout.HORIZONTAL);
        mGalleryShareZipBtn = smallPill("转发标定包 (ZIP)");
        mGalleryShareZipBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { shareZip(mGallerySession); } });
        mGalleryRebuildBtn = smallPill("重建 ZIP");
        mGalleryRebuildBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { galleryRebuildZip(); } });
        mGalleryRefreshBtn = smallPill("刷新/恢复");
        mGalleryRefreshBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { galleryRefreshRecover(); } });
        addSmallCtlRow(ctl2, mGalleryShareZipBtn, mGalleryRebuildBtn, mGalleryRefreshBtn);
        addTop(root, ctl2, 6);

        mGalleryStatus = text("标定包：尚未生成", 10, color(R.color.studio_muted), Typeface.DEFAULT);
        mGalleryStatus.setLineSpacing(dp(2), 1.12f);
        addTop(root, mGalleryStatus, 6);

        final FrameLayout gridWrap = new FrameLayout(this);
        final LinearLayout.LayoutParams gwp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f);
        gwp.topMargin = dp(8);
        mGalleryGrid = new GridView(this);
        mGalleryGrid.setNumColumns(3);
        mGalleryGrid.setHorizontalSpacing(dp(6));
        mGalleryGrid.setVerticalSpacing(dp(8));
        mGalleryGrid.setStretchMode(GridView.STRETCH_COLUMN_WIDTH);
        mGalleryGrid.setSelector(new GradientDrawable());
        mGalleryGrid.setClipToPadding(false);
        mGalleryGrid.setPadding(0, dp(2), 0, dp(10));
        mGalleryGrid.setVerticalScrollBarEnabled(false);
        mGalleryCellPx = (getResources().getDisplayMetrics().widthPixels - dp(32) - dp(12)) / 3;
        mGalleryAdapter = new GalleryAdapter();
        mGalleryGrid.setAdapter(mGalleryAdapter);
        mGalleryGrid.setOnItemClickListener(new AdapterView.OnItemClickListener() {
            @Override public void onItemClick(AdapterView<?> parent, View view, int position, long id) { galleryItemClick(position); }
        });
        mGalleryGrid.setOnItemLongClickListener(new AdapterView.OnItemLongClickListener() {
            @Override public boolean onItemLongClick(AdapterView<?> parent, View view, int position, long id) { galleryItemLongClick(position); return true; }
        });
        gridWrap.addView(mGalleryGrid, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        mGalleryEmpty = text("尚无可整理的影像\n\n回到「采集」按下快门；照片、sidecar 与 IMU 会自动出现在这里", 13, color(R.color.studio_dim), Typeface.DEFAULT);
        mGalleryEmpty.setGravity(Gravity.CENTER);
        mGalleryEmpty.setLineSpacing(dp(4), 1.2f);
        gridWrap.addView(mGalleryEmpty, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT, Gravity.CENTER));
        root.addView(gridWrap, gwp);

        final TextView hint = text("点击照片看大图 + 元数据摘要；长按或「多选」后点选，删除会真实删除 JPEG + 同名 sidecar + 更新 manifest + 重建 ZIP。缩略图在后台按采样解码（LruCache 限制内存）。", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        hint.setLineSpacing(dp(2), 1.12f);
        addTop(root, hint, 4);
        return root;
    }

    private View buildDiagnosticsTab() {
        final LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(16), dp(6), dp(16), dp(28));
        final LinearLayout brandRow = new LinearLayout(this);
        brandRow.setOrientation(LinearLayout.HORIZONTAL);
        brandRow.setGravity(Gravity.CENTER_VERTICAL);
        final ApertureMarkView mark = new ApertureMarkView(this);
        brandRow.addView(mark, new LinearLayout.LayoutParams(dp(32), dp(32)));
        final LinearLayout titleBox = new LinearLayout(this);
        titleBox.setOrientation(LinearLayout.VERTICAL);
        final LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
        tlp.leftMargin = dp(9);
        titleBox.addView(text("诊断 · 档案与入口", 21, color(R.color.studio_text), Typeface.create("sans-serif-medium", Typeface.NORMAL)));
        final TextView st = text("DIAGNOSTICS  ·  CALIBRATION / CAMERA / SESSION / LEGACY", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        st.setLetterSpacing(0.1f);
        titleBox.addView(st);
        brandRow.addView(titleBox, tlp);
        root.addView(brandRow);

        final LinearLayout r1 = new LinearLayout(this);
        r1.setOrientation(LinearLayout.HORIZONTAL);
        final android.widget.Button scan = smallPill("重新扫描标定");
        scan.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rescanCalibration(); } });
        final android.widget.Button imp = smallPill("导入 JSON");
        imp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { chooseCalibrationJson(); } });
        final android.widget.Button fin = smallPill("完成整理");
        fin.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finalizeCurrentSession(); } });
        final android.widget.Button nw = smallPill("新建会话");
        nw.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { newSessionClicked(); } });
        addSmallCtlRow(r1, scan, imp, fin, nw);
        addTop(root, r1, 10);

        final LinearLayout r2 = new LinearLayout(this);
        r2.setOrientation(LinearLayout.HORIZONTAL);
        final android.widget.Button re = smallPill("重建 ZIP");
        re.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { rebuildZipFor(mCurrentSession, "重建 ZIP"); } });
        final android.widget.Button sh = smallPill("转发标定包 (ZIP)");
        sh.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { shareZip(mCurrentSession); } });
        final android.widget.Button rf = smallPill("刷新诊断");
        rf.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshDiagnostics(); } });
        addSmallCtlRow(r2, re, sh, rf);
        addTop(root, r2, 6);

        final LinearLayout r3 = new LinearLayout(this);
        r3.setOrientation(LinearLayout.HORIZONTAL);
        final android.widget.Button classic = smallPill("经典采集页 (v0.4)");
        classic.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLegacy(CaptureActivity.class); } });
        final android.widget.Button slam = smallPill("旧版 SLAM (v0.3)");
        slam.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLegacy(MainActivity.class); } });
        final android.widget.Button gal = smallPill("打开相册");
        gal.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { showTab(1, true); } });
        addSmallCtlRow(r3, classic, slam, gal);
        addTop(root, r3, 6);

        final LinearLayout diagBox = new LinearLayout(this);
        diagBox.setOrientation(LinearLayout.VERTICAL);
        diagBox.setPadding(dp(12), dp(12), dp(12), dp(12));
        diagBox.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(18), dp(1), color(R.color.studio_border)));
        mDiagText = text("", 10, color(R.color.studio_text), Typeface.MONOSPACE);
        mDiagText.setTextIsSelectable(true);
        mDiagText.setLineSpacing(dp(2), 1.13f);
        diagBox.addView(mDiagText);
        addTop(root, diagBox, 10);

        final TextView note = text("诊断信息实时来自 CameraCharacteristics / TotalCaptureResult / 标定档案 / 会话磁盘。旧 SLAM 入口与经典采集页保留可访问。", 9, color(R.color.studio_dim), Typeface.DEFAULT);
        note.setLineSpacing(dp(2), 1.13f);
        addTop(root, note, 8);
        return root;
    }

    private LinearLayout buildBottomNav() {
        final LinearLayout nav = new LinearLayout(this);
        nav.setOrientation(LinearLayout.HORIZONTAL);
        nav.setPadding(dp(10), dp(6), dp(10), dp(8));
        nav.setBackground(roundedTop(color(R.color.studio_nav), dp(22), color(R.color.studio_border)));
        final String[] icons = {"◎", "▦", "⚙"};
        final String[] labels = {"采集", "相册", "诊断"};
        for (int i = 0; i < 3; i++) {
            final int idx = i;
            final LinearLayout item = new LinearLayout(this);
            item.setOrientation(LinearLayout.VERTICAL);
            item.setGravity(Gravity.CENTER);
            item.setPadding(dp(6), dp(6), dp(6), dp(5));
            item.setClickable(true);
            item.setFocusable(true);
            item.setContentDescription(labels[i]);
            final TextView ic = text(icons[i], 17, color(R.color.studio_dim), Typeface.DEFAULT);
            ic.setGravity(Gravity.CENTER);
            final TextView lb = text(labels[i], 10, color(R.color.studio_dim), Typeface.DEFAULT_BOLD);
            lb.setGravity(Gravity.CENTER);
            item.addView(ic); item.addView(lb);
            item.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { showTab(idx, true); } });
            nav.addView(item, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
            mNavItems[i] = item; mNavIcons[i] = ic; mNavLabels[i] = lb;
        }
        return nav;
    }

    private void showTab(int idx, boolean fromUser) {
        if (idx < 0 || idx > 2) return;
        mTab = idx;
        if (mCaptureScroll != null) mCaptureScroll.setVisibility(idx == 0 ? View.VISIBLE : View.GONE);
        if (mGalleryRoot != null) mGalleryRoot.setVisibility(idx == 1 ? View.VISIBLE : View.GONE);
        if (mDiagScroll != null) mDiagScroll.setVisibility(idx == 2 ? View.VISIBLE : View.GONE);
        for (int i = 0; i < 3; i++) {
            final boolean sel = i == idx;
            mNavIcons[i].setTextColor(sel ? color(R.color.studio_teal) : color(R.color.studio_dim));
            mNavLabels[i].setTextColor(sel ? color(R.color.studio_teal) : color(R.color.studio_dim));
            mNavItems[i].setBackground(sel ? rounded(color(R.color.studio_teal_soft), dp(16), 0, 0) : null);
        }
        Log.i(TAG, "TAB " + idx + (fromUser ? " (user)" : " (init)"));
        if (idx == 0) {
            mDiagDirty = false;
            if (hasCameraPermission()) {
                if (!mEnumerationStarted) onCameraPermissionGranted();
                else startPreviewIfReady();
            }
        } else {
            closeCamera();
            mDiagDirty = false;
            if (idx == 1) refreshGallery();
            else { refreshDiagnostics(); }
        }
    }

    private void openLegacy(Class<?> cls) {
        try {
            Log.i(TAG, "OPEN_LEGACY " + cls.getSimpleName());
            startActivity(new Intent(this, cls));
        } catch (Throwable t) {
            toast("无法打开 " + cls.getSimpleName() + "：" + t);
            Log.w(TAG, "openLegacy: " + t);
        }
    }

    // =====================================================================
    // Session / gallery UI updates
    // =====================================================================

    private void updateSessionUi() {
        if (mSessionTitle == null) return;
        final StudioSession s = mCurrentSession;
        if (s == null) {
            mSessionTitle.setText("（无会话）");
            mSessionSummary.setText("");
            mSessionPath.setText("");
            mSessionZipText.setText("标定包 ZIP：尚未生成");
            return;
        }
        final boolean completed = "completed".equals(s.state());
        mSessionTitle.setText(s.id.replace("session_", "SESSION "));
        mSessionChip.setText(completed ? "COMPLETED · 已整理" : "● RECORDING · 自动采集");
        mSessionChip.setTextColor(completed ? color(R.color.studio_muted) : color(R.color.studio_teal));
        mSessionChip.setBackground(roundedWithStroke(completed ? color(R.color.studio_chip) : color(R.color.studio_teal_soft), dp(18), dp(1), completed ? color(R.color.studio_border) : color(R.color.studio_teal_soft)));
        final JSONObject imu = s.manifest.optJSONObject("imu");
        final int rows = imu == null ? 0 : imu.optInt("total_rows", 0);
        final int segs = imu == null || imu.optJSONArray("segments") == null ? 0 : imu.optJSONArray("segments").length();
        final long bytes = s.photoBytesTotal();
        mSessionSummary.setText(s.photoCount() + " 张照片 · " + String.format(Locale.US, "%.1f KB", bytes / 1024.0)
                + " · IMU " + rows + " 行 / " + segs + " 段\n"
                + "标定状态：" + (mCalibEval == null ? "?" : mCalibEval.stateLabel())
                + " · 快门后自动写 JPEG + sidecar；完成后可继续拍摄或新建会话");
        mSessionPath.setText("目录：" + s.dir.getAbsolutePath() + "\n开始：" + StudioMetadata.isoUtc(s.createdUtcMs())
                + (s.completed() ? " · 整理：" + StudioMetadata.isoUtc(s.manifest.optLong("finalized_utc_ms", 0)) : ""));
        final JSONObject pkg = s.manifest.optJSONObject("package");
        if (pkg != null && !pkg.isNull("sha256")) {
            mSessionZipText.setText("标定包 ZIP：" + pkg.optString("file", "?") + " · " + String.format(Locale.US, "%.1f KB", pkg.optLong("bytes", 0) / 1024.0)
                    + " · sha256 " + pkg.optString("sha256", "").substring(0, Math.min(16, pkg.optString("sha256", "").length())) + "…");
        } else mSessionZipText.setText("标定包 ZIP：尚未生成（完成整理 / 重建 ZIP 后生成）");
        mFinalizeBtn.setText(completed ? "继续拍摄" : "完成整理");
        mFinalizeBtn.setEnabled(!mZipBusy);
        mRebuildZipBtn.setEnabled(!mZipBusy);
        mShareZipBtn.setEnabled(!mZipBusy);
        if (mShutter != null) mShutter.setEnabled(mUiPendingCameraId != null && mTab == 0);
        updateHudBottom();
        if (mGalleryAdapter != null && mTab == 1) updateGalleryChrome();
    }

    private final Runnable mDiagRefreshRunnable = new Runnable() { @Override public void run() { refreshDiagnostics(); } };

    // =====================================================================
    // UI helpers
    // =====================================================================

    private LinearLayout card() {
        final LinearLayout c = new LinearLayout(this);
        c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(16), dp(13), dp(16), dp(13));
        c.setBackground(roundedWithStroke(color(R.color.studio_surface), dp(22), dp(1), color(R.color.studio_border)));
        return c;
    }

    private GradientDrawable rounded(int fill, int radius, int strokeWidth, int strokeColor) {
        final GradientDrawable g = new GradientDrawable();
        g.setShape(GradientDrawable.RECTANGLE);
        g.setColor(fill);
        g.setCornerRadius(radius);
        if (strokeWidth > 0) g.setStroke(strokeWidth, strokeColor);
        return g;
    }

    private GradientDrawable roundedWithStroke(int fill, int radius, int strokeWidth, int strokeColor) {
        return rounded(fill, radius, strokeWidth, strokeColor);
    }

    private GradientDrawable roundedTop(int fill, int radius, int strokeColor) {
        final GradientDrawable g = new GradientDrawable();
        g.setShape(GradientDrawable.RECTANGLE);
        g.setColor(fill);
        g.setCornerRadii(new float[]{radius, radius, radius, radius, 0, 0, 0, 0});
        g.setStroke(dp(1), strokeColor);
        return g;
    }

    private static int mix(int c1, int c2, float ratioC1) {
        final float r = Math.max(0f, Math.min(1f, ratioC1));
        final int r1 = (c1 >> 16) & 0xff, g1 = (c1 >> 8) & 0xff, b1 = c1 & 0xff;
        final int r2 = (c2 >> 16) & 0xff, g2 = (c2 >> 8) & 0xff, b2 = c2 & 0xff;
        return 0xff000000 | ((int) (r1 * r + r2 * (1 - r)) << 16) | ((int) (g1 * r + g2 * (1 - r)) << 8) | (int) (b1 * r + b2 * (1 - r));
    }

    private TextView text(String value, float sp, int c, Typeface tf) {
        final TextView v = new TextView(this);
        v.setText(value);
        v.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        v.setTextColor(c);
        v.setTypeface(tf);
        return v;
    }

    private TextView chip(String value, int colorValue, int bg, int strokeColor) {
        final TextView v = text(value, 9, colorValue, Typeface.DEFAULT_BOLD);
        v.setLetterSpacing(0.08f);
        v.setPadding(dp(9), dp(4), dp(9), dp(4));
        v.setGravity(Gravity.CENTER);
        v.setBackground(roundedWithStroke(bg, dp(20), strokeColor == 0 ? 0 : dp(1), strokeColor));
        return v;
    }

    private TextView hudPill(String value) {
        final TextView v = text(value, 9, Color.parseColor("#EAF7F6"), Typeface.DEFAULT_BOLD);
        v.setLetterSpacing(0.04f);
        v.setPadding(dp(8), dp(5), dp(8), dp(5));
        v.setBackground(rounded(Color.parseColor("#CC07121A"), dp(20), dp(1), Color.parseColor("#332DD4BF")));
        return v;
    }

    private android.widget.Button pillButton(String label, boolean primary) {
        final android.widget.Button b = new android.widget.Button(this);
        b.setText(label);
        b.setAllCaps(false);
        b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 13);
        b.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
        if (primary) {
            final GradientDrawable g = new GradientDrawable(GradientDrawable.Orientation.LEFT_RIGHT, new int[]{Color.parseColor("#2DD4BF"), Color.parseColor("#57E0C9")});
            g.setCornerRadius(dp(16));
            b.setBackground(g);
            b.setTextColor(Color.parseColor("#04221F"));
        } else {
            b.setBackground(roundedWithStroke(color(R.color.studio_surface2), dp(16), dp(1), color(R.color.studio_border)));
            b.setTextColor(color(R.color.studio_teal));
        }
        b.setPadding(dp(10), dp(9), dp(10), dp(9));
        b.setMinHeight(dp(42));
        b.setStateListAnimator(null);
        b.setAllCaps(false);
        return b;
    }

    private android.widget.Button smallPill(String label) {
        return pillButton(label, false);
    }

    private android.widget.Button smallGhostButton(String label) {
        final android.widget.Button b = new android.widget.Button(this);
        b.setText(label);
        b.setAllCaps(false);
        b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 10);
        b.setTextColor(color(R.color.studio_teal));
        b.setTypeface(Typeface.DEFAULT_BOLD);
        b.setBackground(roundedWithStroke(color(R.color.studio_chip), dp(14), dp(1), color(R.color.studio_border)));
        b.setPadding(dp(8), dp(4), dp(8), dp(4));
        b.setMinHeight(dp(30));
        b.setMinimumHeight(dp(30));
        b.setStateListAnimator(null);
        return b;
    }

    private android.widget.Button smallPillDanger(String label) {
        final android.widget.Button b = smallPill(label);
        b.setTextColor(color(R.color.studio_red));
        b.setBackground(roundedWithStroke(mix(color(R.color.studio_red), color(R.color.studio_surface), 0.16f), dp(14), dp(1), mix(color(R.color.studio_red), color(R.color.studio_surface), 0.55f)));
        return b;
    }

    private void addTop(LinearLayout parent, View child, int topDp) {
        final LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(topDp);
        parent.addView(child, lp);
    }

    private void addButtonRow(LinearLayout parent, View... views) {
        final LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < views.length; i++) {
            final LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = dp(8);
            row.addView(views[i], lp);
        }
        addTop(parent, row, 8);
    }

    private void addSmallCtlRow(LinearLayout row, View... views) {
        for (int i = 0; i < views.length; i++) {
            final LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = dp(5);
            row.addView(views[i], lp);
        }
    }

    private int color(int res) { return getColor(res); }
    private int dp(int v) { return Math.round(TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v, getResources().getDisplayMetrics())); }

    private void setCameraStatus(String value, int colorRes) {
        if (mCameraStatus != null) {
            mCameraStatus.setTextColor(color(colorRes));
            mCameraStatus.setText(value);
        }
    }

    private static String describe(Throwable t) {
        final String m = t.getMessage();
        return t.getClass().getSimpleName() + (m == null || m.isEmpty() ? "" : ": " + m);
    }

    private static String sanitize(String s) {
        if (s == null || s.isEmpty()) return "x";
        return s.replaceAll("[^A-Za-z0-9_.-]", "_");
    }

    private static String arrayText(double[] a) {
        if (a == null) return "null";
        final StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < a.length; i++) { if (i > 0) sb.append(", "); sb.append(String.format(Locale.US, "%.6g", a[i])); }
        return sb.append(']').toString();
    }

    private static String matrixText(double[][] m) {
        if (m == null) return "null";
        final StringBuilder sb = new StringBuilder();
        for (double[] row : m) sb.append(arrayText(row)).append(' ');
        return sb.toString().trim();
    }

    private static ViewOutlineProvider roundOutline(final int radius) {
        return new ViewOutlineProvider() {
            @Override public void getOutline(View view, android.graphics.Outline outline) {
                outline.setRoundRect(0, 0, view.getWidth(), view.getHeight(), radius);
            }
        };
    }

    private void toast(String msg) {
        try { Toast.makeText(this, msg, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {}
    }

    // =====================================================================
    // Adapters / custom views
    // =====================================================================

    private final class DarkSpinnerAdapter extends ArrayAdapter<String> {
        DarkSpinnerAdapter(Context c, int res) { super(c, res); }
        private TextView styled(int position) {
            final TextView tv = new TextView(StudioActivity.this);
            tv.setText(getItem(position));
            tv.setTextColor(color(R.color.studio_text));
            tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
            tv.setPadding(dp(10), dp(8), dp(10), dp(8));
            tv.setSingleLine(false);
            return tv;
        }
        @Override public View getView(int position, View convertView, ViewGroup parent) {
            final TextView tv = styled(position);
            tv.setBackgroundColor(Color.TRANSPARENT);
            return tv;
        }
        @Override public View getDropDownView(int position, View convertView, ViewGroup parent) {
            final TextView tv = styled(position);
            tv.setBackgroundColor(color(R.color.studio_surface2));
            tv.setTextColor(color(R.color.studio_text));
            return tv;
        }
    }

    private final class GalleryAdapter extends BaseAdapter {
        @Override public int getCount() { return mGalleryPhotoFiles.size(); }
        @Override public Object getItem(int position) { return mGalleryPhotoFiles.get(position); }
        @Override public long getItemId(int position) { return position; }

        @Override public View getView(final int position, View convertView, ViewGroup parent) {
            final String file = mGalleryPhotoFiles.get(position);
            final StudioSession s = mGallerySession;
            final LinearLayout item = new LinearLayout(StudioActivity.this);
            item.setOrientation(LinearLayout.VERTICAL);
            item.setPadding(0, 0, 0, dp(2));
            final FrameLayout box = new FrameLayout(StudioActivity.this);
            box.setBackgroundColor(Color.parseColor("#0A141D"));
            box.setClipToOutline(true);
            box.setOutlineProvider(roundOutline(dp(14)));
            final ImageView iv = new ImageView(StudioActivity.this);
            iv.setScaleType(ImageView.ScaleType.CENTER_CROP);
            iv.setBackgroundColor(Color.parseColor("#0B1622"));
            iv.setContentDescription("照片 " + file);
            box.addView(iv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
            final TextView badge = text(mGallerySelection.contains(file) ? "✓" : "", 13, Color.parseColor("#04221F"), Typeface.DEFAULT_BOLD);
            badge.setGravity(Gravity.CENTER);
            badge.setBackground(rounded(mGallerySelection.contains(file) ? color(R.color.studio_teal) : Color.parseColor("#660B1622"), dp(16), dp(1), mGallerySelection.contains(file) ? color(R.color.studio_teal) : Color.parseColor("#66EAF3F8")));
            final FrameLayout.LayoutParams blp = new FrameLayout.LayoutParams(dp(26), dp(26), Gravity.TOP | Gravity.END);
            blp.topMargin = dp(6); blp.rightMargin = dp(6);
            box.addView(badge, blp);
            item.addView(box, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, mGalleryCellPx));
            final TextView cap = text(file.replace("IMG_", "").replace("_cam" + (s == null ? "" : ""), " · ") , 8, color(R.color.studio_muted), Typeface.DEFAULT);
            cap.setMaxLines(2);
            cap.setPadding(dp(2), dp(4), dp(2), 0);
            final JSONObject entry = s == null ? null : s.photoEntry(file);
            final long bytes = entry == null ? (s == null ? 0 : new File(s.dir, file).length()) : entry.optLong("bytes", 0);
            cap.setText(String.format(Locale.US, "%.1f KB · %s", bytes / 1024.0, entry == null ? "?" : (entry.optInt("width", 0) + "×" + entry.optInt("height", 0))));
            item.addView(cap);
            final String path = s == null ? "" : new File(s.dir, file).getAbsolutePath();
            final String key = file + "@" + (s == null ? "?" : s.id);
            iv.setTag(key);
            final Bitmap cached = mThumbCache.get(key);
            if (cached != null) {
                iv.setImageBitmap(cached);
            } else {
                mThumbExecutor.execute(new Runnable() {
                    @Override public void run() {
                        final Bitmap bmp = decodeSampled(path, 360);
                        if (bmp != null) mThumbCache.put(key, bmp);
                        runOnUiThread(new Runnable() {
                            @Override public void run() {
                                if (bmp != null && key.equals(iv.getTag())) iv.setImageBitmap(bmp);
                            }
                        });
                    }
                });
            }
            item.setContentDescription("照片 " + file + (mGallerySelection.contains(file) ? " 已选" : ""));
            return item;
        }
    }

    /** Dark circular shutter: outer teal ring, inner off-white disc, press affordance; disabled dim. */
    private static final class ShutterButton extends View {
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        private boolean pressed = false;
        ShutterButton(Context c) {
            super(c);
            setClickable(true);
            setFocusable(true);
            setBackground(null);
        }
        @Override public void setEnabled(boolean enabled) { super.setEnabled(enabled); invalidate(); }
        @Override public boolean onTouchEvent(android.view.MotionEvent e) {
            if (!isEnabled()) return false;
            if (e.getAction() == android.view.MotionEvent.ACTION_DOWN) { pressed = true; invalidate(); }
            else if (e.getAction() == android.view.MotionEvent.ACTION_UP || e.getAction() == android.view.MotionEvent.ACTION_CANCEL) { pressed = false; invalidate(); }
            return super.onTouchEvent(e);
        }
        @Override protected void onDraw(Canvas canvas) {
            super.onDraw(canvas);
            final float cx = getWidth() / 2f, cy = getHeight() / 2f;
            final float r = Math.min(cx, cy);
            final boolean en = isEnabled();
            // outer ring
            p.setStyle(Paint.Style.STROKE);
            p.setStrokeWidth(Math.max(2f, r * 0.075f));
            p.setColor(en ? Color.parseColor("#2DD4BF") : Color.parseColor("#3A4A57"));
            canvas.drawCircle(cx, cy, r * 0.90f, p);
            // inner disc
            p.setStyle(Paint.Style.FILL);
            p.setColor(en ? (pressed ? Color.parseColor("#B7F5EC") : Color.parseColor("#F1F7FA")) : Color.parseColor("#2A3742"));
            canvas.drawCircle(cx, cy, r * 0.66f, p);
            // center accent dot
            p.setColor(en ? Color.parseColor("#F3B54A") : Color.parseColor("#4A5B68"));
            canvas.drawCircle(cx, cy, r * 0.11f, p);
        }
    }

    /** Small compass/aperture brand mark. */
    private static final class ApertureMarkView extends View {
        private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        ApertureMarkView(Context c) { super(c); setContentDescription("寻径影像实验室光圈标识"); }
        @Override protected void onDraw(Canvas canvas) {
            super.onDraw(canvas);
            final float cx = getWidth() / 2f, cy = getHeight() / 2f, r = Math.min(cx, cy);
            p.setStyle(Paint.Style.STROKE);
            p.setStrokeWidth(Math.max(2f, r * 0.11f));
            p.setColor(Color.parseColor("#2DD4BF"));
            canvas.drawCircle(cx, cy, r * 0.86f, p);
            p.setStrokeWidth(Math.max(1.5f, r * 0.085f));
            p.setColor(Color.parseColor("#8FF0E2"));
            for (int i = 0; i < 6; i++) {
                final double a = Math.PI * 2 * i / 6 + 0.45;
                final float x1 = cx + (float) Math.cos(a) * r * 0.18f, y1 = cy + (float) Math.sin(a) * r * 0.18f;
                final float x2 = cx + (float) Math.cos(a) * r * 0.76f, y2 = cy + (float) Math.sin(a) * r * 0.76f;
                canvas.drawLine(x1, y1, x2, y2, p);
            }
            p.setStyle(Paint.Style.FILL);
            p.setColor(Color.parseColor("#F3B54A"));
            canvas.drawCircle(cx, cy, r * 0.18f, p);
            // compass tick
            p.setColor(Color.parseColor("#EAF3F8"));
            canvas.drawCircle(cx + r * 0.55f, cy - r * 0.55f, r * 0.08f, p);
        }
    }

    /** 4:3 portrait camera preview surface inside the rounded hero. */
    private static final class AspectTextureView extends TextureView {
        AspectTextureView(Context c) { super(c); }
        @Override protected void onMeasure(int widthMeasureSpec, int heightMeasureSpec) {
            final int width = MeasureSpec.getSize(widthMeasureSpec);
            final int height = Math.round(width * 4f / 3f);
            setMeasuredDimension(width, height);
        }
    }
}
