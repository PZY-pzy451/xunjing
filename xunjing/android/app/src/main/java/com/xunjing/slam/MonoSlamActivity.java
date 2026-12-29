package com.xunjing.slam;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.Matrix;
import android.graphics.RectF;
import android.graphics.SurfaceTexture;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCaptureSession;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraDevice;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.CaptureRequest;
import android.hardware.camera2.params.StreamConfigurationMap;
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
import android.util.Range;
import android.util.Size;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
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
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * v2.0.0 寻径·单目 SLAM — 新默认入口。
 *
 * PURE MONOCULAR / NO IMU: this Activity never touches SensorManager or ImuCapture.
 *   Camera2 TextureView preview + ImageReader YUV_420_888 (640×480 preferred, 4:3 fallback)
 *   → Y-plane grayscale → JNI libmono_slam (self-developed mono_vo, T_wc, arbitrary relative
 *   scale) → transparent GLES overlay (tracked features, projected map points, PiP world 3D
 *   with trajectory / point cloud / object boxes / XYZ axes / frustum) + async YOLO on a
 *   separate executor (v3.1 hybrid COCO-320 + OIV7-320 new_indoor29; selectable COCO / OIV7 modes) → semantic objects & colored map.
 *   Maps saved offline as mono_maps/<id>/map.json; Map library + 3D viewer are separate
 *   Activities.  v1.0 Studio (“标定与采集”), classic capture and old SLAM remain reachable.
 */
public final class MonoSlamActivity extends Activity {
    private static final String TAG = "MonoSlam";
    private static final String PREFS = "mono_slam_prefs";
    private static final String P_FIRST = "first_run_done";
    private static final String P_EMU_CAL = "use_emulator_debug_cal";
    private static final String P_YOLO_ENABLED = "yolo_enabled";
    private static final String P_YOLO_ENABLED_V21 = "yolo_enabled_v21"; // v21: new key, default OFF, old pref intentionally NOT inherited
    private static final String P_DYNAMIC_MASK = "dynamic_mask_enabled"; // v5.1 default ON
    private static final String P_SLAM_BA = "slamv2_local_ba_exp";      // v6.0 experimental, default OFF
    private static final String P_SLAM_RELOC = "slamv2_reloc_exp";      // v6.0 experimental, default OFF
    private static final String P_SLAM_MAP_BUILD = "slamv21_map_build_exp"; // v7.0 build ORB KF DB only (min 1000/1000), default OFF
    private static final String P_SLAM_MAP_LOAD = "slamv21_map_load_exp";   // v7.0 load prior + prior reloc (30/25, try20), default OFF
    private static final String P_YOLO_MODE = "yolo_mode"; // v3.1: 0 hybrid, 1 coco, 2 oiv7-new29, 3 oiv7-416
    private static final String P_VO_PERF_SPEED = "vo_perf_speed"; // true=speed-first (default), false=accuracy-first
    private static final int REQ_CAMERA = 0xCA21;
    private static final int YOLO_STRIDE_LIVE = 8;
    private static final int YOLO_STRIDE_REPLAY = 10;

    // ---- threading
    private HandlerThread camThread;
    private Handler camHandler;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private ExecutorService yoloExec, replayExec, ioExec;
    private CameraManager cameraManager;

    // ---- prefs / calibration
    private SharedPreferences prefs;
    private boolean mFirstRun = true;
    private boolean mShowGuide = false;
    private boolean mShowPerm = false;
    private boolean mUseEmuCalib = false;
    private volatile MonoCalibration mCal;
    private volatile String mEngineCalId = "";
    private volatile MonoSlamEngine mEngine;
    private final Object mEngineLock = new Object();

    // ---- permission
    private boolean mPermAsked = false, mPermDenied = false, mPermDialogShowing = false;

    // ---- camera
    private CameraCatalog.Catalog mCatalog;
    private List<CameraCatalog.Entry> mCams = new ArrayList<>();
    private int mCamIndex = 0;
    private CameraCatalog.Entry mSelectedEntry, mLastLiveEntry;
    private volatile Size mAnalysisSize, mPreviewSize;
    private volatile int mAnalysisW = 640, mAnalysisH = 480;
    private volatile int mSensorOrient = 90;
    private volatile String mActiveCamId = "";
    private volatile boolean mCameraReady = false, mOpening = false, mSurfaceAvailable = false, mEnumerating = false;
    private int mCamGen = 0;
    private CameraDevice mDevice;
    private CameraCaptureSession mSession;
    private ImageReader mYuvReader;
    private Surface mPreviewSurface;
    private int mCamFrameSeq = 0;
    private String mYuvSizesText = "", mPreviewSizesText = "";
    private Runnable mOpenTimeout;
    private volatile int mOverlayW = 0, mOverlayH = 0;

    // ---- VO processing
    private volatile boolean mRunning = false;
    private volatile boolean mStartedOnce = false;
    private volatile int mLastState = -1; // -1 idle
    private volatile int mDisplayState = STATE_IDLE;
    private static final int STATE_IDLE = -1, STATE_PAUSED = -2, STATE_OFFLINE_DONE = -3;
    private volatile float mLastProcessMs = 0, mAvgVoMs = 0, mAvgLatencyMs = 0, mVoFps = 0, mPoseHz = 0;
    private volatile int mLastTracked = 0, mLastMapPts = 0, mLastInliers = 0, mLastResets = 0;
    private volatile int mLastInitAttempt = 0, mLastInitRestarts = 0;
    private volatile float mLastInitParallax = 0;
    private volatile int mTotalFrames = 0, mTrackingFrames = 0, mTotalPoses = 0, mTotalLost = 0, mTotalResets = 0;
    private volatile int mFirstTrackFrame = -1;
    private volatile int mLastFrameIndex = -1;
    private volatile long mLastPoseUtc = 0, mSlamStartMs = 0, mLastFrameUtc = 0;
    private volatile String mLastEvent = "";
    private volatile String mStateMessage = "";
    private volatile float mGlFps = 0;
    private long mWinStartNs = 0;
    private int mWinFrames = 0, mWinPoses = 0;

    // ---- v2.1 performance instrumentation / modes (task-19)
    private final PerfStats mPerf = new PerfStats();
    private boolean mYoloEnabled = false; // v21 default OFF (was true in v20 -> heavy per-frame YOLO)
    private int mVoPerfMode = 0; // 0 = speed-first (default), 1 = accuracy-first
    private byte[] mGrayBuf, mI420Buf; // reused live buffers (Y gray / colour I420 for YOLO)
    private int[] mReplayPx; private byte[] mReplayGray; // reused replay decode buffers
    private final BitmapFactory.Options mReplayOpts = new BitmapFactory.Options();

    // ---- pose / map / objects
    private final Object mTrajLock = new Object();
    private final ArrayList<PoseRec> mTrajectory = new ArrayList<>();
    private volatile boolean mLastPoseValid = false;
    private volatile float[] mLastRwc = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    private volatile float[] mLastTwc = new float[3];
    private volatile float[] mMapPtsVol = new float[0]; // n * 6: x,y,z,id,obs,created
    private final Object mObjLock = new Object();
    private final LinkedHashMap<Integer, SemObject> mObjects = new LinkedHashMap<>();
    private final Map<Integer, Integer> mPointClass = new HashMap<>();
    private int mNextObjId = 1;

    // ---- YOLO
    private volatile MonoYolo mYolo;
    private volatile boolean mYoloReady = false, mYoloLoading = false;
    private volatile int mYoloMode = MonoYolo.MODE_HYBRID; // v3.1 detector mode
    private volatile String mYoloStatus = "加载中…";
    private final AtomicBoolean mYoloInFlight = new AtomicBoolean(false);
    private final AtomicInteger mYoloPending = new AtomicInteger(0);
    private volatile List<MonoYolo.Detection> mLastBoxes = Collections.emptyList();
    private volatile long mLastBoxesAtMs = 0;
    private volatile int mLastBoxesW = 640, mLastBoxesH = 480;
    // v5.1 dynamic person/animal mask (mono_vo 1.2.0)
    private volatile boolean mDynamicMaskEnabled = true;
    private volatile int mLastDynBoxes = 0, mLastDynKlt = 0, mLastDynPx = 0, mLastSeg = -1;
    private volatile boolean mLastDynApplied = false;
    private volatile int mLastDynLogFrame = -1;
    private Button mDynMaskBtn;
    // v6.0 mono_vo 2.0.0 experimental BA/reloc (OFF by default; flags applied only at engine create; toggles recreate engine)
    private volatile boolean mSlamBaEnabled = false, mSlamRelocEnabled = false;
    private Button mSlamBaBtn, mSlamRelocBtn;
    private volatile int mSlamBaRuns = 0, mSlamRelocAtt = 0, mSlamRelocOk = 0, mSlamKfStored = 0, mLastSlamV2LogFrame = -1;
    private volatile double mSlamBaMs = 0, mSlamRelocMs = 0;
    // v7.0 mono_vo 2.1 map persistence (experimental, default OFF)
    private volatile boolean mSlamMapBuild = false, mSlamMapLoad = false, mSlamMapSaving = false;
    private Button mSlamMapBuildBtn, mSlamMapLoadBtn, mSlamMapSaveBtn;
    private TextView mSlamMapStateText;
    private volatile boolean mMapLoaded = false, mPriorAtt = false, mPriorOk = false;
    private volatile int mMapLoadedLm = 0, mMapLoadedKf = 0, mPriorMatches = 0, mPriorInliers = 0, mPriorKfs = 0, mPriorAttTotal = 0, mPriorOkTotal = 0, mMapRecoveries = 0;
    private volatile double mPriorMs = 0, mPriorMsTotal = 0;
    private volatile int mYoloRuns = 0, mYoloDetsTotal = 0, mYoloLastFrame = -1;
    private volatile float mYoloLastMs = 0, mYoloLastPre = 0, mYoloLastFwd = 0, mYoloLastPost = 0;
    private volatile String mYoloLastClasses = "", mYoloLastError = "", mYoloTestSummary = "";
    private volatile boolean mShowBoxes = true;
    private volatile int mRejectedLowConf = 0;

    // ---- replay
    private volatile boolean mReplayMode = false, mReplayRunning = false, mReplayDone = false, mReplayAbort = false;
    private volatile int mReplayIndex = 0, mReplayTotal = 0, mReplayProcessed = 0, mReplayPoseCount = 0;
    private volatile long mReplayStartMs = 0, mReplayElapsedMs = 0;
    private volatile float mReplayFps = 0;
    private volatile String mReplaySummary = "";
    private volatile String mLastSavedMapId = "";

    // ---- UI
    private FrameLayout mRoot, mPreviewSlot;
    private LinearLayout mMainRoot;
    private PreviewFitFrame mPreviewFrame;
    private TextureView mTextureView;
    private ImageView mReplayImage;
    private SlamGlOverlayView mGlOverlay;
    private SlamHudView mHudView;
    private TextView mHudCam, mHudFps, mHudState, mPlaceholder;
    private LinearLayout mGuideOverlay, mPermOverlay;
    private TextView mStateBig, mStateBadge, mStateSub;
    private TextView mTvPoseHz, mTvLatency, mTvVoFps, mTvFeat, mTvMap, mTvGl;
    private TextView mStripYolo, mStripInfo;
    private Button mPrimaryBtn, mResetBtn, mSaveBtn, mLibraryBtn, mView3dBtn, mMoreBtn, mHelpBtn;
    private Button mAdvancedToggle;
    private LinearLayout mMetricsBox, mStripBox;
    private boolean mAdvancedShown = false;
    private int mLogLastState = -1;
    private long mAppLogPerfMs = 0;
    // v4.1 3-step onboarding
    private int mGuideStep = 0;
    private TextView mGuideTitle, mGuideBody, mGuideStepLabel;
    private Button mGuideNext, mGuidePrev, mGuideSkip;
    private LinearLayout mGuideDots;
    private FrameLayout mMorePanel;
    private ScrollView mMoreScroll;

    /** v21 lean UI: recursively hide long non-button TextViews (debug/explanation) while keeping buttons + short status. */
    private static void hideLongNotes(View v) {
        if (v == null) return;
        if (v instanceof Button || v instanceof EditText || v instanceof Spinner) return;
        if (v instanceof TextView) {
            CharSequence t = ((TextView) v).getText();
            if (t != null && t.length() > 70) { v.setVisibility(View.GONE); return; }
        }
        if (v instanceof ViewGroup) {
            ViewGroup g = (ViewGroup) v;
            for (int i = 0; i < g.getChildCount(); i++) hideLongNotes(g.getChildAt(i));
        }
    }
    private TextView mMoreYoloInfo, mMoreObjects, mMoreStats, mMoreCamInfo, mMoreDiag, mMoreReplayInfo, mMoreTestInfo, mMorePerf;
    private Button mPerfModeBtn, mYoloToggleBtn;
    private Button[] mYoloModeBtns;
    private TextView mYoloModeInfo;
    private volatile String mYoloCompareSummary = "";
    private Spinner mCamSpinner;
    private ArrayAdapter<String> mCamAdapter;
    private boolean mMoreOpen = false;
    private boolean mCamSpinnerUpdating = false;
    private boolean mSaving = false;
    private final Runnable mGlPulse = new Runnable() {
        @Override public void run() {
            if (mGlOverlay != null && mPreviewFrame != null && mPreviewFrame.getVisibility() == View.VISIBLE && !mShowGuide && !mShowPerm && !mMoreOpen) {
                try { mGlOverlay.requestRender(); } catch (Throwable ignored) {}
            }
            ui.postDelayed(this, 32);
        }
    };

    // =====================================================================
    // Lifecycle
    // =====================================================================

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        AppLog.init(this);
        AppLog.installCrashHandler(this);
        prefs = getSharedPreferences(PREFS, MODE_PRIVATE);
        mUseEmuCalib = prefs.getBoolean(P_EMU_CAL, false);
        mYoloEnabled = prefs.getBoolean(P_YOLO_ENABLED_V21, false); // v21: default OFF; More button can opt in; old v20 pref not read
        mDynamicMaskEnabled = prefs.getBoolean(P_DYNAMIC_MASK, true); // v5.1: filter walking people default ON
        mSlamBaEnabled = prefs.getBoolean(P_SLAM_BA, false);           // v6.0 experimental: default OFF
        mSlamRelocEnabled = prefs.getBoolean(P_SLAM_RELOC, false);     // v6.0 experimental: default OFF
        mSlamMapBuild = prefs.getBoolean(P_SLAM_MAP_BUILD, false);     // v7.0 persistence experiment: default OFF
        mSlamMapLoad = prefs.getBoolean(P_SLAM_MAP_LOAD, false);
        mYoloMode = prefs.getInt(P_YOLO_MODE, MonoYolo.MODE_HYBRID);
        if (mYoloMode < 0 || mYoloMode > 3) mYoloMode = MonoYolo.MODE_HYBRID;
        mVoPerfMode = prefs.getBoolean(P_VO_PERF_SPEED, true) ? 0 : 1;
        // v4.1: fresh installs AND existing v4.0 installs see the new 3-step guide once.
        mFirstRun = !prefs.getBoolean(P_FIRST, false) || !prefs.getBoolean("guide_v41_done", false);
        mShowGuide = mFirstRun;
        setupEdgeToEdge();
        cameraManager = (CameraManager) getSystemService(Context.CAMERA_SERVICE);
        camThread = new HandlerThread("mono-camera", android.os.Process.THREAD_PRIORITY_URGENT_DISPLAY);
        Log.i(TAG, "THREAD_PRIORITY camera=" + android.os.Process.THREAD_PRIORITY_URGENT_DISPLAY + " (URGENT_DISPLAY) yolo=" + android.os.Process.THREAD_PRIORITY_BACKGROUND + " (BACKGROUND)");
        camThread.start();
        camHandler = new Handler(camThread.getLooper());
        yoloExec = Executors.newSingleThreadExecutor();
        replayExec = Executors.newSingleThreadExecutor();
        ioExec = Executors.newSingleThreadExecutor();
        mCal = MonoCalibration.forMi8se(this, 640, 480);
        setContentView(buildUi());
        // v21 lean: hide long debug/explanation TextViews on main + More (keep Buttons and short statuses).
        hideLongNotes(mMainRoot); hideLongNotes(mMoreScroll);
        mCamAdapter = new ArrayAdapter<String>(this, android.R.layout.simple_spinner_item) {
            @Override public View getView(int position, View convertView, ViewGroup parent) {
                TextView tv = new TextView(MonoSlamActivity.this);
                tv.setText(getItem(position)); tv.setTextColor(getColor(R.color.studio_text)); tv.setTextSize(11); tv.setPadding(MonoUi.dp(MonoSlamActivity.this, 8), MonoUi.dp(MonoSlamActivity.this, 6), 8, 6); return tv;
            }
            @Override public View getDropDownView(int position, View convertView, ViewGroup parent) {
                TextView tv = new TextView(MonoSlamActivity.this);
                tv.setText(getItem(position)); tv.setTextColor(getColor(R.color.studio_text)); tv.setBackgroundColor(getColor(R.color.studio_surface2)); tv.setTextSize(11); tv.setPadding(MonoUi.dp(MonoSlamActivity.this, 8), MonoUi.dp(MonoSlamActivity.this, 8), 8, 8); return tv;
            }
        };
        mCamAdapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        mCamSpinner.setAdapter(mCamAdapter);
        mCamSpinner.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                if (mCamSpinnerUpdating) return;
                if (position >= 0 && position < mCams.size() && position != mCamIndex) switchCamera(position);
            }
            @Override public void onNothingSelected(AdapterView<?> parent) {}
        });
        startYoloLoader();
        mShowPerm = !mFirstRun && !hasCameraPermission();
        applyOverlayVisibility();
        updateAllUi();
        if (!mFirstRun && !hasCameraPermission()) requestCameraPermission();
        ui.post(mTicker);
        ui.postDelayed(mGlPulse, 500);
        Log.i(TAG, "ON_CREATE v" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE + " first_run=" + mFirstRun + " perm=" + hasCameraPermission() + " emu_calib=" + mUseEmuCalib);
        AppLog.event("APP", "onCreate v" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE + " first_run=" + mFirstRun + " perm=" + hasCameraPermission() + " device=" + Build.MANUFACTURER + " " + Build.MODEL + " Android " + Build.VERSION.RELEASE + " API " + Build.VERSION.SDK_INT);
        AppLog.metric("version", BuildConfig.VERSION_NAME + " (" + BuildConfig.VERSION_CODE + ")");
        AppLog.metric("device", Build.MANUFACTURER + " " + Build.MODEL + " / Android " + Build.VERSION.RELEASE + " API " + Build.VERSION.SDK_INT);
        Log.i(TAG, "PURE_MONOCULAR path: main flow never reads IMU/SensorManager");
    }

    @Override protected void onResume() {
        super.onResume();
        AppLog.event("APP", "onResume");
        ui.removeCallbacks(mTicker); ui.post(mTicker);
        if (mTextureView != null && mTextureView.isAvailable()) mSurfaceAvailable = true;
        if (mGlOverlay != null && mPreviewFrame != null && mPreviewFrame.getVisibility() == View.VISIBLE) { try { mGlOverlay.onResume(); } catch (Throwable ignored) {} }
        if (hasCameraPermission()) {
            mShowPerm = false;
            if (mFirstRun) { mShowGuide = true; applyOverlayVisibility(); }
            else { applyOverlayVisibility(); ensureCameraFlow(); }
        } else {
            if (!mFirstRun) { mShowPerm = true; applyOverlayVisibility(); }
            updatePermText();
        }
        refreshMore();
        updateAllUi();
    }

    @Override protected void onPause() {
        AppLog.event("APP", "onPause running=" + mRunning + " replay=" + mReplayRunning + " state=" + mLastState);
        ui.removeCallbacks(mTicker);
        ui.removeCallbacks(mGlPulse);
        if (mReplayRunning) { mReplayAbort = true; mReplayRunning = false; }
        closeCamera();
        mSurfaceAvailable = false;
        try { if (mGlOverlay != null) mGlOverlay.onPause(); } catch (Throwable ignored) {}
        super.onPause();
    }

    /**
     * v2.1.1 BACK fix (found during API29 validation): pressing BACK while the More/perf panel or the
     * first-run guide is open must close that overlay instead of finishing the Activity (it previously
     * dropped straight to the launcher). Library/3D are separate Activities whose default BACK returns
     * to the caller (library→home, 3D→library/home for 3D opened from the library).
     */
    @Override public void onBackPressed() {
        if (mMoreOpen) { closeMore(); return; }
        if (mShowGuide) { dismissGuide(); return; }
        super.onBackPressed();
    }

    @Override protected void onDestroy() {
        AppLog.event("APP", "onDestroy");
        ui.removeCallbacks(mTicker);
        mReplayAbort = true; mReplayRunning = false;
        closeCamera();
        camHandler.post(new Runnable() { @Override public void run() { synchronized (mEngineLock) { if (mEngine != null) { mEngine.close(); mEngine = null; } } } });
        try { if (camThread != null) camThread.quitSafely(); } catch (Throwable ignored) {}
        if (yoloExec != null) yoloExec.shutdownNow();
        if (replayExec != null) replayExec.shutdownNow();
        if (ioExec != null) ioExec.shutdownNow();
        final MonoYolo y = mYolo;
        if (y != null) { try { y.close(); } catch (Throwable ignored) {} }
        super.onDestroy();
    }

    private void setupEdgeToEdge() {
        getWindow().setStatusBarColor(Color.TRANSPARENT);
        getWindow().setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
            try { getWindow().setNavigationBarContrastEnforced(false); } catch (Throwable ignored) {}
        } else {
            getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }
    }

    // =====================================================================
    // Permission / first-run guide
    // =====================================================================

    private boolean hasCameraPermission() { return checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED; }

    private void requestCameraPermission() {
        mPermAsked = true;
        Log.i(TAG, "PERM request CAMERA");
        requestPermissions(new String[]{Manifest.permission.CAMERA}, REQ_CAMERA);
    }

    @Override public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode != REQ_CAMERA) return;
        boolean granted = grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED;
        Log.i(TAG, "PERM result granted=" + granted);
        if (granted) {
            mPermDenied = false; mShowPerm = false;
            applyOverlayVisibility();
            ensureCameraFlow();
        } else {
            mPermDenied = true; mShowPerm = true;
            applyOverlayVisibility(); updatePermText();
            showPermissionDialog();
        }
        updateAllUi();
    }

    private void updatePermText() {
        if (mPermOverlay == null) return;
        TextView t = (TextView) mPermOverlay.findViewWithTag("perm_help");
        TextView st = (TextView) mPermOverlay.findViewWithTag("perm_status");
        if (t == null || st == null) return;
        boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
        if (mPermDenied && !rationale) {
            st.setText("● 相机权限被拒绝 / 永久拒绝");
            t.setText("单目 SLAM 需要 CAMERA 权限实时读取 YUV 帧。请点「打开系统设置」→ 权限 → 相机 → 允许；返回后自动继续。未授权时不会读取相机，也不会崩溃。");
        } else if (mPermDenied) {
            st.setText("● 尚未授予 CAMERA（已拒绝一次）");
            t.setText("仅用于本机实时相机 YUV→灰度帧（预览 + 单目 VO + YOLO），不申请存储/网络/位置/麦克风权限，不读取 IMU。可点「重新请求」，或到系统设置开启。");
        } else {
            st.setText("● 等待相机授权");
            t.setText("需要 CAMERA 运行时权限。所有帧仅在本机内存/GPU 处理；地图写入应用专属目录；无网络权限。");
        }
    }

    private void showPermissionDialog() {
        if (isFinishing() || mPermDialogShowing) return;
        boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("需要相机权限 · CAMERA")
                .setMessage(rationale ? "单目 SLAM 的实时预览、灰度帧 VO 与 YOLO 需要相机权限；不申请网络/存储/位置/麦克风，也不使用 IMU。\n\n可点「重新请求」再次弹出系统授权。"
                        : "相机权限已被拒绝，系统可能不再弹框。\n\n请到系统设置 → 权限 → 相机 → 允许；返回后会自动重新打开相机。")
                .setPositiveButton("重新请求", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) { requestCameraPermission(); } })
                .setNeutralButton("打开系统设置", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) { openAppSettings(); } })
                .setNegativeButton("暂不", null)
                .setOnDismissListener(new DialogInterface.OnDismissListener() { @Override public void onDismiss(DialogInterface d) { mPermDialogShowing = false; } })
                .show();
        mPermDialogShowing = true;
    }

    private void openAppSettings() {
        try { startActivity(new Intent(Settings.ACTION_APPLICATION_DETAILS_SETTINGS, Uri.fromParts("package", getPackageName(), null)).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)); }
        catch (Throwable t) { toast("无法打开系统设置"); }
    }

    private void dismissGuide() {
        mFirstRun = false; mShowGuide = false; mGuideStep = 0;
        prefs.edit().putBoolean(P_FIRST, true).putBoolean("guide_v41_done", true).apply();
        AppLog.event("GUIDE", "dismissed");
        if (!hasCameraPermission()) { mShowPerm = true; applyOverlayVisibility(); updatePermText(); requestCameraPermission(); }
        else { mShowPerm = false; applyOverlayVisibility(); ensureCameraFlow(); }
        updateAllUi();
    }

    private void applyOverlayVisibility() {
        if (mPreviewFrame == null) return;
        boolean showPreview = !mShowGuide && !mShowPerm && !mMoreOpen;
        mGuideOverlay.setVisibility(mShowGuide ? View.VISIBLE : View.GONE);
        mPermOverlay.setVisibility(mShowPerm ? View.VISIBLE : View.GONE);
        int target = showPreview ? View.VISIBLE : View.GONE;
        if (mPreviewFrame.getVisibility() != target) {
            mPreviewFrame.setVisibility(target);
            if (showPreview) { try { mGlOverlay.onResume(); } catch (Throwable ignored) {} }
            else { try { mGlOverlay.onPause(); } catch (Throwable ignored) {} }
        }
        if (mMorePanel != null) mMorePanel.setVisibility(mMoreOpen ? View.VISIBLE : View.GONE);
        if (showPreview && hasCameraPermission()) camHandler.postDelayed(new Runnable() { @Override public void run() { runOnUiThread(new Runnable() { @Override public void run() { if (mTextureView != null && mTextureView.isAvailable()) { mSurfaceAvailable = true; ensureCameraFlow(); } } }); } }, 250);
    }

    // =====================================================================
    // UI construction
    // =====================================================================

    private View buildUi() {
        mRoot = new FrameLayout(this);
        mRoot.setBackground(MonoUi.gradientBg());
        mRoot.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                v.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });
        mMainRoot = new LinearLayout(this);
        mMainRoot.setOrientation(LinearLayout.VERTICAL);
        mRoot.addView(mMainRoot, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));

        // compact header
        LinearLayout header = new LinearLayout(this); header.setOrientation(LinearLayout.HORIZONTAL); header.setGravity(Gravity.CENTER_VERTICAL);
        header.setPadding(MonoUi.dp(this, 14), MonoUi.dp(this, 4), MonoUi.dp(this, 12), MonoUi.dp(this, 2));
        TextView mark = MonoUi.text(this, "◎", 27, getColor(R.color.studio_teal), Typeface.DEFAULT);
        mark.setGravity(Gravity.CENTER); mark.setBackground(MonoUi.rounded(getColor(R.color.studio_teal_soft), MonoUi.dp(this, 24), MonoUi.dp(this, 1), getColor(R.color.studio_teal)));
        header.addView(mark, new LinearLayout.LayoutParams(MonoUi.dp(this, 40), MonoUi.dp(this, 40)));
        LinearLayout hb = new LinearLayout(this); hb.setOrientation(LinearLayout.VERTICAL);
        LinearLayout.LayoutParams hblp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f); hblp.leftMargin = MonoUi.dp(this, 9);
        TextView ht = MonoUi.title(this, "寻径·单目 SLAM", 19, getColor(R.color.studio_text)); ht.setLetterSpacing(0.02f);
        hb.addView(ht);
        TextView hs = MonoUi.text(this, "单目扫描 · v" + BuildConfig.VERSION_NAME + " · 自动日志", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT); hs.setLetterSpacing(0.06f);
        hb.addView(hs);
        header.addView(hb, hblp);
        mMoreBtn = MonoUi.small(this, "更多");
        mMoreBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openMore(); } });
        header.addView(mMoreBtn);
        mMainRoot.addView(header);

        // state hero
        LinearLayout hero = MonoUi.card(this);
        hero.setPadding(MonoUi.dp(this, 14), MonoUi.dp(this, 10), MonoUi.dp(this, 14), MonoUi.dp(this, 10));
        LinearLayout.LayoutParams heroLp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT);
        heroLp.leftMargin = MonoUi.dp(this, 14); heroLp.rightMargin = MonoUi.dp(this, 14); heroLp.topMargin = MonoUi.dp(this, 3);
        mMainRoot.addView(hero, heroLp);
        LinearLayout heroTop = new LinearLayout(this); heroTop.setOrientation(LinearLayout.HORIZONTAL); heroTop.setGravity(Gravity.CENTER_VERTICAL);
        TextView hl = MonoUi.text(this, "扫描状态", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT_BOLD); hl.setLetterSpacing(0.06f);
        heroTop.addView(hl, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        heroTop.addView(MonoUi.chip(this, "单目 · 相对尺度", getColor(R.color.studio_teal), getColor(R.color.studio_teal_soft), 0));
        hero.addView(heroTop);
        LinearLayout stateRow = new LinearLayout(this); stateRow.setOrientation(LinearLayout.HORIZONTAL); stateRow.setGravity(Gravity.CENTER_VERTICAL);
        mStateBig = MonoUi.title(this, "IDLE", 23, getColor(R.color.studio_muted));
        stateRow.addView(mStateBig, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        mStateBadge = MonoUi.chip(this, "未开始", getColor(R.color.studio_muted), getColor(R.color.studio_chip), getColor(R.color.studio_border));
        stateRow.addView(mStateBadge);
        MonoUi.addTop(this, hero, stateRow, 4);
        mStateSub = MonoUi.text(this, "", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        mStateSub.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, hero, mStateSub, 2);
        // v4.1: six engineering metrics are collapsed under "高级：性能数据" (hidden by default).
        mMetricsBox = new LinearLayout(this); mMetricsBox.setOrientation(LinearLayout.VERTICAL); mMetricsBox.setVisibility(View.GONE);
        LinearLayout rowA = new LinearLayout(this); rowA.setOrientation(LinearLayout.HORIZONTAL);
        mTvPoseHz = addStatBox(rowA, "位姿输出");
        mTvLatency = addStatBox(rowA, "VO 延迟");
        mTvVoFps = addStatBox(rowA, "VO 帧率");
        mMetricsBox.addView(rowA);
        LinearLayout rowB = new LinearLayout(this); rowB.setOrientation(LinearLayout.HORIZONTAL);
        mTvFeat = addStatBox(rowB, "特征点");
        mTvMap = addStatBox(rowB, "地图点");
        mTvGl = addStatBox(rowB, "GLES 渲染");
        LinearLayout.LayoutParams rblp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT); rblp.topMargin = MonoUi.dp(this, 5);
        mMetricsBox.addView(rowB, rblp);
        MonoUi.addTop(this, hero, mMetricsBox, 7);
        LinearLayout advRow = new LinearLayout(this); advRow.setOrientation(LinearLayout.HORIZONTAL); advRow.setGravity(Gravity.CENTER_VERTICAL);
        mAdvancedToggle = MonoUi.small(this, "高级：性能数据 ▾");
        mAdvancedToggle.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setAdvancedShown(!mAdvancedShown); } });
        Button logBtn = MonoUi.small(this, "日志与诊断");
        logBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open log page from main"); startActivity(new Intent(MonoSlamActivity.this, LogDiagActivity.class)); } });
        addRowBtn(advRow, mAdvancedToggle, 1.1f); addRowBtn(advRow, logBtn, 1f);
        MonoUi.addTop(this, hero, advRow, 6);

        // preview slot (flex)
        mPreviewSlot = new FrameLayout(this);
        mMainRoot.addView(mPreviewSlot, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        mPreviewFrame = new PreviewFitFrame(this);
        mPreviewFrame.setAspect(3, 4);
        mPreviewFrame.setBackgroundColor(Color.parseColor("#050B12"));
        mPreviewSlot.addView(mPreviewFrame, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.CENTER));
        mTextureView = new TextureView(this);
        mTextureView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture surface, int width, int height) { onTextureAvailable(surface, width, height); }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture surface, int width, int height) { configurePreviewTransform(); }
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture surface) { mSurfaceAvailable = false; closeCamera(); return true; }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture surface) { }
        });
        mPreviewFrame.addView(mTextureView, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mReplayImage = new ImageView(this); mReplayImage.setScaleType(ImageView.ScaleType.FIT_XY); mReplayImage.setBackgroundColor(Color.BLACK); mReplayImage.setVisibility(View.GONE);
        mPreviewFrame.addView(mReplayImage, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mGlOverlay = new SlamGlOverlayView(this);
        mPreviewFrame.addView(mGlOverlay, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mHudView = new SlamHudView(this);
        mPreviewFrame.addView(mHudView, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mPlaceholder = MonoUi.text(this, "实时相机预览准备中…\n请授权相机", 12, getColor(R.color.studio_dim), Typeface.DEFAULT_BOLD);
        mPlaceholder.setGravity(Gravity.CENTER); mPlaceholder.setLetterSpacing(0.06f);
        mPreviewFrame.addView(mPlaceholder, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT, Gravity.CENTER));
        mHudCam = hudPill("CAM — · YUV —"); addHudPill(mHudCam, Gravity.TOP | Gravity.START, 8, 8);
        mHudFps = hudPill("VO — fps · GL — fps"); addHudPill(mHudFps, Gravity.TOP | Gravity.END, 8, 8);
        mHudState = hudPill("● 等待开始"); addHudPill(mHudState, Gravity.BOTTOM | Gravity.START, 8, 8);
        mPreviewFrame.addOnLayoutChangeListener(new View.OnLayoutChangeListener() {
            @Override public void onLayoutChange(View v, int l, int t, int r, int b, int ol, int ot, int or, int ob) {
                mOverlayW = r - l; mOverlayH = b - t;
            }
        });
        mGuideOverlay = buildGuideOverlay();
        mPreviewSlot.addView(mGuideOverlay, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mPermOverlay = buildPermOverlay();
        mPreviewSlot.addView(mPermOverlay, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));

        // strip
        LinearLayout strip = new LinearLayout(this); strip.setOrientation(LinearLayout.VERTICAL);
        strip.setPadding(MonoUi.dp(this, 16), MonoUi.dp(this, 4), MonoUi.dp(this, 16), MonoUi.dp(this, 2));
        mStripYolo = MonoUi.text(this, "YOLO 加载中…", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        mStripYolo.setSingleLine(true); mStripYolo.setEllipsize(android.text.TextUtils.TruncateAt.END);
        strip.addView(mStripYolo);
        mStripInfo = MonoUi.text(this, "", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        mStripInfo.setSingleLine(true); mStripInfo.setEllipsize(android.text.TextUtils.TruncateAt.END);
        strip.addView(mStripInfo);
        mStripBox = strip; strip.setVisibility(View.GONE);
        mMainRoot.addView(strip, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));

        // fixed bottom controls
        LinearLayout bottom = new LinearLayout(this); bottom.setOrientation(LinearLayout.VERTICAL);
        bottom.setPadding(MonoUi.dp(this, 10), MonoUi.dp(this, 6), MonoUi.dp(this, 10), MonoUi.dp(this, 6));
        bottom.setBackground(MonoUi.rounded(getColor(R.color.studio_nav), 0, 0, 0));
        bottom.setBackground(new GradientDrawable(GradientDrawable.Orientation.TOP_BOTTOM, new int[]{0xCC0A141D, 0xFF08121B}));
        LinearLayout row1 = new LinearLayout(this); row1.setOrientation(LinearLayout.HORIZONTAL);
        mPrimaryBtn = MonoUi.pill(this, "开始扫描", true); mPrimaryBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { onPrimaryClicked(); } });
        mResetBtn = MonoUi.pill(this, "重置地图", false); mResetBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmReset(); } });
        mSaveBtn = MonoUi.pill(this, "保存地图", true); mSaveBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { saveMapInteractive(); } });
        mResetBtn.setVisibility(View.GONE); // available under "高级：性能数据"
        addRowBtn(row1, mPrimaryBtn, 1.6f); addRowBtn(row1, mResetBtn, 1f); addRowBtn(row1, mSaveBtn, 1f);
        bottom.addView(row1);
        LinearLayout row2 = new LinearLayout(this); row2.setOrientation(LinearLayout.HORIZONTAL);
        mLibraryBtn = MonoUi.pill(this, "地图库", false); mLibraryBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLibrary(); } });
        mView3dBtn = MonoUi.pill(this, "3D 视图", false); mView3dBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { open3D(); } });
        mHelpBtn = MonoUi.pill(this, "帮助", false); mHelpBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open help from main"); startActivity(new Intent(MonoSlamActivity.this, HelpActivity.class)); } });
        addRowBtn(row2, mLibraryBtn, 1f); addRowBtn(row2, mView3dBtn, 1f); addRowBtn(row2, mHelpBtn, 1f);
        LinearLayout.LayoutParams r2lp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT); r2lp.topMargin = MonoUi.dp(this, 5);
        bottom.addView(row2, r2lp);
        mMainRoot.addView(bottom, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));

        // More / diagnostics panel (full-screen overlay inside root; previewFrame is hidden while open)
        mMorePanel = buildMorePanel();
        mMorePanel.setVisibility(View.GONE);
        mRoot.addView(mMorePanel, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        return mRoot;
    }

    private TextView addStatBox(LinearLayout row, String label) {
        LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL); box.setGravity(Gravity.CENTER);
        box.setPadding(MonoUi.dp(this, 4), MonoUi.dp(this, 5), MonoUi.dp(this, 4), MonoUi.dp(this, 5));
        box.setBackground(MonoUi.rounded(getColor(R.color.studio_chip), MonoUi.dp(this, 11), MonoUi.dp(this, 1), getColor(R.color.studio_border)));
        TextView val = MonoUi.bold(this, "--", 12, getColor(R.color.studio_text)); val.setGravity(Gravity.CENTER);
        TextView lab = MonoUi.text(this, label, 8, getColor(R.color.studio_dim), Typeface.DEFAULT); lab.setGravity(Gravity.CENTER);
        box.addView(val); box.addView(lab);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        lp.leftMargin = MonoUi.dp(this, 3); lp.rightMargin = MonoUi.dp(this, 3);
        row.addView(box, lp);
        return val;
    }

    private TextView hudPill(String s) {
        TextView v = MonoUi.text(this, s, 8.5f, Color.parseColor("#EAF7F6"), Typeface.DEFAULT_BOLD);
        v.setPadding(MonoUi.dp(this, 7), MonoUi.dp(this, 4), MonoUi.dp(this, 7), MonoUi.dp(this, 4));
        v.setBackground(MonoUi.rounded(Color.parseColor("#CC07121A"), MonoUi.dp(this, 18), MonoUi.dp(this, 1), Color.parseColor("#552DD4BF")));
        return v;
    }

    private void addHudPill(TextView v, int gravity, int mx, int my) {
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT, gravity);
        lp.leftMargin = MonoUi.dp(this, mx); lp.rightMargin = MonoUi.dp(this, mx); lp.topMargin = MonoUi.dp(this, my); lp.bottomMargin = MonoUi.dp(this, my);
        mPreviewFrame.addView(v, lp);
    }

    private void addRowBtn(LinearLayout row, View v, float weight) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, weight);
        lp.leftMargin = MonoUi.dp(this, 3); lp.rightMargin = MonoUi.dp(this, 3);
        row.addView(v, lp);
    }

    /** v4.1: 3-step friendly onboarding (replaces the old long technical guide). */
    private LinearLayout buildGuideOverlay() {
        LinearLayout outer = new LinearLayout(this); outer.setOrientation(LinearLayout.VERTICAL); outer.setGravity(Gravity.CENTER);
        outer.setPadding(MonoUi.dp(this, 14), MonoUi.dp(this, 14), MonoUi.dp(this, 14), MonoUi.dp(this, 14));
        outer.setClickable(true);
        LinearLayout card = new LinearLayout(this); card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(MonoUi.dp(this, 20), MonoUi.dp(this, 18), MonoUi.dp(this, 20), MonoUi.dp(this, 16));
        card.setBackground(MonoUi.rounded(MonoUi.mix(getColor(R.color.studio_teal), getColor(R.color.studio_surface), 0.08f), MonoUi.dp(this, 22), MonoUi.dp(this, 1), getColor(R.color.studio_teal)));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        TextView brand = MonoUi.text(this, "欢迎使用寻径", 9.5f, getColor(R.color.studio_teal), Typeface.DEFAULT_BOLD); brand.setLetterSpacing(0.1f);
        top.addView(brand, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        mGuideStepLabel = MonoUi.mono(this, "1 / 3", 10, getColor(R.color.studio_muted)); top.addView(mGuideStepLabel);
        card.addView(top);
        mGuideTitle = MonoUi.title(this, "", 21, getColor(R.color.studio_text)); mGuideTitle.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, card, mGuideTitle, 8);
        mGuideBody = MonoUi.text(this, "", 12, getColor(R.color.studio_text), Typeface.DEFAULT); mGuideBody.setLineSpacing(MonoUi.dp(this, 4), 1.18f); MonoUi.addTop(this, card, mGuideBody, 9);
        mGuideDots = new LinearLayout(this); mGuideDots.setOrientation(LinearLayout.HORIZONTAL); mGuideDots.setGravity(Gravity.CENTER_VERTICAL); MonoUi.addTop(this, card, mGuideDots, 14);
        LinearLayout btns = new LinearLayout(this); btns.setOrientation(LinearLayout.HORIZONTAL); btns.setGravity(Gravity.CENTER_VERTICAL);
        mGuideSkip = MonoUi.small(this, "跳过"); mGuideSkip.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { dismissGuide(); } });
        mGuidePrev = MonoUi.small(this, "上一步"); mGuidePrev.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setGuideStep(Math.max(0, mGuideStep - 1)); } });
        mGuideNext = MonoUi.pill(this, "下一步", true); mGuideNext.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (mGuideStep < 2) setGuideStep(mGuideStep + 1); else dismissGuide(); } });
        btns.addView(mGuideSkip); btns.addView(mGuidePrev); btns.addView(mGuideNext, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT); blp.topMargin = MonoUi.dp(this, 14);
        card.addView(btns, blp);
        TextView tip = MonoUi.text(this, "提示：相机画面只在手机本地处理；不联网。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT); MonoUi.addTop(this, card, tip, 8);
        outer.addView(card, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));
        outer.setVisibility(View.GONE);
        setGuideStep(0);
        return outer;
    }

    private void setGuideStep(int step) {
        mGuideStep = Math.max(0, Math.min(2, step));
        final String[] titles = {"① 允许相机，对准场景", "② 开始扫描，缓慢移动", "③ 保存并查看结果"};
        final String[] bodies = {
                "首次使用请允许相机权限。找一个光线充足、有纹理的地方（书架、桌椅、走廊等），不要正对纯白墙。\n\n静止不动或只在原地转动，画面会一直提示「正在初始化」，这是正常的。",
                "点下方绿色「开始扫描」，然后缓慢平移或转动手机，让画面有明显变化。\n\n看到「正在扫描」就说明开始记录了。若提示「暂时跟丢」，回到刚才的位置或放慢动作即可。\n\n这是单目扫描，距离为相对尺度，不是米制。",
                "暂停后点「保存地图」。之后可以在「地图库」看 3D，在「更多」里规划路线、打开稠密重建或导出日志包。\n\n随时可以回来继续扫描；地图会保存在手机里。"
        };
        if (mGuideTitle != null) mGuideTitle.setText(titles[mGuideStep]);
        if (mGuideBody != null) mGuideBody.setText(bodies[mGuideStep]);
        if (mGuideStepLabel != null) mGuideStepLabel.setText((mGuideStep + 1) + " / 3");
        if (mGuideNext != null) mGuideNext.setText(mGuideStep == 2 ? "开始使用" : "下一步");
        if (mGuidePrev != null) { mGuidePrev.setVisibility(mGuideStep == 0 ? View.GONE : View.VISIBLE); }
        if (mGuideDots != null) {
            mGuideDots.removeAllViews();
            for (int i = 0; i < 3; i++) {
                TextView d = MonoUi.text(this, i == mGuideStep ? "●" : "○", 12, i == mGuideStep ? getColor(R.color.studio_teal) : getColor(R.color.studio_dim), Typeface.DEFAULT);
                LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.WRAP_CONTENT); lp.rightMargin = MonoUi.dp(this, 5); mGuideDots.addView(d, lp);
            }
        }
    }

    private void setAdvancedShown(boolean show) {
        mAdvancedShown = show;
        if (mMetricsBox != null) mMetricsBox.setVisibility(show ? View.VISIBLE : View.GONE);
        if (mResetBtn != null) mResetBtn.setVisibility(show ? View.VISIBLE : View.GONE);
        if (mAdvancedToggle != null) mAdvancedToggle.setText(show ? "收起高级数据 ▴" : "高级：性能数据 ▾");
        AppLog.event("UI", "advanced metrics shown=" + show);
        updateAllUi();
    }

    private LinearLayout buildPermOverlay() {
        LinearLayout outer = new LinearLayout(this); outer.setOrientation(LinearLayout.VERTICAL); outer.setGravity(Gravity.CENTER);
        outer.setPadding(MonoUi.dp(this, 6), MonoUi.dp(this, 6), MonoUi.dp(this, 6), MonoUi.dp(this, 6)); outer.setClickable(true);
        LinearLayout card = new LinearLayout(this); card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(MonoUi.dp(this, 16), MonoUi.dp(this, 14), MonoUi.dp(this, 16), MonoUi.dp(this, 12));
        card.setBackground(MonoUi.rounded(MonoUi.mix(getColor(R.color.studio_amber), getColor(R.color.studio_surface), 0.09f), MonoUi.dp(this, 22), MonoUi.dp(this, 1), MonoUi.mix(getColor(R.color.studio_amber), getColor(R.color.studio_surface), 0.6f)));
        TextView t1 = MonoUi.text(this, "相机权限 · CAMERA", 9, getColor(R.color.studio_amber), Typeface.DEFAULT_BOLD); t1.setLetterSpacing(0.1f); card.addView(t1);
        TextView title = MonoUi.title(this, "实时单目 SLAM 需要相机预览", 20, getColor(R.color.studio_text)); MonoUi.addTop(this, card, title, 4);
        TextView st = MonoUi.bold(this, "● 检查权限…", 13, getColor(R.color.studio_amber)); st.setTag("perm_status"); MonoUi.addTop(this, card, st, 8);
        TextView help = MonoUi.text(this, "", 11, getColor(R.color.studio_muted), Typeface.DEFAULT); help.setTag("perm_help"); help.setLineSpacing(MonoUi.dp(this, 3), 1.14f); MonoUi.addTop(this, card, help, 4);
        Button req = MonoUi.pill(this, "重新请求相机权限", true); req.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { requestCameraPermission(); } });
        Button set = MonoUi.pill(this, "打开系统设置", false); set.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openAppSettings(); } });
        LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL);
        addRowBtn(row, req, 1.1f); addRowBtn(row, set, 1f);
        MonoUi.addTop(this, card, row, 10);
        TextView tip = MonoUi.text(this, "不申请存储/位置/麦克风/网络权限；主 SLAM 流程不读取 IMU。授权后自动枚举相机并打开预览；点「开始 SLAM」开始真实帧处理。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        tip.setLineSpacing(MonoUi.dp(this, 2), 1.14f); MonoUi.addTop(this, card, tip, 8);
        outer.addView(card, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT));
        outer.setVisibility(View.GONE);
        return outer;
    }

    // ---- More / diagnostics panel
    private FrameLayout buildMorePanel() {
        FrameLayout panel = new FrameLayout(this);
        panel.setBackground(MonoUi.gradientBg());
        panel.setClickable(true);
        LinearLayout root = new LinearLayout(this); root.setOrientation(LinearLayout.VERTICAL);
        LinearLayout hdr = new LinearLayout(this); hdr.setOrientation(LinearLayout.HORIZONTAL); hdr.setGravity(Gravity.CENTER_VERTICAL);
        hdr.setPadding(MonoUi.dp(this, 12), MonoUi.dp(this, 6), MonoUi.dp(this, 12), MonoUi.dp(this, 4));
        Button back = MonoUi.small(this, "‹ 返回实时"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); } });
        hdr.addView(back);
        TextView title = MonoUi.title(this, "  更多 · 工具与诊断", 18, getColor(R.color.studio_text));
        hdr.addView(title, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        root.addView(hdr);
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true); sv.setVerticalScrollBarEnabled(false);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(MonoUi.dp(this, 14), MonoUi.dp(this, 2), MonoUi.dp(this, 14), MonoUi.dp(this, 28));
        sv.addView(c, new ScrollView.LayoutParams(ScrollView.LayoutParams.MATCH_PARENT, ScrollView.LayoutParams.WRAP_CONTENT));
        mMoreScroll = sv;

        // --- v4.1 常用（先用户动作，后高级工具/诊断）
        LinearLayout wcard = MonoUi.card(this);
        wcard.addView(sectionTitle("世界地图 · v22 统一 World"));
        Button qWorld = MonoUi.pill(this, "● 世界地图 · 图层/标注/人员", true);
        qWorld.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open world library from More"); closeMore(); startActivity(new Intent(MonoSlamActivity.this, WorldMapActivity.class)); } });
        MonoUi.addTop(this, wcard, qWorld, 6);
        TextView qWorldNote = MonoUi.text(this, "一个 World 一张卡：稀疏/稠密自动配对，语义/人员/标注/导航/回环分图层。旧地图保留。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qWorldNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, wcard, qWorldNote, 4);
        MonoUi.addTop(this, c, wcard, 8);

        // --- v4.1 常用（先用户动作，后高级工具/诊断）
        LinearLayout qcard = MonoUi.card(this);
        qcard.addView(sectionTitle("常用"));
        Button stream = MonoUi.pill(this, "实时 VIO · 近场地图  /  v21 精简", true);
        stream.setOnClickListener(v -> {closeMore(); startActivity(new Intent(this,StreamActivity.class));});
        MonoUi.addTop(this,qcard,stream,6);
        Button qDense = MonoUi.pill(this, "● 稠密重建 · 查看 3D 网格", true);
        qDense.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open dense from More"); closeMore(); startActivity(new Intent(MonoSlamActivity.this, DenseMapActivity.class)); } });
        Button qSpatial = MonoUi.pill(this, "● 空间导航 · 规划路线", true);
        qSpatial.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open spatial from More"); closeMore(); openSpatial(false); } });
        MonoUi.addRow(this, qcard, 6, qDense, qSpatial);
        Button qLog = MonoUi.pill(this, "● 日志与诊断 · 导出日志包", false);
        qLog.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open log page from More"); closeMore(); startActivity(new Intent(MonoSlamActivity.this, LogDiagActivity.class)); } });
        Button qHelp = MonoUi.pill(this, "使用帮助与限制", false);
        qHelp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); startActivity(new Intent(MonoSlamActivity.this, HelpActivity.class)); } });
        MonoUi.addRow(this, qcard, 6, qLog, qHelp);
        Button qReplay = MonoUi.pill(this, "离线回放演示（EuRoC 真实帧 · 自动保存）", false);
        qReplay.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); startReplay(); } });
        MonoUi.addTop(this, qcard, qReplay, 6);
        // v17.0.0 experiment: OFFLINE C++ loop-closure post-processing demo page (host600 demo package -> on-device C++ JNI; not current map/online)
        Button qLoop = MonoUi.pill(this, "● 回环优化（离线·实验）· host600 demo", false);
        qLoop.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { AppLog.event("UI", "open loop closure from More"); closeMore(); try { startActivity(new Intent(MonoSlamActivity.this, LoopClosureActivity.class)); } catch (Throwable t) { toast("无法打开回环优化页：" + t); } } });
        MonoUi.addTop(this, qcard, qLoop, 6);
        TextView qLoopNote = MonoUi.text(this, "离线后处理 DEMO（v17 新）：外部 push host600 四件套 → 手机本机真跑 C++17 回环（27 loops / 556 行 / host 25.4s；AVD 更慢）；**不是当前地图/不在线/不更新地图点/不回灌 VO/不写标定 profile；无 GT 不算 ATE**；仅离线实验，Mi8SE/arm64 运行未测。v16 on-device ESDF+A* 保留。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qLoopNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qLoopNote, 4);
        mDynMaskBtn = MonoUi.small(this, "过滤走动的人（YOLO person/animal）：开");
        mDynMaskBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleDynamicMask(); } });
        MonoUi.addTop(this, qcard, mDynMaskBtn, 6);
        TextView qDynNote = MonoUi.text(this, "默认开：仅把 YOLO 的 person/动物框（score≥0.25，外扩 8px）传给 VO 剔除特征；不传 vehicle 等静态误检；空框/过期/关闭时完全走旧无 mask 路径。长时移动场景 host 有收益，短序列不保证（详见帮助/README）。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qDynNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qDynNote, 4);
        Button qWarehouse = MonoUi.pill(this, "● 仓库检测与分割 · VIO 栅格验证", false);
        qWarehouse.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); try { startActivity(new Intent(MonoSlamActivity.this, WarehouseSemanticActivity.class)); } catch (Throwable t) { toast("无法打开仓库语义页：" + t); } } });
        MonoUi.addTop(this, qcard, qWarehouse, 6);
        TextView qWhNote = MonoUi.text(this, "本机 YOLO 四类检测与 UNet 七类分割；仅 Isaac 单场景合成域 held-out 样例，真实仓库未验证、非 live、不用于导航安全。默认检测入口已改为家庭室内物品检测。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qWhNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qWhNote, 4);
        Button qHomeDet = MonoUi.pill(this, "● 家庭室内物品检测（真实 COCO 24 类）", false);
        qHomeDet.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); try { startActivity(new Intent(MonoSlamActivity.this, HomeDetectActivity.class)); } catch (Throwable t) { toast("无法打开家庭室内检测页：" + t); } } });
        MonoUi.addTop(this, qcard, qHomeDet, 6);
        TextView qHomeNote = MonoUi.text(this, "本机 OpenCV DNN 运行 24 类家庭室内 YOLOv8n（COCO 预训练 24 类 allowlist，非微调；微调更差仅留证）：真实 COCO val2017 室内家居子集重 split 699 图（489/104/106，含少量展示场景）；5 张 held-out 真实测试图；host mAP50 .5631/.3939（Android 未对 GT 打分）；无 person/宠物/车辆；非全屋/低光/任意家居；非实例分割/无跟踪/非 live/不用于导航安全；AGPL-3.0。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qHomeNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qHomeNote, 4);
        // v10.0.0 experiment (v8 stable base): dynamic camera-IMU calibration data capture (continuous YUV->JPEG + FASTEST IMU -> ZIP)
        Button qDynCal = MonoUi.pill(this, "● 动态标定采集（实验 · 相机+IMU 连续采集）", false);
        qDynCal.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); try { startActivity(new Intent(MonoSlamActivity.this, DynamicCalibActivity.class)); } catch (Throwable t) { toast("无法打开动态标定采集页：" + t); } } });
        MonoUi.addTop(this, qcard, qDynCal, 6);
        TextView qDynCalNote = MonoUi.text(this, "v10 实验新功能（基于 v8 稳定分支）：Camera2 连续 YUV→JPEG（约 20–30fps 目标）+ SENSOR_DELAY_FASTEST 加速度计/陀螺（同一 elapsedRealtime 时基）30–120s → frames/*.jpg + imu.csv + frames.csv + meta.json → ZIP 供 vio_calib 离线标定。本页只采集原始数据，不自动完成标定（td/t 仍需真机数据+离线 VIO）；需 CAMERA 权限；API35 AVD 已实测，Mi 8 SE 真机未测。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qDynCalNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qDynCalNote, 4);
        // v11.0.0 experiment: on-device calibration (select calib_dynamic session -> VO trajectory -> hand-eye R/td/QC)
        Button qOnDevCal = MonoUi.pill(this, "● 本机标定（R/td · 实验 · 手机端）", false);
        qOnDevCal.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); try { startActivity(new Intent(MonoSlamActivity.this, OnDeviceCalibActivity.class)); } catch (Throwable t) { toast("无法打开本机标定页：" + t); } } });
        MonoUi.addTop(this, qcard, qOnDevCal, 6);
        TextView qOnDevCalNote = MonoUi.text(this, "v14 新主前端：**gyro幅值门控 KLT g25° + B10 f_scale=0.002**（|angle(R_rel)−去静偏gyro积分角|>25° 剔边，只用幅值、非VIO；B10 options JSON f.002，核心未改）；「KLT v13 配置（对照）」保留无门控/f.02；mono_vo/TUM override 保留；结果 `frontend=klt_relrot_gate` vs `klt_relrot`、`ondevice_calibration_kltgate` vs `_klt`；**阈值未降**；QC 不过仍 handeye=null+诊断值（非标定/不写 profile/未用于 SLAM）。\n" + "v13 诊断透明化：QC 未通过但手眼已算出时，页面在清晰分隔的「诊断值 · QC 未通过 · 仅供实验；不是标定 / 不写 profile / 未用于 SLAM」块显示 C++ B10 raw R_cam_imu 矩阵/Euler、td、CI、bias、resid、split、pairs、失败原因；JSON `diagnostic_handeye`/`diagnostic_policy`，`handeye` 仍 null、status=failed；TXT 同；TUM-override PASS 照常输出 handeye；AVD 静态 fail-fast 无诊断；**不降阈值**，诊断值不是标定结果/不可当真机精度。\n" + "v12 实验：选择 calib_dynamic/<session>/ → 手机端主全流程 **KLT 相对旋转**（ORB 角点→KLT 亚像素跟踪 lags 1,2,4→essential→鲁棒 SO(3) 旋转平均→手眼 R_cam_imu/td/零偏/QC）；mono_vo 为 v11 对照/fallback；host TUM 仅手眼验证（分开标注）。ORB+essential 直链 host 负结果（R_err≈180°）不集成。仅 R/td，t 不估；不写 profile；QC 未降阈值（CI>12ms / resid p90>4° 计入 fail）；失败如实、不出假 R/td；AVD 静态采集应提示激励不足/无法标定；Mi 8 SE 真机未测。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qOnDevCalNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qOnDevCalNote, 4);
        // v6.0 experimental mono_vo 2.0.0 BA/reloc toggles (default OFF; toggling recreates engine)
        mSlamBaBtn = MonoUi.small(this, "局部BA（实验）：关");
        mSlamBaBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleSlamBa(); } });
        mSlamRelocBtn = MonoUi.small(this, "重定位（实验）：关");
        mSlamRelocBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleSlamReloc(); } });
        MonoUi.addRow(this, qcard, 6, mSlamBaBtn, mSlamRelocBtn);
        TextView qSlamNote = MonoUi.text(this, "实验开关，默认关；切换会重建引擎（下一帧生效）。BA 用 light 配置（w16/e4/i3）；重定位已降载（ORB600 / 5 关键帧 / 库20 / every8；仅 LOST 同段触发，host ~101ms/次为默认配置参考）。host 结果混合、无回环/跨 reset/持久化、未达 SLAM 级；不宣称稳定收益；关闭=旧 mono_vo 默认路径。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qSlamNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qSlamNote, 4);
        // ---- v7.0 mono_vo 2.1 map persistence experiment (default OFF; build DB -> save -> reopen -> load prior -> replay) ----
        mSlamMapBuildBtn = MonoUi.small(this, "建库模式（实验）：关");
        mSlamMapBuildBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleSlamMapBuild(); } });
        mSlamMapLoadBtn = MonoUi.small(this, "加载旧图重定位（实验）：关");
        mSlamMapLoadBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleSlamMapLoad(); } });
        MonoUi.addRow(this, qcard, 6, mSlamMapBuildBtn, mSlamMapLoadBtn);
        mSlamMapSaveBtn = MonoUi.pill(this, "● 保存SLAM地图（当前图 → mono_maps/slam_map.bin）", false);
        mSlamMapSaveBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { saveSlamMap(); } });
        MonoUi.addTop(this, qcard, mSlamMapSaveBtn, 6);
        mSlamMapStateText = MonoUi.text(this, "SLAM 地图：—", 8.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        mSlamMapStateText.setLineSpacing(MonoUi.dp(this, 2), 1.1f); MonoUi.addTop(this, qcard, mSlamMapStateText, 4);
        TextView qMapNote = MonoUi.text(this, "实验，默认关；先保存再切模式/重启（切换会重建引擎，当前未保存地图会丢）。建库模式：reloc 仅用于建 ORB 关键帧库（minMatch/Inlier=1000，不触发在线 reloc；KFmax150/every6/orb1000，BA关）→ 回放结束点保存当前段。加载旧图：新建引擎后载入 prior，reloc=开、prior 阈值 minMatch30/minInlier25/try20/KFmax150；仅 INITIALIZING 前3次/LOST 自动试 prior；成功则恢复旧 landmarks/KFs/segment/旧世界并直接 TRACKING（不 init/reset）；失败普通 init。只同段已见位置/同相机；回环/位姿图未实现；resets_total 不因 auto-reset 恢复而减少；默认阈值在线 reloc 会 chaining（不要这样长开）。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qMapNote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qMapNote, 4);
        TextView qnote = MonoUi.text(this, "常用入口；下面的 YOLO、内参、性能、诊断与旧入口属于进阶工具，普通扫描无需调整。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        qnote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, qcard, qnote, 5);
        MonoUi.addTop(this, c, qcard, 8);
        root.addView(sv, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        panel.addView(root, new FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));

        // --- YOLO card
        LinearLayout ycard = MonoUi.card(this);
        ycard.addView(sectionTitle("YOLO 语义检测 · 异步后台"));
        mMoreYoloInfo = MonoUi.text(this, "模型加载中…", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        mMoreYoloInfo.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, ycard, mMoreYoloInfo, 4);
        mMoreTestInfo = MonoUi.text(this, "测试图：尚未运行", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        mMoreTestInfo.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, ycard, mMoreTestInfo, 4);
        TextView modeHint = MonoUi.text(this, "模型模式（点击切换；v3.1 默认=室内混合：COCO-320 主检 80 类 + OIV7-320 仅补 new_indoor 29；切换会重启 YOLO 异步加载，不影响 VO/地图）", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
        modeHint.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, ycard, modeHint, 6);
        mYoloModeBtns = new Button[4];
        for (int mi = 0; mi < 4; mi++) {
            final int mm = mi;
            mYoloModeBtns[mi] = MonoUi.small(this, "○ " + MonoYolo.MODE_SHORT[mi]);
            mYoloModeBtns[mi].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { setYoloMode(mm); } });
        }
        MonoUi.addRow(this, ycard, 4, mYoloModeBtns[0], mYoloModeBtns[1]);
        MonoUi.addRow(this, ycard, 4, mYoloModeBtns[2], mYoloModeBtns[3]);
        mYoloModeInfo = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        mYoloModeInfo.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, ycard, mYoloModeInfo, 4);
        Button tb = MonoUi.pill(this, "测试图 · bus.jpg", true); tb.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runYoloTest("yolo_bus.jpg", "bus.jpg"); } });
        Button tl = MonoUi.pill(this, "测试图 · 客厅", true); tl.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runYoloTest("yolo_living_room.jpg", "living_room.jpg"); } });
        Button tk = MonoUi.pill(this, "测试图 · 书架", true); tk.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runYoloTest("yolo_bookcase.jpg", "bookcase.jpg"); } });
        Button tz = MonoUi.pill(this, "测试图 · zidane.jpg", false); tz.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runYoloTest("yolo_zidane.jpg", "zidane.jpg"); } });
        MonoUi.addRow(this, ycard, 8, tb, tl);
        MonoUi.addRow(this, ycard, 6, tk, tz);
        Button cmp = MonoUi.pill(this, "对比模式：bus / 客厅 / 书架 × 混合·COCO·OIV7-416·OIV7新类", true);
        cmp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runYoloCompare(); } });
        MonoUi.addTop(this, ycard, cmp, 8);
        Button tg = MonoUi.small(this, "切换检测框叠加：开/关"); tg.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { mShowBoxes = !mShowBoxes; mHudView.setDetections(mShowBoxes ? mLastBoxes : Collections.<MonoYolo.Detection>emptyList(), mLastBoxesW, mLastBoxesH, mReplayMode ? -1 : mSensorOrient); toast(mShowBoxes ? "检测框：显示" : "检测框：隐藏"); } });
        MonoUi.addTop(this, ycard, tg, 6);
        MonoUi.addTop(this, c, ycard, 8);

        // --- semantic objects card
        LinearLayout ocard = MonoUi.card(this);
        ocard.addView(sectionTitle("语义对象 · 3D 关联（地图点 / 射线）"));
        mMoreObjects = MonoUi.text(this, "尚无对象。开始 TRACKING 并检出对象后自动生成；可用「YOLO 测试图」或「离线回放」验证真实检测。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        mMoreObjects.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, ocard, mMoreObjects, 4);
        MonoUi.addTop(this, c, ocard, 8);

        // --- stats card
        LinearLayout scard = MonoUi.card(this);
        scard.addView(sectionTitle("单目 VO · 运行统计 / 保存"));
        mMoreStats = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.MONOSPACE);
        mMoreStats.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, scard, mMoreStats, 4);
        Button sm = MonoUi.pill(this, "保存当前地图", true); sm.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); saveMapInteractive(); } });
        Button rl = MonoUi.pill(this, "重新加载最近地图", false); rl.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLatestMap(); } });
        MonoUi.addRow(this, scard, 8, sm, rl);
        MonoUi.addTop(this, c, scard, 8);

        // --- v2.1 performance / stage timing card (task-19)
        LinearLayout pcard = MonoUi.card(this);
        pcard.addView(sectionTitle("性能 · 分阶段计时 / 模式（v2.1）"));
        mMorePerf = MonoUi.text(this, "", 9, getColor(R.color.studio_muted), Typeface.MONOSPACE);
        mMorePerf.setTextIsSelectable(true); mMorePerf.setLineSpacing(MonoUi.dp(this, 1), 1.12f); MonoUi.addTop(this, pcard, mMorePerf, 4);
        mPerfModeBtn = MonoUi.pill(this, "VO 模式：速度优先（默认）", false);
        mPerfModeBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleVoPerfMode(); } });
        mYoloToggleBtn = MonoUi.pill(this, "YOLO 检测：开", false);
        mYoloToggleBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleYoloEnabled(); } });
        MonoUi.addRow(this, pcard, 8, mPerfModeBtn, mYoloToggleBtn);
        TextView pn = MonoUi.text(this, "分阶段 P50/P95 为最近 180 帧滑动窗口；切换 VO 模式会重置当前地图。x86_64 benchmark 仅用于无转译性能验证，不冒充 Mi 8 SE 实测。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        pn.setLineSpacing(MonoUi.dp(this, 1), 1.12f); MonoUi.addTop(this, pcard, pn, 6);
        MonoUi.addTop(this, c, pcard, 8);

        // --- camera / calibration card
        LinearLayout ccard = MonoUi.card(this);
        ccard.addView(sectionTitle("相机 · 内参 · 分析帧"));
        mCamSpinner = new Spinner(this); mCamSpinner.setBackground(MonoUi.rounded(getColor(R.color.studio_surface2), MonoUi.dp(this, 10), MonoUi.dp(this, 1), getColor(R.color.studio_border)));
        MonoUi.addTop(this, ccard, mCamSpinner, 4);
        mMoreCamInfo = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.MONOSPACE);
        mMoreCamInfo.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, ccard, mMoreCamInfo, 4);
        Button sch = MonoUi.pill(this, "切换内参：Mi 8 SE / 模拟器调试", false); sch.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { toggleCalibrationScheme(); } });
        Button re = MonoUi.pill(this, "刷新相机列表 / 重开预览", false); re.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); refreshCameras(); } });
        MonoUi.addRow(this, ccard, 8, sch, re);
        MonoUi.addTop(this, c, ccard, 8);

        // --- replay card
        LinearLayout rcard = MonoUi.card(this);
        rcard.addView(sectionTitle("离线回放测试 · 真实 EuRoC MH_01 帧（120 帧）"));
        TextView rn = MonoUi.text(this, "模拟器虚拟相机可能缺少平移视差（会停在 INITIALIZING，属真实状态）。此测试用内置 EuRoC MH_01 cam0 真实灰度帧（752×480，20Hz 时间戳）+ EuRoC 自身 K/D，走完全相同的 JNI 单目 VO / GLES / 异步 YOLO / 语义对象 / 地图保存管线。仅用于验证与演示，不代表 Mi 8 SE 实拍性能。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        rn.setLineSpacing(MonoUi.dp(this, 2), 1.14f); MonoUi.addTop(this, rcard, rn, 4);
        mMoreReplayInfo = MonoUi.text(this, "", 10, getColor(R.color.studio_teal), Typeface.DEFAULT);
        mMoreReplayInfo.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, rcard, mMoreReplayInfo, 4);
        Button rp = MonoUi.pill(this, "离线回放 EuRoC 真实帧（经同一 VO/YOLO）", true); rp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); startReplay(); } });
        MonoUi.addTop(this, rcard, rp, 8);
        MonoUi.addTop(this, c, rcard, 8);

        // --- v3.0 spatial map / scale-grid / A* navigation entry
        LinearLayout v3card = MonoUi.card(this);
        v3card.addView(sectionTitle("v3.0 · 空间地图 / 尺度网格 / A* 导航"));
        TextView v3n = MonoUi.text(this, "查看 2D 地图、规划路线（仅显示、不驱动设备）；详细参数与限制在页面内的「校准地图尺寸 / 技术详情」。", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
        v3n.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, v3card, v3n, 4);
        Button sp1 = MonoUi.pill(this, "空间地图 · 导航 / A*", true);
        sp1.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openSpatial(false); } });
        Button sp2 = MonoUi.pill(this, "合成房间自检（SYNTHETIC）", false);
        sp2.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openSpatial(true); } });
        MonoUi.addRow(this, v3card, 6, sp1, sp2);
        MonoUi.addTop(this, c, v3card, 8);

        // --- v4.0 dense 3D reconstruction card
        LinearLayout v4card = MonoUi.card(this);
        v4card.addView(sectionTitle("v4.0 · 稠密三维重建（Dense 3D 渲染）"));
        TextView v4n = MonoUi.text(this, "查看真实稠密重建（电脑离线重建，手机只负责采集/导出/渲染，不实时生成）；导出关键帧重建包。方法、限制与帮助见稠密页「了解重建与限制」。", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
        v4n.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, v4card, v4n, 4);
        Button d1 = MonoUi.pill(this, "● 稠密地图 · Dense 3D（mesh / 点云 / 线框）", true);
        d1.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openDense(); } });
        Button d2 = MonoUi.pill(this, "导出稠密重建包 ZIP", false);
        d2.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportLatestDenseBundle(); } });
        MonoUi.addRow(this, v4card, 6, d1, d2);
        TextView v4hint = MonoUi.text(this, "提示：关键帧在扫描/回放时自动采集，保存地图后随包导出。", 8.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        v4hint.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, v4card, v4hint, 4);
        MonoUi.addTop(this, c, v4card, 8);

        // --- diagnostics
        LinearLayout dcard = MonoUi.card(this);
        dcard.addView(sectionTitle("诊断 · 引擎 / 相机 / 限制"));
        Button dg = MonoUi.small(this, "刷新诊断");
        dg.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshMore(); } });
        MonoUi.addTop(this, dcard, dg, 4);
        mMoreDiag = MonoUi.text(this, "", 9, getColor(R.color.studio_muted), Typeface.MONOSPACE);
        mMoreDiag.setTextIsSelectable(true); mMoreDiag.setLineSpacing(MonoUi.dp(this, 1), 1.12f); MonoUi.addTop(this, dcard, mMoreDiag, 4);
        MonoUi.addTop(this, c, dcard, 8);

        // --- legacy entries / about
        LinearLayout lcard = MonoUi.card(this);
        lcard.addView(sectionTitle("旧入口 · 兼容（v1.0 Studio / 经典采集 / 旧 SLAM）"));
        Button st = MonoUi.pill(this, "标定与采集 · Studio v1.0", true); st.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openStudio(); } });
        Button oldLib = MonoUi.pill(this, "旧地图库（兼容）", false); oldLib.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); startActivity(new Intent(MonoSlamActivity.this, MonoMapLibraryActivity.class)); } });
        MonoUi.addTop(this, lcard, oldLib, 6);
        Button cl = MonoUi.pill(this, "经典采集页 (v0.4)", false); cl.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLegacy(CaptureActivity.class); } });
        Button os = MonoUi.pill(this, "旧版 SLAM (v0.3)", false); os.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { openLegacy(MainActivity.class); } });
        MonoUi.addRow(this, lcard, 6, cl, os);
        MonoUi.addTop(this, lcard, st, 6);
        Button gd = MonoUi.small(this, "重新显示 3 步使用引导"); gd.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { closeMore(); mShowGuide = true; mFirstRun = true; setGuideStep(0); applyOverlayVisibility(); } });
        MonoUi.addTop(this, lcard, gd, 6);
        TextView about = MonoUi.text(this, "边界：纯单目相对尺度（非米制）；无 IMU/VIO；无回环/全局 BA；无网络；YOLO v3.1 默认室内混合：COCO-320 主检 80 类（conf 0.35）+ OIV7-320 仅补 new_indoor 29 类（conf 0.25，native indoor_filter=3），COCO 80 类按 task21 coco80_fallback 规范化为 OIV7 同义 id/固定色，不重复 person/bus；可在 More 切换 仅COCO（通用）/ 仅OIV7新类 / 仅OIV7-416（v3.0 对照）。task21 host 同数据 mAP50：混合 .4642/.4722 > OIV7-416 .4151 > COCO .3499（统一室内 37 类；host 指标，非 Android mAP）；OIV7-only 对常见类退化，故不再默认。模型权重 AGPL-3.0（来自 semantic_mvp_v3）。IMU 仅「空间地图/导航」页用于重力/尺度锚定，不进入 VO 位姿。物理 Mi 8 SE / OPPO Reno10 未在此环境实测；模拟器实测见报告。旧 SLAM/Studio 入口保留，主流程绝不读取 IMU。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        about.setLineSpacing(MonoUi.dp(this, 2), 1.13f); MonoUi.addTop(this, lcard, about, 8);
        MonoUi.addTop(this, c, lcard, 8);

        return panel;
    }

    private TextView sectionTitle(String s) {
        TextView t = MonoUi.text(this, s, 11, getColor(R.color.studio_teal), Typeface.DEFAULT_BOLD);
        t.setLetterSpacing(0.04f);
        return t;
    }

    // =====================================================================
    // Ticker / UI refresh
    // =====================================================================

    private final Runnable mTicker = new Runnable() {
        @Override public void run() {
            try { tick(); } catch (Throwable t) { Log.w(TAG, "ticker: " + t); }
            ui.postDelayed(this, 350);
        }
    };

    private void tick() {
        if (mShowGuide || mShowPerm || mMoreOpen) return; // keep overlays/More static so accessibility/uiautomator can idle
        if (mGlOverlay != null) mGlFps = mGlOverlay.getFps();
        final long uiT0 = System.nanoTime();
        updateAllUi();
        mPerf.add("ui_update", (System.nanoTime() - uiT0) / 1e6);
        if (!mMoreOpen && !mShowGuide && !mShowPerm && mReplayMode && mOverlayW > 0) {
            // scene update for replay too
        }
        if (!mShowGuide && !mShowPerm && !mMoreOpen) {
            updateScene();
            if (mHudView != null && mGlOverlay != null) {
                int[] r = mGlOverlay.getPipRect();
                mHudView.setPipRect(r);
            }
        }
        if (mMoreOpen) { refreshMore(); hideLongNotes(mMoreScroll); }
        long nowMs = SystemClock.elapsedRealtime();
        if (nowMs - mAppLogPerfMs >= 5000 && (mRunning || mReplayRunning || mLastState >= 0)) {
            mAppLogPerfMs = nowMs;
            AppLog.perf("state=" + mLastState + " running=" + mRunning + " replay=" + mReplayMode + "/" + mReplayIndex + "/" + mReplayTotal + " voHz=" + String.format(Locale.US, "%.1f", mPoseHz) + " avgMs=" + String.format(Locale.US, "%.0f", mAvgLatencyMs) + " voFps=" + String.format(Locale.US, "%.1f", mVoFps) + " tracked=" + mLastTracked + " mapPts=" + mLastMapPts + " glFps=" + String.format(Locale.US, "%.1f", mGlFps) + " yolo=" + (mYoloEnabled ? MonoYolo.modeKey(mYoloMode) : "off") + "/ready=" + mYoloReady + "/runs=" + mYoloRuns + "/dets=" + mYoloDetsTotal + " keyframesStaged=" + DenseKeyframeCapture.pendingCount() + " dynBoxes=" + mLastDynBoxes + " dynApplied=" + mLastDynApplied + " kltRejected=" + mLastDynKlt + " dynPx=" + mLastDynPx + " segment=" + mLastSeg + " yoloLastMs=" + String.format(Locale.US, "%.0f", mYoloLastMs));
        }
    }

    private boolean replayActiveOrDone() { return mReplayMode; }

    private int displayState() {
        if (mReplayMode && mReplayDone) return STATE_OFFLINE_DONE;
        if (!mRunning) {
            if (mReplayMode && mReplayRunning) return mLastState;
            if (mStartedOnce || mReplayMode) return STATE_PAUSED;
            if (!mTrajectoryEmpty()) return STATE_PAUSED;
            return STATE_IDLE;
        }
        if (mLastState < 0) return STATE_IDLE;
        return mLastState;
    }

    private boolean mTrajectoryEmpty() { synchronized (mTrajLock) { return mTrajectory.isEmpty(); } }

    private void updateAllUi() {
        if (mStateBig == null) return;
        int ds = displayState();
        mDisplayState = ds;
        String big, badge, sub; int color;
        switch (ds) {
            case MonoSlamEngine.STATE_INIT: big = "正在初始化"; badge = "请缓慢移动手机"; sub = "对准有纹理的场景，缓慢平移或转动手机。"; color = getColor(R.color.studio_amber); break;
            case MonoSlamEngine.STATE_TRACKING: big = "正在扫描"; badge = "扫描中"; sub = "正在记录轨迹，保持平稳、缓慢移动。"; color = getColor(R.color.studio_green); break;
            case MonoSlamEngine.STATE_LOST: big = "暂时跟丢"; badge = "请回到刚才位置"; sub = "回到刚才的位置，或放慢动作；也可以点暂停再继续。"; color = getColor(R.color.studio_red); break;
            case MonoSlamEngine.STATE_RESET: big = "正在重新扫描"; badge = "正在重新开始"; sub = "正在重新开始，请缓慢移动手机。"; color = getColor(R.color.studio_amber); break;
            case MonoSlamEngine.STATE_ERROR: big = "遇到问题"; badge = "可以重试"; sub = "点「暂停」再「继续」可重试；详情可在「日志与诊断」查看。"; color = getColor(R.color.studio_red); break;
            case STATE_PAUSED: big = "已暂停"; badge = mReplayDone ? "回放完成" : "已暂停"; sub = mReplayDone ? "回放完成，已保存地图。可在地图库 / 更多里查看 3D、路线与稠密重建。" : "已暂停，点「继续扫描」接着来；地图已保留。"; color = getColor(R.color.studio_muted); break;
            case STATE_OFFLINE_DONE: big = "扫描完成"; badge = "回放完成"; sub = "回放完成，已自动保存地图。"; color = getColor(R.color.studio_teal); break;
            default: big = "准备开始"; badge = "未开始"; sub = "对准场景后点下方「开始扫描」，再缓慢平移或转动手机。"; color = getColor(R.color.studio_muted); break;
        }
        if (ds != mLogLastState) { mLogLastState = ds; AppLog.event("STATE", "display=" + ds + " " + big + " running=" + mRunning + " replay=" + mReplayMode); }
        mStateBig.setText(big); mStateBig.setTextColor(color);
        mStateBadge.setText(badge); mStateBadge.setTextColor(color);
        mStateBadge.setBackground(MonoUi.rounded(MonoUi.mix(color, getColor(R.color.studio_surface), 0.16f), MonoUi.dp(this, 18), MonoUi.dp(this, 1), MonoUi.mix(color, getColor(R.color.studio_surface), 0.55f)));
        mStateSub.setText(sub);
        AppLog.metric("state", big + " / " + badge + " (" + ds + ")");
        AppLog.metric("camera", (mReplayMode ? "EuRoC 回放 752x480" : ("CAM " + mActiveCamId + " YUV " + mAnalysisW + "x" + mAnalysisH)) + " · calib " + (mCal == null ? "?" : mCal.calibrationId));
        AppLog.metric("vo", String.format(Locale.US, "%.1f Hz, %.0f ms, %.1f fps, tracked=%d, map=%d, gl=%.1f fps", mPoseHz, mAvgLatencyMs, mVoFps, mLastTracked, mLastMapPts, mGlFps));
        AppLog.metric("yolo", (mYoloEnabled ? "on" : "off") + " · " + (mYoloReady ? "ready" : mYoloLoading ? "loading" : "not ready") + " · mode=" + MonoYolo.modeKey(mYoloMode) + " · dets=" + mYoloDetsTotal + " · lastMs=" + String.format(Locale.US, "%.0f", mYoloLastMs));
        AppLog.metric("dynamic", (mDynamicMaskEnabled ? "on" : "off") + " · boxes=" + mLastDynBoxes + " · applied=" + mLastDynApplied + " · maskPx=" + mLastDynPx + " · kltRejected=" + mLastDynKlt + " · segment=" + mLastSeg);
        mTvPoseHz.setText(String.format(Locale.US, "%.1f Hz", mPoseHz));
        mTvLatency.setText(mAvgLatencyMs > 0 ? String.format(Locale.US, "%.0f ms", mAvgLatencyMs) : "-- ms");
        mTvVoFps.setText(String.format(Locale.US, "%.1f fps", mVoFps));
        mTvFeat.setText(String.valueOf(mLastTracked));
        mTvMap.setText(String.valueOf(mLastMapPts));
        mTvGl.setText(String.format(Locale.US, "%.1f fps", mGlFps));
        // primary button
        if (mPrimaryBtn != null) {
            String t;
            if (mReplayMode) t = mReplayRunning ? "停止回放" : "返回实时";
            else t = mRunning ? "暂停扫描" : (mStartedOnce ? "继续扫描" : "开始扫描");
            mPrimaryBtn.setText(t);
            mSaveBtn.setEnabled(!mSaving && !mTrajectoryEmpty());
            mSaveBtn.setAlpha(mTrajectoryEmpty() ? 0.5f : 1f);
            mView3dBtn.setEnabled(mReplayRunning ? false : true);
            mResetBtn.setEnabled(!mReplayRunning);
            mResetBtn.setAlpha(mReplayRunning ? 0.5f : 1f);
            if (mStripBox != null) mStripBox.setVisibility(mAdvancedShown ? View.VISIBLE : View.GONE);
        }
        // strip
        if (mStripYolo != null) {
            final String ystat = mYoloReady ? ("就绪") : (mYoloLoading ? "加载中" : "未就绪");
            String cls = mYoloLastClasses.isEmpty() ? (mLastBoxes.isEmpty() ? "无检出" : "见叠加框") : mYoloLastClasses;
            mStripYolo.setText("YOLO " + ystat + " · " + String.format(Locale.US, "%.0f ms", mYoloLastMs) + " · 检测 " + mYoloRuns + " 次 · 累计 " + mYoloDetsTotal + " 框 · " + cls);
            mStripYolo.setTextColor(mYoloReady ? getColor(R.color.studio_muted) : getColor(R.color.studio_amber));
        }
        if (mStripInfo != null) {
            String s = "内参 " + (mCal == null ? "?" : mCal.shortLabel()) + " · 地图点 " + mLastMapPts + " · 对象 " + objectCount() + " · 轨迹 " + trajCount() + " 位姿";
            if (mCal != null && !mCal.warning.isEmpty()) s = "⚠ " + mCal.warning + " · 地图点 " + mLastMapPts + " · 对象 " + objectCount();
            mStripInfo.setText(s);
            mStripInfo.setTextColor(mCal != null && !mCal.warning.isEmpty() ? getColor(R.color.studio_amber) : getColor(R.color.studio_dim));
        }
        if (mHudCam != null) {
            // v4.1: default HUD = friendly state only. Engineering HUD (CAM/YUV + VO/GL fps) appears under 高级.
            mHudCam.setText(mReplayMode ? "EuRoC 回放 · 752×480" : ("相机 " + (mActiveCamId.isEmpty() ? "—" : mActiveCamId) + " · " + mAnalysisW + "×" + mAnalysisH));
            mHudCam.setVisibility(mAdvancedShown ? View.VISIBLE : View.GONE);
            mHudFps.setText(String.format(Locale.US, "VO %.1f fps · GL %.1f fps", mVoFps, mGlFps)); mHudFps.setVisibility(mAdvancedShown ? View.VISIBLE : View.GONE);
            mHudState.setText(hudStateText());
            mHudState.setVisibility(View.VISIBLE);
        }
        if (mPlaceholder != null) mPlaceholder.setVisibility(mReplayMode ? View.GONE : ((mCameraReady) ? View.GONE : View.VISIBLE));
    }

    private String hudStateText() {
        if (!mAdvancedShown) {
            if (mReplayMode) {
                if (mReplayDone) return "● 回放完成";
                if (mReplayAbort) return "● 正在停止";
                String s = mLastState == MonoSlamEngine.STATE_INIT ? "正在初始化" : mLastState == MonoSlamEngine.STATE_TRACKING ? "正在回放" : mLastState == MonoSlamEngine.STATE_LOST ? "暂时跟丢" : "回放中";
                return "● " + s + (mReplayTotal > 0 ? " · " + mReplayIndex + "/" + mReplayTotal : "");
            }
            String s = mRunning ? (mLastState == MonoSlamEngine.STATE_INIT ? "正在初始化" : mLastState == MonoSlamEngine.STATE_TRACKING ? "正在扫描" : mLastState == MonoSlamEngine.STATE_LOST ? "暂时跟丢" : mLastState == MonoSlamEngine.STATE_RESET ? "正在重新扫描" : mLastState == MonoSlamEngine.STATE_ERROR ? "遇到问题" : "准备中") : (mStartedOnce ? "已暂停" : "等待开始");
            return "● " + s + (mRunning && mTrackingFrames > 0 ? " · 已扫描 " + mTrackingFrames + " 帧" : "");
        }
        if (mReplayMode) {
            String s = mReplayDone ? "回放完成" : (mReplayAbort ? "停止中" : (mReplayRunning ? "REPLAY" : "回放暂停"));
            if (mLastState >= 0) s = MonoSlamEngine.stateName(mLastState);
            return "● " + s + " · " + mLastTracked + " 特征 · " + mLastMapPts + " 点";
        }
        return "● " + (mLastState >= 0 ? MonoSlamEngine.stateName(mLastState) : (mRunning ? "STARTING" : "IDLE")) + " · " + mLastTracked + " 特征 · " + mLastMapPts + " 点";
    }

    private int objectCount() { synchronized (mObjLock) { return mObjects.size(); } }
    private int trajCount() { synchronized (mTrajLock) { return mTrajectory.size(); } }
    private int semanticPointCount() { synchronized (mObjLock) { int c = 0; for (Integer id : mPointClass.keySet()) { /* counted in builder */ } return mPointClass.size(); } }

    // =====================================================================
    // Camera enumerate / configure / open / close
    // =====================================================================

    private void ensureCameraFlow() {
        if (!hasCameraPermission() || mShowGuide || mShowPerm || mMoreOpen || mReplayMode || mCameraReady || mOpening || mEnumerating) return;
        if (mCatalog == null) { startEnumeration(); return; }
        if (mTextureView != null && mTextureView.isAvailable()) mSurfaceAvailable = true;
        if (mSurfaceAvailable && mSelectedEntry != null) attemptOpenCamera();
    }

    private void startEnumeration() {
        if (mEnumerating) return;
        mEnumerating = true;
        mLastEvent = "正在枚举 Camera2 相机 / YUV 尺寸…";
        camHandler.post(new Runnable() {
            @Override public void run() {
                final CameraCatalog.Catalog cat = CameraCatalog.enumerate(getApplicationContext());
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mEnumerating = false;
                        mCatalog = cat;
                        mCams = new ArrayList<>(cat.usable);
                        mCamSpinnerUpdating = true;
                        mCamAdapter.clear();
                        for (CameraCatalog.Entry e : mCams) {
                            mCamAdapter.add("CAM " + e.cameraId + " · " + CameraRanking.facingName(e.candidate.facing) + " · " + CameraRanking.levelName(e.candidate.hardwareLevel));
                        }
                        mCamAdapter.notifyDataSetChanged();
                        mCamSpinnerUpdating = false;
                        int pick = 0;
                        for (int i = 0; i < mCams.size(); i++) {
                            if (mCams.get(i).candidate.recommended) { pick = i; break; }
                        }
                        if (mCams.isEmpty()) {
                            mLastEvent = "无可用相机（枚举 " + cat.allIds.size() + " 个 ID，过滤 " + cat.filtered.size() + "）";
                            Log.e(TAG, "NO_CAMERA " + mLastEvent);
                            updateAllUi(); return;
                        }
                        mCamIndex = pick;
                        mCamSpinner.setSelection(pick, false);
                        configureSelectedCamera();
                        Log.i(TAG, "CATALOG usable=" + mCams.size() + " filtered=" + cat.filtered.size() + " selected=" + mSelectedEntry.cameraId);
                        attemptOpenCamera();
                        updateAllUi();
                    }
                });
            }
        });
    }

    private void refreshCameras() {
        closeCamera();
        mCatalog = null; mSelectedEntry = null; mCams = new ArrayList<>();
        mLastEvent = "刷新相机列表…";
        updateAllUi();
        startEnumeration();
    }

    private void switchCamera(int idx) {
        if (idx < 0 || idx >= mCams.size() || idx == mCamIndex) return;
        closeCamera();
        mCamIndex = idx;
        configureSelectedCamera();
        resetSlamState("switch_camera");
        mLastEvent = "切换相机 ID " + (mSelectedEntry == null ? "?" : mSelectedEntry.cameraId);
        Log.i(TAG, "SWITCH_CAMERA idx=" + idx + " id=" + (mSelectedEntry == null ? "?" : mSelectedEntry.cameraId));
        updateAllUi();
        camHandler.postDelayed(new Runnable() { @Override public void run() { runOnUiThread(new Runnable() { @Override public void run() { ensureCameraFlow(); } }); } }, 350);
    }

    private void configureSelectedCamera() {
        if (mCams.isEmpty()) return;
        CameraCatalog.Entry e = mCams.get(Math.max(0, Math.min(mCamIndex, mCams.size() - 1)));
        mSelectedEntry = e;
        mActiveCamId = e.cameraId;
        mSensorOrient = e.sensorOrientation;
        StreamConfigurationMap sm = e.characteristics.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
        Size[] ys = sm == null ? null : sm.getOutputSizes(ImageFormat.YUV_420_888);
        Size[] ps = sm == null ? null : sm.getOutputSizes(SurfaceTexture.class);
        StringBuilder sb = new StringBuilder();
        if (ys != null) for (Size s : ys) { if (sb.length() > 0) sb.append(" "); sb.append(s.getWidth()).append("x").append(s.getHeight()); }
        mYuvSizesText = sb.toString();
        sb = new StringBuilder();
        if (ps != null) for (Size s : ps) { if (sb.length() > 0) sb.append(" "); sb.append(s.getWidth()).append("x").append(s.getHeight()); }
        mPreviewSizesText = sb.toString();
        Size a = pickAnalysisSize(ys);
        Size p = pickPreviewSize(ps);
        mAnalysisSize = a; mPreviewSize = p;
        mAnalysisW = a.getWidth(); mAnalysisH = a.getHeight();
        mCal = mUseEmuCalib ? MonoCalibration.forEmulator(e, mAnalysisW, mAnalysisH) : MonoCalibration.forMi8se(this, mAnalysisW, mAnalysisH);
        mLastLiveEntry = e;
        Log.i(TAG, "CAMERA_CONFIG id=" + e.cameraId + " analysis=" + mAnalysisW + "x" + mAnalysisH + " preview=" + p.getWidth() + "x" + p.getHeight() + " sensorOrient=" + mSensorOrient + " calib=" + mCal.calibrationId + " emu_debug=" + mUseEmuCalib);
        Log.i(TAG, "YUV_AVAILABLE " + mYuvSizesText);
        Log.i(TAG, "PREVIEW_AVAILABLE " + mPreviewSizesText);
        Log.i(TAG, "CALIBRATION scheme=" + mCal.scheme + " id=" + mCal.calibrationId + " fx=" + mCal.fx + " fy=" + mCal.fy + " cx=" + mCal.cx + " cy=" + mCal.cy + " dist_n=" + mCal.dist.length);
        if (mAnalysisW != 640 || mAnalysisH != 480) Log.w(TAG, "ANALYSIS_SIZE_NON_PREFERRED " + mAnalysisW + "x" + mAnalysisH + " (preferred 640x480; K scaled with sx/sy formula)");
        updateAllUi();
    }

    private static Size pickAnalysisSize(Size[] sizes) {
        if (sizes == null || sizes.length == 0) return new Size(640, 480);
        Size exact = findSize(sizes, 640, 480); if (exact != null) return exact;
        exact = findSize(sizes, 960, 720); if (exact != null) return exact;
        // 4:3 sizes: smallest area >= 640x480, else largest 4:3
        Size best = null, largest = null;
        for (Size s : sizes) {
            if (s.getWidth() * 3 != s.getHeight() * 4) continue;
            if (largest == null || s.getWidth() * s.getHeight() > largest.getWidth() * largest.getHeight()) largest = s;
            if (s.getWidth() * s.getHeight() >= 640 * 480 && (best == null || s.getWidth() * s.getHeight() < best.getWidth() * best.getHeight())) best = s;
        }
        if (best != null) return best;
        if (largest != null) return largest;
        // closest aspect to 4:3 with area >= 320x240 (fallback, will produce a warning)
        Size near = null; double bestScore = 1e18;
        for (Size s : sizes) {
            if (s.getWidth() < 320 || s.getHeight() < 240) continue;
            double asp = s.getWidth() / (double) s.getHeight();
            double score = Math.abs(asp - 4.0 / 3.0) * 1000 + Math.abs(s.getWidth() * s.getHeight() - 640 * 480) / 100000.0;
            if (score < bestScore) { bestScore = score; near = s; }
        }
        return near != null ? near : sizes[0];
    }

    private static Size pickPreviewSize(Size[] sizes) {
        if (sizes == null || sizes.length == 0) return new Size(1280, 960);
        Size exact = findSize(sizes, 1280, 960); if (exact != null) return exact;
        exact = findSize(sizes, 1920, 1440); if (exact != null) return exact;
        Size best = null;
        for (Size s : sizes) {
            if (s.getWidth() * 3 != s.getHeight() * 4) continue;
            if (s.getWidth() > 1920 || s.getHeight() > 1440) continue;
            if (best == null || s.getWidth() * s.getHeight() > best.getWidth() * best.getHeight()) best = s;
        }
        if (best != null) return best;
        return sizes[0];
    }

    private static Size findSize(Size[] sizes, int w, int h) {
        for (Size s : sizes) if (s.getWidth() == w && s.getHeight() == h) return s;
        return null;
    }

    private void onTextureAvailable(SurfaceTexture surface, int width, int height) {
        mSurfaceAvailable = true;
        Log.i(TAG, "SURFACE_AVAILABLE " + width + "x" + height);
        if (hasCameraPermission() && !mShowGuide && !mShowPerm && !mMoreOpen && !mReplayMode) {
            if (mCatalog == null) startEnumeration(); else attemptOpenCamera();
        }
    }

    private void attemptOpenCamera() {
        if (mOpening || mCameraReady || mReplayMode || mMoreOpen || mShowGuide || mShowPerm || !hasCameraPermission()) return;
        if (mSelectedEntry == null || mTextureView == null || !mTextureView.isAvailable() || mTextureView.getSurfaceTexture() == null) return;
        if (mAnalysisSize == null || mPreviewSize == null) return;
        final int gen = ++mCamGen;
        mOpening = true;
        final CameraCatalog.Entry entry = mSelectedEntry;
        final Size pv = mPreviewSize;
        final Size an = mAnalysisSize;
        try { mTextureView.getSurfaceTexture().setDefaultBufferSize(pv.getWidth(), pv.getHeight()); } catch (Throwable ignored) {}
        configurePreviewTransform();
        mLastEvent = "正在打开相机 " + entry.cameraId + "（预览 " + pv.getWidth() + "×" + pv.getHeight() + " · YUV " + an.getWidth() + "×" + an.getHeight() + "）…";
        Log.i(TAG, "OPEN_REQUEST id=" + entry.cameraId + " preview=" + pv + " yuv=" + an + " sensorOrient=" + entry.sensorOrientation);
        camHandler.post(new Runnable() { @Override public void run() { openCameraInternal(gen, entry, pv, an); } });
    }

    private void openCameraInternal(final int gen, final CameraCatalog.Entry entry, final Size pv, final Size an) {
        closeCameraInternalNoGen();
        final String cid = entry.cameraId;
        Surface pvSurface = null;
        ImageReader reader = null;
        try {
            pvSurface = new Surface(mTextureView.getSurfaceTexture());
            reader = ImageReader.newInstance(an.getWidth(), an.getHeight(), ImageFormat.YUV_420_888, 2);
            reader.setOnImageAvailableListener(mYuvListener, camHandler);
        } catch (Throwable t) {
            Log.e(TAG, "camera setup failed: " + t);
            final String msg = "预览/YUV 创建失败: " + t;
            runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } });
            return;
        }
        final Surface fPv = pvSurface; final ImageReader fRd = reader;
        mPreviewSurface = pvSurface; mYuvReader = reader;
        cancelOpenTimeout();
        mOpenTimeout = new Runnable() {
            @Override public void run() {
                if (gen == mCamGen && mOpening) { Log.e(TAG, "CAMERA_OPEN_TIMEOUT"); final String msg = "打开相机超时"; runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen(); }
            }
        };
        camHandler.postDelayed(mOpenTimeout, 9000);
        try {
            cameraManager.openCamera(cid, new CameraDevice.StateCallback() {
                @Override public void onOpened(final CameraDevice camera) {
                    if (gen != mCamGen) { try { camera.close(); } catch (Throwable ignored) {} return; }
                    cancelOpenTimeout(); mOpening = false; mDevice = camera;
                    Log.i(TAG, "CAMERA_DEVICE_OPENED id=" + cid + " gen=" + gen);
                    try {
                        final List<Surface> outputs = new ArrayList<>(); outputs.add(fPv); outputs.add(fRd.getSurface());
                        camera.createCaptureSession(outputs, new CameraCaptureSession.StateCallback() {
                            @Override public void onConfigured(final CameraCaptureSession session) {
                                if (gen != mCamGen) { try { session.close(); } catch (Throwable ignored) {} return; }
                                mSession = session;
                                try {
                                    CaptureRequest.Builder b = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                    b.addTarget(fPv); b.addTarget(fRd.getSurface());
                                    b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                                    b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                                    try { if (entry.candidate.hasAf) b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE); } catch (Throwable ignored) {}
                                    try {
                                        Range<Integer>[] fr = entry.characteristics.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
                                        if (fr != null) {
                                            for (Range<Integer> r : fr) {
                                                if (r.getLower() == 30 && r.getUpper() == 30) { b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, r); break; }
                                            }
                                        }
                                    } catch (Throwable ignored) {}
                                    session.setRepeatingRequest(b.build(), null, camHandler);
                                    final int so = entry.sensorOrientation;
                                    Log.i(TAG, "CAMERA_READY id=" + cid + " preview=" + pv + " yuv=" + an + " sensorOrient=" + so + " targetYUV=YUV_420_888");
                                    runOnUiThread(new Runnable() { @Override public void run() {
                                        if (gen != mCamGen) return;
                                        mCameraReady = true; mOpening = false; mActiveCamId = cid; mSensorOrient = so;
                                        mLastEvent = "相机就绪 · CAM " + cid + " · YUV " + an.getWidth() + "×" + an.getHeight() + " → 灰度 → 单目 VO";
                                        mPlaceholder.setVisibility(View.GONE);
                                        updateAllUi();
                                    } });
                                } catch (Throwable t) {
                                    Log.e(TAG, "start preview failed", t); final String msg = "启动预览失败: " + t;
                                    runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen();
                                }
                            }
                            @Override public void onConfigureFailed(CameraCaptureSession session) { if (gen != mCamGen) return; final String msg = "createCaptureSession 失败（预览+YUV）"; runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen(); }
                            @Override public void onClosed(CameraCaptureSession session) {}
                        }, camHandler);
                    } catch (Throwable t) { Log.e(TAG, "createCaptureSession exception", t); final String msg = "createCaptureSession: " + t; runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen(); }
                }
                @Override public void onDisconnected(final CameraDevice camera) { try { camera.close(); } catch (Throwable ignored) {} if (gen != mCamGen) return; runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed("相机断开 onDisconnected"); } }); closeCameraInternalNoGen(); }
                @Override public void onError(final CameraDevice camera, final int error) { try { camera.close(); } catch (Throwable ignored) {} if (gen != mCamGen) return; runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed("CameraDevice onError code=" + error); } }); closeCameraInternalNoGen(); }
            }, camHandler);
        } catch (CameraAccessException | SecurityException e) {
            Log.e(TAG, "openCamera failed", e); final String msg = "openCamera: " + e;
            runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen();
        } catch (Throwable t) {
            Log.e(TAG, "openCamera unknown", t); final String msg = "openCamera: " + t;
            runOnUiThread(new Runnable() { @Override public void run() { onCameraFailed(msg); } }); closeCameraInternalNoGen();
        }
    }

    private void onCameraFailed(String msg) {
        mOpening = false; mCameraReady = false; mLastEvent = "相机错误：" + msg + "（可到「更多」刷新相机列表/重开预览）";
        mPlaceholder.setVisibility(View.VISIBLE); mPlaceholder.setText("相机不可用\n" + msg + "\n\n可到「更多」→ 刷新相机列表 / 重开预览");
        Log.e(TAG, "CAMERA_FAIL " + msg);
        toast("相机：" + msg);
        updateAllUi();
    }

    private void cancelOpenTimeout() { if (mOpenTimeout != null) { try { camHandler.removeCallbacks(mOpenTimeout); } catch (Throwable ignored) {} mOpenTimeout = null; } }

    private void closeCamera() {
        mCamGen++;
        mCameraReady = false; mOpening = false;
        cancelOpenTimeout();
        if (camHandler != null) camHandler.post(new Runnable() { @Override public void run() { closeCameraInternalNoGen(); } });
        if (mPlaceholder != null) { mPlaceholder.setVisibility(View.VISIBLE); mPlaceholder.setText(mReplayMode ? "" : "实时相机预览准备中…\n请授权相机"); }
    }

    private void closeCameraInternalNoGen() {
        mCameraReady = false; mOpening = false;
        try { if (mSession != null) mSession.close(); } catch (Throwable ignored) {} mSession = null;
        try { if (mDevice != null) mDevice.close(); } catch (Throwable ignored) {} mDevice = null;
        try { if (mYuvReader != null) mYuvReader.close(); } catch (Throwable ignored) {} mYuvReader = null;
        try { if (mPreviewSurface != null) mPreviewSurface.release(); } catch (Throwable ignored) {} mPreviewSurface = null;
    }

    private void configurePreviewTransform() {
        if (mTextureView == null || mPreviewSize == null) return;
        final int vw = mTextureView.getWidth(), vh = mTextureView.getHeight();
        if (vw == 0 || vh == 0) return;
        int rotation = 0;
        try { rotation = getWindowManager().getDefaultDisplay().getRotation(); } catch (Throwable ignored) {}
        Matrix matrix = new Matrix();
        RectF viewRect = new RectF(0, 0, vw, vh);
        RectF bufferRect = new RectF(0, 0, mPreviewSize.getHeight(), mPreviewSize.getWidth());
        float cx = viewRect.centerX(), cy = viewRect.centerY();
        if (rotation == Surface.ROTATION_90 || rotation == Surface.ROTATION_270) {
            bufferRect.offset(cx - bufferRect.centerX(), cy - bufferRect.centerY());
            matrix.setRectToRect(viewRect, bufferRect, Matrix.ScaleToFit.FILL);
            float scale = Math.max(vh / (float) mPreviewSize.getHeight(), vw / (float) mPreviewSize.getWidth());
            matrix.postScale(scale, scale, cx, cy);
            matrix.postRotate(90 * (rotation - 2), cx, cy);
        } else if (rotation == Surface.ROTATION_180) {
            matrix.postRotate(180, cx, cy);
        }
        mTextureView.setTransform(matrix);
    }

    // =====================================================================
    // YUV frame extraction + VO processing
    // =====================================================================

    private final ImageReader.OnImageAvailableListener mYuvListener = new ImageReader.OnImageAvailableListener() {
        @Override public void onImageAvailable(ImageReader reader) {
            Image img = null;
            try {
                android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_URGENT_DISPLAY);
                final long arrivalNs = SystemClock.elapsedRealtimeNanos();
                img = reader.acquireLatestImage();
                if (img == null) return;
                final long ts = img.getTimestamp();
                final int w = img.getWidth(), h = img.getHeight();
                final boolean needFrame = mRunning && mCameraReady && !mReplayMode;
                if (!needFrame) { img.close(); return; }
                final long exT0 = SystemClock.elapsedRealtimeNanos();
                if (mGrayBuf == null || mGrayBuf.length != w * h) mGrayBuf = new byte[w * h];
                extractGray(img, w, h, mGrayBuf);
                byte[] i420 = null;
                mCamFrameSeq++;
                if (mYoloEnabled && mYoloReady && (mCamFrameSeq % YOLO_STRIDE_LIVE == 0) && !mYoloInFlight.get()) {
                    int need = w * h + (w / 2) * (h / 2) * 2;
                    if (mI420Buf == null || mI420Buf.length != need) mI420Buf = new byte[need];
                    if (extractI420(img, w, h, mI420Buf)) i420 = mI420Buf;
                }
                img.close(); img = null;
                mPerf.add("yuv_extract", (SystemClock.elapsedRealtimeNanos() - exT0) / 1e6);
                if (!mRunning || !mCameraReady || mReplayMode) return;
                processFrame(mGrayBuf, i420, w, h, ts, arrivalNs, null);
            } catch (Throwable t) {
                Log.w(TAG, "YUV listener: " + t);
            } finally {
                if (img != null) { try { img.close(); } catch (Throwable ignored) {} }
            }
        }
    };

    /** Copy the Y plane (raw sensor orientation, no rotation) into a reusable caller buffer. */
    private static void extractGray(Image img, int w, int h, byte[] gray) {
        Image.Plane yp = img.getPlanes()[0];
        ByteBuffer bb = yp.getBuffer();
        int rowStride = yp.getRowStride(), pixelStride = yp.getPixelStride();
        if (pixelStride == 1) {
            if (rowStride == w) {
                bb.position(0); bb.get(gray, 0, w * h);
            } else {
                for (int y = 0; y < h; y++) {
                    bb.position(y * rowStride);
                    bb.get(gray, y * w, w);
                }
            }
        } else {
            for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) gray[y * w + x] = bb.get(y * rowStride + x * pixelStride);
        }
    }

    /** YUV_420_888 -> I420 (Y then U then V) into a reusable buffer for real colour YOLO input. */
    private static boolean extractI420(Image img, int w, int h, byte[] out) {
        if ((w & 1) != 0 || (h & 1) != 0) return false;
        try {
            Image.Plane[] ps = img.getPlanes();
            // Y
            ByteBuffer yb = ps[0].getBuffer(); int yrs = ps[0].getRowStride(), yps = ps[0].getPixelStride();
            for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) out[y * w + x] = yb.get(y * yrs + x * yps);
            int cw = w / 2, ch = h / 2;
            for (int p = 1; p <= 2; p++) {
                ByteBuffer cb = ps[p].getBuffer(); int crs = ps[p].getRowStride(), cps = ps[p].getPixelStride();
                int base = w * h + (p - 1) * cw * ch;
                for (int y = 0; y < ch; y++) for (int x = 0; x < cw; x++) out[base + y * cw + x] = cb.get(y * crs + x * cps);
            }
            return true;
        } catch (Throwable t) { Log.w(TAG, "extractI420: " + t); return false; }
    }

    private void processFrame(byte[] gray, byte[] i420, int w, int h, long tsNs, long arrivalNs, String replayFile) {
        final long t0 = SystemClock.elapsedRealtimeNanos();
        final MonoCalibration cal = mCal;
        MonoSlamEngine eng = mEngine;
        try {
            if (eng == null || eng.getWidth() != w || eng.getHeight() != h || !cal.calibrationId.equals(mEngineCalId)) {
                synchronized (mEngineLock) {
                    if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} }
                    final int preset = mVoPerfMode == 0 ? (mReplayMode ? 3 : 0) : (mReplayMode ? 1 : 4);
                    final int slamFlags = (mSlamBaEnabled ? 1 : 0) | (mSlamRelocEnabled ? 2 : 0) | (mSlamMapLoad ? 4 : 0) | (mSlamMapBuild ? 8 : 0);
                    mEngine = new MonoSlamEngine(w, h, cal, preset, slamFlags);
                    mEngineCalId = cal.calibrationId;
                    eng = mEngine;
                    mSlamBaRuns = 0; mSlamBaMs = 0; mSlamRelocAtt = 0; mSlamRelocOk = 0; mSlamRelocMs = 0; mSlamKfStored = 0; mLastSlamV2LogFrame = -1;
                    mMapLoaded = false; mPriorAtt = false; mPriorOk = false; mMapLoadedLm = 0; mMapLoadedKf = 0; mPriorMatches = 0; mPriorInliers = 0; mPriorKfs = 0; mPriorAttTotal = 0; mPriorOkTotal = 0; mPriorMs = 0; mPriorMsTotal = 0; mMapRecoveries = 0;
                    Log.i(TAG, "ENGINE_READY w=" + w + " h=" + h + " cal=" + cal.calibrationId + " preset=" + preset + " mode=" + (mVoPerfMode == 0 ? "speed" : "accuracy") + " slamFlags=" + slamFlags + " version=" + MonoCalibrationVersion());
                    AppLog.event("SLAMV2", "engine create preset=" + preset + " slamFlags=" + slamFlags + " baExp=" + mSlamBaEnabled + " relocExp=" + mSlamRelocEnabled + " mapBuildExp=" + mSlamMapBuild + " (reloc DB only: minMatch/Inlier=1000, KFmax150/every6/orb1000, BA off) mapLoadExp=" + mSlamMapLoad + " (prior reloc: minMatch30/minInlier25/try20/KFmax150/every6/orb1000, BA off); default OFF -> legacy mono_vo path");
                    if (mSlamMapLoad) {
                        try {
                            java.io.File mf = slamMapFile();
                            String lj = mf.isFile() ? mEngine.loadMap(mf.getAbsolutePath()) : "{\"ok\":false,\"error\":\"map file missing\"}";
                            Log.i(TAG, "MAP_LOAD_AT_ENGINE " + lj);
                            AppLog.event("MAP", "LOAD_AT_ENGINE " + lj + " relocEnabled=" + ((slamFlags & 6) != 0));
                        } catch (Throwable t) { Log.e(TAG, "MAP_LOAD_AT_ENGINE_FAIL", t); AppLog.event("MAP", "LOAD_AT_ENGINE failed " + t); }
                    }
                }
            }
        } catch (Throwable t) {
            Log.e(TAG, "ENGINE_CREATE_FAIL", t);
            mLastEvent = "引擎创建失败: " + t;
            runOnUiThread(new Runnable() { @Override public void run() { updateAllUi(); } });
            return;
        }
        // v5.1: dynamic person/animal boxes from async YOLO (never wait for YOLO; stale/empty/off -> legacy no-mask path).
        float[] dynPacked = null;
        if (mDynamicMaskEnabled && mYoloEnabled && mYoloReady) {
            List<MonoYolo.Detection> dets = mLastBoxes;
            long ageMs = SystemClock.elapsedRealtime() - mLastBoxesAtMs;
            if (dets != null && !dets.isEmpty() && mLastBoxesAtMs > 0 && ageMs >= 0 && ageMs <= 300) {
                dynPacked = packDynamicBoxes(dets, mLastBoxesW, mLastBoxesH, eng.getWidth(), eng.getHeight());
            }
        }
        MonoSlamEngine.Frame f;
        try { f = (dynPacked != null && dynPacked.length > 1) ? eng.process(gray, tsNs, dynPacked) : eng.process(gray, tsNs); } catch (Throwable t) { Log.e(TAG, "process threw", t); return; }
        // v5.1 dynamic/segment stats (mono_vo 1.2.0 header[40..47])
        if (f.dynamicMaskApplied || f.dynamicBoxesUsed > 0 || f.kltRejectedDynamic > 0) {
            mLastDynApplied = f.dynamicMaskApplied; mLastDynBoxes = f.dynamicBoxesUsed; mLastDynKlt = f.kltRejectedDynamic; mLastDynPx = f.dynamicMaskPx;
            if (f.frameIndex - mLastDynLogFrame >= 5 || mLastDynLogFrame < 0) {
                mLastDynLogFrame = f.frameIndex;
                AppLog.event("DYN", "applied=" + f.dynamicMaskApplied + " boxes=" + f.dynamicBoxesUsed + " maskPx=" + f.dynamicMaskPx + " kltRejected=" + f.kltRejectedDynamic + " maskMs=" + String.format(Locale.US, "%.2f", f.dynamicMaskMs) + " frame=" + f.frameIndex + " replay=" + mReplayMode + " segment=" + f.segmentId);
            }
            AppLog.metric("dynamic", "ON · last boxes=" + f.dynamicBoxesUsed + " applied=" + f.dynamicMaskApplied + " maskPx=" + f.dynamicMaskPx + " kltRejected=" + f.kltRejectedDynamic + " segment=" + f.segmentId);
        } else { mLastDynApplied = false; mLastDynBoxes = 0; mLastDynKlt = 0; }
        if (f.segmentId != mLastSeg) {
            mLastSeg = f.segmentId;
            AppLog.event("SEGMENT", "segment=" + f.segmentId + " startFrame=" + f.segmentStartFrame + " approxAnchorValid=" + f.approxAnchorValid + " frame=" + f.frameIndex + " dynBoxes=" + f.dynamicBoxesUsed);
            AppLog.metric("segment", "id=" + f.segmentId + " start=" + f.segmentStartFrame + " approxAnchor=" + f.approxAnchorValid);
        }
        // v6/v7 experimental mono_vo 2.0/2.1 stats (BA/reloc + map persistence; queried only when experiment modes ON; failures never affect VO)
        if (mSlamBaEnabled || mSlamRelocEnabled || mSlamMapBuild || mSlamMapLoad) {
            try {
                org.json.JSONObject sj = new org.json.JSONObject(eng.slamStatsJson());
                if (sj.optBoolean("ok", false)) {
                    mSlamBaRuns = sj.optInt("local_ba_runs_total", 0); mSlamBaMs = sj.optDouble("local_ba_ms_total", 0);
                    mSlamRelocAtt = sj.optInt("reloc_attempts_total", 0); mSlamRelocOk = sj.optInt("reloc_successes_total", 0);
                    mSlamRelocMs = sj.optDouble("reloc_ms_total", 0); mSlamKfStored = sj.optInt("keyframes_stored", 0);
                    mMapLoaded = sj.optBoolean("map_loaded", false); mMapLoadedLm = sj.optInt("map_loaded_landmarks", 0); mMapLoadedKf = sj.optInt("map_loaded_keyframes", 0);
                    mPriorAtt = sj.optBoolean("prior_reloc_attempted", false); mPriorOk = sj.optBoolean("prior_relocalized", false);
                    mPriorMatches = sj.optInt("prior_reloc_matches", 0); mPriorInliers = sj.optInt("prior_reloc_inliers", 0); mPriorKfs = sj.optInt("prior_reloc_kfs", 0);
                    mPriorMs = sj.optDouble("prior_reloc_ms", 0); mPriorAttTotal = sj.optInt("prior_reloc_attempts_total", 0); mPriorOkTotal = sj.optInt("prior_reloc_successes_total", 0);
                    mPriorMsTotal = sj.optDouble("prior_reloc_ms_total", 0); mMapRecoveries = sj.optInt("map_recoveries_total", 0);
                    if (f.frameIndex == 0 || f.frameIndex - mLastSlamV2LogFrame >= 15 || sj.optBoolean("reloc_attempted", false) || sj.optBoolean("relocalized", false) || sj.optBoolean("prior_reloc_attempted", false) || sj.optBoolean("prior_relocalized", false)) {
                        mLastSlamV2LogFrame = f.frameIndex;
                        AppLog.event("SLAMV2", "frame=" + f.frameIndex + " baExp=" + mSlamBaEnabled + " relocExp=" + mSlamRelocEnabled + " mapBuild=" + mSlamMapBuild + " mapLoad=" + mSlamMapLoad + " baRan=" + sj.optBoolean("local_ba_ran", false) + " runs=" + mSlamBaRuns + " baMs=" + String.format(Locale.US, "%.1f", mSlamBaMs) + " relocTried=" + sj.optBoolean("reloc_attempted", false) + " relocalized=" + sj.optBoolean("relocalized", false) + " att=" + mSlamRelocAtt + " ok=" + mSlamRelocOk + " kf=" + mSlamKfStored + " mapLoaded=" + mMapLoaded + " loadedLm=" + mMapLoadedLm + " loadedKf=" + mMapLoadedKf + " priorAtt=" + mPriorAtt + " priorOk=" + mPriorOk + " priorMatch=" + mPriorMatches + " priorInl=" + mPriorInliers + " priorKfs=" + mPriorKfs + " priorMs=" + String.format(Locale.US, "%.1f", mPriorMs) + " priorAttTot=" + mPriorAttTotal + " priorOkTot=" + mPriorOkTotal + " priorMsTot=" + String.format(Locale.US, "%.1f", mPriorMsTotal) + " recoveries=" + mMapRecoveries);
                    }
                }
            } catch (Throwable t) { Log.w(TAG, "slamStatsJson: " + t); }
        }
        final long nowNs = SystemClock.elapsedRealtimeNanos();
        final float latencyMs = (nowNs - arrivalNs) / 1e6f;
        final boolean yoloBusyAtProcess = mYoloInFlight.get();
        mPerf.add("jni_total", f.jniCallMs);
        mPerf.add("jni_copy", Math.max(0.0, f.jniCallMs - f.processMs));
        mPerf.add("vo_process", f.processMs);
        mPerf.add("vo_track", f.trackMs);
        mPerf.add("vo_pnp", f.pnpMs);
        mPerf.add("vo_tri", f.triangulationMs);
        mPerf.add(yoloBusyAtProcess ? "vo_ms_yolo_busy" : "vo_ms_yolo_idle", f.processMs);
        final int st = f.state;
        final int prevState = mLastState;
        mLastState = st;
        mLastFrameIndex = f.frameIndex;
        mLastProcessMs = f.processMs;
        mAvgVoMs = mAvgVoMs <= 0 ? f.processMs : (mAvgVoMs * 0.9f + f.processMs * 0.1f);
        mAvgLatencyMs = mAvgLatencyMs <= 0 ? latencyMs : (mAvgLatencyMs * 0.9f + latencyMs * 0.1f);
        mLastTracked = f.trackedFeatures; mLastMapPts = f.mapPoints; mLastInliers = f.pnpInliers;
        mLastResets = f.resetsTotal; mLastInitAttempt = f.initAttemptFrames; mLastInitRestarts = f.initRestarts;
        mLastInitParallax = f.initParallaxPx;
        mTotalFrames++;
        mLastFrameUtc = System.currentTimeMillis();
        if (f.firstTrackingFrame >= 0 && mFirstTrackFrame < 0) mFirstTrackFrame = f.firstTrackingFrame;
        if (st == MonoSlamEngine.STATE_TRACKING) mTrackingFrames++;
        if (st == MonoSlamEngine.STATE_LOST) mTotalLost++;
        if (f.poseValid && f.Rwc != null && f.twc != null) {
            mLastPoseValid = true;
            mLastRwc = f.Rwc.clone(); mLastTwc = f.twc.clone();
            mTotalPoses++; mLastPoseUtc = System.currentTimeMillis();
            synchronized (mTrajLock) {
                if (mTrajectory.size() < 6000) mTrajectory.add(new PoseRec(f.frameIndex, tsNs, mLastPoseUtc, mLastRwc, mLastTwc));
            }
            // v4.0 dense keyframe capture (real frames + VO pose + K/D) on pose-valid frames only:
            // replay every 3rd frame (~36 keyframes from EuRoC 120), live every 6th frame. JPEG/copy runs on capture IO thread.
            if (f.frameIndex >= 0) {
                final boolean recReplay = replayFile != null;
                final int kfStride = recReplay ? DenseKeyframeCapture.STRIDE_REPLAY : DenseKeyframeCapture.STRIDE_LIVE;
                if (f.frameIndex % kfStride == 0) {
                    DenseKeyframeCapture.capture(this, recReplay, f.frameIndex, tsNs, f.Rwc, f.twc,
                            recReplay ? null : gray, recReplay ? null : i420, w, h,
                            cal.fx, cal.fy, cal.cx, cal.cy, cal.dist, cal.calibrationId, replayFile);
                }
            }
            if (mFirstTrackFrame < 0) mFirstTrackFrame = f.frameIndex;
            if (mReplayMode) mReplayPoseCount++;
        } else if (st == MonoSlamEngine.STATE_LOST) {
            // keep last pose for drawing only; do not trust as a new measurement
        }
        final float[] mp = new float[f.n3d * 6];
        if (f.n3d > 0) System.arraycopy(f.map3d, 0, mp, 0, f.n3d * 6);
        mMapPtsVol = mp;
        if (mSlamStartMs == 0) mSlamStartMs = System.currentTimeMillis();

        // fps / pose-rate window (processed frames & valid poses per second)
        if (mWinStartNs == 0) { mWinStartNs = nowNs; mWinFrames = 0; mWinPoses = 0; }
        mWinFrames++; if (f.poseValid) mWinPoses++;
        long winDt = nowNs - mWinStartNs;
        if (winDt >= 1_000_000_000L) {
            mVoFps = mWinFrames * 1e9f / winDt;
            mPoseHz = mWinPoses * 1e9f / winDt;
            mWinStartNs = nowNs; mWinFrames = 0; mWinPoses = 0;
        }
        final float poseHzTmp = mPoseHz, voFpsTmp = mVoFps;

        // 2D overlay: tracked features (green; amber if mapped) + projected map points (white/semantic)
        final long ovT0 = SystemClock.elapsedRealtimeNanos();
        updatePointsOverlay(f, w, h, mp);
        mPerf.add("overlay_update", (SystemClock.elapsedRealtimeNanos() - ovT0) / 1e6);

        // state event logging
        if (st != prevState) {
            mLastEvent = "状态 " + MonoSlamEngine.stateName(st) + " · frame " + f.frameIndex + " · tracked " + f.trackedFeatures + " · map " + f.mapPoints + " · " + String.format(Locale.US, "%.1f ms", f.processMs);
            Log.i(TAG, "MONO_STATE " + MonoSlamEngine.stateName(st) + " frame=" + f.frameIndex + " tracked=" + f.trackedFeatures + " map=" + f.mapPoints + " inliers=" + f.pnpInliers + " ms=" + String.format(Locale.US, "%.2f", f.processMs) + " resets=" + f.resetsTotal + " initAttempt=" + f.initAttemptFrames + " parallax=" + String.format(Locale.US, "%.2f", f.initParallaxPx) + " replay=" + mReplayMode);
            if (st == MonoSlamEngine.STATE_RESET) mTotalResets++;
            if (st == MonoSlamEngine.STATE_ERROR) Log.e(TAG, "MONO_ERROR frame=" + f.frameIndex + " errorCode=" + f.errorCode);
        }
        if (mTotalFrames <= 3 || (mTotalFrames % 15 == 0) || st == MonoSlamEngine.STATE_LOST) {
            Log.i(TAG, "MONO_FRAME n=" + mTotalFrames + " frame=" + f.frameIndex + " state=" + MonoSlamEngine.stateName(st) + " poseValid=" + f.poseValid + " tracked=" + f.trackedFeatures + " mapped=" + f.trackedWithLandmark + " map=" + f.mapPoints + " inliers=" + f.pnpInliers + " reproj=" + String.format(Locale.US, "%.2f", f.reprojRmsePx) + " ms=" + String.format(Locale.US, "%.2f", f.processMs) + " lat=" + String.format(Locale.US, "%.1f", latencyMs) + " poseHzWin=" + String.format(Locale.US, "%.1f", poseHzTmp) + " voFpsWin=" + String.format(Locale.US, "%.1f", voFpsTmp) + " t=[" + String.format(Locale.US, "%.3f,%.3f,%.3f", f.twc[0], f.twc[1], f.twc[2]) + "] cal=" + cal.calibrationId + (replayFile == null ? " src=live" : " src=replay") + (st == MonoSlamEngine.STATE_INIT ? " initFrames=" + f.initAttemptFrames + " parallaxPx=" + String.format(Locale.US, "%.1f", f.initParallaxPx) : ""));
        }

        // async YOLO (never blocks VO): live uses colour I420 every 8th frame; replay uses sampled file paths.
        if (mYoloEnabled && mYoloReady && !mYoloInFlight.get()) {
            if (replayFile != null && (mTotalFrames % YOLO_STRIDE_REPLAY == 0)) submitYolo(null, replayFile, w, h, f.frameIndex, tsNs, f.poseValid ? f.Rwc : null, f.poseValid ? f.twc : null, mp);
            else if (replayFile == null && i420 != null && (mTotalFrames % YOLO_STRIDE_LIVE == 0)) submitYolo(i420, null, w, h, f.frameIndex, tsNs, f.poseValid ? f.Rwc : null, f.poseValid ? f.twc : null, mp);
        }

        // v2.1: no per-frame runOnUiThread(updateAllUi) — the 350 ms ticker refreshes state/stats and
        // state changes call updateAllUi directly. Removes one full UI rebuild from the main thread
        // for every processed camera/replay frame (was a measurable source of main-thread churn).
        mPerf.add("frame_total", (SystemClock.elapsedRealtimeNanos() - arrivalNs) / 1e6);
    }

    private static String MonoCalibrationVersion() { try { return MonoSlamEngine.nativeVersion(); } catch (Throwable t) { return "?"; } }

    private void updatePointsOverlay(MonoSlamEngine.Frame f, int w, int h, float[] mp) {
        final int vw = mOverlayW, vh = mOverlayH;
        if (vw <= 0 || vh <= 0 || mGlOverlay == null) return;
        final int orient = mReplayMode ? -1 : mSensorOrient;
        // collect features
        float[] featPx = new float[f.n2d * 2]; int[] featCol = new int[f.n2d]; float[] featSz = new float[f.n2d];
        final float[] q = new float[2];
        int nf = 0;
        for (int i = 0; i < f.n2d; i++) {
            float u = f.features2d[i * 5], v = f.features2d[i * 5 + 1];
            if (!(u >= 0 && v >= 0 && u <= w && v <= h)) continue;
            SlamHudView.rawToView(u, v, w, h, orient, vw, vh, q);
            featPx[nf * 2] = q[0]; featPx[nf * 2 + 1] = q[1];
            boolean mapped = f.features2d[i * 5 + 3] >= 0;
            featCol[nf] = mapped ? 0xFFF3B54A : 0xFF34D399;
            featSz[nf] = mapped ? 8.0f : 6.6f;
            nf++;
        }
        // projected 3D map points
        float[] Rwc = f.poseValid ? f.Rwc : mLastRwc, twc = f.poseValid ? f.twc : mLastTwc;
        int n3 = f.n3d;
        // v3.0 full cloud may be 12000 points; project at most ~1500 points per frame for the 2D/GL overlay
        // (map storage still keeps every point). Deterministic stride keeps spatial coverage.
        final int overlayCap = 1500;
        int mapStride = Math.max(1, (n3 + overlayCap - 1) / overlayCap);
        int nProjCap = Math.min(overlayCap, (n3 + mapStride - 1) / mapStride);
        float[] mapPx = new float[Math.max(1, nProjCap) * 2]; int[] mapCol = new int[Math.max(1, nProjCap)]; float[] mapSz = new float[Math.max(1, nProjCap)];
        int nm = 0;
        final float[] p3 = new float[3];
        synchronized (mObjLock) {
            for (int i = 0; i < n3; i += mapStride) {
                int id = (int) f.map3d[i * 6 + 3];
                if (!mCal.projectWorld(f.map3d[i * 6], f.map3d[i * 6 + 1], f.map3d[i * 6 + 2], Rwc, twc, p3)) continue;
                if (!(p3[0] >= 0 && p3[1] >= 0 && p3[0] <= w && p3[1] <= h)) continue;
                SlamHudView.rawToView(p3[0], p3[1], w, h, orient, vw, vh, q);
                mapPx[nm * 2] = q[0]; mapPx[nm * 2 + 1] = q[1];
                Integer cc = mPointClass.get(id);
                mapCol[nm] = cc != null ? (0xff000000 | IndoorSemantics.colorForClass(cc)) : 0xFFEAF3F8;
                mapSz[nm] = cc != null ? 9.2f : 8.2f;
                nm++;
            }
        }
        float[] allPx = new float[(nf + nm) * 2]; int[] allCol = new int[nf + nm]; float[] allSz = new float[nf + nm];
        System.arraycopy(featPx, 0, allPx, 0, nf * 2); System.arraycopy(mapPx, 0, allPx, nf * 2, nm * 2);
        System.arraycopy(featCol, 0, allCol, 0, nf); System.arraycopy(mapCol, 0, allCol, nf, nm);
        System.arraycopy(featSz, 0, allSz, 0, nf); System.arraycopy(mapSz, 0, allSz, nf, nm);
        mGlOverlay.setPoints(allPx, allCol, allSz);
    }

    // =====================================================================
    // Start / pause / reset
    // =====================================================================

    private void onPrimaryClicked() {
        if (mReplayMode) {
            if (mReplayRunning) { mReplayAbort = true; mReplayRunning = false; mLastEvent = "正在停止离线回放…"; updateAllUi(); }
            else { returnToLiveFromReplay(); }
            return;
        }
        if (mShowGuide || mShowPerm) return;
        if (!hasCameraPermission()) { mShowPerm = true; applyOverlayVisibility(); updatePermText(); requestCameraPermission(); return; }
        if (!mRunning) {
            if (!mCameraReady) { ensureCameraFlow(); toast("相机尚未就绪，正在重试…"); return; }
            mRunning = true; mStartedOnce = true;
            AppLog.event("SCAN", "start camera=" + mActiveCamId + " cal=" + (mCal == null ? "?" : mCal.calibrationId) + " yuv=" + mAnalysisW + "x" + mAnalysisH + " yolo=" + MonoYolo.modeKey(mYoloMode));
            if (!DenseKeyframeCapture.isActive()) DenseKeyframeCapture.begin(this, "live");
            if (mSlamStartMs == 0) mSlamStartMs = System.currentTimeMillis();
            mLastEvent = "开始 SLAM：等待第一帧真实 YUV → 灰度 → C++ mono_vo";
            Log.i(TAG, "SLAM_START camera=" + mActiveCamId + " cal=" + mCal.calibrationId + " yuv=" + mAnalysisW + "x" + mAnalysisH + " (pure monocular, no IMU)");
            if (mEngine == null) camHandler.post(new Runnable() { @Override public void run() { /* engine created lazily on first frame */ } });
            toast("开始 SLAM · 纯单目；请缓慢平移/旋转手机完成初始化");
        } else {
            mRunning = false;
            mLastEvent = "已暂停帧处理（相机预览保留）";
            AppLog.event("SCAN", "pause frames=" + mTotalFrames + " poses=" + mTotalPoses + " tracked=" + mLastTracked + " mapPts=" + mLastMapPts + " keyframesStaged=" + DenseKeyframeCapture.pendingCount());
            Log.i(TAG, "SLAM_PAUSE frames=" + mTotalFrames + " poses=" + mTotalPoses + " mode=" + (mVoPerfMode == 0 ? "speed" : "accuracy") + " yolo=" + (mYoloEnabled ? "on" : "off"));
            Log.i(TAG, "PERF_SUMMARY live " + mPerf.oneLine());
            for (String pl : mPerf.summary().split("\n")) Log.i(TAG, "PERF_STAGE live " + pl);
            try { for (String pl : mGlOverlay.getPerfSummary().split("\n")) Log.i(TAG, "PERF_STAGE live_gl " + pl); } catch (Throwable ignored) {}
        }
        updateAllUi();
    }

    private void confirmReset() {
        if (mReplayRunning) { toast("回放进行中；请先停止回放"); return; }
        new AlertDialog.Builder(this, android.R.style.Theme_Material_Dialog_Alert)
                .setTitle("重置地图？")
                .setMessage("将清空当前单目轨迹、地图点、语义对象与统计，并让 VO 重新初始化（世界系/相对尺度重建）。已保存的地图不受影响。")
                .setPositiveButton("重置地图", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) { resetSlamState("user_reset"); toast("地图已重置 · 请缓慢移动手机重新初始化"); } })
                .setNegativeButton("取消", null).show();
    }

    private void resetSlamState(String reason) {
        mRunning = false; mStartedOnce = false;
        mLastState = -1; mLastPoseValid = false; mTotalFrames = 0; mTrackingFrames = 0; mTotalPoses = 0; mTotalLost = 0; mTotalResets = 0;
        mFirstTrackFrame = -1; mLastTracked = 0; mLastMapPts = 0; mLastInliers = 0; mLastResets = 0; mLastInitAttempt = 0; mLastInitRestarts = 0; mLastInitParallax = 0;
        mLastProcessMs = 0; mAvgVoMs = 0; mAvgLatencyMs = 0; mVoFps = 0; mPoseHz = 0; mGlFps = 0;
        mPerf.reset();
        mLastRwc = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1}; mLastTwc = new float[3]; mMapPtsVol = new float[0];
        mSlamStartMs = 0; mLastPoseUtc = 0; mLastFrameUtc = 0; mWinStartNs = 0; mWinFrames = 0; mWinPoses = 0;
        synchronized (mTrajLock) { mTrajectory.clear(); }
        synchronized (mObjLock) { mObjects.clear(); mPointClass.clear(); mNextObjId = 1; }
        mLastBoxes = Collections.emptyList(); mYoloRuns = 0; mYoloDetsTotal = 0; mYoloLastFrame = -1; mRejectedLowConf = 0; mYoloLastMs = 0; mYoloLastPre = 0; mYoloLastFwd = 0; mYoloLastPost = 0; mYoloLastClasses = ""; mYoloLastError = ""; mYoloTestSummary = "";
        mReplayDone = false;
        if (mHudView != null) mHudView.setDetections(Collections.<MonoYolo.Detection>emptyList(), mAnalysisW, mAnalysisH, mReplayMode ? -1 : mSensorOrient);
        if (mGlOverlay != null) { mGlOverlay.setPoints(new float[0], new int[0], new float[0]); mGlOverlay.setScene(null); }
        mLastEvent = "地图已重置（" + reason + "）";
        Log.i(TAG, "SLAM_RESET reason=" + reason);
        if (!mReplayMode) {
            camHandler.post(new Runnable() { @Override public void run() { synchronized (mEngineLock) { if (mEngine != null) mEngine.reset(); } } });
            DenseKeyframeCapture.begin(this, "live"); // new world -> new keyframe capture session
        }
        updateAllUi();
    }

    // =====================================================================
    // YOLO load / async jobs / association
    // =====================================================================

    private void startYoloLoader() {
        final int mode = mYoloMode;
        mYoloLoading = true; mYoloStatus = "加载中…";
        Log.i(TAG, "YOLO_LOAD_START mode=" + MonoYolo.modeKey(mode) + " mode_id=" + mode + " " + MonoYolo.modeName(mode));
        yoloExec.execute(new Runnable() {
            @Override public void run() {
                android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_BACKGROUND);
                final long t0 = System.currentTimeMillis();
                final MonoYolo y = MonoYolo.loadForMode(getApplicationContext(), mode);
                final long loadMs = System.currentTimeMillis() - t0;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        if (mode != mYoloMode) { if (y != null) y.close(); return; }
                        mYolo = y; mYoloReady = y != null; mYoloLoading = false;
                        mYoloStatus = y != null ? "就绪" : "未就绪（模型加载失败）";
                        Log.i(TAG, "YOLO_READY ok=" + mYoloReady + " mode=" + MonoYolo.modeKey(mode) + " load_ms=" + loadMs + " handles=" + (y != null ? y.handleCount() : 0) + " info=" + (y != null ? y.info().replace("\n", " | ") : "null") + " version=" + safeYoloVersion());
        AppLog.event("YOLO", "ready ok=" + mYoloReady + " mode=" + MonoYolo.modeKey(mode) + " load_ms=" + loadMs + " handles=" + (y != null ? y.handleCount() : 0));
                        updateAllUi(); refreshMore();
                    }
                });
            }
        });
    }

    /** v3.1 UI model-mode switch. Closes old handles and loads the new mode on the single YOLO executor (VO never blocked). */
    private void setYoloMode(final int newMode) {
        if (newMode == mYoloMode && (mYoloReady || mYoloLoading)) { toast("当前已是：" + MonoYolo.modeShort(newMode)); return; }
        if (mReplayRunning) { toast("回放运行中；请结束后再切换模型模式"); return; }
        final int oldMode = mYoloMode;
        mYoloMode = newMode;
        prefs.edit().putInt(P_YOLO_MODE, newMode).apply();
        Log.i(TAG, "YOLO_MODE_SWITCH from=" + MonoYolo.modeKey(oldMode) + " to=" + MonoYolo.modeKey(newMode) + " mode_id=" + newMode + " label=" + MonoYolo.modeName(newMode));
        mYoloReady = false; mYoloLoading = true; mYoloStatus = "切换模型…";
        mLastBoxes = Collections.emptyList(); mYoloLastClasses = ""; mYoloLastError = "";
        if (mHudView != null) mHudView.setDetections(Collections.<MonoYolo.Detection>emptyList(), mAnalysisW, mAnalysisH, mReplayMode ? -1 : mSensorOrient);
        final MonoYolo old = mYolo; mYolo = null;
        updateAllUi(); refreshMore();
        yoloExec.execute(new Runnable() {
            @Override public void run() {
                android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_BACKGROUND);
                if (old != null) { try { old.close(); } catch (Throwable ignored) {} }
                final long t0 = System.currentTimeMillis();
                final MonoYolo y = MonoYolo.loadForMode(getApplicationContext(), newMode);
                final long loadMs = System.currentTimeMillis() - t0;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        if (newMode != mYoloMode) { if (y != null) y.close(); return; }
                        mYolo = y; mYoloReady = y != null; mYoloLoading = false;
                        mYoloStatus = y != null ? "就绪" : "未就绪（模型加载失败）";
                        Log.i(TAG, "YOLO_READY ok=" + mYoloReady + " mode=" + MonoYolo.modeKey(newMode) + " load_ms=" + loadMs + " handles=" + (y != null ? y.handleCount() : 0) + " info=" + (y != null ? y.info().replace("\n", " | ") : "null") + " version=" + safeYoloVersion());
                        toast("YOLO 模型模式：" + MonoYolo.modeShort(newMode));
                        updateAllUi(); refreshMore();
                    }
                });
            }
        });
    }

    private static String safeYoloVersion() { try { return MonoYolo.nativeVersion(); } catch (Throwable t) { return "?"; } }

    /** A decoded real EuRoC frame produced ahead of the VO consumer (v2.1 replay prefetch). */
    private static final class ReplayFrame {
        byte[] gray; Bitmap bmp; int index, w, h; String path; long ts;
    }

    private static final class YoloJob {
        byte[] i420; String filePath;
        int w, h, frameIndex; long tsNs;
        MonoCalibration cal; float[] rwc, twc; float[] mapPts; boolean poseValid;
    }

    private void submitYolo(byte[] i420, String filePath, int w, int h, int frameIndex, long tsNs, float[] rwc, float[] twc, float[] mapPts) {
        if (!mYoloReady || mYolo == null) return;
        if (!mYoloInFlight.compareAndSet(false, true)) return;
        final YoloJob job = new YoloJob();
        job.i420 = i420; job.filePath = filePath; job.w = w; job.h = h; job.frameIndex = frameIndex; job.tsNs = tsNs;
        job.cal = mCal;
        job.poseValid = rwc != null && twc != null;
        if (job.poseValid) { job.rwc = rwc.clone(); job.twc = twc.clone(); }
        job.mapPts = mapPts.clone();
        mYoloPending.incrementAndGet();
        yoloExec.execute(new Runnable() {
            @Override public void run() {
                try {
                    android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_BACKGROUND);
                    if (mYolo == null) return;
                    MonoYolo.Result res = job.filePath != null ? mYolo.detectFile(job.filePath) : (job.i420 != null ? mYolo.detectI420(job.i420, job.w, job.h) : null);
                    if (res == null) return;
                    associateJob(job, res);
                } catch (Throwable t) {
                    Log.e(TAG, "YOLO_JOB_FAIL", t);
                } finally {
                    mYoloInFlight.set(false);
                    mYoloPending.decrementAndGet();
                }
            }
        });
    }

    private void associateJob(final YoloJob job, final MonoYolo.Result res) {
        mPerf.add("yolo_total", res.totalMs); mPerf.add("yolo_fwd", res.fwdMs);
        final int n = res.ok ? res.dets.length : 0;
        final List<MonoYolo.Detection> dets = res.ok ? Arrays.asList(res.dets) : Collections.<MonoYolo.Detection>emptyList();
        final StringBuilder cls = new StringBuilder();
        for (MonoYolo.Detection d : dets) { if (cls.length() > 0) cls.append("、"); cls.append(d.labelZh).append(" ").append(String.format(Locale.US, "%.2f", d.score)); }
        final int created = (job.poseValid && res.ok && n > 0) ? associateObjects(job, res.dets) : 0;
        final String err = res.ok ? "" : ("YOLO 失败: " + res.error);
        Log.i(TAG, "YOLO_RESULT frame=" + job.frameIndex + " src=" + (job.filePath == null ? "live_i420" : "replay_file") + " ok=" + res.ok + " count=" + n + " totalMs=" + String.format(Locale.US, "%.1f", res.totalMs) + " pre=" + String.format(Locale.US, "%.1f", res.preMs) + " fwd=" + String.format(Locale.US, "%.1f", res.fwdMs) + " post=" + String.format(Locale.US, "%.1f", res.postMs) + " classes=[" + cls + "]" + (job.poseValid ? " pose=valid" : " pose=invalid(skip association)") + " objects_created=" + created + (res.ok ? "" : " err=" + res.error));
        runOnUiThread(new Runnable() {
            @Override public void run() {
                mYoloRuns++; mYoloDetsTotal += n;
                mYoloLastFrame = job.frameIndex;
                mYoloLastMs = res.totalMs; mYoloLastPre = res.preMs; mYoloLastFwd = res.fwdMs; mYoloLastPost = res.postMs;
                mYoloLastClasses = cls.toString(); mYoloLastError = err;
                if (res.ok) { mLastBoxes = dets; mLastBoxesAtMs = SystemClock.elapsedRealtime(); mLastBoxesW = res.imgW > 0 ? res.imgW : job.w; mLastBoxesH = res.imgH > 0 ? res.imgH : job.h; if (mShowBoxes && mHudView != null) mHudView.setDetections(dets, mLastBoxesW, mLastBoxesH, mReplayMode ? -1 : mSensorOrient); }
                updateAllUi();
                if (mMoreOpen) { refreshMore(); hideLongNotes(mMoreScroll); }
            }
        });
    }

    /** Associate real YOLO detections with current pose/map snapshot: box-contained 3D points → object; fallback ray+median depth. */
    private int associateObjects(YoloJob job, MonoYolo.Detection[] dets) {
        int created = 0;
        final float[] p3 = new float[3];
        synchronized (mObjLock) {
            for (MonoYolo.Detection d : dets) {
                final int clsId = d.classId; // canonical id (COCO→OIV7 equivalent; OIV7 raw id)
                final String zh = d.labelZh, en = d.labelEn; // catalog labels for the canonical id (NOT native static family)
                // collect map points inside the box (projected with the pose & calibration snapshot of this frame)
                ArrayList<Integer> ids = new ArrayList<>(); ArrayList<float[]> xyz = new ArrayList<>();
                ArrayList<Float> zs = new ArrayList<>();
                int n3 = job.mapPts == null ? 0 : job.mapPts.length / 6;
                for (int i = 0; i < n3; i++) {
                    float x = job.mapPts[i * 6], y = job.mapPts[i * 6 + 1], z = job.mapPts[i * 6 + 2];
                    int id = (int) job.mapPts[i * 6 + 3];
                    if (!job.cal.projectWorld(x, y, z, job.rwc, job.twc, p3)) continue;
                    zs.add(p3[2]);
                    if (p3[0] >= d.x1 - 2 && p3[0] <= d.x2 + 2 && p3[1] >= d.y1 - 2 && p3[1] <= d.y2 + 2) {
                        ids.add(id); xyz.add(new float[]{x, y, z});
                    }
                }
                float[] center = new float[3]; float[] mn = new float[3]; float[] mx = new float[3];
                String assoc; float conf; int npts = xyz.size();
                if (npts >= 3) {
                    float[] xs = new float[npts], ys = new float[npts], zs3 = new float[npts];
                    for (int i = 0; i < npts; i++) { xs[i] = xyz.get(i)[0]; ys[i] = xyz.get(i)[1]; zs3[i] = xyz.get(i)[2]; }
                    center[0] = median(xs); center[1] = median(ys); center[2] = median(zs3);
                    mn[0] = min(xs); mn[1] = min(ys); mn[2] = min(zs3); mx[0] = max(xs); mx[1] = max(ys); mx[2] = max(zs3);
                    assoc = "box_3d_points"; conf = (float) Math.min(0.93, 0.35 + 0.35 * d.score + 0.10 * Math.min(1.0, npts / 40.0));
                } else {
                    // fallback: centre ray * median depth of visible map points (or 1.0 relative unit)
                    float[] ray = job.cal.pixelRay(d.cx(), d.cy());
                    float depth; boolean haveDepth = !zs.isEmpty();
                    if (haveDepth) { float[] arr = new float[zs.size()]; for (int i = 0; i < arr.length; i++) arr[i] = zs.get(i); depth = Math.max(0.05f, median(arr)); }
                    else depth = 1.0f;
                    // ray (x/z, y/z, 1) * depth in camera frame → world
                    float cx = ray[0] * depth, cy = ray[1] * depth, cz = depth;
                    float[] R = job.rwc, t = job.twc;
                    center[0] = R[0] * cx + R[1] * cy + R[2] * cz + t[0];
                    center[1] = R[3] * cx + R[4] * cy + R[5] * cz + t[1];
                    center[2] = R[6] * cx + R[7] * cy + R[8] * cz + t[2];
                    float ext = Math.max(0.04f, 0.14f * depth);
                    mn[0] = center[0] - ext; mn[1] = center[1] - ext; mn[2] = center[2] - ext;
                    mx[0] = center[0] + ext; mx[1] = center[1] + ext; mx[2] = center[2] + ext;
                    assoc = haveDepth ? "ray_median_depth" : "ray_default_depth";
                    conf = haveDepth ? 0.42f : 0.28f;
                }
                // v22: dynamic person observation layer (YOLO opt-in only). Record when en == person (case-insensitive) and pose is valid.
                if (job.poseValid && en != null && "person".equalsIgnoreCase(en.trim())) {
                    try {
                        JSONObject po = new JSONObject();
                        po.put("ts_ns", job.tsNs); po.put("frame", job.frameIndex);
                        po.put("bbox", new JSONArray().put(round2(d.x1)).put(round2(d.y1)).put(round2(d.x2)).put(round2(d.y2)));
                        po.put("score", round4(d.score));
                        po.put("xyz", new JSONArray().put(round6(center[0])).put(round6(center[1])).put(round6(center[2])));
                        po.put("source", "yolo_person_observation");
                        po.put("ts_ms", System.currentTimeMillis());
                        WorldStore.stagePersonObservation(getApplicationContext(), po);
                    } catch (Throwable t) { Log.w(TAG, "person observation: " + t); }
                }
                // match existing object by class + IoU / centre proximity
                SemObject best = null; float bestIou = 0f;
                for (SemObject o : mObjects.values()) {
                    if (o.classId != clsId) continue;
                    float iou = iou(o.lastBox, d.x1, d.y1, d.x2, d.y2);
                    if (iou > bestIou) { bestIou = iou; best = o; }
                }
                if (best == null) {
                    // Object admission gate: a single-frame low-score candidate does not become a 3D
                    // semantic object (COCO80 has no warehouse classes and grayscale EuRoC frames give
                    // occasional single-frame mis-detections). Low-score boxes remain reference-only;
                    // a low-score box MAY still update an already-admitted matching object.
                    // v3.1 per-provider admission: COCO keeps v2's stricter 0.45 (avoids mis-detections on EuRoC
                    // grayscale frames, e.g. sheep 0.36); OIV7 new indoor classes admit at 0.30 (low-confidence model).
                    if (d.score < (d.provider == 0 ? 0.45f : 0.30f)) { mRejectedLowConf++; continue; }
                    best = new SemObject();
                    best.id = mNextObjId++; best.classId = clsId; best.classEn = en; best.classZh = zh;
                    best.firstFrame = job.frameIndex; best.firstTsNs = job.tsNs;
                    best.association = assoc; best.score = d.score; best.confidence = conf;
                    best.center = center; best.bboxMin = mn; best.bboxMax = mx; best.numPoints = npts; best.hits = 1;
                    best.lastFrame = job.frameIndex; best.lastTsNs = job.tsNs;
                    best.lastBox = new float[]{d.x1, d.y1, d.x2, d.y2};
                    for (int id : ids) { best.pointIds.add(id); mPointClass.put(id, clsId); }
                    mObjects.put(best.id, best); created++;
                } else {
                    best.lastFrame = job.frameIndex; best.lastTsNs = job.tsNs; best.hits++;
                    best.score = Math.max(best.score, d.score); best.confidence = Math.max(best.confidence, conf);
                    best.center = center; best.bboxMin = mn; best.bboxMax = mx; best.numPoints = npts;
                    best.association = assoc; best.lastBox = new float[]{d.x1, d.y1, d.x2, d.y2};
                    for (int id : ids) { best.pointIds.add(id); mPointClass.put(id, clsId); }
                }
            }
        }
        return created;
    }

    private static float median(float[] a) { if (a == null || a.length == 0) return 0f; float[] b = a.clone(); Arrays.sort(b); return b[b.length / 2]; }
    private static float min(float[] a) { float m = a[0]; for (float v : a) m = Math.min(m, v); return m; }
    private static float max(float[] a) { float m = a[0]; for (float v : a) m = Math.max(m, v); return m; }
    private static float iou(float[] a, float x1, float y1, float x2, float y2) {
        if (a == null) return 0f;
        float ix1 = Math.max(a[0], x1), iy1 = Math.max(a[1], y1), ix2 = Math.min(a[2], x2), iy2 = Math.min(a[3], y2);
        float iw = Math.max(0, ix2 - ix1), ih = Math.max(0, iy2 - iy1);
        float inter = iw * ih;
        float ua = Math.max(0, a[2] - a[0]) * Math.max(0, a[3] - a[1]) + Math.max(0, x2 - x1) * Math.max(0, y2 - y1) - inter;
        return ua > 0 ? inter / ua : 0f;
    }

    // ---- YOLO test image / v3.1 mode comparison ----
    private String samplePath(String assetName, String label) {
        final File out = new File(new File(getFilesDir(), "mono/samples"), label);
        try {
            if (out.getParentFile() != null) out.getParentFile().mkdirs();
            if (!out.isFile() || out.length() == 0) {
                InputStream in = getAssets().open("mono/" + assetName); FileOutputStream fos = new FileOutputStream(out);
                byte[] buf = new byte[65536]; int n; try { while ((n = in.read(buf)) > 0) fos.write(buf, 0, n); } finally { fos.close(); in.close(); }
            }
            return out.getAbsolutePath();
        } catch (Throwable t) { Log.w(TAG, "samplePath " + assetName + ": " + t); return null; }
    }

    private static String detColorHex(MonoYolo.Detection d) { return String.format(Locale.US, "#%06X", d.colorRgb & 0xFFFFFF); }

    private void runYoloTest(final String assetName, final String label) {
        if (mYolo == null || !mYoloReady) { toast("YOLO 尚未就绪：" + mYoloStatus); return; }
        final String path = samplePath(assetName, label);
        if (path == null) { toast("复制测试图失败"); return; }
        final int testMode = mYoloMode;
        final MonoYolo y = mYolo;
        Log.i(TAG, "YOLO_TEST_START image=" + label + " mode=" + MonoYolo.modeKey(testMode) + " path=" + path);
        yoloExec.execute(new Runnable() {
            @Override public void run() {
                final MonoYolo.Result res = y.detectFile(path);
                final Bitmap bmp = BitmapFactory.decodeFile(path);
                Log.i(TAG, "YOLO_TEST_IMAGE image=" + label + " mode=" + MonoYolo.modeKey(testMode) + " ok=" + res.ok + " count=" + res.dets.length + " totalMs=" + String.format(Locale.US, "%.1f", res.totalMs) + " cocoMs=" + String.format(Locale.US, "%.1f", res.cocoMs) + " oiv7Ms=" + String.format(Locale.US, "%.1f", res.oiv7Ms) + " pre=" + String.format(Locale.US, "%.1f", res.preMs) + " fwd=" + String.format(Locale.US, "%.1f", res.fwdMs) + " post=" + String.format(Locale.US, "%.1f", res.postMs) + " img=" + res.imgW + "x" + res.imgH + " " + res.detail);
                StringBuilder sb = new StringBuilder();
                for (MonoYolo.Detection d : res.dets) {
                    if (sb.length() > 0) sb.append("、");
                    sb.append(d.labelZh).append(" ").append(d.labelEn).append(String.format(Locale.US, " %.2f", d.score));
                    Log.i(TAG, "YOLO_TEST_DET mode=" + MonoYolo.modeKey(testMode) + " image=" + label + " canonical=" + d.classId + " provider=" + (d.provider == 0 ? "coco80" : "oiv7") + " provider_class=" + d.providerClassId + " provider_en=" + d.providerEn + " class=" + d.labelEn + " zh=" + d.labelZh + " score=" + String.format(Locale.US, "%.3f", d.score) + " color=" + detColorHex(d) + " bbox=[" + String.format(Locale.US, "%.0f,%.0f,%.0f,%.0f", d.x1, d.y1, d.x2, d.y2) + "]");
                }
                String summary = "测试图 " + label + " [" + MonoYolo.modeShort(testMode) + "]：" + res.dets.length + " 个对象 · " + String.format(Locale.US, "%.0f ms", res.totalMs)
                        + (res.cocoMs > 0 ? String.format(Locale.US, " (COCO %.0f + OIV7 %.0f ms)", res.cocoMs, res.oiv7Ms) : "")
                        + (res.ok ? "" : " · 失败: " + res.error) + (sb.length() > 0 ? "\n" + sb : "\n（无检出）");
                final String summaryF = summary;
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mYoloTestSummary = summaryF; mYoloRuns++; mYoloDetsTotal += res.dets.length; mYoloLastMs = res.totalMs; mYoloLastPre = res.preMs; mYoloLastFwd = res.fwdMs; mYoloLastPost = res.postMs;
                        refreshMore(); updateAllUi();
                        try {
                            LinearLayout box = new LinearLayout(MonoSlamActivity.this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(MonoUi.dp(MonoSlamActivity.this, 14), MonoUi.dp(MonoSlamActivity.this, 8), MonoUi.dp(MonoSlamActivity.this, 14), 0);
                            YoloTestView tv = new YoloTestView(MonoSlamActivity.this);
                            tv.setData(bmp, Arrays.asList(res.dets));
                            int maxH = (int) (getResources().getDisplayMetrics().heightPixels * 0.42f);
                            box.addView(tv, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, maxH));
                            TextView info = MonoUi.text(MonoSlamActivity.this, summaryF + "\n\n当前模式：" + MonoYolo.modeName(testMode) + "\n" + MonoYolo.modeConf(testMode) + "；颜色=canonical 固定类色（2D/3D/对象/图例/map 一致）。COCO 80 类全部映射到 OIV7 同义 id/标签/色（如 person→Person 381、bus→Bus 73），不会与 OIV7 结果重复；OIV7 仅补 COCO 没有的 new_indoor 29 类。Host mAP50 为 task21 指标（hybrid .4642/.4722），非 Android mAP。", 11, getColor(R.color.studio_text), Typeface.DEFAULT);
                            info.setLineSpacing(MonoUi.dp(MonoSlamActivity.this, 2), 1.14f);
                            MonoUi.addTop(MonoSlamActivity.this, box, info, 8);
                            new AlertDialog.Builder(MonoSlamActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("YOLO 测试图 · " + label + " · " + MonoYolo.modeShort(testMode)).setView(box).setPositiveButton("关闭", null).show();
                        } catch (Throwable t) { Log.w(TAG, "yolo test dialog: " + t); }
                    }
                });
            }
        });
    }

    /** v3.1: run bus / living room / bookcase through all 4 modes (real inference), log + show comparison. */
    private void runYoloCompare() {
        final String[][] imgs = {{"yolo_bus.jpg", "bus.jpg"}, {"yolo_living_room.jpg", "living_room.jpg"}, {"yolo_bookcase.jpg", "bookcase.jpg"}};
        final String[] paths = new String[imgs.length];
        for (int i = 0; i < imgs.length; i++) { paths[i] = samplePath(imgs[i][0], imgs[i][1]); if (paths[i] == null) { toast("复制对比图失败: " + imgs[i][1]); return; } }
        final int[] modes = {MonoYolo.MODE_HYBRID, MonoYolo.MODE_COCO, MonoYolo.MODE_OIV7_416, MonoYolo.MODE_OIV7_NEW};
        final int restoreMode = mYoloMode;
        if (mReplayRunning) { toast("回放运行中；请结束后再对比模式"); return; }
        mYoloReady = false; mYoloLoading = true; mYoloStatus = "模式对比中…";
        mLastBoxes = Collections.emptyList(); if (mHudView != null) mHudView.setDetections(Collections.<MonoYolo.Detection>emptyList(), mAnalysisW, mAnalysisH, mReplayMode ? -1 : mSensorOrient);
        final MonoYolo old = mYolo; mYolo = null;
        updateAllUi(); refreshMore();
        Log.i(TAG, "YOLO_COMPARE_START modes=hybrid,coco,oiv7_416,oiv7_new images=bus.jpg,living_room.jpg,bookcase.jpg note=sequential; current_mode=" + MonoYolo.modeKey(restoreMode));
        yoloExec.execute(new Runnable() {
            @Override public void run() {
                android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_BACKGROUND);
                if (old != null) { try { old.close(); } catch (Throwable ignored) {} }
                StringBuilder sb = new StringBuilder();
                StringBuilder compact = new StringBuilder();
                for (int m : modes) {
                    final MonoYolo yy = MonoYolo.loadForMode(getApplicationContext(), m);
                    if (yy == null) { sb.append("\n【").append(MonoYolo.modeShort(m)).append("】加载失败\n"); Log.e(TAG, "YOLO_COMPARE_LOAD_FAIL mode=" + MonoYolo.modeKey(m)); continue; }
                    try {
                        sb.append("\n【").append(MonoYolo.modeShort(m)).append("】").append(MonoYolo.modeModelLabel(m)).append(" · load ").append(yy.loadMs()).append(" ms\n");
                        compact.append(MonoYolo.modeKey(m)).append("{");
                        for (int i = 0; i < imgs.length; i++) {
                            final MonoYolo.Result r = yy.detectFile(paths[i]);
                            StringBuilder cls = new StringBuilder();
                            for (MonoYolo.Detection d : r.dets) {
                                if (cls.length() > 0) cls.append("、");
                                cls.append(d.labelZh).append(" ").append(d.labelEn).append(String.format(Locale.US, " %.2f", d.score));
                                Log.i(TAG, "YOLO_COMPARE_DET mode=" + MonoYolo.modeKey(m) + " image=" + imgs[i][1] + " canonical=" + d.classId + " provider=" + (d.provider == 0 ? "coco80" : "oiv7") + " provider_class=" + d.providerClassId + " class=" + d.labelEn + " zh=" + d.labelZh + " score=" + String.format(Locale.US, "%.3f", d.score) + " color=" + detColorHex(d) + " bbox=[" + String.format(Locale.US, "%.0f,%.0f,%.0f,%.0f", d.x1, d.y1, d.x2, d.y2) + "]");
                            }
                            sb.append("  ").append(imgs[i][1]).append(": ").append(r.dets.length).append(" 框 · ").append(String.format(Locale.US, "%.0f ms", r.totalMs));
                            if (r.cocoMs > 0 || r.oiv7Ms > 0) sb.append(String.format(Locale.US, " (COCO %.0f / OIV7 %.0f ms)", r.cocoMs, r.oiv7Ms));
                            sb.append(cls.length() > 0 ? "\n    " + cls : " · 无检出").append("\n");
                            Log.i(TAG, "YOLO_COMPARE mode=" + MonoYolo.modeKey(m) + " image=" + imgs[i][1] + " count=" + r.dets.length + " ms=" + String.format(Locale.US, "%.1f", r.totalMs) + " coco_ms=" + String.format(Locale.US, "%.1f", r.cocoMs) + " oiv7_ms=" + String.format(Locale.US, "%.1f", r.oiv7Ms) + " classes=[" + cls + "]");
                            compact.append(imgs[i][1]).append("=").append(r.dets.length).append(":").append(String.format(Locale.US, "%.0f", r.totalMs)).append("ms;");
                        }
                        compact.append("}");
                    } finally { try { yy.close(); } catch (Throwable ignored) {} }
                }
                final String summary = sb.toString();
                final String compactS = compact.toString();
                Log.i(TAG, "YOLO_COMPARE_DONE " + compactS);
                final MonoYolo cur = MonoYolo.loadForMode(getApplicationContext(), restoreMode);
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        mYolo = cur; mYoloReady = cur != null; mYoloLoading = false; mYoloStatus = cur != null ? "就绪" : "未就绪（模型加载失败）";
                        mYoloCompareSummary = summary;
                        Log.i(TAG, "YOLO_COMPARE_RESTORED mode=" + MonoYolo.modeKey(restoreMode) + " ok=" + (cur != null) + " load_ms=" + (cur == null ? -1 : cur.loadMs()));
                        updateAllUi(); refreshMore();
                        try {
                            android.widget.ScrollView sv = new android.widget.ScrollView(MonoSlamActivity.this);
                            TextView tv = MonoUi.mono(MonoSlamActivity.this, summary, 9.5f, getColor(R.color.studio_text));
                            tv.setPadding(MonoUi.dp(MonoSlamActivity.this, 14), MonoUi.dp(MonoSlamActivity.this, 8), MonoUi.dp(MonoSlamActivity.this, 14), MonoUi.dp(MonoSlamActivity.this, 8));
                            sv.addView(tv);
                            new AlertDialog.Builder(MonoSlamActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("YOLO 模式对比 · bus / 客厅 / 书架").setView(sv).setPositiveButton("关闭", null).show();
                        } catch (Throwable t) { Log.w(TAG, "compare dialog: " + t); }
                    }
                });
            }
        });
    }

    // =====================================================================
    // map JSON / save / 3D / library / Studio / legacy
    // =====================================================================

    private JSONObject buildMapJson(String name, boolean forSave) throws Exception {
        JSONObject map = new JSONObject();
        final long now = System.currentTimeMillis();
        map.put("schema", MonoMapStore.SCHEMA);
        map.put("schema_version", "1.0");
        if (name != null && !name.isEmpty()) map.put("name", name);
        map.put("created_utc_ms", now);
        map.put("created_utc_iso", StudioMetadata.isoUtc(now));
        map.put("app", new JSONObject().put("version", BuildConfig.VERSION_NAME).put("version_code", BuildConfig.VERSION_CODE));
        map.put("app_version", BuildConfig.VERSION_NAME);
        map.put("app_version_code", BuildConfig.VERSION_CODE);
        map.put("device", new JSONObject().put("manufacturer", Build.MANUFACTURER).put("model", Build.MODEL).put("sdk_int", Build.VERSION.SDK_INT).put("release", Build.VERSION.RELEASE).put("abi", Build.SUPPORTED_ABIS.length > 0 ? Build.SUPPORTED_ABIS[0] : "?"));
        map.put("calibration_id", mCal.calibrationId);
        map.put("calibration", mCal.toJson());
        map.put("scale", new JSONObject().put("unit", "relative_unit").put("is_metric", false).put("initial_baseline", 1.0).put("note", "单目任意相对尺度：初始化两帧相机中心距离=1 world unit；世界系=初始化参考帧相机系。auto-reset 后世界系/尺度重建（轨迹分段）。不是米制，不可与 IMU/VIO/GT 尺度混用。"));
        Object pvObj = mReplayMode ? new JSONArray().put(752).put(480) : (mPreviewSize == null ? JSONObject.NULL : new JSONArray().put(mPreviewSize.getWidth()).put(mPreviewSize.getHeight()));
        map.put("camera", new JSONObject().put("camera_id", mReplayMode ? "euroc_mh01_cam0(replay)" : mActiveCamId).put("analysis_yuv_size", new JSONArray().put(mReplayMode ? 752 : mAnalysisW).put(mReplayMode ? 480 : mAnalysisH)).put("preview_size", pvObj).put("sensor_orientation", mReplayMode ? -1 : mSensorOrient).put("imu_used", false).put("pose_convention", "T_wc camera->world: p_world = R_wc*p_cam + t_wc; R_wc row-major; scale relative_unit"));
        map.put("source", mReplayMode ? "offline_replay_euroc_mh01" : "live_camera_yuv");

        // trajectory + keyframes
        JSONArray tr = new JSONArray(); JSONArray kf = new JSONArray();
        long firstMs = 0, lastMs = 0;
        synchronized (mTrajLock) {
            int n = mTrajectory.size();
            for (int i = 0; i < n; i++) {
                PoseRec p = mTrajectory.get(i);
                JSONObject o = new JSONObject();
                o.put("frame", p.frame); o.put("ts_ns", p.tsNs); o.put("utc_ms", p.utcMs);
                JSONArray r = new JSONArray(); for (float v : p.rwc) r.put(round6(v)); o.put("Rwc", r);
                JSONArray t = new JSONArray(); for (float v : p.twc) t.put(round6(v)); o.put("twc", t);
                tr.put(o);
                if (i == 0 || i == n - 1 || i % 10 == 0) {
                    JSONObject k = new JSONObject(); k.put("trajectory_index", i); k.put("frame", p.frame); k.put("ts_ns", p.tsNs); k.put("Rwc", r); k.put("twc", t); kf.put(k);
                }
                if (i == 0) firstMs = p.utcMs; lastMs = p.utcMs;
            }
        }
        map.put("trajectory", tr);
        map.put("keyframes", kf);

        // map points + semantic classification snapshot
        JSONArray pts = new JSONArray(); JSONArray spts = new JSONArray();
        float[] mp; synchronized (mObjLock) { mp = mMapPtsVol; }
        int n3 = mp == null ? 0 : mp.length / 6;
        int nClassified = 0;
        synchronized (mObjLock) {
            for (int i = 0; i < n3; i++) {
                float x = mp[i * 6], y = mp[i * 6 + 1], z = mp[i * 6 + 2];
                int id = (int) mp[i * 6 + 3];
                JSONObject o = new JSONObject();
                o.put("id", id); o.put("xyz", new JSONArray().put(round6(x)).put(round6(y)).put(round6(z)));
                o.put("observations", (int) mp[i * 6 + 4]); o.put("created_frame", (int) mp[i * 6 + 5]);
                Integer c = mPointClass.get(id);
                if (c != null) {
                    int col = IndoorSemantics.colorForClass(c);
                    String cEn = IndoorSemantics.nameEn(c, MonoYolo.labelEn(c)), cZh = IndoorSemantics.nameZh(c, MonoYolo.labelZh(c));
                    o.put("semantic_class_id", c); o.put("semantic_class", cEn); o.put("semantic_class_zh", cZh);
                    o.put("color", new JSONArray().put((col >> 16) & 255).put((col >> 8) & 255).put(col & 255));
                    JSONObject so = new JSONObject(); so.put("id", id); so.put("xyz", o.get("xyz")); so.put("class_id", c); so.put("class_en", cEn); so.put("class_zh", cZh); so.put("color", o.get("color"));
                    spts.put(so); nClassified++;
                }
                pts.put(o);
            }
        }
        map.put("map_points", pts);
        map.put("semantic_points", spts);

        // objects
        JSONArray objs = new JSONArray();
        synchronized (mObjLock) {
            for (SemObject o : mObjects.values()) {
                JSONObject j = new JSONObject();
                int col = IndoorSemantics.colorForClass(o.classId);
                j.put("id", o.id); j.put("class_id", o.classId); j.put("class_en", o.classEn); j.put("class_zh", o.classZh);
                j.put("score", round4(o.score)); j.put("confidence", round4(o.confidence)); j.put("association", o.association);
                j.put("center", new JSONArray().put(round6(o.center[0])).put(round6(o.center[1])).put(round6(o.center[2])));
                j.put("bbox_min", new JSONArray().put(round6(o.bboxMin[0])).put(round6(o.bboxMin[1])).put(round6(o.bboxMin[2])));
                j.put("bbox_max", new JSONArray().put(round6(o.bboxMax[0])).put(round6(o.bboxMax[1])).put(round6(o.bboxMax[2])));
                j.put("num_points", o.numPoints); j.put("hits", o.hits);
                JSONArray pids = new JSONArray(); for (int id : o.pointIds) pids.put(id); j.put("point_ids", pids);
                j.put("first_frame", o.firstFrame); j.put("last_frame", o.lastFrame);
                j.put("first_ts_ns", o.firstTsNs); j.put("last_ts_ns", o.lastTsNs);
                j.put("color", new JSONArray().put((col >> 16) & 255).put((col >> 8) & 255).put(col & 255));
                j.put("label", o.classZh + " · " + o.classEn + String.format(Locale.US, " %.2f", o.score));
                if (o.lastBox != null) j.put("last_screen_bbox", new JSONArray().put(round2(o.lastBox[0])).put(round2(o.lastBox[1])).put(round2(o.lastBox[2])).put(round2(o.lastBox[3])));
                objs.put(j);
            }
        }
        map.put("objects", objs);

        // stats
        JSONObject st = new JSONObject();
        long durationMs = (mSlamStartMs > 0 ? Math.max(0, (mLastPoseUtc > 0 ? mLastPoseUtc : now) - mSlamStartMs) : 0);
        st.put("frames_processed", mTotalFrames);
        st.put("tracking_frames", mTrackingFrames);
        st.put("pose_messages", mTotalPoses);
        st.put("trajectory_poses", tr.length());
        st.put("keyframes", kf.length());
        st.put("first_tracking_frame", mFirstTrackFrame);
        st.put("lost_frames", mTotalLost);
        st.put("reset_count", mLastResets);
        st.put("duration_s", Math.round(durationMs / 100.0) / 10.0);
        st.put("avg_vo_ms", Math.round(mAvgVoMs * 100.0) / 100.0);
        st.put("avg_total_latency_ms", Math.round(mAvgLatencyMs * 100.0) / 100.0);
        st.put("vo_fps", Math.round(mVoFps * 10.0) / 10.0);
        st.put("pose_hz", Math.round(mPoseHz * 10.0) / 10.0);
        st.put("gl_fps", Math.round(mGlFps * 10.0) / 10.0);
        st.put("yolo_runs", mYoloRuns); st.put("yolo_detections", mYoloDetsTotal); st.put("yolo_last_ms", Math.round(mYoloLastMs * 10.0) / 10.0);
        st.put("low_confidence_rejected", mRejectedLowConf);
        st.put("map_points", mLastMapPts); st.put("map_points_saved", n3); st.put("map_points_cap", MonoSlamEngine.MAX3D); st.put("semantic_points", nClassified); st.put("objects", objs.length());
        st.put("yolo_mode", MonoYolo.modeKey(mYoloMode)); st.put("yolo_model", MonoYolo.modeModelLabel(mYoloMode)); st.put("yolo_input", mYoloMode == MonoYolo.MODE_OIV7_416 ? 416 : 320);
        st.put("yolo_allowlist", MonoYolo.modeAllowlist(mYoloMode)); st.put("yolo_label_family", mYoloMode == MonoYolo.MODE_COCO ? "coco80->oiv7-canonical" : "oiv7-601-canonical+coco80-mapped");
        map.put("stats", st);
        JSONObject yj = new JSONObject();
        yj.put("mode", MonoYolo.modeKey(mYoloMode)); yj.put("mode_id", mYoloMode); yj.put("mode_label", MonoYolo.modeName(mYoloMode));
        yj.put("model", MonoYolo.modeModelLabel(mYoloMode));
        yj.put("providers", mYoloMode == MonoYolo.MODE_HYBRID ? new JSONArray().put("coco320(all80,conf0.35)").put("oiv7_320(new_indoor29,conf0.25,indoor_filter=3)") : mYoloMode == MonoYolo.MODE_COCO ? new JSONArray().put("coco320(all80,conf0.35)") : mYoloMode == MonoYolo.MODE_OIV7_NEW ? new JSONArray().put("oiv7_320(new_indoor29,conf0.25,indoor_filter=3)") : new JSONArray().put("oiv7_416(core107,conf0.25)"));
        yj.put("legacy_coco_fallback", "yolov8n-320.onnx (COCO80)").put("oiv7_320_asset", "yolov8n-oiv7-320.onnx").put("oiv7_416_asset", "yolov8n-oiv7-416.onnx");
        yj.put("label_family", mYoloMode == MonoYolo.MODE_COCO ? "coco80->oiv7-canonical" : "oiv7-601-canonical+coco80-mapped");
        yj.put("indoor_allowlist", MonoYolo.modeAllowlist(mYoloMode));
        yj.put("color_source", "semantic_mvp_v3 class_colors (601 unique OIV7 colors; coco80_fallback mapped 1:1 to OIV7 equivalent ids/colors; shared 2D/3D/object/legend/map)");
        yj.put("canonicalization", "COCO80 -> OIV7 equivalent canonical id via task21 coco80_fallback (all 80 mapped; e.g. person 0->Person 381, bus 5->Bus 73, tv 72->Television 527); OIV7 ids raw; same-canonical de-dup IoU>=0.55 keep higher; colors/labels from canonical OIV7 catalog; no duplicate person/bus.");
        yj.put("coco_conf", 0.35).put("oiv7_conf", 0.25).put("iou", 0.45).put("max_detections", 50);
        yj.put("input_size", mYoloMode == MonoYolo.MODE_OIV7_416 ? 416 : 320); yj.put("threshold", mYoloMode == MonoYolo.MODE_COCO ? 0.35 : 0.25);
        yj.put("object_create_min_score", new JSONObject().put("coco80", 0.45).put("oiv7_new29", 0.30)).put("object_gate", "create object only when COCO score>=0.45 or OIV7 score>=0.30; lower-score detections may update an existing matching object; otherwise rejected as low-confidence reference-only");
        yj.put("low_confidence_rejected", mRejectedLowConf).put("runs", mYoloRuns).put("detections", mYoloDetsTotal).put("last_ms", mYoloLastMs).put("test_summary", mYoloTestSummary).put("compare_summary", mYoloCompareSummary);
        yj.put("benchmark_note", "mAP50 hybrid .4642/.4722 vs COCO .3499 vs OIV7 .4151 are task21 HOST benchmark values; Android logs record real detections/latency/PSS only, no Android mAP claimed.");
        map.put("yolo", yj);
        try {
            final int kfStaged = DenseKeyframeCapture.pendingCount();
            st.put("dense_keyframes_captured", kfStaged);
            map.put("dense", new JSONObject().put("schema", "xunjing.dense_capture.v1").put("keyframes_staged", kfStaged)
                    .put("capture", "real keyframes + VO Rwc/twc + K/D; saved under mono_maps/<id>/keyframes + dense_keyframes.json when this map is saved")
                    .put("dense_mesh_on_device", false)
                    .put("pipeline", "App capture -> dense_recon_bundle.zip -> PC/host task25 dense depth + task26 TSDF/Marching Cubes -> dense_maps/<id>/ import -> GLES render")
                    .put("note", "App v4 does NOT generate dense mesh in real time. Dense mesh/point cloud is a separate host-built asset (dense_maps/), never the sparse 780-point map."));
        } catch (Throwable ignored) {}
        map.put("timestamp_utc", StudioMetadata.isoUtc(now));
        map.put("saved_at_utc", StudioMetadata.isoUtc(now));
        map.put("notes", new JSONArray()
                .put("PURE MONOCULAR, IMU-FREE: no accelerometer/gyroscope is read anywhere in the main SLAM flow.")
                .put("Pose is T_wc (camera→world): p_world = R_wc*p_cam + t_wc; world = first initialised camera frame; scale = relative unit (init baseline = 1).")
                .put("Semantic objects: real YOLO v3.1 detections associated with map points inside the 2D box (association=box_3d_points, >=3 points); fallback ray through box centre × median depth of visible map points (ray_median_depth) or 1.0 default (ray_default_depth) — lower confidence, flagged clearly. class_id is a CANONICAL id (OIV7 space): COCO-80 classes are mapped to OIV7 equivalent ids/labels/colors (all 80 mapped via task21 coco80_fallback), OIV7 results keep raw OIV7 ids; colors shared across 2D/3D/object/legend/map.")
.put("YOLO v3.1 mode: default HYBRID = COCO-320 (all 80 classes, conf 0.35, iou 0.45) as main + OIV7-320 restricted to new_indoor 29 (conf 0.25, iou 0.45, native indoor_filter=3) as auxiliary; selectable modes: COCO-only (generic), OIV7-320 new29-only, OIV7-416 core107-only (v3.0 contrast). Host task21 benchmark: hybrid unified indoor 37-class mAP50 .4642@320 / .4722@416 vs COCO .3499 vs OIV7 .4151; these are HOST values, NOT Android mAP. Android evidence: real bus/living/bookcase comparisons, per-handle latencies & PSS in logs/dev notes. Object admission requires COCO score>=0.45 or OIV7 new29 score>=0.30, or matching an already-admitted object. Low-score single-frame detections are rejected from objects/semantic points and only shown as reference boxes (stats.low_confidence_rejected).")
                .put("No loop closure / global bundle adjustment; long trajectories drift. Not metric, not a replacement for calibrated VIO/SLAM.")
                .put(mReplayMode ? "Offline replay: real EuRoC MH_01_easy cam0 frames (120, 752×480) replayed through the same JNI engine; not Mi 8 SE live data; EuRoC calibration." : "Live camera: Camera2 YUV_420_888 raw-orientation luminance frames; calibration per analysis size."));
        return map;
    }

    private static double round6(double v) { return Math.round(v * 1e6) / 1e6; }
    private static double round4(double v) { return Math.round(v * 1e4) / 1e4; }
    private static double round2(double v) { return Math.round(v * 100.0) / 100.0; }

    private void saveMapInteractive() {
        if (mTrajectoryEmpty()) { toast("还没有轨迹；请先开始 SLAM 或离线回放"); return; }
        saveMapInternal(null);
    }

    private void saveMapInternal(final String nameOverride) {
        if (mSaving) { toast("正在保存…"); return; }
        if (mTrajectoryEmpty()) { toast("还没有轨迹可保存"); return; }
        final String defaultName = "单目地图 " + new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date());
        mSaving = true;
        try {
            JSONObject map = buildMapJson(nameOverride != null ? nameOverride : defaultName, true);
            ioExec.execute(new Runnable() {
                @Override public void run() {
                    try {
                        final JSONObject saved = MonoMapStore.saveNewMap(getApplicationContext(), map);
                        final String id = saved.optString("id"); final int objs = saved.optInt("stats", 0) >= 0 ? (saved.optJSONObject("stats") != null ? saved.optJSONObject("stats").optInt("objects", 0) : 0) : 0;
                        final long bytes = MonoMapStore.mapFile(getApplicationContext(), id).length();
                        final int kfSaved = DenseKeyframeCapture.finalizeToMap(getApplicationContext(), id);
                        try { WorldStore.onMapSaved(getApplicationContext(), id, saved); } catch (Throwable t) { Log.w(TAG, "world onMapSaved: " + t); }
                        Log.i(TAG, "MAP_SAVED_OK id=" + id + " bytes=" + bytes + " objects=" + objs + " poses=" + map.optJSONArray("trajectory").length() + " points=" + map.optJSONArray("map_points").length() + " keyframes=" + kfSaved + " name=" + saved.optString("name"));
                        AppLog.event("MAP", "saved id=" + id + " bytes=" + bytes + " points=" + map.optJSONArray("map_points").length() + " poses=" + map.optJSONArray("trajectory").length() + " objects=" + objs + " keyframes=" + kfSaved + " name=" + saved.optString("name"));
                        runOnUiThread(new Runnable() { @Override public void run() {
                            mSaving = false; mLastSavedMapId = id;
                            mLastEvent = "地图已保存 · " + id + " · " + String.format(Locale.US, "%.1f KB", bytes / 1024.0) + " · 对象 " + objs;
                            toast("已保存地图：" + id);
                            refreshMore(); updateAllUi();
                            // v21: never silently skip dense — every branch gives an explicit toast + AppLog.
                            final int kfSkipped = DenseKeyframeCapture.skippedCount();
                            if (kfSaved >= 2) {
                                if (!OnDeviceDense.isAvailable()) {
                                    AppLog.event("ONDEVICE", "auto skipped: native lib unavailable map=" + id + " keyframes=" + kfSaved + " err=" + OnDeviceDense.loadErrorText());
                                    toast("已保存地图；本机稠密库不可用，无法自动生成（" + OnDeviceDense.loadErrorText() + "）");
                                } else if (!OnDeviceDenseJob.autoEnabled(MonoSlamActivity.this)) {
                                    AppLog.event("ONDEVICE", "auto skipped: auto-after-save OFF map=" + id + " keyframes=" + kfSaved);
                                    toast("已保存地图（关键帧 " + kfSaved + "）；自动稠密已关闭，可在「稠密重建」手动生成");
                                } else {
                                    AppLog.event("ONDEVICE", "auto trigger after save map=" + id + " keyframes=" + kfSaved + " images_ok skipped=" + kfSkipped);
                                    try {
                                        startActivity(new Intent(MonoSlamActivity.this, OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID, id).putExtra(OnDeviceDenseActivity.EXTRA_AUTO, true));
                                        toast("已保存并启动本机稠密（关键帧 " + kfSaved + "）…");
                                    } catch (Throwable t) {
                                        Log.w(TAG, "auto ondevice start: " + t);
                                        AppLog.event("ONDEVICE", "auto start FAILED map=" + id + " keyframes=" + kfSaved + " err=" + t);
                                        toast("已保存地图，但自动稠密启动失败：" + t);
                                    }
                                }
                            } else {
                                String why = "关键帧不足（已捕获 " + kfSaved + " < 2；跳过 " + kfSkipped + "）";
                                if (kfSkipped > 0) why += "；可稍慢扫描/回放重试";
                                AppLog.event("ONDEVICE", "auto skipped: keyframes<2 map=" + id + " keyframes=" + kfSaved + " skipped=" + kfSkipped);
                                AppLog.event("MAP", "saved_but_no_dense map=" + id + " keyframes=" + kfSaved + " skipped=" + kfSkipped);
                                toast("已保存地图，但无法生成稠密：" + why);
                            }
                        } });
                    } catch (Throwable t) {
                        Log.e(TAG, "MAP_SAVE_FAIL", t);
                        AppLog.event("MAP", "save_failed " + t);
                        runOnUiThread(new Runnable() { @Override public void run() { mSaving = false; toast("保存失败：" + t); mLastEvent = "保存失败：" + t; updateAllUi(); } });
                    }
                }
            });
        } catch (Throwable t) { mSaving = false; Log.e(TAG, "buildMapJson fail", t); toast("保存失败：" + t); }
    }

    private void open3D() {
        if (mReplayRunning) { toast("回放进行中，请稍候或先停止回放"); return; }
        try {
            if (!mTrajectoryEmpty()) {
                JSONObject map = buildMapJson("实时地图快照 · " + new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()), true);
                File f = new File(getCacheDir(), "mono_live_map.json");
                MonoMapStore.writeJsonAtomic(f, map);
                Log.i(TAG, "OPEN_3D live snapshot poses=" + map.optJSONArray("trajectory").length() + " objects=" + map.optJSONArray("objects").length());
                startActivity(new Intent(this, MonoMapViewActivity.class).putExtra(MonoMapViewActivity.EXTRA_MAP_FILE, f.getAbsolutePath()));
            } else {
                MonoMapStore.Summary s = MonoMapStore.latestSummary(this);
                if (s == null) { toast("还没有地图；请先开始 SLAM 并保存，或运行离线回放"); return; }
                startActivity(new Intent(this, MonoMapViewActivity.class).putExtra(MonoMapViewActivity.EXTRA_MAP_ID, s.id));
            }
        } catch (Throwable t) { Log.e(TAG, "open3D", t); toast("打开 3D 失败：" + t); }
    }

    private void openLatestMap() {
        MonoMapStore.Summary s = MonoMapStore.latestSummary(this);
        if (s == null) { toast("还没有已保存的地图"); return; }
        Log.i(TAG, "OPEN_LATEST_MAP id=" + s.id);
        startActivity(new Intent(this, MonoMapViewActivity.class).putExtra(MonoMapViewActivity.EXTRA_MAP_ID, s.id));
    }

    private void openLibrary() {
        if (mReplayRunning) { toast("回放进行中；请稍候或停止回放"); return; }
        startActivity(new Intent(this, WorldMapActivity.class));
    }

    /** v4.0: open the dense reconstruction page (GLES dense mesh/point-cloud viewer + dense_maps library). */
    /** v5.1: filter YOLO detections to walking-person/animal classes only (no vehicle/train/boat static false positives). */
    private static boolean isDynamicLabel(String en) {
        if (en == null) return false;
        switch (en.toLowerCase(Locale.US)) {
            case "person": case "bird": case "cat": case "dog": case "horse": case "sheep": case "cow": case "elephant": case "bear": case "zebra": case "giraffe": return true;
            default: return false;
        }
    }

    /** Pack [count,(x1,y1,x2,y2,score,classId)*count] in engine pixel coords; pad 8px; score>=0.25; person/animals only. */
    private float[] packDynamicBoxes(List<MonoYolo.Detection> dets, int srcW, int srcH, int dstW, int dstH) {
        if (dets == null || dets.isEmpty() || srcW <= 0 || srcH <= 0 || dstW <= 0 || dstH <= 0) return null;
        float sx = dstW / (float) srcW, sy = dstH / (float) srcH;
        float[] tmp = new float[1 + 24 * 7]; int n = 0;
        for (MonoYolo.Detection d : dets) {
            if (d == null || d.score < 0.25f || !isDynamicLabel(d.labelEn)) continue;
            float x1 = d.x1 * sx - 8f, y1 = d.y1 * sy - 8f, x2 = d.x2 * sx + 8f, y2 = d.y2 * sy + 8f;
            x1 = Math.max(0f, Math.min((float) dstW - 1f, x1)); y1 = Math.max(0f, Math.min((float) dstH - 1f, y1));
            x2 = Math.max(0f, Math.min((float) dstW, x2)); y2 = Math.max(0f, Math.min((float) dstH, y2));
            if (x2 - x1 < 4f || y2 - y1 < 4f) continue;
            int o = 1 + n * 7;
            tmp[o] = x1; tmp[o + 1] = y1; tmp[o + 2] = x2; tmp[o + 3] = y2; tmp[o + 4] = d.score; tmp[o + 5] = d.provider == 0 ? d.providerClassId : -1;
            n++; if (n >= 24) break;
        }
        if (n == 0) return null;
        float[] out = new float[1 + n * 7]; out[0] = n; System.arraycopy(tmp, 1, out, 1, n * 7);
        return out;
    }

    private void recreateEngineForSlamV2(String why) {
        synchronized (mEngineLock) {
            if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} mEngine = null; mEngineCalId = ""; }
        }
        if (mSlamBaBtn != null) mSlamBaBtn.setText("局部BA（实验）：" + (mSlamBaEnabled ? "开" : "关"));
        if (mSlamRelocBtn != null) mSlamRelocBtn.setText("重定位（实验）：" + (mSlamRelocEnabled ? "开" : "关"));
        if (mSlamMapBuildBtn != null) mSlamMapBuildBtn.setText("建库模式（实验）：" + (mSlamMapBuild ? "开" : "关"));
        if (mSlamMapLoadBtn != null) mSlamMapLoadBtn.setText("加载旧图重定位（实验）：" + (mSlamMapLoad ? "开" : "关"));
        Log.i(TAG, "SLAMV2_SWITCH " + why + " ba=" + mSlamBaEnabled + " reloc=" + mSlamRelocEnabled + " mapBuild=" + mSlamMapBuild + " mapLoad=" + mSlamMapLoad + " (engine reset; next frame recreates)");
        AppLog.event("SLAMV2", "toggle " + why + " baExp=" + mSlamBaEnabled + " relocExp=" + mSlamRelocEnabled + " mapBuild=" + mSlamMapBuild + " mapLoad=" + mSlamMapLoad + " -> engine reset; next frame recreates with flags; default OFF = legacy");
        toast("实验开关已更新（下次处理帧重建引擎）：局部BA=" + (mSlamBaEnabled ? "开" : "关") + " · 重定位=" + (mSlamRelocEnabled ? "开" : "关"));
        refreshMore();
    }

    private void toggleSlamBa() { mSlamBaEnabled = !mSlamBaEnabled; prefs.edit().putBoolean(P_SLAM_BA, mSlamBaEnabled).apply(); recreateEngineForSlamV2("local_ba"); }
    private void toggleSlamReloc() { mSlamRelocEnabled = !mSlamRelocEnabled; prefs.edit().putBoolean(P_SLAM_RELOC, mSlamRelocEnabled).apply(); recreateEngineForSlamV2("relocalization"); }

    private java.io.File slamMapFile() {
        java.io.File base = getExternalFilesDir(null);
        if (base == null) base = getFilesDir();
        java.io.File d = new java.io.File(base, "mono_maps");
        if (!d.isDirectory()) d.mkdirs();
        return new java.io.File(d, "slam_map.bin");
    }

    private void toggleSlamMapBuild() {
        mSlamMapBuild = !mSlamMapBuild;
        if (mSlamMapBuild) { mSlamMapLoad = false; mSlamBaEnabled = false; prefs.edit().putBoolean(P_SLAM_BA, false); }
        prefs.edit().putBoolean(P_SLAM_MAP_BUILD, mSlamMapBuild).putBoolean(P_SLAM_MAP_LOAD, mSlamMapLoad).apply();
        recreateEngineForSlamV2("map_build_mode");
    }

    private void toggleSlamMapLoad() {
        mSlamMapLoad = !mSlamMapLoad;
        if (mSlamMapLoad) { mSlamMapBuild = false; mSlamBaEnabled = false; prefs.edit().putBoolean(P_SLAM_BA, false); }
        prefs.edit().putBoolean(P_SLAM_MAP_BUILD, mSlamMapBuild).putBoolean(P_SLAM_MAP_LOAD, mSlamMapLoad).apply();
        recreateEngineForSlamV2("map_load_prior_mode");
    }

    private void saveSlamMap() {
        if (mReplayRunning || mRunning) { toast("请先结束回放/扫描，再保存当前 SLAM 地图"); return; }
        if (mSlamMapSaving) { toast("正在保存 SLAM 地图…"); return; }
        final MonoSlamEngine eng = mEngine;
        if (eng == null) { toast("还没有 SLAM 地图：请先用建库模式回放建立地图"); return; }
        final java.io.File f = slamMapFile();
        mSlamMapSaving = true;
        AppLog.event("MAP", "save requested path=" + f.getAbsolutePath() + " buildMode=" + mSlamMapBuild + " loadMode=" + mSlamMapLoad + " kf=" + mSlamKfStored + " mapPts=" + mLastMapPts);
        new Thread(new Runnable() { @Override public void run() {
            String js; long t0 = System.currentTimeMillis();
            try { js = eng.saveMap(f.getAbsolutePath()); } catch (Throwable t) { js = "{\"ok\":false,\"error\":\"exception\"}"; }
            final String fj = js; final long ms = System.currentTimeMillis() - t0;
            runOnUiThread(new Runnable() { @Override public void run() {
                mSlamMapSaving = false;
                try {
                    org.json.JSONObject o = new org.json.JSONObject(fj == null ? "{}" : fj);
                    boolean ok = o.optBoolean("ok", false);
                    String msg = ok ? ("SLAM 地图已保存：" + String.format(Locale.US, "%.1f KB", o.optLong("bytes", 0) / 1024.0) + " · keyframes=" + o.optInt("keyframes", 0) + " · map_points=" + o.optInt("map_points", 0) + " · " + ms + " ms → " + f.getAbsolutePath()) : ("保存失败：" + o.optString("error", "unknown"));
                    Log.i(TAG, "SLAM_MAP_SAVE_UI " + msg);
                    AppLog.event("MAP", "SAVED " + msg + " raw=" + fj);
                    AppLog.metric("slam_map", "saved " + (ok ? "ok " : "FAIL ") + o.optLong("bytes", 0) + " B · kf=" + o.optInt("keyframes", 0) + " · pts=" + o.optInt("map_points", 0) + " · " + ms + " ms");
                    toast(msg);
                } catch (Throwable t) { toast("保存结果解析失败：" + t); AppLog.event("MAP", "save result parse failed " + t + " raw=" + fj); }
                refreshMore();
            } });
        } }).start();
    }

    private void toggleDynamicMask() {
        mDynamicMaskEnabled = !mDynamicMaskEnabled;
        prefs.edit().putBoolean(P_DYNAMIC_MASK, mDynamicMaskEnabled).apply();
        if (mDynMaskBtn != null) mDynMaskBtn.setText("过滤走动的人（YOLO person/animal）：" + (mDynamicMaskEnabled ? "开" : "关"));
        if (mSlamBaBtn != null) mSlamBaBtn.setText("局部BA（实验）：" + (mSlamBaEnabled ? "开" : "关"));
        if (mSlamRelocBtn != null) mSlamRelocBtn.setText("重定位（实验）：" + (mSlamRelocEnabled ? "开" : "关"));
        AppLog.event("DYN", "toggle mDynamicMaskEnabled=" + mDynamicMaskEnabled + " (off/empty boxes => legacy no-mask path)");
        if (!mDynamicMaskEnabled) { mLastDynApplied = false; mLastDynBoxes = 0; mLastDynKlt = 0; }
        toast(mDynamicMaskEnabled ? "动态过滤：开（仅 person/动物框，score≥0.25；不传车辆）" : "动态过滤：关（完全走旧无 mask 行为）");
        refreshMore();
    }

    private void openDense() {
        try { closeMore(); startActivity(new Intent(this, DenseMapActivity.class)); Log.i(TAG, "OPEN_DENSE"); }
        catch (Throwable t) { Log.e(TAG, "openDense", t); toast("打开稠密地图失败：" + t); }
    }

    /** v4.0: export the latest saved map that has captured keyframes as a host reconstruction ZIP. */
    private void exportLatestDenseBundle() {
        if (mReplayRunning) { toast("回放进行中；请稍候或停止回放"); return; }
        String mapId = null; JSONObject ki = null;
        try { for (MonoMapStore.Summary sm : MonoMapStore.listMaps(this)) { JSONObject k = DenseMapStore.keyframeInfo(this, sm.id); if (k.optInt("images_on_disk", 0) > 0) { mapId = sm.id; ki = k; break; } } } catch (Throwable ignored) {}
        if (mapId == null) { toast("还没有带关键帧的地图：请先跑 v4 离线回放或 live 跟踪并保存地图（自动采集真实关键帧）"); return; }
        final String id = mapId; final JSONObject kinfo = ki;
        Log.i(TAG, "DENSE_BUNDLE_REQUEST map=" + id + " kf=" + kinfo.optInt("images_on_disk", 0));
        ioExec.execute(new Runnable() { @Override public void run() {
            final File zip = DenseMapStore.exportBundle(getApplicationContext(), id);
            runOnUiThread(new Runnable() { @Override public void run() {
                if (zip == null) { toast("导出稠密重建包失败"); return; }
                Log.i(TAG, "DENSE_BUNDLE_EXPORTED map=" + id + " path=" + zip.getAbsolutePath() + " bytes=" + zip.length() + " keyframes=" + kinfo.optInt("images_on_disk", 0));
                try {
                    LinearLayout box = new LinearLayout(MonoSlamActivity.this); box.setOrientation(LinearLayout.VERTICAL); box.setPadding(MonoUi.dp(MonoSlamActivity.this, 16), MonoUi.dp(MonoSlamActivity.this, 8), MonoUi.dp(MonoSlamActivity.this, 16), 0);
                    TextView tv = MonoUi.text(MonoSlamActivity.this, "稠密重建包 ZIP 已生成：\n" + zip.getAbsolutePath() + "\n\n" + String.format(Locale.US, "%.2f MB", zip.length() / 1048576.0) + " · 真实关键帧 " + kinfo.optInt("images_on_disk", 0) + " 张 + dense_keyframes.json + map.json + map.ply + map_points.csv + calibration.json + README_DENSE_RECON.md\n\n下一步：分享/Pull 到 PC 用 host TSDF + Marching Cubes 重建（task25/26），再把 dense_maps/<id>/ 导入「稠密地图」；手机端不实时生成 mesh。", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
                    tv.setLineSpacing(MonoUi.dp(MonoSlamActivity.this, 2), 1.13f); box.addView(tv);
                    new AlertDialog.Builder(MonoSlamActivity.this, android.R.style.Theme_Material_Dialog_Alert).setTitle("导出成功 · 稠密重建包").setView(box).setNegativeButton("关闭", null)
                            .setPositiveButton("分享 ZIP", new DialogInterface.OnClickListener() { @Override public void onClick(DialogInterface d, int w) {
                                try {
                                    Uri uri = XunjingFileProvider.uriForFile(MonoSlamActivity.this, zip);
                                    Intent send = new Intent(Intent.ACTION_SEND); send.setType("application/zip"); send.putExtra(Intent.EXTRA_STREAM, uri);
                                    send.setClipData(android.content.ClipData.newUri(getContentResolver(), "稠密重建包", uri)); send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
                                    startActivity(Intent.createChooser(send, "分享稠密重建包 ZIP"));
                                } catch (Throwable t) { toast("分享失败：" + t); }
                            } }).show();
                } catch (Throwable t) { toast("导出成功：" + zip.getAbsolutePath()); }
                updateAllUi();
            } });
        } });
    }

    /** v3.0: open the spatial map / A* navigation page (live snapshot, latest saved map, or synthetic room). */
    private void openSpatial(boolean synthetic) {
        if (mReplayRunning) { toast("回放进行中；请稍候或停止回放"); return; }
        try {
            closeMore();
            if (synthetic) {
                startActivity(new Intent(this, SpatialMapActivity.class).putExtra(SpatialMapActivity.EXTRA_SYNTHETIC, true));
                return;
            }
            if (!mTrajectoryEmpty()) {
                JSONObject map = buildMapJson("实时空间快照 · " + new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()), true);
                File f = new File(getCacheDir(), "mono_live_spatial.json");
                MonoMapStore.writeJsonAtomic(f, map);
                startActivity(new Intent(this, SpatialMapActivity.class).putExtra(SpatialMapActivity.EXTRA_MAP_FILE, f.getAbsolutePath()));
                Log.i(TAG, "OPEN_SPATIAL live snapshot poses=" + map.optJSONArray("trajectory").length() + " points=" + map.optJSONArray("map_points").length());
            } else {
                MonoMapStore.Summary s = MonoMapStore.latestSummary(this);
                if (s == null) { toast("还没有地图；请先保存地图，或用「合成房间自检」"); return; }
                startActivity(new Intent(this, SpatialMapActivity.class).putExtra(SpatialMapActivity.EXTRA_MAP_ID, s.id));
            }
        } catch (Throwable t) { Log.e(TAG, "openSpatial", t); toast("打开空间导航失败：" + t); }
    }

    private void toggleVoPerfMode() {
        if (mReplayRunning) { toast("回放运行中；结束后再切换 VO 模式"); return; }
        mVoPerfMode = mVoPerfMode == 0 ? 1 : 0;
        prefs.edit().putBoolean(P_VO_PERF_SPEED, mVoPerfMode == 0).apply();
        final int mode = mVoPerfMode;
        camHandler.post(new Runnable() { @Override public void run() { synchronized (mEngineLock) { if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} mEngine = null; mEngineCalId = ""; } } } });
        resetSlamState("vo_perf_mode_switch");
        Log.i(TAG, "VO_MODE_SWITCH mode=" + (mode == 0 ? "speed" : "accuracy") + " replay=" + mReplayMode + " nextPreset=" + (mode == 0 ? (mReplayMode ? 3 : 0) : (mReplayMode ? 1 : 4)));
        toast(mode == 0 ? "VO 配置：速度优先（默认）" : "VO 配置：精度优先");
        refreshMore();
    }

    private void toggleYoloEnabled() {
        mYoloEnabled = !mYoloEnabled;
        prefs.edit().putBoolean(P_YOLO_ENABLED_V21, mYoloEnabled).apply();
        Log.i(TAG, "YOLO_ENABLED " + mYoloEnabled);
        toast(mYoloEnabled ? "YOLO 语义检测：开" : "YOLO 语义检测：关（省 CPU；SLAM 继续）");
        refreshMore();
    }

    private void openStudio() {
        try { startActivity(new Intent(this, StudioActivity.class)); } catch (Throwable t) { toast("无法打开 Studio：" + t); }
    }

    private void openLegacy(Class<?> cls) {
        try { startActivity(new Intent(this, cls)); } catch (Throwable t) { toast("无法打开 " + cls.getSimpleName() + "：" + t); }
    }

    private void toggleCalibrationScheme() {
        if (mReplayMode) { toast("离线回放固定使用 EuRoC 标定；返回实时后可切换"); return; }
        mUseEmuCalib = !mUseEmuCalib;
        prefs.edit().putBoolean(P_EMU_CAL, mUseEmuCalib).apply();
        if (mSelectedEntry != null) {
            mCal = mUseEmuCalib ? MonoCalibration.forEmulator(mSelectedEntry, mAnalysisW, mAnalysisH) : MonoCalibration.forMi8se(this, mAnalysisW, mAnalysisH);
        }
        Log.i(TAG, "CALIB_SCHEME_SWITCH emu_debug=" + mUseEmuCalib + " scheme=" + mCal.scheme + " id=" + mCal.calibrationId + " warning=" + mCal.warning);
        camHandler.post(new Runnable() { @Override public void run() { synchronized (mEngineLock) { if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} mEngine = null; mEngineCalId = ""; } } } });
        resetSlamState("calibration_scheme_switch");
        toast(mUseEmuCalib ? "已切换：模拟器调试内参（非标定；仅调试）" : "已切换：Mi 8 SE cam0 内参");
        refreshMore();
    }

    // =====================================================================
    // More helpers / refresh
    // =====================================================================

    private void openMore() {
        if (mMoreOpen) return;
        mMoreOpen = true;
        applyOverlayVisibility();
        if (mMoreScroll != null) mMoreScroll.scrollTo(0, 0);
        closeCamera();
        refreshMore(); hideLongNotes(mMoreScroll);
        AppLog.event("UI", "open More");
        Log.i(TAG, "MORE_OPEN");
    }

    private void closeMore() {
        if (!mMoreOpen) return;
        mMoreOpen = false;
        applyOverlayVisibility();
        if (mReplayMode) { mReplayImage.setVisibility(View.VISIBLE); mTextureView.setVisibility(View.GONE); }
        else if (!mShowGuide && !mShowPerm) { ensureCameraFlow(); }
        refreshMore();
    }

    private void refreshMore() {
        if (mMorePanel == null) return;
        if (mDynMaskBtn != null) mDynMaskBtn.setText("过滤走动的人（YOLO person/animal）：" + (mDynamicMaskEnabled ? "开" : "关"));
        if (mSlamBaBtn != null) mSlamBaBtn.setText("局部BA（实验）：" + (mSlamBaEnabled ? "开" : "关"));
        if (mSlamRelocBtn != null) mSlamRelocBtn.setText("重定位（实验）：" + (mSlamRelocEnabled ? "开" : "关"));
        if (mSlamMapBuildBtn != null) mSlamMapBuildBtn.setText("建库模式（实验）：" + (mSlamMapBuild ? "开" : "关"));
        if (mSlamMapLoadBtn != null) mSlamMapLoadBtn.setText("加载旧图重定位（实验）：" + (mSlamMapLoad ? "开" : "关"));
        if (mSlamMapStateText != null) {
            java.io.File mf = slamMapFile(); long sz = mf.isFile() ? mf.length() : 0;
            mSlamMapStateText.setText("SLAM 地图：" + (sz > 0 ? (String.format(Locale.US, "%.1f KB", sz / 1024.0) + " @ " + mf.getAbsolutePath()) : "未保存 / " + mf.getAbsolutePath()) + "\n建库=" + (mSlamMapBuild ? "开" : "关") + " · 加载旧图=" + (mSlamMapLoad ? "开" : "关") + (mMapLoaded ? (" · 已载入 prior: landmarks=" + mMapLoadedLm + " KFs=" + mMapLoadedKf + " · prior reloc " + mPriorOkTotal + "/" + mPriorAttTotal + " · recoveries=" + mMapRecoveries) : ""));
        }
        // camera spinner
        if (mCamSpinner != null && mCamAdapter != null) {
            mCamSpinnerUpdating = true;
            if (mCamAdapter.getCount() != mCams.size()) {
                mCamAdapter.clear();
                for (CameraCatalog.Entry e : mCams) mCamAdapter.add("CAM " + e.cameraId + " · " + CameraRanking.facingName(e.candidate.facing) + " · " + CameraRanking.levelName(e.candidate.hardwareLevel));
                mCamAdapter.notifyDataSetChanged();
                if (!mCams.isEmpty()) mCamSpinner.setSelection(Math.min(mCamIndex, mCams.size() - 1), false);
            }
            mCamSpinnerUpdating = false;
        }
        // YOLO info (v3.1 hybrid / selectable modes)
        final String[] activeModels = {
                "COCO-320(80类, conf .35) + OIV7-320(new_indoor 29, conf .25), 顺序双 handle",
                "COCO-320 · 全部 80 类 · conf .35 / iou .45（通用模式；恢复 bus/person）",
                "OIV7-320 · 仅 new_indoor 29 · conf .25 / iou .45 · native indoor_filter=3",
                "OIV7-416 · core107（Java allowlist）· conf .25 / iou .45 · v3.0 单模型对照"};
        String y = "当前模式：" + MonoYolo.modeShort(mYoloMode) + " [" + MonoYolo.modeKey(mYoloMode) + "] · " + MonoYolo.modeName(mYoloMode) + "\n"
                + "模型：" + activeModels[mYoloMode] + (mYoloReady ? " · OpenCV DNN · 已就绪" : (mYoloLoading ? " · 加载/切换中…" : " · 未就绪 / 加载失败")) + "\n"
                + "状态：" + mYoloStatus + " · 异步（独立 YOLO 线程，不阻塞 VO）· 实时每 " + YOLO_STRIDE_LIVE + " 帧 / 回放每 " + YOLO_STRIDE_REPLAY + " 帧提交；hybrid 两个 handle 顺序执行\n"
                + "最近推理：" + String.format(Locale.US, "%.0f ms", mYoloLastMs) + "（pre " + String.format(Locale.US, "%.0f", mYoloLastPre) + " / fwd " + String.format(Locale.US, "%.0f", mYoloLastFwd) + " / post " + String.format(Locale.US, "%.0f", mYoloLastPost) + "）· 运行 " + mYoloRuns + " 次 · 累计 " + mYoloDetsTotal + " 框\n"
                + "最近检出：" + (mYoloLastClasses.isEmpty() ? "（无）" : mYoloLastClasses) + (mYoloLastError.isEmpty() ? "" : " · 错误：" + mYoloLastError) + "\n"
                + "颜色/标签：canonical 固定类色（COCO80→OIV7 同义 id；2D 框/3D 点/对象/图例/map 同源）· 对象入库门槛：COCO≥0.45 / OIV7新类≥0.30（已拒绝 " + mRejectedLowConf + " 次）\n"
                + "Host 对照（task21，非 Android）：混合 mAP50 .4642/.4722 > OIV7-416 .4151 > COCO .3499（统一室内37类）；Android 仅记录真实检出/延迟/PSS，不声称 Android mAP。\n"
                + (mYoloReady ? ("引擎 " + safeYoloVersion() + " · hybrid 顺序双模型：异步后台，不阻塞 VO") : "");
        mMoreYoloInfo.setText(y);
        if (mYoloModeInfo != null) mYoloModeInfo.setText("当前：" + MonoYolo.modeShort(mYoloMode) + " [" + MonoYolo.modeKey(mYoloMode) + "] · " + MonoYolo.modeConf(mYoloMode) + " · " + MonoYolo.modeAllowlist(mYoloMode));
        if (mYoloModeBtns != null) for (int mi = 0; mi < mYoloModeBtns.length; mi++) mYoloModeBtns[mi].setText((mi == mYoloMode ? "● " : "○ ") + MonoYolo.MODE_SHORT[mi]);
        String testInfo = !mYoloCompareSummary.isEmpty() ? ("模式对比（bus/客厅/书架 × 混合·COCO·OIV7-416·OIV7新类）已完成；摘要见弹窗/logcat YOLO_COMPARE\n" + mYoloCompareSummary) : (mYoloTestSummary.isEmpty() ? "测试图：尚未运行（点击下方按钮用真实样例图触发当前模型模式；会显示 2D 框/中文英文标签/置信度/类色；客厅+书架对比与 bus 对比见「对比模式」）" : mYoloTestSummary);
        mMoreTestInfo.setText(testInfo);
        // objects
        StringBuilder ob = new StringBuilder();
        synchronized (mObjLock) {
            if (mObjects.isEmpty()) ob.append("尚无对象。开始 TRACKING 并检出对象后自动生成；可用「YOLO 测试图」或「离线回放」验证真实检测。");
            else {
                int i = 0;
                for (SemObject o : mObjects.values()) {
                    if (i++ >= 12) { ob.append("… 共 ").append(mObjects.size()).append(" 个对象"); break; }
                    ob.append("#").append(o.id).append(" ").append(o.classZh).append(" / ").append(o.classEn).append(String.format(Locale.US, "  score %.2f  conf %.2f  hits %d  points %d", o.score, o.confidence, o.hits, o.numPoints))
                            .append("\n   关联=").append(o.association).append("  center=[").append(String.format(Locale.US, "%.2f,%.2f,%.2f", o.center[0], o.center[1], o.center[2])).append("]  frames ").append(o.firstFrame).append("–").append(o.lastFrame).append("\n");
                }
            }
        }
        mMoreObjects.setText(ob.toString());
        // stats
        long dur = mSlamStartMs > 0 ? Math.max(0, (System.currentTimeMillis() - mSlamStartMs)) : 0;
        float trRate = mTotalFrames > 0 ? mTrackingFrames * 100f / mTotalFrames : 0f;
        mMoreStats.setText("帧处理 " + mTotalFrames + " · TRACKING " + mTrackingFrames + String.format(Locale.US, " (%.0f%%)", trRate) + " · 位姿 " + mTotalPoses + " · LOST " + mTotalLost + " · 自动重置 " + mLastResets + "\n"
                + "VO 平均 " + String.format(Locale.US, "%.1f ms", mAvgVoMs) + " · 端到端延迟 " + String.format(Locale.US, "%.0f ms", mAvgLatencyMs) + " · VO FPS " + String.format(Locale.US, "%.1f", mVoFps) + " · 位姿 " + String.format(Locale.US, "%.1f Hz", mPoseHz) + " · GLES " + String.format(Locale.US, "%.1f fps", mGlFps) + "\n"
                + "初始化：firstTrackFrame=" + mFirstTrackFrame + " · 当前 initAttempt=" + mLastInitAttempt + " · initRestarts=" + mLastInitRestarts + " · parallax=" + String.format(Locale.US, "%.1f px", mLastInitParallax) + "\n"
                + "特征 " + mLastTracked + " · PnP inlier " + mLastInliers + " · 地图点 " + mLastMapPts + "（全量上限 12000 " + (mMapPtsVol == null ? 0 : mMapPtsVol.length / 6) + "）· 语义点 " + semanticPointCount() + " · 对象 " + objectCount() + " · 轨迹 " + trajCount() + "\n"
                + "耗时/状态：IDLE→初始化→跟踪；当前 " + MonoSlamEngine.stateName(mLastState) + (mReplayMode ? " · 离线回放" : " · 实时相机") + " · 运行 " + (mRunning ? "是" : "否") + " · 会话时长 " + String.format(Locale.US, "%.1f s", dur / 1000.0) + "\n"
                + "最近事件：" + mLastEvent + "\n"
                + (mLastSavedMapId.isEmpty() ? "最近保存：—" : "最近保存地图：" + mLastSavedMapId) + "\n"
                + "保存目录：" + MonoMapStore.mapsDir(this).getAbsolutePath());
        // camera / calib
        StringBuilder cb = new StringBuilder();
        cb.append("相机：").append(mCams.isEmpty() ? "（未枚举）" : ("共 " + mCams.size() + " 个可用 · 当前 " + (mSelectedEntry == null ? "?" : ("ID " + mSelectedEntry.cameraId + " · " + CameraRanking.facingName(mSelectedEntry.candidate.facing) + " · " + CameraRanking.levelName(mSelectedEntry.candidate.hardwareLevel))))).append("\n");
        cb.append("分析 YUV：").append(mReplayMode ? "752×480 (EuRoC)" : (mAnalysisW + "×" + mAnalysisH)).append(" · 预览：").append(mPreviewSize == null ? "—" : (mPreviewSize.getWidth() + "×" + mPreviewSize.getHeight())).append(" · sensorOrient ").append(mSensorOrient).append("（raw YUV 不旋转）\n");
        cb.append("内参方案：").append(mCal.scheme).append(" · ").append(mCal.calibrationId).append("\n  fx=").append(String.format(Locale.US, "%.5f", mCal.fx)).append(" fy=").append(String.format(Locale.US, "%.5f", mCal.fy)).append(" cx=").append(String.format(Locale.US, "%.5f", mCal.cx)).append(" cy=").append(String.format(Locale.US, "%.5f", mCal.cy)).append("\n  D=").append(Arrays.toString(mCal.dist)).append("\n  来源：").append(mCal.source).append("\n");
        if (!mCal.warning.isEmpty()) cb.append("  ⚠ ").append(mCal.warning).append("\n");
        cb.append("YUV 可用尺寸：").append(mYuvSizesText.isEmpty() ? "—" : mYuvSizesText).append("\n");
        cb.append("预览可用尺寸：").append(mPreviewSizesText.isEmpty() ? "—" : mPreviewSizesText).append("\n");
        cb.append("K 缩放：u'=(u+0.5)*sx-0.5, sx=w/4032；v'=(v+0.5)*sy-0.5, sy=h/3024；fx'=fx*sx, fy'=fy*sy（Mi8SE cam0 raw K/D）\n");
        cb.append("内参方案切换：" + (mUseEmuCalib ? "当前=模拟器调试内参（非标定，仅调试）" : "当前=Mi 8 SE cam0（默认）") + "（离线回放固定 EuRoC）");
        mMoreCamInfo.setText(cb.toString());
        // replay info
        StringBuilder rb = new StringBuilder();
        if (mReplayMode) {
            rb.append("状态：").append(mReplayDone ? "回放完成" : (mReplayRunning ? "回放中" : "已停止")).append(" · 帧 ").append(mReplayProcessed).append("/").append(mReplayTotal).append(" · 已用时 ").append(String.format(Locale.US, "%.1f s", mReplayElapsedMs / 1000.0)).append(" · 回放处理 ").append(String.format(Locale.US, "%.1f fps", mReplayFps)).append(" · 位姿 ").append(mReplayPoseCount).append("\n").append(mReplaySummary);
        } else {
            rb.append("未在回放。点击下方按钮：关闭相机 → 用内置 EuRoC 帧走同一 JNI VO/GLES/YOLO/对象关联/保存管线 → 结束自动保存地图。");
            if (mReplayDone) rb.append("\n").append(mReplaySummary);
        }
        mMoreReplayInfo.setText(rb.toString());
        // diag
        StringBuilder dg = new StringBuilder();
        dg.append("engine: ").append(MonoCalibrationVersion()).append("\n");
        try { dg.append("engine config: ").append(mEngine == null ? "（尚未创建；首帧创建）" : mEngine.info()).append("\n"); } catch (Throwable t) { dg.append("engine info: ").append(t).append("\n"); }
        dg.append("vo: mono_vo 1.1.0 (self-developed, task-15) · pure C++17/OpenCV · 0 IMU · T_wc · scale=relative_unit\n");
        dg.append("yolo: ").append(safeYoloVersion()).append(" · mode=").append(MonoYolo.modeKey(mYoloMode)).append(" (").append(MonoYolo.modeShort(mYoloMode)).append(") · ").append(mYoloReady ? "loaded" : "not loaded").append(" · handles=").append(mYolo != null ? mYolo.handleCount() : 0).append(" · labels/colors=canonical catalog (COCO80→OIV7 ids)\n");
        dg.append("calibration: ").append(mCal.scheme).append(" · ").append(mCal.calibrationId).append("\n");
        dg.append("yuv raw orientation: sensorOrient=").append(mSensorOrient).append(" · preview upright via TextureView; overlay raw→view mapping(").append(mSensorOrient).append(")\n");
        dg.append("imu: NOT USED in MonoSlamActivity (no SensorManager / ImuCapture references in main flow)\n");
        dg.append("permissions: CAMERA (runtime) + HIGH_SAMPLING_RATE_SENSORS (kept for v1 Studio only; unused here); no network/storage/location/mic/QUERY_ALL_PACKAGES\n");
        dg.append("saved maps: ").append(MonoMapStore.listMaps(this).size()).append(" · dir=").append(MonoMapStore.mapsDir(this).getAbsolutePath()).append("\n");
        dg.append("dense: keyframes_staged=").append(DenseKeyframeCapture.pendingCount()).append(" · builtin_demo=").append(DenseMapStore.hasBuiltin(this)).append(" · dense_maps=").append(DenseMapStore.denseRoot(this).getAbsolutePath()).append(" · App does NOT build dense mesh on-device (host TSDF+MC)\n");
        dg.append("threads: camera HandlerThread (VO) · single YOLO executor · replay executor · io executor · GL render thread\n");
        dg.append("input frames: Camera2 ImageReader YUV_420_888 → Y plane (raw, no rotation) → native; YOLO uses colour I420 every 8th live frame / sampled replay image\n");
        dg.append("non-goals: no loop closure / global BA / metric scale / IMU fusion / online calibration\n");
        dg.append("assumptions/limits: monocular relative scale; auto-reset changes world frame; Mi 8 SE physical device not tested in this environment; emulator virtual camera may lack parallax (INITIALIZING is expected).");
        if (mMorePerf != null) {
            String gls = ""; try { gls = mGlOverlay == null ? "" : mGlOverlay.getPerfSummary(); } catch (Throwable ignored) {}
            mMorePerf.setText("模型模式：" + MonoYolo.modeShort(mYoloMode) + " (" + MonoYolo.modeKey(mYoloMode) + ") · " + MonoYolo.modeConf(mYoloMode) + "\n" + "VO 模式：" + (mVoPerfMode == 0 ? "速度优先（默认）" : "精度优先") + " · replay preset=" + (mVoPerfMode == 0 ? "3 speed" : "1 EuRoC") + " · live preset=" + (mVoPerfMode == 0 ? "0 live-speed" : "4 live-accuracy") + "\n"
                    + "YOLO：" + (mYoloEnabled ? "开" : "关") + " · 线程优先级：camera/replay URGENT_DISPLAY(-8)，YOLO BACKGROUND(10)；YUV/gray 缓冲复用；回放预览每 2 帧；无每帧 UI post\n"
                    + mPerf.summary() + (gls.isEmpty() ? "" : "\n" + gls));
        }
        if (mPerfModeBtn != null) mPerfModeBtn.setText("VO 模式：" + (mVoPerfMode == 0 ? "速度优先（默认）" : "精度优先"));
        if (mYoloToggleBtn != null) mYoloToggleBtn.setText("YOLO 检测：" + (mYoloEnabled ? "开" : "关"));
        mMoreDiag.setText(dg.toString());
    }

    // =====================================================================
    // Scene for GLES PiP
    // =====================================================================

    private void updateScene() {
        if (mGlOverlay == null || mHudView == null) return;
        if (mTrajectoryEmpty()) { mGlOverlay.setScene(null); return; }
        try {
            JSONObject map = buildMapJson("", false);
            Mono3DScene sc = Mono3DScene.fromMapJson(map);
            mGlOverlay.setScene(sc);
        } catch (Throwable t) { Log.w(TAG, "updateScene: " + t); }
    }

    // =====================================================================
    // Offline real EuRoC replay (same JNI VO/YOLO pipeline)
    // =====================================================================

    private static final String REPLAY_ASSET_DIR = "mono/replay_euroc_mh01";

    private File prepareReplayDir() throws Exception {
        File dir = new File(new File(getFilesDir(), "mono"), "replay_euroc_mh01");
        if (!dir.exists()) dir.mkdirs();
        File meta = new File(dir, "replay.json");
        int existing = 0;
        File[] cur = dir.listFiles(); if (cur != null) for (File f : cur) if (f.getName().endsWith(".jpg")) existing++;
        if (!meta.isFile() || existing < 120) {
            String[] names = getAssets().list(REPLAY_ASSET_DIR);
            if (names == null || names.length == 0) throw new IllegalStateException("replay assets missing");
            for (String n : names) {
                InputStream in = getAssets().open(REPLAY_ASSET_DIR + "/" + n);
                File out = new File(dir, n);
                if (out.isFile() && out.length() > 0) { in.close(); continue; }
                FileOutputStream fos = new FileOutputStream(out); byte[] buf = new byte[65536]; int r;
                try { while ((r = in.read(buf)) > 0) fos.write(buf, 0, r); fos.flush(); } finally { fos.close(); in.close(); }
            }
            Log.i(TAG, "REPLAY_PREP copied assets to " + dir.getAbsolutePath());
        }
        return dir;
    }

    private void startReplay() {
        if (mReplayRunning) { toast("回放已在运行"); return; }
        if (mShowGuide || mShowPerm) return;
        if (mYoloLoading) toast("YOLO 仍在加载；回放检测将在就绪后进行");
        // remember live config for return
        if (mSelectedEntry != null) mLastLiveEntry = mSelectedEntry;
        mShowGuide = false; mShowPerm = false; mMoreOpen = false;
        mMorePanel.setVisibility(View.GONE);
        mReplayMode = true; mReplayDone = false; mReplayRunning = true; mReplayAbort = false;
        mReplayIndex = 0; mReplayTotal = 0; mReplayProcessed = 0; mReplayPoseCount = 0; mReplayElapsedMs = 0; mReplayFps = 0; mReplaySummary = "";
        mRunning = false; mStartedOnce = false; mLastState = -1; mLastPoseValid = false;
        mTotalFrames = 0; mTrackingFrames = 0; mTotalPoses = 0; mTotalLost = 0; mTotalResets = 0; mFirstTrackFrame = -1; mLastTracked = 0; mLastMapPts = 0; mLastInliers = 0; mLastResets = 0;
        mLastProcessMs = 0; mAvgVoMs = 0; mAvgLatencyMs = 0; mVoFps = 0; mPoseHz = 0; mWinStartNs = 0; mWinFrames = 0; mWinPoses = 0; mSlamStartMs = 0; mLastPoseUtc = 0;
        mPerf.reset();
        WorldStore.clearPendingPeople();
        synchronized (mTrajLock) { mTrajectory.clear(); }
        synchronized (mObjLock) { mObjects.clear(); mPointClass.clear(); mNextObjId = 1; }
        mMapPtsVol = new float[0]; mLastRwc = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1}; mLastTwc = new float[3];
        mLastBoxes = Collections.emptyList(); mYoloRuns = 0; mYoloDetsTotal = 0; mYoloLastClasses = ""; mYoloLastMs = 0; mYoloTestSummary = ""; mRejectedLowConf = 0;
        mLastEvent = "离线回放：EuRoC MH_01 真实单目帧（同一 JNI VO/YOLO 管线）";
        mHudView.setDetections(Collections.<MonoYolo.Detection>emptyList(), 752, 480, -1);
        mGlOverlay.setPoints(new float[0], new int[0], new float[0]);
        mGlOverlay.setScene(null);
        mPreviewFrame.setVisibility(View.VISIBLE);
        mGuideOverlay.setVisibility(View.GONE); mPermOverlay.setVisibility(View.GONE);
        mTextureView.setVisibility(View.GONE); mReplayImage.setVisibility(View.VISIBLE); mReplayImage.setImageBitmap(null);
        mPreviewFrame.setAspect(752, 480);
        mPlaceholder.setVisibility(View.GONE);
        mOverlayW = 0; mOverlayH = 0;
        try { mGlOverlay.onResume(); } catch (Throwable ignored) {}
        closeCamera();
        Log.i(TAG, "REPLAY_START source=EuRoC MH_01_easy cam0 120 frames 752x480 (real grayscale frames) — same JNI mono_vo + YOLO");
        DenseKeyframeCapture.begin(this, "replay");
        AppLog.event("REPLAY", "start EuRoC MH01 120 frames 752x480 cal=euroc_mh01_cam0");
        updateAllUi();
        replayExec.execute(new Runnable() { @Override public void run() { replayLoop(); } });
    }

    private void replayLoop() {
        android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_URGENT_DISPLAY);
        final long startNs = SystemClock.elapsedRealtimeNanos();
        mReplayStartMs = System.currentTimeMillis();
        int processed = 0;
        try {
            // ensure camera thread has finished and old engine closed before taking ownership
            final CountDownLatch latch = new CountDownLatch(1);
            camHandler.post(new Runnable() { @Override public void run() {
                closeCameraInternalNoGen();
                synchronized (mEngineLock) { if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} mEngine = null; mEngineCalId = ""; } }
                latch.countDown();
            } });
            latch.await(3, TimeUnit.SECONDS);
            File dir = prepareReplayDir();
            JSONObject meta = new JSONObject(MonoMapStore.readText(new File(dir, "replay.json")));
            int W = meta.optInt("width", 752), H = meta.optInt("height", 480);
            JSONArray fr = meta.getJSONArray("frames");
            mReplayTotal = fr.length();
            JSONArray dj = meta.optJSONArray("dist");
            double[] dd = new double[dj == null ? 0 : dj.length()];
            for (int i = 0; i < dd.length; i++) dd[i] = dj.optDouble(i);
            MonoCalibration rc = MonoCalibration.forReplay(W, H, meta.optDouble("fx", 458.654), meta.optDouble("fy", 457.296), meta.optDouble("cx", 367.215), meta.optDouble("cy", 248.375), dd, "euroc_mh01_cam0", "EuRoC MH_01_easy cam0 (752×480) real frames; EuRoC calibration; offline replay only");
            mCal = rc;
            Log.i(TAG, "REPLAY_CALIB " + rc.shortLabel() + " D=" + Arrays.toString(dd));
            // v2.1 replay decode prefetch (task-19): a producer thread decodes real EuRoC JPEGs
            // (BitmapFactory RGB_565 → gray) 2-3 frames ahead into a bounded queue while the VO
            // consumer thread runs mono_vo on every real frame. VO still processes every frame;
            // preview setImageBitmap is throttled to every 2nd frame. No frame is duplicated or
            // interpolated. Producer runs at default priority (VO/replay consumer at URGENT_DISPLAY,
            // YOLO at BACKGROUND) so on the 2-vCPU AVD decode overlaps VO rather than delaying it.
            final ArrayBlockingQueue<ReplayFrame> replayQ = new ArrayBlockingQueue<>(3);
            final AtomicBoolean producerStop = new AtomicBoolean(false);
            final JSONArray framesArr = fr;
            Thread replayProducer = new Thread(new Runnable() {
                @Override public void run() {
                    android.os.Process.setThreadPriority(android.os.Process.THREAD_PRIORITY_DEFAULT);
                    BitmapFactory.Options bo = new BitmapFactory.Options(); bo.inPreferredConfig = Bitmap.Config.RGB_565;
                    int[] px = null;
                    for (int pi = 0; pi < framesArr.length() && !producerStop.get() && !mReplayAbort && mReplayRunning; pi++) {
                        JSONObject pf = framesArr.optJSONObject(pi);
                        if (pf == null) continue;
                        final long dT0 = SystemClock.elapsedRealtimeNanos();
                        File pim = new File(dir, pf.optString("file", ""));
                        Bitmap pbmp = BitmapFactory.decodeFile(pim.getAbsolutePath(), bo);
                        if (pbmp == null) { mPerf.add("replay_decode_fail", 1); continue; }
                        int pw = pbmp.getWidth(), ph = pbmp.getHeight();
                        if (px == null || px.length != pw * ph) px = new int[pw * ph];
                        pbmp.getPixels(px, 0, pw, 0, 0, pw, ph);
                        byte[] pgray = new byte[pw * ph];
                        for (int k = 0; k < px.length; k++) {
                            int p = px[k]; int r = (p >> 16) & 255, g = (p >> 8) & 255, b = p & 255;
                            pgray[k] = (byte) ((r * 77 + g * 150 + b * 29) >> 8);
                        }
                        mPerf.add("replay_decode", (SystemClock.elapsedRealtimeNanos() - dT0) / 1e6);
                        ReplayFrame rfr = new ReplayFrame();
                        rfr.gray = pgray; rfr.bmp = pbmp; rfr.index = pi; rfr.w = pw; rfr.h = ph;
                        rfr.path = pim.getAbsolutePath(); rfr.ts = pf.optLong("ts_ns", 0);
                        try { replayQ.put(rfr); } catch (InterruptedException ie) { break; }
                    }
                }
            }, "mono-replay-decode");
            replayProducer.start();
            for (int i = 0; i < mReplayTotal; i++) {
                if (mReplayAbort || !mReplayRunning) break;
                final long waitT0 = SystemClock.elapsedRealtimeNanos();
                ReplayFrame rf;
                try { rf = replayQ.poll(3, TimeUnit.SECONDS); } catch (InterruptedException ie) { rf = null; }
                if (rf == null) break;
                mPerf.add("replay_queue_wait", (SystemClock.elapsedRealtimeNanos() - waitT0) / 1e6);
                final Bitmap bmp = rf.bmp;
                final int iw = rf.w, ih = rf.h;
                // Preview display is throttled to every 2nd processed frame (VO still processes every real frame).
                if ((rf.index & 1) == 0 || rf.index == mReplayTotal - 1) {
                    final int idx = rf.index;
                    runOnUiThread(new Runnable() { @Override public void run() {
                        if (mReplayRunning || mReplayDone) {
                            long pT0 = SystemClock.elapsedRealtimeNanos();
                            mReplayImage.setImageBitmap(bmp); mReplayIndex = idx;
                            mPerf.add("replay_preview_ui", (SystemClock.elapsedRealtimeNanos() - pT0) / 1e6);
                        }
                    } });
                }
                final long frameT0 = SystemClock.elapsedRealtimeNanos();
                processFrame(rf.gray, null, iw, ih, rf.ts, frameT0, rf.path);
                processed++; mReplayIndex = rf.index + 1; mReplayProcessed = processed;
                mPerf.add("replay_loop_frame", (SystemClock.elapsedRealtimeNanos() - frameT0) / 1e6);
            }
            producerStop.set(true);
            replayProducer.interrupt();
            try { replayProducer.join(700); } catch (InterruptedException ignored) {}
            replayQ.clear();
            // wait for async YOLO jobs (all queued detections must update objects before map save)
            long w0 = SystemClock.elapsedRealtime();
            while (mYoloPending.get() > 0 && SystemClock.elapsedRealtime() - w0 < 20000) { try { Thread.sleep(60); } catch (InterruptedException ignored) {} }
            long elapsedNs = SystemClock.elapsedRealtimeNanos() - startNs;
            mReplayElapsedMs = elapsedNs / 1_000_000L;
            mReplayProcessed = processed;
            mReplayFps = elapsedNs > 0 ? (float) (processed * 1e9 / elapsedNs) : 0;
            if (mReplayAbort) {
                Log.i(TAG, "REPLAY_ABORTED processed=" + processed);
                runOnUiThread(new Runnable() { @Override public void run() { returnToLiveFromReplay(); } });
                return;
            }
            final int fprocessed = processed;
            Log.i(TAG, "REPLAY_DONE processed=" + processed + " poses=" + mTotalPoses + " trackingFrames=" + mTrackingFrames + " elapsedMs=" + mReplayElapsedMs + " replayFps=" + String.format(Locale.US, "%.2f", mReplayFps) + " firstTrack=" + mFirstTrackFrame + " resets=" + mLastResets + " initAttempt=" + mLastInitAttempt + " initRestarts=" + mLastInitRestarts + " objects=" + objectCount() + " yoloRuns=" + mYoloRuns + " yoloDets=" + mYoloDetsTotal + " lowConfRejected=" + mRejectedLowConf + " cal=" + rc.calibrationId + " mode=" + (mVoPerfMode == 0 ? "speed" : "accuracy") + " yolo=" + (mYoloEnabled ? "on" : "off"));
            AppLog.event("REPLAY", "done processed=" + processed + " poses=" + mTotalPoses + " trackingFrames=" + mTrackingFrames + " elapsedMs=" + mReplayElapsedMs + " replayFps=" + String.format(Locale.US, "%.2f", mReplayFps) + " firstTrack=" + mFirstTrackFrame + " resets=" + mLastResets + " initAttempt=" + mLastInitAttempt + " initRestarts=" + mLastInitRestarts + " objects=" + objectCount() + " yoloRuns=" + mYoloRuns + " yoloDets=" + mYoloDetsTotal + " keyframesStaged=" + DenseKeyframeCapture.pendingCount());
            if (mSlamBaEnabled || mSlamRelocEnabled || mSlamMapBuild || mSlamMapLoad) {
                try {
                    org.json.JSONObject sj = new org.json.JSONObject(mEngine.slamStatsJson());
                    AppLog.event("SLAMV2", "REPLAY_DONE baExp=" + mSlamBaEnabled + " relocExp=" + mSlamRelocEnabled + " mapBuild=" + mSlamMapBuild + " mapLoad=" + mSlamMapLoad + " baRuns=" + sj.optInt("local_ba_runs_total", 0) + " baMs=" + String.format(Locale.US, "%.1f", sj.optDouble("local_ba_ms_total", 0)) + " relocAtt=" + sj.optInt("reloc_attempts_total", 0) + " relocOk=" + sj.optInt("reloc_successes_total", 0) + " relocMs=" + String.format(Locale.US, "%.1f", sj.optDouble("reloc_ms_total", 0)) + " kfStored=" + sj.optInt("keyframes_stored", 0) + " mapLoaded=" + sj.optBoolean("map_loaded", false) + " loadedLm=" + sj.optInt("map_loaded_landmarks", 0) + " loadedKf=" + sj.optInt("map_loaded_keyframes", 0) + " priorAttTotal=" + sj.optInt("prior_reloc_attempts_total", 0) + " priorOkTotal=" + sj.optInt("prior_reloc_successes_total", 0) + " priorMsTotal=" + String.format(Locale.US, "%.1f", sj.optDouble("prior_reloc_ms_total", 0)) + " recoveries=" + sj.optInt("map_recoveries_total", 0) + " (mono_vo 2.1.0 experimental; no loop closure; NOT SLAM-grade)");
                } catch (Throwable ignored) {}
            }
            Log.i(TAG, "PERF_SUMMARY replay " + mPerf.oneLine());
            for (String pl : mPerf.summary().split("\n")) Log.i(TAG, "PERF_STAGE replay " + pl);
            try { for (String pl : mGlOverlay.getPerfSummary().split("\n")) Log.i(TAG, "PERF_STAGE replay_gl " + pl); } catch (Throwable ignored) {}
            runOnUiThread(new Runnable() { @Override public void run() {
                mReplayRunning = false; mReplayDone = true; mRunning = false; mStartedOnce = false;
                mReplaySummary = "回放 " + fprocessed + "/" + mReplayTotal + " 帧 · " + String.format(Locale.US, "%.2f s", mReplayElapsedMs / 1000.0) + " · 处理 " + String.format(Locale.US, "%.1f fps", mReplayFps) + " · 位姿 " + mTotalPoses + " · TRACKING " + mTrackingFrames + " 帧 · 对象 " + objectCount() + " · YOLO " + mYoloRuns + " 次/" + mYoloDetsTotal + " 框";
                mLastEvent = "离线回放完成 · " + mReplaySummary;
                updateAllUi();
                // auto-save the replay map (real detections + real trajectory)
                String name = "EuRoC MH01 离线回放 · " + new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date());
                saveMapInternal(name);
                refreshMore();
            } });
        } catch (Throwable t) {
            Log.e(TAG, "REPLAY_FAIL", t);
            AppLog.event("REPLAY", "failed " + t);
            runOnUiThread(new Runnable() { @Override public void run() {
                mReplayRunning = false; mReplayDone = false; mRunning = false; mLastEvent = "离线回放失败：" + t;
                toast("离线回放失败：" + t); updateAllUi(); refreshMore();
            } });
        }
    }

    private void returnToLiveFromReplay() {
        Log.i(TAG, "RETURN_LIVE from replay");
        mReplayMode = false; mReplayDone = false; mReplayRunning = false; mReplayAbort = false;
        mReplayIndex = 0; mReplayProcessed = 0; mReplayPoseCount = 0; mReplaySummary = "";
        mReplayImage.setVisibility(View.GONE); mReplayImage.setImageBitmap(null);
        mTextureView.setVisibility(View.VISIBLE);
        mPreviewFrame.setAspect(3, 4);
        mGlOverlay.setScene(null); mGlOverlay.setPoints(new float[0], new int[0], new float[0]);
        mHudView.setDetections(Collections.<MonoYolo.Detection>emptyList(), mAnalysisW, mAnalysisH, mSensorOrient);
        mOverlayW = 0; mOverlayH = 0;
        resetSlamState("return_live");
        // restore live calibration/config
        if (mCams.isEmpty() && mCatalog != null) mCams = new ArrayList<>(mCatalog.usable);
        if (!mCams.isEmpty()) { if (mSelectedEntry == null || !mCams.contains(mSelectedEntry)) mSelectedEntry = mCams.get(Math.min(mCamIndex, mCams.size() - 1)); mSelectedEntry = mLastLiveEntry != null ? mLastLiveEntry : mSelectedEntry; configureSelectedCamera(); }
        else { mCal = MonoCalibration.forMi8se(this, 640, 480); mAnalysisW = 640; mAnalysisH = 480; mOverlayW = 0; mOverlayH = 0; }
        camHandler.post(new Runnable() { @Override public void run() { synchronized (mEngineLock) { if (mEngine != null) { try { mEngine.close(); } catch (Throwable ignored) {} mEngine = null; mEngineCalId = ""; } } } });
        mShowGuide = false; mShowPerm = !hasCameraPermission(); mMoreOpen = false; mMorePanel.setVisibility(View.GONE);
        applyOverlayVisibility();
        updateAllUi(); refreshMore();
        camHandler.postDelayed(new Runnable() { @Override public void run() { runOnUiThread(new Runnable() { @Override public void run() { ensureCameraFlow(); } }); } }, 500);
    }

    // =====================================================================
    // Small model classes
    // =====================================================================

    private static final class PoseRec {
        final int frame; final long tsNs, utcMs; final float[] rwc, twc;
        PoseRec(int frame, long tsNs, long utcMs, float[] rwc, float[] twc) { this.frame = frame; this.tsNs = tsNs; this.utcMs = utcMs; this.rwc = rwc; this.twc = twc; }
    }

    private static final class SemObject {
        int id, classId; String classEn = "", classZh = "";
        float score, confidence; String association = "";
        float[] center = new float[3], bboxMin = new float[3], bboxMax = new float[3];
        int numPoints, hits, firstFrame = -1, lastFrame = -1;
        long firstTsNs, lastTsNs;
        final LinkedHashSet<Integer> pointIds = new LinkedHashSet<>();
        float[] lastBox;
    }

    /** Aspect-fit preview frame inside the flexible slot: live 3:4 portrait, replay 752:480 landscape. */
    private static final class PreviewFitFrame extends FrameLayout {
        private int aw = 3, ah = 4;
        PreviewFitFrame(Context c) { super(c); }
        void setAspect(int w, int h) { aw = Math.max(1, w); ah = Math.max(1, h); requestLayout(); }
        @Override protected void onMeasure(int widthSpec, int heightSpec) {
            int maxW = MeasureSpec.getSize(widthSpec), maxH = MeasureSpec.getSize(heightSpec);
            int w = maxW, h = Math.round(maxW * ah / (float) aw);
            if (h > maxH) { h = maxH; w = Math.round(maxH * aw / (float) ah); }
            w = Math.max(1, w); h = Math.max(1, h);
            setMeasuredDimension(w, h);
            for (int i = 0; i < getChildCount(); i++) {
                View ch = getChildAt(i);
                measureChildWithMargins(ch, MeasureSpec.makeMeasureSpec(w, MeasureSpec.EXACTLY), 0, MeasureSpec.makeMeasureSpec(h, MeasureSpec.EXACTLY), 0);
            }
        }
    }

    private void toast(final String s) { try { runOnUiThread(new Runnable() { @Override public void run() { Toast.makeText(MonoSlamActivity.this, s, Toast.LENGTH_SHORT).show(); } }); } catch (Throwable ignored) {} }
}
