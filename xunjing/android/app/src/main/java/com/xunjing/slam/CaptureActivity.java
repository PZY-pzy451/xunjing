package com.xunjing.slam;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.DialogInterface;
import android.content.Intent;
import android.content.pm.PackageManager;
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
import android.hardware.camera2.CaptureFailure;
import android.hardware.camera2.CaptureRequest;
import android.media.Image;
import android.media.ImageReader;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.provider.Settings;
import android.util.Log;
import android.util.Size;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.Surface;
import android.view.TextureView;
import android.view.View;
import android.view.ViewGroup;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.ByteBuffer;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v0.4.0 capture launcher: runtime CAMERA permission, Camera2 enumeration/recommendation,
 * TextureView preview + ImageReader JPEG still capture, gyro/accelerometer live view + CSV.
 *
 * Standard framework Camera2 (API 26+) only — no CameraX, no cloud/network. Old SLAM entry
 * (MainActivity, v0.3.0 feature VO + synthetic IESKF) remains accessible from a secondary button.
 *
 * All camera state is owned by the "xunjing-camera" HandlerThread; UI callbacks are posted to
 * the main thread. JPEG files and IMU CSV are written to the app-specific external files dir
 * (no storage permission needed).
 */
public final class CaptureActivity extends Activity {
    private static final String TAG = "XunjingCapture";
    private static final int REQ_CAMERA = 0xCA01;
    private static final int OPEN_TIMEOUT_MS = 9000;
    private static final int CAPTURE_TIMEOUT_MS = 15000;
    private static final String STATE_PERM_ASKED = "perm_asked";
    private static final String STATE_PERM_DENIED = "perm_denied";
    private static final int MAX_PREVIEW_WIDTH = 1920;

    // ---- threading / services
    private HandlerThread mCameraThread;
    private Handler mCameraHandler;
    private final Handler mMainHandler = new Handler(Looper.getMainLooper());
    private ExecutorService mSaveExecutor;
    private CameraManager mCameraManager;
    private ImuCapture mImu;

    // ---- permission UI/state
    private TextView mPermissionStatus;
    private TextView mPermissionHelp;
    private Button mRequestPermissionBtn;
    private Button mOpenSettingsBtn;
    private boolean mPermissionAsked = false;
    private boolean mPermissionDeniedOnce = false;
    private boolean mPermissionDialogShowing = false;

    // ---- camera UI
    private TextView mCameraStatus;
    private Spinner mCameraSpinner;
    private ArrayAdapter<String> mCameraAdapter;
    private TextView mSelectedInfo;
    private TextView mCameraListText;
    private TextView mFilteredText;
    private TextView mPreviewStatus;
    private TextView mCaptureStatus;
    private TextView mSessionText;
    private TextView mLastFileText;
    private Button mRefreshCamerasBtn;
    private Button mReopenCameraBtn;
    private Button mCaptureBtn;
    private Button mNewSessionBtn;
    private AspectTextureView mTextureView;

    // ---- IMU UI
    private TextView mImuStatus;
    private TextView mImuLive;
    private TextView mImuCsvStatus;
    private Button mImuRecordBtn;

    // ---- UI-thread camera bookkeeping
    private CameraCatalog.Catalog mCatalog;
    private CameraCatalog.Entry mSelectedEntry;
    private boolean mSpinnerUpdating = false;
    private boolean mEnumerationStarted = false;
    private String mUiPendingCameraId = null;
    private boolean mSurfaceAvailable = false;
    private Size mUiPreviewSize = null;

    // ---- session / files (session dir may be read on the save executor)
    private File mSessionRoot;
    private volatile File mSessionDir;
    private int mShotCount = 0;
    private volatile boolean mSavingJpeg = false;

    // ---- camera-thread owned state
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
        mSaveExecutor = Executors.newSingleThreadExecutor();
        mCameraManager = (CameraManager) getSystemService(Context.CAMERA_SERVICE);
        mCameraThread = new HandlerThread("xunjing-camera");
        mCameraThread.start();
        mCameraHandler = new Handler(mCameraThread.getLooper());
        mImu = new ImuCapture(this);
        initSessionDir();

        setContentView(buildContent());
        mImuStatus.setText(mImu.describeSensors());
        mImuLive.setText(mImu.liveText());
        mImuCsvStatus.setText(mImu.csvStatusText());
        updateImuRecordUi();
        updateSessionUi();
        updatePermissionUi();

        if (hasCameraPermission()) {
            onCameraPermissionGranted();
        } else if (savedInstanceState == null && !mPermissionAsked) {
            requestCameraPermission();
        }
        Log.i(TAG, "ON_CREATE version=" + BuildConfig.VERSION_NAME + " permission=" + hasCameraPermission()
                + " cameraIds=" + (mCatalog == null ? "?" : mCatalog.allIds.size()));
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (mImu != null) {
            mImu.start();
            mMainHandler.removeCallbacks(mImuUiTicker);
            mMainHandler.post(mImuUiTicker);
        }
        if (mTextureView != null && mTextureView.isAvailable()) mSurfaceAvailable = true;
        final boolean granted = hasCameraPermission();
        updatePermissionUi();
        if (granted) {
            if (!mEnumerationStarted) onCameraPermissionGranted();
            else startPreviewIfReady();
        } else {
            mUiPendingCameraId = null;
            closeCamera();
            mEnumerationStarted = false;
            mCatalog = null;
            mSelectedEntry = null;
            if (mCameraListText != null) mCameraListText.setText("等待相机权限（CAMERA）… 授权后自动枚举 Camera2 相机。");
            if (mFilteredText != null) mFilteredText.setText("");
            if (mPreviewStatus != null) mPreviewStatus.setText("预览未启动（无相机权限）");
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        mMainHandler.removeCallbacks(mImuUiTicker);
        if (mImu != null) {
            mImu.stop();
            updateImuRecordUi();
        }
        closeCamera();
        mSurfaceAvailable = false;
    }

    @Override
    protected void onDestroy() {
        mMainHandler.removeCallbacks(mImuUiTicker);
        if (mImu != null) mImu.shutdown();
        closeCamera();
        if (mCameraThread != null) mCameraThread.quitSafely();
        if (mSaveExecutor != null) mSaveExecutor.shutdown();
        super.onDestroy();
    }

    @Override
    protected void onSaveInstanceState(Bundle outState) {
        super.onSaveInstanceState(outState);
        outState.putBoolean(STATE_PERM_ASKED, mPermissionAsked);
        outState.putBoolean(STATE_PERM_DENIED, mPermissionDeniedOnce);
    }

    // =====================================================================
    // Permission flow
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
        if (granted) {
            mPermissionStatus.setTextColor(color(R.color.xunjing_success));
            mPermissionStatus.setText("● 已授予 CAMERA 相机权限");
            mPermissionHelp.setText("相机预览与 JPEG 拍照可用。IMU（加速度计/陀螺仪）不需要运行时权限；本应用不申请存储、麦克风、位置、网络等权限。");
            mRequestPermissionBtn.setVisibility(View.GONE);
            mOpenSettingsBtn.setVisibility(View.GONE);
        } else {
            final boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
            mPermissionStatus.setTextColor(color(R.color.xunjing_error));
            if (mPermissionDeniedOnce && !rationale) {
                mPermissionStatus.setText("● 相机权限被拒绝/永久拒绝");
                mPermissionHelp.setText("相机预览与 JPEG 拍照必须获得 CAMERA 运行时权限。请点“打开系统设置”→ 权限 → 相机 → 允许；返回本页后会自动继续枚举并打开相机。也可以点“重新请求相机权限”再次触发系统授权框。");
            } else if (mPermissionDeniedOnce) {
                mPermissionStatus.setText("● 尚未授予相机权限（已拒绝一次）");
                mPermissionHelp.setText("CAMERA 仅用于本机相机预览与 JPEG 拍照，照片保存在应用专属外部目录，不上传、不访问网络。点“重新请求相机权限”再次授权，或到系统设置中开启。");
            } else {
                mPermissionStatus.setText("● 尚未授予相机权限（等待系统授权框）");
                mPermissionHelp.setText("首次进入需要 CAMERA 运行时权限用于预览与拍照，权限仅在本机使用；IMU 无需权限。若授权框未出现，请点“重新请求相机权限”或到系统设置开启。");
            }
            mRequestPermissionBtn.setVisibility(View.VISIBLE);
            mOpenSettingsBtn.setVisibility(View.VISIBLE);
        }
    }

    private void showPermissionDialog() {
        if (isFinishing() || isDestroyed() || mPermissionDialogShowing) return;
        final boolean rationale = shouldShowRequestPermissionRationale(Manifest.permission.CAMERA);
        final String message = rationale
                ? "相机预览和 JPEG 拍照需要 CAMERA 运行时权限。本应用只在本机采集照片与 IMU 数据，不联网、不申请存储/麦克风/定位等权限。\n\n点“重新请求”再次弹出系统授权；或到系统设置中允许相机权限。"
                : "相机权限已被拒绝，系统可能不再弹出授权框。\n\n请点“打开系统设置”→ 权限 → 相机 → 允许；返回本应用后会自动继续枚举并打开相机。也可点“重新请求”再试一次。";
        final AlertDialog dialog = new AlertDialog.Builder(this)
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
        dialog.show();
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
        if (!mEnumerationStarted) {
            startCameraEnumeration();
        } else {
            startPreviewIfReady();
        }
    }

    // =====================================================================
    // Camera2 enumeration + selection
    // =====================================================================

    private void startCameraEnumeration() {
        if (!hasCameraPermission() || mEnumerationStarted) return;
        mEnumerationStarted = true;
        setCameraStatus("● 正在枚举 Camera2 相机（getCameraIdList / CameraCharacteristics）…", R.color.xunjing_primary);
        if (mCameraListText != null) mCameraListText.setText("（枚举中…）");
        if (mFilteredText != null) mFilteredText.setText("");
        if (mPreviewStatus != null) mPreviewStatus.setText("等待相机枚举…");
        final Context appContext = getApplicationContext();
        mCameraHandler.post(new Runnable() {
            @Override public void run() {
                final CameraCatalog.Catalog cat = CameraCatalog.enumerate(appContext);
                runOnUiThread(new Runnable() {
                    @Override public void run() {
                        if (!isFinishing() && !isDestroyed()) onCatalogReady(cat);
                    }
                });
            }
        });
    }

    private void refreshCameras() {
        if (!hasCameraPermission()) {
            updatePermissionUi();
            toast("请先授予相机权限");
            return;
        }
        closeCamera();
        mCatalog = null;
        mSelectedEntry = null;
        mUiPendingCameraId = null;
        mEnumerationStarted = false;
        mCameraAdapter.clear();
        mCameraAdapter.notifyDataSetChanged();
        mSelectedInfo.setText("（正在刷新相机列表…）");
        onCameraPermissionGranted();
    }

    private void onCatalogReady(final CameraCatalog.Catalog cat) {
        if (isFinishing() || isDestroyed()) return;
        mCatalog = cat;
        final String summary = "Camera2 枚举：" + cat.allIds.size() + " 个 ID，可用 " + cat.usable.size()
                + "，过滤 " + cat.filtered.size() + "，异常 " + cat.errors.size() + "，耗时 " + cat.elapsedMs + " ms";
        Log.i(TAG, "CATALOG " + summary);
        mSpinnerUpdating = true;
        mCameraAdapter.clear();
        for (CameraCatalog.Entry e : cat.usable) mCameraAdapter.add(CameraRanking.spinnerLabel(e.candidate));
        mCameraAdapter.notifyDataSetChanged();
        if (!cat.usable.isEmpty()) mCameraSpinner.setSelection(0);
        mSpinnerUpdating = false;

        mCameraListText.setText(CameraCatalog.formatUsableList(cat));
        if (cat.filtered.isEmpty() && cat.errors.isEmpty()) {
            mFilteredText.setText("被过滤的相机 / 异常：无");
        } else {
            mFilteredText.setText("被过滤的相机 / 不可用原因 / 异常：\n" + CameraCatalog.formatFilteredList(cat));
        }
        if (cat.usable.isEmpty()) {
            mSelectedEntry = null;
            mSelectedInfo.setText("无可用相机：所有枚举到的 Camera2 ID 均无可出图 JPEG 尺寸或被过滤，原因见下方。");
            mPreviewStatus.setText("预览未启动（无可用相机）");
            setCameraStatus("● 未发现可出图相机（" + summary + "）", R.color.xunjing_error);
            mCaptureBtn.setEnabled(false);
            mReopenCameraBtn.setEnabled(false);
            return;
        }
        mReopenCameraBtn.setEnabled(true);
        mSelectedEntry = cat.usable.get(0);
        updateSelectedInfo();
        setCameraStatus("● 相机枚举完成：" + summary + "；推荐/首选 ID " + mSelectedEntry.cameraId
                + "（" + CameraRanking.spinnerLabel(mSelectedEntry.candidate) + "）", R.color.xunjing_success);
        mUiPendingCameraId = null;
        startPreviewIfReady();
    }

    private void onCameraSpinnerSelected(int position) {
        if (mSpinnerUpdating || mCatalog == null) return;
        if (position < 0 || position >= mCatalog.usable.size()) return;
        final CameraCatalog.Entry entry = mCatalog.usable.get(position);
        if (mSelectedEntry != null && entry.cameraId.equals(mSelectedEntry.cameraId)) return;
        Log.i(TAG, "SELECT user camera id=" + entry.cameraId);
        mUiPendingCameraId = null;
        closeCamera();
        mSelectedEntry = entry;
        updateSelectedInfo();
        mCaptureStatus.setText("● 已选择相机 ID " + entry.cameraId + "，正在重新打开预览…");
        startPreviewIfReady();
    }

    private void updateSelectedInfo() {
        if (mSelectedInfo == null) return;
        final CameraCatalog.Entry e = mSelectedEntry;
        if (e == null) {
            mSelectedInfo.setText("未选择相机。");
            return;
        }
        final CameraRanking.Candidate c = e.candidate;
        mSelectedInfo.setText("当前选择：ID " + c.id + " · " + CameraRanking.facingName(c.facing) + " · "
                + CameraRanking.levelName(c.hardwareLevel) + " · 35mm 等效 " + c.equivText
                + "\n预览 " + e.previewSize.getWidth() + "x" + e.previewSize.getHeight()
                + " → 拍照 JPEG " + e.captureSize.getWidth() + "x" + e.captureSize.getHeight()
                + String.format(Locale.US, "（%.1f MP；最大 %.1f MP）", (long) e.captureSize.getWidth() * e.captureSize.getHeight() / 1_000_000.0,
                c.maxJpegPixels() / 1_000_000.0)
                + "\n评分 " + String.format(Locale.US, "%.0f", c.score)
                + " = 后置/朝向 " + c.scoreFacing + " + 焦段 " + c.scoreFocal + " + 分辨率 " + c.scoreResolution
                + " + 硬件级别 " + c.scoreLevel + " + 其他 " + c.scoreExtras
                + " · sensorOrientation=" + e.sensorOrientation + "°");
    }

    private void reopenSelectedCamera() {
        if (!hasCameraPermission()) { updatePermissionUi(); return; }
        if (mSelectedEntry == null) { toast("尚无可用相机，请刷新"); return; }
        Log.i(TAG, "REOPEN camera id=" + mSelectedEntry.cameraId);
        closeCamera();
        mCaptureStatus.setText("● 正在重新打开所选相机…");
        startPreviewIfReady();
    }

    private void markCameraOpenFailure(final String cameraId, final String reason) {
        if (mCatalog == null) return;
        boolean changed = false;
        for (CameraCatalog.Entry e : mCatalog.usable) {
            if (e.cameraId.equals(cameraId)) {
                e.unavailableReason = reason;
                changed = true;
            }
        }
        if (changed) {
            mCameraListText.setText(CameraCatalog.formatUsableList(mCatalog));
        }
        Log.e(TAG, "CAMERA_OPEN_FAIL id=" + cameraId + " reason=" + reason);
    }

    // =====================================================================
    // TextureView -> camera open / preview / close
    // =====================================================================

    private void onSurfaceAvailable(SurfaceTexture surfaceTexture, int width, int height) {
        mSurfaceAvailable = true;
        Log.i(TAG, "SURFACE available " + width + "x" + height);
        if (mSelectedEntry != null && hasCameraPermission()) {
            startPreviewIfReady();
        }
    }

    private void startPreviewIfReady() {
        if (!hasCameraPermission() || mSelectedEntry == null || mCameraHandler == null) return;
        if (!mSurfaceAvailable || mTextureView == null || mTextureView.getSurfaceTexture() == null) {
            setCameraStatus("● 相机已选择 ID " + (mSelectedEntry == null ? "?" : mSelectedEntry.cameraId)
                    + "；等待 TextureView 预览 Surface 就绪…", R.color.xunjing_muted);
            return;
        }
        if (mUiPendingCameraId != null) return; // opening or already open; reopen/close paths reset it
        final CameraCatalog.Entry entry = mSelectedEntry;
        final Size pv = entry.previewSize;
        try {
            mTextureView.getSurfaceTexture().setDefaultBufferSize(pv.getWidth(), pv.getHeight());
        } catch (Throwable t) {
            Log.w(TAG, "setDefaultBufferSize: " + t);
        }
        mUiPreviewSize = pv;
        configurePreviewTransform();
        final Surface surface;
        try {
            surface = new Surface(mTextureView.getSurfaceTexture());
        } catch (Throwable t) {
            setCameraStatus("● 创建预览 Surface 失败：" + t, R.color.xunjing_error);
            return;
        }
        mUiPendingCameraId = entry.cameraId;
        mCaptureBtn.setEnabled(false);
        mCaptureBtn.setText("打开相机中…");
        mPreviewStatus.setText("● 正在打开相机 ID " + entry.cameraId + "（预览 " + pv.getWidth() + "x" + pv.getHeight()
                + " → JPEG " + entry.captureSize.getWidth() + "x" + entry.captureSize.getHeight() + "）…");
        setCameraStatus("● 正在打开 Camera2 设备 ID " + entry.cameraId + " …", R.color.xunjing_primary);
        Log.i(TAG, "OPEN_REQUEST id=" + entry.cameraId + " preview=" + pv + " jpeg=" + entry.captureSize);
        mCameraHandler.post(new Runnable() {
            @Override public void run() { openCameraInternal(entry, surface); }
        });
    }

    /** Camera2Basic-style auto-fit transform for TextureView (portrait Activity). */
    private void configurePreviewTransform() {
        if (mTextureView == null || mUiPreviewSize == null) return;
        final int viewWidth = mTextureView.getWidth();
        final int viewHeight = mTextureView.getHeight();
        if (viewWidth == 0 || viewHeight == 0) return;
        final int rotation = getWindowManager().getDefaultDisplay().getRotation();
        final Matrix matrix = new Matrix();
        final RectF viewRect = new RectF(0, 0, viewWidth, viewHeight);
        final RectF bufferRect = new RectF(0, 0, mUiPreviewSize.getHeight(), mUiPreviewSize.getWidth());
        final float centerX = viewRect.centerX();
        final float centerY = viewRect.centerY();
        if (rotation == Surface.ROTATION_90 || rotation == Surface.ROTATION_270) {
            bufferRect.offset(centerX - bufferRect.centerX(), centerY - bufferRect.centerY());
            matrix.setRectToRect(viewRect, bufferRect, Matrix.ScaleToFit.FILL);
            final float scale = Math.max((float) viewHeight / mUiPreviewSize.getHeight(),
                    (float) viewWidth / mUiPreviewSize.getWidth());
            matrix.postScale(scale, scale, centerX, centerY);
            matrix.postRotate(90 * (rotation - 2), centerX, centerY);
        } else if (rotation == Surface.ROTATION_180) {
            matrix.postRotate(180, centerX, centerY);
        }
        mTextureView.setTransform(matrix);
    }

    /**
     * Closes the camera. Must be called on the UI thread; actual teardown is posted to the
     * camera HandlerThread so all Photo/ImageReader/Surface objects are released there.
     */
    private void closeCamera() {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        if (mCaptureBtn != null) {
            mCaptureBtn.setEnabled(false);
            mCaptureBtn.setText("拍照（JPEG）");
        }
        if (mPreviewStatus != null) mPreviewStatus.setText("预览未启动");
        if (mCameraHandler != null) {
            mCameraHandler.post(new Runnable() {
                @Override public void run() { closeCameraInternal(); }
            });
        }
    }

    /** Camera-thread only. Invalidates pending callbacks via mCameraGeneration. */
    private void closeCameraInternal() {
        mCameraGeneration++;
        cancelOpenTimeoutLocked();
        cancelCaptureTimeoutLocked();
        mOpening = false;
        mCapturing = false;
        if (mSession != null) {
            try { mSession.close(); } catch (Throwable t) { Log.w(TAG, "session.close: " + t); }
            mSession = null;
        }
        if (mDevice != null) {
            try { mDevice.close(); } catch (Throwable t) { Log.w(TAG, "device.close: " + t); }
            mDevice = null;
        }
        if (mJpegReader != null) {
            try { mJpegReader.close(); } catch (Throwable t) { Log.w(TAG, "reader.close: " + t); }
            mJpegReader = null;
        }
        if (mPreviewSurface != null) {
            try { mPreviewSurface.release(); } catch (Throwable t) { Log.w(TAG, "surface.release: " + t); }
            mPreviewSurface = null;
        }
        mActiveEntry = null;
        mActivePreviewSize = null;
        mActiveJpegSize = null;
        mActiveCameraId = "";
        mActiveFacingBack = false;
        mActiveHasFlash = false;
        mActiveSupportsContinuousAf = false;
    }

    private void cancelOpenTimeoutLocked() {
        if (mOpenTimeoutRunnable != null) {
            mCameraHandler.removeCallbacks(mOpenTimeoutRunnable);
            mOpenTimeoutRunnable = null;
        }
    }

    private void cancelCaptureTimeoutLocked() {
        if (mCaptureTimeoutRunnable != null) {
            mCameraHandler.removeCallbacks(mCaptureTimeoutRunnable);
            mCaptureTimeoutRunnable = null;
        }
    }

    private void postUiFailOpen(final int gen, final String cameraId, final String msg) {
        runOnUiThread(new Runnable() {
            @Override public void run() {
                if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cameraId, msg);
            }
        });
    }

    private void onCameraOpenFailed(final String cameraId, final String msg) {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        mCaptureBtn.setEnabled(false);
        mCaptureBtn.setText("拍照（JPEG）");
        setCameraStatus("● 相机打开失败（ID " + cameraId + "）：" + msg, R.color.xunjing_error);
        mPreviewStatus.setText("预览未启动：" + msg);
        mCaptureStatus.setText("● 相机未就绪：" + msg + "。可刷新列表、选择其他相机或点“重开所选相机”。");
        markCameraOpenFailure(cameraId, msg);
    }

    private void onCameraUnexpectedlyClosed(final String cameraId, final String msg) {
        mUiPendingCameraId = null;
        mUiPreviewSize = null;
        mCaptureBtn.setEnabled(false);
        mCaptureBtn.setText("拍照（JPEG）");
        setCameraStatus("● 相机连接中断（ID " + cameraId + "）：" + msg, R.color.xunjing_error);
        mPreviewStatus.setText("预览已停止：" + msg);
        markCameraOpenFailure(cameraId, msg);
        Log.w(TAG, "CAMERA_CLOSED id=" + cameraId + " msg=" + msg);
    }

    private void onCameraReady(final String cameraId, final Size preview, final Size jpeg, final int sensorOrientation) {
        if (mSelectedEntry == null || !mSelectedEntry.cameraId.equals(cameraId)) return;
        mUiPendingCameraId = cameraId;
        mUiPreviewSize = preview;
        mCaptureBtn.setEnabled(true);
        mCaptureBtn.setText("拍照（JPEG）");
        mPreviewStatus.setText("● 预览运行中 · " + preview.getWidth() + "x" + preview.getHeight()
                + " → JPEG " + jpeg.getWidth() + "x" + jpeg.getHeight()
                + " · JPEG 方向 " + computeJpegOrientationUi(sensorOrientation) + "°（sensorOrientation=" + sensorOrientation + "°）");
        mCaptureStatus.setText("● 相机就绪：可预览并拍照。同一会话可连续拍 20–30 张标定板。");
        setCameraStatus("● Camera2 已打开 ID " + cameraId + "，TextureView 预览运行中（JPEG 输出尺寸 " + jpeg.getWidth() + "x" + jpeg.getHeight() + "）",
                R.color.xunjing_success);
        configurePreviewTransform();
        Log.i(TAG, "CAMERA_READY id=" + cameraId + " preview=" + preview + " jpeg=" + jpeg
                + " sensorOrientation=" + sensorOrientation);
    }

    // =====================================================================
    // Camera-thread: open / session / capture
    // =====================================================================

    private void openCameraInternal(final CameraCatalog.Entry entry, final Surface previewSurface) {
        closeCameraInternal();
        final int gen = ++mCameraGeneration;
        final String cid = entry.cameraId;
        mActiveEntry = entry;
        mActiveCameraId = cid;
        mActivePreviewSize = entry.previewSize;
        mActiveJpegSize = entry.captureSize;
        mPreviewSurface = previewSurface;
        mActiveSensorOrientation = entry.sensorOrientation;
        mActiveFacingBack = entry.candidate.facing == CameraRanking.FACING_BACK;
        mActiveHasFlash = entry.candidate.hasFlash;
        mActiveSupportsContinuousAf = false;
        try {
            final int[] af = entry.characteristics.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
            if (af != null) {
                for (int m : af) if (m == CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE) mActiveSupportsContinuousAf = true;
            }
        } catch (Throwable t) {
            Log.w(TAG, "AF modes: " + t);
        }
        try {
            mJpegReader = ImageReader.newInstance(entry.captureSize.getWidth(), entry.captureSize.getHeight(),
                    ImageFormat.JPEG, 2);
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
                    if (gen != mCameraGeneration) {
                        try { camera.close(); } catch (Throwable ignored) {}
                        return;
                    }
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
                                if (gen != mCameraGeneration) {
                                    try { session.close(); } catch (Throwable ignored) {}
                                    return;
                                }
                                mSession = session;
                                try {
                                    final CaptureRequest.Builder preview = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                    preview.addTarget(mPreviewSurface);
                                    preview.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
                                    preview.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
                                    if (mActiveSupportsContinuousAf) {
                                        preview.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
                                    }
                                    session.setRepeatingRequest(preview.build(), mNoopCaptureCallback, mCameraHandler);
                                    final Size pv = mActivePreviewSize;
                                    final Size jp = mActiveJpegSize;
                                    final int so = mActiveSensorOrientation;
                                    Log.i(TAG, "CAMERA_SESSION_CONFIGURED id=" + cid + " preview=" + pv + " jpeg=" + jp);
                                    runOnUiThread(new Runnable() {
                                        @Override public void run() {
                                            if (!isFinishing() && !isDestroyed()) onCameraReady(cid, pv, jp, so);
                                        }
                                    });
                                } catch (Throwable t) {
                                    final String msg = "启动预览失败: " + describe(t);
                                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCameraOpenFailed(cid, msg); } });
                                    closeCameraInternal();
                                }
                            }

                            @Override public void onConfigureFailed(final CameraCaptureSession session) {
                                if (gen != mCameraGeneration) return;
                                final String msg = "createCaptureSession onConfigureFailed（组合: 预览+JPEG）";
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

    private int computeJpegOrientation() {
        int deviceRotation = 0;
        try {
            deviceRotation = getWindowManager().getDefaultDisplay().getRotation();
        } catch (Throwable t) {
            Log.w(TAG, "getRotation: " + t);
        }
        return computeJpegOrientationUi(mActiveSensorOrientation, deviceRotation, mActiveFacingBack);
    }

    private int computeJpegOrientationUi(int sensorOrientation) {
        int rot = 0;
        try { rot = getWindowManager().getDefaultDisplay().getRotation(); } catch (Throwable ignored) {}
        return computeJpegOrientationUi(sensorOrientation, rot, mSelectedEntry != null && mSelectedEntry.candidate.facing == CameraRanking.FACING_BACK);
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

    private void captureStill() {
        if (!hasCameraPermission()) { updatePermissionUi(); return; }
        if (mUiPendingCameraId == null) { toast("相机尚未就绪"); return; }
        if (!mCaptureBtn.isEnabled() || mSavingJpeg) return;
        mCaptureBtn.setEnabled(false);
        mCaptureBtn.setText("拍照处理中…");
        mCaptureStatus.setText("● 正在拍照：等待 ImageReader JPEG 回调（超时 " + CAPTURE_TIMEOUT_MS / 1000 + " s）…");
        Log.i(TAG, "CAPTURE_REQUEST camera=" + mUiPendingCameraId);
        mCameraHandler.post(new Runnable() {
            @Override public void run() { captureStillInternal(); }
        });
    }

    private void captureStillInternal() {
        final int gen = mCameraGeneration;
        final String cid = mActiveCameraId;
        if (mDevice == null || mSession == null || mJpegReader == null) {
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCaptureFailed("相机/会话未就绪"); } });
            return;
        }
        if (mCapturing || mOpening) {
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCaptureFailed("上一次拍照尚未完成"); } });
            return;
        }
        mCapturing = true;
        try {
            final CaptureRequest.Builder b = mDevice.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE);
            b.addTarget(mJpegReader.getSurface());
            b.set(CaptureRequest.JPEG_ORIENTATION, computeJpegOrientation());
            b.set(CaptureRequest.JPEG_QUALITY, (byte) 95);
            b.set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO);
            b.set(CaptureRequest.CONTROL_AE_MODE, CaptureRequest.CONTROL_AE_MODE_ON);
            if (mActiveSupportsContinuousAf) {
                b.set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_PICTURE);
            }
            if (mActiveHasFlash) b.set(CaptureRequest.FLASH_MODE, CaptureRequest.FLASH_MODE_OFF);
            mCaptureTimeoutRunnable = new Runnable() {
                @Override public void run() {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false;
                        final String msg = "拍照超时（" + CAPTURE_TIMEOUT_MS + " ms 未收到 JPEG 回调）";
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) CaptureActivity.this.onCaptureFailed(msg); } });
                    }
                }
            };
            mCameraHandler.postDelayed(mCaptureTimeoutRunnable, CAPTURE_TIMEOUT_MS);
            final int jpegOrientation = computeJpegOrientation();
            Log.i(TAG, "CAPTURE_SUBMIT id=" + cid + " jpegOrientation=" + jpegOrientation + " quality=95");
            mSession.capture(b.build(), new CameraCaptureSession.CaptureCallback() {
                @Override public void onCaptureFailed(CameraCaptureSession session, CaptureRequest request, CaptureFailure failure) {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false;
                        cancelCaptureTimeoutLocked();
                        final String msg = "CaptureFailed reason=" + failure.getReason();
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) CaptureActivity.this.onCaptureFailed(msg); } });
                    }
                }

                @Override public void onCaptureSequenceAborted(CameraCaptureSession session, int sequenceId) {
                    if (gen == mCameraGeneration && mCapturing) {
                        mCapturing = false;
                        cancelCaptureTimeoutLocked();
                        runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) CaptureActivity.this.onCaptureFailed("CaptureSequenceAborted"); } });
                    }
                }
            }, mCameraHandler);
        } catch (Throwable t) {
            mCapturing = false;
            cancelCaptureTimeoutLocked();
            final String msg = "capture: " + describe(t);
            runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCaptureFailed(msg); } });
        }
    }

    private final ImageReader.OnImageAvailableListener mJpegAvailableListener = new ImageReader.OnImageAvailableListener() {
        @Override public void onImageAvailable(final ImageReader reader) {
            handleJpegAvailable(reader);
        }
    };

    private void handleJpegAvailable(final ImageReader reader) {
        Image image = null;
        byte[] data = null;
        int w = 0, h = 0;
        try {
            image = reader.acquireNextImage();
            if (image == null) return;
            w = image.getWidth();
            h = image.getHeight();
            final ByteBuffer buffer = image.getPlanes()[0].getBuffer();
            data = new byte[buffer.remaining()];
            buffer.get(data);
        } catch (Throwable t) {
            Log.e(TAG, "JPEG acquire: " + t);
        } finally {
            if (image != null) {
                try { image.close(); } catch (Throwable ignored) {}
            }
        }
        cancelCaptureTimeoutLocked();
        if (data == null || data.length < 1024) {
            if (mCapturing) {
                mCapturing = false;
                runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCaptureFailed("JPEG 数据为空或过小"); } });
            }
            return;
        }
        Log.i(TAG, "JPEG_RECEIVED bytes=" + data.length + " " + w + "x" + h + " pending=" + mCapturing);
        mCapturing = false;
        final byte[] bytes = data;
        final int fw = w, fh = h;
        final String cid = mActiveCameraId;
        final int orient = computeJpegOrientation();
        final File dir = mSessionDir;
        mSavingJpeg = true;
        mSaveExecutor.execute(new Runnable() {
            @Override public void run() {
                try {
                    final File out = saveJpegFile(bytes, dir, cid);
                    Log.i(TAG, "CAPTURE_SAVED path=" + out.getAbsolutePath() + " bytes=" + bytes.length);
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            if (!isFinishing() && !isDestroyed()) onCaptureSaved(out, bytes.length, fw, fh, orient);
                        }
                    });
                } catch (Throwable t) {
                    Log.e(TAG, "CAPTURE_SAVE_FAIL " + t);
                    final String msg = "保存 JPEG 失败: " + describe(t);
                    runOnUiThread(new Runnable() { @Override public void run() { if (!isFinishing() && !isDestroyed()) onCaptureFailed(msg); } });
                }
            }
        });
    }

    private File saveJpegFile(byte[] bytes, File dir, String cameraId) throws Exception {
        if (dir == null) throw new IllegalStateException("session dir is null");
        if (!dir.exists() && !dir.mkdirs()) throw new IllegalStateException("cannot create " + dir);
        final String base = "IMG_" + new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date())
                + "_cam" + sanitize(cameraId);
        File out = new File(dir, base + ".jpg");
        int n = 2;
        while (out.exists()) out = new File(dir, base + "_" + (n++) + ".jpg");
        final File tmp = new File(dir, out.getName() + ".part");
        FileOutputStream fos = new FileOutputStream(tmp);
        try {
            fos.write(bytes);
            fos.flush();
        } finally {
            fos.close();
        }
        if (!tmp.renameTo(out)) {
            // fallback: direct copy
            FileOutputStream fos2 = new FileOutputStream(out);
            try { fos2.write(bytes); fos2.flush(); } finally { fos2.close(); }
            //noinspection ResultOfMethodCallIgnored
            tmp.delete();
        }
        if (!out.exists() || out.length() < 1024) throw new IllegalStateException("written file missing/small: " + out);
        return out;
    }

    private static String sanitize(String value) {
        if (value == null || value.isEmpty()) return "x";
        return value.replaceAll("[^A-Za-z0-9_.-]", "_");
    }

    private void onCaptureSaved(final File out, final int bytes, final int w, final int h, final int orient) {
        mSavingJpeg = false;
        mShotCount++;
        mLastFileText.setText("最近照片：" + out.getAbsolutePath() + "\n"
                + String.format(Locale.US, "%d B（%.1f KB） · %dx%d · JPEG 方向 %d° · 会话计数 %d", bytes, bytes / 1024.0, w, h, orient, mShotCount));
        mCaptureStatus.setText("● 已保存 JPEG：" + out.getName() + "（" + w + "x" + h + "，" + bytes + " B）");
        mCaptureBtn.setText("拍照（JPEG）");
        mCaptureBtn.setEnabled(mUiPendingCameraId != null);
        updateSessionUi();
        Log.i(TAG, "CAPTURE_UI_SAVED name=" + out.getName() + " count=" + mShotCount + " orientation=" + orient);
    }

    private void onCaptureFailed(final String msg) {
        mSavingJpeg = false;
        mCaptureBtn.setText("拍照（JPEG）");
        mCaptureBtn.setEnabled(mUiPendingCameraId != null);
        mCaptureStatus.setText("● 拍照失败：" + msg);
        Log.e(TAG, "CAPTURE_FAIL " + msg);
    }

    // =====================================================================
    // Session directory
    // =====================================================================

    private void initSessionDir() {
        File base = null;
        try { base = getExternalFilesDir(Environment.DIRECTORY_PICTURES); } catch (Throwable t) { Log.w(TAG, "getExternalFilesDir: " + t); }
        if (base == null) {
            base = new File(getFilesDir(), "Pictures");
            Log.w(TAG, "external files dir null; falling back to " + base);
        }
        // Classic capture writes to its own root so v1.0 Studio's gallery/manifest space is not polluted
        // by v0.4-style session dirs (which have no session_manifest.json / sidecars).
        mSessionRoot = new File(base, "xunjing_capture_classic");
        mSessionDir = createSessionDir();
        mShotCount = countJpeg(mSessionDir);
        Log.i(TAG, "SESSION init dir=" + (mSessionDir == null ? "null" : mSessionDir.getAbsolutePath()) + " existing=" + mShotCount);
    }

    private File createSessionDir() {
        if (mSessionRoot == null) return null;
        final String base = "session_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File dir = new File(mSessionRoot, base);
        int n = 2;
        while (dir.exists()) dir = new File(mSessionRoot, base + "_" + (n++));
        if (!dir.mkdirs() && !dir.isDirectory()) {
            Log.e(TAG, "cannot create session dir " + dir);
            return dir;
        }
        return dir;
    }

    private static int countJpeg(File dir) {
        if (dir == null || !dir.isDirectory()) return 0;
        final File[] files = dir.listFiles();
        if (files == null) return 0;
        int n = 0;
        for (File f : files) {
            if (f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".jpg")) n++;
        }
        return n;
    }

    private void newSession() {
        if (mSavingJpeg) { toast("正在保存照片，请稍后再新建会话"); return; }
        mSessionDir = createSessionDir();
        mShotCount = countJpeg(mSessionDir);
        mLastFileText.setText("（新会话，尚未拍照）");
        updateSessionUi();
        mCaptureStatus.setText("● 已新建会话目录：" + (mSessionDir == null ? "（失败）" : mSessionDir.getName()));
        Log.i(TAG, "SESSION new dir=" + (mSessionDir == null ? "null" : mSessionDir.getAbsolutePath()));
    }

    private void updateSessionUi() {
        if (mSessionText == null) return;
        final String p = mSessionDir == null ? "（不可用）" : mSessionDir.getAbsolutePath();
        mSessionText.setText("会话目录：" + p + "\n已保存 JPEG：" + mShotCount + " 张 · 同一会话可连续拍摄 20–30 张标定板；点“新建会话”切换目录。\n"
                + "所有照片/CSV 位于 app 专属外部目录，无需存储权限；导出：adb pull <上述目录> <电脑目录>（见 README_CAMERA_IMU_CAPTURE.md）。");
    }

    // =====================================================================
    // IMU UI
    // =====================================================================

    private void toggleImuRecording() {
        if (mImu == null || !mImu.hasAnySensor()) {
            toast("本设备未报告加速度计/陀螺仪，无法记录 CSV");
            return;
        }
        if (mImu.isRecording()) {
            final File f = mImu.stopCsv();
            Log.i(TAG, "IMU_CSV_STOP file=" + (f == null ? "null" : f.getAbsolutePath()) + " rows=" + mImu.getCsvRows());
            toast("IMU CSV 已停止（" + mImu.getCsvRows() + " 行）");
        } else {
            final File f = mImu.startCsv(mSessionDir);
            if (f == null) {
                mImuCsvStatus.setText("● IMU CSV 启动失败：" + mImu.getCsvError());
                toast("IMU CSV 启动失败：" + mImu.getCsvError());
                Log.e(TAG, "IMU_CSV_START_FAIL " + mImu.getCsvError());
                updateImuRecordUi();
                return;
            }
            Log.i(TAG, "IMU_CSV_START file=" + f.getAbsolutePath());
            toast("开始记录 IMU CSV");
        }
        updateImuRecordUi();
    }

    private void updateImuRecordUi() {
        if (mImuRecordBtn == null || mImu == null) return;
        final boolean supported = mImu.hasAnySensor();
        mImuRecordBtn.setEnabled(supported);
        mImuRecordBtn.setText(mImu.isRecording() ? "停止 IMU CSV 记录" : "开始 IMU CSV 记录");
        if (mImuCsvStatus != null) mImuCsvStatus.setText(mImu.csvStatusText());
        if (mImuLive != null) mImuLive.setText(mImu.liveText());
    }

    private final Runnable mImuUiTicker = new Runnable() {
        @Override public void run() {
            if (mImu != null) {
                mImuLive.setText(mImu.liveText());
                mImuCsvStatus.setText(mImu.csvStatusText());
                mImuRecordBtn.setText(mImu.isRecording() ? "停止 IMU CSV 记录" : "开始 IMU CSV 记录");
                mImuRecordBtn.setEnabled(mImu.hasAnySensor());
            }
            mMainHandler.postDelayed(this, 250);
        }
    };

    // =====================================================================
    // UI construction (programmatic; tiny resource surface)
    // =====================================================================

    private View buildContent() {
        final ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        scroll.setBackgroundColor(color(R.color.xunjing_background));
        scroll.setClipToPadding(false);

        final LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(16), dp(16), dp(16), dp(30));
        scroll.addView(root);

        final TextView title = text("寻径采集 v" + BuildConfig.VERSION_NAME, 24, color(R.color.xunjing_primary_dark), Typeface.DEFAULT_BOLD);
        root.addView(title);
        final TextView subtitle = text("Camera2 实时预览 + JPEG 拍照 · IMU 实时样本/CSV · 标定采集框架\n标准 Camera2 API（minSdk 26）· 无 CameraX · 无网络 · 无存储权限", 12, color(R.color.xunjing_muted), Typeface.DEFAULT);
        subtitle.setLineSpacing(dp(3), 1.15f);
        addTop(root, subtitle, 4);

        // ---------------- permission card ----------------
        final LinearLayout permCard = card();
        addTop(root, permCard, 12);
        permCard.addView(sectionHeading("① 相机运行时权限（CAMERA）"));
        mPermissionStatus = text("● 检查权限…", 14, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(permCard, mPermissionStatus, 8);
        mPermissionHelp = text("", 12, color(R.color.xunjing_text), Typeface.DEFAULT);
        mPermissionHelp.setLineSpacing(dp(4), 1.16f);
        addTop(permCard, mPermissionHelp, 4);
        mRequestPermissionBtn = makeButton("重新请求相机权限", true);
        mRequestPermissionBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { requestCameraPermission(); }
        });
        mOpenSettingsBtn = makeButton("打开系统设置", false);
        mOpenSettingsBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { openAppSettings(); }
        });
        addButtonRow(permCard, mRequestPermissionBtn, mOpenSettingsBtn);
        mRequestPermissionBtn.setVisibility(View.GONE);
        mOpenSettingsBtn.setVisibility(View.GONE);

        // ---------------- camera card ----------------
        final LinearLayout camCard = card();
        addTop(root, camCard, 12);
        camCard.addView(sectionHeading("② Camera2 相机枚举 · 推荐主摄 · 预览/拍照"));
        mCameraStatus = text("● 等待相机权限与枚举…", 13, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        mCameraStatus.setLineSpacing(dp(3), 1.14f);
        addTop(camCard, mCameraStatus, 8);
        mRefreshCamerasBtn = makeButton("刷新相机列表", false);
        mRefreshCamerasBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { refreshCameras(); }
        });
        mReopenCameraBtn = makeButton("重开所选相机", false);
        mReopenCameraBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { reopenSelectedCamera(); }
        });
        addButtonRow(camCard, mRefreshCamerasBtn, mReopenCameraBtn);

        final TextView spinnerLabel = text("选择相机（★ 推荐默认置顶；Spinner 可切换全部可出图相机）", 12, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(camCard, spinnerLabel, 12);
        mCameraAdapter = new ArrayAdapter<String>(this, android.R.layout.simple_spinner_item, new ArrayList<String>());
        mCameraAdapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        mCameraSpinner = new Spinner(this);
        mCameraSpinner.setAdapter(mCameraAdapter);
        mCameraSpinner.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                onCameraSpinnerSelected(position);
            }
            @Override public void onNothingSelected(AdapterView<?> parent) { }
        });
        addTop(camCard, mCameraSpinner, 6);

        mSelectedInfo = text("未选择相机。", 12, color(R.color.xunjing_text), Typeface.DEFAULT);
        mSelectedInfo.setLineSpacing(dp(3), 1.15f);
        addTop(camCard, mSelectedInfo, 8);

        mPreviewStatus = text("预览未启动", 12, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(camCard, mPreviewStatus, 10);

        // TextureView rejects background drawables on some API levels (UnsupportedOperationException),
        // so use a black container behind it for the letterboxed preview area.
        final LinearLayout previewBox = new LinearLayout(this);
        previewBox.setOrientation(LinearLayout.VERTICAL);
        previewBox.setBackgroundColor(0xFF000000);
        mTextureView = new AspectTextureView(this);
        mTextureView.setSurfaceTextureListener(new TextureView.SurfaceTextureListener() {
            @Override public void onSurfaceTextureAvailable(SurfaceTexture surface, int width, int height) {
                onSurfaceAvailable(surface, width, height);
            }
            @Override public void onSurfaceTextureSizeChanged(SurfaceTexture surface, int width, int height) {
                configurePreviewTransform();
            }
            @Override public boolean onSurfaceTextureDestroyed(SurfaceTexture surface) {
                mSurfaceAvailable = false;
                closeCamera();
                Log.i(TAG, "SURFACE destroyed");
                return true;
            }
            @Override public void onSurfaceTextureUpdated(SurfaceTexture surface) { }
        });
        previewBox.addView(mTextureView, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        addTop(camCard, previewBox, 8);

        mCaptureBtn = makeButton("拍照（JPEG）", true);
        mCaptureBtn.setEnabled(false);
        mCaptureBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { captureStill(); }
        });
        mNewSessionBtn = makeButton("新建拍摄会话", false);
        mNewSessionBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { newSession(); }
        });
        addButtonRow(camCard, mCaptureBtn, mNewSessionBtn);

        mCaptureStatus = text("● 相机尚未就绪。", 12, color(R.color.xunjing_muted), Typeface.DEFAULT);
        mCaptureStatus.setLineSpacing(dp(3), 1.15f);
        addTop(camCard, mCaptureStatus, 8);
        mSessionText = text("", 11, color(R.color.xunjing_text), Typeface.DEFAULT);
        mSessionText.setLineSpacing(dp(3), 1.15f);
        addTop(camCard, mSessionText, 8);
        mLastFileText = text("最近照片：（尚未拍照）", 11, color(R.color.xunjing_muted), Typeface.DEFAULT);
        mLastFileText.setLineSpacing(dp(3), 1.15f);
        addTop(camCard, mLastFileText, 4);

        final TextView listHeading = text("全部相机详情（ID / 前后 / 最大 JPEG / 35mm 等效焦距 / 硬件级别 / AF / 闪光 / 能力）", 12, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        addTop(camCard, listHeading, 12);
        mCameraListText = text("（等待枚举）", 11, color(R.color.xunjing_text), Typeface.MONOSPACE);
        mCameraListText.setTextIsSelectable(true);
        mCameraListText.setLineSpacing(dp(2), 1.12f);
        addTop(camCard, mCameraListText, 4);
        mFilteredText = text("", 11, color(R.color.xunjing_warning), Typeface.DEFAULT);
        mFilteredText.setTextIsSelectable(true);
        mFilteredText.setLineSpacing(dp(2), 1.12f);
        addTop(camCard, mFilteredText, 6);

        // ---------------- IMU card ----------------
        final LinearLayout imuCard = card();
        addTop(root, imuCard, 12);
        imuCard.addView(sectionHeading("③ IMU 传感器 · 实时样本 · CSV 记录"));
        mImuStatus = text("", 12, color(R.color.xunjing_text), Typeface.DEFAULT);
        mImuStatus.setLineSpacing(dp(3), 1.15f);
        addTop(imuCard, mImuStatus, 8);
        final LinearLayout liveBox = new LinearLayout(this);
        liveBox.setOrientation(LinearLayout.VERTICAL);
        liveBox.setBackground(rounded(color(R.color.xunjing_code_bg), dp(12), 0, 0));
        liveBox.setPadding(dp(12), dp(12), dp(12), dp(12));
        mImuLive = text("（等待 IMU 样本…）", 11, color(R.color.xunjing_code_text), Typeface.MONOSPACE);
        mImuLive.setTextIsSelectable(true);
        mImuLive.setLineSpacing(dp(2), 1.12f);
        liveBox.addView(mImuLive);
        addTop(imuCard, liveBox, 8);
        mImuRecordBtn = makeButton("开始 IMU CSV 记录", true);
        mImuRecordBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { toggleImuRecording(); }
        });
        addTop(imuCard, mImuRecordBtn, 10);
        mImuCsvStatus = text("尚未记录 IMU CSV", 12, color(R.color.xunjing_muted), Typeface.DEFAULT);
        mImuCsvStatus.setLineSpacing(dp(3), 1.15f);
        addTop(imuCard, mImuCsvStatus, 6);
        final TextView imuNote = text("采样档位：SENSOR_DELAY_GAME（20 ms，约 50 Hz，注册加速度计+陀螺仪）。"
                + "HIGH_SAMPLING_RATE_SENSORS 为 normal 权限，安装时授予、无需运行时申请（>200 Hz 才需要，当前 GAME 档不依赖）。"
                + "时间戳为 SensorEvent.timestamp（开机后纳秒）；CSV 列：timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy，原始值未做标定。", 11, color(R.color.xunjing_muted), Typeface.DEFAULT);
        imuNote.setLineSpacing(dp(3), 1.15f);
        addTop(imuCard, imuNote, 8);

        // ---------------- legacy SLAM card ----------------
        final LinearLayout legacyCard = card();
        addTop(root, legacyCard, 12);
        legacyCard.addView(sectionHeading("④ 旧版 SLAM 功能（v0.3.0，保留次要入口）"));
        final TextView legacyNote = text("保留 v0.3.0 的自研特征 VO Isaac 真图离线回放（stereo_vo + OpenCV 4.10.0）与合成 IESKF 闭环自测；SLAM 原生库未改动。"
                + "采集页为默认 Launcher，旧 MainActivity 仍导出，可由此按钮或 adb 启动。", 12, color(R.color.xunjing_text), Typeface.DEFAULT);
        legacyNote.setLineSpacing(dp(3), 1.15f);
        addTop(legacyCard, legacyNote, 8);
        final Button openSlamBtn = makeButton("打开旧版 SLAM 功能（v0.3 特征 VO / 合成 IESKF）", false);
        openSlamBtn.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                try {
                    startActivity(new Intent(CaptureActivity.this, MainActivity.class));
                } catch (Throwable t) {
                    toast("无法打开旧版 MainActivity：" + t);
                    Log.w(TAG, "open legacy: " + t);
                }
            }
        });
        addTop(legacyCard, openSlamBtn, 10);

        // ---------------- scope card ----------------
        final LinearLayout scopeCard = card();
        addTop(root, scopeCard, 12);
        scopeCard.addView(sectionHeading("范围与未验证项（如实声明）"));
        final TextView scope = text("• 本页真实使用 Android CAMERA 运行时权限、Camera2 API 与 SensorManager；无 CameraX、无网络、无云端。\n"
                + "• 采集为标定/离线数据采集：不做在线标定、VIO 或建图计算；照片与 IMU CSV 仅供后续标定/算法使用。\n"
                + "• Mi 8 SE（API 26/27，LEGACY/LIMITED 类）与 OPPO Reno10（多摄/逻辑多摄类）仅做静态适配评分与代码兼容（minSdk 26、无高版本 API 依赖）；未在物理真机上实测。\n"
                + "• 设备实测仅在 Android 15 x86_64 模拟器 + libndk_translation 上完成；虚拟相机/虚拟传感器输出不代表真实手机画质或 IMU 噪声。\n"
                + "• 日志/截图/CSV/JPEG 见 artifacts/v0.4.0-camera-imu/ 与 README_CAMERA_IMU_CAPTURE.md。", 11, color(R.color.xunjing_muted), Typeface.DEFAULT);
        scope.setLineSpacing(dp(3), 1.15f);
        addTop(scopeCard, scope, 8);

        final TextView footer = text("v" + BuildConfig.VERSION_NAME + " · Camera2 + IMU capture · 采集页为默认入口，旧 SLAM 功能保留", 11, color(R.color.xunjing_muted), Typeface.DEFAULT);
        footer.setGravity(Gravity.CENTER);
        addTop(root, footer, 14);
        return scroll;
    }

    private Button makeButton(String label, boolean primary) {
        final Button b = new Button(this);
        b.setText(label);
        b.setAllCaps(false);
        b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        b.setTextColor(primary ? 0xFFFFFFFF : color(R.color.xunjing_primary_dark));
        b.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        b.setBackground(rounded(primary ? color(R.color.xunjing_primary) : color(R.color.xunjing_chip_bg),
                dp(10), primary ? 0 : dp(1), primary ? 0 : color(R.color.xunjing_border)));
        b.setPadding(dp(10), dp(10), dp(10), dp(10));
        b.setMinHeight(dp(46));
        b.setStateListAnimator(null);
        return b;
    }

    private void addButtonRow(LinearLayout parent, View... views) {
        final LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < views.length; i++) {
            final LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = dp(8);
            row.addView(views[i], lp);
        }
        addTop(parent, row, 10);
    }

    private LinearLayout card() {
        final LinearLayout card = new LinearLayout(this);
        card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(dp(16), dp(14), dp(16), dp(14));
        card.setBackground(rounded(color(R.color.xunjing_surface), dp(14), dp(1), color(R.color.xunjing_border)));
        return card;
    }

    private TextView sectionHeading(String value) {
        final TextView heading = text(value, 12, color(R.color.xunjing_muted), Typeface.DEFAULT_BOLD);
        heading.setLetterSpacing(0.04f);
        return heading;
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
        if (strokeWidth > 0) drawable.setStroke(strokeWidth, strokeColor);
        return drawable;
    }

    private int color(int resourceId) { return getColor(resourceId); }

    private int dp(int value) {
        return Math.round(TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, value,
                getResources().getDisplayMetrics()));
    }

    private void setCameraStatus(String value, int colorRes) {
        if (mCameraStatus != null) {
            mCameraStatus.setTextColor(color(colorRes));
            mCameraStatus.setText(value);
        }
    }

    private void toast(String msg) {
        try { Toast.makeText(this, msg, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {}
    }

    private static String describe(Throwable t) {
        final String msg = t.getMessage();
        return t.getClass().getSimpleName() + (msg == null || msg.isEmpty() ? "" : ": " + msg);
    }

    /** Fixed 4:3 portrait preview view so TextureView matches common camera preview/JPEG aspect. */
    private static final class AspectTextureView extends TextureView {
        AspectTextureView(Context context) { super(context); }

        @Override
        protected void onMeasure(int widthMeasureSpec, int heightMeasureSpec) {
            final int width = MeasureSpec.getSize(widthMeasureSpec);
            final int height = Math.round(width * 4f / 3f);
            setMeasuredDimension(width, height);
        }
    }
}
