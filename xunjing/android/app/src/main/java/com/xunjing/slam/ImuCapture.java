package com.xunjing.slam;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;

import org.json.JSONObject;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Gyroscope + accelerometer capture via SensorManager (no runtime permission; the manifest only
 * declares the normal HIGH_SAMPLING_RATE_SENSORS permission). No fake permission requests.
 *
 * Sensors are registered at SENSOR_DELAY_GAME (20 ms, ~50 Hz). Live samples include
 * SensorEvent.timestamp (ns, monotonic since boot). CSV recording writes one tagged row per
 * event: timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy, plus imu_meta.json with sensor metadata.
 */
public final class ImuCapture {
    private static final String TAG = "XunjingImu";
    public static final int REQUESTED_DELAY = SensorManager.SENSOR_DELAY_GAME;
    public static final String REQUESTED_DELAY_NAME = "SENSOR_DELAY_GAME (20 ms / ~50 Hz)";

    public static final class SensorMeta {
        public boolean available = false;
        public String name = "";
        public String vendor = "";
        public float maxRange = 0f;
        public float resolution = 0f;
        public float power = 0f;
        public int minDelayUs = 0;
        public int maxDelayUs = 0;
        public int type = -1;
    }

    private final SensorManager mSensorManager;
    private final HandlerThread mSensorThread;
    private final Handler mSensorHandler;
    private Sensor mAccel, mGyro;
    public final SensorMeta accelMeta = new SensorMeta();
    public final SensorMeta gyroMeta = new SensorMeta();

    // Latest samples (written on the sensor thread; read by the UI thread as volatile snapshots).
    public volatile long accelCount = 0;
    public volatile long gyroCount = 0;
    public volatile float ax, ay, az;
    public volatile long accelTimestampNs = 0;
    public volatile int accelAccuracy = 0;
    public volatile float gx, gy, gz;
    public volatile long gyroTimestampNs = 0;
    public volatile int gyroAccuracy = 0;
    public volatile double accelHz = 0.0;
    public volatile double gyroHz = 0.0;

    private volatile boolean mRunning = false;
    private volatile boolean mRecording = false;

    // CSV state (touched on the sensor thread only).
    private BufferedWriter mWriter = null;
    private volatile File mCsvFile = null;
    private File mMetaFile = null;
    private long mCsvFirstTimestampNs = -1L;
    private long mCsvStartWallMs = 0L;
    private volatile long mCsvRows = 0L;
    private volatile long mCsvAccelRows = 0L;
    private volatile long mCsvGyroRows = 0L;
    private int mCsvSinceFlush = 0;
    private volatile String mCsvError = "";
    private volatile long mCsvLastTimestampNs = -1L;

    // Rate window (sensor thread only).
    private long mRateWindowStartNs = 0L;
    private long mRateBaseAccel = 0L;
    private long mRateBaseGyro = 0L;

    public ImuCapture(Context context) {
        mSensorManager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        mSensorThread = new HandlerThread("xunjing-imu");
        mSensorThread.start();
        mSensorHandler = new Handler(mSensorThread.getLooper());
        readSensors();
    }

    private void readSensors() {
        if (mSensorManager == null) return;
        try {
            mAccel = mSensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
            mGyro = mSensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        } catch (Throwable t) {
            Log.w(TAG, "getDefaultSensor: " + t);
        }
        fillMeta(mAccel, accelMeta);
        fillMeta(mGyro, gyroMeta);
        Log.i(TAG, "IMU init accel=" + (mAccel == null ? "none" : accelMeta.name + " @" + accelMeta.vendor)
                + " gyro=" + (mGyro == null ? "none" : gyroMeta.name + " @" + gyroMeta.vendor)
                + " delay=" + REQUESTED_DELAY_NAME);
    }

    private static void fillMeta(Sensor s, SensorMeta m) {
        if (s == null) return;
        m.available = true;
        m.name = String.valueOf(s.getName());
        m.vendor = String.valueOf(s.getVendor());
        m.maxRange = s.getMaximumRange();
        m.resolution = s.getResolution();
        m.power = s.getPower();
        m.minDelayUs = s.getMinDelay();
        m.maxDelayUs = s.getMaxDelay();
        m.type = s.getType();
    }

    public boolean hasAccel() { return mAccel != null; }
    public boolean hasGyro() { return mGyro != null; }
    public boolean hasAnySensor() { return mAccel != null || mGyro != null; }
    public boolean isRunning() { return mRunning; }
    public boolean isRecording() { return mRecording; }
    public File getCsvFile() { return mCsvFile; }
    public long getCsvRows() { return mCsvRows; }
    public long getCsvAccelRows() { return mCsvAccelRows; }
    public long getCsvGyroRows() { return mCsvGyroRows; }
    public long getCsvFirstTimestampNs() { return mCsvFirstTimestampNs; }
    public long getCsvLastTimestampNs() { return mCsvLastTimestampNs; }
    public String getCsvError() { return mCsvError; }

    public void start() {
        if (mRunning || mSensorManager == null) return;
        if (mAccel == null && mGyro == null) return;
        mRateWindowStartNs = 0L;
        mRateBaseAccel = accelCount;
        mRateBaseGyro = gyroCount;
        if (mAccel != null) mSensorManager.registerListener(mAccelListener, mAccel, REQUESTED_DELAY, mSensorHandler);
        if (mGyro != null) mSensorManager.registerListener(mGyroListener, mGyro, REQUESTED_DELAY, mSensorHandler);
        mRunning = true;
        Log.i(TAG, "IMU start delay=" + REQUESTED_DELAY_NAME + " accel=" + (mAccel != null) + " gyro=" + (mGyro != null));
    }

    public void stop() {
        if (mRecording) stopCsv();
        if (mSensorManager != null) {
            mSensorManager.unregisterListener(mAccelListener);
            mSensorManager.unregisterListener(mGyroListener);
        }
        mRunning = false;
        Log.i(TAG, "IMU stop (accel=" + accelCount + " gyro=" + gyroCount + ")");
    }

    /** Stops sensors and releases the sensor thread. */
    public void shutdown() {
        stop();
        mSensorThread.quitSafely();
    }

    private void noteRate(boolean accel, long timestampNs) {
        if (mRateWindowStartNs == 0L) {
            mRateWindowStartNs = timestampNs;
            mRateBaseAccel = accelCount;
            mRateBaseGyro = gyroCount;
            return;
        }
        final long dt = timestampNs - mRateWindowStartNs;
        if (dt >= 500_000_000L) {
            final double sec = dt / 1e9;
            if (sec > 0.0) {
                accelHz = (accelCount - mRateBaseAccel) / sec;
                gyroHz = (gyroCount - mRateBaseGyro) / sec;
            }
            mRateWindowStartNs = timestampNs;
            mRateBaseAccel = accelCount;
            mRateBaseGyro = gyroCount;
        }
    }

    private final SensorEventListener mAccelListener = new SensorEventListener() {
        @Override
        public void onSensorChanged(SensorEvent event) {
            if (event.values == null || event.values.length < 3) return;
            ax = event.values[0];
            ay = event.values[1];
            az = event.values[2];
            accelTimestampNs = event.timestamp;
            accelAccuracy = event.accuracy;
            accelCount++;
            noteRate(true, event.timestamp);
            writeCsvRow("accel", event.timestamp, ax, ay, az, event.accuracy);
        }

        @Override
        public void onAccuracyChanged(Sensor sensor, int accuracy) {
            accelAccuracy = accuracy;
        }
    };

    private final SensorEventListener mGyroListener = new SensorEventListener() {
        @Override
        public void onSensorChanged(SensorEvent event) {
            if (event.values == null || event.values.length < 3) return;
            gx = event.values[0];
            gy = event.values[1];
            gz = event.values[2];
            gyroTimestampNs = event.timestamp;
            gyroAccuracy = event.accuracy;
            gyroCount++;
            noteRate(false, event.timestamp);
            writeCsvRow("gyro", event.timestamp, gx, gy, gz, event.accuracy);
        }

        @Override
        public void onAccuracyChanged(Sensor sensor, int accuracy) {
            gyroAccuracy = accuracy;
        }
    };

    private static String stamp() {
        return new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
    }

    /**
     * Starts a CSV recording in dir. The file is created immediately (header written) and rows
     * are appended on the sensor thread. Returns the file, or null on failure.
     */
    public synchronized File startCsv(File dir) {
        if (mRecording && mCsvFile != null) return mCsvFile;
        if (!hasAnySensor()) return null;
        mCsvError = "";
        try {
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("mkdirs failed: " + dir);
            final String base = "imu_" + stamp();
            mCsvFile = new File(dir, base + ".csv");
            mMetaFile = new File(dir, base + ".meta.json");
            mWriter = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(mCsvFile), StandardCharsets.UTF_8), 8192);
            mWriter.write("timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy\n");
            mWriter.flush();
            mCsvFirstTimestampNs = -1L;
            mCsvStartWallMs = System.currentTimeMillis();
            mCsvRows = 0L;
            mCsvAccelRows = 0L;
            mCsvGyroRows = 0L;
            mCsvLastTimestampNs = -1L;
            mCsvSinceFlush = 0;
            mRecording = true;
            Log.i(TAG, "CSV start file=" + mCsvFile.getAbsolutePath());
            return mCsvFile;
        } catch (Throwable t) {
            mCsvError = t.getClass().getSimpleName() + ": " + t.getMessage();
            closeWriterQuietly();
            mRecording = false;
            Log.e(TAG, "CSV start failed: " + mCsvError, t);
            return null;
        }
    }

    private void writeCsvRow(String sensor, long tsNs, float x, float y, float z, int accuracy) {
        if (!mRecording || mWriter == null) return;
        try {
            if (mCsvFirstTimestampNs < 0L) mCsvFirstTimestampNs = tsNs;
            mCsvLastTimestampNs = tsNs;
            final long elapsed = tsNs - mCsvFirstTimestampNs;
            mWriter.write(String.format(Locale.US, "%d,%d,%s,%.7f,%.7f,%.7f,%d\n",
                    tsNs, elapsed, sensor, x, y, z, accuracy));
            mCsvRows++;
            if ("accel".equals(sensor)) mCsvAccelRows++; else if ("gyro".equals(sensor)) mCsvGyroRows++;
            mCsvSinceFlush++;
            if (mCsvSinceFlush >= 20) {
                mWriter.flush();
                mCsvSinceFlush = 0;
            }
        } catch (Throwable t) {
            mCsvError = "write: " + t.getClass().getSimpleName() + ": " + t.getMessage();
            Log.e(TAG, "CSV write failed", t);
            mRecording = false;
            closeWriterQuietly();
        }
    }

    /** Stops CSV recording, flushes/closes and writes imu_meta.json. Returns the CSV file. */
    public synchronized File stopCsv() {
        if (!mRecording && mWriter == null) return mCsvFile;
        final File out = mCsvFile;
        mRecording = false;
        try {
            if (mWriter != null) {
                mWriter.flush();
                mWriter.close();
            }
        } catch (Throwable t) {
            mCsvError = "close: " + t;
            Log.w(TAG, "CSV close: " + t);
        } finally {
            mWriter = null;
            mCsvSinceFlush = 0;
        }
        writeMeta(out);
        Log.i(TAG, "CSV stop file=" + (out == null ? "null" : out.getAbsolutePath()) + " rows=" + mCsvRows
                + " accel=" + mCsvAccelRows + " gyro=" + mCsvGyroRows + " error=" + mCsvError);
        return out;
    }

    private void writeMeta(File csvFile) {
        if (mMetaFile == null) return;
        try {
            JSONObject o = new JSONObject();
            o.put("schema", "xunjing.android.imu_capture.v1");
            o.put("csv_file", csvFile == null ? "" : csvFile.getName());
            o.put("requested_delay", REQUESTED_DELAY_NAME);
            o.put("requested_delay_us", 20000);
            o.put("start_utc_ms", mCsvStartWallMs);
            o.put("stop_utc_ms", System.currentTimeMillis());
            o.put("rows_total", mCsvRows);
            o.put("rows_accel", mCsvAccelRows);
            o.put("rows_gyro", mCsvGyroRows);
            o.put("first_timestamp_ns", mCsvFirstTimestampNs);
            o.put("error", mCsvError);
            o.put("note", "SensorEvent.timestamp is nanoseconds since boot; elapsed_ns is relative to the first recorded event; raw values are SensorEvent.values (accel m/s^2, gyro rad/s); no calibration applied.");
            JSONObject a = new JSONObject();
            a.put("available", accelMeta.available); a.put("name", accelMeta.name); a.put("vendor", accelMeta.vendor);
            a.put("max_range", accelMeta.maxRange); a.put("resolution", accelMeta.resolution);
            a.put("min_delay_us", accelMeta.minDelayUs); a.put("max_delay_us", accelMeta.maxDelayUs);
            o.put("accelerometer", a);
            JSONObject g = new JSONObject();
            g.put("available", gyroMeta.available); g.put("name", gyroMeta.name); g.put("vendor", gyroMeta.vendor);
            g.put("max_range", gyroMeta.maxRange); g.put("resolution", gyroMeta.resolution);
            g.put("min_delay_us", gyroMeta.minDelayUs); g.put("max_delay_us", gyroMeta.maxDelayUs);
            o.put("gyroscope", g);
            OutputStreamWriter w = new OutputStreamWriter(new FileOutputStream(mMetaFile), StandardCharsets.UTF_8);
            try {
                w.write(o.toString(2));
                w.write("\n");
            } finally {
                w.close();
            }
        } catch (Throwable t) {
            Log.w(TAG, "writeMeta: " + t);
        }
    }

    private void closeWriterQuietly() {
        try {
            if (mWriter != null) mWriter.close();
        } catch (Throwable ignored) {
            // best effort
        }
        mWriter = null;
    }

    public String describeSensors() {
        StringBuilder sb = new StringBuilder();
        sb.append("加速度计: ");
        if (accelMeta.available) {
            sb.append(accelMeta.name).append(" @ ").append(accelMeta.vendor)
                    .append(String.format(Locale.US, " · 量程 ±%.1f m/s² · 分辨率 %.5f", accelMeta.maxRange, accelMeta.resolution));
        } else sb.append("不可用（设备未报告 TYPE_ACCELEROMETER）");
        sb.append('\n');
        sb.append("陀螺仪: ");
        if (gyroMeta.available) {
            sb.append(gyroMeta.name).append(" @ ").append(gyroMeta.vendor)
                    .append(String.format(Locale.US, " · 量程 ±%.2f rad/s · 分辨率 %.6f", gyroMeta.maxRange, gyroMeta.resolution));
        } else sb.append("不可用（设备未报告 TYPE_GYROSCOPE）");
        sb.append('\n');
        sb.append("采样注册: ").append(REQUESTED_DELAY_NAME)
                .append(" · minDelay accel=").append(accelMeta.minDelayUs).append("µs, gyro=").append(gyroMeta.minDelayUs).append("µs\n");
        sb.append("权限: 加速度计/陀螺仪无需运行时权限；manifest 声明 normal 权限 HIGH_SAMPLING_RATE_SENSORS（>200Hz 时才需要，当前 GAME 档 ~50Hz 不依赖它）");
        return sb.toString();
    }

    public String liveText() {
        final String accelT = accelTimestampNs > 0
                ? String.format(Locale.US, "t=%.3f s (ts=%d ns)", accelTimestampNs / 1e9, accelTimestampNs) : "t=—";
        final String gyroT = gyroTimestampNs > 0
                ? String.format(Locale.US, "t=%.3f s (ts=%d ns)", gyroTimestampNs / 1e9, gyroTimestampNs) : "t=—";
        return String.format(Locale.US,
                "加速度计 (m/s²): x=%+.4f  y=%+.4f  z=%+.4f  · %s\n  样本=%d · acc=%d · %.1f Hz\n"
                        + "陀螺仪 (rad/s): x=%+.5f  y=%+.5f  z=%+.5f  · %s\n  样本=%d · acc=%d · %.1f Hz",
                ax, ay, az, accelT, accelCount, accelAccuracy, accelHz,
                gx, gy, gz, gyroT, gyroCount, gyroAccuracy, gyroHz);
    }

    public String csvStatusText() {
        if (mRecording && mCsvFile != null) {
            return "● 正在记录 IMU CSV · 行数 " + mCsvRows + " · " + mCsvFile.getAbsolutePath();
        }
        if (mCsvFile != null) {
            return "● IMU CSV 已停止 · 行数 " + mCsvRows + (mCsvError.isEmpty() ? "" : " · 错误: " + mCsvError)
                    + "\n" + mCsvFile.getAbsolutePath();
        }
        return "尚未记录 IMU CSV";
    }

    /** Immutable snapshot of the latest accel/gyro samples for photo sidecars (any thread). */
    public static final class Snapshot {
        public boolean accelAvailable = false;
        public boolean gyroAvailable = false;
        public float ax, ay, az;
        public float gx, gy, gz;
        public long accelTimestampNs = 0L;
        public long gyroTimestampNs = 0L;
        public int accelAccuracy = 0;
        public int gyroAccuracy = 0;
        public long accelCount = 0L;
        public long gyroCount = 0L;
        public double accelHz = 0.0;
        public double gyroHz = 0.0;
    }

    public Snapshot snapshot() {
        final Snapshot s = new Snapshot();
        s.accelAvailable = accelMeta.available;
        s.gyroAvailable = gyroMeta.available;
        s.ax = ax; s.ay = ay; s.az = az;
        s.gx = gx; s.gy = gy; s.gz = gz;
        s.accelTimestampNs = accelTimestampNs;
        s.gyroTimestampNs = gyroTimestampNs;
        s.accelAccuracy = accelAccuracy;
        s.gyroAccuracy = gyroAccuracy;
        s.accelCount = accelCount;
        s.gyroCount = gyroCount;
        s.accelHz = accelHz;
        s.gyroHz = gyroHz;
        return s;
    }
}
