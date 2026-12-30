package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.TimeZone;

/**
 * v24-A in-app ChArUco calibration orchestration:
 *   frames + imu.csv -> CharucoNative (K/D/RMS + per-frame board/camera pose)
 *                   -> OnDeviceHandEye.estimate (R_cam_imu, td, bias, QC)
 *                   -> calibration profile JSON (CalibrationProfileStore-compatible).
 *
 * Truthfulness:
 *  - verified=true ONLY when intrinsic RMS<=1.0 px on >=10 used frames AND rotation
 *    hand-eye QC passes AND camera timestamp source is REALTIME (same clock as IMU).
 *  - translation (t_cam_imu) is NOT estimated from monocular data. t is [0,0,0] with
 *    translation_estimated=false / translation_status="not_estimated".
 *  - On failure the profile keeps K/D diagnostics but OMITS extrinsics.R/quaternion
 *    so CalibrationProfileStore never classifies it FULL; diagnostics live under
 *    handeye_diagnostic. (No change to CalibrationProfileStore is required.)
 */
public final class CharucoCalibEngine {
    private static final String TAG = "XunjingCharuco";
    public static final String SCHEMA = "xunjing.calibration_profile.v1";

    public static final double RMS_PASS_PX = 1.0;
    public static final double RMS_WARN_PX = 1.5;
    public static final int MIN_VERIFIED_FRAMES = 10;
    public static final double HAND_RES_MEDIAN_MAX_DEG = 2.0;
    public static final double HAND_RES_P90_MAX_DEG = 4.0;
    public static final double HAND_SPLIT_MAX_DEG = 2.0;
    public static final double HAND_TD_CI_MAX_MS = 12.0;
    public static final double GYRO_ACTIVE_STD = 0.05;
    public static final int GYRO_MIN_ACTIVE_AXES = 2;

    public static final class FrameEntry {
        public File file;
        public long timestampNs;
    }

    public static final class ImuSeries {
        public double[] gyroT = new double[0];
        public double[][] gyro = new double[0][];
        public double[] accelT = new double[0];
        public double[][] accel = new double[0][];
        public int rows = 0;
        public String file = "";
    }

    public static final class SessionData {
        public File dir;
        public BoardSpec board;
        public String cameraId = "0";
        public int width = 0, height = 0;
        public int timestampSource = -1;
        public boolean demo = false;
        public List<FrameEntry> frames = new ArrayList<>();
        public ImuSeries imu = new ImuSeries();
        public JSONObject meta = new JSONObject();
    }

    public static final class BoardSpec {
        public String id = CharucoNative.BOARD_SCREEN_14X8;
        public String label = "屏幕 14×8";
        public int sx = 14, sy = 8;
        public float squareM = 0.025f, markerM = 0.01875f;
        public String dictionary = "DICT_4X4_100";
        public boolean legacy = true;
    }

    public static final class Result {
        public boolean ok = false, verified = false, demo = false;
        public String status = "not_run";
        public String message = "";
        public JSONObject calib = new JSONObject();
        public JSONObject qc = new JSONObject();
        public JSONObject profile = new JSONObject();
        public OnDeviceHandEye.Out handeye;
        public File profileFile;
        public String storeState = "";
        public String storeStateLabel = "";
    }

    private CharucoCalibEngine() {}

    /** v30: stage log to Logcat (XunjingCharuco) + AppLog CHARUCO for phone-side visibility. */
    private static void stage(String s) {
        Log.i(TAG, s);
        try { AppLog.event("CHARUCO", s); } catch (Throwable ignored) {}
    }

    // ------------------------------------------------------------------ reading
    public static String readText(File f) {
        try (FileInputStream in = new FileInputStream(f);
             java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream()) {
            byte[] b = new byte[8192];
            int n;
            while ((n = in.read(b)) > 0) bo.write(b, 0, n);
            return new String(bo.toByteArray(), StandardCharsets.UTF_8);
        } catch (Throwable t) {
            return "";
        }
    }

    public static void writeText(File f, String text) throws Exception {
        File p = f.getParentFile();
        if (p != null && !p.exists()) p.mkdirs();
        try (FileOutputStream o = new FileOutputStream(f)) {
            o.write(text.getBytes(StandardCharsets.UTF_8));
            o.flush();
        }
    }

    /** Parses the ImuCapture CSV format: timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy. */
    public static ImuSeries loadImuCsv(File csv) {
        ImuSeries s = new ImuSeries();
        s.file = csv == null ? "" : csv.getAbsolutePath();
        if (csv == null || !csv.isFile()) return s;
        List<double[]> g = new ArrayList<>(), a = new ArrayList<>();
        try (BufferedReader br = new BufferedReader(new InputStreamReader(new FileInputStream(csv), StandardCharsets.UTF_8))) {
            String line;
            while ((line = br.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("#")) continue;
                if (line.startsWith("timestamp")) continue;
                String[] p = line.split(",");
                if (p.length < 6) continue;
                try {
                    long ts = Long.parseLong(p[0].trim());
                    String sensor = p.length >= 7 ? p[2].trim().toLowerCase(Locale.US) : "";
                    int off = p.length >= 7 ? 3 : 1;
                    if (p.length == 6) { sensor = line.toLowerCase(Locale.US).contains("gyro") ? "gyro" : "accel"; off = 1; }
                    double x = Double.parseDouble(p[off].trim());
                    double y = Double.parseDouble(p[off + 1].trim());
                    double z = Double.parseDouble(p[off + 2].trim());
                    double sec = ts / 1e9;
                    s.rows++;
                    if (sensor.contains("gyro")) g.add(new double[]{sec, x, y, z});
                    else if (sensor.contains("accel")) a.add(new double[]{sec, x, y, z});
                } catch (Throwable ignored) {}
            }
        } catch (Throwable t) {
            Log.w(TAG, "IMU CSV read failed: " + t);
        }
        g.sort(Comparator.comparingDouble(o -> o[0]));
        a.sort(Comparator.comparingDouble(o -> o[0]));
        s.gyroT = new double[g.size()]; s.gyro = new double[g.size()][];
        for (int i = 0; i < g.size(); i++) { s.gyroT[i] = g.get(i)[0]; s.gyro[i] = new double[]{g.get(i)[1], g.get(i)[2], g.get(i)[3]}; }
        s.accelT = new double[a.size()]; s.accel = new double[a.size()][];
        for (int i = 0; i < a.size(); i++) { s.accelT[i] = a.get(i)[0]; s.accel[i] = new double[]{a.get(i)[1], a.get(i)[2], a.get(i)[3]}; }
        return s;
    }

    public static BoardSpec boardFromJson(JSONObject b) {
        BoardSpec s = new BoardSpec();
        if (b == null) return s;
        s.sx = b.optInt("squares_x", 14);
        s.sy = b.optInt("squares_y", 8);
        s.squareM = (float) b.optDouble("square_length_m", 0.025);
        s.markerM = (float) b.optDouble("marker_length_m", 0.01875);
        s.dictionary = b.optString("dictionary", "DICT_4X4_100");
        s.legacy = b.optBoolean("legacy_pattern", true);
        if (s.sx == CharucoNative.A3_SX && s.sy == CharucoNative.A3_SY) {
            s.id = CharucoNative.BOARD_A3_10X7; s.label = "A3 10×7";
        } else if (s.sx == CharucoNative.SCREEN_SX && s.sy == CharucoNative.SCREEN_SY) {
            s.id = CharucoNative.BOARD_SCREEN_14X8; s.label = "屏幕 14×8";
        } else {
            s.id = "custom_" + s.sx + "x" + s.sy;
            s.label = "自定义 " + s.sx + "×" + s.sy;
        }
        return s;
    }

    /** Loads a session directory: meta.json + frames + imu.csv (live-captured or pushed offline demo). */
    public static SessionData loadSession(File dir) throws Exception {
        SessionData d = new SessionData();
        d.dir = dir;
        File mf = new File(dir, "meta.json");
        JSONObject meta = new JSONObject(readText(mf));
        d.meta = meta;
        d.demo = meta.optBoolean("demo", false) || dir.getName().toLowerCase(Locale.US).contains("demo");
        d.board = boardFromJson(meta.optJSONObject("board"));
        JSONObject cam = meta.optJSONObject("camera");
        if (cam != null) {
            d.cameraId = cam.optString("id", d.cameraId);
            d.width = cam.optInt("width", 0); d.height = cam.optInt("height", 0);
            d.timestampSource = cam.optInt("timestamp_source", d.timestampSource);
        }
        String imuRel = meta.optString("imu_csv", "imu.csv");
        File csv = new File(dir, imuRel);
        if (!csv.isFile() && dir.getName().equals("charuco_demo")) {
            File[] cands = dir.listFiles();
            if (cands != null) for (File c : cands) if (c.isFile() && c.getName().toLowerCase(Locale.US).endsWith(".csv")) { csv = c; break; }
        }
        d.imu = loadImuCsv(csv);
        JSONArray fa = meta.optJSONArray("frames");
        if (fa != null) {
            for (int i = 0; i < fa.length(); i++) {
                JSONObject o = fa.optJSONObject(i);
                if (o == null) continue;
                File f = new File(dir, o.optString("file", ""));
                if (!f.isFile()) continue;
                FrameEntry fe = new FrameEntry();
                fe.file = f;
                fe.timestampNs = o.optLong("timestamp_ns", 0L);
                if (fe.timestampNs > 0) d.frames.add(fe);
            }
        }
        if (d.frames.isEmpty()) {
            File fdir = new File(dir, "frames");
            File[] arr = fdir.listFiles();
            if (arr != null) {
                Arrays.sort(arr, Comparator.comparing(File::getName));
                for (File f : arr) {
                    String n = f.getName().toLowerCase(Locale.US);
                    if (!(n.endsWith(".jpg") || n.endsWith(".jpeg") || n.endsWith(".png"))) continue;
                    FrameEntry fe = new FrameEntry(); fe.file = f; fe.timestampNs = 0L; d.frames.add(fe);
                }
            }
        }
        return d;
    }

    // ------------------------------------------------------------------ main
    public static Result run(Context ctx, SessionData d, boolean saveToStore) {
        Result r = new Result();
        r.demo = d.demo;
        final long tRun = System.currentTimeMillis();
        try {
            r.status = "running";
            if (d.frames.size() < 3) { r.status = "failed"; r.message = "帧数不足：需要至少3张 ChArUco 图像（建议≥12，手眼建议≥30）"; return r; }
            stage("CHARUCO_RUN start frames=" + d.frames.size() + " demo=" + d.demo + " camera=" + d.cameraId
                    + " image=" + d.width + "x" + d.height + " gyro=" + d.imu.gyroT.length + " accel=" + d.imu.accelT.length
                    + " saveToStore=" + saveToStore);
            String[] paths = new String[d.frames.size()];
            for (int i = 0; i < paths.length; i++) paths[i] = d.frames.get(i).file.getAbsolutePath();
            long tNative = System.currentTimeMillis();
            stage("CHARUCO_NATIVE start frames=" + paths.length + " (ChArUco detect + calibrateCamera)");
            String cj = CharucoNative.nativeCalibrateCharuco(paths,
                    d.board.sx, d.board.sy, d.board.squareM, d.board.markerM, d.board.dictionary, d.board.legacy);
            stage("CHARUCO_NATIVE done ms=" + (System.currentTimeMillis() - tNative));
            JSONObject calib = new JSONObject(cj);
            r.calib = calib;
            if (!calib.optBoolean("ok", false)) {
                r.status = "intrinsics_failed";
                r.message = "ChArUco 内参标定失败: " + calib.optString("error", "unknown")
                        + " (可用帧 " + calib.optInt("n_used", 0) + "/" + calib.optInt("n_images", d.frames.size()) + ")";
                stage("CHARUCO_NATIVE fail error=" + calib.optString("error", "unknown")
                        + " n_used=" + calib.optInt("n_used", 0) + "/" + calib.optInt("n_images", d.frames.size()));
                return r;
            }
            double rms = calib.optDouble("rms_px", 999.0);
            int nUsed = calib.optInt("n_used", 0);
            r.ok = true;
            stage(String.format(Locale.US, "CHARUCO_INTRINSICS ok rms=%.4fpx used=%d/%d image=%s K=[%.2f,0,%.2f;0,%.2f,%.2f;0,0,1] rejected=%d",
                    rms, nUsed, calib.optInt("n_images", d.frames.size()), calib.optJSONArray("image_size"),
                    calib.optJSONArray("K") == null ? 0 : calib.optJSONArray("K").optDouble(0, 0),
                    calib.optJSONArray("K") == null ? 0 : calib.optJSONArray("K").optDouble(2, 0),
                    calib.optJSONArray("K") == null ? 0 : calib.optJSONArray("K").optDouble(4, 0),
                    calib.optJSONArray("K") == null ? 0 : calib.optJSONArray("K").optDouble(5, 0),
                    calib.optJSONArray("rejected") == null ? 0 : calib.optJSONArray("rejected").length()));

            // camera trajectory (in board frame) for rotation-only hand-eye
            JSONArray cframes = calib.optJSONArray("frames");
            List<Double> cT = new ArrayList<>();
            List<double[][]> cR = new ArrayList<>();
            List<double[]> cP = new ArrayList<>();
            if (cframes != null) {
                for (int i = 0; i < cframes.length(); i++) {
                    JSONObject f = cframes.optJSONObject(i);
                    if (f == null) continue;
                    String name = new File(f.optString("name", "")).getName();
                    long ts = 0;
                    for (FrameEntry fe : d.frames) if (fe.file.getName().equals(name)) { ts = fe.timestampNs; break; }
                    JSONArray rw = f.optJSONArray("R_wc");
                    JSONArray tw = f.optJSONArray("t_wc");
                    if (ts <= 0 || rw == null || rw.length() != 9 || tw == null || tw.length() != 3) continue;
                    cT.add(ts / 1e9);
                    cR.add(new double[][]{{rw.optDouble(0), rw.optDouble(1), rw.optDouble(2)},
                            {rw.optDouble(3), rw.optDouble(4), rw.optDouble(5)},
                            {rw.optDouble(6), rw.optDouble(7), rw.optDouble(8)}});
                    cP.add(new double[]{tw.optDouble(0), tw.optDouble(1), tw.optDouble(2)});
                }
            }
            int nPose = cT.size();
            boolean timebaseOk = d.timestampSource == 1;
            boolean rmsOk = rms <= RMS_PASS_PX && nUsed >= MIN_VERIFIED_FRAMES;

            OnDeviceHandEye.Out he = null;
            boolean heOk = false;
            JSONObject heQc = new JSONObject();
            if (nPose >= 2 && d.imu.gyroT.length >= 20) {
                double[] camT = new double[nPose];
                double[][][] camR = new double[nPose][][];
                double[][] camP = new double[nPose][];
                for (int i = 0; i < nPose; i++) { camT[i] = cT.get(i); camR[i] = cR.get(i); camP[i] = cP.get(i); }
                OnDeviceHandEye.F_SCALE = 0.02;
                long tHe = System.currentTimeMillis();
                stage("CHARUCO_HANDEYE start poses=" + nPose + " gyro=" + d.imu.gyroT.length + " accel=" + d.imu.accelT.length);
                he = OnDeviceHandEye.estimate(camT, camR, camP, d.imu.gyroT, d.imu.gyro, d.imu.accelT, d.imu.accel);
                stage(String.format(Locale.US, "CHARUCO_HANDEYE done ms=%d ok=%s pairs=%d resMed=%.3f resP90=%.3f split=%.3f td=%.2fms tdCI=%.2fms fail=%s",
                        System.currentTimeMillis() - tHe, he.ok, he.nPairs, he.resMedian, he.resP90, he.splitRDiff,
                        he.tdMs, he.tdGridSpanMs, he.ok ? "-" : String.valueOf(he.fail)));
                r.handeye = he;
                int activeAxes = 0;
                double gyroRate = 0.0, p95 = 0.0;
                try {
                    JSONObject st = he.stats;
                    gyroRate = st.optDouble("gyro_rate_hz", 0.0);
                    p95 = st.optDouble("gyro_norm_p95", 0.0);
                    JSONArray gs = st.optJSONArray("gyro_axis_std");
                    if (gs != null) for (int i = 0; i < gs.length(); i++) if (gs.optDouble(i, 0) >= GYRO_ACTIVE_STD) activeAxes++;
                } catch (Throwable ignored) {}
                heOk = he.ok
                        && he.nPairs >= 30
                        && he.resMedian <= HAND_RES_MEDIAN_MAX_DEG
                        && he.resP90 <= HAND_RES_P90_MAX_DEG
                        && he.splitRDiff <= HAND_SPLIT_MAX_DEG
                        && he.tdGridSpanMs <= HAND_TD_CI_MAX_MS
                        && gyroRate >= 20.0
                        && activeAxes >= GYRO_MIN_ACTIVE_AXES
                        && p95 >= 0.05;
                heQc.put("ok", he.ok);
                heQc.put("pairs", he.nPairs);
                heQc.put("cam_poses", he.nPoses);
                heQc.put("converged", he.converged);
                heQc.put("residual_median_deg", he.resMedian);
                heQc.put("residual_p90_deg", he.resP90);
                heQc.put("split_half_R_diff_deg", he.splitRDiff);
                heQc.put("td_ci_ms", he.tdGridSpanMs);
                heQc.put("td_ms", he.tdMs);
                heQc.put("gyro_rate_hz", gyroRate);
                heQc.put("gyro_norm_p95_rad_s", p95);
                heQc.put("gyro_active_axes", activeAxes);
                heQc.put("gates", new JSONObject()
                        .put("pairs_min", 30).put("residual_median_max_deg", HAND_RES_MEDIAN_MAX_DEG)
                        .put("residual_p90_max_deg", HAND_RES_P90_MAX_DEG)
                        .put("split_half_max_deg", HAND_SPLIT_MAX_DEG)
                        .put("td_ci_max_ms", HAND_TD_CI_MAX_MS)
                        .put("gyro_rate_min_hz", 20.0).put("gyro_active_axes_min", GYRO_MIN_ACTIVE_AXES)
                        .put("gyro_p95_min_rad_s", 0.05));
                if (!he.ok) heQc.put("fail", he.fail);
            } else {
                heQc.put("ok", false);
                heQc.put("fail", "no_usable_camera_poses_or_gyro (poses=" + nPose + ", gyro=" + d.imu.gyroT.length + ")");
            }

            boolean verified = r.ok && rmsOk && heOk && timebaseOk;
            r.verified = verified;
            JSONObject qc = new JSONObject();
            qc.put("rms_px", rms); qc.put("rms_pass_px", RMS_PASS_PX); qc.put("rms_ok", rmsOk);
            qc.put("n_used", nUsed); qc.put("min_frames", MIN_VERIFIED_FRAMES);
            qc.put("timebase_realtime", timebaseOk); qc.put("timestamp_source", d.timestampSource);
            qc.put("handeye_qc_ok", heOk); qc.put("handeye", heQc);
            qc.put("translation_estimated", false);
            qc.put("translation_note", "monocular ChArUco+gyro rotation-only; t_cam_imu NOT observable/estimated");
            r.qc = qc;

            // ----- profile JSON -----
            JSONObject profile = new JSONObject();
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            String safeCam = d.cameraId.replaceAll("[^A-Za-z0-9_\\-]", "_");
            String profileId = "charuco_" + safeCam + "_" + stamp + (verified ? "" : "_unverified");
            profile.put("schema", SCHEMA);
            profile.put("profile_id", profileId);
            profile.put("camera_id", d.cameraId);
            profile.put("source", d.demo ? "in_app_charuco_v24_demo" : "in_app_charuco_v24_live");
            profile.put("demo", d.demo);
            profile.put("calibrated_at", isoUtc());
            profile.put("verified", verified);
            String vstatus = verified ? "verified" : "unverified";
            List<String> reasons = new ArrayList<>();
            if (!rmsOk) reasons.add("rms_or_frames_not_pass(rms=" + String.format(Locale.US, "%.3f", rms) + "px,n_used=" + nUsed + ")");
            if (!heOk) reasons.add("handeye_qc_not_pass");
            if (!timebaseOk) reasons.add("timestamp_source_not_realtime(" + d.timestampSource + ")");
            if (reasons.size() > 0) vstatus += ":" + String.join(";", reasons);
            profile.put("verification_status", vstatus);
            profile.put("verification", new JSONObject()
                    .put("rms_px", rms).put("rms_pass_px", RMS_PASS_PX).put("rms_ok", rmsOk)
                    .put("n_images_used", nUsed).put("n_images_total", calib.optInt("n_images", d.frames.size()))
                    .put("timebase_realtime", timebaseOk).put("handeye_qc_ok", heOk)
                    .put("verified_rule", "verified = (rms<=1.0px && n_used>=10) AND rotation hand-eye QC (pairs>=30, median<=2deg, p90<=4deg, split<=2deg, td_ci<=12ms, gyro excitation) AND timestamps REALTIME")
                    .put("reasons", new JSONArray(reasons)));

            JSONObject intr = new JSONObject();
            JSONArray K = calib.optJSONArray("K");
            JSONArray D = calib.optJSONArray("D");
            JSONArray K3 = new JSONArray();
            if (K != null && K.length() == 9) {
                K3.put(new JSONArray().put(K.optDouble(0)).put(K.optDouble(1)).put(K.optDouble(2)));
                K3.put(new JSONArray().put(K.optDouble(3)).put(K.optDouble(4)).put(K.optDouble(5)));
                K3.put(new JSONArray().put(K.optDouble(6)).put(K.optDouble(7)).put(K.optDouble(8)));
            }
            intr.put("K", K3); intr.put("D", D != null ? D : new JSONArray());
            JSONArray isz = calib.optJSONArray("image_size");
            if (isz != null) intr.put("image_size", isz);
            intr.put("rms_px", rms); intr.put("n_images", nUsed);
            intr.put("distortion_model", "plumb_bob (k1,k2,p1,p2,k3)");
            profile.put("intrinsics", intr);
            profile.put("board", new JSONObject()
                    .put("id", d.board.id).put("squares_x", d.board.sx).put("squares_y", d.board.sy)
                    .put("square_length_m", d.board.squareM).put("marker_length_m", d.board.markerM)
                    .put("dictionary", d.board.dictionary).put("legacy_pattern", d.board.legacy)
                    .put("physical_note", "screen pattern assumed physical 25mm squares; verify on your display / use A3 board for best accuracy"));

            JSONObject ext = new JSONObject();
            ext.put("convention", "p_imu = R * p_cam + t");
            ext.put("translation_estimated", false);
            ext.put("translation_status", "not_estimated");
            ext.put("translation_note", "monocular ChArUco + gyro: only rotation R_cam_imu and timestamp offset are observable; t=[0,0,0] is a placeholder, NOT a calibrated lever arm");
            ext.put("t", new JSONArray().put(0).put(0).put(0));
            ext.put("rotation_estimated", heOk);
            ext.put("rotation_status", heOk ? "estimated_handeye_qc_pass" : (he != null && he.ok ? "estimated_handeye_qc_fail" : "not_estimated"));
            if (he != null && he.ok) {
                ext.put("timeshift_s", he.tdMs / 1000.0);
                ext.put("timeshift_ms", he.tdMs);
                ext.put("timeshift_convention", "t_imu = t_cam_stamp + timeshift_s");
                ext.put("td_ci_ms", he.tdGridSpanMs);
                ext.put("residual_median_deg", he.resMedian);
                ext.put("residual_p90_deg", he.resP90);
                ext.put("split_half_R_diff_deg", he.splitRDiff);
                ext.put("pairs", he.nPairs);
                ext.put("bias_rad_s", new JSONArray().put(he.bias[0]).put(he.bias[1]).put(he.bias[2]));
                ext.put("qc_passed", heOk);
            }
            // Profile-store compatibility: only a FULLY verified result exposes R/quaternion
            // (so an unverified/failed estimate can never be auto-selected as FULL by the store).
            if (verified && he.ok) {
                double[][] R_imu_cam = OnDeviceHandEye.transpose(he.R); // p_imu = R_CI^T p_cam
                JSONArray R3 = new JSONArray();
                for (int rr = 0; rr < 3; rr++) R3.put(new JSONArray().put(R_imu_cam[rr][0]).put(R_imu_cam[rr][1]).put(R_imu_cam[rr][2]));
                ext.put("R", R3);
                ext.put("quaternion_xyzw", new JSONArray()
                        .put(quatXyzw(R_imu_cam)[0]).put(quatXyzw(R_imu_cam)[1])
                        .put(quatXyzw(R_imu_cam)[2]).put(quatXyzw(R_imu_cam)[3]));
                ext.put("R_source", "transpose(R_cam_imu) from OnDeviceHandEye");
            }
            profile.put("extrinsics", ext);

            if (he != null && he.ok) {
                JSONObject diag = new JSONObject();
                diag.put("R_cam_imu", new JSONArray().put(new JSONArray().put(he.R[0][0]).put(he.R[0][1]).put(he.R[0][2]))
                        .put(new JSONArray().put(he.R[1][0]).put(he.R[1][1]).put(he.R[1][2]))
                        .put(new JSONArray().put(he.R[2][0]).put(he.R[2][1]).put(he.R[2][2])));
                diag.put("R_imu_cam", new JSONArray().put(new JSONArray().put(OnDeviceHandEye.transpose(he.R)[0][0]).put(OnDeviceHandEye.transpose(he.R)[0][1]).put(OnDeviceHandEye.transpose(he.R)[0][2]))
                        .put(new JSONArray().put(OnDeviceHandEye.transpose(he.R)[1][0]).put(OnDeviceHandEye.transpose(he.R)[1][1]).put(OnDeviceHandEye.transpose(he.R)[1][2]))
                        .put(new JSONArray().put(OnDeviceHandEye.transpose(he.R)[2][0]).put(OnDeviceHandEye.transpose(he.R)[2][1]).put(OnDeviceHandEye.transpose(he.R)[2][2])));
                diag.put("euler_xyz_deg", new JSONArray().put(he.eulerDeg[0]).put(he.eulerDeg[1]).put(he.eulerDeg[2]));
                diag.put("td_ms", he.tdMs); diag.put("td_ci_ms", he.tdGridSpanMs);
                diag.put("residual_median_deg", he.resMedian); diag.put("residual_p90_deg", he.resP90);
                diag.put("split_half_R_diff_deg", he.splitRDiff); diag.put("pairs", he.nPairs);
                diag.put("converged", he.converged); diag.put("qc_passed", heOk);
                diag.put("engine", "com.xunjing.slam.OnDeviceHandEye (rotation-only Java; no t_cam_imu)");
                profile.put("handeye_diagnostic", diag);
            } else {
                profile.put("handeye_diagnostic", new JSONObject().put("ok", false).put("fail", he == null ? "not_run" : he.fail));
            }

            r.profile = profile;
            if (saveToStore) {
                File base = null;
                try { base = ctx.getExternalFilesDir(null); } catch (Throwable ignored) {}
                if (base == null) base = ctx.getFilesDir();
                File dir = new File(base, "calibration");
                if (!dir.exists()) dir.mkdirs();
                File out = new File(dir, profileId + ".json");
                writeText(out, profile.toString(2));
                r.profileFile = out;
                try {
                    CalibrationProfileStore store = new CalibrationProfileStore(ctx);
                    CalibrationProfileStore.Evaluation ev = store.evaluate(d.cameraId);
                    r.storeState = ev.state;
                    r.storeStateLabel = ev.stateLabel();
                } catch (Throwable t) {
                    r.storeState = "error:" + t;
                }
            }
            r.status = verified ? "verified" : "unverified";
            r.message = (verified ? "标定通过：RMS " : "未通过 verified：RMS ")
                    + String.format(Locale.US, "%.3f", rms) + " px / " + nUsed + " 帧；手眼QC=" + (heOk ? "通过" : "未通过")
                    + (timebaseOk ? "" : "；相机时基非REALTIME")
                    + (r.profileFile != null ? "\n档案：" + r.profileFile.getAbsolutePath() : "");
            Log.i(TAG, "CHARUCO_DONE verified=" + verified + " rms=" + rms + " used=" + nUsed
                    + " heOk=" + heOk + " td=" + (he != null ? he.tdMs : Double.NaN)
                    + " profile=" + (r.profileFile == null ? "" : r.profileFile.getAbsolutePath()) + " store=" + r.storeState);
            stage("CHARUCO_RESULT status=" + r.status + " verified=" + verified + " rms=" + rms + " used=" + nUsed
                    + " heOk=" + heOk + " totalMs=" + (System.currentTimeMillis() - tRun)
                    + " profile=" + (r.profileFile == null ? "" : r.profileFile.getName()) + " store=" + r.storeState);
            return r;
        } catch (Throwable t) {
            r.status = "error";
            r.message = "标定异常: " + t;
            Log.w(TAG, "CHARUCO_FAIL " + t, t);
            stage("CHARUCO_FAIL " + t + " totalMs=" + (System.currentTimeMillis() - tRun));
            return r;
        }
    }

    private static String isoUtc() {
        SimpleDateFormat f = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US);
        f.setTimeZone(TimeZone.getTimeZone("UTC"));
        return f.format(new Date());
    }

    private static double[] quatXyzw(double[][] R) {
        double tr = R[0][0] + R[1][1] + R[2][2];
        double qx, qy, qz, qw;
        if (tr > 0) {
            double s = Math.sqrt(tr + 1.0) * 2; qw = 0.25 * s; qx = (R[2][1] - R[1][2]) / s; qy = (R[0][2] - R[2][0]) / s; qz = (R[1][0] - R[0][1]) / s;
        } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
            double s = Math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2; qw = (R[2][1] - R[1][2]) / s; qx = 0.25 * s; qy = (R[0][1] + R[1][0]) / s; qz = (R[0][2] + R[2][0]) / s;
        } else if (R[1][1] > R[2][2]) {
            double s = Math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2; qw = (R[0][2] - R[2][0]) / s; qx = (R[0][1] + R[1][0]) / s; qy = 0.25 * s; qz = (R[1][2] + R[2][1]) / s;
        } else {
            double s = Math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2; qw = (R[1][0] - R[0][1]) / s; qx = (R[0][2] + R[2][0]) / s; qy = (R[1][2] + R[2][1]) / s; qz = 0.25 * s;
        }
        double n = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        return new double[]{qx / n, qy / n, qz / n, qw / n};
    }
}
