package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Xunjing calibration profile store for the v1.0 Studio.
 *
 * Profiles live in app-specific external files: <external-files>/calibration/*.json and are
 * re-scanned on demand. Supported schema (documented in README_STUDIO_UI_WORKFLOW.md):
 *
 * {
 *   "schema": "xunjing.calibration_profile.v1",
 *   "profile_id": "...", "camera_id": "<Camera2 id, e.g. 1>",
 *   "source": "...", "calibrated_at": "2026-...Z", "verified": true,
 *   "intrinsics": {"K": [[fx,0,cx],[0,fy,cy],[0,0,1]], "D": [k1,k2,p1,p2,k3], "image_size": [w,h]},
 *   "extrinsics": {
 *      "convention": "p_imu = R * p_cam + t",
 *      "R": [[...3x3...]], "t": [tx,ty,tz], "quaternion_xyzw": [qx,qy,qz,qw],
 *      "timeshift_s": 0.0
 *   }
 * }
 *
 * Only the evaluator's rule decides the hero state:
 *   FULL    = valid K (3x3, fx/fy>0) + D + valid R (or quaternion) + t  -> "已有内部参数" (green)
 *   PARTIAL = valid K + D but missing/invalid camera-IMU R/t             -> amber
 *   NONE    = no matching profile / invalid                             -> "未标定"
 * Camera2 factory focal-length estimates and LENS_POSE_* are NEVER used for the state.
 *
 * For compatibility, the PC tool's single-camera schema is accepted for PARTIAL only:
 *   camera_matrix_K / distortion_coefficients / created_utc (it still requires a matching camera_id;
 *   a profile without camera_id is not auto-matched to avoid applying PC/selftest intrinsics to a phone).
 */
public final class CalibrationProfileStore {
    private static final String TAG = "XunjingCalib";
    public static final String SCHEMA = "xunjing.calibration_profile.v1";
    public static final String STATE_FULL = "FULL";
    public static final String STATE_PARTIAL = "PARTIAL";
    public static final String STATE_NONE = "NONE";

    public static final class Profile {
        public File file;
        public String fileName = "";
        public JSONObject raw;
        public String profileId = "";
        public String cameraId = "";
        public String source = "";
        public String calibratedAt = "";
        public String verification = "unverified";
        public boolean verified = false;
        public double reprojectionRmsPx = Double.NaN;
        public double[][] K;
        public double[] D;
        public int[] imageSize;
        public double[][] R;
        public double[] t;
        public double[] quaternionXyzw;
        public boolean hasIntrinsics = false;
        public boolean hasExtrinsics = false;
        public boolean hasTimeshift = false;
        public double timeshiftS = 0.0;
        public String invalidReason = "";
        public int stateRank = 0; // 0 none/invalid, 1 partial, 2 full
        public String state = STATE_NONE;

        public boolean validK() {
            if (K == null || K.length != 3) return false;
            for (double[] row : K) {
                if (row == null || row.length != 3) return false;
                for (double v : row) if (!Double.isFinite(v)) return false;
            }
            return K[0][0] > 1.0 && K[1][1] > 1.0 && Math.abs(K[2][2] - 1.0) < 1e-6
                    && K[0][1] == 0.0 && K[1][0] == 0.0 && K[2][0] == 0.0 && K[2][1] == 0.0;
        }

        public boolean validD() {
            if (D == null) return false;
            if (D.length < 4 || D.length > 14) return false;
            for (double v : D) if (!Double.isFinite(v)) return false;
            return true;
        }

        public boolean validExtrinsics() {
            if (R == null || t == null) return false;
            if (R.length != 3 || t.length != 3) return false;
            for (double[] row : R) {
                if (row == null || row.length != 3) return false;
                for (double v : row) if (!Double.isFinite(v)) return false;
            }
            for (double v : t) if (!Double.isFinite(v)) return false;
            // Orthonormality + right-handedness sanity.
            double[][] rtr = new double[3][3];
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
                double s = 0;
                for (int k = 0; k < 3; k++) s += R[k][i] * R[k][j];
                rtr[i][j] = s;
            }
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
                if (Math.abs(rtr[i][j] - (i == j ? 1.0 : 0.0)) > 0.08) return false;
            }
            double det = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
                    - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
                    + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
            return det > 0.8;
        }
    }

    public static final class Evaluation {
        public String state = STATE_NONE;
        public Profile profile;
        public String cameraId = "";
        public String reason = "";
        public final List<Profile> scanned = new ArrayList<>();
        public int matchedCount = 0;
        public long evaluatedUtcMs = 0L;

        public String stateLabel() {
            switch (state) {
                case STATE_FULL: return "已有内部参数";
                case STATE_PARTIAL: return "已导入相机内参，尚缺相机-IMU 外参";
                default: return "未标定";
            }
        }

        public String shortChip() {
            switch (state) {
                case STATE_FULL: return "CALIBRATED · 完整标定档案";
                case STATE_PARTIAL: return "INTRINSICS ONLY · 仅相机内参";
                default: return "UNCALIBRATED · 仅出厂估算";
            }
        }

        public String subtitle() {
            switch (state) {
                case STATE_FULL:
                    return "相机内参 K/D + 相机-IMU 外参 R,t 已导入 · 来源档案 " + (profile == null ? "?" : profile.profileId);
                case STATE_PARTIAL:
                    return "K/D 有效；仍缺相机-IMU 外参 R,t（或 timeshift/外参无效）→ 尚不能作为 VIO 内部参数";
                default:
                    return "仅有 Camera2 出厂焦距估算；绝不把出厂估算当作真实标定或相机-IMU 外参";
            }
        }
    }

    private final File mDir;

    public CalibrationProfileStore(Context context) {
        File ext = null;
        try { ext = context.getExternalFilesDir(null); } catch (Throwable t) { Log.w(TAG, "getExternalFilesDir: " + t); }
        if (ext == null) ext = context.getFilesDir();
        mDir = new File(ext, "calibration");
        if (!mDir.exists()) {
            //noinspection ResultOfMethodCallIgnored
            mDir.mkdirs();
        }
    }

    public File getDir() { return mDir; }

    public List<Profile> scanProfiles() {
        final List<Profile> out = new ArrayList<>();
        final File[] files = mDir.listFiles();
        if (files == null) return out;
        final List<File> jsons = new ArrayList<>();
        for (File f : files) {
            if (f.isFile() && f.getName().toLowerCase(Locale.US).endsWith(".json")) jsons.add(f);
        }
        Collections.sort(jsons, new Comparator<File>() {
            @Override public int compare(File a, File b) { return a.getName().compareTo(b.getName()); }
        });
        for (File f : jsons) {
            try {
                final String text = StudioSessionStore.readText(f);
                final Profile p = parseProfile(new JSONObject(text), f);
                out.add(p);
                Log.i(TAG, "PROFILE scan file=" + f.getName() + " camera_id=" + p.cameraId + " state=" + p.state
                        + " profile_id=" + p.profileId + " reason=" + p.invalidReason);
            } catch (Throwable t) {
                Log.w(TAG, "PROFILE scan failed " + f.getName() + ": " + t);
            }
        }
        return out;
    }

    /** Parses and classifies one JSON object. Never treats factory estimates as calibration. */
    public static Profile parseProfile(JSONObject raw, File file) {
        final Profile p = new Profile();
        p.file = file;
        p.fileName = file == null ? "" : file.getName();
        p.raw = raw;
        p.profileId = firstNonEmpty(raw, "profile_id", "id", "name");
        if (p.profileId.isEmpty() && file != null) p.profileId = stripExt(file.getName());
        p.cameraId = firstNonEmpty(raw, "camera_id", "cameraId", "camera");
        p.source = firstNonEmpty(raw, "source", "software");
        if (p.source.isEmpty()) {
            JSONObject tool = raw.optJSONObject("tool");
            if (tool != null) p.source = firstNonEmpty(tool, "software", "name", "tool");
        }
        p.calibratedAt = firstNonEmpty(raw, "calibrated_at", "created_utc", "timestamp", "calibratedAt", "date");
        JSONObject verification = raw.optJSONObject("verification");
        if (raw.has("verified")) {
            p.verified = raw.optBoolean("verified", false);
            p.verification = p.verified ? "verified" : "unverified";
        } else if (verification != null) {
            final String st = firstNonEmpty(verification, "status", "state", "result");
            p.verification = st.isEmpty() ? "unverified" : st;
            p.verified = p.verification.toLowerCase(Locale.US).contains("verif") || p.verification.toLowerCase(Locale.US).contains("pass");
        } else if (raw.has("verification_status")) {
            p.verification = raw.optString("verification_status", "unverified");
            p.verified = p.verification.toLowerCase(Locale.US).contains("verif") || p.verification.toLowerCase(Locale.US).contains("pass");
        }
        p.reprojectionRmsPx = optDouble(raw, "reprojection_rms_px", "overall_reprojection_rms_px");

        // ---------- intrinsics K / D ----------
        final JSONObject intr = raw.optJSONObject("intrinsics");
        JSONArray kArr = null, dArr = null, imgArr = null;
        if (intr != null) {
            kArr = intr.optJSONArray("K");
            if (kArr == null) kArr = intr.optJSONArray("camera_matrix");
            dArr = intr.optJSONArray("D");
            if (dArr == null) dArr = intr.optJSONArray("distortion");
            imgArr = intr.optJSONArray("image_size");
        }
        if (kArr == null) kArr = raw.optJSONArray("K");
        if (kArr == null) kArr = raw.optJSONArray("camera_matrix_K");
        if (kArr == null) kArr = raw.optJSONArray("camera_matrix");
        if (dArr == null) dArr = raw.optJSONArray("D");
        if (dArr == null) dArr = raw.optJSONArray("distortion_coefficients");
        p.K = matrix3(kArr);
        p.D = doubleArray(dArr);
        JSONObject imgObj = intr != null ? intr.optJSONObject("image_size") : null;
        if (imgObj == null) imgObj = raw.optJSONObject("image_size");
        if (imgArr != null && imgArr.length() >= 2) {
            p.imageSize = new int[]{imgArr.optInt(0), imgArr.optInt(1)};
        } else if (imgObj != null) {
            p.imageSize = new int[]{imgObj.optInt("width", 0), imgObj.optInt("height", 0)};
        }
        // fx/fy/cx/cy fallback (PC tool has both K and these fields).
        if (p.K == null && raw.has("fx") && raw.has("fy") && raw.has("cx") && raw.has("cy")) {
            p.K = new double[][]{{raw.optDouble("fx"), 0.0, raw.optDouble("cx")}, {0.0, raw.optDouble("fy"), raw.optDouble("cy")}, {0.0, 0.0, 1.0}};
        }
        p.hasIntrinsics = p.validK() && p.validD();
        if (p.hasIntrinsics) {
            p.invalidReason = "";
        } else if (!p.validK()) {
            p.invalidReason = "K 缺失或无效（需 3x3 有限值、fx/fy>0、无倾斜、末行 0,0,1）";
        } else if (!p.validD()) {
            p.invalidReason = "D 缺失或无效（需 4~14 个有限系数；无畸变也要显式写 [0,0,0,0,0]）";
        }

        // ---------- camera-IMU extrinsics R / t / quaternion / timeshift ----------
        final JSONObject ext = raw.optJSONObject("extrinsics");
        JSONArray rArr = ext != null ? ext.optJSONArray("R") : null;
        if (rArr == null) rArr = raw.optJSONArray("R");
        if (rArr == null) rArr = raw.optJSONArray("R_cam_imu");
        JSONArray tArr = ext != null ? ext.optJSONArray("t") : null;
        if (tArr == null) tArr = raw.optJSONArray("t");
        if (tArr == null) tArr = raw.optJSONArray("t_cam_imu");
        if (tArr == null && ext != null) tArr = ext.optJSONArray("translation");
        if (tArr == null) tArr = raw.optJSONArray("translation");
        JSONArray qArr = null;
        if (ext != null) {
            qArr = ext.optJSONArray("quaternion_xyzw");
            if (qArr == null) qArr = ext.optJSONArray("quaternion");
            if (qArr == null) qArr = ext.optJSONArray("q_xyzw");
        }
        if (qArr == null) qArr = raw.optJSONArray("quaternion_xyzw");
        if (qArr == null) qArr = raw.optJSONArray("quaternion");
        p.t = doubleArray(tArr);
        p.quaternionXyzw = doubleArray(qArr);
        p.R = matrix3(rArr);
        if (p.R == null && p.quaternionXyzw != null && p.quaternionXyzw.length == 4) {
            p.R = quatXyzwToMatrix(p.quaternionXyzw);
        }
        if (p.R != null && p.quaternionXyzw == null) {
            p.quaternionXyzw = matrixToQuatXyzw(p.R);
        }
        // timeshift (seconds, t_imu - t_cam)
        Double ts = null;
        if (ext != null && ext.has("timeshift_s")) ts = ext.optDouble("timeshift_s");
        if (ts == null && ext != null && ext.has("timeshift")) ts = ext.optDouble("timeshift");
        if (ts == null && raw.has("timeshift_s")) ts = raw.optDouble("timeshift_s");
        if (ts == null && raw.has("timeshift")) ts = raw.optDouble("timeshift");
        p.hasTimeshift = ts != null && !ts.isNaN();
        p.timeshiftS = p.hasTimeshift ? ts : 0.0;
        p.hasExtrinsics = p.R != null && p.t != null && p.t.length == 3 && p.validExtrinsics();
        if (!p.hasExtrinsics) {
            if (p.R == null || p.t == null) {
                // keep the intrinsics reason if intrinsics already invalid; add external note later
            } else {
                p.invalidReason = "外参 R/t 无效（需 3x3 正交旋转矩阵 det≈+1 的 R 或单位四元数，以及 3 维有限 t）";
            }
        }
        if (p.hasIntrinsics) {
            if (p.hasExtrinsics) {
                p.state = STATE_FULL;
                p.stateRank = 2;
            } else {
                p.state = STATE_PARTIAL;
                p.stateRank = 1;
                if (p.invalidReason.isEmpty()) p.invalidReason = "缺相机-IMU 外参 R,t（或四元数 + t）";
            }
        } else {
            p.state = STATE_NONE;
            p.stateRank = 0;
        }
        if (p.cameraId.isEmpty()) {
            p.invalidReason = "缺 camera_id（不会自动匹配任何相机；请写入当前 Camera2 相机 ID，如 \"1\"）";
            if (p.stateRank > 0) { p.state = STATE_NONE; p.stateRank = 0; }
        }
        return p;
    }

    /** Scans the calibration dir and selects the best profile that matches the current camera id. */
    public Evaluation evaluate(String cameraId) {
        final Evaluation e = new Evaluation();
        e.cameraId = cameraId == null ? "" : cameraId;
        e.evaluatedUtcMs = System.currentTimeMillis();
        e.scanned.addAll(scanProfiles());
        final List<Profile> matched = new ArrayList<>();
        for (Profile p : e.scanned) {
            if (p.cameraId.isEmpty()) continue;
            if (e.cameraId.isEmpty() || p.cameraId.equals(e.cameraId)) matched.add(p);
        }
        e.matchedCount = matched.size();
        Collections.sort(matched, new Comparator<Profile>() {
            @Override public int compare(Profile a, Profile b) {
                int byRank = Integer.compare(b.stateRank, a.stateRank);
                if (byRank != 0) return byRank;
                int byVerified = Boolean.compare(b.verified, a.verified);
                if (byVerified != 0) return byVerified;
                return b.fileName.compareTo(a.fileName);
            }
        });
        if (!matched.isEmpty()) {
            Profile best = matched.get(0);
            e.profile = best;
            e.state = best.state;
            if (best.state.equals(STATE_NONE)) {
                e.reason = "匹配档案无效：" + (best.invalidReason.isEmpty() ? "未知原因" : best.invalidReason);
            } else if (best.state.equals(STATE_PARTIAL)) {
                e.reason = "已匹配档案 " + best.profileId + "：K/D 有效，但 " + (best.invalidReason.isEmpty() ? "缺相机-IMU 外参" : best.invalidReason);
            } else {
                e.reason = "已匹配档案 " + best.profileId + "：K/D 与相机-IMU 外参均有效"
                        + (best.hasTimeshift ? "；timeshift=" + String.format(Locale.US, "%.6f", best.timeshiftS) + " s" : "；timeshift 未提供（记录为 null）");
            }
        } else if (!e.scanned.isEmpty()) {
            e.state = STATE_NONE;
            e.reason = "发现 " + e.scanned.size() + " 个档案，但没有 camera_id=\"" + e.cameraId + "\" 的匹配项（不跨相机套用）";
        } else {
            e.state = STATE_NONE;
            e.reason = "calibration/ 目录暂无档案；仅显示 Camera2 出厂焦距估算（非标定）";
        }
        Log.i(TAG, "CALIB evaluate camera=" + e.cameraId + " state=" + e.state + " matched=" + e.matchedCount
                + " scanned=" + e.scanned.size() + " reason=" + e.reason);
        return e;
    }

    /** Imports JSON bytes into calibration dir (used by the system file picker). Returns the new Profile. */
    public Profile importBytes(byte[] data, String suggestedName) throws Exception {
        final String text = new String(data, StandardCharsets.UTF_8);
        final JSONObject raw = new JSONObject(text);
        final Profile p = parseProfile(raw, null);
        if (p.stateRank == 0) {
            throw new IllegalArgumentException("标定档案无效：" + (p.invalidReason.isEmpty() ? "无法识别 K/D 或 R/t" : p.invalidReason));
        }
        String base = "imported_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        if (suggestedName != null) {
            String s = suggestedName.replaceAll("[^A-Za-z0-9_.-]", "_");
            if (s.length() > 40) s = s.substring(0, 40);
            if (!s.isEmpty()) base += "_" + s;
        }
        if (!base.toLowerCase(Locale.US).endsWith(".json")) base += ".json";
        File out = new File(mDir, base);
        int n = 2;
        while (out.exists()) out = new File(mDir, base.replace(".json", "_" + (n++) + ".json"));
        if (!mDir.exists() && !mDir.mkdirs()) throw new IllegalStateException("无法创建 calibration 目录: " + mDir);
        FileOutputStream fos = new FileOutputStream(out);
        try { fos.write(text.getBytes(StandardCharsets.UTF_8)); fos.flush(); } finally { fos.close(); }
        Log.i(TAG, "PROFILE imported file=" + out.getName() + " camera_id=" + p.cameraId + " state=" + p.state);
        return parseProfile(raw, out);
    }

    /** Snapshot JSON for a session, containing the matched profile + evaluation. */
    public static JSONObject snapshotJson(Evaluation e) {
        final JSONObject o = new JSONObject();
        try {
            o.put("schema", "xunjing.calibration_snapshot.v1");
            o.put("evaluated_utc_ms", e.evaluatedUtcMs);
            o.put("state", e.state);
            o.put("state_label", e.stateLabel());
            o.put("short_chip", e.shortChip());
            o.put("camera_id", e.cameraId);
            o.put("matched_profiles", e.matchedCount);
            o.put("scanned_profiles", e.scanned.size());
            o.put("reason", e.reason);
            if (e.profile != null) {
                o.put("profile_id", e.profile.profileId);
                o.put("profile_file", e.profile.fileName);
                o.put("profile", new JSONObject(e.profile.raw.toString()));
                o.put("profile_state", e.profile.state);
                o.put("profile_verified", e.profile.verified);
                o.put("profile_verification", e.profile.verification);
                o.put("profile_calibrated_at", e.profile.calibratedAt);
                o.put("profile_source", e.profile.source);
                o.put("profile_has_timeshift", e.profile.hasTimeshift);
                if (e.profile.hasTimeshift) o.put("profile_timeshift_s", e.profile.timeshiftS);
            } else {
                o.put("profile_id", JSONObject.NULL);
                o.put("profile", JSONObject.NULL);
            }
            o.put("note", "State is computed ONLY from imported CalibrationProfileStore profiles (K/D + camera-IMU R/t). Camera2 factory focal estimates / LENS_POSE_* are device_reference only and never make the state calibrated.");
        } catch (Throwable t) {
            Log.w(TAG, "snapshotJson: " + t);
        }
        return o;
    }

    // ------------------------------------------------------------------ JSON helpers
    private static double[][] matrix3(JSONArray a) {
        if (a == null || a.length() != 3) return null;
        double[][] m = new double[3][3];
        for (int i = 0; i < 3; i++) {
            JSONArray row = a.optJSONArray(i);
            if (row == null || row.length() != 3) return null;
            for (int j = 0; j < 3; j++) {
                double v = row.optDouble(j, Double.NaN);
                if (!Double.isFinite(v)) return null;
                m[i][j] = v;
            }
        }
        return m;
    }

    private static double[] doubleArray(JSONArray a) {
        if (a == null) return null;
        double[] out = new double[a.length()];
        for (int i = 0; i < a.length(); i++) {
            double v = a.optDouble(i, Double.NaN);
            if (!Double.isFinite(v)) return null;
            out[i] = v;
        }
        return out;
    }

    private static double[][] quatXyzwToMatrix(double[] q) {
        double n = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (!(n > 0.0)) return null;
        double x = q[0] / n, y = q[1] / n, z = q[2] / n, w = q[3] / n;
        return new double[][]{
                {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    }

    private static double[] matrixToQuatXyzw(double[][] m) {
        double tr = m[0][0] + m[1][1] + m[2][2];
        double qw, qx, qy, qz;
        if (tr > 0) {
            double s = Math.sqrt(tr + 1.0) * 2;
            qw = 0.25 * s; qx = (m[2][1] - m[1][2]) / s; qy = (m[0][2] - m[2][0]) / s; qz = (m[1][0] - m[0][1]) / s;
        } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
            double s = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
            qw = (m[2][1] - m[1][2]) / s; qx = 0.25 * s; qy = (m[0][1] + m[1][0]) / s; qz = (m[0][2] + m[2][0]) / s;
        } else if (m[1][1] > m[2][2]) {
            double s = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
            qw = (m[0][2] - m[2][0]) / s; qx = (m[0][1] + m[1][0]) / s; qy = 0.25 * s; qz = (m[1][2] + m[2][1]) / s;
        } else {
            double s = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
            qw = (m[1][0] - m[0][1]) / s; qx = (m[0][2] + m[2][0]) / s; qy = (m[1][2] + m[2][1]) / s; qz = 0.25 * s;
        }
        return new double[]{qx, qy, qz, qw};
    }

    private static String firstNonEmpty(JSONObject o, String... keys) {
        for (String k : keys) {
            if (o.has(k) && !o.isNull(k)) {
                String v = o.optString(k, "");
                if (!v.isEmpty()) return v;
            }
        }
        return "";
    }

    private static double optDouble(JSONObject o, String... keys) {
        for (String k : keys) {
            if (o.has(k) && !o.isNull(k)) {
                double v = o.optDouble(k, Double.NaN);
                if (Double.isFinite(v)) return v;
            }
        }
        return Double.NaN;
    }

    private static String stripExt(String n) {
        int i = n.lastIndexOf('.');
        return i > 0 ? n.substring(0, i) : n;
    }
}
