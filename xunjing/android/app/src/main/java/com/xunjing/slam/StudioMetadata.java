package com.xunjing.slam;

import android.graphics.Rect;
import android.hardware.camera2.CaptureResult;
import android.hardware.camera2.TotalCaptureResult;
import android.os.Build;
import android.util.Size;

import org.json.JSONArray;
import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.TimeZone;

/**
 * v1.0 Studio metadata builders: device info, CameraCharacteristics snapshot, factory estimate,
 * Camera2 device_reference (never calibration!), TotalCaptureResult fields and nearest IMU samples.
 * All values come from real Android APIs; unavailable fields are JSON null with a reason recorded.
 */
public final class StudioMetadata {
    private StudioMetadata() {}

    public static String isoUtc(long utcMs) {
        final SimpleDateFormat f = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss.SSS'Z'", Locale.US);
        f.setTimeZone(TimeZone.getTimeZone("UTC"));
        return f.format(new Date(utcMs));
    }

    public static JSONObject deviceInfo(String appVersion, int appVersionCode) {
        JSONObject o = new JSONObject();
        try {
            o.put("brand", Build.BRAND);
            o.put("manufacturer", Build.MANUFACTURER);
            o.put("model", Build.MODEL);
            o.put("device", Build.DEVICE);
            o.put("product", Build.PRODUCT);
            o.put("hardware", Build.HARDWARE);
            o.put("android_release", Build.VERSION.RELEASE);
            o.put("sdk_int", Build.VERSION.SDK_INT);
            o.put("build_id", Build.ID);
            o.put("fingerprint", Build.FINGERPRINT);
            o.put("app_version", appVersion);
            o.put("app_version_code", appVersionCode);
            o.put("app_package", "com.xunjing.slam");
        } catch (Throwable ignored) {}
        return o;
    }

    public static String facingName(int facing) {
        return CameraRanking.facingName(facing);
    }

    public static String timestampSourceName(int src) {
        switch (src) {
            case 0: return "UNKNOWN";
            case 1: return "REALTIME";
            case 2: return "MONOTONIC";
            default: return src < 0 ? "UNREPORTED" : "UNKNOWN(" + src + ")";
        }
    }

    public static boolean realtimeTimebase(int src) { return src == 1; }

    public static String lensPoseReferenceName(int r) {
        switch (r) {
            case 0: return "PRIMARY_CAMERA";
            case 1: return "GYROSCOPE";
            case 2: return "UNDEFINED";
            default: return r < 0 ? "UNREPORTED" : "UNKNOWN(" + r + ")";
        }
    }

    private static JSONArray floatArray(float[] a) {
        if (a == null) return null;
        JSONArray j = new JSONArray();
        try { for (float v : a) j.put(Double.parseDouble(Float.toString(v))); } catch (Throwable ignored) {}
        return j;
    }

    private static JSONArray sizeArray(Size s) {
        if (s == null) return null;
        JSONArray a = new JSONArray();
        a.put(s.getWidth()); a.put(s.getHeight());
        return a;
    }

    public static JSONObject cameraSpecs(CameraCatalog.Entry e) {
        JSONObject o = new JSONObject();
        if (e == null) {
            try { o.put("available", false); o.put("reason", "尚未枚举到相机"); } catch (Throwable ignored) {}
            return o;
        }
        final CameraRanking.Candidate c = e.candidate;
        try {
            o.put("available", true);
            o.put("camera_id", c.id);
            o.put("facing", c.facing);
            o.put("facing_name", facingName(c.facing));
            o.put("is_rear", c.facing == CameraRanking.FACING_BACK);
            o.put("hardware_level", c.hardwareLevel);
            o.put("hardware_level_name", CameraRanking.levelName(c.hardwareLevel));
            o.put("sensor_physical_size_mm", new JSONArray().put(c.sensorWidthMm).put(c.sensorHeightMm));
            o.put("pixel_array", sizeArray(e.sensorPixelArraySize));
            o.put("active_array", new JSONArray().put(c.pixelArrayW).put(c.pixelArrayH));
            if (e.activeArrayRect != null) {
                Rect r = e.activeArrayRect;
                JSONObject rr = new JSONObject();
                rr.put("left", r.left); rr.put("top", r.top); rr.put("right", r.right); rr.put("bottom", r.bottom);
                rr.put("width", r.width()); rr.put("height", r.height());
                o.put("active_array_rect", rr);
            } else o.put("active_array_rect", JSONObject.NULL);
            JSONArray focals = new JSONArray();
            for (double f : c.focalLengthsMm) focals.put(f);
            o.put("focal_lengths_mm", focals);
            o.put("focal_length_mm", c.focalLengthsMm.length > 0 ? c.focalLengthsMm[0] : JSONObject.NULL);
            o.put("focal_equiv_35mm", Double.isNaN(c.equivMm) ? JSONObject.NULL : c.equivMm);
            o.put("focal_equiv_35mm_text", c.equivText);
            o.put("aperture_f", Double.isNaN(c.aperture) ? JSONObject.NULL : c.aperture);
            o.put("af_available", c.hasAf);
            if (e.afModes != null) { JSONArray a = new JSONArray(); for (int m : e.afModes) a.put(m); o.put("af_available_modes", a); } else o.put("af_available_modes", JSONObject.NULL);
            o.put("flash_available", c.hasFlash);
            o.put("logical_multi_camera", c.logicalMultiCamera);
            o.put("capabilities", c.capabilitiesText);
            o.put("physical_camera_ids", e.physicalIds == null ? "" : e.physicalIds);
            o.put("sensor_orientation_deg", e.sensorOrientation);
            if (e.oisModes != null) { JSONArray a = new JSONArray(); for (int m : e.oisModes) a.put(m); o.put("ois_available_modes_int", a); } else o.put("ois_available_modes_int", JSONObject.NULL);
            o.put("preview_size", e.previewSize == null ? JSONObject.NULL : (e.previewSize.getWidth() + "x" + e.previewSize.getHeight()));
            o.put("capture_selected_jpeg_size", e.captureSize == null ? JSONObject.NULL : (e.captureSize.getWidth() + "x" + e.captureSize.getHeight()));
            JSONArray js = new JSONArray();
            if (e.jpegSizes != null) for (Size s : e.jpegSizes) js.put(s.getWidth() + "x" + s.getHeight());
            o.put("jpeg_sizes", js);
            o.put("jpeg_size_count", js.length());
            o.put("max_jpeg", c.maxJpegW + "x" + c.maxJpegH);
            o.put("recommended", c.recommended);
            o.put("recommend_score", c.score);
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }

    /**
     * Factory pinhole estimate from CameraCharacteristics: fx = f_mm * activePxW / sensorW_mm,
     * fy = f_mm * activePxH / sensorH_mm, cx/cy = active/2. REFERENCE ONLY — never calibration.
     */
    public static JSONObject factoryEstimate(CameraCatalog.Entry e) {
        JSONObject o = new JSONObject();
        try {
            o.put("is_calibration", false);
            o.put("method", "fx ≈ focal_mm × active_array_w / sensor_width_mm; fy ≈ focal_mm × active_array_h / sensor_height_mm; cx ≈ active_w/2; cy ≈ active_h/2 (factory pinhole approximation)");
            o.put("caveat", "仅出厂估算，仅供参考；绝不作为真实标定 K/D、绝不作为相机-IMU 外参、绝不参与标定状态判定");
            if (e == null) {
                o.put("available", false); o.put("reason", "尚未枚举到相机");
                return o;
            }
            final CameraRanking.Candidate c = e.candidate;
            final double f = c.focalLengthsMm.length > 0 ? c.focalLengthsMm[0] : Double.NaN;
            final double sw = c.sensorWidthMm, sh = c.sensorHeightMm;
            final int aw = c.pixelArrayW, ah = c.pixelArrayH;
            if (!(f > 0) || !(sw > 0) || !(sh > 0) || aw <= 0 || ah <= 0) {
                o.put("available", false);
                o.put("reason", "CameraCharacteristics 缺少焦距/传感器物理尺寸/像素阵列，无法估算");
                o.put("focal_length_mm", f > 0 ? f : JSONObject.NULL);
                o.put("sensor_width_mm", sw > 0 ? sw : JSONObject.NULL);
                o.put("sensor_height_mm", sh > 0 ? sh : JSONObject.NULL);
                o.put("active_array", new JSONArray().put(aw).put(ah));
                return o;
            }
            final double fx = f * aw / sw;
            final double fy = f * ah / sh;
            o.put("available", true);
            o.put("focal_length_mm", f);
            o.put("sensor_width_mm", sw);
            o.put("sensor_height_mm", sh);
            o.put("active_array", new JSONArray().put(aw).put(ah));
            o.put("fx", fx);
            o.put("fy", fy);
            o.put("cx", aw / 2.0);
            o.put("cy", ah / 2.0);
            o.put("k_est_matrix", new JSONArray()
                    .put(new JSONArray().put(fx).put(0).put(aw / 2.0))
                    .put(new JSONArray().put(0).put(fy).put(ah / 2.0))
                    .put(new JSONArray().put(0).put(0).put(1)));
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }

    /** Camera2 factory device reference (LENS_POSE_* etc.); explicitly NOT a camera-IMU calibration. */
    public static JSONObject deviceReference(CameraCatalog.Entry e) {
        JSONObject o = new JSONObject();
        try {
            o.put("is_camera_imu_joint_calibration", false);
            o.put("note", "Camera2 出厂 device_reference（LENS_POSE_ROTATION/TRANSLATION/REFERENCE、SENSOR_INFO_TIMESTAMP_SOURCE、LENS_DISTORTION）；仅记录，不是相机-IMU 联合标定，不参与标定状态");
            if (e == null) { o.put("available", false); return o; }
            o.put("available", true);
            o.put("lens_pose_rotation", floatArray(e.lensPoseRotation));
            o.put("lens_pose_rotation_note", "Camera2 LENS_POSE_ROTATION quaternion (x,y,z,w per Android docs); factory device reference only");
            o.put("lens_pose_translation_m", floatArray(e.lensPoseTranslation));
            o.put("lens_pose_reference", e.lensPoseReference);
            o.put("lens_pose_reference_name", lensPoseReferenceName(e.lensPoseReference));
            o.put("lens_distortion", floatArray(e.lensDistortion));
            o.put("timestamp_source", e.timestampSource);
            o.put("timestamp_source_name", timestampSourceName(e.timestampSource));
            o.put("realtime_timebase", realtimeTimebase(e.timestampSource));
            o.put("sensor_orientation_deg", e.sensorOrientation);
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }

    // ------------------------------------------------------------------ CaptureResult
    private static JSONArray rectArray(Rect r) {
        if (r == null) return null;
        return new JSONArray().put(r.left).put(r.top).put(r.right).put(r.bottom);
    }

    public static String aeModeName(int v) {
        switch (v) {
            case 0: return "OFF"; case 1: return "ON"; case 2: return "ON_AUTO_FLASH";
            case 3: return "ON_ALWAYS_FLASH"; case 4: return "ON_AUTO_FLASH_REDEYE";
            default: return "MODE_" + v;
        }
    }
    public static String afModeName(int v) {
        switch (v) {
            case 0: return "OFF"; case 1: return "AUTO"; case 2: return "MACRO"; case 3: return "CONTINUOUS_VIDEO";
            case 4: return "CONTINUOUS_PICTURE"; case 5: return "EDOF"; default: return "MODE_" + v;
        }
    }
    public static String awbModeName(int v) {
        switch (v) {
            case 0: return "OFF"; case 1: return "AUTO"; case 2: return "INCANDESCENT"; case 3: return "FLUORESCENT";
            case 4: return "WARM_FLUORESCENT"; case 5: return "DAYLIGHT"; case 6: return "CLOUDY_DAYLIGHT";
            case 7: return "TWILIGHT"; case 8: return "SHADE"; default: return "MODE_" + v;
        }
    }
    public static String flashModeName(int v) {
        switch (v) { case 0: return "OFF"; case 1: return "SINGLE"; case 2: return "TORCH"; default: return "MODE_" + v; }
    }

    /** Copies real TotalCaptureResult values; null fields are explicit null + listed in missing_fields. */
    public static JSONObject captureResult(TotalCaptureResult r, int requestedJpegOrientation) {
        JSONObject o = new JSONObject();
        JSONArray missing = new JSONArray();
        try {
            if (r == null) {
                o.put("available", false);
                o.put("reason", "TotalCaptureResult not delivered before sidecar finalize (result wait timeout)");
                o.put("jpeg_orientation_requested", requestedJpegOrientation);
                o.put("missing_fields", new JSONArray().put("ALL"));
                return o;
            }
            o.put("available", true);
            o.put("reason", JSONObject.NULL);
            Long sensorTs = r.get(CaptureResult.SENSOR_TIMESTAMP);
            if (sensorTs == null) { o.put("sensor_timestamp_ns", JSONObject.NULL); missing.put("sensor_timestamp_ns"); } else o.put("sensor_timestamp_ns", sensorTs);
            Long exp = r.get(CaptureResult.SENSOR_EXPOSURE_TIME);
            if (exp == null) { o.put("exposure_time_ns", JSONObject.NULL); missing.put("exposure_time_ns"); } else o.put("exposure_time_ns", exp);
            Integer iso = r.get(CaptureResult.SENSOR_SENSITIVITY);
            if (iso == null) { o.put("sensitivity_iso", JSONObject.NULL); missing.put("sensitivity_iso"); } else o.put("sensitivity_iso", iso);
            Float focus = r.get(CaptureResult.LENS_FOCUS_DISTANCE);
            if (focus == null) { o.put("focus_distance_diopters", JSONObject.NULL); missing.put("focus_distance_diopters"); } else o.put("focus_distance_diopters", Double.parseDouble(Float.toString(focus)));
            Float focal = r.get(CaptureResult.LENS_FOCAL_LENGTH);
            if (focal == null) { o.put("focal_length_raw", JSONObject.NULL); missing.put("focal_length_raw"); } else o.put("focal_length_raw", Double.parseDouble(Float.toString(focal)));
            o.put("focal_length_raw_note", "Camera2 CaptureResult.LENS_FOCAL_LENGTH raw value; units as reported by device (docs: diopters for this key; use camera_characteristics focal_lengths_mm for mm)");
            Integer ae = r.get(CaptureResult.CONTROL_AE_MODE);
            if (ae == null) { o.put("ae_mode", JSONObject.NULL); missing.put("ae_mode"); } else { o.put("ae_mode", ae); o.put("ae_mode_name", aeModeName(ae)); }
            Integer af = r.get(CaptureResult.CONTROL_AF_MODE);
            if (af == null) { o.put("af_mode", JSONObject.NULL); missing.put("af_mode"); } else { o.put("af_mode", af); o.put("af_mode_name", afModeName(af)); }
            Integer awb = r.get(CaptureResult.CONTROL_AWB_MODE);
            if (awb == null) { o.put("awb_mode", JSONObject.NULL); missing.put("awb_mode"); } else { o.put("awb_mode", awb); o.put("awb_mode_name", awbModeName(awb)); }
            Integer ctrl = r.get(CaptureResult.CONTROL_MODE);
            if (ctrl == null) { o.put("control_mode", JSONObject.NULL); missing.put("control_mode"); } else o.put("control_mode", ctrl);
            Integer flash = r.get(CaptureResult.FLASH_MODE);
            if (flash == null) { o.put("flash_mode", JSONObject.NULL); missing.put("flash_mode"); } else { o.put("flash_mode", flash); o.put("flash_mode_name", flashModeName(flash)); }
            Integer lensState = r.get(CaptureResult.LENS_STATE);
            o.put("lens_state", lensState == null ? JSONObject.NULL : lensState);
            Integer aec = r.get(CaptureResult.CONTROL_AE_EXPOSURE_COMPENSATION);
            o.put("ae_exposure_compensation", aec == null ? JSONObject.NULL : aec);
            Rect crop = r.get(CaptureResult.SCALER_CROP_REGION);
            if (crop == null) { o.put("crop_region", JSONObject.NULL); missing.put("crop_region"); } else o.put("crop_region", rectArray(crop));
            o.put("crop_region_note", "raw scaler crop region [left,top,right,bottom] in active-array pixels");
            o.put("jpeg_orientation_requested", requestedJpegOrientation);
            o.put("missing_fields", missing);
        } catch (Throwable t) {
            try { o.put("available", false); o.put("reason", "CaptureResult extraction error: " + t); } catch (Throwable ignored) {}
        }
        return o;
    }

    // ------------------------------------------------------------------ IMU nearest
    public static JSONObject imuNearest(ImuCapture.Snapshot s, Long sensorTimestampNs, boolean cameraRealtime,
                                        long captureElapsedRealtimeNs) {
        JSONObject o = new JSONObject();
        try {
            o.put("available", s != null && (s.accelAvailable || s.gyroAvailable));
            o.put("camera_sensor_timestamp_ns", sensorTimestampNs == null ? JSONObject.NULL : sensorTimestampNs);
            o.put("camera_realtime_timebase", cameraRealtime);
            o.put("comparable_to_camera_sensor_ts", cameraRealtime && sensorTimestampNs != null);
            o.put("capture_elapsed_realtime_ns", captureElapsedRealtimeNs);
            if (s == null) {
                o.put("reason", "IMU snapshot unavailable");
                return o;
            }
            JSONObject accel = new JSONObject();
            accel.put("available", s.accelAvailable);
            accel.put("timestamp_ns", s.accelTimestampNs > 0 ? s.accelTimestampNs : JSONObject.NULL);
            accel.put("x", s.ax); accel.put("y", s.ay); accel.put("z", s.az);
            accel.put("accuracy", s.accelAccuracy);
            accel.put("count", s.accelCount);
            accel.put("rate_hz", round3(s.accelHz));
            accel.put("delta_vs_camera_sensor_ts_ns", sensorTimestampNs != null && s.accelTimestampNs > 0 ? s.accelTimestampNs - sensorTimestampNs : JSONObject.NULL);
            accel.put("delta_vs_camera_sensor_ts_ms", sensorTimestampNs != null && s.accelTimestampNs > 0 ? round3((s.accelTimestampNs - sensorTimestampNs) / 1e6) : JSONObject.NULL);
            accel.put("delta_vs_capture_elapsed_ns", s.accelTimestampNs > 0 ? s.accelTimestampNs - captureElapsedRealtimeNs : JSONObject.NULL);
            o.put("accel", accel);
            JSONObject gyro = new JSONObject();
            gyro.put("available", s.gyroAvailable);
            gyro.put("timestamp_ns", s.gyroTimestampNs > 0 ? s.gyroTimestampNs : JSONObject.NULL);
            gyro.put("x", s.gx); gyro.put("y", s.gy); gyro.put("z", s.gz);
            gyro.put("accuracy", s.gyroAccuracy);
            gyro.put("count", s.gyroCount);
            gyro.put("rate_hz", round3(s.gyroHz));
            gyro.put("delta_vs_camera_sensor_ts_ns", sensorTimestampNs != null && s.gyroTimestampNs > 0 ? s.gyroTimestampNs - sensorTimestampNs : JSONObject.NULL);
            gyro.put("delta_vs_camera_sensor_ts_ms", sensorTimestampNs != null && s.gyroTimestampNs > 0 ? round3((s.gyroTimestampNs - sensorTimestampNs) / 1e6) : JSONObject.NULL);
            gyro.put("delta_vs_capture_elapsed_ns", s.gyroTimestampNs > 0 ? s.gyroTimestampNs - captureElapsedRealtimeNs : JSONObject.NULL);
            o.put("gyro", gyro);
            o.put("timebase_note", "SensorEvent.timestamp is ns since boot (elapsedRealtime timebase); camera SENSOR_TIMESTAMP source must be REALTIME for directly comparable deltas. Deltas are raw subtractions; samples are the latest received at capture finalize (SENSOR_DELAY_GAME ~50 Hz), not interpolated.");
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }

    private static double round3(double v) {
        return Math.round(v * 1000.0) / 1000.0;
    }

    public static JSONObject calibrationInfo(CalibrationProfileStore.Evaluation e) {
        JSONObject o = new JSONObject();
        try {
            if (e == null) {
                o.put("state", CalibrationProfileStore.STATE_NONE); o.put("state_label", "未标定");
                return o;
            }
            o.put("state", e.state);
            o.put("state_label", e.stateLabel());
            o.put("short_chip", e.shortChip());
            o.put("camera_id", e.cameraId);
            o.put("matched", e.profile != null);
            o.put("profile_id", e.profile == null ? JSONObject.NULL : e.profile.profileId);
            o.put("profile_file", e.profile == null ? JSONObject.NULL : e.profile.fileName);
            o.put("profile_verified", e.profile != null && e.profile.verified);
            o.put("profile_verification", e.profile == null ? JSONObject.NULL : e.profile.verification);
            o.put("profile_calibrated_at", e.profile == null ? JSONObject.NULL : e.profile.calibratedAt);
            o.put("profile_source", e.profile == null ? JSONObject.NULL : e.profile.source);
            o.put("has_intrinsics_kd", e.profile != null && e.profile.hasIntrinsics);
            o.put("has_camera_imu_extrinsics_rt", e.profile != null && e.profile.hasExtrinsics);
            o.put("has_timeshift", e.profile != null && e.profile.hasTimeshift);
            o.put("timeshift_s", e.profile != null && e.profile.hasTimeshift ? e.profile.timeshiftS : JSONObject.NULL);
            o.put("reason", e.reason);
            o.put("caveat", "仅有 K/D + 相机-IMU R,t 均为有效时才为 FULL；Camera2 出厂估算与 device_reference 不算标定");
        } catch (Throwable ignored) {}
        return o;
    }

    /** Session-level calibration_profile_snapshot.json context: evaluation + factory + device reference. */
    public static JSONObject sessionCalibrationSnapshot(CalibrationProfileStore.Evaluation e, CameraCatalog.Entry entry,
                                                        String appVersion, int appVersionCode) {
        JSONObject o = new JSONObject();
        try {
            JSONObject base = CalibrationProfileStore.snapshotJson(e);
            java.util.Iterator<String> it = base.keys();
            while (it.hasNext()) { String k = it.next(); o.put(k, base.opt(k)); }
            o.put("app_version", appVersion);
            o.put("app_version_code", appVersionCode);
            o.put("snapshot_created_utc_ms", System.currentTimeMillis());
            o.put("factory_estimate_not_calibration", factoryEstimate(entry));
            o.put("device_reference_not_camera_imu_calibration", deviceReference(entry));
            o.put("notes", new JSONArray()
                    .put("只从 calibration/*.json 读取真实标定档案；没有匹配档案或只有出厂估算时状态必须是未标定/仅内参")
                    .put("factory_estimate 由 Camera2 焦距和传感器/像素阵列推算，仅参考，绝不作为 K/D")
                    .put("device_reference 是 Camera2 出厂 LENS_POSE_*，不是 IMU-相机联合外参"));
        } catch (Throwable t) {
            try { o.put("error", String.valueOf(t)); } catch (Throwable ignored) {}
        }
        return o;
    }
}
