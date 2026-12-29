package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;

/**
 * Intrinsics for the v2.0 pure-monocular pipeline.
 *
 * Primary scheme: Xiaomi Mi 8 SE cam0 raw-sensor calibration (4032x3024, valid
 * intrinsics, RMS 0.58 px), scaled to the actual raw-orientation YUV analysis
 * frame while keeping OpenCV's pixel-centre convention:
 *      fx' = fx * (w / rawW)             fy' = fy * (h / rawH)
 *      cx' = (cx + 0.5) * (w / rawW) - 0.5
 *      cy' = (cy + 0.5) * (h / rawH) - 0.5
 *      u'  = (u + 0.5) * (w / rawW) - 0.5   (OpenCV remap convention)
 * Distortion coefficients are normalised and are passed through unchanged.
 * The raw camera image is landscape; NO rotation is applied before VO/YOLO,
 * matching the calibration coordinate frame.  The preview is displayed upright
 * by TextureView and overlays use an explicit raw->portrait mapping.
 *
 * A second, clearly-labelled debug scheme derives focal lengths from Camera2
 * factory metadata (sensor physical size + focal length) for emulator testing.
 * It is NOT a calibration and never the default.
 */
public final class MonoCalibration {
    private static final String TAG = "MonoCalib";
    public static final String SCHEME_MI8SE = "mi8se_cam0_raw_scaled";
    public static final String SCHEME_EMU = "emulator_camera2_factory_debug";

    public final String scheme;
    public final String calibrationId;
    public final String profileId;
    public final String source;
    public final String warning;     // non-empty => show amber warning in UI
    public final int rawW, rawH, width, height;
    public final double fx, fy, cx, cy;
    public final double[] dist;
    public final double rawFx, rawFy, rawCx, rawCy;

    private MonoCalibration(String scheme, String calibrationId, String profileId, String source,
                            String warning, int rawW, int rawH, int width, int height,
                            double fx, double fy, double cx, double cy, double[] dist,
                            double rawFx, double rawFy, double rawCx, double rawCy) {
        this.scheme = scheme; this.calibrationId = calibrationId; this.profileId = profileId;
        this.source = source; this.warning = warning == null ? "" : warning;
        this.rawW = rawW; this.rawH = rawH; this.width = width; this.height = height;
        this.fx = fx; this.fy = fy; this.cx = cx; this.cy = cy;
        this.dist = dist == null ? new double[0] : dist.clone();
        this.rawFx = rawFx; this.rawFy = rawFy; this.rawCx = rawCx; this.rawCy = rawCy;
    }

    public static MonoCalibration forMi8se(Context ctx, int w, int h) {
        // Fallback constants (same as calibration_profile_mi8se_cam0.json raw K/D).
        double rfx = 2876.867383111723, rfy = 2877.9830731365964, rcx = 2005.253652640445, rcy = 1515.032542438952;
        double[] rd = new double[]{0.17833069561547518, -0.8158527947500641, -0.0002680011737477864, 0.0010934806915014101, 1.0515157609729542};
        String pid = "mi8se_cam0_20261228_134634_raw_v1";
        String src = "Mi 8 SE cam0 raw-sensor ChArUco intrinsics (RMS 0.58 px); scaled to analysis size";
        int rw = 4032, rh = 3024;
        try {
            InputStream in = ctx.getAssets().open("mono/calibration_profile_mi8se_cam0.json");
            ByteArrayOutputStream bos = new ByteArrayOutputStream();
            byte[] buf = new byte[8192]; int n;
            while ((n = in.read(buf)) > 0) bos.write(buf, 0, n);
            in.close();
            JSONObject p = new JSONObject(bos.toString("UTF-8"));
            JSONObject inr = p.getJSONObject("intrinsics");
            JSONArray K = inr.getJSONArray("K");
            rfx = K.getJSONArray(0).getDouble(0); rfy = K.getJSONArray(1).getDouble(1);
            rcx = K.getJSONArray(0).getDouble(2); rcy = K.getJSONArray(1).getDouble(2);
            JSONArray D = inr.getJSONArray("D");
            rd = new double[D.length()];
            for (int i = 0; i < D.length(); i++) rd[i] = D.getDouble(i);
            pid = p.optString("profile_id", pid);
            src = p.optString("source", src);
            JSONArray sz = inr.optJSONArray("image_size");
            if (sz != null && sz.length() == 2) { rw = sz.getInt(0); rh = sz.getInt(1); }
        } catch (Throwable t) {
            Log.w(TAG, "asset profile read failed, using compiled fallback: " + t);
        }
        final double sx = w / (double) rw, sy = h / (double) rh;
        final double fx = rfx * sx, fy = rfy * sy;
        final double cx = (rcx + 0.5) * sx - 0.5, cy = (rcy + 0.5) * sy - 0.5;
        return new MonoCalibration(SCHEME_MI8SE, pid, pid, src, "",
                rw, rh, w, h, fx, fy, cx, cy, rd, rfx, rfy, rcx, rcy);
    }

    /** Debug-only fallback: focal from Camera2 factory metadata, principal point at centre. NOT a calibration. */
    public static MonoCalibration forEmulator(CameraCatalog.Entry e, int w, int h) {
        double f = 3.3, sW = 3.2, sH = 2.4;
        String camId = "?";
        try {
            if (e != null) {
                camId = e.cameraId;
                if (e.candidate != null && e.candidate.focalLengthsMm != null && e.candidate.focalLengthsMm.length > 0)
                    f = e.candidate.focalLengthsMm[0];
                if (e.candidate != null && e.candidate.sensorWidthMm > 0) sW = e.candidate.sensorWidthMm;
                if (e.candidate != null && e.candidate.sensorHeightMm > 0) sH = e.candidate.sensorHeightMm;
            }
        } catch (Throwable ignored) {}
        final double fx = f * w / sW, fy = f * h / sW;
        final double cx = w / 2.0, cy = h / 2.0;
        return new MonoCalibration(SCHEME_EMU, "emulator_debug_cam" + camId, "emulator_debug_cam" + camId,
                "DEBUG ONLY: fx=f*w/sensorWidth from Camera2 factory metadata camera " + camId + " (" + f + "mm, sensor " + sW + "x" + sH + "mm); NOT a calibration",
                "当前使用模拟器调试内参（非真实标定；由 Camera2 出厂参数推算）。真机请用 Mi 8 SE 内参。",
                w, h, w, h, fx, fy, cx, cy, new double[0], fx, fy, cx, cy);
    }

    static MonoCalibration streamProfile(CalibrationProfileStore.Profile p,int w,int h) {
        double s=(double)w/p.imageSize[0];
        return new MonoCalibration("stream_profile",p.profileId,p.profileId,p.source,"",
            p.imageSize[0],p.imageSize[1],w,h,p.K[0][0]*s,p.K[1][1]*s,p.K[0][2]*s,p.K[1][2]*s,
            p.D,p.K[0][0],p.K[1][1],p.K[0][2],p.K[1][2]);
    }
    public boolean isMi8se() { return SCHEME_MI8SE.equals(scheme); }

    /** Calibration supplied by an offline replay dataset (e.g. EuRoC MH_01 cam0). */
    public static MonoCalibration forReplay(int w, int h, double fx, double fy, double cx, double cy,
                                            double[] dist, String id, String source) {
        return new MonoCalibration("euroc_mh01_cam0", id, id, source,
                "离线回放使用数据集自身标定（EuRoC MH_01 cam0，752×480）；不是 Mi 8 SE 相机实测内参。",
                w, h, w, h, fx, fy, cx, cy, dist, fx, fy, cx, cy);
    }

    public String shortLabel() {
        String name = isMi8se() ? "Mi 8 SE cam0 内参" : ("euroc_mh01_cam0".equals(scheme) ? "EuRoC MH01 cam0 回放内参" : "模拟器调试内参");
        return name + " · " + width + "×" + height
                + String.format(java.util.Locale.US, " · fx %.1f fy %.1f", fx, fy);
    }

    public JSONObject toJson() {
        JSONObject o = new JSONObject();
        try {
            o.put("profile_id", profileId);
            o.put("calibration_id", calibrationId);
            o.put("scheme", scheme);
            o.put("source", source);
            o.put("is_mi8se_cam0", isMi8se());
            o.put("raw_size", new JSONArray().put(rawW).put(rawH));
            o.put("analysis_size", new JSONArray().put(width).put(height));
            o.put("K", new JSONArray().put(new JSONArray().put(fx).put(0.0).put(cx))
                    .put(new JSONArray().put(0.0).put(fy).put(cy)).put(new JSONArray().put(0.0).put(0.0).put(1.0)));
            JSONArray d = new JSONArray();
            for (double v : dist) d.put(v);
            o.put("D", d);
            o.put("distortion_order", "k1,k2,p1,p2,k3 OpenCV");
            o.put("scaling", "u'=(u+0.5)*sx-0.5; v'=(v+0.5)*sy-0.5; fx'=fx*sx; fy'=fy*sy; cx'=(cx+0.5)*sx-0.5; cy'=(cy+0.5)*sy-0.5; sx=w/rawW; sy=h/rawH");
            o.put("raw_orientation", "Camera2 raw sensor landscape; no rotation before VO/YOLO");
            o.put("warning", warning);
        } catch (Throwable t) { Log.w(TAG, "toJson: " + t); }
        return o;
    }

    /**
     * Project a world point with a camera pose T_wc (R_wc 9 row-major, t_wc 3) through this
     * calibration (pinhole + Brown-Conrady 5-coeff distortion). out = {u, v, z_cam}; returns z_cam>0.
     */
    public boolean projectWorld(double wx, double wy, double wz, float[] rwc, float[] twc, float[] out) {
        final double dx = wx - twc[0], dy = wy - twc[1], dz = wz - twc[2];
        final double xc = rwc[0] * dx + rwc[3] * dy + rwc[6] * dz;
        final double yc = rwc[1] * dx + rwc[4] * dy + rwc[7] * dz;
        final double zc = rwc[2] * dx + rwc[5] * dy + rwc[8] * dz;
        if (zc <= 0.02) return false;
        double x = xc / zc, y = yc / zc;
        final double k1 = dist.length > 0 ? dist[0] : 0, k2 = dist.length > 1 ? dist[1] : 0;
        final double p1 = dist.length > 2 ? dist[2] : 0, p2 = dist.length > 3 ? dist[3] : 0;
        final double k3 = dist.length > 4 ? dist[4] : 0;
        final double r2 = x * x + y * y;
        final double radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
        final double xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        final double yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        out[0] = (float) (fx * xd + cx); out[1] = (float) (fy * yd + cy); out[2] = (float) zc;
        return true;
    }

    /** Invert distortion by fixed-point iteration (approx) and return normalised ray (x/z, y/z, 1). */
    public float[] pixelRay(float u, float v) {
        double xd = (u - cx) / fx, yd = (v - cy) / fy;
        double x = xd, y = yd;
        final double k1 = dist.length > 0 ? dist[0] : 0, k2 = dist.length > 1 ? dist[1] : 0;
        final double p1 = dist.length > 2 ? dist[2] : 0, p2 = dist.length > 3 ? dist[3] : 0;
        final double k3 = dist.length > 4 ? dist[4] : 0;
        for (int i = 0; i < 8; i++) {
            double r2 = x * x + y * y;
            double radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
            double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
            x = (xd - dx) / Math.max(0.2, radial);
            y = (yd - dy) / Math.max(0.2, radial);
        }
        return new float[]{(float) x, (float) y, 1f};
    }
}
