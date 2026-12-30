package com.xunjing.slam;

import android.content.Context;
import android.content.SharedPreferences;

/**
 * v27 — user-selectable inference backend for the two CPU-DNN workloads:
 *   1) on-device dense depth (MiDaS 256 / optional DA V2 518)
 *   2) semantic 2D segmentation (home24 DeepLab / warehouse7 UNet)
 *
 * Values are persisted in SharedPreferences and passed to the native ORT paths:
 *   CPU     = 0 : original OpenCV DNN CPU path (default; no behaviour change)
 *   NNAPI   = 1 : ONNX Runtime + Android NNAPI EP (phone GPU/NPU where available;
 *                 experimental; ORT CPU then OpenCV CPU are automatic fallbacks)
 *   ORT_CPU = 2 : ONNX Runtime CPU (comparison / environments where NNAPI is absent)
 *
 * Honest scope: NNAPI is a driver/EP abstraction — on an emulator or a phone without
 * usable NNAPI accelerators it may run on CPU or fail; the native side reports the
 * ACTUAL backend in logs/meta (nnapi / ort_cpu_fallback / ort_cpu / opencv_cpu /
 * opencv_cpu_fallback). Selection never changes model weights or the mapping math.
 */
public final class InferenceBackend {
    public static final int CPU = 0;
    public static final int NNAPI = 1;
    public static final int ORT_CPU = 2;
    public static final String PREF_NAME = "xunjing_v27";
    public static final String PREF_KEY = "infer_backend";

    private InferenceBackend() {}

    private static SharedPreferences prefs(Context c) {
        return c.getApplicationContext().getSharedPreferences(PREF_NAME, Context.MODE_PRIVATE);
    }

    public static int get(Context c) {
        try {
            int v = prefs(c).getInt(PREF_KEY, CPU);
            return (v == NNAPI || v == ORT_CPU) ? v : CPU;
        } catch (Throwable t) { return CPU; }
    }

    public static void set(Context c, int v) {
        if (v != NNAPI && v != ORT_CPU) v = CPU;
        try {
            prefs(c).edit().putInt(PREF_KEY, v).apply();
            AppLog.event("INFER_BACKEND", "set " + key(v) + " (" + label(v) + ")");
        } catch (Throwable ignored) {}
    }

    public static String key(int v) {
        if (v == NNAPI) return "nnapi";
        if (v == ORT_CPU) return "ort_cpu";
        return "cpu";
    }

    public static String label(int v) {
        if (v == NNAPI) return "GPU（NNAPI，实验）";
        if (v == ORT_CPU) return "ORT CPU（对比）";
        return "CPU（默认）";
    }

    public static String shortLabel(int v) {
        if (v == NNAPI) return "GPU（NNAPI）";
        if (v == ORT_CPU) return "ORT CPU";
        return "CPU";
    }

    /** Selection buttons (short, fits the Core tools card). */
    public static String[] buttonLabels() {
        return new String[]{"CPU（默认）", "GPU（NNAPI）", "ORT CPU（对比）"};
    }

    /** Human-readable actual backend returned by native (not the requested one). */
    public static String describeActual(String actual) {
        if (actual == null) return "未知";
        String a = actual.toLowerCase(java.util.Locale.US);
        if (a.contains("nnapi")) return "GPU（NNAPI）";
        if (a.contains("ort_cpu") || a.equals("ort")) return "ORT CPU";
        if (a.contains("opencv")) return "OpenCV CPU";
        return actual;
    }

    public static String noteFor(int v) {
        if (v == NNAPI) return "GPU（NNAPI）：经 Android NNAPI 尝试手机 GPU/NPU，需手机驱动支持；不可用或异常自动回退 ORT CPU → OpenCV CPU。实际后端看日志 / 技术详情；实验性，未必比 CPU 快，真机是否走 GPU 未验证。";
        if (v == ORT_CPU) return "ONNX Runtime CPU：用于对比/回退验证，不调用 GPU；不会比 OpenCV CPU 必然更快。";
        return "OpenCV DNN CPU：默认稳定路径，不调用 GPU。";
    }
}
