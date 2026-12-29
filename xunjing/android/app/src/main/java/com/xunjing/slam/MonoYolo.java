package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import java.io.File;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * v3.1 multi-detector JNI wrapper (hybrid indoor detection + model modes).
 *
 * Default mode 0 HYBRID = COCO-320 (all 80 COCO classes, conf 0.35, iou 0.45) as main detector
 *   + OIV7-320 restricted to new_indoor 29 classes (conf 0.25, iou 0.45, native indoor_filter=3)
 *   as auxiliary. Task21 host: unified indoor 37-class mAP50 0.4642@320 / 0.4722@416 (COCO 0.3499,
 *   OIV7-416 0.4151); host 1T serial ~53.6 ms — Android AVD numbers below are measured separately.
 * Other selectable modes: 1 = COCO-320 only (all 80, generic; restores bus/person), 2 = OIV7-320
 *   new_indoor 29 only, 3 = OIV7-416 core107 only (v3.0 single-model contrast).
 *
 * Canonicalization: every COCO-80 class maps to its OIV7 equivalent id/color/label via task21
 * coco80_fallback (all 80 mapped; e.g. COCO person(0) -> OIV7 Person 381, bus(5) -> OIV7 Bus 73).
 * OIV7 detections keep their OIV7 id. Therefore Detection.classId is a CANONICAL id in the
 * OIV7 601 space; 2D boxes / 3D semantic points / object centres / legend / map.json colour all
 * come from IndoorSemantics.colorForClass(canonicalId). No duplicate person/bus across providers.
 * Two handles are run sequentially on the single YOLO executor thread (never the VO thread);
 * per-handle timings are reported; labels use the catalog, never the native static label family
 * (which follows the last loaded model and is unsafe with two handles).
 */
public final class MonoYolo {
    private static final String TAG = "MonoYolo";
    public static final int MODE_HYBRID = 0, MODE_COCO = 1, MODE_OIV7_NEW = 2, MODE_OIV7_416 = 3;
    public static final String[] MODE_KEY = {"hybrid", "coco", "oiv7_new", "oiv7_416"};
    public static final String[] MODE_SHORT = {"室内混合", "仅COCO", "仅OIV7新类", "仅OIV7-416"};
    public static final String[] MODE_NAMES = {
            "室内混合（推荐）：COCO-320 主检 80 类 + OIV7-320 仅补 new_indoor 29 类",
            "仅 COCO-320：通用 80 类（恢复 bus/person 等常见类）",
            "仅 OIV7-320 新类 29：只输出 COCO 没有的新室内类",
            "仅 OIV7-416 单模型：v3.0 室内 core107 对照（常见类可能弱于 COCO）"
    };
    public static final String ASSET_COCO = "mono/yolov8n-320.onnx";
    public static final String ASSET_OIV7_320 = "mono/yolov8n-oiv7-320.onnx";
    public static final String ASSET_OIV7_416 = "mono/yolov8n-oiv7-416.onnx";
    public static final String FILE_COCO = "yolov8n-320.onnx";
    public static final String FILE_OIV7_320 = "yolov8n-oiv7-320.onnx";
    public static final String FILE_OIV7_416 = "yolov8n-oiv7-416.onnx";

    // Backwards-compatible constants (v3.0 names)
    public static final String MODEL_ASSET = ASSET_OIV7_416;
    public static final int INPUT_SIZE = 416;

    static { System.loadLibrary("mono_slam"); }

    public static final class Detection {
        public float x1, y1, x2, y2, score;
        public int classId = -1;          // CANONICAL id (OIV7 601 space; COCO mapped to OIV7 equivalent)
        public int provider = 1;          // 0 = COCO-80 handle, 1 = OIV7 handle
        public int providerClassId = -1;  // raw class id from its own model
        public String providerEn = "", providerZh = "";
        public int colorRgb = 0xEAF3F8;   // fixed canonical class colour (same in 2D/3D/object/map/legend)
        public String labelEn = "", labelZh = "";
        public float width() { return x2 - x1; }
        public float height() { return y2 - y1; }
        public float cx() { return (x1 + x2) * 0.5f; }
        public float cy() { return (y1 + y2) * 0.5f; }
    }

    public static final class Result {
        public boolean ok = false;
        public String error = "";
        public float totalMs = 0, preMs = 0, fwdMs = 0, postMs = 0;
        public int imgW = 0, imgH = 0;
        public Detection[] dets = new Detection[0];
        public int mode = 0, handlesUsed = 0;
        public float cocoMs = 0, oiv7Ms = 0;
        public String modeKey = "", detail = "";
        public int count() { return dets.length; }
    }

    private static final class Handle {
        long ptr; int provider; String providerName; String model; int input;
        float conf, iou; int nativeFilter; boolean javaCore; int loadMs;
        int rawCount, keptCount;
    }

    private final List<Handle> handles;
    private final int mode;
    private final long loadMs;
    private volatile boolean closed = false;

    private MonoYolo(List<Handle> handles, int mode, long loadMs) { this.handles = handles; this.mode = mode; this.loadMs = loadMs; }

    public int mode() { return mode; }
    public String modeKey() { return modeKey(mode); }
    public String modelName() {
        switch (mode) {
            case MODE_COCO: return "yolov8n-320.onnx (COCO-80)";
            case MODE_OIV7_NEW: return "yolov8n-oiv7-320.onnx (OIV7 new_indoor 29)";
            case MODE_OIV7_416: return "yolov8n-oiv7-416.onnx (OIV7 core107)";
            default: return "hybrid: yolov8n-320.onnx (COCO-80) + yolov8n-oiv7-320.onnx (OIV7 new_indoor 29)";
        }
    }
    public String modeName() { return modeName(mode); }
    public long loadMs() { return loadMs; }
    public int handleCount() { return handles.size(); }
    public String info() {
        StringBuilder b = new StringBuilder("mode=").append(modeKey(mode)).append(" ").append(modeName(mode)).append(" handles=").append(handles.size());
        for (Handle h : handles) {
            try { b.append("\n  ").append(h.providerName).append(": ").append(nativeInfo(h.ptr)); } catch (Throwable t) { b.append("\n  ").append(h.providerName).append(": info err "); }
        }
        return b.toString();
    }

    public static String modeKey(int m) { return m >= 0 && m < MODE_KEY.length ? MODE_KEY[m] : "hybrid"; }
    public static String modeShort(int m) { return m >= 0 && m < MODE_SHORT.length ? MODE_SHORT[m] : "?"; }
    public static String modeName(int m) { return m >= 0 && m < MODE_NAMES.length ? MODE_NAMES[m] : "?"; }
    public static String modeModelLabel(int m) {
        switch (m) {
            case MODE_COCO: return "coco320";
            case MODE_OIV7_NEW: return "oiv7_320_new29";
            case MODE_OIV7_416: return "oiv7_416_core107";
            default: return "hybrid_coco320+oiv7_320_new29";
        }
    }
    public static String modeAllowlist(int m) {
        switch (m) {
            case MODE_COCO: return "coco80 (all 80; no indoor filter; bus/person restored)";
            case MODE_OIV7_NEW: return "oiv7_new_indoor_29";
            case MODE_OIV7_416: return "oiv7_core_107";
            default: return "coco80(all 80) + oiv7_new_indoor_29";
        }
    }
    public static String modeConf(int m) {
        switch (m) {
            case MODE_COCO: return "COCO conf 0.35 / iou 0.45";
            case MODE_OIV7_NEW: return "OIV7 conf 0.25 / iou 0.45 / native indoor_filter=3";
            case MODE_OIV7_416: return "OIV7 conf 0.25 / iou 0.45 / core107 Java allowlist";
            default: return "COCO conf 0.35 + OIV7 conf 0.25 / iou 0.45 / native indoor_filter=3";
        }
    }

    public static MonoYolo loadFromAssets(Context ctx) { return loadForMode(ctx, MODE_HYBRID); }

    /** Load the handles required by a mode. All handles are created on the caller's (YOLO) thread. */
    public static MonoYolo loadForMode(Context ctx, int mode) {
        List<Handle> hs = new ArrayList<>();
        long t0 = System.currentTimeMillis();
        try {
            if (mode == MODE_HYBRID || mode == MODE_COCO) {
                if (!addHandle(ctx, hs, 0, "coco80", ASSET_COCO, FILE_COCO, 320, 0.35f, 0.45f, 0, false)) return null;
            }
            if (mode == MODE_HYBRID || mode == MODE_OIV7_NEW) {
                if (!addHandle(ctx, hs, 1, "oiv7_new29", ASSET_OIV7_320, FILE_OIV7_320, 320, 0.25f, 0.45f, 3, false)) { closeAll(hs); return null; }
            }
            if (mode == MODE_OIV7_416) {
                if (!addHandle(ctx, hs, 1, "oiv7_core107", ASSET_OIV7_416, FILE_OIV7_416, 416, 0.25f, 0.45f, 0, true)) { closeAll(hs); return null; }
            }
            if (hs.isEmpty()) { Log.e(TAG, "YOLO_LOAD bad mode=" + mode); return null; }
            long dt = System.currentTimeMillis() - t0;
            MonoYolo y = new MonoYolo(hs, mode, dt);
            Log.i(TAG, "YOLO_LOADED mode=" + modeKey(mode) + " mode_id=" + mode + " handles=" + hs.size() + " load_ms=" + dt + " model=" + y.modelName());
            return y;
        } catch (Throwable t) {
            Log.e(TAG, "loadForMode failed mode=" + mode, t);
            closeAll(hs);
            return null;
        }
    }

    private static boolean addHandle(Context ctx, List<Handle> hs, int provider, String pname, String asset, String localName,
                                     int input, float conf, float iou, int nativeFilter, boolean javaCore) {
        try {
            File dir = new File(ctx.getFilesDir(), "mono");
            if (!dir.exists()) dir.mkdirs();
            File model = new File(dir, localName);
            long assetLen = -1;
            try { assetLen = ctx.getAssets().open(asset).available(); } catch (Throwable ignored) {}
            if (!model.isFile() || model.length() == 0 || (assetLen > 0 && model.length() != assetLen)) {
                InputStream in = ctx.getAssets().open(asset);
                FileOutputStream fos = new FileOutputStream(model);
                byte[] b = new byte[65536]; int n;
                try { while ((n = in.read(b)) > 0) fos.write(b, 0, n); fos.flush(); } finally { fos.close(); in.close(); }
            }
            long t0 = System.currentTimeMillis();
            long h = nativeCreate(model.getAbsolutePath(), input, conf, iou, 1, nativeFilter);
            long dt = System.currentTimeMillis() - t0;
            if (h == 0) { Log.e(TAG, "YOLO_CREATE_FAILED provider=" + pname + " model=" + model); return false; }
            Handle hd = new Handle(); hd.ptr = h; hd.provider = provider; hd.providerName = pname; hd.model = localName; hd.input = input;
            hd.conf = conf; hd.iou = iou; hd.nativeFilter = nativeFilter; hd.javaCore = javaCore; hd.loadMs = (int) dt;
            hs.add(hd);
            Log.i(TAG, "YOLO_HANDLE_LOADED provider=" + pname + " model=" + localName + " input=" + input + " conf=" + conf + " iou=" + iou + " native_indoor_filter=" + nativeFilter + " java_core_allowlist=" + javaCore + " load_ms=" + dt);
            return true;
        } catch (Throwable t) { Log.e(TAG, "addHandle fail " + pname, t); return false; }
    }

    public Result detectI420(byte[] i420, int w, int h) { return detectAll(0, i420, null, w, h); }
    public Result detectFile(String path) { return detectAll(1, null, path, 0, 0); }
    public Result detectGray(byte[] gray, int w, int h) { return detectAll(2, gray, null, w, h); }

    private Result detectAll(int kind, byte[] bytes, String path, int w, int h) {
        Result all = new Result(); all.mode = mode; all.modeKey = modeKey(mode);
        if (closed) { all.error = "closed"; return all; }
        long wall0 = System.nanoTime();
        List<Detection> merged = new ArrayList<>();
        boolean anyOk = false; StringBuilder errs = new StringBuilder();
        for (Handle hd : handles) {
            try {
                float[] a = kind == 0 ? nativeDetectI420(hd.ptr, bytes, w, h) : kind == 1 ? nativeDetectFile(hd.ptr, path) : nativeDetectGray(hd.ptr, bytes, w, h);
                Result r = parseHandle(a, hd);
                if (r.ok) anyOk = true; else if (errs.length() == 0) errs.append(hd.providerName).append(": ").append(r.error);
                all.preMs += r.preMs; all.fwdMs += r.fwdMs; all.postMs += r.postMs;
                if (r.imgW > 0) { all.imgW = r.imgW; all.imgH = r.imgH; }
                if (hd.provider == 0) all.cocoMs = r.totalMs; else all.oiv7Ms = r.totalMs;
                all.handlesUsed++;
                merged.addAll(Arrays.asList(r.dets));
                Log.i(TAG, "YOLO_HANDLE provider=" + hd.providerName + " ok=" + r.ok + " raw=" + hd.rawCount + " kept=" + r.dets.length + " totalMs=" + String.format(Locale.US, "%.1f", r.totalMs) + " pre=" + String.format(Locale.US, "%.1f", r.preMs) + " fwd=" + String.format(Locale.US, "%.1f", r.fwdMs) + " post=" + String.format(Locale.US, "%.1f", r.postMs));
            } catch (Throwable t) {
                Log.e(TAG, "YOLO_HANDLE_FAIL provider=" + hd.providerName, t);
                if (errs.length() == 0) errs.append(hd.providerName).append(": ").append(t);
            }
        }
        Detection[] dets = canonicalMerge(merged);
        all.dets = dets; all.ok = anyOk; all.error = errs.toString();
        all.totalMs = (System.nanoTime() - wall0) / 1_000_000f;
        all.detail = "handles=" + all.handlesUsed + " coco_ms=" + String.format(Locale.US, "%.1f", all.cocoMs) + " oiv7_ms=" + String.format(Locale.US, "%.1f", all.oiv7Ms);
        return all;
    }

    /** Parse one handle's packed detections; apply allowlist + canonical mapping + catalog labels/colors. */
    private Result parseHandle(float[] a, Handle h) {
        Result r = new Result(); r.mode = mode;
        if (a == null || a.length < 8) { r.error = lastError(h.ptr); return r; }
        r.ok = a[0] > 0.5f; r.totalMs = a[1]; r.preMs = a[2]; r.fwdMs = a[3]; r.postMs = a[4]; r.imgW = (int) a[6]; r.imgH = (int) a[7];
        int n = Math.max(0, (int) a[5]);
        int max = Math.max(0, (a.length - 8) / 7);
        n = Math.min(n, max); h.rawCount = n;
        List<Detection> keep = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            int o = 8 + i * 7;
            Detection d = new Detection();
            d.x1 = a[o]; d.y1 = a[o + 1]; d.x2 = a[o + 2]; d.y2 = a[o + 3]; d.score = a[o + 4];
            int raw = (int) a[o + 5];
            if (h.provider == 1 && h.javaCore && IndoorSemantics.loadedFromAsset() && !IndoorSemantics.isAllowed(raw)) continue;
            d.provider = h.provider; d.providerClassId = raw;
            if (h.provider == 0) {
                // COCO-80 → canonical OIV7 equivalent id/color/label (task21 coco80_fallback, all 80 mapped)
                d.providerEn = IndoorSemantics.cocoNameEn(raw); d.providerZh = IndoorSemantics.cocoNameZh(raw);
                d.classId = IndoorSemantics.canonicalForCoco(raw);
                d.colorRgb = IndoorSemantics.cocoColorRgb(raw);
                d.labelEn = IndoorSemantics.nameEn(d.classId, d.providerEn); d.labelZh = IndoorSemantics.nameZh(d.classId, d.providerZh);
            } else {
                d.classId = raw;
                d.labelEn = IndoorSemantics.nameEn(raw, safeNativeLabel(raw, 0)); d.labelZh = IndoorSemantics.nameZh(raw, safeNativeLabel(raw, 1));
                d.providerEn = d.labelEn; d.providerZh = d.labelZh;
                d.colorRgb = IndoorSemantics.colorForClass(raw);
            }
            keep.add(d);
        }
        r.dets = keep.toArray(new Detection[0]); h.keptCount = r.dets.length;
        if (!r.ok) r.error = lastError(h.ptr);
        return r;
    }

    private String safeNativeLabel(int id, int kind) { try { return kind == 0 ? nativeLabelEn(id) : nativeLabelZh(id); } catch (Throwable t) { return kind == 0 ? ("class_" + id) : ("类别" + id); } }

    /** Merge providers: canonical id de-dup via class-aware IoU (keep highest score); sorted by score desc. */
    private static Detection[] canonicalMerge(List<Detection> in) {
        List<Detection> out = new ArrayList<>();
        for (Detection d : in) {
            Detection hit = null; float best = 0f;
            for (Detection e : out) {
                if (e.classId != d.classId) continue;
                float iou = boxIou(e, d);
                if (iou > best) { best = iou; hit = e; }
            }
            if (hit != null && best >= 0.55f) {
                if (d.score > hit.score) { out.remove(hit); out.add(d); }
            } else out.add(d);
        }
        Collections.sort(out, new Comparator<Detection>() { @Override public int compare(Detection a, Detection b) { return Float.compare(b.score, a.score); } });
        return out.toArray(new Detection[0]);
    }
    private static float boxIou(Detection a, Detection b) {
        float ix1 = Math.max(a.x1, b.x1), iy1 = Math.max(a.y1, b.y1), ix2 = Math.min(a.x2, b.x2), iy2 = Math.min(a.y2, b.y2);
        float iw = Math.max(0, ix2 - ix1), ih = Math.max(0, iy2 - iy1), inter = iw * ih;
        float ua = Math.max(0, a.x2 - a.x1) * Math.max(0, a.y2 - a.y1) + Math.max(0, b.x2 - b.x1) * Math.max(0, b.y2 - b.y1) - inter;
        return ua > 0 ? inter / ua : 0f;
    }

    private static void closeAll(List<Handle> hs) { for (Handle h : hs) { try { if (h.ptr != 0) nativeDestroy(h.ptr); } catch (Throwable ignored) {} h.ptr = 0; } }
    public void close() { if (closed) return; closed = true; closeAll(handles); }
    public String lastError(long handle) { try { String s = nativeLastError(handle); return s == null ? "" : s; } catch (Throwable t) { return ""; } }

    private static native long nativeCreate(String modelPath, int inputSize, float conf, float iou, int threads, int indoorFilter);
    private static native void nativeDestroy(long handle);
    private static native float[] nativeDetectI420(long handle, byte[] i420, int w, int h);
    private static native float[] nativeDetectFile(long handle, String path);
    private static native float[] nativeDetectGray(long handle, byte[] gray, int w, int h);
    private static native String nativeInfo(long handle);
    private static native String nativeLastError(long handle);
    private static native String nativeLabelEn(int id);
    private static native String nativeLabelZh(int id);
    public static native String nativeVersion();

    public static String labelZh(int id) { try { return IndoorSemantics.nameZh(id, nativeLabelZh(id)); } catch (Throwable t) { return IndoorSemantics.nameZh(id, "类别" + id); } }
    public static String labelEn(int id) { try { return IndoorSemantics.nameEn(id, nativeLabelEn(id)); } catch (Throwable t) { return IndoorSemantics.nameEn(id, "class_" + id); } }
}
