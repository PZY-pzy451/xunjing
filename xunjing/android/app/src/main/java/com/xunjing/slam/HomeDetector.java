package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * v8.0.0 JNI bridge for the on-device home-indoor YOLOv8n 24-class detector (task-47, real COCO val2017 indoor subset).
 * Recommended model = COCO-pretrained YOLOv8n zero-shot 24-channel selection (mathematically equivalent to COCO
 * 80 + 24-class allowlist; NOT fine-tuned; fine-tune 489 images was worse: mAP50 .4730 vs .5631 -> not shipped).
 *
 * Model: assets/home_indoor_det/yolov8n_zeroshot24_480.onnx 12,746,578 B (24 classes: chair/couch/potted plant/bed/dining table/
 * toilet/tv/laptop/mouse/remote/keyboard/cell phone/microwave/oven/toaster/sink/refrigerator/book/clock/vase/
 * teddy bear/bottle/cup/bowl); real COCO images, re-split by image 489/104/106 (not official COCO train split).
 * OpenCV 4.10 DNN CPU, letterbox 480x480 /255, raw [1,28,4725] -> conf>=0.25 + class-aware NMS 0.45 -> source
 * image size. Synthetic-free (real photos) but limited subset; not real-home capture; not instance seg/tracking;
 * weights AGPL-3.0 (Ultralytics COCO pretrained derivative); Android has no GT scoring.
 */
public final class HomeDetector {
    private static final String TAG = "HomeDetector";
    public static final String ASSET_MODEL = "home_indoor_det/yolov8n_zeroshot24_480.onnx";
    public static final long MODEL_BYTES = 12746578L;
    public static final String MODEL_SHA256 = "3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe";

    static { System.loadLibrary("mono_slam"); }

    private HomeDetector() {}

    public static synchronized File modelFile(Context ctx) throws IOException {
        File dir = new File(ctx.getFilesDir(), "home_indoor_det");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
        File dst = new File(dir, "yolov8n_zeroshot24_480.onnx");
        if (dst.isFile() && (MODEL_BYTES <= 0L || dst.length() == MODEL_BYTES)) return dst;
        File tmp = new File(dir, "yolov8n_zeroshot24_480.onnx.tmp");
        InputStream in = ctx.getAssets().open(ASSET_MODEL);
        FileOutputStream out = new FileOutputStream(tmp);
        try {
            byte[] buf = new byte[64 * 1024]; int n; long total = 0;
            while ((n = in.read(buf)) > 0) { out.write(buf, 0, n); total += n; }
            out.flush();
            if (MODEL_BYTES > 0L && total != MODEL_BYTES) throw new IOException("model bytes " + total + " != " + MODEL_BYTES);
        } finally {
            try { out.close(); } catch (Throwable ignored) {}
            try { in.close(); } catch (Throwable ignored) {}
        }
        if (dst.exists()) { if (!dst.delete()) throw new IOException("cannot replace " + dst); }
        if (!tmp.renameTo(dst)) throw new IOException("rename failed " + tmp);
        Log.i(TAG, "MODEL_READY path=" + dst.getAbsolutePath() + " bytes=" + dst.length());
        return dst;
    }

    /** Native OpenCV DNN YOLOv8n detection: RGB w*h*3 -> JSON {ok,nc,detections:[{x1,y1,x2,y2,score,cls}...]}. */
    public static native String nativeDetect(String modelPath, byte[] rgb, int w, int h);
}
