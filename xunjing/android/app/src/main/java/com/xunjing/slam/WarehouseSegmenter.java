package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * v6.0.0 JNI bridge for the on-device warehouse UNet semantic segmentation model (task-39).
 *
 * Model: assets/warehouse_semantic/warehouse_unet_small.onnx (4,832,612 B, 7 classes: floor/wall/ceiling/
 * shelf/pallet/carton/other; input RGB 320x240 ImageNet-normalized; output 7x240x320 softmax probs).
 * Native impl (mono_slam_jni.cpp) uses OpenCV 4.10 DNN CPU (same preprocessing as host-verified
 * warehouse_semantic/src/seg_onnx_cli.cpp) and returns argmax class ids + per-class mean probs as JSON.
 * This is CPU-heavy (~tens-hundreds ms/frame): always call from a background thread. Not live detection.
 */
public final class WarehouseSegmenter {
    private static final String TAG = "WarehouseSegmenter";
    public static final String ASSET_MODEL = "warehouse_semantic/warehouse_unet_small.onnx";
    public static final String ASSET_LABELS = "warehouse_semantic/warehouse_unet_small_labels.json";
    public static final long MODEL_BYTES = 4832612L;
    public static final String MODEL_SHA256 = "cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89";

    static { System.loadLibrary("mono_slam"); }

    private WarehouseSegmenter() {}

    /** Copy the 4.83 MB model from assets to internal files on first use; returns the cached file. */
    public static synchronized File modelFile(Context ctx) throws IOException {
        File dir = new File(ctx.getFilesDir(), "warehouse_semantic");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
        File dst = new File(dir, "warehouse_unet_small.onnx");
        if (dst.isFile() && dst.length() == MODEL_BYTES) return dst;
        File tmp = new File(dir, "warehouse_unet_small.onnx.tmp");
        InputStream in = ctx.getAssets().open(ASSET_MODEL);
        FileOutputStream out = new FileOutputStream(tmp);
        try {
            byte[] buf = new byte[64 * 1024]; int n; long total = 0;
            while ((n = in.read(buf)) > 0) { out.write(buf, 0, n); total += n; }
            out.flush();
            if (total != MODEL_BYTES) throw new IOException("model bytes " + total + " != " + MODEL_BYTES);
        } finally {
            try { out.close(); } catch (Throwable ignored) {}
            try { in.close(); } catch (Throwable ignored) {}
        }
        if (dst.exists()) { if (!dst.delete()) throw new IOException("cannot replace " + dst); }
        if (!tmp.renameTo(dst)) throw new IOException("rename failed " + tmp);
        Log.i(TAG, "MODEL_READY path=" + dst.getAbsolutePath() + " bytes=" + dst.length());
        return dst;
    }

    /** Native OpenCV DNN inference: RGB w*h*3 -> outIds[w*h] class 0..6, outProb[7] mean softmax prob; returns JSON. */
    public static native String nativeSegment(String modelPath, byte[] rgb, int w, int h, byte[] outIds, float[] outProb);
}
