package com.xunjing.slam;

/**
 * v25 JNI bridge for 2D semantic segmentation used by the 3D semantic map (SemanticMapEngine).
 *
 * Two separate, frozen models / label spaces (never mixed):
 *  - home24: assets/home_indoor_seg/home_deeplab_mobilenet.onnx (44,133,115 B, sha 88decb7f…),
 *            DeepLabV3-MobileNetV3-Large 24 COCO home-indoor object classes + background(24),
 *            EXPERIMENTAL / mid-low host mIoU_target24 0.1623.
 *  - warehouse7: assets/warehouse_semantic/warehouse_unet_small.onnx (4,832,612 B),
 *            UNet 7 classes (floor/wall/ceiling/shelf/pallet/carton/other), Isaac synthetic only.
 *
 * Output grid is 320x240: ids[0..76799], conf[0..76799] (max prob). The engine maps projected
 * source pixels into this grid. Call from a background thread; DNN is CPU-heavy.
 *
 * v27: nativeSegmentHomeEx/WarehouseEx add an inference backend argument:
 *   0 = CPU (OpenCV DNN; same as old 6-arg entries)
 *   1 = NNAPI (ONNX Runtime 1.19.2 + Android NNAPI EP; auto fallback ORT CPU -> OpenCV CPU)
 *   2 = ORT CPU (ONNX Runtime CPU; auto fallback OpenCV CPU)
 * The JSON result reports backend_requested / backend_actual / fallback_reason; backend_actual is
 * one of nnapi, ort_cpu, ort_cpu_fallback, opencv_cpu, opencv_cpu_fallback. "nnapi" means the
 * NNAPI EP session ran successfully; NNAPI may still schedule GPU/NPU/CPU via the vendor driver.
 */
public final class SemanticSeg {
    private static final String TAG = "SemanticSeg";
    public static final int GRID_W = 320;
    public static final int GRID_H = 240;
    public static final int GRID_N = GRID_W * GRID_H;
    public static final int HOME_CLASSES = 25;       // 24 objects + background(24)
    public static final int WAREHOUSE_CLASSES = 7;
    public static final String HOME_MODEL_ASSET = "home_indoor_seg/home_deeplab_mobilenet.onnx";
    public static final String HOME_MODEL_LABELS_ASSET = "home_indoor_seg/home_deeplab_mobilenet_labels.json";
    public static final String HOME_MODEL_META_ASSET = "home_indoor_seg/home_deeplab_mobilenet_meta.json";
    public static final long HOME_MODEL_BYTES = 44133115L;
    public static final String HOME_MODEL_SHA256 = "88decb7f314be93b9a8319f4c123d3dc752de9055420fc59a45688cd00a39792";
    public static final String WAREHOUSE_MODEL_ASSET = "warehouse_semantic/warehouse_unet_small.onnx";
    public static final String WAREHOUSE_LABELS_ASSET = "warehouse_semantic/warehouse_unet_small_labels.json";
    public static final long WAREHOUSE_MODEL_BYTES = 4832612L;
    public static final String WAREHOUSE_MODEL_SHA256 = "cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89";

    static { System.loadLibrary("mono_slam"); }

    private SemanticSeg() {}

    public static native String nativeVersion();

    /**
     * Home24+bg (25 channels). rgb: w*h*3 RGB bytes; outIds/outConf each >= 320*240.
     * Returns JSON {"ok":true,"mean_probs":[25],"mean_conf":..,"total_ms":..,...} or {"ok":false,"error":..}.
     */
    public static native String nativeSegmentHome(String modelPath, byte[] rgb, int w, int h, byte[] outIds, float[] outConf);

    /** Warehouse7 (7 channels); same layout/JSON contract. */
    public static native String nativeSegmentWarehouse(String modelPath, byte[] rgb, int w, int h, byte[] outIds, float[] outConf);

    /** v27 Home24 with explicit backend: 0=CPU, 1=NNAPI, 2=ORT_CPU. Same outputs/JSON + backend fields. */
    public static native String nativeSegmentHomeEx(String modelPath, byte[] rgb, int w, int h, byte[] outIds, float[] outConf, int backend);

    /** v27 Warehouse7 with explicit backend: 0=CPU, 1=NNAPI, 2=ORT_CPU. */
    public static native String nativeSegmentWarehouseEx(String modelPath, byte[] rgb, int w, int h, byte[] outIds, float[] outConf, int backend);
}
