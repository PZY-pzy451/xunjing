package com.xunjing.slam;

import android.content.Context;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedOutputStream;
import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.RandomAccessFile;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TimeZone;

/**
 * v25 true 3D semantic map engine (pure Java on-device; 2D segmentation is native via SemanticSeg).
 *
 * Pipeline:
 *   1) Read saved map (mono_maps/&lt;mapid&gt;/map.json + dense_keyframes.json + keyframes/) and
 *      candidate 3D geometry: dense_points.ply (preferred) → dense_mesh.ply vertices → sparse map_points.
 *   2) Run a frozen 2D model on keyframes (<=40 views): home24 DeepLab 25c (EXPERIMENTAL, mid-low
 *      host mIoU_target24 0.1623) or warehouse7 UNet (Isaac synthetic domain only).
 *   3) For each candidate 3D point per view: project with K/D & Rwc/twc, z>0/in-image, per-view
 *      z-buffer (320x240 + 3x3 tolerance) visibility test; sample class/prob at the projected pixel;
 *      collect per-class probability-weighted votes, support views, background/occluded stats.
 *   4) Accept a point only when support>=minVotes and top-vote share>=minShare; otherwise unknown.
 *   5) Same-class 3D voxel connectivity (26-neighbour) → semantic objects (thing classes only;
 *      floor/wall/ceiling are stuff for warehouse7).
 *   6) Write worlds/&lt;world_id&gt;/semantic_map.json + compact semantic_vertices.bin; update the
 *      WorldStore `semantic_map` layer. Legacy 2D `semantics` is kept untouched.
 *
 * Honest boundaries: 3D semantic accuracy has NO GT evaluation here; home24 is experimental/mid-low;
 * warehouse7 is synthetic-only; background/unknown are NOT free space; this layer is not a navigation/
 * safety input. The host reference lift (docs/v25/semantic/scripts/reference_lift.py) mirrors this
 * algorithm on the Isaac test bundle for expected numbers; it is NOT the Android output.
 */
public final class SemanticMapEngine {
    private static final String TAG = "SemanticMapEngine";
    public static final String SCHEMA = "xunjing.world.semantic_map.v1";
    public static final String VERSION = "29.0.0";
    public static final String MODEL_HOME = "home24";
    public static final String MODEL_WAREHOUSE = "warehouse7";
    public static final int GRID_W = 320, GRID_H = 240, GRID_N = 320 * 240;
    public static final double DEFAULT_MIN_CONF = 0.35;
    public static final int DEFAULT_MIN_VOTES = 2;
    public static final double DEFAULT_MIN_SHARE = 0.55;
    public static final int DEFAULT_MIN_OBJECT_POINTS = 8;
    public static final int DEFAULT_MAX_KEYFRAMES = 40;
    // v28 strict home24 multiview/object filtering (warehouse7 keeps the original defaults above).
    public static final int HOME_MIN_VOTES = 3;
    public static final double HOME_MIN_CONF = 0.40;
    public static final double HOME_MIN_SHARE = 0.60;
    public static final int HOME_MIN_OBJECT_POINTS = 60;
    public static final double HOME_MIN_OBJECT_MEAN_SUPPORT = 2.0;
    // v28 home24 detection gate: a seg pixel (class 0..23) survives only when the same class has a
    // YOLOv8n detection (score>=GATE_MIN_SCORE) on that keyframe and the pixel lies inside that
    // class's detection box (expanded a little in the 320x240 seg grid).  "宁缺勿滥" — may miss.
    public static final double GATE_MIN_SCORE = 0.30;
    public static final int GATE_EXPAND_PX = 4;
    public static final double GATE_EXPAND_FRAC = 0.04;
    public static final String GATE_MODEL = "YOLOv8n 24类 · home_indoor_det/yolov8n_zeroshot24_480.onnx";

    // v29: scene prior for HOME24 only.  Bedroom is the default scene (user: 家居场景需要注意是卧室).
    // The prior does NOT add classes: home24 has only 24 COCO object classes; wardrobe/nightstand/
    // lamp/pillow/blanket/curtain/mirror/desk are NOT in the model.  Bedroom mode suppresses classes
    // that are implausible in a bedroom and lowers / tightens the per-class detection gate for bed
    // and chair.  "all" restores the v28 24-class behaviour (0.30 / 4px+4%).
    public static final String SCENE_BEDROOM = "bedroom";
    public static final String SCENE_ALL = "all";
    public static final String SCENE_PREF_NAME = "xunjing_v29";
    public static final String SCENE_PREF_KEY = "semantic_scene";
    public static final int[] BEDROOM_ALLOWED_CLASSES = {3, 0, 17, 7, 6, 2, 18, 19, 20, 22, 21, 23, 11, 9, 10, 8, 4};
    // bed=3, chair=0, book=17, laptop=7, tv=6, potted plant=2, clock=18, vase=19, teddy bear=20,
    // cup=22, bottle=21, bowl=23, cell phone=11, remote=9, keyboard=10, mouse=8, dining table=4
    public static final int[] BEDROOM_SUPPRESSED_CLASSES = {1, 5, 12, 13, 14, 15, 16};
    // couch=1, toilet=5, microwave=12, oven=13, toaster=14, sink=15, refrigerator=16
    public static final String[] BEDROOM_MISSING_CLASSES = {
            "wardrobe（衣柜）— 不在 COCO home24 24 类内，无法标注",
            "nightstand（床头柜）— 不在模型内",
            "lamp（台灯/床头灯）— 不在模型内",
            "pillow（枕头）— 不在模型内",
            "blanket（被子/床品）— 不在模型内",
            "curtain（窗帘）— 不在模型内",
            "mirror（镜子）— 不在模型内",
            "desk（书桌）— 无专类；仅 dining table 作为近似（可能标成餐桌/不标）"
    };

    public static String normalizeScene(String scene) {
        if (scene != null && SCENE_ALL.equalsIgnoreCase(scene.trim())) return SCENE_ALL;
        return SCENE_BEDROOM;
    }

    public static String sceneLabel(String scene) {
        return SCENE_ALL.equals(normalizeScene(scene)) ? "全部家居" : "卧室（推荐）";
    }

    /** v29 scene pref (default bedroom), shared by SemanticMapActivity + generate. */
    public static String getScene(Context c) {
        try {
            SharedPreferences p = c.getApplicationContext().getSharedPreferences(SCENE_PREF_NAME, Context.MODE_PRIVATE);
            return normalizeScene(p.getString(SCENE_PREF_KEY, SCENE_BEDROOM));
        } catch (Throwable t) { return SCENE_BEDROOM; }
    }

    public static void setScene(Context c, String scene) {
        String s = normalizeScene(scene);
        try {
            c.getApplicationContext().getSharedPreferences(SCENE_PREF_NAME, Context.MODE_PRIVATE)
                    .edit().putString(SCENE_PREF_KEY, s).apply();
            AppLog.event("SEMANTIC_SCENE", "pref " + SCENE_PREF_KEY + "=" + s + " (" + sceneLabel(s) + ")");
        } catch (Throwable ignored) {}
    }

    private static final class GateRule {
        final double minScore; final int expandPx; final double expandFrac;
        GateRule(double s, int px, double f) { minScore = s; expandPx = px; expandFrac = f; }
    }

    /** v29 per-class home24 gate; bedroom: bed .20/8%, chair .25/6%, others .30/4px+4%; all: .30/4px+4%. */
    private static GateRule gateRuleFor(boolean isHome, String sceneMode, int cls) {
        if (isHome && SCENE_BEDROOM.equals(sceneMode)) {
            if (cls == 3) return new GateRule(0.20, 4, 0.08);
            if (cls == 0) return new GateRule(0.25, 4, 0.06);
        }
        return new GateRule(GATE_MIN_SCORE, GATE_EXPAND_PX, GATE_EXPAND_FRAC);
    }

    /** Object list order in bedroom: bed first, chair second, others by n_points (stable). */
    private static int bedroomObjectRank(int cls) {
        if (cls == 3) return 0;
        if (cls == 0) return 1;
        return 2;
    }

    public interface Progress { void onProgress(String stage, int done, int total); }

    public static final class Result {
        public boolean ok = false;
        public String error = "";
        public String worldId = "", mapId = "", modelKey = "";
        public int candidates = 0, known = 0, unknown = 0, objects = 0, views = 0;
        public long durationMs = 0;
        public String jsonPath = "", binPath = "";
        public JSONObject semanticMap;
        // v27 inference backend reporting (requested 0=CPU/1=NNAPI/2=ORT_CPU; actual nnapi/ort_cpu/
        // ort_cpu_fallback/opencv_cpu/opencv_cpu_fallback, or counts-joined if frames differed)
        public int backendRequested = 0;
        public String backendActual = "";
        public String backendNote = "";
        public JSONObject inferenceBackend;
        // v28 detection gate summary (also stored as semantic_map.json.detection_gate)
        public JSONObject detectionGate;
        public int gateRejectedVotes = 0;
        // v29 scene / bedroom prior (home24 only)
        public String sceneMode = "";
        public JSONObject bedroomPrior;
        public int sceneSuppressedVotes = 0;
    }

    private SemanticMapEngine() {}

    // =====================================================================================
    // Model metadata / assets
    // =====================================================================================
    public static final class ModelSpec {
        public String key, id, name, domain, quality, source, assetModel, assetLabels, assetMeta;
        public long bytes;
        public String sha256;
        public int classes;       // model output channels (25 or 7)
        public int targetClasses; // 24 home objects, 7 warehouse classes
        public int backgroundClass = -1;
        public double miouTarget24 = Double.NaN, miouAll25 = Double.NaN, miouTarget = Double.NaN, pixelAcc = Double.NaN;
        public JSONArray labels = new JSONArray();
    }

    public static String normalizeModelKey(String k) {
        if (k == null) return MODEL_HOME;
        String s = k.toLowerCase(Locale.US);
        if (s.contains("warehouse") || s.contains("unet7") || s.contains("warehouse7") || s.contains("7")) return MODEL_WAREHOUSE;
        return MODEL_HOME;
    }

    public static ModelSpec modelSpec(Context ctx, String modelKey) {
        String key = normalizeModelKey(modelKey);
        ModelSpec m = new ModelSpec();
        m.key = key;
        try {
            if (MODEL_WAREHOUSE.equals(key)) {
                m.id = "warehouse7_unet_small";
                m.name = "UNet small · warehouse7 (Isaac Isaac Sim 合成域)";
                m.domain = "Isaac Sim warehouse_smoke_01 合成域（仅合成 7 类：floor/wall/ceiling/shelf/pallet/carton/other）";
                m.quality = "synthetic_domain_only";
                m.source = "xunjing/slam-research/warehouse_semantic（task-39）；assets/warehouse_semantic/warehouse_unet_small.onnx";
                m.assetModel = SemanticSeg.WAREHOUSE_MODEL_ASSET;
                m.assetLabels = SemanticSeg.WAREHOUSE_LABELS_ASSET;
                m.bytes = SemanticSeg.WAREHOUSE_MODEL_BYTES;
                m.sha256 = SemanticSeg.WAREHOUSE_MODEL_SHA256;
                m.classes = 7; m.targetClasses = 7; m.backgroundClass = -1;
                m.miouTarget = 0.9372; m.pixelAcc = 0.9786;
            } else {
                m.id = "home24_deeplab_mobilenet_v3";
                m.name = "DeepLabV3-MobileNetV3-Large · home24 + background";
                m.domain = "真实 COCO val2017 家庭室内 24 类子集（699 图启发式筛选；不是新采集/不是仓库）";
                m.quality = "experimental_mid_low";
                m.source = "xunjing/slam-research/home_indoor_seg（task-50）；assets/home_indoor_seg/home_deeplab_mobilenet.onnx";
                m.assetModel = SemanticSeg.HOME_MODEL_ASSET;
                m.assetLabels = SemanticSeg.HOME_MODEL_LABELS_ASSET;
                m.assetMeta = SemanticSeg.HOME_MODEL_META_ASSET;
                m.bytes = SemanticSeg.HOME_MODEL_BYTES;
                m.sha256 = SemanticSeg.HOME_MODEL_SHA256;
                m.classes = 25; m.targetClasses = 24; m.backgroundClass = 24;
                m.miouTarget24 = 0.1623; m.miouAll25 = 0.1835; m.pixelAcc = 0.6871;
            }
        } catch (Throwable t) { Log.w(TAG, "modelSpec: " + t); }
        try {
            JSONObject labelsRoot = new JSONObject(readAsset(ctx, m.assetLabels));
            JSONArray arr = labelsRoot.optJSONArray("classes");
            JSONArray out = new JSONArray();
            for (int i = 0; arr != null && i < arr.length(); i++) {
                JSONObject c = arr.optJSONObject(i);
                if (c == null) continue;
                int id = c.optInt("id", i);
                JSONObject o = new JSONObject();
                o.put("id", id); o.put("en", c.optString("en", "class" + id)); o.put("zh", c.optString("zh", c.optString("en", "class" + id)));
                o.put("color", c.optString("color", "#8899AA"));
                boolean stuff = MODEL_WAREHOUSE.equals(m.key) && id <= 2;
                o.put("kind", stuff ? "stuff" : (id == m.backgroundClass ? "background" : "thing"));
                if (MODEL_WAREHOUSE.equals(m.key)) o.put("is_stuff", stuff);
                out.put(o);
            }
            m.labels = out;
        } catch (Throwable t) { Log.w(TAG, "labels: " + t); }
        return m;
    }

    private static String readAsset(Context ctx, String path) throws IOException {
        try (InputStream in = ctx.getAssets().open(path)) {
            ByteArrayOutputStream b = new ByteArrayOutputStream();
            byte[] buf = new byte[65536]; int n;
            while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
            return new String(b.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    /** Copy frozen model from assets to internal files once (size-checked; no network). */
    public static File ensureModelFile(Context ctx, ModelSpec m) throws IOException {
        File dir = new File(ctx.getFilesDir(), "semantic_models");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
        String base = m.assetModel.substring(m.assetModel.lastIndexOf('/') + 1);
        File dst = new File(dir, base);
        if (dst.isFile() && dst.length() == m.bytes) return dst;
        File tmp = new File(dir, base + ".tmp");
        try (InputStream in = ctx.getAssets().open(m.assetModel); FileOutputStream out = new FileOutputStream(tmp)) {
            byte[] buf = new byte[1 << 20]; int n; long total = 0;
            while ((n = in.read(buf)) > 0) { out.write(buf, 0, n); total += n; }
            out.flush();
            if (total != m.bytes) throw new IOException("model size " + total + " != " + m.bytes);
        }
        if (dst.exists()) dst.delete();
        if (!tmp.renameTo(dst)) throw new IOException("rename " + tmp + " failed");
        Log.i(TAG, "MODEL_READY " + m.key + " " + dst.getAbsolutePath() + " bytes=" + dst.length());
        return dst;
    }

    // =====================================================================================
    // Public generate entry
    // =====================================================================================
    public static Result generate(Context ctx, String mapIdIn, String worldIdIn, String modelKey, Progress cb) {
        return generate(ctx, mapIdIn, worldIdIn, modelKey, cb, InferenceBackend.CPU);
    }

    /**
     * v27: explicit 2D inference backend (0=OpenCV CPU, 1=ONNX Runtime NNAPI, 2=ORT CPU).
     * The native side applies automatic fallback and reports the actual backend per frame.
     */
    public static Result generate(Context ctx, String mapIdIn, String worldIdIn, String modelKey, Progress cb, int backend) {
        // v29: backward-compatible callers (no scene arg) use the bedroom scene for home24.
        // warehouse7 ignores the scene (prior not applied).
        return generate(ctx, mapIdIn, worldIdIn, modelKey, cb, backend, SCENE_BEDROOM);
    }

    /**
     * v29: explicit scene ("bedroom" default / "all" = original 24-class home24 behaviour).
     * Only home24 uses the scene prior; warehouse7 is never gated/suppressed by it.
     */
    public static Result generate(Context ctx, String mapIdIn, String worldIdIn, String modelKey, Progress cb, int backend, String sceneIn) {
        final int requested = (backend == InferenceBackend.NNAPI || backend == InferenceBackend.ORT_CPU)
                ? backend : InferenceBackend.CPU;
        Result R = new Result();
        R.backendRequested = requested;
        long tAll = System.currentTimeMillis();
        try {
            final Context app = ctx.getApplicationContext();
            ModelSpec ms = modelSpec(app, modelKey);
            R.modelKey = ms.key;
            final boolean isHome = MODEL_HOME.equals(ms.key);
            final String sceneRequested = normalizeScene(sceneIn);
            final String sceneMode = isHome ? sceneRequested : SCENE_ALL;
            final boolean bedroomPrior = isHome && SCENE_BEDROOM.equals(sceneMode);
            R.sceneMode = sceneMode;
            String mapId = mapIdIn == null ? "" : mapIdIn.trim();
            if (mapId.isEmpty()) {
                CoreExporter.LatestMap lm = CoreExporter.findLatestMapWithKeyframes(app);
                if (lm == null) { R.error = "没有带真实关键帧的已保存地图，请先采集建图/保存"; return R; }
                mapId = lm.dirId;
            }
            File mapDir = new File(MonoMapStore.mapsDir(app), mapId);
            if (!mapDir.isDirectory() && new File(MonoMapStore.mapsDir(app), mapId).isDirectory() == false) {
                // maybe mapId is map.json id != dir name: scan maps for id
                File root = MonoMapStore.mapsDir(app);
                File[] ds = root.listFiles();
                if (ds != null) for (File d : ds) {
                    try { JSONObject m = new JSONObject(MonoMapStore.readText(new File(d, "map.json"))); if (mapId.equals(m.optString("id", ""))) { mapDir = d; break; } } catch (Throwable ignored) {}
                }
            }
            if (!new File(mapDir, "map.json").isFile()) { R.error = "地图不存在或缺少 map.json：" + mapId; return R; }
            R.mapId = mapId;
            if (cb != null) cb.onProgress("读取地图 / 关键帧…", 0, 1);
            JSONObject mapObj = new JSONObject(MonoMapStore.readText(new File(mapDir, "map.json")));
            JSONObject kfJson = WorldStore.readJson(new File(mapDir, "dense_keyframes.json"));
            if (kfJson == null) { R.error = "缺少 dense_keyframes.json：3D 语义需要带位姿的真实关键帧"; return R; }
            JSONArray kfs = kfJson.optJSONArray("frames");
            if (kfs == null || kfs.length() == 0) { R.error = "dense_keyframes.json 没有 frames"; return R; }

            // Resolve world id (prefer explicit; else existing world linked to this map; else mapId)
            String worldId = worldIdIn == null ? "" : worldIdIn.trim();
            if (worldId.isEmpty()) worldId = WorldStore.loadWorld(app, mapId) != null ? mapId : "";
            if (worldId.isEmpty()) {
                WorldStore.sync(app);
                worldId = findWorldForMap(app, mapId);
            }
            if (worldId.isEmpty()) worldId = mapId;
            R.worldId = worldId;
            File wd = new File(WorldStore.worldsRoot(app), worldId);
            if (!wd.exists()) wd.mkdirs();

            // Candidate 3D points: dense_points.ply → dense_mesh.ply → sparse map_points
            if (cb != null) cb.onProgress("读取稠密点云 / 稀疏点…", 0, 1);
            Points pts = loadCandidates(app, mapId, mapObj);
            if (pts == null || pts.n < 3) { R.error = "没有可用的 3D 候选点（dense_points.ply / dense_mesh.ply / map_points 均无有效点）"; return R; }
            R.candidates = pts.n;
            double[] diag = new double[1];
            double[] bounds = boundsOf(pts, diag);
            double absTol = 0.02 * diag[0];

            // Select up to maxKeyframes evenly, only frames whose image exists.
            List<Integer> usable = new ArrayList<>();
            for (int i = 0; i < kfs.length(); i++) {
                JSONObject k = kfs.optJSONObject(i); if (k == null) continue;
                String rel = k.optString("image_rel", k.optString("image", ""));
                File img = new File(mapDir, rel);
                if (rel.isEmpty() || !img.isFile()) continue;
                if (k.optJSONArray("Rwc") == null || k.optJSONArray("twc") == null) continue;
                usable.add(i);
            }
            if (usable.isEmpty()) { R.error = "关键帧图片缺失（keyframes/ 为空或 image_rel 无效）；无法做 3D 语义提升"; return R; }
            int maxKf = Math.min(64, DEFAULT_MAX_KEYFRAMES);
            List<Integer> chosen = new ArrayList<>();
            if (usable.size() <= maxKf) chosen.addAll(usable);
            else for (int j = 0; j < maxKf; j++) chosen.add(usable.get(Math.round(j * (usable.size() - 1) / (float) (maxKf - 1))));
            // dedupe (rounding can repeat)
            List<Integer> uniq = new ArrayList<>();
            HashSet<Integer> seenIdx = new HashSet<>();
            for (Integer c : chosen) if (seenIdx.add(c)) uniq.add(c);
            chosen = uniq;
            R.views = chosen.size();

            // Ensure model is ready (asset copy may take a few seconds first time)
            if (cb != null) cb.onProgress("准备模型（首次复制 " + (ms.bytes / 1048576) + " MB）…", 0, chosen.size());
            File modelFile = ensureModelFile(app, ms);
            JSONObject modelAssetMeta = null;
            try { if (ms.assetMeta != null) modelAssetMeta = new JSONObject(readAsset(app, ms.assetMeta)); } catch (Throwable ignored) {}

            final int N = pts.n;
            final int C = ms.classes;
            final int target = ms.targetClasses;
            final int bgClass = ms.backgroundClass;
            // v28: strict home24 multiview/object filtering; warehouse7 keeps v25 defaults.
            final int minVotes = isHome ? HOME_MIN_VOTES : DEFAULT_MIN_VOTES;
            final double minConf = isHome ? HOME_MIN_CONF : DEFAULT_MIN_CONF;
            final double minShare = isHome ? HOME_MIN_SHARE : DEFAULT_MIN_SHARE;
            final int minObjPoints = isHome ? HOME_MIN_OBJECT_POINTS : DEFAULT_MIN_OBJECT_POINTS;
            final double minObjMeanSupport = isHome ? HOME_MIN_OBJECT_MEAN_SUPPORT : 0.0;
            final double gateMinScore = GATE_MIN_SCORE;
            final int gateExpandPx = GATE_EXPAND_PX;
            final double gateExpandFrac = GATE_EXPAND_FRAC;
            // v29 per-class gate rules + scene allow/suppress masks (home24 only).
            final double[] gateScoreByClass = new double[target];
            final int[] gatePxByClass = new int[target];
            final double[] gateFracByClass = new double[target];
            for (int c = 0; c < target; c++) {
                GateRule gr = gateRuleFor(isHome, sceneMode, c);
                gateScoreByClass[c] = gr.minScore; gatePxByClass[c] = gr.expandPx; gateFracByClass[c] = gr.expandFrac;
            }
            final boolean[] sceneSuppressedMask = new boolean[target];
            final int[] sceneClassOrder;
            if (bedroomPrior) {
                for (int c : BEDROOM_SUPPRESSED_CLASSES) if (c >= 0 && c < target) sceneSuppressedMask[c] = true;
                int bgN = (bgClass >= 0 && bgClass < C) ? 1 : 0;
                sceneClassOrder = new int[BEDROOM_ALLOWED_CLASSES.length + BEDROOM_SUPPRESSED_CLASSES.length + bgN];
                int oi = 0;
                for (int c : BEDROOM_ALLOWED_CLASSES) sceneClassOrder[oi++] = c;
                for (int c : BEDROOM_SUPPRESSED_CLASSES) sceneClassOrder[oi++] = c;
                if (bgN == 1) sceneClassOrder[oi] = bgClass;
            } else {
                sceneClassOrder = new int[C];
                for (int c = 0; c < C; c++) sceneClassOrder[c] = c;
            }
            final int[] gateRejected = new int[N];
            final int[] suppressedHits = new int[N];
            int sceneSuppressedPixels = 0, gateSuppressedDets = 0;
            // v28 detection gate state (home24 only). Preflight on the first chosen frame so a
            // missing/broken detector falls back to the original ungated path for the WHOLE run
            // instead of silently mixing gated/ungated frames.
            boolean gateEnabled = isHome;
            boolean gateFallback = false;
            String gateReason = "";
            String gatePreflightJson = null;
            String gateModelPath = "";
            double gateDetMsSum = 0;
            int gateRawDetTotal = 0, gateDetTotal = 0, gateFrames = 0, gateZeroDetFrames = 0, gateFrameFailures = 0;
            int gatePixelsRejected = 0;
            final HashSet<Integer> gateClassesSeen = new HashSet<>();
            if (isHome) {
                try {
                    File dm = HomeDetector.modelFile(app);
                    gateModelPath = dm.getAbsolutePath();
                    JSONObject k0 = kfs.getJSONObject(chosen.get(0));
                    File img0 = new File(mapDir, k0.optString("image_rel", k0.optString("image", "")));
                    Bitmap b0 = BitmapFactory.decodeFile(img0.getAbsolutePath());
                    if (b0 == null) throw new IOException("preflight image decode failed");
                    int iw0 = b0.getWidth(), ih0 = b0.getHeight();
                    byte[] rgb0 = bitmapToRgb(b0);
                    b0.recycle();
                    if (rgb0 == null || iw0 <= 0 || ih0 <= 0) throw new IOException("preflight rgb failed");
                    String pj = HomeDetector.nativeDetect(gateModelPath, rgb0, iw0, ih0);
                    JSONObject po = new JSONObject(pj);
                    if (!po.optBoolean("ok", false)) throw new IOException(po.optString("error", "nativeDetect not ok"));
                    gatePreflightJson = pj;
                    gateDetMsSum += po.optDouble("ms_total", 0);
                    Log.i(TAG, "SEMANTIC_GATE preflight ok det_ms=" + po.optDouble("ms_total", 0) + " n=" + po.optInt("n", 0));
                    AppLog.event("SEMANTIC_GATE", "preflight ok det_ms=" + po.optDouble("ms_total", 0) + " n=" + po.optInt("n", 0));
                } catch (Throwable t) {
                    gateEnabled = false; gateFallback = true; gatePreflightJson = null;
                    gateReason = "detector_unavailable: " + t;
                    Log.w(TAG, "SEMANTIC_GATE fallback (ungated home24): " + t);
                    AppLog.event("SEMANTIC_GATE", "fallback reason=detector_unavailable err=" + t);
                }
            } else {
                gateReason = "only_home24_gated";
            }
            final float[][] votes = new float[N][C];
            final int[] support = new int[N];
            final int[] projCnt = new int[N];
            final int[] visCnt = new int[N];
            final int[] bgCnt = new int[N];
            final long[] frMask = new long[N];
            final int[] segIds = new int[GRID_N];
            final float[] segConf = new float[GRID_N];
            final int[] frameIdsUsed = new int[chosen.size()];
            double twoDMsSum = 0, twoDConfSum = 0; int twoDCount = 0;
            // v27: aggregate actual 2D inference backend per frame
            final LinkedHashMap<String, Integer> backendCounts = new LinkedHashMap<>();
            String backendFallbackReason = "";

            for (int vi = 0; vi < chosen.size(); vi++) {
                int ki = chosen.get(vi);
                JSONObject k = kfs.getJSONObject(ki);
                frameIdsUsed[vi] = k.optInt("frame", ki);
                File imgFile = new File(mapDir, k.optString("image_rel", k.optString("image", "")));
                if (cb != null) cb.onProgress("2D 分割 " + (vi + 1) + "/" + chosen.size() + "（" + ms.key + "）…", vi, chosen.size());
                Bitmap bmp = BitmapFactory.decodeFile(imgFile.getAbsolutePath());
                if (bmp == null) continue;
                int iw = bmp.getWidth(), ih = bmp.getHeight();
                byte[] rgb = bitmapToRgb(bmp);
                bmp.recycle();
                if (rgb == null || iw <= 0 || ih <= 0) continue;
                byte[] idsOut = new byte[GRID_N];
                float[] confOut = new float[GRID_N];
                String sj;
                if (MODEL_WAREHOUSE.equals(ms.key)) sj = SemanticSeg.nativeSegmentWarehouseEx(modelFile.getAbsolutePath(), rgb, iw, ih, idsOut, confOut, requested);
                else sj = SemanticSeg.nativeSegmentHomeEx(modelFile.getAbsolutePath(), rgb, iw, ih, idsOut, confOut, requested);
                JSONObject sr = new JSONObject(sj);
                if (!sr.optBoolean("ok", false)) { R.error = "2D 分割失败（frame " + frameIdsUsed[vi] + "）：" + sr.optString("error", sj); return R; }
                String segActual = sr.optString("backend_actual", "");
                if (segActual.isEmpty()) segActual = requested == InferenceBackend.CPU ? "opencv_cpu" : "unknown";
                Integer bcnt = backendCounts.get(segActual);
                backendCounts.put(segActual, bcnt == null ? 1 : bcnt + 1);
                String freason = sr.optString("fallback_reason", "");
                if (backendFallbackReason.isEmpty() && !freason.isEmpty()) backendFallbackReason = freason;
                for (int i = 0; i < GRID_N; i++) { segIds[i] = idsOut[i] & 255; segConf[i] = confOut[i]; }
                twoDMsSum += sr.optDouble("total_ms", 0); twoDConfSum += sr.optDouble("mean_conf", 0); twoDCount++;

                // ---- v28 home24 detection gate: same-class YOLOv8n boxes on THIS keyframe ----
                // A seg pixel class c (0..23) may vote only if this frame has a same-class detection
                // (score>=GATE_MIN_SCORE) and the pixel lies in that class's box (scaled to 320x240,
                // expanded by GATE_EXPAND_PX + GATE_EXPAND_FRAC*box size). No detection => no vote
                // ("宁缺勿滥"; this can miss real objects — reported honestly). Warehouse7 is never gated.
                HashMap<Integer, boolean[]> classMasks = null;
                if (gateEnabled) {
                    try {
                        String dj;
                        if (vi == 0 && gatePreflightJson != null) dj = gatePreflightJson;
                        else dj = HomeDetector.nativeDetect(gateModelPath, rgb, iw, ih);
                        JSONObject d = new JSONObject(dj);
                        if (!d.optBoolean("ok", false)) throw new IOException(d.optString("error", "nativeDetect not ok"));
                        if (!(vi == 0 && gatePreflightJson != null)) gateDetMsSum += d.optDouble("ms_total", 0);
                        JSONArray dets = d.optJSONArray("detections");
                        int nRaw = dets == null ? 0 : dets.length();
                        gateRawDetTotal += nRaw;
                        classMasks = new HashMap<>();
                        int kept = 0;
                        for (int di = 0; dets != null && di < nRaw; di++) {
                            JSONObject o = dets.optJSONObject(di); if (o == null) continue;
                            double score = o.optDouble("score", 0);
                            int cls = o.optInt("cls", -1);
                            if (cls < 0 || cls >= target) continue;
                            // v29: suppressed classes are never allowed to vote in bedroom mode.
                            if (bedroomPrior && sceneSuppressedMask[cls]) { gateSuppressedDets++; continue; }
                            if (score < gateScoreByClass[cls]) continue;
                            kept++;
                            gateClassesSeen.add(cls);
                            double x1 = o.optDouble("x1", 0), y1 = o.optDouble("y1", 0), x2 = o.optDouble("x2", 0), y2 = o.optDouble("y2", 0);
                            if (x2 < x1) { double t = x1; x1 = x2; x2 = t; }
                            if (y2 < y1) { double t = y1; y1 = y2; y2 = t; }
                            double gx1 = x1 * GRID_W / iw, gx2 = x2 * GRID_W / iw, gy1 = y1 * GRID_H / ih, gy2 = y2 * GRID_H / ih;
                            double ew = Math.max(gatePxByClass[cls], gateFracByClass[cls] * Math.max(1.0, gx2 - gx1));
                            double eh = Math.max(gatePxByClass[cls], gateFracByClass[cls] * Math.max(1.0, gy2 - gy1));
                            int bx0 = Math.max(0, (int) Math.floor(gx1 - ew)), bx1 = Math.min(GRID_W - 1, (int) Math.ceil(gx2 + ew));
                            int by0 = Math.max(0, (int) Math.floor(gy1 - eh)), by1 = Math.min(GRID_H - 1, (int) Math.ceil(gy2 + eh));
                            if (bx1 < bx0 || by1 < by0) continue;
                            boolean[] m = classMasks.get(cls);
                            if (m == null) { m = new boolean[GRID_N]; classMasks.put(cls, m); }
                            for (int yy = by0; yy <= by1; yy++) for (int xx = bx0; xx <= bx1; xx++) m[yy * GRID_W + xx] = true;
                        }
                        gateFrames++; gateDetTotal += kept;
                        if (kept == 0) gateZeroDetFrames++;
                    } catch (Throwable t) {
                        gateFrameFailures++;
                        gateFallback = true;
                        if (gateReason.isEmpty()) gateReason = "frame_detection_failed";
                        gateEnabled = false; classMasks = null;
                        Log.w(TAG, "SEMANTIC_GATE frame fallback frame=" + frameIdsUsed[vi] + " err=" + t);
                        AppLog.event("SEMANTIC_GATE", "frame_fallback frame=" + frameIdsUsed[vi] + " err=" + t);
                    }
                }

                // pose / intrinsics
                double R0, R1, R2, R3, R4, R5, R6, R7, R8;
                JSONArray ra = k.optJSONArray("Rwc");
                R0 = ra.optDouble(0); R1 = ra.optDouble(1); R2 = ra.optDouble(2);
                R3 = ra.optDouble(3); R4 = ra.optDouble(4); R5 = ra.optDouble(5);
                R6 = ra.optDouble(6); R7 = ra.optDouble(7); R8 = ra.optDouble(8);
                JSONArray ta = k.optJSONArray("twc");
                double tx = ta.optDouble(0), ty = ta.optDouble(1), tz = ta.optDouble(2);
                double fx, fy, cx, cy;
                JSONArray ka = k.optJSONArray("K");
                if (ka != null && ka.length() >= 3) {
                    JSONArray r0 = ka.optJSONArray(0); JSONArray r1 = ka.optJSONArray(1);
                    fx = r0.optDouble(0); cx = r0.optDouble(2); fy = r1.optDouble(1); cy = r1.optDouble(2);
                } else {
                    JSONArray km = k.optJSONArray("K_row_major");
                    fx = km == null ? 0 : km.optDouble(0); cx = km == null ? 0 : km.optDouble(2);
                    fy = km == null ? 0 : km.optDouble(4); cy = km == null ? 0 : km.optDouble(5);
                }
                if (!(fx > 0) || !(fy > 0) || iw <= 0 || ih <= 0) continue;
                double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
                JSONArray da = k.optJSONArray("D");
                if (da != null && da.length() > 0) {
                    k1 = da.optDouble(0); k2 = da.length() > 1 ? da.optDouble(1) : 0; p1 = da.length() > 2 ? da.optDouble(2) : 0;
                    p2 = da.length() > 3 ? da.optDouble(3) : 0; k3 = da.length() > 4 ? da.optDouble(4) : 0;
                }
                if (cb != null) cb.onProgress("3D 投影 / z-buffer / 投票 " + (vi + 1) + "/" + chosen.size() + "…", vi, chosen.size());
                float[] zmin = new float[GRID_N]; Arrays.fill(zmin, Float.MAX_VALUE);
                int[] pIx = new int[N]; int[] pIy = new int[N]; float[] pZ = new float[N]; boolean[] pProj = new boolean[N];
                for (int i = 0; i < N; i++) {
                    double dx = pts.x[i] - tx, dy = pts.y[i] - ty, dz = pts.z[i] - tz;
                    double xc = R0 * dx + R3 * dy + R6 * dz;
                    double yc = R1 * dx + R4 * dy + R7 * dz;
                    double zc = R2 * dx + R5 * dy + R8 * dz;
                    if (!(zc > 0.05)) continue;
                    double x = xc / zc, y = yc / zc;
                    double r2 = x * x + y * y, rad = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
                    double xd = x * rad + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
                    double yd = y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
                    double u = fx * xd + cx, v = fy * yd + cy;
                    if (u < 0 || u >= iw - 1e-6 || v < 0 || v >= ih - 1e-6) continue;
                    int ix = (int) Math.floor(u * GRID_W / iw); int iy = (int) Math.floor(v * GRID_H / ih);
                    if (ix < 0) ix = 0; if (ix >= GRID_W) ix = GRID_W - 1; if (iy < 0) iy = 0; if (iy >= GRID_H) iy = GRID_H - 1;
                    int cell = iy * GRID_W + ix;
                    pIx[i] = ix; pIy[i] = iy; pZ[i] = (float) zc; pProj[i] = true; projCnt[i]++;
                    if (zc < zmin[cell]) zmin[cell] = (float) zc;
                }
                // visibility: min z in 3x3 neighbourhood, tolerance rel 12% + abs 2% of bbox diag
                for (int i = 0; i < N; i++) {
                    if (!pProj[i]) continue;
                    int ix = pIx[i], iy = pIy[i];
                    float mn = zmin[iy * GRID_W + ix];
                    int x0 = Math.max(0, ix - 1), x1 = Math.min(GRID_W - 1, ix + 1), y0 = Math.max(0, iy - 1), y1 = Math.min(GRID_H - 1, iy + 1);
                    for (int yy = y0; yy <= y1; yy++) for (int xx = x0; xx <= x1; xx++) { float zz = zmin[yy * GRID_W + xx]; if (zz < mn) mn = zz; }
                    if ((double) pZ[i] > (double) mn * 1.12 + absTol) continue;
                    visCnt[i]++;
                    int cell = iy * GRID_W + ix;
                    int c = segIds[cell]; float cf = segConf[cell];
                    if (c == bgClass) { bgCnt[i]++; continue; }
                    if (c < 0 || c >= target) continue;
                    // v29 scene prior: suppressed classes never vote; unknown reason suppressed_by_scene.
                    if (bedroomPrior && sceneSuppressedMask[c]) { suppressedHits[i]++; sceneSuppressedPixels++; continue; }
                    if (cf < (float) minConf) continue;
                    if (gateEnabled && classMasks != null) {
                        boolean[] gm = classMasks.get(c);
                        if (gm == null || !gm[cell]) { gateRejected[i]++; gatePixelsRejected++; continue; }
                    }
                    votes[i][c] += cf;
                    support[i]++;
                    if (vi < 64) frMask[i] |= (1L << vi);
                }
            }

            // argmax / unknown decisions
            int[] top = new int[N]; double[] share = new double[N];
            boolean[] known = new boolean[N];
            int[] reason = new int[N]; // 0 known, 1 no_projection, 2 occluded, 3 bg_or_lowconf, 4 insufficient_votes, 5 low_consistency, 6 rejected_by_detection, 7 suppressed_by_scene
            int knownN = 0;
            for (int i = 0; i < N; i++) {
                double tot = 0; int b = 0; double bw = -1;
                for (int c = 0; c < target; c++) { double v = votes[i][c]; tot += v; if (v > bw) { bw = v; b = c; } }
                top[i] = b; share[i] = tot > 1e-9 ? bw / tot : 0;
                if (support[i] >= minVotes && share[i] >= minShare && b < target) { known[i] = true; knownN++; reason[i] = 0; }
                else if (projCnt[i] == 0) reason[i] = 1;
                else if (visCnt[i] == 0) reason[i] = 2;
                else if (support[i] == 0) reason[i] = suppressedHits[i] > 0 ? 7 : (gateRejected[i] > 0 ? 6 : 3);
                else if (support[i] < minVotes) reason[i] = 4;
                else reason[i] = 5;
            }

            // same-class 26-neighbour voxel clustering (thing classes only for objects)
            double ot = Math.max(0.06, 0.015 * diag[0]);
            int[] uf = new int[N]; for (int i = 0; i < N; i++) uf[i] = i;
            HashMap<Long, ArrayList<Integer>> cells = new HashMap<>();
            for (int i = 0; i < N; i++) {
                if (!known[i]) continue;
                int gx = (int) Math.floor(pts.x[i] / ot), gy = (int) Math.floor(pts.y[i] / ot), gz = (int) Math.floor(pts.z[i] / ot);
                long key = cellKey(gx, gy, gz);
                ArrayList<Integer> l = cells.get(key); if (l == null) { l = new ArrayList<>(); cells.put(key, l); }
                l.add(i);
            }
            for (int i = 0; i < N; i++) {
                if (!known[i]) continue;
                int gx = (int) Math.floor(pts.x[i] / ot), gy = (int) Math.floor(pts.y[i] / ot), gz = (int) Math.floor(pts.z[i] / ot);
                for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++) {
                    ArrayList<Integer> l = cells.get(cellKey(gx + dx, gy + dy, gz + dz)); if (l == null) continue;
                    for (int jj = 0; jj < l.size(); jj++) { int j = l.get(jj); if (j > i && known[j] && top[j] == top[i]) union(uf, i, j); }
                }
            }
            HashMap<Integer, ArrayList<Integer>> comps = new HashMap<>();
            for (int i = 0; i < N; i++) {
                if (!known[i]) continue;
                int r = find(uf, i); ArrayList<Integer> l = comps.get(r); if (l == null) { l = new ArrayList<>(); comps.put(r, l); }
                l.add(i);
            }
            HashSet<Integer> stuff = new HashSet<>();
            if (MODEL_WAREHOUSE.equals(ms.key)) { stuff.add(0); stuff.add(1); stuff.add(2); }
            class Obj {
                int cls; ArrayList<Integer> idx; double[] centroid; double[] bmin; double[] bmax;
                double conf; double supportMean; long mask; int n;
            }
            List<Obj> objs = new ArrayList<>();
            int objRejectedSmall = 0, objRejectedSupport = 0;
            for (ArrayList<Integer> l : comps.values()) {
                if (l.size() < minObjPoints) { objRejectedSmall++; continue; }
                int c = top[l.get(0)]; if (stuff.contains(c)) continue;
                Obj o = new Obj(); o.cls = c; o.idx = l; o.n = l.size();
                double sx = 0, sy = 0, sz = 0, cs = 0, ss = 0; double mnx = 1e30, mny = 1e30, mnz = 1e30, mxx = -1e30, mxy = -1e30, mxz = -1e30; long mask = 0;
                for (int p : l) {
                    sx += pts.x[p]; sy += pts.y[p]; sz += pts.z[p];
                    mnx = Math.min(mnx, pts.x[p]); mny = Math.min(mny, pts.y[p]); mnz = Math.min(mnz, pts.z[p]);
                    mxx = Math.max(mxx, pts.x[p]); mxy = Math.max(mxy, pts.y[p]); mxz = Math.max(mxz, pts.z[p]);
                    cs += share[p]; ss += support[p]; mask |= frMask[p];
                }
                o.centroid = new double[]{sx / o.n, sy / o.n, sz / o.n}; o.bmin = new double[]{mnx, mny, mnz}; o.bmax = new double[]{mxx, mxy, mxz};
                o.conf = cs / o.n; o.supportMean = ss / o.n; o.mask = mask;
                if (isHome && o.supportMean < minObjMeanSupport) { objRejectedSupport++; continue; }
                objs.add(o);
            }
            Collections.sort(objs, new Comparator<Obj>() { @Override public int compare(Obj a, Obj b) {
                // v29 bedroom: bed first, chair second, then by n_points (stable); other scenes pure n_points.
                if (bedroomPrior) {
                    int ra = bedroomObjectRank(a.cls), rb = bedroomObjectRank(b.cls);
                    if (ra != rb) return Integer.compare(ra, rb);
                }
                return Integer.compare(b.n, a.n);
            } });
            int objCap = Math.min(objs.size(), 300);
            int[] objOfPt = new int[N];
            JSONArray objArr = new JSONArray();
            int[] classObjCount = new int[C];
            for (int oi = 0; oi < objCap; oi++) {
                Obj o = objs.get(oi);
                String en = "class" + o.cls, zh = en, color = "#8899AA";
                JSONObject lab = ms.labels.optJSONObject(o.cls);
                if (lab != null) { en = lab.optString("en", en); zh = lab.optString("zh", zh); color = lab.optString("color", color); }
                String safe = en.replaceAll("[^A-Za-z0-9]+", "_");
                JSONObject jo = new JSONObject();
                jo.put("instance_id", "sem_" + safe + "_" + String.format(Locale.US, "%03d", oi + 1));
                jo.put("object_index", oi + 1);
                jo.put("class_id", o.cls); jo.put("class_en", en); jo.put("class_zh", zh); jo.put("color", color);
                jo.put("kind", "thing"); jo.put("n_points", o.n);
                jo.put("centroid", new JSONArray().put(round(o.centroid[0], 4)).put(round(o.centroid[1], 4)).put(round(o.centroid[2], 4)));
                jo.put("bbox_min", new JSONArray().put(round(o.bmin[0], 4)).put(round(o.bmin[1], 4)).put(round(o.bmin[2], 4)));
                jo.put("bbox_max", new JSONArray().put(round(o.bmax[0], 4)).put(round(o.bmax[1], 4)).put(round(o.bmax[2], 4)));
                jo.put("confidence", round(o.conf, 4)); jo.put("support_views", round(o.supportMean, 2)); jo.put("votes", o.n);
                JSONArray sv = new JSONArray(); JSONArray sf = new JSONArray();
                for (int v = 0; v < chosen.size() && sv.length() < 12; v++) if ((o.mask & (1L << v)) != 0) { sv.put(v); sf.put(frameIdsUsed[v]); }
                jo.put("source_views", sv); jo.put("source_frame_ids", sf);
                objArr.put(jo);
                classObjCount[o.cls]++;
                for (int p : o.idx) objOfPt[p] = oi + 1;
            }
            boolean objTruncated = objs.size() > objCap;
            int objPtsUsed = 0;
            for (int oi = 0; oi < objCap; oi++) objPtsUsed += objs.get(oi).n;

            // classes stats
            int[] cc = new int[C]; double[] csupp = new double[C];
            for (int i = 0; i < N; i++) if (known[i] && top[i] >= 0 && top[i] < C) { cc[top[i]]++; csupp[top[i]] += support[i]; }
            JSONArray classesArr = new JSONArray();
            // NOTE: `classes` stays in class-id order because SemanticMapView.classColors[] and
            // several consumers index it by class id.  The bedroom priority display order is
            // exported separately as `class_order` + `classes_display` (UI legend/technical use it).
            int[] classSceneOrder = new int[C]; Arrays.fill(classSceneOrder, -1);
            for (int ci = 0; ci < sceneClassOrder.length; ci++) { int cid = sceneClassOrder[ci]; if (cid >= 0 && cid < C) classSceneOrder[cid] = ci; }
            for (int c = 0; c < C; c++) {
                JSONObject lab = ms.labels.optJSONObject(c); if (lab == null) lab = new JSONObject();
                JSONObject co = new JSONObject();
                co.put("id", c); co.put("en", lab.optString("en", "class" + c)); co.put("zh", lab.optString("zh", "类别" + c));
                co.put("color", lab.optString("color", "#8899AA"));
                co.put("kind", c == bgClass ? "background" : (stuff.contains(c) ? "stuff" : "thing"));
                co.put("count", cc[c]); co.put("pct", round(100.0 * cc[c] / Math.max(1, N), 2));
                co.put("support_mean", cc[c] > 0 ? round(csupp[c] / cc[c], 2) : 0);
                co.put("obj_count", classObjCount[c]);
                if (bedroomPrior) {
                    co.put("scene_order", classSceneOrder[c]);
                    if (c < target && sceneSuppressedMask[c]) {
                        co.put("suppressed_by_scene", true); co.put("hidden", true);
                        co.put("note", "卧室场景先验抑制类（不参与投票；全屋模式才可标注）");
                    }
                }
                if (c == bgClass) co.put("note", "background = 未标注/墙地/其他（不是空，不可当可通行）");
                classesArr.put(co);
            }
            JSONArray classOrder = toJsonIntArray(sceneClassOrder);
            JSONArray classesDisplay = new JSONArray();
            for (int ci = 0; ci < sceneClassOrder.length; ci++) {
                JSONObject co = classesArr.optJSONObject(sceneClassOrder[ci]);
                if (co != null) classesDisplay.put(co);
            }

            // unknown reasons
            int[] rc = new int[8]; for (int i = 0; i < N; i++) if (!known[i]) rc[Math.max(0, Math.min(7, reason[i]))]++;
            JSONObject reasons = new JSONObject();
            reasons.put("no_projection", rc[1]); reasons.put("occluded_or_zbuffer", rc[2]); reasons.put("background_or_low_conf", rc[3]);
            reasons.put("insufficient_votes", rc[4]); reasons.put("low_consistency", rc[5]);
            reasons.put("rejected_by_detection", rc[6]);
            reasons.put("suppressed_by_scene", rc[7]);

            // binary vertices (big-endian): x,y,z f32; class u8; conf u8; support u8; flags u8; object_plus1 u16; support_mask u64
            File binFile = new File(wd, WorldStore.SEMANTIC_VERTICES_BIN);
            File binTmp = new File(wd, WorldStore.SEMANTIC_VERTICES_BIN + ".tmp");
            try (DataOutputStream dos = new DataOutputStream(new BufferedOutputStream(new FileOutputStream(binTmp)))) {
                dos.writeBytes("XSEM"); dos.writeShort(1); dos.writeShort(0); dos.writeInt(N); dos.writeShort(26); dos.writeShort(0);
                for (int i = 0; i < N; i++) {
                    dos.writeFloat((float) pts.x[i]); dos.writeFloat((float) pts.y[i]); dos.writeFloat((float) pts.z[i]);
                    int flags = known[i] ? (objOfPt[i] > 0 ? 2 : 1) : 0;
                    dos.writeByte(known[i] ? top[i] : 255);
                    dos.writeByte(known[i] ? (int) Math.round(share[i] * 255.0) : 0);
                    dos.writeByte(known[i] ? Math.min(255, support[i]) : 0);
                    dos.writeByte(flags);
                    dos.writeShort(objOfPt[i] > 0 ? objOfPt[i] : 0);
                    dos.writeLong(frMask[i]);
                }
                dos.flush();
            }
            if (binFile.exists()) binFile.delete();
            if (!binTmp.renameTo(binFile)) { binTmp.delete(); R.error = "写入 semantic_vertices.bin 失败"; return R; }

            // semantic_map.json
            long now = System.currentTimeMillis();
            JSONObject sm = new JSONObject();
            sm.put("schema", SCHEMA); sm.put("version", VERSION); sm.put("world_id", worldId); sm.put("map_id", mapId);
            sm.put("generated_ms", now); sm.put("generated_iso", isoUtc(now)); sm.put("duration_ms", System.currentTimeMillis() - tAll);
            sm.put("kind", "3d_semantic_map_multiview_lift");
            JSONObject model = new JSONObject();
            model.put("id", ms.id); model.put("key", ms.key); model.put("name", ms.name); model.put("domain", ms.domain); model.put("quality", ms.quality);
            model.put("source", ms.source); model.put("bytes", ms.bytes); model.put("sha256", ms.sha256);
            model.put("classes", ms.classes); model.put("target_classes", ms.targetClasses); model.put("background_class", ms.backgroundClass);
            if (!Double.isNaN(ms.miouTarget24)) model.put("miou_target24", ms.miouTarget24);
            if (!Double.isNaN(ms.miouAll25)) model.put("miou_all25", ms.miouAll25);
            if (!Double.isNaN(ms.miouTarget)) model.put("miou_target", ms.miouTarget);
            if (!Double.isNaN(ms.pixelAcc)) model.put("pixel_accuracy", ms.pixelAcc);
            model.put("miou_note", MODEL_WAREHOUSE.equals(ms.key) ? "host held-out Isaac synthetic warehouse mIoU 0.9372 / pixel acc 97.86% — 仅合成域，不是真实仓库/3D精度" : "host 2D test mIoU_target24 0.1623（实验/中低）；仅 2D COCO val2017 家庭图；不是 3D 语义精度");
            model.put("input_grid", new JSONArray().put(GRID_W).put(GRID_H)); model.put("input_resolution", "320x240 RGB, ImageNet norm");
            sm.put("model", model);
            // v29 scene / bedroom prior (home24 only; warehouse7 receives applied=false).
            sm.put("scene_mode", sceneMode); sm.put("scene_applicable", isHome);
            sm.put("scene_label", isHome ? sceneLabel(sceneMode) : "不适用（仓库模型）");
            JSONObject prior = buildBedroomPrior(ms, isHome, sceneMode, bedroomPrior, gateScoreByClass, gatePxByClass, gateFracByClass, target, gateSuppressedDets);
            sm.put("bedroom_prior", prior);
            R.bedroomPrior = prior;
            // v27: 2D inference backend actually used (requested vs actual, per-frame counts, fallback)
            JSONObject ib = buildInferenceBackend(requested, backendCounts, backendFallbackReason);
            sm.put("inference_backend", ib);
            R.inferenceBackend = ib;
            R.backendActual = ib.optString("actual", "");
            R.backendNote = ib.optString("note", "");
            // v28 home24 detection gate summary (also for warehouse with enabled=false/applicable=false)
            JSONObject gate = new JSONObject();
            gate.put("applicable", isHome);
            gate.put("enabled", gateEnabled);
            gate.put("model", GATE_MODEL);
            gate.put("min_score", gateMinScore);
            gate.put("expand_px", gateExpandPx);
            gate.put("expand_frac", gateExpandFrac);
            gate.put("scene_mode", sceneMode);
            gate.put("min_score_by_class", prior.optJSONObject("gate_min_score_by_class"));
            gate.put("expand_by_class", prior.optJSONObject("gate_expand_by_class"));
            gate.put("suppressed_detections_ignored", gateSuppressedDets);
            gate.put("suppressed_pixels_2d", sceneSuppressedPixels);
            gate.put("suppressed_by_scene_votes", rc[7]);
            gate.put("bedroom_prior_applied", bedroomPrior);
            gate.put("frames", gateFrames);
            gate.put("raw_detections_total", gateRawDetTotal);
            gate.put("detections_total", gateDetTotal);
            gate.put("frames_with_zero_det", gateZeroDetFrames);
            gate.put("frame_failures", gateFrameFailures);
            gate.put("pixels_rejected", gatePixelsRejected);
            JSONArray seenCls = new JSONArray();
            JSONArray seenNames = new JSONArray();
            ArrayList<Integer> seenSorted = new ArrayList<>(gateClassesSeen);
            Collections.sort(seenSorted);
            for (int c : seenSorted) {
                seenCls.put(c);
                JSONObject lab = ms.labels.optJSONObject(c);
                seenNames.put(lab == null ? ("class" + c) : lab.optString("en", "class" + c));
            }
            gate.put("classes_seen", seenCls);
            gate.put("classes_seen_names", seenNames);
            gate.put("det_ms", round(gateDetMsSum, 1));
            gate.put("fallback", gateFallback);
            gate.put("reason", gateReason);
            gate.put("note", isHome
                    ? (gateFallback
                        ? "家居检测门控不可用：本轮回退原 ungated 多视投票（严格阈值 minVotes/minConf/minShare 仍生效" + (bedroomPrior ? "；卧室场景抑制类仍不计票（suppressed_by_scene）" : "") + "）；仍为实验/中低质量、3D 无 GT；YOLO=COCO 家庭 24 类、非实例分割/非安全。"
                        : (bedroomPrior
                            ? "卧室场景门控：床检测 score≥0.20/框外扩8%，椅子≥0.25/6%，其余允许类≥0.30/4px+4%；2D 分割像素仅在同一关键帧存在同类别 YOLOv8n 检测且落在该类别检测框内才计票；无检测/框外→rejected_by_detection；卧室抑制类（couch/toilet/microwave/oven/toaster/sink/refrigerator）不计票→suppressed_by_scene（not_in_bedroom_prior）。先验不新增类别：无 wardrobe/nightstand/lamp/pillow/blanket/curtain/mirror/desk；可能漏检真实物体（宁缺勿滥）；YOLO 为 COCO 域 24 类、可能误检；不是实例分割；3D 无 GT；非导航/安全。warehouse7 不做检测门控。"
                            : "家居模式：2D 分割像素仅在同一关键帧存在同类别 YOLOv8n 检测（score≥" + gateMinScore + "）且落在该类别检测框（320x240 网格外扩 " + gateExpandPx + "px+" + gateExpandFrac + "×框尺寸）内才计票；其余不计票/计入 rejected_by_detection。可能漏检真实物体（宁缺勿滥）；YOLO 为 COCO 域 24 类、可能误检；不是实例分割；3D 无 GT；非导航/安全。warehouse7 不做检测门控。"))
                    : "仅 home24 启用检测门控；warehouse7（合成域）保持原 ungated 多视投票。");
            sm.put("detection_gate", gate);
            R.detectionGate = gate;
            R.gateRejectedVotes = gatePixelsRejected;
            JSONObject ev = new JSONObject();
            ev.put("keyframes_total", kfs.length()); ev.put("keyframes_used", chosen.size()); ev.put("views", chosen.size());
            ev.put("frame_ids", toJsonIntArray(frameIdsUsed)); ev.put("points_source", pts.source);
            ev.put("candidates", N); ev.put("model_input_has_chroma", pts.source.startsWith("dense") || pts.source.startsWith("sparse"));
            ev.put("two_d", new JSONObject().put("frames", twoDCount).put("mean_total_ms", twoDCount > 0 ? round(twoDMsSum / twoDCount, 1) : 0).put("mean_conf", twoDCount > 0 ? round(twoDConfSum / twoDCount, 4) : 0));
            ev.put("model_asset_meta_miou", modelAssetMeta != null && modelAssetMeta.has("miou_target24") ? modelAssetMeta.optDouble("miou_target24") : JSONObject.NULL);
            ev.put("host_reference", "docs/v25/semantic/host/reference_map.json (Python mirror on Isaac test bundle; NOT Android output)");
            sm.put("evidence", ev);
            JSONObject params = new JSONObject();
            params.put("max_keyframes", maxKf); params.put("min_votes", minVotes); params.put("min_conf_per_view", minConf); params.put("min_vote_share", minShare);
            params.put("strict_home24", isHome); params.put("strict_home24_profile", "v29: minVotes3/minConf0.40/minShare0.60/minObjectPoints60/objectMeanSupport>=2");
            params.put("scene_mode", sceneMode); params.put("scene_applicable", isHome);
            params.put("bedroom_prior_applied", bedroomPrior);
            params.put("bedroom_prior_unknown_reason", "suppressed_by_scene");
            params.put("bedroom_allowed_classes", prior.optJSONArray("allowed_classes"));
            params.put("bedroom_suppressed_classes", prior.optJSONArray("suppressed_classes"));
            params.put("gate_min_score_by_class", prior.optJSONObject("gate_min_score_by_class"));
            params.put("gate_expand_by_class", prior.optJSONObject("gate_expand_by_class"));
            params.put("gate_bed_min_score", 0.20); params.put("gate_bed_expand", "4px+8%");
            params.put("gate_chair_min_score", 0.25); params.put("gate_chair_expand", "4px+6%");
            params.put("gate_suppressed_detections_ignored", gateSuppressedDets);
            params.put("object_order", bedroomPrior ? "bedroom: bed first, chair second, then n_points desc" : "n_points desc");
            params.put("gate_min_score", gateMinScore); params.put("gate_expand_px", gateExpandPx); params.put("gate_expand_frac", gateExpandFrac);
            params.put("detection_gate_enabled", gateEnabled); params.put("detection_gate_fallback", gateFallback);
            params.put("z_buffer_grid", new JSONArray().put(GRID_W).put(GRID_H)); params.put("z_buffer_3x3", true);
            params.put("z_visibility_rel_tol", 0.12); params.put("z_visibility_abs_tol", round(absTol, 5)); params.put("bbox_diag", round(diag[0], 4));
            params.put("cluster_voxel", round(ot, 5)); params.put("cluster_26_neighbour", true); params.put("min_object_points", minObjPoints);
            params.put("min_object_mean_support", minObjMeanSupport);
            params.put("thing_only_objects", true); params.put("stuff_class_ids", toJsonIntArray(new int[]{0, 1, 2}));
            params.put("vote_weight", "per-view max class probability (conf>=min_conf_per_view); background ignored");
            params.put("unknown_is_free_space", false); params.put("nav_safety_input", false);
            sm.put("params", params);
            JSONObject of = new JSONObject();
            of.put("min_points", minObjPoints); of.put("min_mean_support", minObjMeanSupport);
            of.put("rejected_small_components", objRejectedSmall); of.put("rejected_low_support_components", objRejectedSupport);
            of.put("note", "v29 home24 strict: <min_points or mean support<2 components are not emitted as objects; bedroom mode keeps the same object rule (min 60 pts / mean support>=2); warehouse7 keeps v25 defaults");
            sm.put("object_filtering", of);
            JSONObject cov = new JSONObject();
            cov.put("candidates", N); cov.put("known", knownN); cov.put("known_pct", round(100.0 * knownN / Math.max(1, N), 2));
            cov.put("unknown", N - knownN); cov.put("unknown_pct", round(100.0 * (N - knownN) / Math.max(1, N), 2));
            cov.put("unknown_reasons", reasons); cov.put("object_points", objPtsUsed);
            sm.put("coverage", cov);
            // classes = class-id order (SemanticMapView color indexing); class_order/classes_display =
            // v29 display order (bedroom priority: bed, chair, book, laptop, tv, potted plant, clock,
            // vase, teddy bear, cup, bottle, bowl, cell phone, remote, keyboard, mouse, dining table,
            // then suppressed 7 with count 0/hidden, then background).
            sm.put("classes", classesArr);
            sm.put("class_order", classOrder); sm.put("classes_display", classesDisplay);
            sm.put("objects", objArr);
            sm.put("objects_truncated", objTruncated);
            sm.put("vertices_file", WorldStore.SEMANTIC_VERTICES_BIN);
            JSONObject vf = new JSONObject();
            vf.put("file", WorldStore.SEMANTIC_VERTICES_BIN); vf.put("magic", "XSEM"); vf.put("version", 1); vf.put("count", N); vf.put("record_bytes", 26);
            vf.put("endian", "big"); vf.put("record", "f32 x,y,z; u8 class(255=unknown); u8 conf=round(share*255); u8 support; u8 flags(0 unknown,1 known non-object,2 object); u16 object_index_plus1; u64 support_view_mask(bit vi)");
            sm.put("vertices", vf);
            JSONArray nc = new JSONArray();
            nc.put("不是 2D 分割图：每个 3D 点经过多视投影 + 320x240 z-buffer 可见性 + 概率加权投票/支持帧；3D 对象=同类连通体");
            nc.put("home24 的 2D mIoU_target24=0.1623 是 COCO val2017 家庭图上的实验/中低质量；本 3D 语义层没有任何 3D GT 精度评估，不能当精度指标");
            nc.put("warehouse7 仅 Isaac 合成域（host mIoU0.9372/acc97.86% 仅合成域）；不是真实仓库泛化");
            nc.put("background / unknown 不是空/可通行；unknown 不参与导航；本层不是导航/安全/障碍判定依据");
            nc.put("不是实时语义 SLAM；只在保存地图上离线多视提升；arm64真机/API29/真实家庭多视未验证");
            nc.put("不是完整实例分割；对象是同类 3D 体素连通聚类（可能过/欠分割），无人工标注校正");
            nc.put("GPU/后端声明：actual=nnapi 仅表示 ONNX Runtime + NNAPI EP 会话创建并推理成功；NNAPI 可能由厂商驱动调度到 GPU/NPU/CPU，并不保证一定使用 GPU；真机加速比未测。回退见 inference_backend。");
            nc.put("v28 家居检测门控：2D 分割像素只在同帧同类 YOLOv8n 检测（score≥0.30）框内才计票；无同类检测/框外像素不计票（rejected_by_detection），会漏检真实物体（宁缺勿滥）；YOLOv8n 为 COCO val2017 家庭 24 类 allowlist 的 AGPL-3.0 权重、非新采集家庭数据、可能误检；不是实例分割/跟踪；检测不可用时自动回退 ungated 多视投票（fallback=true），不阻断生成。");
            nc.put("v28 家居严格阈值：minVotes3 / minConf0.40 / minShare0.60；对象≥60 点且平均支持帧≥2（home24）；提高阈值减少误检但增加漏检；warehouse7 保持原阈值且不做检测门控。3D 语义层仍无 3D GT 精度评估。");
            nc.put("v29 卧室场景先验（默认，仅 home24）：只允许 17 类（bed/chair/book/laptop/tv/potted plant/clock/vase/teddy bear/cup/bottle/bowl/cell phone/remote/keyboard/mouse/dining table），抑制 7 类（couch/toilet/microwave/oven/toaster/sink/refrigerator）；抑制类像素不计票→unknown suppressed_by_scene（即 not_in_bedroom_prior）；全屋模式恢复 24 类全部允许。卧室门控阈值：床 score≥0.20/框外扩8%，椅子≥0.25/6%，其余允许类≥0.30/4px+4%；仍要求同类 YOLOv8n 检测；没检出→不标。");
            nc.put("v29 卧室先验不新增类别：home24 仅有 COCO 24 类，没有 wardrobe(衣柜)/nightstand(床头柜)/lamp(台灯)/pillow(枕头)/blanket(被子)/curtain(窗帘)/mirror(镜子)/desk 专类；dining table 仅近似书桌。卧室可识别仅 bed/chair/book/laptop/tv/potted plant/clock/vase/teddy bear/bottle/cup/bowl/cell phone/remote/keyboard/mouse（dining table 近似）；YOLO 没检出/小物体/遮挡会漏；真实卧室精度/召回未测；3D 无 GT；非导航/安全。warehouse7 不套卧室先验。");
            sm.put("not_claimed", nc);
            sm.put("note", "v29 3D semantic map (multi-view lift + home24 YOLOv8n detection gate + strict thresholds + bedroom scene prior default; 'all' = all 24 home classes). Bedroom prior suppresses 7 classes and sets per-class gate thresholds; it does NOT add missing classes (no wardrobe/nightstand/lamp/pillow/blanket/curtain/mirror/desk). Separate from legacy `semantics` (2D object counts). Not for navigation safety.");
            File smFile = WorldStore.semanticMapFile(app, worldId);
            MonoMapStore.writeJsonAtomic(smFile, sm);
            WorldStore.refreshSemanticLayer(app, worldId);
            R.ok = true; R.known = knownN; R.unknown = N - knownN; R.objects = objArr.length(); R.durationMs = System.currentTimeMillis() - tAll;
            R.sceneSuppressedVotes = rc[7];
            R.jsonPath = smFile.getAbsolutePath(); R.binPath = binFile.getAbsolutePath(); R.semanticMap = sm;
            Log.i(TAG, "SEMANTIC_BACKEND map=" + mapId + " model=" + ms.key + " requested=" + InferenceBackend.key(requested) +
                    " actual=" + R.backendActual + " counts=" + backendCounts + " fallback=" + !backendFallbackReason.isEmpty() +
                    " note=" + R.backendNote);
            Log.i(TAG, "SEMANTIC_SCENE map=" + mapId + " model=" + ms.key + " scene=" + sceneMode + " applied=" + bedroomPrior +
                    " allowed=" + prior.optJSONArray("allowed_classes").length() + " suppressed=" + prior.optJSONArray("suppressed_classes").length() +
                    " suppressed_detections=" + gateSuppressedDets + " suppressed_votes=" + rc[7] +
                    " gate_bed=0.20/8% gate_chair=0.25/6% gate_default=0.30/4px+4%");
            AppLog.event("SEMANTIC_SCENE", "map=" + mapId + " scene=" + sceneMode + " applied=" + bedroomPrior +
                    " allowed=" + prior.optJSONArray("allowed_classes").length() + " suppressed=" + prior.optJSONArray("suppressed_classes").length() +
                    " suppressed_detections=" + gateSuppressedDets + " suppressed_votes=" + rc[7]);
            Log.i(TAG, "SEMANTIC_GATE map=" + mapId + " model=" + ms.key + " applicable=" + isHome + " enabled=" + gateEnabled +
                    " frames=" + gateFrames + " detections=" + gateDetTotal + " raw_detections=" + gateRawDetTotal +
                    " zero_det_frames=" + gateZeroDetFrames + " pixels_rejected=" + gatePixelsRejected + " det_ms=" + round(gateDetMsSum, 1) +
                    " fallback=" + gateFallback + " reason=" + gateReason + " unknown_rejected_by_detection=" + rc[6] +
                    " scene=" + sceneMode + " bedroom_prior=" + bedroomPrior + " unknown_suppressed_by_scene=" + rc[7] +
                    " suppressed_detections=" + gateSuppressedDets +
                    " strict=" + (isHome ? "minVotes3/minConf0.40/minShare0.60/minObj60/support2" : "warehouse_unchanged"));
            AppLog.event("SEMANTIC_GATE", "map=" + mapId + " model=" + ms.key + " enabled=" + gateEnabled + " frames=" + gateFrames +
                    " detections=" + gateDetTotal + " pixels_rejected=" + gatePixelsRejected + " det_ms=" + round(gateDetMsSum, 1) +
                    " fallback=" + gateFallback + " reason=" + gateReason + " unknown_rejected_by_detection=" + rc[6] +
                    " scene=" + sceneMode + " unknown_suppressed_by_scene=" + rc[7]);
            AppLog.event("SEMANTIC_BACKEND", "map=" + mapId + " model=" + ms.key + " requested=" + InferenceBackend.key(requested) +
                    " actual=" + R.backendActual + " counts=" + backendCounts + " fallback=" + !backendFallbackReason.isEmpty());
            Log.i(TAG, "SEMANTIC_MAP_OK world=" + worldId + " map=" + mapId + " model=" + ms.key + " scene=" + sceneMode + " candidates=" + N + " known=" + knownN +
                    " unknown=" + (N - knownN) + " objects=" + objArr.length() + " views=" + chosen.size() + " ms=" + R.durationMs +
                    " backend=" + InferenceBackend.key(requested) + "/" + R.backendActual);
            AppLog.event("SEMANTIC", "done world=" + worldId + " map=" + mapId + " model=" + ms.key + " scene=" + sceneMode + " candidates=" + N + " known=" + knownN + " objects=" + objArr.length() + " ms=" + R.durationMs + " backend=" + InferenceBackend.key(requested) + "/" + R.backendActual);
            if (cb != null) cb.onProgress("完成：3D 语义地图已保存", chosen.size(), chosen.size());
            return R;
        } catch (Throwable t) {
            Log.e(TAG, "generate failed", t);
            R.ok = false; R.error = "语义地图生成失败：" + t; R.durationMs = System.currentTimeMillis() - tAll;
            return R;
        }
    }

    private static JSONArray toJsonIntArray(int[] a) {
        JSONArray ja = new JSONArray(); for (int v : a) ja.put(v); return ja;
    }

    /** v29: build bedroom_prior metadata (scene allow/suppress lists, per-class gate thresholds, 24-class limits). */
    private static JSONObject buildBedroomPrior(ModelSpec ms, boolean isHome, String sceneMode, boolean bedroomPrior,
                                                double[] gateScoreByClass, int[] gatePxByClass, double[] gateFracByClass,
                                                int target, int gateSuppressedDets) throws Exception {
        JSONObject p = new JSONObject();
        p.put("applied", bedroomPrior);
        p.put("scene_mode", isHome ? sceneMode : "warehouse7_ungated");
        p.put("scene_label", isHome ? sceneLabel(sceneMode) : "不适用（仓库模型）");
        p.put("home24_only", true);
        JSONArray allowedIds = new JSONArray(), allowedNames = new JSONArray();
        JSONArray suppressedIds = new JSONArray(), suppressedNames = new JSONArray();
        JSONArray recognizable = new JSONArray();
        int[] allowed = bedroomPrior ? BEDROOM_ALLOWED_CLASSES : (isHome ? rangeInts(target) : new int[0]);
        int[] suppressed = bedroomPrior ? BEDROOM_SUPPRESSED_CLASSES : new int[0];
        for (int c : allowed) {
            if (c < 0 || c >= target) continue;
            allowedIds.put(c);
            JSONObject lab = ms.labels.optJSONObject(c);
            String en = lab == null ? ("class" + c) : lab.optString("en", "class" + c);
            allowedNames.put(en); recognizable.put(en);
        }
        for (int c : suppressed) {
            if (c < 0 || c >= target) continue;
            suppressedIds.put(c);
            JSONObject lab = ms.labels.optJSONObject(c);
            suppressedNames.put(lab == null ? ("class" + c) : lab.optString("en", "class" + c));
        }
        p.put("allowed_classes", allowedIds); p.put("allowed_names", allowedNames);
        p.put("suppressed_classes", suppressedIds); p.put("suppressed_names", suppressedNames);
        JSONObject gs = new JSONObject(), ge = new JSONObject();
        if (isHome) {
            for (int c = 0; c < target; c++) {
                if (bedroomPrior && containsInt(BEDROOM_SUPPRESSED_CLASSES, c)) continue;
                JSONObject lab = ms.labels.optJSONObject(c);
                String en = lab == null ? ("class" + c) : lab.optString("en", "class" + c);
                gs.put(en, gateScoreByClass[c]);
                ge.put(en, gatePxByClass[c] + "px+" + Math.round(gateFracByClass[c] * 100.0) + "%");
            }
        }
        p.put("gate_min_score_by_class", gs);
        p.put("gate_expand_by_class", ge);
        p.put("gate_default_min_score", GATE_MIN_SCORE);
        p.put("gate_bed_min_score", 0.20); p.put("gate_bed_expand", "4px+8%");
        p.put("gate_chair_min_score", 0.25); p.put("gate_chair_expand", "4px+6%");
        p.put("gate_other_allowed_min_score", 0.30); p.put("gate_other_allowed_expand", "4px+4%");
        p.put("suppressed_detections_ignored", gateSuppressedDets);
        p.put("unknown_reason", "suppressed_by_scene");
        p.put("unknown_reason_alias", "not_in_bedroom_prior");
        JSONArray missing = new JSONArray();
        for (String s : BEDROOM_MISSING_CLASSES) missing.put(s);
        p.put("missing_from_home24", missing);
        p.put("recognizable_only", recognizable);
        p.put("note", !isHome
                ? "warehouse7（7 类 UNet，仅 Isaac 合成域）不套卧室先验、不套 YOLOv8n 家居检测门控；阈值/对象规则沿用 v25。"
                : (bedroomPrior
                    ? "卧室场景先验：只允许 17 类并抑制 7 类（couch/toilet/microwave/oven/toaster/sink/refrigerator）；床检测 score≥0.20、框外扩8%；椅子≥0.25、6%；其余允许类≥0.30、4px+4%；抑制类像素不计票（unknown=suppressed_by_scene，即 not_in_bedroom_prior）。先验不新增类别：home24 无 wardrobe/nightstand/lamp/pillow/blanket/curtain/mirror/desk 专类（dining table 仅近似书桌）；只可识别 bed/chair/book/laptop/tv/potted plant/clock/vase/teddy bear/cup/bottle/bowl/cell phone/remote/keyboard/mouse/dining table。YOLO 没检出→不标；小/遮挡物体可能漏；真实卧室精度/召回未测；3D 无 GT；非导航/安全。"
                    : "全部家居：home24 24 类全部允许、无场景抑制；检测门控沿用 score≥0.30、4px+4%；仍会误检/漏检，真实家居未测、3D 无 GT、非导航/安全。"));
        return p;
    }

    private static int[] rangeInts(int n) { int[] a = new int[n]; for (int i = 0; i < n; i++) a[i] = i; return a; }
    private static boolean containsInt(int[] a, int v) { for (int x : a) if (x == v) return true; return false; }

    /** v27: human note for requested/actual backend; keeps NNAPI scope honest. */
    private static String backendNote(int requested, String actual, String reason) {
        String r = reason == null ? "" : reason;
        if (r.length() > 500) r = r.substring(0, 500) + "…";
        boolean fallback = actual.contains("fallback");
        if (requested == InferenceBackend.NNAPI) {
            if (actual.startsWith("nnapi") && !fallback) {
                return "NNAPI EP 会话创建并推理成功；NNAPI 由厂商驱动调度，可能使用 GPU/NPU/CPU，不能仅据此断言用了 GPU；真机加速比未测。";
            }
            if (actual.startsWith("ort_cpu")) {
                return "NNAPI 不可用/失败，已自动回退 ONNX Runtime CPU（未使用 NNAPI）" + (r.isEmpty() ? "" : "；原因：" + r);
            }
            return "NNAPI 与 ONNX Runtime CPU 均失败，已自动回退 OpenCV DNN CPU" + (r.isEmpty() ? "" : "；原因：" + r);
        }
        if (requested == InferenceBackend.ORT_CPU) {
            if (actual.startsWith("ort_cpu") && !fallback) {
                return "ONNX Runtime CPU 对比路径（不调用 GPU）；用于与 OpenCV CPU 对比，未必更快。";
            }
            return "ONNX Runtime CPU 失败，已自动回退 OpenCV DNN CPU" + (r.isEmpty() ? "" : "；原因：" + r);
        }
        return "OpenCV DNN CPU 默认稳定路径（不调用 GPU）。";
    }

    /** v27: build inference_backend JSON {requested,actual,note,...} from per-frame actual counts. */
    private static JSONObject buildInferenceBackend(int requested, LinkedHashMap<String, Integer> counts, String reason) throws Exception {
        JSONObject ib = new JSONObject();
        ib.put("requested", InferenceBackend.key(requested));
        ib.put("requested_value", requested);
        ib.put("requested_label", InferenceBackend.shortLabel(requested));
        StringBuilder joined = new StringBuilder();
        JSONObject cnt = new JSONObject();
        for (Map.Entry<String, Integer> en : counts.entrySet()) {
            if (joined.length() > 0) joined.append("+");
            joined.append(en.getKey()).append("×").append(en.getValue());
            cnt.put(en.getKey(), en.getValue());
        }
        String actual = counts.size() == 1 ? counts.keySet().iterator().next() : joined.toString();
        if (actual.isEmpty()) actual = requested == InferenceBackend.CPU ? "opencv_cpu" : "unknown";
        ib.put("actual", actual);
        ib.put("actual_label", InferenceBackend.describeActual(actual));
        ib.put("counts", cnt);
        ib.put("fallback", actual.contains("fallback") || !(reason == null || reason.isEmpty()));
        String fr = reason == null ? "" : reason;
        if (fr.length() > 500) fr = fr.substring(0, 500) + "…";
        ib.put("fallback_reason", fr);
        ib.put("note", backendNote(requested, actual, reason));
        ib.put("schema", "xunjing.inference_backend.v27");
        return ib;
    }

    private static double round(double v, int p) { double m = Math.pow(10, p); return Math.round(v * m) / m; }

    private static String isoUtc(long ms) {
        SimpleDateFormat f = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US);
        f.setTimeZone(TimeZone.getTimeZone("UTC"));
        return f.format(new Date(ms));
    }

    private static long cellKey(int gx, int gy, int gz) {
        return ((long) (gx + 1000000) << 42) | ((long) (gy + 1000000) << 21) | (long) (gz + 1000000);
    }
    private static int find(int[] uf, int a) { while (uf[a] != a) { uf[a] = uf[uf[a]]; a = uf[a]; } return a; }
    private static void union(int[] uf, int a, int b) { int ra = find(uf, a), rb = find(uf, b); if (ra != rb) uf[rb] = ra; }

    public static String findWorldForMap(Context ctx, String mapId) {
        try {
            File root = WorldStore.worldsRoot(ctx); File[] ds = root.listFiles(); if (ds == null) return "";
            for (File d : ds) {
                JSONObject w = WorldStore.readJson(new File(d, "world.json")); if (w == null) continue;
                JSONObject l = w.optJSONObject("layers"); if (l == null) continue;
                JSONObject sp = l.optJSONObject("sparse");
                if (sp != null && mapId.equals(sp.optString("mapid", ""))) return w.optString("id", d.getName());
                JSONObject dn = l.optJSONObject("dense");
                if (dn != null && (mapId.equals(dn.optString("source_map_id", "")) || ("ondevice_" + mapId).equals(dn.optString("entryId", "")))) return w.optString("id", d.getName());
                JSONObject ids = w.optJSONObject("source_ids");
                if (ids != null && ("ondevice_" + mapId).equals(ids.optString("dense_entry", ""))) return w.optString("id", d.getName());
            }
        } catch (Throwable t) { Log.w(TAG, "findWorldForMap: " + t); }
        return "";
    }

    // =====================================================================================
    // Candidate points
    // =====================================================================================
    private static final class Points { int n; double[] x, y, z; String source = ""; }

    private static Points loadCandidates(Context ctx, String mapId, JSONObject mapObj) {
        Points p = null;
        try {
            DenseMapStore.Entry e = DenseMapStore.find(ctx, "ondevice_" + mapId);
            if (e == null) {
                for (DenseMapStore.Entry x : DenseMapStore.list(ctx)) {
                    if (x.builtin || x.meta == null) continue;
                    String smid = x.meta.optString("source_map_id", x.meta.optString("map_id", ""));
                    if (mapId.equals(smid) && x.pointsPath != null && new File(x.pointsPath).isFile()) { e = x; break; }
                }
            }
            if (e != null) {
                File pf = e.pointsPath == null ? null : new File(e.pointsPath);
                if (pf != null && pf.isFile()) { p = readPly(pf, 120000); if (p != null && p.n >= 3) { p.source = "dense_points.ply"; return p; } }
                File mf = e.meshPath == null ? null : new File(e.meshPath);
                if (mf != null && mf.isFile()) { p = readPly(mf, 120000); if (p != null && p.n >= 3) { p.source = "dense_mesh.ply"; return p; } }
            }
        } catch (Throwable t) { Log.w(TAG, "dense candidates: " + t); }
        // sparse fallback: map.json map_points[].xyz
        JSONArray mp = mapObj.optJSONArray("map_points");
        if (mp != null && mp.length() > 0) {
            ArrayList<double[]> list = new ArrayList<>();
            for (int i = 0; i < mp.length(); i++) {
                JSONObject o = mp.optJSONObject(i); if (o == null) continue;
                JSONArray xyz = o.optJSONArray("xyz"); if (xyz == null || xyz.length() < 3) continue;
                double x = xyz.optDouble(0), y = xyz.optDouble(1), z = xyz.optDouble(2);
                if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) continue;
                list.add(new double[]{x, y, z});
            }
            if (list.size() >= 3) {
                p = new Points(); p.n = list.size(); p.x = new double[p.n]; p.y = new double[p.n]; p.z = new double[p.n]; p.source = "sparse_map_points";
                for (int i = 0; i < p.n; i++) { double[] q = list.get(i); p.x[i] = q[0]; p.y[i] = q[1]; p.z[i] = q[2]; }
                return p;
            }
        }
        return null;
    }

    /** Minimal binary little-endian PLY reader (extracts x,y,z; handles dense_points 15B and mesh 27B layouts). */
    private static Points readPly(File f, int maxPoints) {
        try {
            byte[] all = new byte[(int) Math.min(Integer.MAX_VALUE - 8, f.length())];
            try (FileInputStream in = new FileInputStream(f)) {
                int off = 0; while (off < all.length) { int n = in.read(all, off, all.length - off); if (n < 0) break; off += n; }
                if (off < all.length) all = Arrays.copyOf(all, off);
            }
            String head = new String(all, 0, Math.min(all.length, 20000), StandardCharsets.ISO_8859_1);
            if (!head.contains("end_header")) return null;
            if (!head.contains("binary_little_endian")) return null;
            int hi = head.indexOf("end_header"); int body = head.indexOf('\n', hi) + 1;
            String[] lines = head.substring(0, hi).split("\\r?\\n");
            int n = 0; ArrayList<String> props = new ArrayList<>(); boolean inVertex = false;
            for (String l : lines) {
                l = l.trim();
                if (l.startsWith("element vertex ")) { n = Integer.parseInt(l.substring("element vertex ".length()).trim()); inVertex = true; }
                else if (l.startsWith("element ")) { inVertex = false; }
                else if (inVertex && l.startsWith("property ")) { String[] t = l.split("\\s+"); if (t.length >= 3) props.add(t[1] + " " + t[2]); }
            }
            if (n <= 0 || props.isEmpty()) return null;
            int stride = 0, ox = -1, oy = -1, oz = -1;
            HashMap<String, Integer> size = new HashMap<>(); size.put("char", 1); size.put("uchar", 1); size.put("int8", 1); size.put("uint8", 1);
            size.put("short", 2); size.put("ushort", 2); size.put("int16", 2); size.put("uint16", 2);
            size.put("int", 4); size.put("uint", 4); size.put("int32", 4); size.put("uint32", 4); size.put("float", 4); size.put("float32", 4);
            size.put("double", 8); size.put("float64", 8);
            for (String pr : props) { String[] t = pr.split(" "); int sz = size.containsKey(t[0]) ? size.get(t[0]) : 4; if (t[1].equals("x")) ox = stride; else if (t[1].equals("y")) oy = stride; else if (t[1].equals("z")) oz = stride; stride += sz; }
            if (ox < 0 || oy < 0 || oz < 0 || stride <= 0) return null;
            if (body + (long) n * stride > all.length) n = (all.length - body) / stride;
            if (n <= 0) return null;
            int step = n > maxPoints ? (int) Math.ceil(n / (double) maxPoints) : 1;
            int cnt = (n + step - 1) / step;
            Points p = new Points(); p.n = cnt; p.x = new double[cnt]; p.y = new double[cnt]; p.z = new double[cnt];
            int k = 0;
            for (int i = 0; i < n && k < cnt; i += step) {
                int base = body + i * stride;
                float x = Float.intBitsToFloat((all[base + ox] & 255) | ((all[base + ox + 1] & 255) << 8) | ((all[base + ox + 2] & 255) << 16) | ((all[base + ox + 3] & 255) << 24));
                float y = Float.intBitsToFloat((all[base + oy] & 255) | ((all[base + oy + 1] & 255) << 8) | ((all[base + oy + 2] & 255) << 16) | ((all[base + oy + 3] & 255) << 24));
                float z = Float.intBitsToFloat((all[base + oz] & 255) | ((all[base + oz + 1] & 255) << 8) | ((all[base + oz + 2] & 255) << 16) | ((all[base + oz + 3] & 255) << 24));
                if (!Float.isFinite(x) || !Float.isFinite(y) || !Float.isFinite(z)) continue;
                p.x[k] = x; p.y[k] = y; p.z[k] = z; k++;
            }
            if (k < p.n) { p.x = Arrays.copyOf(p.x, k); p.y = Arrays.copyOf(p.y, k); p.z = Arrays.copyOf(p.z, k); p.n = k; }
            return p;
        } catch (Throwable t) { Log.w(TAG, "readPly: " + t); return null; }
    }

    private static double[] boundsOf(Points p, double[] diagOut) {
        double mnx = 1e30, mny = 1e30, mnz = 1e30, mxx = -1e30, mxy = -1e30, mxz = -1e30;
        for (int i = 0; i < p.n; i++) { mnx = Math.min(mnx, p.x[i]); mny = Math.min(mny, p.y[i]); mnz = Math.min(mnz, p.z[i]); mxx = Math.max(mxx, p.x[i]); mxy = Math.max(mxy, p.y[i]); mxz = Math.max(mxz, p.z[i]); }
        double dx = mxx - mnx, dy = mxy - mny, dz = mxz - mnz;
        double d = Math.sqrt(dx * dx + dy * dy + dz * dz); if (!(d > 1e-9)) d = 1.0;
        diagOut[0] = d;
        return new double[]{mnx, mny, mnz, mxx, mxy, mxz};
    }

    /** Parsed semantic_vertices.bin for UI/host inspection. Returns null when absent/invalid. */
    public static final class VertexData {
        public int n = 0;
        public float[] x, y, z, conf;
        public byte[] cls, support, flags;
        public short[] obj;
        public long[] mask;
    }

    public static VertexData loadVertices(Context ctx, String worldId) {
        File f = WorldStore.semanticVerticesFile(ctx, worldId);
        if (f == null || !f.isFile()) return null;
        try (java.io.DataInputStream in = new java.io.DataInputStream(new java.io.BufferedInputStream(new FileInputStream(f)))) {
            byte[] magic = new byte[4]; in.readFully(magic);
            if (magic[0] != 'X' || magic[1] != 'S' || magic[2] != 'E' || magic[3] != 'M') return null;
            int ver = in.readUnsignedShort(); int res = in.readUnsignedShort(); int n = in.readInt(); int rec = in.readUnsignedShort(); int res2 = in.readUnsignedShort();
            if (ver != 1 || rec != 26 || n < 0 || n > 1000000) return null;
            VertexData v = new VertexData(); v.n = n; v.x = new float[n]; v.y = new float[n]; v.z = new float[n]; v.conf = new float[n];
            v.cls = new byte[n]; v.support = new byte[n]; v.flags = new byte[n]; v.obj = new short[n]; v.mask = new long[n];
            for (int i = 0; i < n; i++) {
                v.x[i] = in.readFloat(); v.y[i] = in.readFloat(); v.z[i] = in.readFloat();
                v.cls[i] = in.readByte(); v.conf[i] = (in.readUnsignedByte() & 255) / 255f; v.support[i] = in.readByte(); v.flags[i] = in.readByte();
                v.obj[i] = in.readShort(); v.mask[i] = in.readLong();
            }
            return v;
        } catch (Throwable t) { Log.w(TAG, "loadVertices: " + t); return null; }
    }

    private static byte[] bitmapToRgb(Bitmap b) {
        int w = b.getWidth(), h = b.getHeight(); if (w <= 0 || h <= 0) return null;
        int[] px = new int[w * h]; b.getPixels(px, 0, w, 0, 0, w, h);
        byte[] rgb = new byte[w * h * 3];
        for (int i = 0, j = 0; i < px.length; i++) { int p = px[i]; rgb[j++] = (byte) ((p >> 16) & 255); rgb[j++] = (byte) ((p >> 8) & 255); rgb[j++] = (byte) (p & 255); }
        return rgb;
    }
}
