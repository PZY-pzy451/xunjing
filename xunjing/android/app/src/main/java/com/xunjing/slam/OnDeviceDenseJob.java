package com.xunjing.slam;

import android.content.Context;
import android.content.SharedPreferences;
import android.os.Build;
import android.os.SystemClock;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * v5.0: single background job that turns a saved map's real keyframes + VO poses/K/D into a dense
 * map entirely on the phone using libdense_ondevice.so (MiDaS small → alignment → TSDF → Marching
 * Cubes), then registers it in dense_maps/ondevice_&lt;mapid&gt;.  One job at a time; the native
 * call is synchronous and runs on a worker thread (UI stays responsive).  Real stage progress is
 * read from outDir/progress.txt written by native; real timings/counts come from the native JSON.
 */
public final class OnDeviceDenseJob {
    private static final String TAG = "OnDeviceDenseJob";
    public static final String PREF = "ondevice_prefs";
    public static final String PREF_AUTO = "ondevice_auto";
    public static final int MAX_DIM = 160;   // v29 default 128→160 (pref xunjing_v29/dense_maxdim: 128/160/192)
    public static final String V29_PREF = "xunjing_v29";
    public static final String PREF_MAXDIM = "dense_maxdim";
    public static final int DENSE_INPUT_MAX_FRAMES = 72;   // v29: >72 KFs -> evenly subsampled for dense input only
    public static final String PREFIX = "ondevice_";
    public static final String EXPECTED_MODEL = "midas_v21_small.onnx";
    public static final long EXPECTED_MODEL_BYTES = 66764249L;
    /** v24 optional stronger depth model. NOT bundled in the APK (99 MB); if the user
     *  pushes this file to <external-files>/models/, dense uses it instead of MiDaS.
     *  Host 40KF: DA V2 static518 ~78.7 s vs MiDaS ~15.6 s; device not validated. */
    public static final String OPTIONAL_DA_MODEL = "depth_anything_v2_small_static518.onnx";
    private static volatile boolean usedDaModel = false;

    public static final int IDLE = 0, PREPARING = 1, RUNNING = 2, REGISTERING = 3, SUCCESS = 4, FAILED = 5, CANCELLED = 6;

    public interface Listener { void onOnDeviceState(); }

    private static final Object LOCK = new Object();
    private static final ExecutorService EXEC = Executors.newSingleThreadExecutor();
    private static volatile Listener listener = null;
    private static volatile int state = IDLE;
    private static volatile String mapId = "", stage = "", error = "", entryId = "", message = "";
    private static volatile long startedAtMs = 0, finishedAtMs = 0;
    private static volatile int modelDone = 0, modelTotal = (int) EXPECTED_MODEL_BYTES, keyframes = 0;
    private static volatile int maxDimUsed = MAX_DIM, requestedFrames = 0, usedFrames = 0;
    private static volatile String framesSource = "";
    private static volatile boolean cancelRequested = false, autoOpen = true, stopAutoOpen = false;
    private static volatile JSONObject result = null;
    private static volatile File stageDirRef = null, datasetDirRef = null;
    private static volatile String modelPath = "", nativeVersion = "";
    private static volatile String lastSummary = "";

    private OnDeviceDenseJob() {}

    // ---------- pref / availability ----------
    private static SharedPreferences prefs(Context c) { return c.getApplicationContext().getSharedPreferences(PREF, Context.MODE_PRIVATE); }
    public static boolean autoEnabled(Context c) { return prefs(c).getBoolean(PREF_AUTO, true); }
    public static void setAutoEnabled(Context c, boolean on) { prefs(c).edit().putBoolean(PREF_AUTO, on).apply(); AppLog.event("ONDEVICE", "auto after save enabled=" + on); }
    /** v29 user-selectable dense TSDF resolution: 128 / 160 (default) / 192 (clamped 64..192). */
    public static int getMaxDim(Context c) {
        try {
            int v = c.getApplicationContext().getSharedPreferences(V29_PREF, Context.MODE_PRIVATE).getInt(PREF_MAXDIM, MAX_DIM);
            if (v != 128 && v != 160 && v != 192) v = MAX_DIM;
            if (v < 64) v = 64; if (v > 192) v = 192;
            return v;
        } catch (Throwable t) { return MAX_DIM; }
    }
    public static void setMaxDim(Context c, int v) {
        if (v != 128 && v != 160 && v != 192) v = MAX_DIM;
        if (v < 64) v = 64; if (v > 192) v = 192;
        try { c.getApplicationContext().getSharedPreferences(V29_PREF, Context.MODE_PRIVATE).edit().putInt(PREF_MAXDIM, v).apply(); } catch (Throwable ignored) {}
        AppLog.event("ONDEVICE", "dense_maxdim set=" + v + " (next run)");
    }
    public static boolean isAvailable() { return OnDeviceDense.isAvailable(); }

    public static File modelFile(Context c) {
        File base = c.getApplicationContext().getExternalFilesDir(null);
        if (base == null) base = c.getApplicationContext().getFilesDir();
        return new File(new File(base, "models"), EXPECTED_MODEL);
    }
    public static File optionalDaModelFile(Context c) {
        File base = c.getApplicationContext().getExternalFilesDir(null);
        if (base == null) base = c.getApplicationContext().getFilesDir();
        return new File(new File(base, "models"), OPTIONAL_DA_MODEL);
    }

    public static void setListener(Listener l) { listener = l; }
    public static void clearListener(Listener l) { if (listener == l) listener = null; }
    private static void notifyUi() { Listener l = listener; if (l != null) { try { l.onOnDeviceState(); } catch (Throwable ignored) {} } }

    public static final class Snapshot {
        public int state; public String mapId = "", stage = "", error = "", entryId = "", message = "", nativeVersion = "", lastSummary = "";
        public long startedAtMs, finishedAtMs; public int modelDone, modelTotal, keyframes;
        public int maxDim, framesRequested, framesUsed; public String framesSource = "";
        public boolean cancelRequested, canCancel; public JSONObject result;
    }

    public static Snapshot snapshot() {
        Snapshot s = new Snapshot();
        s.state = state; s.mapId = mapId; s.stage = stage; s.error = error; s.entryId = entryId; s.message = message;
        s.startedAtMs = startedAtMs; s.finishedAtMs = finishedAtMs; s.modelDone = modelDone; s.modelTotal = modelTotal; s.keyframes = keyframes;
        s.maxDim = maxDimUsed; s.framesRequested = requestedFrames; s.framesUsed = usedFrames; s.framesSource = framesSource == null ? "" : framesSource;
        s.cancelRequested = cancelRequested; s.canCancel = (state == PREPARING || state == RUNNING); s.nativeVersion = nativeVersion; s.lastSummary = lastSummary;
        s.result = result; return s;
    }
    public static boolean isRunning() { int s = state; return s == PREPARING || s == RUNNING || s == REGISTERING; }

    public static String latestMapIdWithKeyframes(Context ctx) {
        try {
            for (MonoMapStore.Summary sm : MonoMapStore.listMaps(ctx)) {
                JSONObject k = DenseMapStore.keyframeInfo(ctx, sm.id);
                if (k.optInt("images_on_disk", 0) > 0) return sm.id;
            }
        } catch (Throwable t) { Log.w(TAG, "latestMapIdWithKeyframes: " + t); }
        return null;
    }

    public static String snapshotForDiagnostics(Context ctx) {
        try {
            Snapshot s = snapshot();
            StringBuilder b = new StringBuilder();
            b.append("native=").append(OnDeviceDense.isAvailable() ? OnDeviceDense.version() : ("unavailable: " + OnDeviceDense.loadErrorText())).append("\n");
            b.append("auto_after_save=").append(autoEnabled(ctx)).append(" maxDim=").append(getMaxDim(ctx)).append(" dense_input_max_frames=").append(DENSE_INPUT_MAX_FRAMES).append("\n");
            b.append("state=").append(stateName(s.state)).append(" map=").append(s.mapId).append(" stage=").append(s.stage).append(" entry=").append(s.entryId).append("\n");
            if (s.error != null && !s.error.isEmpty()) b.append("error=").append(s.error).append("\n");
            if (s.result != null) b.append("result=").append(s.result.toString()).append("\n");
            b.append("last=").append(lastSummary).append("\n");
            b.append("model=").append(modelFile(ctx).getAbsolutePath()).append(" exists=").append(modelFile(ctx).isFile()).append(" bytes=").append(modelFile(ctx).length()).append("\n");
            return b.toString();
        } catch (Throwable t) { return "ondevice diag error: " + t + "\n"; }
    }
    public static String stateName(int s) {
        switch (s) { case PREPARING: return "PREPARING"; case RUNNING: return "RUNNING"; case REGISTERING: return "REGISTERING"; case SUCCESS: return "SUCCESS"; case FAILED: return "FAILED"; case CANCELLED: return "CANCELLED"; default: return "IDLE"; }
    }

    // ---------- start / cancel ----------
    public static boolean start(Context ctx, String requestedMapId, boolean autoOpenViewer) {
        final Context app = ctx.getApplicationContext();
        synchronized (LOCK) {
            if (isRunning()) { Log.w(TAG, "start ignored: job already running"); return false; }
            if (!OnDeviceDense.isAvailable()) {
                state = FAILED; error = "本机重建库不可用：" + OnDeviceDense.loadErrorText(); stage = "无法开始"; message = error; lastSummary = error;
                AppLog.event("ONDEVICE", "start failed: native unavailable " + OnDeviceDense.loadErrorText());
                notifyUi(); return false;
            }
            String mid = requestedMapId;
            if (mid == null || mid.isEmpty()) mid = latestMapIdWithKeyframes(app);
            if (mid == null || mid.isEmpty()) {
                state = FAILED; error = "还没有带关键帧的地图：请先完成离线回放或扫描并保存地图。"; stage = "没有可用的关键帧"; message = error; lastSummary = error;
                AppLog.event("ONDEVICE", "start failed: no map with keyframes");
                notifyUi(); return false;
            }
            mapId = mid; autoOpen = autoOpenViewer; cancelRequested = false; stopAutoOpen = false;
            result = null; error = ""; entryId = ""; message = ""; finishedAtMs = 0; startedAtMs = SystemClock.elapsedRealtime();
            modelDone = 0; modelTotal = (int) EXPECTED_MODEL_BYTES; keyframes = 0; nativeVersion = OnDeviceDense.version();
            maxDimUsed = getMaxDim(app); requestedFrames = 0; usedFrames = 0; framesSource = "";
            stage = "准备中…"; state = PREPARING;
            AppLog.event("ONDEVICE", "start map=" + mid + " autoOpen=" + autoOpenViewer + " maxDim=" + maxDimUsed + " dense_input_max_frames=" + DENSE_INPUT_MAX_FRAMES + " native=" + nativeVersion + " autoAfterSave=" + autoEnabled(app));
            AppLog.metric("ondevice", "PREPARING map=" + mid);
            notifyUi();
        }
        EXEC.execute(new Runnable() { @Override public void run() { runJob(app); } });
        return true;
    }

    public static void requestCancel(Context ctx) {
        synchronized (LOCK) {
            if (!isRunning() || cancelRequested) return;
            cancelRequested = true;
            AppLog.event("ONDEVICE", "cancel requested state=" + stateName(state) + " map=" + mapId);
            if (state == RUNNING) stage = "已请求停止：当前阶段完成后结束（已算完的结果会保留到稠密地图库）";
            else if (state == PREPARING) stage = "正在停止…";
            notifyUi();
        }
    }

    private static void fail(String why) {
        synchronized (LOCK) {
            state = FAILED; error = why == null ? "未知错误" : why; stage = "生成失败"; message = error; finishedAtMs = SystemClock.elapsedRealtime();
            lastSummary = "FAILED map=" + mapId + " " + error;
            AppLog.event("ONDEVICE", "failed map=" + mapId + " error=" + error + " elapsedMs=" + (finishedAtMs - startedAtMs));
            AppLog.metric("ondevice", "FAILED " + error);
            cleanup(stageDirRef, datasetDirRef);
            notifyUi();
        }
    }

    private static void cleanup(File stage, File dataset) {
        try { if (stage != null) DenseMapStore.deleteTree(stage); } catch (Throwable ignored) {}
        try { if (dataset != null) DenseMapStore.deleteTree(dataset); } catch (Throwable ignored) {}
    }

    // ---------- worker ----------
    private static void runJob(Context app) {
        try {
            final int maxDim = getMaxDim(app);
            maxDimUsed = maxDim;
            // 1) model: default MiDaS from APK assets; optional external DA V2 if user provided it.
            final File da = optionalDaModelFile(app);
            final boolean useDa = da.isFile() && da.length() > 16L * 1024 * 1024;
            final File model = useDa ? da : modelFile(app);
            usedDaModel = useDa;
            if (useDa) {
                modelTotal = (int) Math.min(Integer.MAX_VALUE, da.length()); modelDone = modelTotal;
                AppLog.event("ONDEVICE", "depth model = optional DA V2 external " + da.getAbsolutePath() + " bytes=" + da.length() + " (MiDaS fallback sibling expected)");
                File mid = modelFile(app);
                if (!(mid.isFile() && mid.length() == EXPECTED_MODEL_BYTES)) {
                    // ensure the sibling MiDaS fallback model exists in the same models/ dir
                    setStage("准备 MiDaS 回退模型（66.8 MB，仅需一次）…");
                    copyModel(app, mid);
                }
            } else if (!(model.isFile() && model.length() == EXPECTED_MODEL_BYTES)) {
                setStage("首次准备深度模型（复制 66.8 MB，仅需一次）…");
                copyModel(app, model);
            } else { modelDone = modelTotal; }
            if (cancelRequested) { stopCancelled(app, null, null); return; }
            modelPath = model.getAbsolutePath();

            // 2) dataset staging: map.json + dense_keyframes.json + keyframes/*.jpg
            setStage("准备关键帧数据…");
            String safe = mapId.replaceAll("[^A-Za-z0-9_\\-]", "_");
            File dataset = new File(new File(app.getCacheDir(), "ondevice_dataset"), safe);
            DenseMapStore.deleteTree(dataset); dataset.mkdirs();
            datasetDirRef = dataset;
            File mapDir = new File(MonoMapStore.mapsDir(app), mapId);
            File mapJson = new File(mapDir, "map.json"); File kfJson = new File(mapDir, "dense_keyframes.json");
            if (!mapJson.isFile() || !kfJson.isFile()) { fail("该地图没有关键帧/数据（缺少 map.json 或 dense_keyframes.json）；请先回放或扫描并保存。"); return; }
            copyFile(mapJson, new File(dataset, "map.json"));
            File capMeta = new File(mapDir, "dense_capture_meta.json"); if (capMeta.isFile()) copyFile(capMeta, new File(dataset, "dense_capture_meta.json"));
            JSONObject kfj = new JSONObject(MonoMapStore.readText(kfJson));
            JSONArray frames = kfj.optJSONArray("frames"); int nf = frames == null ? 0 : frames.length();
            if (nf <= 0) { fail("该地图没有采集到关键帧（dense_keyframes.json frames=0）；请重新回放/扫描并保存后再试。"); return; }
            // v29: dense input frame cap 72 (even subsample incl. first+last); ORIGINAL map keeps all KFs
            // (semantic / 3DGS / exports still see the full set). Only the dataset copy is filtered.
            final boolean subsample = nf > DENSE_INPUT_MAX_FRAMES;
            ArrayList<Integer> pick = new ArrayList<>();
            if (!subsample) { for (int i = 0; i < nf; i++) pick.add(i); }
            else {
                for (int j = 0; j < DENSE_INPUT_MAX_FRAMES; j++) {
                    int idx = Math.round(j * (nf - 1) / (float) (DENSE_INPUT_MAX_FRAMES - 1));
                    if (idx < 0) idx = 0; if (idx >= nf) idx = nf - 1;
                    if (!pick.contains(idx)) pick.add(idx);
                }
            }
            JSONArray selFrames = new JSONArray();
            for (int idx : pick) { JSONObject fr = frames.optJSONObject(idx); if (fr != null) selFrames.put(fr); }
            JSONObject kfOut = new JSONObject(kfj.toString());
            kfOut.put("frames", selFrames);
            kfOut.put("keyframe_count", selFrames.length());
            if (subsample) {
                kfOut.put("dense_subsample", new JSONObject().put("requested", nf).put("used", selFrames.length())
                        .put("policy", "even_include_first_last").put("note", "v29 dense input only; source map/dense_keyframes.json untouched; semantic/3DGS use all"));
            }
            MonoMapStore.writeJsonAtomic(new File(dataset, "dense_keyframes.json"), kfOut);
            requestedFrames = nf; usedFrames = selFrames.length();
            framesSource = subsample ? "72_subsample" : "all_input";
            keyframes = usedFrames;
            AppLog.event("ONDEVICE", "DENSE_INPUT_FRAMES requested=" + requestedFrames + " used=" + usedFrames + " source=" + framesSource + " maxFrames=" + DENSE_INPUT_MAX_FRAMES + " map=" + mapId);
            File dstKf = new File(dataset, "keyframes"); dstKf.mkdirs(); int copied = 0;
            for (int i = 0; i < selFrames.length(); i++) {
                JSONObject fr = selFrames.optJSONObject(i); if (fr == null) continue;
                String rel = fr.optString("image_rel", ""); String fn = rel.contains("/") ? rel.substring(rel.lastIndexOf('/') + 1) : rel;
                File src = new File(new File(mapDir, "keyframes"), fn);
                if (!src.isFile() && !fn.isEmpty()) src = new File(mapDir, rel);
                if (src.isFile()) { copyFile(src, new File(dstKf, fn)); copied++; }
            }
            if (copied == 0) { fail("关键帧图片缺失（keyframes/ 为空）；已保留原地图与采集数据，可重新回放采集。"); return; }
            if (cancelRequested) { stopCancelled(app, null, dataset); return; }

            // 3) native reconstruct (synchronous, worker thread); real progress from outDir/progress.txt
            File stageDir = new File(new File(app.getCacheDir(), "ondevice_out"), safe);
            DenseMapStore.deleteTree(stageDir); stageDir.mkdirs(); stageDirRef = stageDir;
            final int requestedBackend = InferenceBackend.get(app);
            final String requestedBackendName = InferenceBackend.key(requestedBackend);
            synchronized (LOCK) { state = RUNNING; stage = "本机重建中：深度推理 → 对齐 → TSDF → 网格…"; AppLog.metric("ondevice", "RUNNING map=" + mapId); notifyUi(); }
            AppLog.event("ONDEVICE", "native start model=" + modelPath + " dataset=" + dataset.getAbsolutePath() + " keyframes=" + copied + "/" + nf + " framesSource=" + framesSource + " maxDim=" + maxDim + " requested_backend=" + requestedBackendName + " (" + requestedBackend + ")");
            final File sd = stageDir;
            final AtomicBoolean polling = new AtomicBoolean(true);
            Thread poll = new Thread(new Runnable() { @Override public void run() {
                while (polling.get()) {
                    try { readProgress(new File(sd, "progress.txt")); } catch (Throwable ignored) {}
                    try { Thread.sleep(220); } catch (InterruptedException e) { break; }
                }
                try { readProgress(new File(sd, "progress.txt")); } catch (Throwable ignored) {}
            } }, "ondevice-progress");
            poll.setDaemon(true); poll.start();
            String raw = null; Throwable thrown = null; long t0 = SystemClock.elapsedRealtime();
            try { raw = OnDeviceDense.nativeReconstructBackend(modelPath, dataset.getAbsolutePath(), stageDir.getAbsolutePath(), maxDim, requestedBackend); }
            catch (UnsatisfiedLinkError ule) {
                // Old libdense_ondevice.so without the 5-arg export: original 4-arg CPU path.
                AppLog.event("ONDEVICE", "nativeReconstructBackend missing -> legacy CPU path:" + ule);
                try { raw = OnDeviceDense.nativeReconstruct(modelPath, dataset.getAbsolutePath(), stageDir.getAbsolutePath(), maxDim); }
                catch (Throwable t) { thrown = t; }
            }
            catch (Throwable t) { thrown = t; }
            long nativeMs = SystemClock.elapsedRealtime() - t0;
            polling.set(false); try { poll.join(500); } catch (InterruptedException ignored) {}
            if (thrown != null) {
                String es = thrown.toString(); if (thrown instanceof OutOfMemoryError) es = "内存不足（OutOfMemoryError）：" + thrown.getMessage();
                fail("本机重建 native 调用失败：" + es + "（原地图与关键帧已保留，可重试；可关闭其他应用后重试）");
                return;
            }
            if (raw == null || raw.trim().isEmpty()) { fail("本机重建没有返回结果（native 返回空）；原地图与关键帧已保留。"); return; }
            JSONObject j;
            try { j = new JSONObject(raw); } catch (Throwable t) { fail("本机重建返回无法解析：" + t + " raw=" + raw.substring(0, Math.min(160, raw.length()))); return; }
            if (!j.optBoolean("ok", false)) { fail("本机重建失败：" + j.optString("error", "native ok=false") + "；原地图与关键帧已保留。"); return; }
            final String reqBackend = j.optString("requested_backend", requestedBackendName);
            final String actualBackend = j.optString("actual_backend", "opencv_cpu");
            final boolean backendFallback = j.optBoolean("backend_fallback", false);
            final String backendNote = j.optString("backend_note", "");
            final String backendLabel = InferenceBackend.describeActual(actualBackend);
            AppLog.event("ONDEVICE", "DENSE_BACKEND requested=" + reqBackend + " actual=" + actualBackend + " fallback=" + backendFallback
                    + " (" + backendLabel + ") note=" + backendNote + " map=" + mapId);

            // 4) validate + register into dense_maps/ondevice_<mapid>
            synchronized (LOCK) { state = REGISTERING; stage = "保存稠密地图并注册…"; notifyUi(); }
            File xmesh = new File(stageDir, "dense.xmesh"); File ply = new File(stageDir, "dense_mesh.ply");
            if ((!xmesh.isFile() || xmesh.length() == 0) && (!ply.isFile() || ply.length() == 0)) { fail("本机重建输出了空网格（dense.xmesh / dense_mesh.ply 缺失）；未注册。"); return; }
            JSONObject mapObj = new JSONObject(MonoMapStore.readText(mapJson));
            String mapName = mapObj.optString("name", mapId);
            String finalId = PREFIX + safe;
            File finalDir = new File(DenseMapStore.denseRoot(app), finalId);
            if (finalDir.exists()) DenseMapStore.deleteTree(finalDir);
            if (!finalDir.mkdirs()) { fail("无法创建稠密地图目录：" + finalDir.getAbsolutePath()); return; }
            // copy all output files except progress.txt
            File[] outs = stageDir.listFiles(); int files = 0;
            if (outs != null) for (File f : outs) { if (f.isFile() && !f.getName().equals("progress.txt")) { copyFile(f, new File(finalDir, f.getName())); files++; } }
            // normalize meta for DenseMapStore + honest provenance
            JSONObject meta = new JSONObject();
            File mf = new File(finalDir, "dense_meta.json");
            try { if (mf.isFile()) meta = new JSONObject(MonoMapStore.readText(mf)); } catch (Throwable ignored) {}
            // if external DA V2 failed to load and native fell back to MiDaS, do not label the result as DA V2
            JSONObject dmInfo = meta.optJSONObject("depth_model");
            if (usedDaModel && (j.optBoolean("model_fallback_used", false) || j.optBoolean("depth_model_fallback_used", false)
                    || (dmInfo != null && dmInfo.optBoolean("model_fallback_used", false)))) usedDaModel = false;
            JSONObject cnt = meta.optJSONObject("counts"); if (cnt == null) { cnt = new JSONObject(); meta.put("counts", cnt); }
            int V = j.optInt("vertices", meta.optInt("vertices", cnt.optInt("vertices", cnt.optInt("vertex_count", 0))));
            int T = j.optInt("triangles", meta.optInt("triangles", cnt.optInt("triangles", cnt.optInt("triangle_count", 0))));
            int P = j.optInt("points", meta.optInt("points", cnt.optInt("point_cloud_points", cnt.optInt("points", 0))));
            int used = j.optInt("used_frames", j.optInt("keyframes", meta.optInt("keyframes_used", usedFrames > 0 ? usedFrames : nf)));
            long nativeTotal = j.optLong("ms", nativeMs);
            String iso = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).format(new Date());
            meta.put("id", finalId);
            meta.put("name", "本机稠密 · " + (mapName.length() > 26 ? mapName.substring(0, 26) : mapName));
            meta.put("ondevice", true); meta.put("source_map_id", mapId);
            meta.put("source", "本机自动重建（on-device）· 原始地图 " + mapId + " · 关键帧 " + used + " 张" + (nf > used ? "（输入 " + nf + " 帧，稠密均匀抽样）" : ""));
            meta.put("method", "on-device C++17: " + (usedDaModel ? "optional Depth Anything V2 small static518 (external model; MiDaS fallback)" : "MiDaS v2.1 small 256") + " depth → per-frame RANSAC scale alignment → optional MV consistency / bilateral / plane snap / floater prune → TSDF fusion → Marching Cubes (libdense_ondevice.so; maxDim=" + maxDim + "); " + OnDeviceDense.version());
            meta.put("model_selection", usedDaModel ? "optional_da_v2_static518_external" : "bundled_midas_v21_small_256");
            meta.put("optional_da_model_used", usedDaModel);
            JSONObject inferBackend = new JSONObject();
            inferBackend.put("requested", reqBackend); inferBackend.put("actual", actualBackend);
            inferBackend.put("fallback", backendFallback); inferBackend.put("note", backendNote);
            inferBackend.put("requested_code", requestedBackend); inferBackend.put("ort_version", "1.19.2");
            inferBackend.put("label", backendLabel);
            meta.put("inference_backend", inferBackend);
            meta.put("keyframes", used); meta.put("keyframes_used", used); meta.put("generated_utc", iso); meta.put("ondevice_ms", nativeTotal);
            meta.put("tsdf_max_dim", maxDim); meta.put("dense_max_dim", maxDim);
            meta.put("dense_input_frames_requested", nf); meta.put("dense_input_frames_used", used);
            meta.put("dense_input_frames_source", nf > used ? "72_subsample" : "all_input");
            meta.put("dense_input_frames_policy", "even_include_first_last; original map/dense_keyframes.json unchanged; semantic/3DGS use all KFs");
            meta.put("dense_input_frames_max", DENSE_INPUT_MAX_FRAMES);
            meta.put("device", Build.MANUFACTURER + " " + Build.MODEL + " · Android " + Build.VERSION.RELEASE + " API " + Build.VERSION.SDK_INT);
            meta.put("vertices", V); meta.put("triangles", T); meta.put("points", P);
            cnt.put("vertices", V); cnt.put("triangles", T); cnt.put("point_cloud_points", P); cnt.put("sparse_vo_map_points", cnt.optInt("sparse_vo_map_points", j.optInt("map_points_used", 0)));
            if (!xmesh.isFile() || xmesh.length() == 0) { meta.put("mesh_file", "dense_mesh.ply"); meta.put("xmesh_file", ""); }
            else { meta.put("xmesh_file", "dense.xmesh"); meta.put("mesh_file", "dense_mesh.ply"); }
            meta.put("points_file", "dense_points.ply");
            meta.put("note", "本机自动重建（on-device；非电脑、非实时）。单目相对尺度、非米制；有彩色关键帧时顶点RGB，重放EuRoC为灰度；TSDF+MC 原型，有噪声/孔洞/浮片，非水密；后处理/更强模型不改变单目无GT的根本限制；物理 Mi 8 SE 未测。");
            meta.put("license_note", "MiDaS v2.1 small: MIT; optional Depth Anything V2 small: Apache-2.0 (user-supplied external model); see assets/mono/depth/LICENSE-MiDaS-MIT.txt");
            MonoMapStore.writeJsonAtomic(mf, meta);
            JSONObject run = new JSONObject();
            run.put("schema", "xunjing.ondevice_run.v1"); run.put("map_id", mapId); run.put("entry_id", finalId); run.put("native", OnDeviceDense.version());
            run.put("native_raw", j); run.put("registered_utc", iso); run.put("max_dim", maxDim); run.put("keyframe_images_copied", copied);
            run.put("dense_input_frames_requested", nf); run.put("dense_input_frames_used", used);
            run.put("dense_input_frames_source", nf > used ? "72_subsample" : "all_input");
            run.put("dense_input_frames_max", DENSE_INPUT_MAX_FRAMES);
            run.put("files", files); run.put("device", Build.MANUFACTURER + " " + Build.MODEL + " / Android " + Build.VERSION.RELEASE + " / " + java.util.Arrays.toString(Build.SUPPORTED_ABIS));
            run.put("depth_model_selection", usedDaModel ? "optional_da_v2_static518_external" : "bundled_midas_v21_small_256");
            run.put("inference_backend", new JSONObject(inferBackend.toString()));
            run.put("note", "Produced on-device by libdense_ondevice.so from the real captured keyframes; not the host task26 asset. No GT accuracy claim.");
            MonoMapStore.writeJsonAtomic(new File(finalDir, "ondevice_run.json"), run);
            // v22: mark the World dense layer ready (and refresh its sparse snapshot)
            try { WorldStore.onDenseRegistered(app, mapId, finalId); } catch (Throwable t) { Log.w(TAG, "world dense register: " + t); }
            // remove stale entry if a prior map with same id was selected via old dir? (id derived from dir)
            synchronized (LOCK) {
                entryId = finalId; result = j; state = SUCCESS; finishedAtMs = SystemClock.elapsedRealtime();
                stage = "完成：本机生成 " + String.format(Locale.US, "%d 顶点 / %d 三角 / %d 点", V, T, P) + " · 推理 " + actualBackend;
                message = "本机生成成功：" + V + " 顶点 / " + T + " 三角 / " + P + " 点 · 本机耗时 " + String.format(Locale.US, "%.1f", nativeTotal / 1000.0) + " s · 推理 " + backendLabel + "（" + actualBackend + "）";
                stopAutoOpen = cancelRequested;
                if (stopAutoOpen) message += "（已请求停止自动打开；结果已保留到稠密地图库）";
                lastSummary = "SUCCESS map=" + mapId + " entry=" + finalId + " V=" + V + " T=" + T + " P=" + P + " ms=" + nativeTotal
                        + " maxDim=" + maxDim + " frames=" + used + "/" + nf + " framesSource=" + (nf > used ? "72_subsample" : "all_input")
                        + " backend=" + reqBackend + "->" + actualBackend;
                AppLog.event("ONDEVICE", "done map=" + mapId + " entry=" + finalId + " keyframes=" + used + "/" + nf + " framesSource=" + (nf > used ? "72_subsample" : "all_input") + " maxDim=" + maxDim + " V=" + V + " T=" + T + " P=" + P + " ms=" + nativeTotal + " depth_ms=" + j.optLong("depth_ms") + " align_ms=" + j.optLong("align_ms") + " tsdf_ms=" + j.optLong("tsdf_ms") + " mc_ms=" + j.optLong("mc_ms") + " files=" + files + " cancelled=" + stopAutoOpen + " backend=" + reqBackend + "->" + actualBackend + " fallback=" + backendFallback + " dir=" + finalDir.getAbsolutePath());
                AppLog.metric("ondevice", "SUCCESS map=" + mapId + " entry=" + finalId + " · " + V + " 顶点 / " + T + " 三角 / " + P + " 点 · " + String.format(Locale.US, "%.1f", nativeTotal / 1000.0) + " s");
                cleanup(stageDirRef, datasetDirRef); stageDirRef = null; datasetDirRef = null;
                notifyUi();
            }
        } catch (Throwable t) {
            Log.e(TAG, "runJob", t);
            fail("本机重建异常：" + t + "（原地图与关键帧已保留，可重试）");
        }
    }

    private static void stopCancelled(Context app, File stageDir, File datasetDir) {
        synchronized (LOCK) {
            state = CANCELLED; error = ""; stage = "已停止（未开始本机重建）"; message = "已停止；原地图与关键帧保留，可随时重试。"; finishedAtMs = SystemClock.elapsedRealtime();
            lastSummary = "CANCELLED map=" + mapId;
            AppLog.event("ONDEVICE", "cancelled before native map=" + mapId);
            AppLog.metric("ondevice", "CANCELLED map=" + mapId);
            cleanup(stageDir, datasetDir);
            notifyUi();
        }
    }

    private static void setStage(String s) { stage = s; synchronized (LOCK) { notifyUi(); } }

    private static void copyModel(Context app, File dest) throws Exception {
        File dir = dest.getParentFile(); if (dir != null && !dir.exists()) dir.mkdirs();
        File tmp = new File(dest.getAbsolutePath() + ".tmp");
        long total = EXPECTED_MODEL_BYTES; modelTotal = (int) total; modelDone = 0;
        AppLog.event("ONDEVICE", "model copy start asset=assets/mono/depth/" + EXPECTED_MODEL + " -> " + dest.getAbsolutePath());
        try (InputStream in = app.getAssets().open("mono/depth/" + EXPECTED_MODEL); FileOutputStream out = new FileOutputStream(tmp)) {
            byte[] buf = new byte[1 << 20]; int r; long done = 0;
            while ((r = in.read(buf)) > 0) {
                out.write(buf, 0, r); done += r; modelDone = (int) Math.min(total, done);
                if ((done % (4L << 20)) < (1L << 20)) { synchronized (LOCK) { notifyUi(); } }
            }
            out.flush();
        }
        if (tmp.length() <= 0) { tmp.delete(); throw new IllegalStateException("model asset empty/copy failed"); }
        if (dest.exists()) dest.delete();
        if (!tmp.renameTo(dest)) { copyFile(tmp, dest); tmp.delete(); }
        modelDone = modelTotal;
        AppLog.event("ONDEVICE", "model ready bytes=" + dest.length() + " expected=" + total + " sha_src=2d8c6cb8…fd58");
        AppLog.metric("ondevice_model", dest.length() + " B @ " + dest.getAbsolutePath());
        if (dest.length() != total) throw new IllegalStateException("model size mismatch " + dest.length() + " != " + total);
    }

    private static void readProgress(File pf) {
        if (pf == null || !pf.isFile()) return;
        try {
            String s = new String(java.nio.file.Files.readAllBytes(pf.toPath()), StandardCharsets.UTF_8);
            s = s.trim(); if (s.isEmpty()) return;
            String[] parts = s.replace('\n', ' ').split("\\s+");
            String st = ""; String i = "", n = "";
            for (String p : parts) { int e = p.indexOf('='); if (e <= 0) continue; String k = p.substring(0, e), v = p.substring(e + 1); if (k.equals("stage")) st = v; else if (k.equals("i")) i = v; else if (k.equals("n")) n = v; }
            String txt;
            if (st.equals("depth")) txt = "深度推理" + (i.isEmpty() ? "" : " " + i + (n.isEmpty() ? "" : "/" + n));
            else if (st.equals("align")) txt = "深度对齐（RANSAC 对齐到 VO 稀疏点）";
            else if (st.equals("tsdf")) txt = "TSDF 体素融合" + (i.isEmpty() ? "" : " " + i + (n.isEmpty() ? "" : "/" + n));
            else if (st.equals("mc")) txt = "Marching Cubes 网格提取";
            else if (st.equals("export")) txt = "导出 dense.xmesh / 点云 / meta";
            else if (st.equals("done")) txt = "原生阶段完成，正在保存/注册…";
            else if (st.equals("model") || st.equals("load")) txt = "加载深度模型…";
            else if (st.equals("init") || st.equals("prepare")) txt = "初始化数据集…";
            else if (!st.isEmpty()) txt = "处理中（" + st + "）" + (i.isEmpty() ? "" : " " + i + (n.isEmpty() ? "" : "/" + n));
            else return;
            if (!txt.equals(stage)) { stage = txt; notifyUi(); }
        } catch (Throwable ignored) {}
    }

    // ---------- helpers ----------
    public static void copyFile(File src, File dst) throws Exception {
        File p = dst.getParentFile(); if (p != null && !p.exists()) p.mkdirs();
        try (FileInputStream in = new FileInputStream(src); FileOutputStream out = new FileOutputStream(dst)) {
            byte[] b = new byte[65536]; int r; while ((r = in.read(b)) > 0) out.write(b, 0, r);
        }
    }
}
