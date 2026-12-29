package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.SpannableStringBuilder;
import android.text.Spanned;
import android.text.style.ForegroundColorSpan;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v8.0.0: on-device home-indoor object detection demo (real COCO val2017 indoor 24-class YOLOv8n ZERO-SHOT allowlist).
 * Built-in 5 real held-out COCO test images -> OpenCV DNN CPU -> Chinese class boxes + conf + per-class counts +
 * real timing. Model = COCO-pretrained YOLOv8n 24-channel selection (NOT fine-tuned; fine-tune was worse). Real photos,
 * but only a 699-image indoor subset (489/104/106), 24 household classes, no person/pets/vehicles/outdoor; may include
 * some retail/display/storage scenes; not new home capture; not full-home/occlusion/low-light coverage; not live;
 * not instance seg/tracking; not for navigation safety; AGPL-3.0; Android does NOT score GT (mAP is host-only).
 */
public final class HomeDetectActivity extends Activity {
    private static final String TAG = "HomeDetect";
    private static final String[] SAMPLE_ASSETS = {
            "home_indoor_det/samples/000000540502.jpg",
            "home_indoor_det/samples/000000037740.jpg",
            "home_indoor_det/samples/000000445658.jpg",
            "home_indoor_det/samples/000000000632.jpg",
            "home_indoor_det/samples/000000571804.jpg"};
    private static final String[] SAMPLE_BTN = {"厨房 540502", "书桌 037740", "厨房 445658", "卧室 000632", "卫生间 571804"};
    private static final String[] SAMPLE_NAMES = {"样例 540502 · 厨房（真实 COCO test）", "样例 037740 · 起居/书桌（真实 COCO test）", "样例 445658 · 厨房（真实 COCO test）", "样例 000632 · 卧室（真实 COCO test）", "样例 571804 · 卫生间（真实 COCO test）"};
    private static final String[] CLS_ZH = {"椅子", "沙发", "盆栽", "床", "餐桌", "马桶", "电视", "笔记本电脑", "鼠标", "遥控器", "键盘", "手机", "微波炉", "烤箱", "烤面包机", "水槽", "冰箱", "书", "时钟", "花瓶", "泰迪熊", "瓶子", "杯子", "碗"};
    private static final String[] CLS_EN = {"chair", "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "teddy bear", "bottle", "cup", "bowl"};
    private static final String[] CLS_HEX = {"#E08A2E", "#5B7DB1", "#4B9B58", "#9C6B3C", "#B86B9B", "#7E8CA0", "#3C6E9E", "#C75B5B", "#8A6FB0", "#D4A017", "#5E8C61", "#D06A8E", "#A07850", "#B24C3D", "#E0A96D", "#58A6A6", "#6C8EBF", "#C9A227", "#8C6D62", "#7FA37A", "#C98B5A", "#3B8EA5", "#D98B5F", "#9B7EBD"};

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService exec = Executors.newSingleThreadExecutor();
    private ImageView imageView;
    private TextView statusText, legendText, noteText, timingText;
    private Button btnOverlay;
    private final Button[] btnSamples = new Button[5];
    private int sampleIdx = 0;
    private boolean busy = false;
    private boolean showOverlay = true;
    private Bitmap origBmp, overlayBmp;
    private int imgW = 640, imgH = 480;
    // v8.0 dual path: if assets/home_indoor_det/yolov8n_home24_480.onnx exists -> fine-tuned 24c ONNX JNI;
    // otherwise use existing COCO-320 model + 24-class home allowlist (zero-shot baseline, recommended if fine-tune loses).
    private MonoYolo mCoco;
    private boolean mUseCoco = false;
    private long mCocoLoadMs = 0;
    private boolean mCocoLoadedOnce = false;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        try { InputStream chk = getAssets().open("home_indoor_det/yolov8n_zeroshot24_480.onnx"); chk.close(); mUseCoco = false; } catch (Throwable t) { mUseCoco = true; }
        setContentView(buildUi());
        AppLog.event("HOME_DET", "open home-indoor detection page (real COCO val2017 indoor subset; engine=" + (mUseCoco ? "coco320_allowlist24" : "zeroshot24_onnx") + ")");
        runSample(0);
    }

    private View buildUi() {
        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(Color.parseColor("#071219"));
        sv.setFillViewport(true);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        int pad = MonoUi.dp(this, 12);
        root.setPadding(pad, pad, pad, MonoUi.dp(this, 20));
        sv.addView(root, new ScrollView.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));

        LinearLayout tr = new LinearLayout(this); tr.setOrientation(LinearLayout.HORIZONTAL); tr.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回");
        back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        tr.addView(back);
        TextView title = MonoUi.title(this, mUseCoco ? "家庭室内物品检测（COCO 室内 allowlist）" : "家庭室内物品检测（真实 COCO 24 类）", 15, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 8);
        tr.addView(title, tlp);
        root.addView(tr);

        TextView intro = MonoUi.text(this, mUseCoco
                ? "本机 OpenCV DNN 运行现有 COCO-320 YOLOv8n + 24 类家庭室内 allowlist（真实 COCO val2017 室内照片评估；只显示 24 类，其他 COCO 类丢弃）：内置 5 张 held-out 真实测试图 → 框/中文类别/置信度/每类计数/耗时；无需网络/电脑（真机 CPU，非实时、非实例分割/无跟踪）。"
                : "本机 OpenCV DNN 运行 24 类家庭室内 YOLOv8n（COCO 预训练 24 类 allowlist，非微调；微调更差未采用）：内置 5 张 held-out 真实 COCO 测试图 → 框/中文类别/置信度/每类计数/耗时；无需网络/电脑（真机 CPU，非实时、非实例分割/无跟踪）。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, root, intro, 6);

        LinearLayout srow1 = new LinearLayout(this); srow1.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < 3; i++) {
            final int idx = i;
            btnSamples[i] = MonoUi.small(this, SAMPLE_BTN[i]);
            btnSamples[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!busy) runSample(idx); } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = MonoUi.dp(this, 5);
            srow1.addView(btnSamples[i], lp);
        }
        MonoUi.addTop(this, root, srow1, 8);
        LinearLayout srow2 = new LinearLayout(this); srow2.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 3; i < 5; i++) {
            final int idx = i;
            btnSamples[i] = MonoUi.small(this, SAMPLE_BTN[i]);
            btnSamples[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!busy) runSample(idx); } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 3) lp.leftMargin = MonoUi.dp(this, 5);
            srow2.addView(btnSamples[i], lp);
        }
        MonoUi.addTop(this, root, srow2, 5);

        imageView = new ImageView(this);
        imageView.setScaleType(ImageView.ScaleType.FIT_CENTER);
        imageView.setBackgroundColor(Color.parseColor("#0B1A22"));
        imageView.setContentDescription("家庭室内物品检测框叠加图");
        LinearLayout.LayoutParams ilp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, MonoUi.dp(this, 430));
        ilp.topMargin = MonoUi.dp(this, 8);
        root.addView(imageView, ilp);

        statusText = MonoUi.text(this, "准备中…", 10.5f, getColor(R.color.studio_teal), Typeface.DEFAULT);
        statusText.setLineSpacing(MonoUi.dp(this, 2), 1.1f);
        MonoUi.addTop(this, root, statusText, 6);

        btnOverlay = MonoUi.small(this, "显示：检测框叠加（点此看原图）");
        btnOverlay.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (origBmp == null || overlayBmp == null) return;
            showOverlay = !showOverlay;
            imageView.setImageBitmap(showOverlay ? overlayBmp : origBmp);
            btnOverlay.setText(showOverlay ? "显示：检测框叠加（点此看原图）" : "显示：原图（点此看检测框）");
        } });
        MonoUi.addTop(this, root, btnOverlay, 6);

        legendText = MonoUi.text(this, "24 类家居物品图例（推理后显示检出类别与计数）", 10.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        legendText.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, root, legendText, 8);

        timingText = MonoUi.text(this, "本机推理耗时：—", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, root, timingText, 4);

        String modelLine = mUseCoco
                ? "模型：yolov8n-320.onnx（现有 COCO-80 YOLOv8n，12.69 MB；本页只保留 24 类家庭室内 allowlist 的中文/颜色，其余 COCO 类丢弃；COCO-320 原生解码 conf≥0.35 + class-aware NMS 0.45 → 原图实际坐标；框/中文标签/置信度。\n"
                : "模型：yolov8n_zeroshot24_480.onnx（COCO 预训练 YOLOv8n 80 类检测头选 24 目标类通道 = 数学等价 24 类 allowlist，无微调；12.75 MB；输入 RGB letterbox 480×480 /255，输出 raw [1,28,4725]；本机后处理 conf≥0.25 + class-aware NMS IoU 0.45 → 按原图实际尺寸映射；框/中文标签/置信度）。\n";
        String metricLine = mUseCoco
                ? "指标（仅 host；Android 未对 GT 打分）：COCO 预训练 zero-shot 24 类家庭 allowlist（同 test 106 图/920 实例；all-point AP 评估 conf .001/iou .6）mAP50 0.5630 / mAP50:95 0.3947；24 类微调候选未超过该基线，故如实采用 COCO-320+allowlist（不启用微调权重）。\n"
                : "指标（仅 host；Android 未对 GT 打分）：推荐 zero-shot24 ONNX 在 held-out 真实 COCO 室内 test 106 图/920 实例（all-point 评估）：mAP50 0.5631 / mAP50:95 0.3939；P/R@.25 .669/.363；与 COCO 预训练 custom .5630/.3947 一致。微调候选（489 图、14 epoch 计划、7 epoch 早停）mAP50 0.4730 / 0.3252（官方 Ultralytics .4932/.3388）→ 低于 zero-shot 约 9 个点，不推荐、未入 APK。\n";
        noteText = MonoUi.text(this,
                modelLine
                + "数据：真实 COCO val2017 室内家居子集按图像重新 split（非 COCO 官方 train split；与 COCO train2017 不重叠）：699 图 → train 489 / val 104 / test 106（3844/954/920 实例）；24 类（椅子/沙发/盆栽/床/餐桌/马桶/电视/笔记本/鼠标/遥控器/键盘/手机/微波炉/烤箱/烤面包机/水槽/冰箱/书/时钟/花瓶/泰迪熊/瓶子/杯子/碗）；不含 person/宠物/车辆/户外。COCO 无 home 标签、非新采集家庭数据集：contact sheet 抽检多为住宅厨房/客厅/卧室/卫生间，也可能含零售/展示/储物室内（571804 为餐具展示柜）；未逐图确认为私人住宅；zero-shot 是同域同类 allowlist 基线，非跨域泛化证明。\n"
                + metricLine
                + "限制：仅真实 COCO 室内照片子集（非全屋/遮挡/低光/任意家居/手机实拍）；24 类限定；不是 COCO 官方 train split；非实例分割/无跟踪；非 live；不用于导航安全；权重 AGPL-3.0（Ultralytics COCO 预训练衍生，assets/home_indoor_det/AGPL-3.0.txt）。本页仅 5 张 held-out 样例展示预测。",
                9f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        noteText.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        MonoUi.addTop(this, root, noteText, 8);
        return sv;
    }

    private void runSample(final int idx) {
        if (busy) return;
        busy = true; sampleIdx = idx;
        for (int i = 0; i < 5; i++) btnSamples[i].setText((i == idx ? "● " : "") + SAMPLE_BTN[i]);
        statusText.setText("正在加载内置真实样例并本机推理（家庭室内 24 类 · OpenCV DNN CPU）… " + SAMPLE_NAMES[idx]);
        btnOverlay.setEnabled(false);
        exec.execute(new Runnable() { @Override public void run() {
            String err = null; int[] pixels = null; Bitmap orig = null; String js = null; long ms = 0;
            try {
                InputStream is = getAssets().open(SAMPLE_ASSETS[idx]);
                orig = BitmapFactory.decodeStream(is); is.close();
                if (orig == null) throw new IllegalStateException("decode sample failed");
                final int w = orig.getWidth(), h = orig.getHeight(); imgW = w; imgH = h;
                pixels = new int[w * h]; orig.getPixels(pixels, 0, w, 0, 0, w, h);
                if (mUseCoco) {
                    if (mCoco == null) {
                        long l0 = System.currentTimeMillis();
                        mCoco = MonoYolo.loadForMode(getApplicationContext(), MonoYolo.MODE_COCO);
                        mCocoLoadMs = System.currentTimeMillis() - l0;
                        if (mCoco == null) throw new IllegalStateException("MonoYolo COCO-320 load failed");
                    }
                    java.io.File cacheDir = new java.io.File(getCacheDir(), "home_samples");
                    if (!cacheDir.isDirectory()) cacheDir.mkdirs();
                    String fn = SAMPLE_ASSETS[idx].substring(SAMPLE_ASSETS[idx].lastIndexOf('/') + 1);
                    java.io.File cf = new java.io.File(cacheDir, fn);
                    if (!cf.isFile() || cf.length() == 0) {
                        InputStream sin = getAssets().open(SAMPLE_ASSETS[idx]);
                        java.io.FileOutputStream fo = new java.io.FileOutputStream(cf);
                        byte[] b = new byte[65536]; int n;
                        try { while ((n = sin.read(b)) > 0) fo.write(b, 0, n); fo.flush(); } finally { fo.close(); sin.close(); }
                    }
                    long t0 = System.currentTimeMillis();
                    MonoYolo.Result r = mCoco.detectFile(cf.getAbsolutePath());
                    ms = System.currentTimeMillis() - t0;
                    if (r == null || !r.ok) throw new IllegalStateException("COCO-320 detect failed: " + (r == null ? "null" : r.error));
                    JSONArray arr = new JSONArray(); int kept = 0; double sum = 0;
                    for (MonoYolo.Detection d : r.dets) {
                        if (d == null || d.provider != 0) continue;
                        int c = labelIndexEn(d.providerEn);
                        if (c < 0) continue;   // 24-class home allowlist only
                        JSONObject o = new JSONObject(); o.put("x1", d.x1); o.put("y1", d.y1); o.put("x2", d.x2); o.put("y2", d.y2); o.put("score", d.score); o.put("cls", c); arr.put(o); kept++; sum += d.score;
                    }
                    JSONObject out = new JSONObject(); out.put("ok", true); out.put("ms_total", r.totalMs); out.put("load_ms", (double) mCocoLoadMs); out.put("cached", mCocoLoadedOnce); out.put("pre_ms", r.preMs); out.put("forward_ms", r.fwdMs); out.put("post_ms", r.postMs); out.put("mean_conf", kept > 0 ? sum / kept : 0.0); out.put("detections", arr);
                    js = out.toString(); mCocoLoadedOnce = true;
                } else {
                    byte[] rgb = new byte[w * h * 3];
                    for (int i = 0, n = w * h; i < n; i++) {
                        int p = pixels[i];
                        rgb[i * 3] = (byte) ((p >> 16) & 255); rgb[i * 3 + 1] = (byte) ((p >> 8) & 255); rgb[i * 3 + 2] = (byte) (p & 255);
                    }
                    java.io.File model = HomeDetector.modelFile(getApplicationContext());
                    long t0 = System.currentTimeMillis();
                    js = HomeDetector.nativeDetect(model.getAbsolutePath(), rgb, w, h);
                    ms = System.currentTimeMillis() - t0;
                    JSONObject o = new JSONObject(js == null ? "{}" : js);
                    if (!o.optBoolean("ok", false)) throw new IllegalStateException(o.optString("error", "native detect failed"));
                }
            } catch (Throwable t) { err = String.valueOf(t); Log.e(TAG, "HOME_DET_INFER_FAIL", t); }
            final String ferr = err, fjs = js; final int[] fpix = pixels; final Bitmap forig = orig; final long fms = ms;
            final int fw = imgW, fh = imgH;
            ui.post(new Runnable() { @Override public void run() {
                busy = false; btnOverlay.setEnabled(true);
                if (ferr != null || fpix == null || forig == null) {
                    statusText.setText("本机推理失败：" + ferr); timingText.setText("本机推理耗时：—");
                    AppLog.event("HOME_DET", "infer FAILED sample=" + idx + " err=" + ferr);
                    Toast.makeText(HomeDetectActivity.this, "本机推理失败：" + ferr, Toast.LENGTH_LONG).show();
                    return;
                }
                try {
                    origBmp = forig;
                    JSONObject o = new JSONObject(fjs == null ? "{}" : fjs);
                    JSONArray dets = o.optJSONArray("detections"); if (dets == null) dets = new JSONArray();
                    int[] counts = new int[24];
                    List<RectF> rects = new ArrayList<>();
                    List<Integer> clsList = new ArrayList<>();
                    List<Float> scoreList = new ArrayList<>();
                    for (int i = 0; i < dets.length(); i++) {
                        JSONObject d = dets.getJSONObject(i); int c = d.optInt("cls", 0); if (c < 0 || c >= 24) c = 23;
                        counts[c]++;
                        rects.add(new RectF((float) d.optDouble("x1", 0), (float) d.optDouble("y1", 0), (float) d.optDouble("x2", 0), (float) d.optDouble("y2", 0)));
                        clsList.add(c); scoreList.add((float) d.optDouble("score", 0));
                    }
                    overlayBmp = drawDetections(forig, rects, clsList, scoreList);
                    showOverlay = true; imageView.setImageBitmap(overlayBmp);
                    btnOverlay.setText("显示：检测框叠加（点此看原图）");
                    legendText.setText(buildLegend(counts, dets.length(), mUseCoco ? "conf≥0.35" : "conf≥0.25"));
                    double total = o.optDouble("ms_total", fms), pre = o.optDouble("pre_ms", 0), fwd = o.optDouble("forward_ms", 0), post = o.optDouble("post_ms", 0), load = o.optDouble("load_ms", 0);
                    boolean cached = o.optBoolean("cached", false);
                    if (mUseCoco) {
                        timingText.setText(String.format(Locale.US,
                                "本机推理：总 %.1f ms（COCO-320 前处理 %.1f · DNN 前向 %.1f · 后处理 %.1f；模型首次加载 %.1f ms%s）· 原图 %dx%d → COCO-320 → 24 类 allowlist（conf≥0.35, NMS 0.45）→ 原图坐标 · 平均置信 %.2f",
                                total, pre, fwd, post, load, cached ? "，已缓存" : "，本次加载", fw, fh, o.optDouble("mean_conf", 0)));
                        statusText.setText("本机推理完成：" + SAMPLE_NAMES[idx] + " · 家庭室内 24 类 allowlist（COCO-320 原生 conf≥0.35）· " + dets.length() + " 框 · 耗时 " + String.format(Locale.US, "%.1f", total) + " ms（墙钟 " + fms + " ms）· 非 live");
                    } else {
                        timingText.setText(String.format(Locale.US,
                                "本机推理：总 %.1f ms（前处理 %.1f · DNN 前向 %.1f · 后处理(NMS/解码) %.1f；模型加载 %.1f ms%s）· 原图 %dx%d → letterbox 480×480 → raw 28×4725 → NMS 0.45 → 原图坐标 · 平均置信 %.2f",
                                total, pre, fwd, post, load, cached ? "，已缓存" : "，首次", fw, fh, o.optDouble("mean_conf", 0)));
                        statusText.setText("本机推理完成：" + SAMPLE_NAMES[idx] + " · 24 类家庭室内检测 · " + dets.length() + " 框（conf≥0.25，NMS 0.45）· 耗时 " + String.format(Locale.US, "%.1f", total) + " ms（墙钟 " + fms + " ms）· 非 live");
                    }
                    StringBuilder sb = new StringBuilder();
                    for (int k = 0; k < 24; k++) if (counts[k] > 0) sb.append(CLS_EN[k]).append("=").append(counts[k]).append(" ");
                    String engineTag = mUseCoco ? "coco320_allowlist24" : "zeroshot24_onnx";
                    AppLog.event("HOME_DET", "infer ok sample=" + idx + " engine=" + engineTag + " img=" + fw + "x" + fh + " n=" + dets.length() + " total_ms=" + String.format(Locale.US, "%.1f", total) + " fwd_ms=" + String.format(Locale.US, "%.1f", fwd) + " post_ms=" + String.format(Locale.US, "%.1f", post) + " load_ms=" + String.format(Locale.US, "%.1f", load) + " cached=" + cached + " mean_conf=" + String.format(Locale.US, "%.3f", o.optDouble("mean_conf", 0)) + " counts=" + sb);
                    AppLog.metric("home_det", "sample=" + idx + " · " + fw + "x" + fh + " · n=" + dets.length() + " · " + String.format(Locale.US, "%.1f", total) + " ms · " + sb);
                    Log.i(TAG, "HOME_DET_INFER_OK sample=" + idx + " engine=" + engineTag + " n=" + dets.length() + " ms=" + String.format(Locale.US, "%.1f", total) + " " + sb);
                } catch (Throwable t) {
                    Log.e(TAG, "HOME_DET_POST_FAIL", t); statusText.setText("结果渲染失败：" + t); AppLog.event("HOME_DET", "post FAILED " + t);
                }
            } });
        } });
    }

    private Bitmap drawDetections(Bitmap src, List<RectF> rects, List<Integer> cls, List<Float> scores) {
        Bitmap bmp = src.copy(Bitmap.Config.ARGB_8888, true);
        Canvas cv = new Canvas(bmp);
        float w = bmp.getWidth();
        float k = Math.max(1f, w / 640f);
        Paint box = new Paint(Paint.ANTI_ALIAS_FLAG); box.setStyle(Paint.Style.STROKE); box.setStrokeWidth(2.5f * k);
        Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG); fill.setStyle(Paint.Style.FILL);
        Paint txt = new Paint(Paint.ANTI_ALIAS_FLAG); txt.setTypeface(Typeface.DEFAULT_BOLD); txt.setTextSize(13.5f * k);
        for (int i = 0; i < rects.size(); i++) {
            RectF r = rects.get(i); int c = cls.get(i); int col = Color.parseColor(CLS_HEX[c]);
            box.setColor(col); cv.drawRect(r, box);
            String label = CLS_ZH[c] + " " + String.format(Locale.US, "%.2f", scores.get(i));
            float tw = txt.measureText(label); float bh = 18f * k;
            float ty = r.top - bh - 2f * k; if (ty < 2f) ty = r.top + 2f * k;
            float tx = r.left; if (tx + tw + 8f * k > w) tx = Math.max(2f, w - tw - 8f * k);
            fill.setColor(0xCC000000); cv.drawRect(tx, ty, tx + tw + 8f * k, ty + bh, fill);
            txt.setColor(col); cv.drawText(label, tx + 4f * k, ty + 14f * k, txt);
        }
        return bmp;
    }

    private static int labelIndexEn(String en) {
        if (en == null) return -1;
        String k = en.trim().toLowerCase(Locale.US);
        for (int i = 0; i < CLS_EN.length; i++) if (CLS_EN[i].equals(k)) return i;
        return -1;
    }

    private CharSequence buildLegend(int[] cnt, int total, String confLabel) {
        SpannableStringBuilder sb = new SpannableStringBuilder();
        int kinds = 0; for (int k = 0; k < 24; k++) if (cnt[k] > 0) kinds++;
        sb.append("检测结果（" + confLabel + ", NMS IoU 0.45）：共 " + total + " 框 · " + kinds + " 类\n");
        for (int k = 0; k < 24; k++) {
            if (cnt[k] <= 0) continue;
            String sw = "■ ";
            int st = sb.length(); sb.append(sw); sb.setSpan(new ForegroundColorSpan(Color.parseColor(CLS_HEX[k])), st, sb.length(), Spanned.SPAN_EXCLUSIVE_EXCLUSIVE);
            sb.append(String.format(Locale.US, "%s %s  %d 框\n", CLS_ZH[k], CLS_EN[k], cnt[k]));
        }
        if (total == 0) sb.append("未检出 24 类目标（可换样例/调阈值；仅 5 张 held-out 样例）");
        return sb;
    }

    @Override protected void onDestroy() { try { exec.shutdownNow(); } catch (Throwable ignored) {} try { if (mCoco != null) mCoco.close(); } catch (Throwable ignored) {} super.onDestroy(); }
}
