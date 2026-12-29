package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Color;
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

import org.json.JSONObject;

import java.io.InputStream;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v6.0.0 (v8 label 实验 · 旧演示): on-device warehouse semantic segmentation demo (Isaac-trained UNet, 7 classes, 4.83 MB).
 * Built-in held-out Isaac test frames 085/092/099 -> OpenCV DNN CPU on device -> colour overlay + 7-class legend +
 * pixel proportions + real per-stage timing. Strictly a synthetic single-scene demo — NOT real-warehouse validated,
 * NOT live detection, NOT used for mapping/navigation safety.
 */
public final class WarehouseSemanticActivity extends Activity {
    private static final String TAG = "WarehouseSemantic";
    private static final String[] SAMPLE_ASSETS = {
            "warehouse_semantic/sample_000085.png",
            "warehouse_semantic/sample_000092.png",
            "warehouse_semantic/sample_000099.png"};
    private static final String[] SAMPLE_NAMES = {"样例 085（held-out test）", "样例 092（held-out test）", "样例 099（held-out test）"};
    private static final String[] CLS_ZH = {"地面", "墙", "天花板", "货架", "托盘", "纸箱", "其他"};
    private static final String[] CLS_EN = {"floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"};
    private static final String[] CLS_HEX = {"#8C7B6B", "#5B7DB1", "#B8C4D0", "#E08A2E", "#9C6B3C", "#F2D16B", "#A78BFA"};
    private static final int[] CLS_RGB = {0x8C7B6B, 0x5B7DB1, 0xB8C4D0, 0xE08A2E, 0x9C6B3C, 0xF2D16B, 0xA78BFA};

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService exec = Executors.newSingleThreadExecutor();
    private ImageView imageView;
    private TextView statusText, legendText, noteText, timingText;
    private Button btnOverlay;
    private final Button[] btnSamples = new Button[3];
    private int sampleIdx = 0;
    private boolean busy = false;
    private boolean showOverlay = true;
    private Bitmap origBmp, overlayBmp;
    private int imgW = 640, imgH = 480;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        setContentView(buildUi());
        AppLog.event("SEG", "open warehouse semantic page (on-device UNet 7-class; Isaac synthetic demo only)");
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
        TextView title = MonoUi.title(this, "仓库检测与分割", 16, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = MonoUi.dp(this, 8);
        tr.addView(title, tlp);
        root.addView(tr);

        TextView intro = MonoUi.text(this, "Isaac 合成仓库 · 本机离线推理。框为 YOLOv8n 四类检测，底色为 UNet 七类分割。样例来自同场景留出集，不能代表真实仓库。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, root, intro, 6);

        LinearLayout srow = new LinearLayout(this); srow.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < 3; i++) {
            final int idx = i;
            btnSamples[i] = MonoUi.small(this, "样例 " + (i == 0 ? "085" : i == 1 ? "092" : "099"));
            btnSamples[i].setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (!busy) runSample(idx); } });
            LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f);
            if (i > 0) lp.leftMargin = MonoUi.dp(this, 5);
            srow.addView(btnSamples[i], lp);
        }
        MonoUi.addTop(this, root, srow, 8);

        imageView = new ImageView(this);
        imageView.setScaleType(ImageView.ScaleType.FIT_CENTER);
        imageView.setBackgroundColor(Color.parseColor("#0B1A22"));
        imageView.setContentDescription("仓库语义分割叠加图");
        LinearLayout.LayoutParams ilp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, MonoUi.dp(this, 370));
        ilp.topMargin = MonoUi.dp(this, 8);
        root.addView(imageView, ilp);

        statusText = MonoUi.text(this, "准备中…", 10.5f, getColor(R.color.studio_teal), Typeface.DEFAULT);
        statusText.setLineSpacing(MonoUi.dp(this, 2), 1.1f);
        MonoUi.addTop(this, root, statusText, 6);

        btnOverlay = MonoUi.small(this, "显示：语义叠加（点此看原图）");
        btnOverlay.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            if (origBmp == null || overlayBmp == null) return;
            showOverlay = !showOverlay;
            imageView.setImageBitmap(showOverlay ? overlayBmp : origBmp);
            btnOverlay.setText(showOverlay ? "显示：语义叠加（点此看原图）" : "显示：原图（点此看语义叠加）");
        } });
        MonoUi.addTop(this, root, btnOverlay, 6);

        legendText = MonoUi.text(this, "7 类图例：地面 / 墙 / 天花板 / 货架 / 托盘 / 纸箱 / 其他（推理后显示每类占比）", 10.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        legendText.setLineSpacing(MonoUi.dp(this, 2), 1.12f);
        MonoUi.addTop(this, root, legendText, 8);

        timingText = MonoUi.text(this, "本机推理耗时：—", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, root, timingText, 4);
        VioGridPanel.attach(this, root);

        noteText = MonoUi.text(this,
                "模型：warehouse_unet_small.onnx（4.83 MB，7 类：地面/墙/天花板/货架/托盘/纸箱/其他；输入 RGB 320×240，输出 7×240×320 softmax）。\n"
                + "训练/测试：Isaac Sim P0 单场景合成 100 帧（train 70 / val 15 / test 15；RL annotator 语义，instance 0.473% 几何 gap-fill 不影响语义）；本页为 held-out test 帧 085/092/099（同场景后续帧，偏乐观，不代表真实仓库/新视角）。\n"
                + "同模型跨视角/OOD 实测（未再训练）：P0 test mIoU 0.9385 → seqC 新视角 0.7277 → seqD 反向 0.5352 → 新布局/外观 OOD 0.4836（大幅下降；seqD wall IoU .069、OOD wall .122/pallet .090）→ 不代表真实仓库/新视角/新布局泛化。\n"
                + "test 640×480：PyTorch mIoU 0.9385 / pixel acc 97.88%；host OpenCV 4.10 C++ 复算 mIoU 0.9358（argmax 与 PyTorch 一致 99.08%）；meta ORT 0.9372/97.86%。\n"
                + "限制：仅 Isaac 单场景合成域（无真实照片/无跨场景/无 cam1/无增强），真实仓库/仓库外未验证；纯单目 2D、无深度/多帧；检测框与分割独立推理，未做实例关联；不是 live 检测、不是建图语义、不用于导航安全。不把 v4 42,025V 语义 overlay 套到本页或 on-device/导入网格。",
                9f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        noteText.setLineSpacing(MonoUi.dp(this, 2), 1.14f);
        MonoUi.addTop(this, root, noteText, 8);
        return sv;
    }

    private void runSample(final int idx) {
        if (busy) return;
        busy = true; sampleIdx = idx; imageView.setImageDrawable(null); legendText.setText(""); timingText.setText("");
        for (int i = 0; i < 3; i++) btnSamples[i].setText((i == idx ? "● " : "") + "样例 " + (i == 0 ? "085" : i == 1 ? "092" : "099"));
        statusText.setText("正在加载内置样例并本机推理（OpenCV DNN CPU）… " + SAMPLE_NAMES[idx]);
        btnOverlay.setEnabled(false);
        final long tWall = System.currentTimeMillis();
        exec.execute(new Runnable() { @Override public void run() {
            WarehouseAudit audit = null; String err = null; byte[] ids = null; int[] pixels = null; Bitmap orig = null; String js = null; long ms = 0;
            try {
                android.content.res.AssetManager am = getAssets();
                InputStream is = am.open(SAMPLE_ASSETS[idx]);
                orig = BitmapFactory.decodeStream(is); is.close();
                if (orig == null) throw new IllegalStateException("decode sample failed");
                if (orig.getWidth() != 640 || orig.getHeight() != 480) orig = Bitmap.createScaledBitmap(orig, 640, 480, true);
                final int w = orig.getWidth(), h = orig.getHeight(); imgW = w; imgH = h;
                pixels = new int[w * h];
                orig.getPixels(pixels, 0, w, 0, 0, w, h);
                byte[] rgb = new byte[w * h * 3];
                for (int i = 0, n = w * h; i < n; i++) {
                    int p = pixels[i];
                    rgb[i * 3] = (byte) ((p >> 16) & 255); rgb[i * 3 + 1] = (byte) ((p >> 8) & 255); rgb[i * 3 + 2] = (byte) (p & 255);
                }
                java.io.File model = WarehouseSegmenter.modelFile(getApplicationContext());
                ids = new byte[w * h]; float[] prob = new float[7];
                long t0 = System.currentTimeMillis();
                js = WarehouseSegmenter.nativeSegment(model.getAbsolutePath(), rgb, w, h, ids, prob);
                ms = System.currentTimeMillis() - t0;
                JSONObject o = new JSONObject(js == null ? "{}" : js);
                if (!o.optBoolean("ok", false)) throw new IllegalStateException(o.optString("error", "native segment failed"));
                audit = new WarehouseAudit(getApplicationContext(), 85+idx*7, rgb, ids);
            } catch (Throwable t) {
                err = String.valueOf(t); Log.e(TAG, "SEG_INFER_FAIL", t);
            }
            final WarehouseAudit result = audit; final String ferr = err, fjs = js; final byte[] fids = ids; final int[] fpix = pixels; final Bitmap forig = orig; final long fms = ms;
            final int fw = imgW, fh = imgH;
            ui.post(new Runnable() { @Override public void run() {
                busy = false; btnOverlay.setEnabled(true);
                if (ferr != null || fids == null || fpix == null || forig == null) {
                    statusText.setText("本机推理失败：" + ferr);
                    timingText.setText("本机推理耗时：—");
                    AppLog.event("SEG", "infer FAILED sample=" + idx + " err=" + ferr);
                    Toast.makeText(WarehouseSemanticActivity.this, "本机推理失败：" + ferr, Toast.LENGTH_LONG).show();
                    return;
                }
                try {
                    origBmp = forig;
                    overlayBmp = buildOverlay(fpix, fids, fw, fh);
                    result.draw(overlayBmp);
                    showOverlay = true; imageView.setImageBitmap(overlayBmp);
                    btnOverlay.setText("显示：语义叠加（点此看原图）");
                    int[] cnt = new int[7]; for (byte b : fids) { int k = b & 255; if (k >= 0 && k < 7) cnt[k]++; }
                    legendText.setText(android.text.TextUtils.concat(result.caption, "\n", buildLegend(cnt, fw * fh)));
                    JSONObject o = new JSONObject(fjs == null ? "{}" : fjs);
                    double total = o.optDouble("ms_total", fms), pre = o.optDouble("pre_ms", 0), fwd = o.optDouble("forward_ms", 0), post = o.optDouble("post_ms", 0), load = o.optDouble("load_ms", 0);
                    boolean cached = o.optBoolean("cached", false);
                    timingText.setText(String.format(Locale.US,
                            "本机推理：总 %.1f ms（前处理 %.1f · DNN 前向 %.1f · 后处理 %.1f；模型加载 %.1f ms%s）· 640×480 → 320×240 → 640×480 · OpenCV 4.10 DNN CPU · 平均置信 %.3f",
                            total, pre, fwd, post, load, cached ? "，已缓存" : "，首次", o.optDouble("mean_conf", 0)));
                    statusText.setText("本机推理完成：" + SAMPLE_NAMES[idx] + " · 分割耗时 " + String.format(Locale.US, "%.1f", total) + " ms（墙钟 " + fms + " ms）· 非 live");
                    StringBuilder sb = new StringBuilder();
                    for (int k = 0; k < 7; k++) sb.append(String.format(Locale.US, "%s=%d(%.2f%%) ", CLS_EN[k], cnt[k], 100.0 * cnt[k] / (fw * fh)));
                    AppLog.event("SEG", "infer ok sample=" + idx + " img=" + fw + "x" + fh + " total_ms=" + String.format(Locale.US, "%.1f", total) + " fwd_ms=" + String.format(Locale.US, "%.1f", fwd) + " load_ms=" + String.format(Locale.US, "%.1f", load) + " cached=" + cached + " mean_conf=" + String.format(Locale.US, "%.3f", o.optDouble("mean_conf", 0)) + " pixels=" + sb);
                    AppLog.metric("warehouse_seg", "sample=" + idx + " · " + String.format(Locale.US, "%.1f", total) + " ms · " + sb);
                    Log.i(TAG, "SEG_INFER_OK sample=" + idx + " ms=" + String.format(Locale.US, "%.1f", total) + " " + sb);
                } catch (Throwable t) {
                    Log.e(TAG, "SEG_POST_FAIL", t); statusText.setText("结果渲染失败：" + t);
                    AppLog.event("SEG", "post FAILED " + t);
                }
            } });
        } });
    }

    private Bitmap buildOverlay(int[] pixels, byte[] ids, int w, int h) {
        int[] out = new int[w * h];
        for (int i = 0, n = w * h; i < n; i++) {
            int p = pixels[i]; int k = ids[i] & 255; if (k < 0 || k >= 7) k = 6;
            int cr = (CLS_RGB[k] >> 16) & 255, cg = (CLS_RGB[k] >> 8) & 255, cb = CLS_RGB[k] & 255;
            int r = ((p >> 16) & 255), g = ((p >> 8) & 255), b = (p & 255);
            r = (int) (0.45 * r + 0.55 * cr); g = (int) (0.45 * g + 0.55 * cg); b = (int) (0.45 * b + 0.55 * cb);
            out[i] = 0xFF000000 | (r << 16) | (g << 8) | b;
        }
        Bitmap bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888);
        bmp.setPixels(out, 0, w, 0, 0, w, h);
        return bmp;
    }

    private CharSequence buildLegend(int[] cnt, int total) {
        SpannableStringBuilder sb = new SpannableStringBuilder();
        for (int k = 0; k < 7; k++) {
            String sw = "■ ";
            int st = sb.length(); sb.append(sw); sb.setSpan(new ForegroundColorSpan(Color.parseColor(CLS_HEX[k])), st, sb.length(), Spanned.SPAN_EXCLUSIVE_EXCLUSIVE);
            sb.append(String.format(Locale.US, "%s %s  %.1f%%  (%d px)\n", CLS_ZH[k], CLS_EN[k], 100.0 * cnt[k] / total, cnt[k]));
        }
        return sb;
    }

    @Override protected void onDestroy() { try { exec.shutdownNow(); } catch (Throwable ignored) {} super.onDestroy(); }
}
