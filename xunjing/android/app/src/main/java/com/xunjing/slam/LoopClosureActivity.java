package com.xunjing.slam;

import android.app.Activity;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v17.0.0 "回环优化（离线·实验）": runs the OFFLINE C++17 loop-closure post-processing library
 * (mono_vo_loop_closure 2.2.0-cpp, task-53/72) on the phone for a host EuRoC-600 demo package
 * pushed into app external files dir `loop_closure_demo/`.
 *
 * OFFLINE / EXPERIMENTAL DEMO ONLY: input is the external host600 four-file package, NOT the
 * current replay/scan map; it is NOT online, does NOT update map points, does NOT feed back into
 * VO/SLAM, does NOT modify calibration profiles and does NOT run on the camera path. No GT is
 * read and no ATE is computed on device (only the C++ result fields are reported).
 */
public final class LoopClosureActivity extends Activity {
    private static final String TAG = "LoopClosure";
    private static final String[] INPUTS = {"loop_db.bin", "frames.csv", "trajectory_tum.txt", "calib_used.json"};
    private static final long TIMEOUT_WARN_MS = 180000L;
    // host reference (task-53/72; same demo package, host CPU) -- comparison only, never displayed as on-device result
    private static final int H_LOOPS = 27, H_ROWS = 556, H_TRACKED = 95, H_DB_KFS = 98, H_CAND = 2603, H_VER = 47;
    private static final double H_S1 = 0.9255775543, H_S2 = 1.73700953, H_CB = 2.030398884, H_CA = 0.6239106935, H_RT_MS = 25358.89567;

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService exec = Executors.newSingleThreadExecutor();
    private File demoDir, outDir, exportDir;
    private ScrollView scroll;
    private LinearLayout runCard;
    private TextView inputText, statusText, resultText, loopsText, pathText, expectedText, versionText;
    private Button runBtn, exportBtn, refreshBtn;
    private boolean busy = false, resultReady = false, inputReady = false;
    private long runStart = 0L;
    private int runSeq = 0;
    private String lastOut = null;
    private final Runnable ticker = new Runnable() {
        @Override public void run() {
            if (!busy) return;
            long sec = (SystemClock.elapsedRealtime() - runStart) / 1000L;
            String s = "运行中… 已 " + sec + " s（后台线程；host 参考 25.4 s；AVD 可能 40–120 s+；请保持前台，勿杀进程/勿返回）";
            if (SystemClock.elapsedRealtime() - runStart > TIMEOUT_WARN_MS) s += "\n⚠ 已超过 180 s 超时提示：仍等待 C++ 返回；不会伪造结果（如持续不返回可记录为超时/失败）";
            if (statusText != null) statusText.setText(s);
            ui.postDelayed(this, 500L);
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        AppLog.init(this); AppLog.installCrashHandler(this);
        demoDir = new File(getExternalFilesDir(null), "loop_closure_demo");
        outDir = new File(getExternalFilesDir(null), "loop_closure_out");
        exportDir = new File(getExternalFilesDir(null), "loop_closure_export");
        AppLog.event("LOOPC", "open loop closure page demo_dir=" + demoDir.getAbsolutePath() + " (offline demo; not current map/online; no GT/ATE)");
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        setContentView(buildUi());
        refreshInputs();
        refreshOutputs();
    }

    @Override protected void onDestroy() {
        busy = false; ui.removeCallbacksAndMessages(null);
        super.onDestroy();
    }

    private int dp(int v) { return MonoUi.dp(this, v); }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackground(MonoUi.gradientBg());
        scroll = new ScrollView(this); scroll.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setPadding(dp(12), dp(10), dp(12), dp(28));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(back);
        top.addView(MonoUi.title(this, "回环优化（离线·实验）", 19, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        refreshBtn = MonoUi.small(this, "刷新"); refreshBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshInputs(); refreshOutputs(); } });
        top.addView(refreshBtn);
        c.addView(top);

        // intro + hard boundaries
        LinearLayout icard = MonoUi.card(this);
        icard.addView(MonoUi.bold(this, "离线后处理 DEMO · host600 四件套 → 本机 C++17 回环", 12, getColor(R.color.studio_teal)));
        TextView intro = MonoUi.text(this, "本页在手机本机真跑 C++17 回环后处理库（mono_vo_loop_closure 2.2.0-cpp：候选过滤 → ORB 匹配 + PnP-RANSAC/LM 验证 → 跨段 Sim3 → 6-DoF 位姿图 GN → 轨迹修正），输入是**外部 push 的 host EuRoC 600 demo 包**（loop_closure_demo/：loop_db.bin 5.185MB + frames.csv + trajectory_tum.txt + calib_used.json）。\n⚠ 仅离线实验 DEMO：**不是当前回放/扫描地图、不在线、不回灌 VO、不更新地图点/不写标定 profile**；无 GT，**不算 ATE**；AVD/合成数据非真机；Mi8SE/arm64 运行未测。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        intro.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, icard, intro, 4);
        versionText = MonoUi.text(this, "", 8.6f, getColor(R.color.studio_dim), Typeface.MONOSPACE); versionText.setTextIsSelectable(true); MonoUi.addTop(this, icard, versionText, 4);
        MonoUi.addTop(this, c, icard, 8);

        // input card
        LinearLayout inCard = MonoUi.card(this);
        inCard.addView(MonoUi.bold(this, "输入包 · app 外部目录 loop_closure_demo/", 12, getColor(R.color.studio_teal)));
        inputText = MonoUi.text(this, "检查中…", 9.6f, getColor(R.color.studio_text), Typeface.MONOSPACE); inputText.setTextIsSelectable(true); inputText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, inCard, inputText, 4);
        Button reIn = MonoUi.small(this, "刷新输入状态"); reIn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refreshInputs(); } });
        MonoUi.addTop(this, inCard, reIn, 6);
        MonoUi.addTop(this, c, inCard, 8);

        // host reference card
        LinearLayout hcard = MonoUi.card(this);
        hcard.addView(MonoUi.bold(this, "host 参考（task-53/72，同 demo 包；仅对照，非本机结果）", 12, getColor(R.color.studio_teal)));
        expectedText = MonoUi.text(this, "host600：27 loops（accepted）/ 候选 2603 / 验证 47 / tracked 95 / loop_db_kfs 98\nseg1→0 scale 0.9256 · seg2→0 1.7370（seg0=1.0）\npose graph：nodes 95 / odom 92 / loop 27；GN cost 2.0304 → 0.6239；optimized=true\ncorrected trajectory：556 行；host 耗时 25.4 s（i7/桌面 CPU；AVD 更慢，仅参考）。", 9.3f, getColor(R.color.studio_muted), Typeface.MONOSPACE);
        expectedText.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, hcard, expectedText, 4);
        MonoUi.addTop(this, c, hcard, 8);

        // run + result card
        runCard = MonoUi.card(this);
        runCard.addView(MonoUi.bold(this, "本机运行（on-device C++ · 后台线程）", 12, getColor(R.color.studio_teal)));
        runBtn = MonoUi.pill(this, "▶ 运行回环优化（离线 demo）", true);
        runBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runLoop(); } });
        MonoUi.addTop(this, runCard, runBtn, 6);
        statusText = MonoUi.text(this, "就绪：检查输入包后点「运行回环优化」。不会修改当前地图/标定 profile，也不会读取 GT。", 9.5f, getColor(R.color.studio_text), Typeface.DEFAULT);
        statusText.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, runCard, statusText, 5);
        resultText = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        resultText.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, runCard, resultText, 6);
        loopsText = MonoUi.text(this, "", 8.6f, getColor(R.color.studio_text), Typeface.MONOSPACE);
        loopsText.setTextIsSelectable(true); loopsText.setLineSpacing(dp(1), 1.1f); MonoUi.addTop(this, runCard, loopsText, 6);
        exportBtn = MonoUi.pill(this, "导出结果到 app files（loopclosure_result.json + corrected_trajectory_tum.txt）", false);
        exportBtn.setEnabled(false); exportBtn.setAlpha(0.45f);
        exportBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (resultReady) { copyExports(); toast("已导出到 " + exportDir.getAbsolutePath()); } else toast("还没有本机结果，请先运行"); } });
        MonoUi.addTop(this, runCard, exportBtn, 6);
        pathText = MonoUi.text(this, "", 8.4f, getColor(R.color.studio_dim), Typeface.MONOSPACE);
        pathText.setTextIsSelectable(true); pathText.setLineSpacing(dp(1), 1.1f); MonoUi.addTop(this, runCard, pathText, 5);
        MonoUi.addTop(this, c, runCard, 8);

        // limits / provenance card
        LinearLayout lcard = MonoUi.card(this);
        lcard.addView(MonoUi.bold(this, "边界与说明", 12, getColor(R.color.studio_teal)));
        TextView lim = MonoUi.text(this, "• 输入仅外部 push 的 host600 demo 四件套（`loop_closure_demo/`）；结果输出到 `loop_closure_out/`，导出到 `loop_closure_export/`（app 外部 files 目录，可 adb pull）。\n• **离线后处理/实验**：不是当前扫描或回放地图，不参与在线建图/重定位/回环；不更新地图点；不回灌 VO/SLAM；不写/不读标定 profile；不驱动设备。\n• **无 GT**：不计算 ATE/RPE，不宣称精度/定位提升；仅报告 C++ 返回的 loops / scales / pose-graph cost / corrected rows / 耗时，并与 host 同包参考对照。\n• 仅内置 host EuRoC 600 合成 demo（56.8m 轨迹 2 段+回环）；AVD x86_64 实测；**物理 Mi8SE/真机、arm64 运行、其他数据集未测**；AVD 耗时受 CPU/调度影响，非真机性能结论。\n• 若缺文件/坏 DB/C++ 失败：显示可读原因，不产生假结果。", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
        lim.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, lcard, lim, 4);
        MonoUi.addTop(this, c, lcard, 8);

        scroll.addView(c);
        root.addView(scroll, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) { scroll.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom()); return in; }
        });
        return root;
    }

    private void refreshInputs() {
        try {
            StringBuilder sb = new StringBuilder();
            int have = 0;
            for (String n : INPUTS) {
                File f = new File(demoDir, n);
                boolean ok = f.isFile() && f.length() > 0;
                if (ok) have++;
                sb.append(ok ? "✓ " : "✗ ").append(n).append("  ").append(ok ? human(f.length()) + " (" + f.length() + " B)" : "缺失").append("\n");
            }
            inputReady = have == INPUTS.length;
            sb.append("目录: ").append(demoDir.getAbsolutePath()).append("\n");
            sb.append(inputReady ? "输入就绪 " + have + "/4 → 可运行本机 C++（不会读取 GT/当前地图）" : "缺少 " + (INPUTS.length - have) + " 个文件：请 adb push 四件套到上述目录");
            inputText.setText(sb.toString());
            inputText.setTextColor(inputReady ? Color.parseColor("#34D399") : Color.parseColor("#FFB27A"));
            if (runBtn != null) { boolean en = inputReady && !busy; runBtn.setEnabled(en); runBtn.setAlpha(en ? 1f : 0.45f); }
        } catch (Throwable t) { Log.w(TAG, "refreshInputs: " + t); }
    }

    private void refreshOutputs() {
        try {
            String v = "JNI: " + LoopClosureNative.nativeVersion();
            versionText.setText(v + "\nout: " + outDir.getAbsolutePath() + "\nexport: " + exportDir.getAbsolutePath());
            if (!busy) {
                File r = new File(exportDir, "loopclosure_result.json");
                if (!resultReady && r.isFile() && r.length() > 0) {
                    pathText.setText("已有上次导出（未在本页重跑）:\n" + r.getAbsolutePath() + " (" + r.length() + " B)\n" + new File(exportDir, "corrected_trajectory_tum.txt").getAbsolutePath());
                }
            }
        } catch (Throwable t) { versionText.setText("JNI 加载/版本异常: " + t); }
    }

    private void runLoop() {
        if (busy) return;
        refreshInputs();
        if (!inputReady) { statusText.setText("无法运行：输入四件套不完整（见上方输入包状态）。请先 adb push loop_db.bin/frames.csv/trajectory_tum.txt/calib_used.json 到 loop_closure_demo/。"); return; }
        busy = true; resultReady = false; lastOut = null; runStart = SystemClock.elapsedRealtime(); final int seq = ++runSeq;
        runBtn.setEnabled(false); runBtn.setAlpha(0.45f); exportBtn.setEnabled(false); exportBtn.setAlpha(0.45f);
        statusText.setText("运行中… 0 s（后台线程；host 参考 25.4 s；AVD 可能 40–120 s+；请保持前台）");
        resultText.setText(""); loopsText.setText(""); pathText.setText("");
        AppLog.event("LOOPC", "RUN_START demo_dir=" + demoDir.getAbsolutePath() + " out_dir=" + outDir.getAbsolutePath() + " (offline; background C++ JNI; input=push loop_closure_demo four files)");
        Log.i(TAG, "LOOPC_START demo_dir=" + demoDir.getAbsolutePath() + " out_dir=" + outDir.getAbsolutePath());
        ui.post(ticker);
        final File dd = demoDir, od = outDir;
        exec.execute(new Runnable() { @Override public void run() {
            String out = null; String ex = null;
            try { out = LoopClosureNative.nativeRunLoopClosure(dd.getAbsolutePath(), od.getAbsolutePath()); }
            catch (Throwable t) { ex = t.toString(); }
            long wall = SystemClock.elapsedRealtime() - runStart;
            final String fout = out, fex = ex; final long fwall = wall;
            ui.post(new Runnable() { @Override public void run() { if (seq == runSeq) finishRun(fout, fex, fwall); } });
        } });
    }

    private void finishRun(String out, String ex, long wallMs) {
        busy = false; ui.removeCallbacks(ticker);
        long sec = wallMs / 1000L;
        JSONObject j = null; String err = null;
        if (out != null && out.trim().length() > 0) { try { j = new JSONObject(out); } catch (Throwable t) { err = "JNI 返回 JSON 解析失败: " + t; } }
        else err = ex != null ? ex : "native 返回空结果";
        if (err == null && j != null && !j.optBoolean("ok", false)) err = j.optString("error", "未知错误（C++ 返回 ok=false）");
        if (err != null || j == null) {
            statusText.setText("❌ 运行失败（" + sec + " s）：" + err + "\n未产生 on-device 结果；不伪造。请检查 loop_closure_demo/ 四件套（loop_db.bin 应为 5,185,000 B 且 magic=MOEV2LOP；frames/trajectory/calib 完整）。");
            resultText.setText(""); loopsText.setText(""); pathText.setText("");
            runBtn.setEnabled(inputReady); runBtn.setAlpha(inputReady ? 1f : 0.45f);
            Log.w(TAG, "LOOPC_FAIL elapsed_s=" + sec + " error=" + err);
            AppLog.event("LOOPC", "RUN_FAIL elapsed_s=" + sec + " error=" + err);
            return;
        }
        try {
            renderResult(j, wallMs);
            resultReady = true;
            runBtn.setEnabled(true); runBtn.setAlpha(1f);
            copyExports();
            try { WorldStore.onLoopCompleted(getApplicationContext(), j); } catch (Throwable t) { Log.w(TAG, "world loop demo: " + t); }
            scroll.post(new Runnable() { @Override public void run() { try { scroll.smoothScrollTo(0, Math.max(0, runCard.getTop() - dp(8))); } catch (Throwable ignored) {} } });
        } catch (Throwable t) {
            statusText.setText("❌ 结果渲染异常：" + t);
            Log.w(TAG, "LOOPC_RENDER_FAIL " + t);
            AppLog.event("LOOPC", "RENDER_FAIL " + t);
        }
    }

    private void renderResult(JSONObject j, long wallMs) throws Exception {
        int loops = j.optInt("accepted_loops", -1), cand = j.optInt("candidate_pairs", -1), ver = j.optInt("verified_pairs", -1);
        int tracked = j.optInt("tracked_kfs", -1), dbk = j.optInt("loop_db_kfs", -1), rows = j.optInt("corrected_rows", -1);
        double rt = j.optDouble("runtime_ms", 0.0), wl = j.optDouble("wall_ms", wallMs);
        double cb = j.optDouble("graph_cost_before", 0.0), ca = j.optDouble("graph_cost_after", 0.0);
        int nodes = j.optInt("graph_nodes", -1), odom = j.optInt("odom_edges", -1), ledges = j.optInt("loop_edges", -1);
        boolean opt = j.optBoolean("optimized", false);
        int gnIters = -1;
        try { JSONObject inner = new JSONObject(j.optString("result_json", "{}")); JSONObject pg = inner.optJSONObject("pose_graph"); if (pg != null) gnIters = pg.optInt("gn_iterations", -1); } catch (Throwable ignored) {}
        JSONObject sc = j.optJSONObject("segment_scale_to_ref0");
        double s0 = sc == null ? 1.0 : sc.optDouble("0", 1.0), s1 = sc == null ? 0.0 : sc.optDouble("1", 0.0), s2 = sc == null ? 0.0 : sc.optDouble("2", 0.0);
        boolean match = loops == H_LOOPS && rows == H_ROWS && tracked == H_TRACKED && dbk == H_DB_KFS && cand == H_CAND && ver == H_VER
                && Math.abs(s1 - H_S1) < 1e-4 && Math.abs(s2 - H_S2) < 1e-4 && Math.abs(cb - H_CB) < 1e-5 && Math.abs(ca - H_CA) < 1e-5 && opt;
        String summary = String.format(Locale.US,
                "✅ 本机 on-device C++ 回环完成（真实运行，非示例/非 host 复制）\n" +
                "loops: %d（accepted）/ candidate %d / verified %d / tracked %d / loop_db_kfs %d\n" +
                "segment scale→ref0: seg1 %.4f · seg2 %.4f（seg0 %.4f）\n" +
                "pose graph: nodes %d / odom %d / loop %d / optimized %s / GN iter %s\n" +
                "GN cost: %.4f → %.4f（下降 %.1f%%）\n" +
                "corrected trajectory: %d 行\n" +
                "耗时: runtime_ms %.1f ms（%.1f s；C++ 内部）· wall %.1f s（含 JNI/IO）\n" +
                "对照 host 同包参考：27 loops / 0.9256 / 1.7370 / 2.0304→0.6239 / 556 行 → %s\n" +
                "边界：仅离线 demo 后处理；非当前地图/不在线/不更新地图点/不回灌 VO；无 GT，不算 ATE。",
                loops, cand, ver, tracked, dbk, s1, s2, s0, nodes, odom, ledges, opt ? "true" : "false", gnIters >= 0 ? String.valueOf(gnIters) : "?", cb, ca, cb > 1e-12 ? (cb - ca) / cb * 100.0 : 0.0,
                rows, rt, rt / 1000.0, wl / 1000.0, match ? "一致" : "有差异（见上）");
        resultText.setText(summary);
        resultText.setTextColor(match ? Color.parseColor("#34D399") : Color.parseColor("#FFB27A"));
        // loop list summary (first 10 + note). The outer JNI response's C++ result.loops vector is
        // not populated by the library (the JSON writer uses its internal list), so fall back to
        // the full loopclosure_cpp.json text carried in result_json.
        JSONArray la = j.optJSONArray("loops");
        if (la == null || la.length() == 0) {
            try { JSONObject inner = new JSONObject(j.optString("result_json", "{}")); la = inner.optJSONArray("loops"); } catch (Throwable ignored) {}
        }
        StringBuilder lb = new StringBuilder();
        if (la != null) {
            for (int i = 0; i < la.length() && i < 10; i++) {
                JSONObject l = la.optJSONObject(i); if (l == null) continue;
                lb.append(String.format(Locale.US, "#%02d  f%d→f%d  seg%d→%d%s  m%d/inl%d (%.1f%%) rms %.2fpx\n",
                        i + 1, l.optInt("old_frame"), l.optInt("new_frame"), l.optInt("old_seg"), l.optInt("new_seg"),
                        l.optBoolean("cross_seg", false) ? " cross" : " same", l.optInt("matches"), l.optInt("inliers"),
                        l.optDouble("inlier_ratio", 0.0) * 100.0, l.optDouble("rms_px", 0.0)));
            }
            if (la.length() > 10) lb.append("… 共 ").append(la.length()).append(" 条 loop；完整列表见导出 loopclosure_result.json\n");
            else lb.append("共 ").append(la.length()).append(" 条 loop（完整列表见导出 loopclosure_result.json）\n");
        }
        loopsText.setText(lb.toString());
        statusText.setText(String.format(Locale.US, "完成：本机 C++ 返回 ok=true；耗时 runtime %.1f ms / wall %.1f s；与 host 参考 %s。", rt, wl / 1000.0, match ? "一致" : "有差异"));
        statusText.setTextColor(match ? Color.parseColor("#34D399") : Color.parseColor("#FFB27A"));
        lastOut = j.toString();
        String detail = String.format(Locale.US, "LOOPC_DONE ok=true loops=%d cand=%d verified=%d tracked=%d db_kfs=%d rows=%d runtime_ms=%.3f wall_ms=%.1f cost=%.9f->%.9f s1=%.10f s2=%.10f optimized=%s gn_iters=%d host_match=%s elapsed_s=%.2f",
                loops, cand, ver, tracked, dbk, rows, rt, wl, cb, ca, s1, s2, opt, gnIters, match, wl / 1000.0);
        Log.i(TAG, detail);
        AppLog.event("LOOPC", "RUN_DONE " + detail);
        AppLog.metric("loopclosure_last", summary.replace('\n', ' '));
    }

    private void copyExports() {
        try {
            exportDir.mkdirs();
            String[] src = {"loopclosure_cpp.json", "trajectory_tum.txt", "frames.csv", "calib_used.json"};
            String[] dst = {"loopclosure_result.json", "corrected_trajectory_tum.txt", "loopclosure_frames.csv", "loopclosure_calib_used.json"};
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < src.length; i++) {
                File a = new File(outDir, src[i]), b = new File(exportDir, dst[i]);
                if (!a.isFile()) continue;
                copyFile(a, b);
                sb.append("✓ ").append(b.getAbsolutePath()).append("  ").append(b.length()).append(" B\n");
            }
            File r = new File(exportDir, "loopclosure_result.json");
            sb.append("导出目录: ").append(exportDir.getAbsolutePath()).append("\n");
            sb.append("输出目录: ").append(outDir.getAbsolutePath()).append("\n");
            sb.append("输入目录: ").append(demoDir.getAbsolutePath()).append("\n");
            sb.append("导出含 loopclosure_result.json（C++ 完整 JSON）+ corrected_trajectory_tum.txt（556 行）+ frames/calib 副本；可 adb pull。\n");
            pathText.setText(sb.toString());
            exportBtn.setEnabled(true); exportBtn.setAlpha(1f);
            String l = "LOOPC_EXPORT export_dir=" + exportDir.getAbsolutePath() + " result=" + r.getAbsolutePath() + " result_bytes=" + r.length() + " corrected=" + new File(exportDir, "corrected_trajectory_tum.txt").getAbsolutePath() + " corrected_bytes=" + new File(exportDir, "corrected_trajectory_tum.txt").length();
            Log.i(TAG, l); AppLog.event("LOOPC", "EXPORT " + l);
        } catch (Throwable t) { Log.w(TAG, "copyExports: " + t); if (pathText != null) pathText.setText("导出异常: " + t); }
    }

    private static void copyFile(File a, File b) throws Exception {
        FileInputStream in = new FileInputStream(a); FileOutputStream out = new FileOutputStream(b);
        try { byte[] buf = new byte[65536]; int n; while ((n = in.read(buf)) > 0) out.write(buf, 0, n); out.flush(); }
        finally { try { in.close(); } catch (Throwable ignored) {} try { out.close(); } catch (Throwable ignored) {} }
    }
    private static String human(long b) {
        if (b >= 1024L * 1024L) return String.format(Locale.US, "%.2f MB", b / 1048576.0);
        if (b >= 1024L) return String.format(Locale.US, "%.1f KB", b / 1024.0);
        return b + " B";
    }
    private void toast(String s) { try { Toast.makeText(this, s, Toast.LENGTH_SHORT).show(); } catch (Throwable ignored) {} }
}
