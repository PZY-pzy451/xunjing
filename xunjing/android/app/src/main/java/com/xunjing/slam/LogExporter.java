package com.xunjing.slam;

import android.app.Activity;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.Context;
import android.content.Intent;
import android.net.Uri;
import android.os.Build;
import android.util.DisplayMetrics;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/**
 * v4.1 log package exporter: builds a shareable ZIP with events.log, recent session logs,
 * diagnostics.txt, device.json, crash.log (if any) and README.txt.  Sharing uses the app's
 * existing read-only FileProvider with a temporary read grant; no storage permission needed.
 */
public final class LogExporter {
    private static final String TAG = "LogExporter";
    public static final String ZIP_PREFIX = "xunjing-logs-";

    private LogExporter() {}

    public static String deviceJson(Context ctx) {
        JSONObject d = new JSONObject();
        try {
            d.put("manufacturer", Build.MANUFACTURER); d.put("brand", Build.BRAND); d.put("model", Build.MODEL);
            d.put("device", Build.DEVICE); d.put("hardware", Build.HARDWARE); d.put("product", Build.PRODUCT);
            d.put("android_release", Build.VERSION.RELEASE); d.put("sdk_int", Build.VERSION.SDK_INT);
            d.put("abis", new JSONArray(java.util.Arrays.asList(Build.SUPPORTED_ABIS)));
            d.put("app_version", BuildConfig.VERSION_NAME); d.put("app_version_code", BuildConfig.VERSION_CODE);
            d.put("package", ctx.getPackageName());
            d.put("locale", Locale.getDefault().toString());
            d.put("timezone", java.util.TimeZone.getDefault().getID());
            d.put("wall_time", new SimpleDateFormat("yyyy-MM-dd HH:mm:ss Z", Locale.US).format(new Date()));
            d.put("available_processors", Runtime.getRuntime().availableProcessors());
            try {
                DisplayMetrics dm = ctx.getResources().getDisplayMetrics();
                d.put("screen_px", dm.widthPixels + "x" + dm.heightPixels); d.put("density_dpi", dm.densityDpi);
            } catch (Throwable ignored) {}
            try {
                File ext = ctx.getExternalFilesDir(null);
                d.put("external_files_dir", ext == null ? "-" : ext.getAbsolutePath());
                d.put("external_files_free_mb", ext == null ? -1 : ext.getUsableSpace() / 1048576L);
                d.put("external_files_total_mb", ext == null ? -1 : ext.getTotalSpace() / 1048576L);
            } catch (Throwable ignored) {}
            try {
                Runtime rt = Runtime.getRuntime();
                d.put("java_heap_max_kb", rt.maxMemory() / 1024L); d.put("java_heap_used_kb", (rt.totalMemory() - rt.freeMemory()) / 1024L);
            } catch (Throwable ignored) {}
            d.put("log_session_file", AppLog.sessionName(ctx));
            d.put("log_session_bytes", AppLog.sessionBytes(ctx));
            d.put("log_sessions", AppLog.sessionCount(ctx));
            d.put("crash_logs", AppLog.crashCount(ctx));
        } catch (Throwable t) { try { d.put("error", t.toString()); } catch (Throwable ignored) {} }
        return pretty(d);
    }

    private static String pretty(JSONObject o) { try { return o.toString(2); } catch (Throwable t) { return o.toString(); } }

    /** Current diagnostics text (engine/camera/calibration/metrics/recent maps/dense summary + recent events). */
    public static String buildDiagnostics(Context ctx) {
        StringBuilder b = new StringBuilder();
        b.append("寻径 · 单目 SLAM — 日志与诊断快照\n");
        b.append("生成时间: ").append(new SimpleDateFormat("yyyy-MM-dd HH:mm:ss Z", Locale.US).format(new Date())).append("\n");
        b.append("版本: ").append(BuildConfig.VERSION_NAME).append(" (").append(BuildConfig.VERSION_CODE).append(")\n");
        b.append("设备: ").append(Build.MANUFACTURER).append(" ").append(Build.MODEL).append(" / Android ").append(Build.VERSION.RELEASE).append(" API ").append(Build.VERSION.SDK_INT).append(" / ").append(java.util.Arrays.toString(Build.SUPPORTED_ABIS)).append("\n");
        b.append("当前自动日志: ").append(AppLog.sessionName(ctx)).append(" · ").append(AppLog.sessionBytes(ctx) / 1024.0).append(" KB · 会话数 ").append(AppLog.sessionCount(ctx)).append(" · 崩溃日志 ").append(AppLog.crashCount(ctx)).append("\n\n");
        b.append("== 运行指标（来自 App 内存快照；手机端实时值，非真机 GPU 基准）==\n");
        Map<String, String> m = AppLog.metrics();
        if (m.isEmpty()) b.append("(暂无指标；扫描/回放/打开页面后自动写入)\n");
        for (String k : new java.util.TreeSet<>(m.keySet())) b.append(k).append(": ").append(m.get(k)).append("\n");
        b.append("\n== 已保存地图（最近 6 个）==\n");
        try {
            List<MonoMapStore.Summary> maps = MonoMapStore.listMaps(ctx);
            if (maps.isEmpty()) b.append("(无已保存地图)\n");
            for (int i = 0; i < maps.size() && i < 6; i++) {
                MonoMapStore.Summary s = maps.get(i);
                JSONObject k = DenseMapStore.keyframeInfo(ctx, s.id);
                b.append("- ").append(s.id).append(" · ").append(s.name).append(" · 点 ").append(s.mapPointCount).append(" · 位姿 ").append(s.trajectoryCount).append(" · 对象 ").append(s.objectCount).append(" · 关键帧 ").append(k.optInt("images_on_disk", 0)).append(" · calib ").append(s.calibrationId).append("\n");
            }
        } catch (Throwable t) { b.append("(读取地图摘要失败: ").append(t).append(")\n"); }
        b.append("\n== 稠密地图 ==\n");
        try {
            b.append("内置 DEMO: ").append(DenseMapStore.hasBuiltin(ctx) ? "有 (assets/mono/dense)" : "无").append("\n");
            List<DenseMapStore.Entry> es = DenseMapStore.list(ctx);
            for (int i = 0; i < es.size() && i < 6; i++) { DenseMapStore.Entry e = es.get(i); b.append("- ").append(e.id).append(" · ").append(e.name).append(" · V=").append(e.vertices).append(" T=").append(e.triangles).append(" P=").append(e.points).append(" · builtin=").append(e.builtin).append("\n"); }
        } catch (Throwable t) { b.append("(读取稠密列表失败: ").append(t).append(")\n"); }
        b.append("\n== 本机重建（on-device）==\n").append(OnDeviceDenseJob.snapshotForDiagnostics(ctx));
        b.append("\n== 日志文件 ==\n");
        try { for (File f : AppLog.sessionFiles(ctx)) { if (b.length() > 30000) break; b.append("- ").append(f.getName()).append(" · ").append(f.length()).append(" B\n"); } } catch (Throwable ignored) {}
        b.append("\n== 最近事件（当前会话末尾 60 行）==\n");
        List<String> lines = AppLog.recent(60);
        if (lines.isEmpty()) b.append("(暂无事件)\n");
        for (String l : lines) b.append(l).append("\n");
        return b.toString();
    }

    /** Export event/diagnostic/device/crash ZIP to external-files/logs/exports/ and return it. */
    public static File exportZip(Context ctx) {
        AppLog.init(ctx);
        AppLog.event("LOG", "export log package requested");
        File dir = new File(AppLog.logDir(ctx), "exports");
        if (!dir.exists()) dir.mkdirs();
        String nm = ZIP_PREFIX + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".zip";
        File zip = new File(dir, nm); int suffix = 2;
        while (zip.exists()) { zip = new File(dir, ZIP_PREFIX + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + "_" + suffix + ".zip"); suffix++; }
        File tmp = new File(zip.getAbsolutePath() + ".tmp");
        try {
            try (ZipOutputStream z = new ZipOutputStream(new FileOutputStream(tmp))) {
                add(z, "events.log", AppLog.readCurrent(ctx));
                List<File> sessions = AppLog.sessionFiles(ctx);
                int n = 0;
                for (File sf : sessions) {
                    if (n >= 6) break;
                    if (sf.equals(AppLog.sessionFile(ctx))) continue;
                    add(z, "sessions/" + sf.getName(), AppLog.readTail(sf, 512 * 1024));
                    n++;
                }
                add(z, "diagnostics.txt", buildDiagnostics(ctx));
                add(z, "device.json", deviceJson(ctx));
                File crash = AppLog.latestCrash(ctx);
                add(z, "crash.log", crash != null ? AppLog.readTail(crash, 256 * 1024) : "（无崩溃记录）\n");
                add(z, "README.txt", "寻径 v4.1 日志包\n\n"
                        + "events.log       本次会话全部事件/性能摘要（自动日志）\n"
                        + "sessions/*.log   最近的历史会话（最多 6 个）\n"
                        + "diagnostics.txt  当前诊断文本：运行指标、已保存地图、稠密地图、最近事件\n"
                        + "device.json      设备/Android/ABI/屏幕/存储/版本等环境信息\n"
                        + "crash.log        最近崩溃堆栈（若无则注明）\n\n"
                        + "隐私：仅包含 App 运行事件、设备型号与 App 自己的文件清单；不采集照片/位置/麦克风，不联网。\n"
                        + "转发：在 App「日志与诊断」中经系统分享面板发送给 QQ/微信/文件等；也可 adb pull 本 ZIP。\n");
            }
            if (zip.exists()) zip.delete();
            if (!tmp.renameTo(zip)) { copy(tmp, zip); tmp.delete(); }
            Log.i(TAG, "LOG_ZIP_EXPORTED path=" + zip.getAbsolutePath() + " bytes=" + zip.length());
            return zip;
        } catch (Throwable t) {
            Log.e(TAG, "exportZip failed", t);
            tmp.delete();
            return null;
        }
    }

    private static void add(ZipOutputStream z, String name, String text) throws IOException {
        z.putNextEntry(new ZipEntry(name));
        z.write((text == null ? "" : text).getBytes(StandardCharsets.UTF_8));
        z.closeEntry();
    }
    private static void copy(File a, File b) throws IOException {
        try (FileInputStream in = new FileInputStream(a); FileOutputStream out = new FileOutputStream(b)) { byte[] buf = new byte[8192]; int r; while ((r = in.read(buf)) > 0) out.write(buf, 0, r); }
    }

    /** System share chooser for a ZIP file through FileProvider (ACTION_SEND application/zip). */
    public static void shareZip(Activity a, File zip) {
        try {
            Uri uri = XunjingFileProvider.uriForFile(a, zip);
            Intent send = new Intent(Intent.ACTION_SEND);
            send.setType("application/zip");
            send.putExtra(Intent.EXTRA_STREAM, uri);
            send.putExtra(Intent.EXTRA_SUBJECT, "寻径日志包 · " + zip.getName());
            send.setClipData(ClipData.newUri(a.getContentResolver(), "寻径日志包", uri));
            send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            AppLog.event("LOG", "share chooser opened uri=" + uri + " bytes=" + zip.length());
            a.startActivity(Intent.createChooser(send, "分享日志包 ZIP"));
        } catch (Throwable t) { Log.w(TAG, "shareZip: " + t); }
    }

    public static int zipEntryCount(File zip) {
        try (java.util.zip.ZipFile z = new java.util.zip.ZipFile(zip)) { return z.size(); } catch (Throwable t) { return -1; }
    }

    public static void copyTechnical(Context ctx, String text) {
        try {
            ClipboardManager cm = (ClipboardManager) ctx.getSystemService(Context.CLIPBOARD_SERVICE);
            cm.setPrimaryClip(ClipData.newPlainText("寻径技术信息", text));
            AppLog.event("LOG", "technical info copied chars=" + text.length());
        } catch (Throwable ignored) {}
    }

    /** Short human summary for LogDiagActivity. */
    public static String friendlySummary(Context ctx) {
        StringBuilder b = new StringBuilder();
        b.append("应用：").append(BuildConfig.VERSION_NAME).append(" (").append(BuildConfig.VERSION_CODE).append(")\n");
        b.append("设备：").append(Build.MANUFACTURER).append(" ").append(Build.MODEL).append(" · Android ").append(Build.VERSION.RELEASE).append(" (API ").append(Build.VERSION.SDK_INT).append(")\n");
        b.append("自动日志：").append(AppLog.sessionName(ctx)).append("\n");
        b.append("会话文件 ").append(AppLog.sessionCount(ctx)).append(" 个 · 崩溃日志 ").append(AppLog.crashCount(ctx)).append(" 个 · 本会话约 ").append(String.format(Locale.US, "%.1f", AppLog.sessionBytes(ctx) / 1024.0)).append(" KB\n");
        Map<String, String> m = AppLog.metrics();
        if (!m.isEmpty()) {
            b.append("最近状态：").append(m.containsKey("state") ? m.get("state") : "-").append("\n");
            b.append("相机/标定：").append(m.containsKey("camera") ? m.get("camera") : "-").append(" · ").append(m.containsKey("calibration") ? m.get("calibration") : "-").append("\n");
            if (m.containsKey("vo")) b.append("VO：").append(m.get("vo")).append("\n");
            if (m.containsKey("yolo")) b.append("识别：" ).append(m.get("yolo")).append("\n");
            if (m.containsKey("dense")) b.append("稠密：").append(m.get("dense")).append("\n");
            if (m.containsKey("ondevice")) b.append("本机重建：").append(m.get("ondevice")).append("\n");
        }
        try {
            List<MonoMapStore.Summary> maps = MonoMapStore.listMaps(ctx);
            b.append("已保存地图：").append(maps.size()).append(" 个");
            if (!maps.isEmpty()) b.append("（最近：").append(maps.get(0).id).append(" · ").append(maps.get(0).mapPointCount).append(" 点）");
            b.append("\n");
            List<DenseMapStore.Entry> es = DenseMapStore.list(ctx);
            b.append("稠密地图：").append(es.size()).append(" 个（内置 DEMO ").append(DenseMapStore.hasBuiltin(ctx) ? "有" : "无").append("）\n");
        } catch (Throwable t) { b.append("摘要读取失败：").append(t).append("\n"); }
        return b.toString();
    }
}
