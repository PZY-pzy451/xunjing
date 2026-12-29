package com.xunjing.slam;

import android.content.Context;
import android.os.Build;
import android.os.Environment;
import android.util.Log;

import java.io.File;
import java.io.FileOutputStream;
import java.io.PrintWriter;
import java.io.StringWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * v4.1 automatic app log (thread-safe, app-private external storage, no extra permission).
 * Continuously appends to external-files/logs/session_&lt;yyyyMMdd_HHmmss&gt;.log; every key event
 * also goes to Logcat.  A size cap (2 MB/session) triggers a new session part; only the newest
 * 10 session logs and 8 exported ZIPs are kept so the log never grows without bound.
 * Human-facing pages never dump raw logs; LogDiagActivity shows a friendly summary and can
 * export/share a ZIP via LogExporter.
 */
public final class AppLog {
    private static final String TAG = "AppLog";
    private static final Object LOCK = new Object();
    private static final long MAX_SESSION_BYTES = 2L * 1024 * 1024;
    private static final int KEEP_SESSIONS = 10;
    private static final int KEEP_EXPORTS = 8;
    private static final SimpleDateFormat TS = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", Locale.US);
    private static final SimpleDateFormat NAME = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US);
    private static Context app;
    private static File logDir;
    private static File sessionFile;
    private static long sessionBytes = 0;
    private static int part = 1;
    private static String baseName = "";
    private static int lineCount = 0;
    private static boolean crashInstalled = false;
    private static final Map<String, String> METRICS = new ConcurrentHashMap<>();
    private static final List<String> RING = Collections.synchronizedList(new ArrayList<String>());
    private static final int RING_MAX = 260;

    private AppLog() {}

    public static void init(Context ctx) {
        if (ctx == null) return;
        synchronized (LOCK) {
            if (app == null) app = ctx.getApplicationContext();
            if (logDir == null) {
                File base = app.getExternalFilesDir(null);
                if (base == null) base = app.getFilesDir();
                logDir = new File(base, "logs");
                if (!logDir.exists()) logDir.mkdirs();
            }
            if (sessionFile == null || !sessionFile.exists()) startSessionLocked();
        }
    }

    private static void startSessionLocked() {
        if (logDir == null) return;
        baseName = "session_" + NAME.format(new Date());
        part = 1;
        sessionFile = new File(logDir, baseName + ".log");
        int k = 2;
        while (sessionFile.exists() && sessionFile.length() > 0 && k < 1000) { sessionFile = new File(logDir, baseName + "_p" + k + ".log"); k++; }
        sessionBytes = sessionFile.length();
        lineCount = 0;
        String head = "=== 寻径 AppLog session " + new Date().toString() + " ===\n"
                + "app=" + BuildConfig.VERSION_NAME + " (" + BuildConfig.VERSION_CODE + ") package=" + app.getPackageName() + "\n"
                + "device=" + Build.MANUFACTURER + " " + Build.MODEL + " / " + Build.DEVICE + " / " + Build.HARDWARE + " / Android " + Build.VERSION.RELEASE + " (API " + Build.VERSION.SDK_INT + ")\n"
                + "abi=" + java.util.Arrays.toString(Build.SUPPORTED_ABIS) + " locale=" + Locale.getDefault() + "\n"
                + "note=auto log; raw lines are for diagnostics; friendly UI is in 日志与诊断.\n";
        writeRawLocked(head);
        pruneLocked();
    }

    private static void writeRawLocked(String text) {
        if (sessionFile == null || logDir == null) return;
        try (FileOutputStream fos = new FileOutputStream(sessionFile, true)) {
            byte[] b = text.getBytes(StandardCharsets.UTF_8);
            fos.write(b); fos.flush();
            sessionBytes += b.length;
        } catch (Throwable t) { Log.w(TAG, "write failed: " + t); }
    }

    private static String stamp() { return TS.format(new Date()); }

    private static void appendLocked(String kind, String text) {
        if (app == null) return;
        init(app);
        if (sessionBytes > MAX_SESSION_BYTES) {
            startSessionLocked();
            writeRawLocked(stamp() + " | LOG | rotated to new session part (size cap " + (MAX_SESSION_BYTES / 1024) + " KB)\n");
        }
        String line = stamp() + " | " + kind + " | " + text + "\n";
        writeRawLocked(line);
        lineCount++;
        RING.add(line.trim());
        while (RING.size() > RING_MAX) RING.remove(0);
    }

    /** A key app event (state change, save, export, A*, dense load, error...). Also goes to Logcat. */
    public static void event(String category, String msg) {
        String s = (msg == null ? "" : msg);
        synchronized (LOCK) { appendLocked("EVT " + category, s.replace('\n', ' ')); }
        Log.i(TAG, category + " " + s);
    }

    /** Periodic lightweight performance summary (every ~5 s while scanning/replaying). */
    public static void perf(String msg) {
        synchronized (LOCK) { appendLocked("PERF", msg == null ? "" : msg.replace('\n', ' ')); }
        Log.i(TAG, "PERF " + msg);
    }

    public static void metric(String key, String value) { if (key != null) METRICS.put(key, value == null ? "" : value); }
    public static Map<String, String> metrics() { return METRICS; }
    public static String metric(String key) { return METRICS.get(key); }

    public static void installCrashHandler(Context ctx) {
        init(ctx);
        synchronized (LOCK) {
            if (crashInstalled) return;
            crashInstalled = true;
            final Thread.UncaughtExceptionHandler prev = Thread.getDefaultUncaughtExceptionHandler();
            Thread.setDefaultUncaughtExceptionHandler(new Thread.UncaughtExceptionHandler() {
                @Override public void uncaughtException(Thread t, Throwable e) {
                    try {
                        File dir = logDir != null ? logDir : new File(app.getFilesDir(), "logs");
                        if (!dir.exists()) dir.mkdirs();
                        File cf = new File(dir, "crash_" + NAME.format(new Date()) + ".log");
                        StringWriter sw = new StringWriter(); e.printStackTrace(new PrintWriter(sw));
                        String s = "=== crash " + new Date() + " ===\nthread=" + t.getName() + "\napp=" + BuildConfig.VERSION_NAME + "(" + BuildConfig.VERSION_CODE + ")\ndevice=" + Build.MANUFACTURER + " " + Build.MODEL + " Android " + Build.VERSION.RELEASE + " API " + Build.VERSION.SDK_INT + "\n" + sw;
                        try (FileOutputStream fos = new FileOutputStream(cf)) { fos.write(s.getBytes(StandardCharsets.UTF_8)); }
                        synchronized (LOCK) { appendLocked("CRASH", e.toString()); }
                    } catch (Throwable ignored) {}
                    if (prev != null) prev.uncaughtException(t, e);
                }
            });
        }
    }

    private static void pruneLocked() {
        try {
            File[] all = logDir.listFiles();
            if (all == null) return;
            List<File> sess = new ArrayList<>(); List<File> exports = new ArrayList<>();
            for (File f : all) {
                if (f.getName().startsWith("session_") && f.getName().endsWith(".log")) sess.add(f);
                if (f.getName().startsWith("xunjing-logs-") && f.getName().endsWith(".zip")) exports.add(f);
            }
            Collections.sort(sess, (a, b) -> Long.compare(b.lastModified(), a.lastModified()));
            for (int i = KEEP_SESSIONS; i < sess.size(); i++) sess.get(i).delete();
            Collections.sort(exports, (a, b) -> Long.compare(b.lastModified(), a.lastModified()));
            for (int i = KEEP_EXPORTS; i < exports.size(); i++) exports.get(i).delete();
        } catch (Throwable ignored) {}
    }

    public static File logDir(Context ctx) { init(ctx); return logDir; }
    public static File sessionFile(Context ctx) { init(ctx); return sessionFile; }
    public static String sessionName(Context ctx) { init(ctx); return sessionFile == null ? "-" : sessionFile.getName(); }
    public static long sessionBytes(Context ctx) { init(ctx); return sessionBytes; }
    public static int lineCount() { return lineCount; }
    public static int sessionCount(Context ctx) {
        init(ctx); File[] fs = logDir == null ? null : logDir.listFiles();
        int n = 0; if (fs != null) for (File f : fs) if (f.getName().startsWith("session_") && f.getName().endsWith(".log")) n++;
        return n;
    }
    public static int crashCount(Context ctx) {
        init(ctx); File[] fs = logDir == null ? null : logDir.listFiles();
        int n = 0; if (fs != null) for (File f : fs) if (f.getName().startsWith("crash_") && f.getName().endsWith(".log")) n++;
        return n;
    }
    public static File latestCrash(Context ctx) {
        init(ctx); File[] fs = logDir == null ? null : logDir.listFiles(); File best = null;
        if (fs != null) for (File f : fs) if (f.getName().startsWith("crash_") && f.getName().endsWith(".log") && (best == null || f.lastModified() > best.lastModified())) best = f;
        return best;
    }

    public static String readTail(File f, int maxChars) {
        if (f == null || !f.isFile()) return "";
        try {
            byte[] b = java.nio.file.Files.readAllBytes(f.toPath());
            String s = new String(b, StandardCharsets.UTF_8);
            return s.length() <= maxChars ? s : s.substring(s.length() - maxChars);
        } catch (Throwable t) { return ""; }
    }

    /** Last n raw lines of the current session (for LogDiagActivity; not shown on main screen). */
    public static List<String> recent(int n) {
        synchronized (LOCK) {
            int from = Math.max(0, RING.size() - Math.max(0, n));
            return new ArrayList<>(RING.subList(from, RING.size()));
        }
    }

    public static String readCurrent(Context ctx) {
        init(ctx);
        synchronized (LOCK) { return readTail(sessionFile, 512 * 1024); }
    }

    /** List newest session logs first (for export). */
    public static List<File> sessionFiles(Context ctx) {
        init(ctx); List<File> out = new ArrayList<>();
        File[] fs = logDir == null ? null : logDir.listFiles();
        if (fs != null) for (File f : fs) if (f.getName().startsWith("session_") && f.getName().endsWith(".log")) out.add(f);
        Collections.sort(out, (a, b) -> Long.compare(b.lastModified(), a.lastModified()));
        return out;
    }
}
