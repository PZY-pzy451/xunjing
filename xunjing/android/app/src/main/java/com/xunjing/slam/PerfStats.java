package com.xunjing.slam;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * v2.1 lightweight per-stage timing collector (task-19).
 *
 * Each stage keeps a sliding window (last 180 samples) and reports mean / P50 / P95 / max in ms.
 * Synchronised (VO thread, GL thread, UI thread and YOLO thread all add samples; contention is
 * negligible at a few adds per frame). No allocation on the hot path beyond the per-stage ring.
 */
public final class PerfStats {
    private static final int WINDOW = 180;
    private final LinkedHashMap<String, Ring> stages = new LinkedHashMap<>();

    private static final class Ring {
        final double[] v = new double[WINDOW];
        int n = 0, next = 0;
        void add(double x) { v[next] = x; next = (next + 1) % WINDOW; if (n < WINDOW) n++; }
        double[] copySorted() {
            double[] a = new double[n];
            System.arraycopy(v, 0, a, 0, n);
            java.util.Arrays.sort(a);
            return a;
        }
    }

    public static final class Stat {
        public final String name; public final int n; public final double mean, p50, p95, max;
        Stat(String name, int n, double mean, double p50, double p95, double max) {
            this.name = name; this.n = n; this.mean = mean; this.p50 = p50; this.p95 = p95; this.max = max;
        }
    }

    public synchronized void add(String stage, double ms) {
        if (!(ms >= 0) || Double.isNaN(ms)) return;
        Ring r = stages.get(stage);
        if (r == null) { r = new Ring(); stages.put(stage, r); }
        r.add(ms);
    }

    public synchronized void reset() { stages.clear(); }

    public synchronized Stat get(String stage) {
        Ring r = stages.get(stage);
        if (r == null || r.n == 0) return null;
        double[] a = r.copySorted();
        double sum = 0; for (double x : a) sum += x;
        return new Stat(stage, r.n, sum / a.length, a[a.length / 2], a[Math.min(a.length - 1, (int) Math.floor(a.length * 0.95))], a[a.length - 1]);
    }

    /** Fixed order for readable diagnostics; unknown stages are appended at the end. */
    private static final String[] ORDER = {
        "yuv_extract", "replay_decode", "replay_queue_wait", "replay_preview_ui", "jni_total", "jni_copy",
        "vo_process", "vo_track", "vo_pnp", "vo_tri", "overlay_update", "frame_total",
        "replay_loop_frame", "ui_update", "yolo_total", "yolo_fwd", "vo_ms_yolo_busy", "vo_ms_yolo_idle",
        "gl_draw"
    };

    private String fmt(Stat s) {
        return String.format(Locale.US, "%-16s n=%3d mean=%7.2f p50=%7.2f p95=%7.2f max=%7.2f ms", s.name, s.n, s.mean, s.p50, s.p95, s.max);
    }

    public synchronized String summary() {
        if (stages.isEmpty()) return "(暂无 stage 计时：开始 SLAM 或回放后累积)";
        StringBuilder b = new StringBuilder();
        List<String> done = new ArrayList<>();
        for (String k : ORDER) {
            Stat s = get(k);
            if (s != null) { b.append(fmt(s)).append('\n'); done.add(k); }
        }
        for (Map.Entry<String, Ring> e : stages.entrySet()) {
            if (!done.contains(e.getKey())) b.append(fmt(get(e.getKey()))).append('\n');
        }
        // one-line compact for the perf headline
        Stat vo = get("vo_process"), fl = get("frame_total");
        if (vo != null || fl != null) {
            b.append("— ").append(vo == null ? "" : String.format(Locale.US, "VO mean %.1f / p50 %.1f / p95 %.1f ms", vo.mean, vo.p50, vo.p95))
             .append(fl == null ? "" : String.format(Locale.US, " · frame_total p50 %.1f / p95 %.1f ms", fl.p50, fl.p95)).append('\n');
        }
        return b.toString().trim();
    }

    public synchronized String oneLine() {
        StringBuilder b = new StringBuilder();
        Stat vo = get("vo_process"), fl = get("frame_total"); Stat dec = get("replay_decode");
        if (vo != null) b.append(String.format(Locale.US, "vo(mean %.1f p50 %.1f p95 %.1f ms)", vo.mean, vo.p50, vo.p95));
        if (fl != null) b.append(String.format(Locale.US, " frame_total(p50 %.1f p95 %.1f ms)", fl.p50, fl.p95));
        if (dec != null) b.append(String.format(Locale.US, " decode(p50 %.1f ms)", dec.p50));
        return b.toString();
    }
}
