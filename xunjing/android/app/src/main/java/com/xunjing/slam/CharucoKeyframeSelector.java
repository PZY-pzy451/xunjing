package com.xunjing.slam;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * v30: automatic ChArUco keyframe screening for calibration.
 *
 * <p>Captured frames are decoded to <=800px thumbnails; each thumbnail is run through
 * {@link CharucoNative#detect} (2D only, no K needed) and scored by corner/marker count,
 * sharpness (Laplacian variance), board-in-frame margin, coverage and geometric diversity.
 * Up to {@code maxSelect} diverse good frames are selected for calibrateCamera; near-good
 * frames are used only as a fallback when too few good frames exist. Every frame's metrics
 * are written to {@code auto_selection.json} and can be streamed to the phone log.</p>
 *
 * <p>This does NOT change the calibration math: selected full-resolution frames still go
 * through {@link CharucoCalibEngine#run}. Screening is a bounded, explainable heuristic.</p>
 */
public final class CharucoKeyframeSelector {
    private static final String TAG = "XunjingCharuco";

    public static final int THUMB_MAX_SIDE = 800;
    public static final double MIN_BBOX_MARGIN = 0.004; // corners must be inside frame (0.4% margin)
    public static final double MIN_COVERAGE = 0.030;
    public static final double MAX_COVERAGE = 0.88;
    public static final float SHARP_MIN = 60.0f;       // Laplacian variance on <=800px grayscale thumb
    public static final float SHARP_RELAX = 20.0f;
    public static final int MIN_MARKERS = 6;

    public interface Listener {
        void onFrame(int scanned, int total, Metrics m);
        void onProgress(int scanned, int total, int usable);
    }

    public static final class Metrics {
        public int index;
        public String file = "";
        public boolean ok;
        public String error = "";
        public int corners, markers;
        public float sharp;
        public float cx, cy, size, angle; // normalized 0..1 center/size, angle in degrees
        public float[] normCorners;
        public boolean usable;   // fully quiet/good candidate
        public boolean near;     // board detected & in frame, but blur or weak
        public boolean selected;
        public String reject = "";
        public String selectReason = "";
        public double score;
    }

    public static final class Selection {
        public final List<Integer> indices = new ArrayList<>();
        public final List<Metrics> metrics = new ArrayList<>();
        public JSONObject json = new JSONObject();
        public String summary = "";
        public int usable = 0;
        public int near = 0;
        public int goodSelected = 0;
    }

    private CharucoKeyframeSelector() {}

    /**
     * Screen all frames of a session. Deterministic; safe on a background thread.
     * Never throws for a single bad image.
     */
    public static Selection select(Context ctx, File sessionDir, CharucoCalibEngine.SessionData d,
                                   int maxSelect, Listener listener) {
        final long t0 = System.currentTimeMillis();
        Selection out = new Selection();
        final int total = d.frames.size();
        final CharucoNative.BoardSpec bs = new CharucoNative.BoardSpec(
                d.board.id, d.board.label, d.board.sx, d.board.sy, d.board.squareM, d.board.markerM,
                d.board.dictionary, d.board.legacy);
        final int maxCorners = Math.max(1, (d.board.sx - 1) * (d.board.sy - 1));
        final int minCorners = Math.max(12, (int) Math.round(maxCorners * 0.27));
        final int minMarkers = Math.min(MIN_MARKERS, Math.max(2, d.board.sx * d.board.sy / 8));
        File thumbDir = new File(sessionDir, "screening");
        if (!thumbDir.exists()) thumbDir.mkdirs();

        for (int i = 0; i < total; i++) {
            Metrics m = new Metrics();
            m.index = i;
            m.file = d.frames.get(i).file.getName();
            try {
                measure(d.frames.get(i).file, thumbDir, i, bs, m, minCorners, minMarkers);
            } catch (Throwable t) {
                m.ok = false;
                m.error = "exception:" + t;
                m.reject = "exception";
            }
            if (m.usable) out.usable++;
            if (m.near) out.near++;
            out.metrics.add(m);
            if (listener != null) {
                try { listener.onFrame(i + 1, total, m); } catch (Throwable ignored) {}
                try { listener.onProgress(i + 1, total, out.usable); } catch (Throwable ignored) {}
            }
        }

        // ---- pass 2: chronological diverse selection from good frames ----
        final List<Integer> selected = new ArrayList<>();
        int last = -1;
        for (int i = 0; i < total && selected.size() < maxSelect; i++) {
            Metrics m = out.metrics.get(i);
            if (!m.usable) continue;
            if (last < 0) {
                selected.add(i); m.selected = true; m.selectReason = "first_good"; last = i; continue;
            }
            if (diverse(m, out.metrics.get(last))) {
                selected.add(i); m.selected = true; m.selectReason = "diverse"; last = i;
            } else {
                m.selectReason = "too_similar_to_last";
            }
        }
        int goodSelected = selected.size();

        // ---- fill remaining slots from usable frames by score (hand-eye needs pairs >= 30) ----
        if (selected.size() < maxSelect) {
            List<Integer> rest = new ArrayList<>();
            for (int i = 0; i < total; i++) {
                Metrics m = out.metrics.get(i);
                if (m.usable && !m.selected) rest.add(i);
            }
            Collections.sort(rest, new Comparator<Integer>() {
                @Override public int compare(Integer a, Integer b) {
                    return Double.compare(out.metrics.get(b).score, out.metrics.get(a).score);
                }
            });
            for (Integer i : rest) {
                if (selected.size() >= maxSelect) break;
                Metrics m = out.metrics.get(i);
                selected.add(i); m.selected = true; m.selectReason = "fill_by_score";
            }
        }

        // ---- fallback: if too few good frames, allow near-good (blur/edge) frames ----
        if (selected.size() < 3) {
            List<Integer> rest = new ArrayList<>();
            for (int i = 0; i < total; i++) {
                Metrics m = out.metrics.get(i);
                if (m.near && !m.selected) rest.add(i);
            }
            Collections.sort(rest, new Comparator<Integer>() {
                @Override public int compare(Integer a, Integer b) {
                    return Double.compare(out.metrics.get(b).score, out.metrics.get(a).score);
                }
            });
            for (Integer i : rest) {
                if (selected.size() >= Math.min(maxSelect, 8)) break;
                Metrics m = out.metrics.get(i);
                selected.add(i); m.selected = true; m.selectReason = "near_fallback";
            }
        }
        Collections.sort(selected);

        out.indices.addAll(selected);
        out.goodSelected = goodSelected;

        // median metrics for summary
        List<Float> sh = new ArrayList<>(), co = new ArrayList<>();
        for (Metrics m : out.metrics) if (m.ok) { sh.add(m.sharp); co.add((float) m.corners); }
        Collections.sort(sh); Collections.sort(co);
        out.summary = String.format(Locale.US,
                "scanned=%d usable=%d near=%d selected=%d (diverse=%d fill/fallback=%d) minCorners=%d minMarkers=%d sharpMin=%.0f",
                total, out.usable, out.near, selected.size(), goodSelected, selected.size() - goodSelected,
                minCorners, minMarkers, SHARP_MIN);

        try {
            JSONObject root = new JSONObject();
            root.put("schema", "xunjing.charuco_keyframe_selection.v1");
            root.put("created_at_ms", System.currentTimeMillis());
            root.put("session", sessionDir.getName());
            root.put("board", new JSONObject().put("id", d.board.id).put("squares_x", d.board.sx).put("squares_y", d.board.sy));
            root.put("params", new JSONObject()
                    .put("thumb_max_side", THUMB_MAX_SIDE).put("min_corners", minCorners)
                    .put("min_markers", minMarkers).put("min_bbox_margin", MIN_BBOX_MARGIN)
                    .put("min_coverage", MIN_COVERAGE).put("max_coverage", MAX_COVERAGE)
                    .put("sharp_min", SHARP_MIN).put("sharp_relax", SHARP_RELAX)
                    .put("max_select", maxSelect)
                    .put("diversity", "cornerDisp>=0.035 || center>=0.045 || sizeRel>=0.10 || angle>=5deg vs last selected")
                    .put("fill", "remaining usable sorted by score until max_select (hand-eye pairs); near frames only fallback if selected<3"));
            root.put("summary", new JSONObject()
                    .put("scanned", total).put("usable", out.usable).put("near", out.near)
                    .put("selected", selected.size()).put("diverse_selected", goodSelected)
                    .put("min_corners", minCorners).put("min_markers", minMarkers)
                    .put("sharp_min", SHARP_MIN).put("screen_ms", System.currentTimeMillis() - t0));
            JSONArray ma = new JSONArray();
            for (Metrics m : out.metrics) {
                ma.put(new JSONObject()
                        .put("index", m.index).put("file", m.file).put("ok", m.ok).put("error", m.error)
                        .put("corners", m.corners).put("markers", m.markers)
                        .put("sharp", Math.round(m.sharp * 10.0) / 10.0)
                        .put("cx", Math.round(m.cx * 1000.0) / 1000.0).put("cy", Math.round(m.cy * 1000.0) / 1000.0)
                        .put("size", Math.round(m.size * 1000.0) / 1000.0).put("angle_deg", Math.round(m.angle * 10.0) / 10.0)
                        .put("usable", m.usable).put("near", m.near).put("selected", m.selected)
                        .put("reject", m.reject).put("select_reason", m.selectReason)
                        .put("score", Math.round(m.score * 10.0) / 10.0));
            }
            root.put("metrics", ma);
            root.put("selected_indices", new JSONArray(selected));
            root.put("selected_files", new JSONArray());
            JSONArray sf = root.getJSONArray("selected_files");
            for (Integer i : selected) sf.put(out.metrics.get(i).file);
            out.json = root;
            try {
                CharucoCalibEngine.writeText(new File(sessionDir, "auto_selection.json"), root.toString(2));
            } catch (Throwable t) { Log.w(TAG, "write auto_selection.json: " + t); }
        } catch (Throwable t) {
            Log.w(TAG, "selection json: " + t);
        }
        return out;
    }

    private static void measure(File file, File thumbDir, int idx, CharucoNative.BoardSpec bs,
                                Metrics m, int minCorners, int minMarkers) {
        if (file == null || !file.isFile()) { m.error = "missing_file"; m.reject = "missing_file"; return; }
        String path = file.getAbsolutePath();
        BitmapFactory.Options b = new BitmapFactory.Options();
        b.inJustDecodeBounds = true;
        BitmapFactory.decodeFile(path, b);
        if (b.outWidth <= 0 || b.outHeight <= 0) { m.error = "decode_bounds_failed"; m.reject = "decode_bounds_failed"; return; }
        int sample = 1;
        while (Math.max(b.outWidth, b.outHeight) / sample > THUMB_MAX_SIDE) sample *= 2;
        BitmapFactory.Options o = new BitmapFactory.Options();
        o.inSampleSize = sample;
        o.inPreferredConfig = Bitmap.Config.ARGB_8888;
        Bitmap bm = BitmapFactory.decodeFile(path, o);
        if (bm == null) { m.error = "decode_failed"; m.reject = "decode_failed"; return; }
        try {
            int w = bm.getWidth(), h = bm.getHeight();
            int ms = Math.max(w, h);
            if (ms > THUMB_MAX_SIDE) {
                float sc = THUMB_MAX_SIDE / (float) ms;
                Bitmap sb = Bitmap.createScaledBitmap(bm, Math.max(1, Math.round(w * sc)), Math.max(1, Math.round(h * sc)), true);
                if (sb != null && sb != bm) { bm.recycle(); bm = sb; w = bm.getWidth(); h = bm.getHeight(); }
            }
            int[] px = new int[w * h];
            bm.getPixels(px, 0, w, 0, 0, w, h);
            m.sharp = laplacianVariance(px, w, h);

            File th = new File(thumbDir, String.format(Locale.US, "thumb_%03d.jpg", idx));
            try (FileOutputStream fo = new FileOutputStream(th)) {
                bm.compress(Bitmap.CompressFormat.JPEG, 88, fo);
            } catch (Throwable t) { m.error = "thumb_write:" + t; }

            JSONObject det = CharucoNative.detect(th.getAbsolutePath(), bs, null, null);
            m.ok = det.optBoolean("ok", false);
            m.error = m.ok ? "" : det.optString("error", "detect_failed");
            // nativeDetectBoard leaves n_markers=-1 when K is null (2D-only path); treat <0 as unknown
            // and gate on corners/geometry instead of falsely rejecting every frame.
            m.markers = det.optInt("n_markers", -1);
            m.corners = det.optInt("n_corners", 0);
            JSONArray ca = det.optJSONArray("corners");
            int n = ca == null ? 0 : Math.min(m.corners, ca.length() / 2);
            m.normCorners = new float[n * 2];
            float minX = 1f, minY = 1f, maxX = 0f, maxY = 0f;
            for (int k = 0; k < n; k++) {
                float x = (float) ca.optDouble(k * 2, 0) / w;
                float y = (float) ca.optDouble(k * 2 + 1, 0) / h;
                m.normCorners[k * 2] = x; m.normCorners[k * 2 + 1] = y;
                if (x < minX) minX = x; if (x > maxX) maxX = x;
                if (y < minY) minY = y; if (y > maxY) maxY = y;
            }
            if (n >= 3) {
                m.cx = (minX + maxX) * 0.5f;
                m.cy = (minY + maxY) * 0.5f;
                m.size = Math.max(maxX - minX, maxY - minY);
                m.angle = (float) Math.toDegrees(Math.atan2(m.normCorners[(n - 1) * 2 + 1] - m.normCorners[1],
                        m.normCorners[(n - 1) * 2] - m.normCorners[0]));
                double margin = Math.min(Math.min(minX, minY), Math.min(1 - maxX, 1 - maxY));
                double cov = (maxX - minX) * (maxY - minY);
                m.score = m.corners + Math.min(20.0, m.sharp / 50.0) + Math.max(0.0, margin * 20.0);
                boolean markersOk = m.markers < 0 || m.markers >= minMarkers;
                boolean geom = m.corners >= minCorners && markersOk
                        && margin >= MIN_BBOX_MARGIN && cov >= MIN_COVERAGE && cov <= MAX_COVERAGE;
                if (!m.ok) m.reject = m.error;
                else if (m.corners < minCorners) m.reject = "corners<" + minCorners;
                else if (!markersOk) m.reject = "markers<" + minMarkers;
                else if (margin < MIN_BBOX_MARGIN) m.reject = "board_edge(clipped)";
                else if (cov < MIN_COVERAGE) m.reject = "board_too_far";
                else if (cov > MAX_COVERAGE) m.reject = "board_too_close";
                else if (m.sharp < SHARP_MIN) m.reject = "blur(" + Math.round(m.sharp) + "<" + Math.round(SHARP_MIN) + ")";
                else m.reject = "";
                m.usable = geom && m.sharp >= SHARP_MIN;
                m.near = geom;
            } else {
                m.reject = m.ok ? "too_few_corners(" + m.corners + ")" : m.error;
            }
            m.ok = m.ok && n >= 3;
        } finally {
            try { bm.recycle(); } catch (Throwable ignored) {}
        }
    }

    private static boolean diverse(Metrics a, Metrics b) {
        double dc = Math.hypot(a.cx - b.cx, a.cy - b.cy);
        double ds = Math.abs(a.size - b.size) / Math.max(0.02, Math.max(a.size, b.size));
        double da = angleDiffDeg(a.angle, b.angle);
        double cd = cornerDisp(a.normCorners, b.normCorners);
        return cd >= 0.035 || dc >= 0.045 || ds >= 0.10 || da >= 5.0;
    }

    private static double cornerDisp(float[] a, float[] b) {
        if (a == null || b == null || a.length < 8 || a.length != b.length) return 0.0;
        double s = 0.0; int n = a.length / 2;
        for (int k = 0; k < n; k++) {
            double dx = a[k * 2] - b[k * 2], dy = a[k * 2 + 1] - b[k * 2 + 1];
            s += Math.hypot(dx, dy);
        }
        return s / n;
    }

    private static double angleDiffDeg(float a, float b) {
        double d = Math.toRadians(a - b);
        return Math.abs(Math.toDegrees(0.5 * Math.atan2(Math.sin(2 * d), Math.cos(2 * d))));
    }

    /** Laplacian variance (variance of 4-neighbour Laplacian) on luma of the decoded thumbnail. */
    private static float laplacianVariance(int[] px, int w, int h) {
        if (w < 3 || h < 3) return 0f;
        int n = w * h;
        int[] lum = new int[n];
        for (int i = 0; i < n; i++) {
            int c = px[i];
            int r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255;
            lum[i] = (r * 77 + g * 150 + b * 29) >> 8;
        }
        double sum = 0, sum2 = 0; long cnt = 0;
        for (int y = 1; y < h - 1; y++) {
            int row = y * w;
            for (int x = 1; x < w - 1; x++) {
                int i = row + x;
                double l = 4.0 * lum[i] - lum[i - 1] - lum[i + 1] - lum[i - w] - lum[i + w];
                sum += l; sum2 += l * l; cnt++;
            }
        }
        if (cnt <= 0) return 0f;
        double mean = sum / cnt;
        double v = sum2 / cnt - mean * mean;
        return (float) Math.max(0.0, v);
    }
}
