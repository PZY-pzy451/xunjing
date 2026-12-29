package com.xunjing.slam;

import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Pure-Java camera candidate model + deterministic recommendation scoring (no Android imports,
 * so the scoring can be unit-tested on a workstation against Mi 8 SE / OPPO Reno10 reference specs).
 *
 * Recommendation intent for calibration capture:
 *   rear camera first, main/wide focal length around 18-35 mm (35 mm equivalent, best near 26 mm),
 *   then JPEG output resolution, Camera2 hardware level and small extras (AF, flash, logical multi-camera).
 * The recommended camera is only the default Spinner selection; every usable camera remains selectable.
 */
public final class CameraRanking {

    public static final int FACING_FRONT = 0;
    public static final int FACING_BACK = 1;
    public static final int FACING_EXTERNAL = 2;
    public static final int FACING_UNKNOWN = -1;

    // Mirrors CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_* (Android API values, not the enum order).
    public static final int LEVEL_LIMITED = 0;
    public static final int LEVEL_FULL = 1;
    public static final int LEVEL_LEGACY = 2;
    public static final int LEVEL_LEVEL_3 = 3;
    public static final int LEVEL_EXTERNAL = 4;

    public static final double FULL_FRAME_DIAGONAL_MM = 43.266615305567875; // sqrt(36^2 + 24^2)

    public static final class Candidate {
        public String id = "";
        public int facing = FACING_UNKNOWN;
        public int hardwareLevel = -1;
        public double sensorWidthMm = Double.NaN;
        public double sensorHeightMm = Double.NaN;
        public double[] focalLengthsMm = new double[0];
        public double aperture = Double.NaN;
        public int pixelArrayW = 0;
        public int pixelArrayH = 0;
        public int maxJpegW = 0;
        public int maxJpegH = 0;
        public int jpegSizeCount = 0;
        public boolean hasAf = false;
        public boolean hasFlash = false;
        public boolean logicalMultiCamera = false;
        public String capabilitiesText = "";

        // Filled by scoreAll():
        public double equivMm = Double.NaN;
        public String equivText = "未知";
        public double score = 0.0;
        public boolean recommended = false;
        public int scoreFacing = 0;
        public int scoreFocal = 0;
        public int scoreResolution = 0;
        public int scoreLevel = 0;
        public int scoreExtras = 0;

        public long maxJpegPixels() {
            return (long) maxJpegW * (long) maxJpegH;
        }
    }

    private CameraRanking() {}

    public static String facingName(int facing) {
        switch (facing) {
            case FACING_BACK: return "后置";
            case FACING_FRONT: return "前置";
            case FACING_EXTERNAL: return "外接";
            default: return "未知";
        }
    }

    public static String levelName(int level) {
        switch (level) {
            case LEVEL_LIMITED: return "LIMITED";
            case LEVEL_FULL: return "FULL";
            case LEVEL_LEGACY: return "LEGACY";
            case LEVEL_LEVEL_3: return "LEVEL_3";
            case LEVEL_EXTERNAL: return "EXTERNAL";
            case -1: return "未知";
            default: return "UNKNOWN(" + level + ")";
        }
    }

    /** 35 mm equivalent focal length from focal length (mm) and physical sensor width/height (mm). */
    public static double equiv35(double focalMm, double sensorWidthMm, double sensorHeightMm) {
        if (!(focalMm > 0.0) || !(sensorWidthMm > 0.0) || !(sensorHeightMm > 0.0)) {
            return Double.NaN;
        }
        final double diagonal = Math.hypot(sensorWidthMm, sensorHeightMm);
        if (!(diagonal > 0.0)) return Double.NaN;
        return focalMm * FULL_FRAME_DIAGONAL_MM / diagonal;
    }

    /** Focal preference: main-wide 18-35 mm equivalent, optimum near 26 mm; soft penalty outside. */
    public static double focalPreference(double equivMm) {
        if (Double.isNaN(equivMm)) return 0.0;
        if (equivMm >= 18.0 && equivMm <= 35.0) {
            return 500.0 - Math.abs(equivMm - 26.0) * 6.0; // 18 -> 452, 26 -> 500, 35 -> 446
        }
        if (equivMm > 35.0 && equivMm <= 80.0) {
            return Math.max(0.0, 250.0 - (equivMm - 35.0) * 5.0); // tele
        }
        if (equivMm < 18.0) {
            return Math.max(0.0, 150.0 - (18.0 - equivMm) * 8.0); // ultra-wide
        }
        return 20.0;
    }

    private static void finalizeFocal(Candidate c) {
        double best = Double.NaN;
        double min = Double.POSITIVE_INFINITY;
        double max = Double.NEGATIVE_INFINITY;
        int finite = 0;
        if (c.focalLengthsMm != null) {
            for (double f : c.focalLengthsMm) {
                final double e = equiv35(f, c.sensorWidthMm, c.sensorHeightMm);
                if (Double.isNaN(e)) continue;
                finite++;
                min = Math.min(min, e);
                max = Math.max(max, e);
                if (Double.isNaN(best) || Math.abs(e - 26.0) < Math.abs(best - 26.0)) best = e;
            }
        }
        c.equivMm = best;
        if (finite == 0) {
            c.equivText = "未知";
        } else if (max - min < 0.5) {
            c.equivText = String.format(Locale.US, "%.1f mm", best);
        } else {
            c.equivText = String.format(Locale.US, "%.1f~%.1f mm（主摄 %.1f mm）", min, max, best);
        }
    }

    /** Scores one candidate and fills score breakdown fields. */
    public static double score(Candidate c) {
        finalizeFocal(c);
        c.scoreFacing = c.facing == FACING_BACK ? 1000 : (c.facing == FACING_FRONT ? 100 : (c.facing == FACING_EXTERNAL ? 50 : 0));
        c.scoreFocal = (int) Math.round(focalPreference(c.equivMm));
        final long pixels = c.maxJpegPixels();
        c.scoreResolution = (int) Math.round(Math.min(320.0, (double) pixels / 1_000_000.0 * 5.0));
        switch (c.hardwareLevel) {
            case LEVEL_LEVEL_3: c.scoreLevel = 80; break;
            case LEVEL_FULL: c.scoreLevel = 60; break;
            case LEVEL_LIMITED: c.scoreLevel = 40; break;
            case LEVEL_LEGACY: c.scoreLevel = 20; break;
            default: c.scoreLevel = 0; break;
        }
        c.scoreExtras = (c.hasAf ? 20 : 0) + (c.hasFlash ? 5 : 0) + (c.logicalMultiCamera ? 15 : 0)
                + (pixels >= 12_000_000L ? 10 : 0);
        c.score = c.scoreFacing + c.scoreFocal + c.scoreResolution + c.scoreLevel + c.scoreExtras;
        return c.score;
    }

    /** Scores, sorts (score desc, pixels desc, id asc) and marks exactly the first as recommended. */
    public static List<Candidate> scoreAll(List<Candidate> candidates) {
        for (Candidate c : candidates) {
            c.recommended = false;
            score(c);
        }
        Collections.sort(candidates, new Comparator<Candidate>() {
            @Override
            public int compare(Candidate a, Candidate b) {
                int byScore = Double.compare(b.score, a.score);
                if (byScore != 0) return byScore;
                int byPixels = Long.compare(b.maxJpegPixels(), a.maxJpegPixels());
                if (byPixels != 0) return byPixels;
                return a.id.compareTo(b.id);
            }
        });
        if (!candidates.isEmpty()) candidates.get(0).recommended = true;
        return candidates;
    }

    /** Compact one-line label for the Spinner. */
    public static String spinnerLabel(Candidate c) {
        final String mp = c.maxJpegPixels() > 0
                ? String.format(Locale.US, "%.1fMP %dx%d", c.maxJpegPixels() / 1_000_000.0, c.maxJpegW, c.maxJpegH)
                : "无JPEG";
        return (c.recommended ? "★ 推荐 · " : "") + "ID " + c.id + " · " + facingName(c.facing) + " · "
                + mp + " · " + c.equivText + " · " + levelName(c.hardwareLevel)
                + String.format(Locale.US, " · %.0f分", c.score);
    }
}
