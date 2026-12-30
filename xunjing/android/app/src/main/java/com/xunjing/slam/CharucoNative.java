package com.xunjing.slam;

import org.json.JSONObject;

/**
 * v24-A: JNI bridge to libcharuco_calib.so (OpenCV 4.10 ChArUco + calibrateCamera + solvePnP).
 *
 * All methods return JSON strings (never throw for normal detection/calibration failures).
 * Heavy calls must be run on a background thread.
 */
public final class CharucoNative {
    static {
        System.loadLibrary("charuco_calib");
    }

    public static final String BOARD_SCREEN_14X8 = "screen_14x8_25mm";
    public static final String BOARD_A3_10X7 = "a3_10x7_40mm";

    // Built-in screen pattern: xunjing/calibration/screen_patterns/charuco_screen_14x8_2560x1440.png
    // 14x8 squares, 25 mm / 18.75 mm, DICT_4X4_100, generated with OpenCV 4.2 (legacy layout).
    public static final int SCREEN_SX = 14, SCREEN_SY = 8;
    public static final float SCREEN_SQUARE_M = 0.025f, SCREEN_MARKER_M = 0.01875f;
    public static final String SCREEN_DICT = "DICT_4X4_100";
    public static final boolean SCREEN_LEGACY = true;

    // Optional rigid A3 board: 10x7 squares, 40 mm / 30 mm, DICT_4X4_100.
    public static final int A3_SX = 10, A3_SY = 7;
    public static final float A3_SQUARE_M = 0.040f, A3_MARKER_M = 0.030f;
    public static final String A3_DICT = "DICT_4X4_100";
    public static final boolean A3_LEGACY = true;

    private CharucoNative() {}

    public static native String nativeVersion();

    /**
     * Detect + calibrate ChArUco across imagePaths.
     * JSON: {ok,error,rms_px,n_images,n_used,image_size,K[9],D[],frames[{index,name,n_corners,rms_px,R_wc[9],t_wc[3],...}],rejected[]}
     */
    public static native String nativeCalibrateCharuco(String[] imagePaths,
                                                       int squaresX, int squaresY,
                                                       float squareLengthMeters, float markerLengthMeters,
                                                       String dictionary, boolean legacyPattern);

    /**
     * Detect ChArUco corners on one image; if K (9) + D (>=4) are supplied also solves board PnP.
     * JSON: {ok,error,n_markers,n_corners,corners[],ids[],rms_px,R_cb,...R_wc,...}
     */
    public static native String nativeDetectBoard(String imagePath,
                                                  int squaresX, int squaresY,
                                                  float squareLengthMeters, float markerLengthMeters,
                                                  String dictionary, boolean legacyPattern,
                                                  double[] K, double[] D);

    public static final class BoardSpec {
        public final String id, label, dictionary;
        public final int sx, sy;
        public final float squareM, markerM;
        public final boolean legacy;

        public BoardSpec(String id, String label, int sx, int sy, float squareM, float markerM,
                         String dictionary, boolean legacy) {
            this.id = id; this.label = label; this.sx = sx; this.sy = sy;
            this.squareM = squareM; this.markerM = markerM;
            this.dictionary = dictionary; this.legacy = legacy;
        }
    }

    public static final BoardSpec[] BOARDS = new BoardSpec[]{
            new BoardSpec(BOARD_SCREEN_14X8, "屏幕 14×8 · 25/18.75mm · DICT_4X4_100", SCREEN_SX, SCREEN_SY,
                    SCREEN_SQUARE_M, SCREEN_MARKER_M, SCREEN_DICT, SCREEN_LEGACY),
            new BoardSpec(BOARD_A3_10X7, "A3 10×7 · 40/30mm · DICT_4X4_100", A3_SX, A3_SY,
                    A3_SQUARE_M, A3_MARKER_M, A3_DICT, A3_LEGACY)
    };

    public static BoardSpec boardById(String id) {
        for (BoardSpec b : BOARDS) if (b.id.equals(id)) return b;
        return BOARDS[0];
    }

    public static String calibrate(String[] paths, BoardSpec b) {
        return nativeCalibrateCharuco(paths, b.sx, b.sy, b.squareM, b.markerM, b.dictionary, b.legacy);
    }

    public static JSONObject detect(String path, BoardSpec b, double[] K, double[] D) {
        try {
            return new JSONObject(nativeDetectBoard(path, b.sx, b.sy, b.squareM, b.markerM,
                    b.dictionary, b.legacy, K, D));
        } catch (Throwable t) {
            try {
                return new JSONObject().put("ok", false).put("error", "JNI:" + t);
            } catch (Throwable ignored) {
                return new JSONObject();
            }
        }
    }
}
