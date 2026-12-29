package com.xunjing.slam;

import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.SurfaceTexture;
import android.hardware.camera2.CameraAccessException;
import android.hardware.camera2.CameraCharacteristics;
import android.hardware.camera2.CameraManager;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.os.Build;
import android.util.Log;
import android.util.Size;
import android.util.SizeF;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Camera2 enumeration for the capture screen (standard framework Camera2, API 26+; no CameraX).
 *
 * - reads LensFacing, hardware level, sensor physical size, pixel array, focal lengths, aperture,
 *   AF / flash availability, capabilities and supported JPEG / preview sizes;
 * - filters out cameras with no non-empty JPEG output (depth-only / auxiliary data cameras),
 *   no preview sizes, or characteristics exceptions, recording each reason;
 * - ranks usable cameras with {@link CameraRanking} (rear + 18-35 mm equivalent main focal range
 *   + resolution + hardware level) and exposes every usable camera for the Spinner.
 *
 * Actual open failures ("不可打开") are captured at open time by CaptureActivity and shown as the
 * camera's unavailable reason (the framework cannot know an open failure without opening).
 */
public final class CameraCatalog {
    private static final String TAG = "XunjingCamera";
    /** Cap the automatic still-capture JPEG at ~16 MP when intermediate sizes exist (64MP sensors). */
    public static final long PREFERRED_CAPTURE_PIXELS = 16_000_000L;

    public static final class Entry {
        public String cameraId = "";
        public CameraRanking.Candidate candidate = new CameraRanking.Candidate();
        public CameraCharacteristics characteristics;
        public Size previewSize;
        public Size captureSize;
        public Size[] jpegSizes;
        public Size[] previewSizes;
        public int sensorOrientation = 0;
        public String physicalIds = "";
        public String unavailableReason = "";
        /** All JPEG size strings, largest first, for display / export. */
        public String jpegSizesText = "";
        // Extra CameraCharacteristics captured for the v1.0 calibration sidecar:
        public Size sensorPixelArraySize;
        public android.graphics.Rect activeArrayRect;
        public float[] lensPoseRotation;
        public float[] lensPoseTranslation;
        public int lensPoseReference = -1;
        public float[] lensDistortion;
        public int timestampSource = -1;
        public int[] oisModes;
        public int[] afModes;
    }

    public static final class Filtered {
        public String cameraId = "";
        public String reason = "";
    }

    public static final class Catalog {
        public final List<Entry> usable = new ArrayList<>();
        public final List<Filtered> filtered = new ArrayList<>();
        public final List<String> errors = new ArrayList<>();
        public final List<String> allIds = new ArrayList<>();
        public long elapsedMs = 0;
        public long timestampMs = 0;
    }

    private CameraCatalog() {}

    private static String capabilitiesText(int[] caps) {
        if (caps == null) return "";
        Set<String> names = new LinkedHashSet<>();
        for (int c : caps) {
            switch (c) {
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_BACKWARD_COMPATIBLE:
                    names.add("BACKWARD_COMPATIBLE"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR:
                    names.add("MANUAL_SENSOR"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_POST_PROCESSING:
                    names.add("MANUAL_POST_PROCESSING"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_RAW:
                    names.add("RAW"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_PRIVATE_REPROCESSING:
                    names.add("PRIVATE_REPROCESSING"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_YUV_REPROCESSING:
                    names.add("YUV_REPROCESSING"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_DEPTH_OUTPUT:
                    names.add("DEPTH_OUTPUT"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_CONSTRAINED_HIGH_SPEED_VIDEO:
                    names.add("CONSTRAINED_HIGH_SPEED_VIDEO"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MOTION_TRACKING:
                    names.add("MOTION_TRACKING"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_LOGICAL_MULTI_CAMERA:
                    names.add("LOGICAL_MULTI_CAMERA"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MONOCHROME:
                    names.add("MONOCHROME"); break;
                case CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_SECURE_IMAGE_DATA:
                    names.add("SECURE_IMAGE_DATA"); break;
                default:
                    names.add("CAP_" + c); break;
            }
        }
        return android.text.TextUtils.join(",", names);
    }

    private static long area(Size s) {
        return s == null ? 0L : (long) s.getWidth() * (long) s.getHeight();
    }

    public static Size choosePreviewSize(Size[] sizes, int viewWidth, int viewHeight) {
        if (sizes == null || sizes.length == 0) return null;
        Size best43 = null, bestAny = null, smallest = null;
        for (Size s : sizes) {
            if (s == null || s.getWidth() <= 0 || s.getHeight() <= 0) continue;
            if (smallest == null || area(s) < area(smallest)) smallest = s;
            if (s.getWidth() > 1920 || s.getHeight() > 1440) continue;
            if (bestAny == null || area(s) > area(bestAny)) bestAny = s;
            final double ratio = s.getWidth() / (double) s.getHeight();
            if (Math.abs(ratio - 4.0 / 3.0) <= 0.06 && (best43 == null || area(s) > area(best43))) {
                best43 = s;
            }
        }
        if (best43 != null) return best43;
        if (bestAny != null) return bestAny;
        return smallest;
    }

    /**
     * Pick a high-resolution but reasonable JPEG size: prefer ~4:3, largest <= 16 MP;
     * if none exists choose the smallest JPEG output (so a 64MP-only camera does not OOM);
     * if all sizes are <=16MP this simply chooses the largest 4:3 JPEG.
     */
    public static Size chooseCaptureSize(Size[] jpegs) {
        if (jpegs == null || jpegs.length == 0) return null;
        Size best43 = null, bestAny = null, smallest = null, largest = null;
        for (Size s : jpegs) {
            if (s == null || s.getWidth() <= 0 || s.getHeight() <= 0) continue;
            if (smallest == null || area(s) < area(smallest)) smallest = s;
            if (largest == null || area(s) > area(largest)) largest = s;
            if (area(s) > PREFERRED_CAPTURE_PIXELS) continue;
            if (bestAny == null || area(s) > area(bestAny)) bestAny = s;
            final double ratio = s.getWidth() / (double) s.getHeight();
            if (Math.abs(ratio - 4.0 / 3.0) <= 0.06 && (best43 == null || area(s) > area(best43))) {
                best43 = s;
            }
        }
        if (best43 != null) return best43;
        if (bestAny != null) return bestAny;
        // All JPEG sizes > 16MP: use the smallest JPEG rather than a huge 64MP capture.
        return smallest != null ? smallest : largest;
    }

    private static String sizesText(Size[] sizes, int limit) {
        if (sizes == null) return "";
        List<Size> list = new ArrayList<>(Arrays.asList(sizes));
        Collections.sort(list, new Comparator<Size>() {
            @Override
            public int compare(Size a, Size b) {
                int byArea = Long.compare(area(b), area(a));
                if (byArea != 0) return byArea;
                return Integer.compare(b.getWidth(), a.getWidth());
            }
        });
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < list.size() && i < limit; i++) {
            if (i > 0) sb.append(", ");
            sb.append(list.get(i).getWidth()).append('x').append(list.get(i).getHeight());
        }
        if (list.size() > limit) sb.append(" …(共").append(list.size()).append("种)");
        return sb.toString();
    }

    public static Catalog enumerate(Context context) {
        final long t0 = System.currentTimeMillis();
        Catalog cat = new Catalog();
        cat.timestampMs = t0;
        CameraManager manager = null;
        try {
            manager = (CameraManager) context.getSystemService(Context.CAMERA_SERVICE);
        } catch (Throwable t) {
            cat.errors.add("getSystemService(CAMERA_SERVICE): " + describe(t));
        }
        if (manager == null) {
            cat.errors.add("CameraManager 不可用 (getSystemService 返回 null)");
            cat.elapsedMs = System.currentTimeMillis() - t0;
            return cat;
        }

        String[] ids;
        try {
            ids = manager.getCameraIdList();
        } catch (CameraAccessException e) {
            cat.errors.add("getCameraIdList: CameraAccessException code=" + e.getReason() + " " + e.getMessage());
            cat.elapsedMs = System.currentTimeMillis() - t0;
            return cat;
        } catch (Throwable t) {
            cat.errors.add("getCameraIdList: " + describe(t));
            cat.elapsedMs = System.currentTimeMillis() - t0;
            return cat;
        }
        if (ids == null) ids = new String[0];
        cat.allIds.addAll(Arrays.asList(ids));
        Log.i(TAG, "ENUM getCameraIdList=" + cat.allIds);

        final List<CameraRanking.Candidate> candidates = new ArrayList<>();
        final List<Entry> entries = new ArrayList<>();
        for (String id : ids) {
            try {
                CameraCharacteristics ch = manager.getCameraCharacteristics(id);
                Entry e = new Entry();
                e.cameraId = id;
                e.characteristics = ch;
                CameraRanking.Candidate c = e.candidate;
                c.id = id;

                Integer facing = ch.get(CameraCharacteristics.LENS_FACING);
                c.facing = facing == null ? CameraRanking.FACING_UNKNOWN : facing;
                Integer level = ch.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL);
                c.hardwareLevel = level == null ? -1 : level;

                SizeF phys = ch.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
                if (phys != null) {
                    c.sensorWidthMm = phys.getWidth();
                    c.sensorHeightMm = phys.getHeight();
                }
                float[] focals = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
                if (focals != null) {
                    c.focalLengthsMm = new double[focals.length];
                    for (int i = 0; i < focals.length; i++) c.focalLengthsMm[i] = focals[i];
                }
                float[] aps = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_APERTURES);
                if (aps != null && aps.length > 0) c.aperture = aps[0];
                android.graphics.Rect active = ch.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
                if (active != null) {
                    c.pixelArrayW = active.width();
                    c.pixelArrayH = active.height();
                }
                int[] afModes = ch.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES);
                if (afModes != null) {
                    for (int m : afModes) if (m != CameraCharacteristics.CONTROL_AF_MODE_OFF) c.hasAf = true;
                }
                Boolean flash = ch.get(CameraCharacteristics.FLASH_INFO_AVAILABLE);
                c.hasFlash = flash != null && flash;
                int[] caps = ch.get(CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES);
                c.capabilitiesText = capabilitiesText(caps);
                boolean backwardCompatible = false, depthOutput = false;
                if (caps != null) {
                    for (int cap : caps) {
                        if (cap == CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_BACKWARD_COMPATIBLE) backwardCompatible = true;
                        if (cap == CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_DEPTH_OUTPUT) depthOutput = true;
                        if (cap == CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_LOGICAL_MULTI_CAMERA) c.logicalMultiCamera = true;
                    }
                }
                Integer orient = ch.get(CameraCharacteristics.SENSOR_ORIENTATION);
                e.sensorOrientation = orient == null ? 0 : orient;
                e.activeArrayRect = active;
                e.afModes = afModes;
                try {
                    e.sensorPixelArraySize = ch.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
                    e.lensPoseRotation = ch.get(CameraCharacteristics.LENS_POSE_ROTATION);
                    e.lensPoseTranslation = ch.get(CameraCharacteristics.LENS_POSE_TRANSLATION);
                    Integer poseRef = ch.get(CameraCharacteristics.LENS_POSE_REFERENCE);
                    if (poseRef != null) e.lensPoseReference = poseRef;
                    Integer tsSrc = ch.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE);
                    if (tsSrc != null) e.timestampSource = tsSrc;
                    e.oisModes = ch.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION);
                    if (Build.VERSION.SDK_INT >= 28) {
                        try { e.lensDistortion = ch.get(CameraCharacteristics.LENS_DISTORTION); } catch (Throwable ignored) {}
                    }
                } catch (Throwable t) {
                    Log.w(TAG, "ENUM extra characteristics id=" + id + ": " + describe(t));
                }
                if (Build.VERSION.SDK_INT >= 28) {
                    try {
                        Set<String> pids = ch.getPhysicalCameraIds();
                        if (pids != null && !pids.isEmpty()) e.physicalIds = android.text.TextUtils.join(",", pids);
                    } catch (Throwable t) {
                        Log.w(TAG, "ENUM physicalIds id=" + id + ": " + describe(t));
                    }
                }

                StreamConfigurationMap map = ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                if (map == null) {
                    addFiltered(cat, id, "无 StreamConfigurationMap（无法查询输出尺寸）");
                    continue;
                }
                Size[] jpegs = map.getOutputSizes(ImageFormat.JPEG);
                Size[] previews = map.getOutputSizes(SurfaceTexture.class);
                if (depthOutput && !backwardCompatible) {
                    addFiltered(cat, id, "DEPTH_OUTPUT 且无 BACKWARD_COMPATIBLE（深度专用相机，不可普通拍照）");
                    continue;
                }
                if (jpegs == null || jpegs.length == 0) {
                    addFiltered(cat, id, "无 JPEG 输出尺寸（depth-only / 仅辅助数据相机；caps="
                            + (c.capabilitiesText.isEmpty() ? "无" : c.capabilitiesText) + "）");
                    continue;
                }
                if (previews == null || previews.length == 0) {
                    addFiltered(cat, id, "无 SurfaceTexture 预览尺寸（无法 TextureView 预览；仍支持尺寸查询）");
                    continue;
                }
                // Largest JPEG resolution (display requirement) and count.
                Size maxJpeg = jpegs[0];
                for (Size s : jpegs) {
                    if (s == null) continue;
                    if (area(s) > area(maxJpeg)) maxJpeg = s;
                }
                c.maxJpegW = maxJpeg.getWidth();
                c.maxJpegH = maxJpeg.getHeight();
                c.jpegSizeCount = jpegs.length;
                e.jpegSizes = jpegs;
                e.previewSizes = previews;
                e.jpegSizesText = sizesText(jpegs, 7);
                e.previewSize = choosePreviewSize(previews, 0, 0);
                e.captureSize = chooseCaptureSize(jpegs);
                if (e.previewSize == null || e.captureSize == null) {
                    addFiltered(cat, id, "无法选择有效预览/JPEG 尺寸（preview=" + e.previewSize + ", capture=" + e.captureSize + "）");
                    continue;
                }

                candidates.add(c);
                entries.add(e);
                Log.i(TAG, "ENUM usable id=" + id + " facing=" + CameraRanking.facingName(c.facing)
                        + " level=" + CameraRanking.levelName(c.hardwareLevel)
                        + " maxJpeg=" + c.maxJpegW + "x" + c.maxJpegH + " jpegSizes=" + c.jpegSizeCount
                        + " preview=" + e.previewSize + " capture=" + e.captureSize
                        + " caps=" + c.capabilitiesText + " physIds=" + e.physicalIds
                        + " af=" + c.hasAf + " flash=" + c.hasFlash);
            } catch (CameraAccessException e) {
                addFiltered(cat, id, "getCameraCharacteristics CameraAccessException code=" + e.getReason() + ": " + e.getMessage());
                cat.errors.add("id=" + id + " CameraAccessException: " + e.getMessage());
            } catch (Throwable t) {
                addFiltered(cat, id, "getCameraCharacteristics 失败: " + describe(t));
                cat.errors.add("id=" + id + ": " + describe(t));
            }
        }

        CameraRanking.scoreAll(candidates);
        Collections.sort(entries, new Comparator<Entry>() {
            @Override
            public int compare(Entry a, Entry b) {
                return Double.compare(b.candidate.score, a.candidate.score);
            }
        });
        cat.usable.addAll(entries);
        cat.elapsedMs = System.currentTimeMillis() - t0;
        Log.i(TAG, "ENUM done ids=" + cat.allIds.size() + " usable=" + cat.usable.size()
                + " filtered=" + cat.filtered.size() + " errors=" + cat.errors.size()
                + " elapsedMs=" + cat.elapsedMs);
        for (Entry e : cat.usable) {
            Log.i(TAG, "ENUM ranked id=" + e.cameraId + " score=" + e.candidate.score
                    + " recommended=" + e.candidate.recommended + " equiv=" + e.candidate.equivText);
        }
        for (Filtered f : cat.filtered) Log.i(TAG, "ENUM filtered id=" + f.cameraId + " reason=" + f.reason);
        for (String err : cat.errors) Log.w(TAG, "ENUM error " + err);
        return cat;
    }

    private static void addFiltered(Catalog cat, String id, String reason) {
        Filtered f = new Filtered();
        f.cameraId = id;
        f.reason = reason;
        cat.filtered.add(f);
        Log.i(TAG, "ENUM filtered id=" + id + " reason=" + reason);
    }

    private static String describe(Throwable t) {
        String msg = t.getMessage();
        return t.getClass().getSimpleName() + (msg == null || msg.isEmpty() ? "" : ": " + msg);
    }

    /** Multi-line detail list of every usable camera (for the UI panel). */
    public static String formatUsableList(Catalog cat) {
        if (cat == null) return "（尚未枚举）";
        if (cat.usable.isEmpty()) return "（无可用相机）";
        StringBuilder sb = new StringBuilder();
        for (Entry e : cat.usable) {
            CameraRanking.Candidate c = e.candidate;
            sb.append(c.recommended ? "★ 推荐  " : "•  ")
                    .append("ID ").append(c.id).append(" · ").append(CameraRanking.facingName(c.facing))
                    .append(" · ").append(CameraRanking.levelName(c.hardwareLevel))
                    .append('\n');
            sb.append("   最大 JPEG ").append(c.maxJpegW).append('x').append(c.maxJpegH)
                    .append(String.format(Locale.US, "（%.1f MP，共 %d 种）", c.maxJpegPixels() / 1_000_000.0, c.jpegSizeCount))
                    .append(" · 35mm 等效 ").append(c.equivText).append('\n');
            sb.append("   物理传感器 ");
            if (c.sensorWidthMm > 0 && c.sensorHeightMm > 0) {
                sb.append(String.format(Locale.US, "%.2f×%.2f mm", c.sensorWidthMm, c.sensorHeightMm));
            } else sb.append("未知");
            sb.append(" · 像素阵列 ").append(c.pixelArrayW).append('x').append(c.pixelArrayH);
            sb.append(" · 焦距 ");
            if (c.focalLengthsMm != null && c.focalLengthsMm.length > 0) {
                sb.append(String.format(Locale.US, "%.2f", c.focalLengthsMm[0]));
                for (int i = 1; i < c.focalLengthsMm.length; i++) {
                    sb.append(String.format(Locale.US, "/%.2f", c.focalLengthsMm[i]));
                }
                sb.append(" mm");
            } else sb.append("未知");
            sb.append(" · 光圈 f/").append(Double.isNaN(c.aperture) ? "?" : String.format(Locale.US, "%.1f", c.aperture)).append('\n');
            sb.append("   AF ").append(c.hasAf ? "✓" : "✗").append(" · 闪光 ").append(c.hasFlash ? "✓" : "✗")
                    .append(" · 预览 ").append(e.previewSize.getWidth()).append('x').append(e.previewSize.getHeight())
                    .append(" · 拍照选用 ").append(e.captureSize.getWidth()).append('x').append(e.captureSize.getHeight())
                    .append(String.format(Locale.US, " · 评分 %.0f（后置%d+焦段%d+像素%d+级别%d+其他%d）",
                            c.score, c.scoreFacing, c.scoreFocal, c.scoreResolution, c.scoreLevel, c.scoreExtras))
                    .append('\n');
            sb.append("   能力 ").append(c.capabilitiesText.isEmpty() ? "（未报告）" : c.capabilitiesText);
            if (!e.physicalIds.isEmpty()) sb.append(" · 物理ID ").append(e.physicalIds);
            sb.append(" · sensorOrientation ").append(e.sensorOrientation).append("°\n");
            if (!e.unavailableReason.isEmpty()) sb.append("   ⚠ 最近打开失败：").append(e.unavailableReason).append('\n');
        }
        return sb.toString().trim();
    }

    public static String formatFilteredList(Catalog cat) {
        if (cat == null) return "（尚未枚举）";
        if (cat.filtered.isEmpty() && cat.errors.isEmpty()) return "（无被过滤相机 / 无异常）";
        StringBuilder sb = new StringBuilder();
        for (Filtered f : cat.filtered) {
            sb.append("• ID ").append(f.cameraId).append(" · 不可用：").append(f.reason).append('\n');
        }
        for (String err : cat.errors) sb.append("• 异常：").append(err).append('\n');
        return sb.toString().trim();
    }
}
