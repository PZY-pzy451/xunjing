package com.xunjing.slam;

import android.content.Context;
import android.util.Log;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * v3.1 single source of truth for semantic class labels, fixed per-class colours and indoor groups.
 *
 * Loaded from assets/mono/indoor_classes.json (built from semantic-dev task21 android_ready:
 * OIV7-601 indoor-biased model labels + class_colors + allowlist).  Every view (2D YOLO box,
 * HUD/3D semantic points, object centres, legend, saved map colours) calls colorForClass() so
 * a class has exactly one fixed colour everywhere.  v3.1 adds COCO-80→OIV7 canonical mapping
 * (all 80 COCO classes map to an OIV7 equivalent id/color/label via task21 coco80_fallback),
 * plus the OIV7 new_indoor 29 set for the hybrid auxiliary detector. Old maps keep saved colours.
 */
public final class IndoorSemantics {
    private static final String TAG = "IndoorSemantics";
    private static final String ASSET = "mono/indoor_classes.json";
    public static final int[] PALETTE = {
            0x34D399, 0x60A5FA, 0xF472B6, 0xFBBF24, 0xA78BFA, 0x2DD4BF, 0xFB7185, 0x93C5FD,
            0x86EFAC, 0xFDE68A, 0xFCA5A5, 0xC4B5FD, 0x5EEAD4, 0xFDBA74, 0x7DD3FC, 0xF9A8D4
    };
    private static final String[] FALLBACK_GROUPS = {"家具", "家电/设备", "人/生物", "容器/杂物", "结构/门窗", "其他室内", "未分组"};
    private static final List<String> groupOrder = new ArrayList<>();
    private static final Map<Integer, String> en = new LinkedHashMap<>();
    private static final Map<Integer, String> zh = new LinkedHashMap<>();
    private static final Map<Integer, Integer> color = new LinkedHashMap<>();
    private static final Map<Integer, String> group = new LinkedHashMap<>();
    private static final Set<Integer> allowed = new LinkedHashSet<>();
    private static final Set<Integer> newIndoor = new LinkedHashSet<>();
    private static final Map<Integer, Integer> cocoCanon = new LinkedHashMap<>();
    private static final Map<Integer, String> cocoEn = new LinkedHashMap<>();
    private static final Map<Integer, String> cocoZh = new LinkedHashMap<>();
    private static final Map<Integer, Integer> cocoColor = new LinkedHashMap<>();
    private static int cocoCount = 0;
    private static boolean allowlistEnabled = false;
    private static boolean loaded = false;
    private static String modelName = "yolov8n-oiv7-320.onnx";
    private static String modelNote = "";
    private static float defaultConf = 0.30f;

    private IndoorSemantics() {}

    public static synchronized void load(Context ctx) {
        if (loaded) return;
        loaded = true;
        try (InputStream in = ctx.getAssets().open(ASSET)) {
            byte[] b = new byte[in.available()]; int off = 0; while (off < b.length) { int r = in.read(b, off, b.length - off); if (r < 0) break; off += r; }
            JSONObject o = new JSONObject(new String(b, 0, off, StandardCharsets.UTF_8));
            modelName = o.optString("model", modelName);
            modelNote = o.optString("note", "");
            defaultConf = (float) o.optDouble("default_conf", 0.30);
            groupOrder.clear();
            JSONArray ga = o.optJSONArray("groups");
            if (ga != null) for (int i = 0; i < ga.length(); i++) { JSONObject g = ga.optJSONObject(i); if (g != null) groupOrder.add(g.optString("zh", g.optString("id", "?"))); }
            JSONArray arr = o.optJSONArray("classes");
            if (arr != null) for (int i = 0; i < arr.length(); i++) {
                JSONObject c = arr.optJSONObject(i); if (c == null) continue;
                int id = c.optInt("id", i);
                en.put(id, c.optString("en", "class_" + id));
                zh.put(id, c.optString("zh", c.optString("en", "类别" + id)));
                color.put(id, parseColor(c.optString("color", ""), id));
                group.put(id, c.optString("group", "未分组"));
                if (c.optBoolean("allow", false)) allowed.add(id);
            }
            JSONArray ni = o.optJSONArray("new_indoor");
            if (ni != null) for (int i = 0; i < ni.length(); i++) newIndoor.add(ni.optInt(i));
            JSONArray ca = o.optJSONArray("coco80");
            if (ca != null) for (int i = 0; i < ca.length(); i++) {
                JSONObject c = ca.optJSONObject(i); if (c == null) continue;
                int cid = c.optInt("id", i);
                int canon = c.optInt("oiv7_class_id", c.optInt("canonical_id", cid));
                cocoCanon.put(cid, canon); cocoEn.put(cid, c.optString("en", "coco_" + cid)); cocoZh.put(cid, c.optString("zh", cocoEn.get(cid)));
                cocoColor.put(cid, parseColor(c.optString("color", ""), canon));
            }
            cocoCount = cocoCanon.size();
            allowlistEnabled = o.optBoolean("allowlist_enabled", !allowed.isEmpty()) && !allowed.isEmpty();
            Log.i(TAG, "LOADED classes=" + en.size() + " allowlist=" + allowed.size() + " newIndoor=" + newIndoor.size() + " coco80=" + cocoCount + " defaultConf=" + defaultConf + " model=" + modelName);
        } catch (Throwable t) {
            Log.w(TAG, "no indoor_classes.json (" + t + "); using fixed palette fallback + native/COCO labels");
        }
    }

    private static int parseColor(String s, int id) {
        try {
            if (s != null && s.startsWith("#")) return Integer.parseInt(s.substring(1), 16) & 0xFFFFFF;
            if (s != null && !s.isEmpty()) return Integer.parseInt(s.replace("#", ""), 16) & 0xFFFFFF;
        } catch (Throwable ignored) {}
        return PALETTE[Math.floorMod(id, PALETTE.length)];
    }

    public static String nameEn(int id, String fallback) { String s = en.get(id); return s != null ? s : (fallback == null || fallback.isEmpty() ? ("class_" + id) : fallback); }
    public static String nameZh(int id, String fallback) { String s = zh.get(id); return s != null ? s : (fallback == null || fallback.isEmpty() ? ("类别" + id) : fallback); }
    public static String groupOf(int id) { String s = group.get(id); return s != null ? s : "未分组"; }
    public static String[] groups() { return groupOrder.isEmpty() ? FALLBACK_GROUPS : groupOrder.toArray(new String[0]); }

    /** Fixed unique colour for a semantic class id; same value in 2D box, 3D point, object centre, legend, map JSON. */
    public static int colorForClass(int id) {
        Integer c = color.get(id);
        if (c != null) return c;
        return PALETTE[Math.floorMod(id, PALETTE.length)];
    }

    // ---- v3.1 COCO-80 canonical mapping (all 80 → OIV7 equivalent id/color/label) ----
    public static int canonicalForCoco(int cocoId) { Integer c = cocoCanon.get(cocoId); return c != null ? c : (1000 + Math.max(0, cocoId)); }
    public static int cocoColorRgb(int cocoId) { Integer c = cocoColor.get(cocoId); return c != null ? c : colorForClass(canonicalForCoco(cocoId)); }
    public static String cocoNameEn(int cocoId) { String s = cocoEn.get(cocoId); return s != null ? s : ("coco_" + cocoId); }
    public static String cocoNameZh(int cocoId) { String s = cocoZh.get(cocoId); return s != null ? s : cocoNameEn(cocoId); }
    public static int cocoCount() { return cocoCount; }
    public static boolean isNewIndoor(int id) { return newIndoor.contains(id); }
    public static int newIndoorCount() { return newIndoor.size(); }
    public static Set<Integer> newIndoorIds() { return newIndoor; }

    public static boolean isAllowed(int id) { return !allowlistEnabled || allowed.contains(id); }
    public static boolean allowlistEnabled() { return allowlistEnabled; }
    public static float defaultConf() { return defaultConf; }
    public static String modelName() { return modelName; }
    public static String modelNote() { return modelNote; }
    public static boolean loadedFromAsset() { return !en.isEmpty(); }
    public static int knownClasses() { return en.size(); }

    /** Legend entries grouped by semantic group: group -> list of {id,zh,en,color,allowed}. */
    public static Map<String, List<JSONObject>> legend() {
        Map<String, List<JSONObject>> out = new LinkedHashMap<>();
        for (String g : groups()) out.put(g, new ArrayList<JSONObject>());
        for (Integer id : en.keySet()) {
            String g = groupOf(id); if (!out.containsKey(g)) out.put(g, new ArrayList<JSONObject>());
            try {
                JSONObject o = new JSONObject(); o.put("id", id); o.put("zh", nameZh(id, "")); o.put("en", nameEn(id, "")); o.put("color", colorForClass(id)); o.put("allowed", allowed.isEmpty() || allowed.contains(id));
                out.get(g).add(o);
            } catch (Throwable ignored) {}
        }
        return out;
    }
}
