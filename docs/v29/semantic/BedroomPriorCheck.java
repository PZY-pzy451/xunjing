package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/** Host static check for v29 bedroom prior (pure Java lists/rules/metadata; no Android/AVD). */
public final class BedroomPriorCheck {
    private static int fails = 0;
    private static void ok(String name, boolean cond) { System.out.println((cond ? "PASS " : "FAIL ") + name); if (!cond) fails++; }
    private static void eq(String name, Object a, Object b) { ok(name + " [" + a + " vs " + b + "]", String.valueOf(a).equals(String.valueOf(b))); }

    public static void main(String[] args) throws Exception {
        // 1) scene normalisation / labels
        eq("normalize(null)", SemanticMapEngine.normalizeScene(null), "bedroom");
        eq("normalize(bedroom)", SemanticMapEngine.normalizeScene("bedroom"), "bedroom");
        eq("normalize(all)", SemanticMapEngine.normalizeScene("all"), "all");
        eq("normalize(ALL)", SemanticMapEngine.normalizeScene(" ALL "), "all");
        eq("normalize(garbage)", SemanticMapEngine.normalizeScene("kitchen"), "bedroom");
        eq("label(bedroom)", SemanticMapEngine.sceneLabel("bedroom"), "卧室（推荐）");
        eq("label(all)", SemanticMapEngine.sceneLabel("all"), "全部家居");

        // 2) class tables: 17 allowed + 7 suppressed = 24, disjoint, exact IDs/order
        int[] allowed = SemanticMapEngine.BEDROOM_ALLOWED_CLASSES;
        int[] suppressed = SemanticMapEngine.BEDROOM_SUPPRESSED_CLASSES;
        eq("allowed count", allowed.length, 17);
        eq("suppressed count", suppressed.length, 7);
        eq("allowed order", java.util.Arrays.toString(allowed), "[3, 0, 17, 7, 6, 2, 18, 19, 20, 22, 21, 23, 11, 9, 10, 8, 4]");
        eq("suppressed ids", java.util.Arrays.toString(suppressed), "[1, 5, 12, 13, 14, 15, 16]");
        boolean[] seen = new boolean[24]; boolean disjoint = true, full = true;
        for (int c : allowed) { if (seen[c]) disjoint = false; seen[c] = true; }
        for (int c : suppressed) { if (seen[c]) disjoint = false; seen[c] = true; }
        for (int c = 0; c < 24; c++) if (!seen[c]) full = false;
        ok("allowed/suppressed disjoint", disjoint);
        ok("union == 24 COCO home classes", full);
        eq("missing class count", SemanticMapEngine.BEDROOM_MISSING_CLASSES.length, 8);
        ok("missing mentions wardrobe", SemanticMapEngine.BEDROOM_MISSING_CLASSES[0].contains("wardrobe"));
        ok("missing mentions nightstand", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("nightstand"));
        ok("missing mentions lamp", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("lamp"));
        ok("missing mentions pillow", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("pillow"));
        ok("missing mentions blanket", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("blanket"));
        ok("missing mentions curtain", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("curtain"));
        ok("missing mentions mirror", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("mirror"));
        ok("missing mentions desk", java.util.Arrays.toString(SemanticMapEngine.BEDROOM_MISSING_CLASSES).contains("desk"));

        // 3) per-class gate thresholds (reflection of private gateRuleFor)
        Method gr = SemanticMapEngine.class.getDeclaredMethod("gateRuleFor", boolean.class, String.class, int.class);
        gr.setAccessible(true);
        Object bed = gr.invoke(null, true, "bedroom", 3);
        Object chair = gr.invoke(null, true, "bedroom", 0);
        Object book = gr.invoke(null, true, "bedroom", 17);
        Object allbed = gr.invoke(null, true, "all", 3);
        Object wh = gr.invoke(null, false, "bedroom", 3);
        eq("bed minScore", fld(bed, "minScore"), 0.2);
        eq("bed expandFrac", fld(bed, "expandFrac"), 0.08);
        eq("chair minScore", fld(chair, "minScore"), 0.25);
        eq("chair expandFrac", fld(chair, "expandFrac"), 0.06);
        eq("book minScore", fld(book, "minScore"), 0.3);
        eq("book expandFrac", fld(book, "expandFrac"), 0.04);
        eq("all bed minScore", fld(allbed, "minScore"), 0.3);
        eq("all bed expandFrac", fld(allbed, "expandFrac"), 0.04);
        eq("warehouse minScore", fld(wh, "minScore"), 0.3);

        // 4) bedroom object order: bed first, chair second, others rank 2
        Method rank = SemanticMapEngine.class.getDeclaredMethod("bedroomObjectRank", int.class);
        rank.setAccessible(true);
        eq("rank bed", rank.invoke(null, 3), 0);
        eq("rank chair", rank.invoke(null, 0), 1);
        eq("rank book", rank.invoke(null, 17), 2);

        // 5) buildBedroomPrior metadata with labels from home24 asset
        String raw = new String(Files.readAllBytes(Path.of("xunjing/android/app/src/main/assets/home_indoor_seg/home_deeplab_mobilenet_labels.json")), StandardCharsets.UTF_8);
        JSONArray src = new JSONObject(raw).getJSONArray("classes");
        SemanticMapEngine.ModelSpec ms = new SemanticMapEngine.ModelSpec();
        ms.key = "home24"; ms.targetClasses = 24; ms.classes = 25; ms.backgroundClass = 24; ms.labels = new JSONArray();
        for (int i = 0; i < src.length(); i++) {
            JSONObject o = src.getJSONObject(i);
            ms.labels.put(i, new JSONObject().put("en", o.optString("en", "class" + i)).put("zh", o.optString("zh", "")).put("color", o.optString("color", "#8899AA")));
        }
        eq("labels count", ms.labels.length(), 25);
        double[] gs = new double[24]; int[] px = new int[24]; double[] fr = new double[24];
        for (int c = 0; c < 24; c++) { Object r = gr.invoke(null, true, "bedroom", c); gs[c] = (Double) fld(r, "minScore"); px[c] = (Integer) fld(r, "expandPx"); fr[c] = (Double) fld(r, "expandFrac"); }
        Method bp = SemanticMapEngine.class.getDeclaredMethod("buildBedroomPrior", SemanticMapEngine.ModelSpec.class, boolean.class, String.class, boolean.class, double[].class, int[].class, double[].class, int.class, int.class);
        bp.setAccessible(true);
        JSONObject pBed = (JSONObject) bp.invoke(null, ms, true, "bedroom", true, gs, px, fr, 24, 2);
        Files.write(Path.of("docs/v29/semantic/bedroom_prior_sample.json"), pBed.toString(2).getBytes(StandardCharsets.UTF_8));
        eq("prior bedroom applied", pBed.optBoolean("applied"), true);
        eq("prior bedroom allowed n", pBed.optJSONArray("allowed_classes").length(), 17);
        eq("prior bedroom suppressed n", pBed.optJSONArray("suppressed_classes").length(), 7);
        eq("prior bedroom allowed[0] bed", pBed.optJSONArray("allowed_names").optString(0), "bed");
        eq("prior bedroom allowed[1] chair", pBed.optJSONArray("allowed_names").optString(1), "chair");
        eq("prior bedroom allowed last dining table", pBed.optJSONArray("allowed_names").optString(16), "dining table");
        eq("prior bedroom allowed full priority order", pBed.optJSONArray("allowed_names").toString(),
                "[\"bed\",\"chair\",\"book\",\"laptop\",\"tv\",\"potted plant\",\"clock\",\"vase\",\"teddy bear\",\"cup\",\"bottle\",\"bowl\",\"cell phone\",\"remote\",\"keyboard\",\"mouse\",\"dining table\"]");
        eq("prior bedroom gate map n", pBed.optJSONObject("gate_min_score_by_class").length(), 17);
        eq("prior bedroom expand map n", pBed.optJSONObject("gate_expand_by_class").length(), 17);
        eq("prior bedroom suppressed names", pBed.optJSONArray("suppressed_names").toString(), "[\"couch\",\"toilet\",\"microwave\",\"oven\",\"toaster\",\"sink\",\"refrigerator\"]");
        eq("prior bedroom gate bed", pBed.optJSONObject("gate_min_score_by_class").optDouble("bed", -1), 0.2);
        eq("prior bedroom gate chair", pBed.optJSONObject("gate_min_score_by_class").optDouble("chair", -1), 0.25);
        eq("prior bedroom gate book", pBed.optJSONObject("gate_min_score_by_class").optDouble("book", -1), 0.3);
        eq("prior bedroom gate has no couch", pBed.optJSONObject("gate_min_score_by_class").has("couch"), false);
        eq("prior bed expand", pBed.optJSONObject("gate_expand_by_class").optString("bed"), "4px+8%");
        eq("prior chair expand", pBed.optJSONObject("gate_expand_by_class").optString("chair"), "4px+6%");
        eq("prior book expand", pBed.optJSONObject("gate_expand_by_class").optString("book"), "4px+4%");
        eq("prior unknown reason", pBed.optString("unknown_reason"), "suppressed_by_scene");
        eq("prior alias", pBed.optString("unknown_reason_alias"), "not_in_bedroom_prior");
        eq("prior missing n", pBed.optJSONArray("missing_from_home24").length(), 8);
        ok("prior note mentions wardrobe", pBed.optString("note").contains("wardrobe"));
        ok("prior note says not new classes", pBed.optString("note").contains("不新增类别"));
        eq("prior suppressed detections", pBed.optInt("suppressed_detections_ignored"), 2);

        double[] gsAll = new double[24]; int[] pxAll = new int[24]; double[] frAll = new double[24];
        for (int c = 0; c < 24; c++) { Object r = gr.invoke(null, true, "all", c); gsAll[c] = (Double) fld(r, "minScore"); pxAll[c] = (Integer) fld(r, "expandPx"); frAll[c] = (Double) fld(r, "expandFrac"); }
        JSONObject pAll = (JSONObject) bp.invoke(null, ms, true, "all", false, gsAll, pxAll, frAll, 24, 0);
        Files.write(Path.of("docs/v29/semantic/all_scene_prior_sample.json"), pAll.toString(2).getBytes(StandardCharsets.UTF_8));
        eq("prior all applied", pAll.optBoolean("applied"), false);
        eq("prior all allowed n", pAll.optJSONArray("allowed_classes").length(), 24);
        eq("prior all suppressed n", pAll.optJSONArray("suppressed_classes").length(), 0);
        eq("prior all gate bed default", pAll.optJSONObject("gate_min_score_by_class").optDouble("bed", -1), 0.3);
        JSONObject pWh = (JSONObject) bp.invoke(null, ms, false, "all", false, new double[24], new int[24], new double[24], 24, 0);
        eq("prior warehouse applied", pWh.optBoolean("applied"), false);
        eq("prior warehouse allowed n", pWh.optJSONArray("allowed_classes").length(), 0);
        eq("prior warehouse suppressed n", pWh.optJSONArray("suppressed_classes").length(), 0);
        eq("prior warehouse scene", pWh.optString("scene_mode"), "warehouse7_ungated");

        System.out.println(fails == 0 ? "ALL_PASS" : ("FAILS=" + fails));
        if (fails != 0) System.exit(1);
    }
    private static Object fld(Object o, String n) throws Exception { Field f = o.getClass().getDeclaredField(n); f.setAccessible(true); return f.get(o); }
}
