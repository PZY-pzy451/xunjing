package com.xunjing.slam;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Geometry snapshot consumed by both the live PiP renderer and the offline 3D
 * map viewer.  Constructed from the same JSON schema that is written to
 * mono_maps/<id>/map.json, so "what you saw live" == "what you load offline".
 */
public final class Mono3DScene {
    public float[] traj = new float[0];          // xyz per pose
    public float[] pts = new float[0];           // xyz non-semantic map points
    public float[] semPts = new float[0];        // xyz semantic map points
    public int[] semColors = new int[0];         // packed 0xRRGGBB per semantic point
    public float[] objCenters = new float[3 * 0];
    public int[] objColors = new int[0];
    public float[] objBounds = new float[6 * 0]; // minx,miny,minz,maxx,maxy,maxz
    public String[] objLabels = new String[0];
    public int[] objIds = new int[0];
    public float[] lastRwc = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    public float[] lastTwc = new float[3];
    public boolean hasPose = false;
    public float[] center = new float[]{0, 0, 0};
    public float radius = 1f;
    public String name = "";
    public int trajectoryPoses = 0, mapPointCount = 0, semanticPointCount = 0, objectCount = 0;
    // ---- v3.0 spatial layers (planes / lines / navigation grid / A* path) ----
    public float[] planeCorners = new float[0];   // 4 corners * 3 per plane
    public int[] planeColors = new int[0];
    public float[] lineSegs = new float[0];       // start,end * 3 per line
    public int[] lineColors = new int[0];
    public boolean hasGrid = false; public int gridCols = 0, gridRows = 0; public byte[] gridOcc = new byte[0];
    public float[] gridOrigin = new float[3], gridU = new float[]{1, 0, 0}, gridV = new float[]{0, 0, 1}, gridUp = new float[]{0, 1, 0};
    public float gridCellUnits = 1f; public boolean gridMetric = false;
    public float[] path = new float[0]; public boolean hasPath = false; public float[] goalWorld = null;
    // layer toggles (default all on)
    public boolean showPoints = true, showLines = true, showPlanes = true, showSemantics = true, showGrid = true, showTraj = true, showPath = true;
    public int planeCount = 0, lineCount = 0, pathPointCount = 0;

    public static Mono3DScene fromMapJson(JSONObject map) {
        Mono3DScene s = new Mono3DScene();
        if (map == null) return s;
        s.name = map.optString("name", "");
        try {
            List<Float> traj = new ArrayList<>();
            JSONArray ta = map.optJSONArray("trajectory");
            if (ta != null) {
                for (int i = 0; i < ta.length(); i++) {
                    JSONObject p = ta.optJSONObject(i);
                    if (p == null) continue;
                    JSONArray t = p.optJSONArray("twc");
                    JSONArray r = p.optJSONArray("Rwc");
                    if (t == null || t.length() < 3) continue;
                    traj.add((float) t.optDouble(0)); traj.add((float) t.optDouble(1)); traj.add((float) t.optDouble(2));
                    if (r != null && r.length() >= 9) {
                        for (int k = 0; k < 9; k++) s.lastRwc[k] = (float) r.optDouble(k);
                        for (int k = 0; k < 3; k++) s.lastTwc[k] = (float) t.optDouble(k);
                        s.hasPose = true;
                    }
                }
            }
            s.traj = toFloat(traj);
            s.trajectoryPoses = s.traj.length / 3;

            JSONArray mp = map.optJSONArray("map_points");
            List<Float> white = new ArrayList<>();
            List<Float> sem = new ArrayList<>();
            List<Integer> semCol = new ArrayList<>();
            if (mp != null) {
                for (int i = 0; i < mp.length(); i++) {
                    JSONObject p = mp.optJSONObject(i);
                    if (p == null) continue;
                    JSONArray xyz = p.optJSONArray("xyz");
                    if (xyz == null || xyz.length() < 3) continue;
                    float x = (float) xyz.optDouble(0), y = (float) xyz.optDouble(1), z = (float) xyz.optDouble(2);
                    if (!finite(x) || !finite(y) || !finite(z)) continue;
                    boolean classified = !p.optString("semantic_class", "").isEmpty() || p.optInt("semantic_class_id", -1) >= 0;
                    if (classified) {
                        sem.add(x); sem.add(y); sem.add(z);
                        semCol.add(colorOf(p, classColor(p.optInt("semantic_class_id", 0))));
                    } else {
                        white.add(x); white.add(y); white.add(z);
                    }
                }
            }
            s.mapPointCount = mp == null ? 0 : mp.length();
            // If semantic_points is explicitly present, use it for the colored subset (and drop duplicates from white).
            JSONArray sp = map.optJSONArray("semantic_points");
            if (sp != null && sp.length() > 0) {
                sem.clear(); semCol.clear();
                for (int i = 0; i < sp.length(); i++) {
                    JSONObject p = sp.optJSONObject(i);
                    if (p == null) continue;
                    JSONArray xyz = p.optJSONArray("xyz");
                    if (xyz == null || xyz.length() < 3) continue;
                    float x = (float) xyz.optDouble(0), y = (float) xyz.optDouble(1), z = (float) xyz.optDouble(2);
                    if (!finite(x) || !finite(y) || !finite(z)) continue;
                    sem.add(x); sem.add(y); sem.add(z);
                    semCol.add(colorOf(p, classColor(p.optInt("class_id", 0))));
                }
            }
            s.pts = toFloat(white);
            s.semPts = toFloat(sem);
            s.semColors = toInt(semCol);
            s.semanticPointCount = s.semPts.length / 3;

            JSONArray ob = map.optJSONArray("objects");
            if (ob != null) {
                List<Float> cs = new ArrayList<>(), bs = new ArrayList<>();
                List<Integer> cols = new ArrayList<>(), ids = new ArrayList<>();
                List<String> labels = new ArrayList<>();
                for (int i = 0; i < ob.length(); i++) {
                    JSONObject o = ob.optJSONObject(i);
                    if (o == null) continue;
                    JSONArray c = o.optJSONArray("center");
                    if (c == null || c.length() < 3) continue;
                    float cx = (float) c.optDouble(0), cy = (float) c.optDouble(1), cz = (float) c.optDouble(2);
                    if (!finite(cx) || !finite(cy) || !finite(cz)) continue;
                    JSONArray mn = o.optJSONArray("bbox_min"), mx = o.optJSONArray("bbox_max");
                    float[] b = new float[]{cx - .2f, cy - .2f, cz - .2f, cx + .2f, cy + .2f, cz + .2f};
                    if (mn != null && mn.length() >= 3) { b[0] = (float) mn.optDouble(0); b[1] = (float) mn.optDouble(1); b[2] = (float) mn.optDouble(2); }
                    if (mx != null && mx.length() >= 3) { b[3] = (float) mx.optDouble(0); b[4] = (float) mx.optDouble(1); b[5] = (float) mx.optDouble(2); }
                    cs.add(cx); cs.add(cy); cs.add(cz);
                    for (float v : b) bs.add(v);
                    cols.add(colorOf(o, classColor(o.optInt("class_id", 0))));
                    ids.add(o.optInt("id", i));
                    String zh = o.optString("class_zh", ""), en = o.optString("class_en", "");
                    double sc = o.optDouble("score", 0);
                    String lab = (zh.isEmpty() ? en : zh) + (en.isEmpty() || zh.equals(en) ? "" : " · " + en) + String.format(java.util.Locale.US, "  %.2f", sc);
                    labels.add(lab);
                }
                s.objCenters = toFloat(cs); s.objBounds = toFloat(bs); s.objColors = toInt(cols);
                s.objIds = toInt(ids); s.objLabels = labels.toArray(new String[0]);
            }
            s.objectCount = s.objLabels.length;
            // v3 spatial layers (if present; old v2 maps simply have none)
            JSONObject spatialObj = map.optJSONObject("spatial");
            if (spatialObj != null) {
                JSONObject geo = spatialObj.optJSONObject("geometry");
                if (geo != null) {
                    JSONArray pa = geo.optJSONArray("planes");
                    if (pa != null) {
                        List<Float> pc = new ArrayList<>(); List<Integer> pcol = new ArrayList<>();
                        for (int i = 0; i < pa.length(); i++) {
                            JSONObject p = pa.optJSONObject(i); if (p == null) continue;
                            JSONArray cn = p.optJSONArray("corners"); if (cn == null || cn.length() < 12) continue;
                            for (int k = 0; k < 12; k++) pc.add((float) cn.optDouble(k));
                            pcol.add(colorOf(p, 0x34D399));
                        }
                        s.planeCorners = toFloat(pc); s.planeColors = toInt(pcol); s.planeCount = s.planeColors.length;
                    }
                    JSONArray la = geo.optJSONArray("lines");
                    if (la != null) {
                        List<Float> lc = new ArrayList<>(); List<Integer> lcol = new ArrayList<>();
                        for (int i = 0; i < la.length(); i++) {
                            JSONObject l = la.optJSONObject(i); if (l == null) continue;
                            JSONArray a = l.optJSONArray("start"), b = l.optJSONArray("end");
                            if (a == null || b == null || a.length() < 3 || b.length() < 3) continue;
                            for (int k = 0; k < 3; k++) lc.add((float) a.optDouble(k));
                            for (int k = 0; k < 3; k++) lc.add((float) b.optDouble(k));
                            lcol.add(colorOf(l, 0xFFD93D));
                        }
                        s.lineSegs = toFloat(lc); s.lineColors = toInt(lcol); s.lineCount = s.lineColors.length;
                    }
                }
                JSONObject nav = spatialObj.optJSONObject("navigation");
                if (nav != null) {
                    JSONObject gr = nav.optJSONObject("grid");
                    if (gr != null) {
                        int C = gr.optInt("cols"), R = gr.optInt("rows");
                        JSONArray oa = gr.optJSONArray("occupancy");
                        if (C >= 2 && R >= 2 && oa != null) {
                            s.gridCols = C; s.gridRows = R; s.gridOcc = new byte[C * R];
                            for (int i = 0; i < s.gridOcc.length; i++) s.gridOcc[i] = (byte) oa.optInt(i, 1);
                            s.gridOrigin = arr3(gr.optJSONArray("origin_world")); s.gridU = arr3(gr.optJSONArray("u")); s.gridV = arr3(gr.optJSONArray("v"));
                            if (gr.has("up")) s.gridUp = arr3(gr.optJSONArray("up"));
                            s.gridCellUnits = (float) gr.optDouble("cell_units", 1.0); s.gridMetric = !gr.optBoolean("relative_fallback", true); s.hasGrid = true;
                        }
                    }
                    JSONObject path = nav.optJSONObject("current_path");
                    if (path == null) path = nav.optJSONObject("last_astar");
                    if (path != null && path.optBoolean("reached", false)) {
                        JSONArray pw = path.optJSONArray("path_world");
                        if (pw != null) {
                            List<Float> pf = new ArrayList<>();
                            for (int i = 0; i < pw.length(); i++) { JSONArray q = pw.optJSONArray(i); if (q == null || q.length() < 3) continue; for (int k = 0; k < 3; k++) pf.add((float) q.optDouble(k)); }
                            s.path = toFloat(pf); s.pathPointCount = s.path.length / 3; s.hasPath = s.pathPointCount >= 2;
                        }
                    }
                    Object gw = nav.opt("goal_world");
                    if (path != null && path.has("goal_world") && !path.isNull("goal_world")) s.goalWorld = arr3(path.getJSONArray("goal_world"));
                }
            }
            s.computeBounds();
        } catch (Throwable t) {
            android.util.Log.w("Mono3DScene", "fromMapJson: " + t);
            s.computeBounds();
        }
        return s;
    }

    private static boolean finite(float v) { return !Float.isNaN(v) && !Float.isInfinite(v); }
    private static float[] arr3(JSONArray a) { return a == null ? new float[]{0, 0, 0} : new float[]{(float) a.optDouble(0), (float) a.optDouble(1), (float) a.optDouble(2)}; }

    private static float[] toFloat(List<Float> l) {
        float[] a = new float[l.size()];
        for (int i = 0; i < a.length; i++) a[i] = l.get(i);
        return a;
    }

    private static int[] toInt(List<Integer> l) {
        int[] a = new int[l.size()];
        for (int i = 0; i < a.length; i++) a[i] = l.get(i);
        return a;
    }

    public static int colorOf(JSONObject o, int fallback) {
        JSONArray c = o.optJSONArray("color");
        if (c != null && c.length() >= 3) {
            int r = Math.max(0, Math.min(255, c.optInt(0))), g = Math.max(0, Math.min(255, c.optInt(1))), b = Math.max(0, Math.min(255, c.optInt(2)));
            return (r << 16) | (g << 8) | b;
        }
        return fallback;
    }

    /** Stable semantic class palette (matches MonoSlamActivity.CLASS_PALETTE). */
    public static int classColor(int classId) {
        return IndoorSemantics.colorForClass(classId);
    }

    private void computeBounds() {
        int nT = traj.length / 3, nP = pts.length / 3, nS = semPts.length / 3, nO = objCenters.length / 3;
        if (nT + nP + nS + nO == 0) { center = new float[]{0, 0, 0}; radius = 1f; return; }
        // Robust framing: the monocular map has far outliers up to 100+ relative units while the
        // trajectory + semantic objects live in a much tighter region. Center on the trajectory
        // (median) blended with object centres, then pick radius from the 60th percentile of
        // map-point distances so the dense map fills the screen and distant outliers are clipped.
        float[] tmed = new float[3], omed = new float[3];
        boolean haveT = nT > 0, haveO = nO > 0;
        if (haveT) {
            float[] x = new float[nT], y = new float[nT], z = new float[nT];
            for (int i = 0; i < nT; i++) { x[i] = traj[3 * i]; y[i] = traj[3 * i + 1]; z[i] = traj[3 * i + 2]; }
            Arrays.sort(x); Arrays.sort(y); Arrays.sort(z); tmed[0] = x[nT / 2]; tmed[1] = y[nT / 2]; tmed[2] = z[nT / 2];
        }
        if (haveO) {
            float[] x = new float[nO], y = new float[nO], z = new float[nO];
            for (int i = 0; i < nO; i++) { x[i] = objCenters[3 * i]; y[i] = objCenters[3 * i + 1]; z[i] = objCenters[3 * i + 2]; }
            Arrays.sort(x); Arrays.sort(y); Arrays.sort(z); omed[0] = x[nO / 2]; omed[1] = y[nO / 2]; omed[2] = z[nO / 2];
        }
        if (haveT && haveO) { for (int k = 0; k < 3; k++) center[k] = 0.5f * (tmed[k] + omed[k]); }
        else if (haveT) { System.arraycopy(tmed, 0, center, 0, 3); }
        else if (haveO) { System.arraycopy(omed, 0, center, 0, 3); }
        else {
            // only map points: median
            int n = nP + nS; float[] x = new float[n], y = new float[n], z = new float[n]; int k = 0;
            for (int i = 0; i < nP; i++) { x[k] = pts[3 * i]; y[k] = pts[3 * i + 1]; z[k++] = pts[3 * i + 2]; }
            for (int i = 0; i < nS; i++) { x[k] = semPts[3 * i]; y[k] = semPts[3 * i + 1]; z[k++] = semPts[3 * i + 2]; }
            Arrays.sort(x); Arrays.sort(y); Arrays.sort(z); center[0] = x[n / 2]; center[1] = y[n / 2]; center[2] = z[n / 2];
        }
        float maxTO = 0f;
        for (int i = 0; i < nT; i++) maxTO = Math.max(maxTO, distToCenter(traj[3 * i], traj[3 * i + 1], traj[3 * i + 2]));
        for (int i = 0; i < nO; i++) maxTO = Math.max(maxTO, distToCenter(objCenters[3 * i], objCenters[3 * i + 1], objCenters[3 * i + 2]));
        int n = nP + nS;
        float r;
        if (n > 0) {
            float[] ds = new float[n]; int k = 0;
            for (int i = 0; i < nP; i++) ds[k++] = distToCenter(pts[3 * i], pts[3 * i + 1], pts[3 * i + 2]);
            for (int i = 0; i < nS; i++) ds[k++] = distToCenter(semPts[3 * i], semPts[3 * i + 1], semPts[3 * i + 2]);
            Arrays.sort(ds);
            r = ds[Math.min(n - 1, (int) Math.floor(n * 0.50f))];
        } else r = 0f;
        r = Math.max(r, maxTO * 1.35f);
        if (!(r > 1e-4f)) r = 1f;
        radius = r;
    }

    private float distToCenter(float x, float y, float z) {
        float dx = x - center[0], dy = y - center[1], dz = z - center[2];
        return (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
    }
}
