package com.xunjing.slam;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.view.MotionEvent;
import android.view.View;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/**
 * v3.0 2D top-view navigation grid (occupancy / free / blocked, trajectory, semantic objects,
 * current pose arrow, goal marker and A* path).  Touching the grid selects a target; the activity
 * converts the cell to a world point via the spatial grid frame and runs A*.
 */
public final class SpatialGridView extends View {
    public interface OnTarget { void onTarget(double[] world); }
    private OnTarget listener;
    private int cols = 0, rows = 0;
    private int[] occ = new int[0];
    private double[] origin = new double[3], u = new double[]{1, 0, 0}, v = new double[]{0, 0, 1};
    private double cu = 1;
    private boolean metric = false;
    private final List<double[]> traj = new ArrayList<>(); // grid-uv coordinates
    private final List<double[]> objs = new ArrayList<>(); // u,v,r,g,b,classId
    private final List<String> objLabels = new ArrayList<>();
    private int[] startCell, goalCell;
    private int[][] pathCells = new int[0][];
    private final Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG), line = new Paint(Paint.ANTI_ALIAS_FLAG), text = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float left, top, cw, ch;
    private float density;

    public SpatialGridView(Context c) {
        super(c);
        density = c.getResources().getDisplayMetrics().density;
        fill.setStyle(Paint.Style.FILL);
        line.setStyle(Paint.Style.STROKE);
        line.setStrokeWidth(1.2f * density);
        text.setColor(Color.parseColor("#EAF3F8"));
        text.setTextSize(10f * density);
        setBackgroundColor(Color.parseColor("#08131B"));
        setMinimumHeight((int) (300 * density));
    }

    public void setOnTarget(OnTarget l) { listener = l; }
    public void setData(JSONObject spatial, JSONObject map) {
        traj.clear(); objs.clear(); objLabels.clear(); startCell = null; goalCell = null; pathCells = new int[0][];
        try {
            JSONObject nav = spatial.optJSONObject("navigation");
            JSONObject g = nav == null ? null : nav.optJSONObject("grid");
            if (g == null) { cols = rows = 0; invalidate(); return; }
            cols = g.optInt("cols"); rows = g.optInt("rows");
            JSONArray oa = g.optJSONArray("occupancy");
            occ = new int[cols * rows];
            for (int i = 0; i < occ.length && oa != null; i++) occ[i] = oa.optInt(i, 1);
            origin = arr3(g.optJSONArray("origin_world")); u = arr3(g.optJSONArray("u")); v = arr3(g.optJSONArray("v"));
            cu = g.optDouble("cell_units", 1.0); metric = !g.optBoolean("relative_fallback", true);
            if (map != null) {
                JSONArray ta = map.optJSONArray("trajectory");
                if (ta != null) for (int i = 0; i < ta.length(); i++) {
                    JSONObject p = ta.optJSONObject(i); if (p == null) continue;
                    JSONArray t = p.optJSONArray("twc"); if (t == null || t.length() < 3) continue;
                    double[] uv = toUV(t.optDouble(0), t.optDouble(1), t.optDouble(2));
                    traj.add(uv);
                }
                JSONArray os = map.optJSONArray("objects");
                if (os != null) for (int i = 0; i < os.length(); i++) {
                    JSONObject o = os.optJSONObject(i); if (o == null) continue;
                    JSONArray c = o.optJSONArray("center"); if (c == null || c.length() < 3) continue;
                    double[] uv = toUV(c.optDouble(0), c.optDouble(1), c.optDouble(2));
                    int cls = o.optInt("class_id", 0);
                    int col = IndoorSemantics.colorForClass(cls);
                    objs.add(new double[]{uv[0], uv[1], (col >> 16) & 255, (col >> 8) & 255, col & 255, cls});
                    objLabels.add(o.optString("class_zh", "") + " " + o.optString("class_en", ""));
                }
            }
            Object sc = nav.opt("start_cell");
            if (sc instanceof JSONArray) startCell = new int[]{((JSONArray) sc).optInt(0), ((JSONArray) sc).optInt(1)};
            JSONObject path = nav.optJSONObject("current_path");
            if (path != null && path.optBoolean("reached", false)) {
                goalCell = new int[]{path.getJSONArray("goal_cell").optInt(0), path.getJSONArray("goal_cell").optInt(1)};
                JSONArray pc = path.optJSONArray("path_cells");
                if (pc != null) { pathCells = new int[pc.length()][]; for (int i = 0; i < pc.length(); i++) { JSONArray a = pc.optJSONArray(i); pathCells[i] = new int[]{a.optInt(0), a.optInt(1)}; } }
            } else if (path != null) {
                Object gc = path.opt("goal_cell"); if (gc instanceof JSONArray) goalCell = new int[]{((JSONArray) gc).optInt(0), ((JSONArray) gc).optInt(1)};
                pathCells = new int[0][];
            }
        } catch (Throwable ignored) {}
        invalidate();
    }

    /** Update just the placed goal & path after an A* run (keeps grid). */
    public void setPath(JSONObject path) {
        pathCells = new int[0][]; goalCell = null;
        try {
            if (path != null) {
                if (path.has("goal_cell") && !path.isNull("goal_cell")) goalCell = new int[]{path.getJSONArray("goal_cell").optInt(0), path.getJSONArray("goal_cell").optInt(1)};
                if (path.optBoolean("reached", false)) {
                    JSONArray pc = path.optJSONArray("path_cells");
                    if (pc != null) { pathCells = new int[pc.length()][]; for (int i = 0; i < pc.length(); i++) { JSONArray a = pc.optJSONArray(i); if (a != null) pathCells[i] = new int[]{a.optInt(0), a.optInt(1)}; } }
                }
            }
        } catch (Throwable ignored) {}
        invalidate();
    }

    private double[] toUV(double x, double y, double z) { double dx = x - origin[0], dy = y - origin[1], dz = z - origin[2]; return new double[]{dx * u[0] + dy * u[1] + dz * u[2], dx * v[0] + dy * v[1] + dz * v[2]}; }
    private double[] cellUVcenter(int i, int j) { return new double[]{(i + 0.5) * cu, (j + 0.5) * cu}; }

    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        int W = getWidth(), H = getHeight();
        if (cols < 2 || rows < 2) {
            text.setTextAlign(Paint.Align.CENTER);
            c.drawText("尚无导航栅格（需先加载/计算空间地图）", W / 2f, H / 2f, text);
            return;
        }
        float pad = 12 * density;
        float availW = W - 2 * pad, availH = H - 2 * pad;
        float scale = Math.min(availW / cols, availH / rows);
        cw = scale; ch = scale;
        left = pad + (availW - cols * scale) / 2f;
        top = pad + (availH - rows * scale) / 2f;
        // paper background for grid
        fill.setColor(Color.parseColor("#0B1B25"));
        c.drawRect(left, top, left + cols * scale, top + rows * scale, fill);
        for (int j = 0; j < rows; j++) for (int i = 0; i < cols; i++) {
            int vv = occ[j * cols + i];
            int col = vv == 2 ? 0xFFB45309 : (vv == 3 ? 0xFF5B1A1A : (vv == 1 ? 0xFF0F2A2A : 0xFF24313A));
            fill.setColor(col); fill.setAlpha(vv == 1 ? 170 : 235);
            float x = left + i * scale, y = top + j * scale;
            c.drawRect(x + 0.5f, y + 0.5f, x + scale - 0.5f, y + scale - 0.5f, fill);
        }
        // outer border + light grid lines
        line.setColor(Color.parseColor("#2C4A5A")); line.setStrokeWidth(1f);
        for (int i = 0; i <= cols; i++) c.drawLine(left + i * scale, top, left + i * scale, top + rows * scale, line);
        for (int j = 0; j <= rows; j++) c.drawLine(left, top + j * scale, left + cols * scale, top + j * scale, line);
        // trajectory (teal)
        if (traj.size() > 1) {
            line.setColor(0xFF2DD4BF); line.setStrokeWidth(2.2f * density); line.setStyle(Paint.Style.STROKE);
            Path p = new Path();
            for (int i = 0; i < traj.size(); i++) {
                float x = left + (float) (traj.get(i)[0] / cu) * scale, y = top + (float) (traj.get(i)[1] / cu) * scale;
                if (i == 0) p.moveTo(x, y); else p.lineTo(x, y);
            }
            c.drawPath(p, line);
        }
        // semantic objects (fixed class colour)
        for (int k = 0; k < objs.size(); k++) {
            double[] o = objs.get(k);
            float x = left + (float) (o[0] / cu) * scale, y = top + (float) (o[1] / cu) * scale;
            fill.setColor(Color.rgb((int) o[2], (int) o[3], (int) o[4]));
            c.drawCircle(x, y, 5.5f * density, fill);
            line.setColor(Color.WHITE); line.setStrokeWidth(1.2f * density); c.drawCircle(x, y, 5.5f * density, line);
            text.setColor(Color.rgb((int) o[2], (int) o[3], (int) o[4])); text.setTextSize(9.5f * density); text.setTextAlign(Paint.Align.LEFT);
            c.drawText(objLabels.get(k), x + 7 * density, y - 5 * density, text);
        }
        // A* path (bright yellow) with point dots
        if (pathCells.length > 1) {
            line.setColor(0xFFFFE066); line.setStrokeWidth(4f * density); line.setStyle(Paint.Style.STROKE);
            Path p = new Path();
            for (int k = 0; k < pathCells.length; k++) {
                double[] uv = cellUVcenter(pathCells[k][0], pathCells[k][1]);
                float x = left + (float) (uv[0] / cu) * scale, y = top + (float) (uv[1] / cu) * scale;
                if (k == 0) p.moveTo(x, y); else p.lineTo(x, y);
            }
            c.drawPath(p, line);
            fill.setColor(0xFFFFE066);
            for (int[] cell : pathCells) { double[] uv = cellUVcenter(cell[0], cell[1]); c.drawCircle(left + (float) (uv[0] / cu) * scale, top + (float) (uv[1] / cu) * scale, 3.2f * density, fill); }
        }
        // start / current pose arrow (amber)
        int sc[] = startCell;
        if (sc == null && !traj.isEmpty()) sc = new int[]{(int) (traj.get(traj.size() - 1)[0] / cu), (int) (traj.get(traj.size() - 1)[1] / cu)};
        if (sc != null) {
            double[] uv = cellUVcenter(sc[0], sc[1]);
            float x = left + (float) (uv[0] / cu) * scale, y = top + (float) (uv[1] / cu) * scale;
            fill.setColor(0xFFF3B54A);
            Path tri = new Path(); tri.moveTo(x, y - 9 * density); tri.lineTo(x - 6 * density, y + 6 * density); tri.lineTo(x + 6 * density, y + 6 * density); tri.close();
            c.drawPath(tri, fill);
        }
        // goal marker (cyan ring)
        int[] gc = goalCell;
        if (gc != null) {
            double[] uv = cellUVcenter(gc[0], gc[1]);
            float x = left + (float) (uv[0] / cu) * scale, y = top + (float) (uv[1] / cu) * scale;
            line.setColor(0xFF22D3EE); line.setStrokeWidth(2.6f * density); c.drawCircle(x, y, 8 * density, line);
            line.setStrokeWidth(1f * density); c.drawCircle(x, y, 12 * density, line);
        }
        // legend strip bottom
        text.setTextSize(9f * density); text.setTextAlign(Paint.Align.LEFT);
        float ly = H - 6 * density;
        fill.setColor(0xFF0F2A2A); c.drawRect(0, ly - 12 * density, 14 * density, ly, fill); text.setColor(0xFFCBD5E1); c.drawText("自由", 18 * density, ly, text);
        fill.setColor(0xFFB45309); c.drawRect(62 * density, ly - 12 * density, 76 * density, ly, fill); c.drawText("占据", 80 * density, ly, text);
        fill.setColor(0xFF5B1A1A); c.drawRect(124 * density, ly - 12 * density, 138 * density, ly, fill); c.drawText("膨胀", 142 * density, ly, text);
        text.setColor(0xFF94A3B8); text.setTextAlign(Paint.Align.RIGHT);
        c.drawText((metric ? "metric" : "relative") + " · " + cols + "×" + rows + " · 点选目标", W - 8 * density, ly, text);
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        if (e.getAction() == MotionEvent.ACTION_UP && cols >= 2 && listener != null) {
            int i = (int) Math.floor((e.getX() - left) / cw), j = (int) Math.floor((e.getY() - top) / ch);
            if (i >= 0 && j >= 0 && i < cols && j < rows) {
                double uu = (i + 0.5) * cu, vv = (j + 0.5) * cu;
                double[] w = new double[]{origin[0] + u[0] * uu + v[0] * vv, origin[1] + u[1] * uu + v[1] * vv, origin[2] + u[2] * uu + v[2] * vv};
                listener.onTarget(w);
                performClick();
                return true;
            }
        }
        return true;
    }
    @Override public boolean performClick() { super.performClick(); return true; }
    private static double[] arr3(JSONArray a) { return a == null ? new double[]{0, 0, 0} : new double[]{a.optDouble(0), a.optDouble(1), a.optDouble(2)}; }
    public int cols() { return cols; } public int rows() { return rows; }
}
