package com.xunjing.slam;

import android.app.Activity;
import android.content.Context;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.InputType;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * v3.0 "空间地图 · 导航": 2D top-view occupancy grid + A* planning + geometry/ikd stats +
 * gravity/known-height/cell scale & grid panel + legend + save/export.  Planning only; never
 * drives hardware.  IMU (accelerometer) is read ONLY here, only for gravity anchoring, and is
 * never used by VO pose estimation (MonoSlamActivity main flow remains sensor-free).
 */
public final class SpatialMapActivity extends Activity {
    private static final String TAG = "SpatialMap";
    public static final String EXTRA_MAP_ID = "map_id";
    public static final String EXTRA_MAP_FILE = "map_file";
    public static final String EXTRA_SYNTHETIC = "synthetic";
    public static final String EXTRA_DENSE_NAV = "dense_nav_demo"; // v5.1 builtin dense ESDF demo (asset scene, never live/navigation-safe)
    public static final String EXTRA_DENSE_NAV_ASSET = "dense_nav_asset"; // v6.0: dense_nav/... or dense_nav_nearfield/... asset
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService exec = Executors.newSingleThreadExecutor();
    private JSONObject map, spatial, lastPath;
    private String mapId = "";
    private boolean synthetic = false, analyzing = false, legendOpen = false;
    private boolean denseNavDemo = false;
    private boolean nearfieldDemo = false;
    private String nearfieldAsset = "";
    private JSONObject nearfieldPlan = null;
    private int nearfieldGoalX = 93, nearfieldGoalY = 64;
    private String nearfieldGoalLabel = "默认 G0";
    private String nearfieldGoalSource = "default";
    private boolean nearfieldSmooth = false;
    private Button nearfieldSmoothBtn = null;
    private SpatialGridView gridView;
    private TextView status, routeText, scaleText, gravityText, sourceText, legendTitle;
    private LinearLayout legendBox;
    private EditText hEdit, cEdit;
    private Button gravityBtn, legendBtn;
    private double[] gravityDevice, upWorld;
    private String upSource = "", extNote = "";
    private SensorManager sensorManager; private Sensor accel; private final List<float[]> gravSamples = new ArrayList<>();
    private boolean gravSampling = false;
    private static final int GRAV_N = 40;
    private final SensorEventListener gravListener = new SensorEventListener() {
        @Override public void onSensorChanged(SensorEvent e) {
            if (!gravSampling) return;
            gravSamples.add(new float[]{e.values[0], e.values[1], e.values[2]});
            if (gravSamples.size() >= GRAV_N) finishGravity();
        }
        @Override public void onAccuracyChanged(Sensor s, int a) {}
    };
    private final Runnable gravTimeout = new Runnable() { @Override public void run() { if (gravSampling) finishGravity(); } };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        IndoorSemantics.load(this);
        final Window w = getWindow();
        w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        Intent it = getIntent();
        synthetic = it != null && it.getBooleanExtra(EXTRA_SYNTHETIC, false);
        // v5.1 Stage C: built-in dense DEMO 2D ESDF route scene (task-34). Static asset only; NOT from current camera,
        // NOT a safe route, NOT metric/gravity-aligned. Explicitly labelled in sourceText / routeText below.
        denseNavDemo = it != null && it.getBooleanExtra(EXTRA_DENSE_NAV, false);
        if (denseNavDemo) {
            String navAsset = it == null ? null : it.getStringExtra(EXTRA_DENSE_NAV_ASSET);
            if (navAsset == null || navAsset.isEmpty()) navAsset = "dense_nav/dense_nav_spatial_scene.json";
            final boolean nearfield = navAsset.startsWith("dense_nav_nearfield/");
            nearfieldDemo = nearfield; nearfieldAsset = navAsset;
            try {
                java.io.InputStream is = getAssets().open(navAsset);
                java.io.ByteArrayOutputStream bo = new java.io.ByteArrayOutputStream(); byte[] buf = new byte[8192]; int nr;
                while ((nr = is.read(buf)) > 0) bo.write(buf, 0, nr); is.close();
                map = new JSONObject(new String(bo.toByteArray(), java.nio.charset.StandardCharsets.UTF_8));
                spatial = map; mapId = nearfield ? "NEARFIELD_DEMO" : "DENSE_NAV_DEMO"; synthetic = false;
            } catch (Throwable t) { Log.e(TAG, "dense nav demo load failed " + navAsset, t); finish(); return; }
            AppLog.init(this); AppLog.installCrashHandler(this);
            AppLog.event("NAV", "open builtin " + (nearfield ? "nearfield" : "dense") + " ESDF demo scene asset=" + navAsset + (nearfield ? " (近场安全：仅已观测安全子区/相机起点限制见页面；仅离线 DEMO；不读实时相机/不驱动设备)" : " (仅已观测地面块；相机起点 unknown 不可安全规划；非米制静态2D)"));
            setContentView(buildUi());
            if (nearfield) {
                // v18.0.0: interactive goal selection + optional clearance-preserving smoothing (v16 planner base)
                boolean safeSc = navAsset.contains("safe_subarea");
                nearfieldGoalX = safeSc ? 93 : 35; nearfieldGoalY = safeSc ? 64 : 22;
                nearfieldGoalLabel = safeSc ? "默认 G0" : (navAsset.contains("camera_v3_unsafe") ? "默认 S0(v3)" : "默认 S0");
                nearfieldGoalSource = "default"; nearfieldSmooth = false;
                runNearfieldPlanner(false, nearfieldGoalX, nearfieldGoalY, nearfieldGoalLabel, nearfieldSmooth, nearfieldGoalSource);
            } else {
                gridView.setData(spatial, map);
                sourceText.setText("内置稠密地图路线（仅演示）· 已观测地面块 ESDF 路径 · 非米制 / 无重力 / 静态 2D 高度带（scene: dense_nav_spatial_scene.json）");
                routeText.setText("已显示内置稠密 DEMO 的 ESDF 可达示例：路线起点是片段起点，不是当前相机位置。\n真实相机起点附近无网格（unknown），不能从当前相机位置安全规划；本页不读取实时相机、不驱动设备、不保证安全。");
                routeText.setTextColor(getColor(R.color.studio_teal));
                routeText.setVisibility(View.VISIBLE);
            }
            Log.i(TAG, "SPATIAL_DENSE_NAV_DEMO loaded asset=" + navAsset + " cols=" + (spatial.optJSONObject("navigation") == null || spatial.optJSONObject("navigation").optJSONObject("grid") == null ? -1 : spatial.optJSONObject("navigation").optJSONObject("grid").optInt("cols")) + " rows=" + (spatial.optJSONObject("navigation") == null || spatial.optJSONObject("navigation").optJSONObject("grid") == null ? -1 : spatial.optJSONObject("navigation").optJSONObject("grid").optInt("rows")) + " (builtin demo only; not current-camera navigation)");
            return;
        }
        if (synthetic) {
            map = SpatialEngine.syntheticRoom();
            mapId = "SYNTHETIC_ROOM";
        } else {
            String mf = it == null ? null : it.getStringExtra(EXTRA_MAP_FILE);
            if (mf != null && !mf.isEmpty()) {
                try { map = new JSONObject(MonoMapStore.readText(new File(mf))); mapId = "live_snapshot"; synthetic = false; } catch (Throwable t) { Log.w(TAG, "read map file: " + t); }
            } else {
                mapId = it == null ? null : it.getStringExtra(EXTRA_MAP_ID);
                if (mapId != null && !mapId.isEmpty()) map = MonoMapStore.loadMap(this, mapId);
            }
            if (map == null) { MonoMapStore.Summary s = MonoMapStore.latestSummary(this); if (s != null) { map = s.map; mapId = s.id; } }
            if (map == null) { finish(); return; }
        }
        sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        accel = sensorManager == null ? null : sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        AppLog.init(this); AppLog.installCrashHandler(this);
        AppLog.event("NAV", "open spatial page mapId=" + mapId + " synthetic=" + synthetic);
        setContentView(buildUi());
        // Restore saved spatial annotation (ground/scale/grid/geometry/current path) on reopen.
        // This is what makes a saved gravity/known-height anchor survive app restarts: we reuse the
        // saved up/scale/grid instead of recomputing relative-only. The 3D viewer also reads map.spatial.
        JSONObject savedSp = synthetic ? null : map.optJSONObject("spatial");
        if (savedSp != null && savedSp.optJSONObject("anchor") != null) {
            try {
                spatial = savedSp;
                JSONObject an = spatial.getJSONObject("anchor");
                JSONArray uw = an.optJSONArray("up_world"); if (uw != null && uw.length() >= 3) upWorld = arr3(uw);
                JSONArray gd = an.optJSONArray("gravity_device"); if (gd != null && gd.length() >= 3) gravityDevice = arr3(gd);
                upSource = an.optString("up_source", ""); extNote = an.optString("extrinsic", "");
                JSONObject sc = an.optJSONObject("scale"); JSONObject gr = an.optJSONObject("grid");
                if (sc != null) { hEdit.setText(String.format(Locale.US, "%.2f", sc.optDouble("camera_height_m", 1.2))); if (sc.optBoolean("valid", false)) gravityText.setText("恢复自地图保存的锚定（" + an.optString("up_source", "saved up") + "）"); }
                if (gr != null) cEdit.setText(String.format(Locale.US, "%.2f", gr.optDouble("cell_m", 0.5)));
                lastPath = null; gridView.setData(spatial, map); updateSource(); updateTexts();
                JSONObject cp = spatial.optJSONObject("navigation") == null ? null : spatial.getJSONObject("navigation").optJSONObject("current_path");
                Log.i(TAG, "SPATIAL_RESTORED id=" + mapId + " saved_scale_valid=" + an.optBoolean("scale_valid", false) + " grid=" + (gr == null ? "?" : gr.optInt("cols") + "x" + gr.optInt("rows")) + " path=" + (cp != null && cp.optBoolean("reached", false)));
                if (cp != null && cp.has("goal_world") && !cp.isNull("goal_world")) runPlan(arr3(cp.getJSONArray("goal_world")));
                else updateAfterAnalyze();
            } catch (Throwable t) { Log.w(TAG, "restore spatial: " + t); runAnalyze(null, null, "", ""); }
            return;
        }
        // initial analysis (relative unless synthetic assumed up)
        runAnalyze(synthetic ? new double[]{0, 1, 0} : null, null, synthetic ? "SYNTHETIC假设 up=(0,1,0)（非传感器）" : "", synthetic ? "synthetic up; metric self-test only" : "");
    }

    private int dp(int v) { return MonoUi.dp(this, v); }
    private View buildUi() {
        FrameLayout root = new FrameLayout(this);
        root.setBackground(MonoUi.gradientBg());
        final ScrollView sv = new ScrollView(this);
        sv.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL);
        c.setPadding(dp(12), dp(10), dp(12), dp(24));
        // top bar
        LinearLayout topRow = new LinearLayout(this); topRow.setOrientation(LinearLayout.HORIZONTAL); topRow.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        topRow.addView(back);
        TextView title = MonoUi.title(this, "空间导航", 19, getColor(R.color.studio_text));
        LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); tlp.leftMargin = dp(8); topRow.addView(title, tlp);
        Button to3d = MonoUi.small(this, "3D 图层"); to3d.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { open3D(); } });
        topRow.addView(to3d);
        c.addView(topRow);
        sourceText = MonoUi.text(this, "", 10, getColor(R.color.studio_muted), Typeface.DEFAULT);
        sourceText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, c, sourceText, 4);

        // 2D nav grid card
        LinearLayout gcard = MonoUi.card(this);
        gcard.addView(MonoUi.bold(this, nearfieldDemo ? "2D 地图 · 点选目标 / 预设 goal · on-device ESDF" : "2D 地图 · 点一下选目标", 12, getColor(R.color.studio_teal)));
        gridView = new SpatialGridView(this);
        gridView.setOnTarget(new SpatialGridView.OnTarget() { @Override public void onTarget(double[] world) { onUserTarget(world); } });
        LinearLayout.LayoutParams glp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(360)); glp.topMargin = dp(6);
        gcard.addView(gridView, glp);
        TextView hint = MonoUi.text(this, nearfieldDemo ? "v18 本机 on-device ESDF+A*（EDT→clearance，r=0.30m，8邻接不切角）：**点 2D 地图任一格 → goal**，或用下方预设（默认 G0 / 可达 G1 [60,30] / 不安全 [34,22] / 异comp [20,57]）；S0→任意 goal；相机场景仍 start_not_passable 优先；平滑开关可选（clearance-preserving，默认关）。不采用资产 current_path；仅离线静态 2D DEMO / 非实时相机 / 不驱动设备。" : "点地图选一个目标，或直接点「开始规划」。路线只用于显示，不会控制设备。", 9.5f, getColor(R.color.studio_dim), Typeface.DEFAULT);
        hint.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, gcard, hint, 4);
        Button plan = MonoUi.pill(this, nearfieldDemo ? "重新 on-device 规划（当前 goal）" : "开始规划", true); plan.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (nearfieldDemo) runNearfieldPlanner(true, nearfieldGoalX, nearfieldGoalY, nearfieldGoalLabel, nearfieldSmooth, nearfieldGoalSource); else if (lastPath != null) runPlan(goalFromLastPath()); else presetPlan(); } });
        Button preset = MonoUi.small(this, "预设目标"); preset.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { if (nearfieldDemo) { boolean sc = nearfieldAsset.contains("safe_subarea"); runNearfieldPlanner(true, sc ? 93 : 35, sc ? 64 : 22, sc ? "默认 G0" : (nearfieldAsset.contains("camera_v3_unsafe") ? "默认 S0(v3)" : "默认 S0"), nearfieldSmooth, "preset_default"); } else presetPlan(); } });
        Button clear = MonoUi.small(this, "清除目标"); clear.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { clearPath(); } });
        MonoUi.addRow(this, gcard, 8, plan, preset, clear);
        if (nearfieldDemo) {
            final boolean safeSc0 = nearfieldAsset.contains("safe_subarea");
            final boolean v3Sc0 = nearfieldAsset.contains("camera_v3_unsafe");
            Button bg0 = MonoUi.small(this, safeSc0 ? "默认 G0 [93,64]" : "默认 S0 [35,22]");
            bg0.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runNearfieldPlanner(true, safeSc0 ? 93 : 35, safeSc0 ? 64 : 22, safeSc0 ? "默认 G0" : (v3Sc0 ? "默认 S0(v3)" : "默认 S0"), nearfieldSmooth, "preset_default"); } });
            Button bg1 = MonoUi.small(this, "可达 G1 [60,30]");
            bg1.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runNearfieldPlanner(true, 60, 30, "可达 G1", nearfieldSmooth, "preset_reachable"); } });
            MonoUi.addRow(this, gcard, 5, bg0, bg1);
            Button bbad = MonoUi.small(this, "不安全 [34,22]");
            bbad.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runNearfieldPlanner(true, 34, 22, "不安全 goal", nearfieldSmooth, "preset_unsafe"); } });
            Button bun = MonoUi.small(this, "异comp [20,57]");
            bun.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runNearfieldPlanner(true, 20, 57, "异comp goal", nearfieldSmooth, "preset_unreachable"); } });
            MonoUi.addRow(this, gcard, 5, bbad, bun);
            nearfieldSmoothBtn = MonoUi.small(this, nearfieldSmooth ? "平滑：开（clearance-preserving LOS）" : "平滑：关（原始 A*）");
            nearfieldSmoothBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { nearfieldSmooth = !nearfieldSmooth; runNearfieldPlanner(true, nearfieldGoalX, nearfieldGoalY, nearfieldGoalLabel, nearfieldSmooth, "smooth_toggle"); } });
            MonoUi.addTop(this, gcard, nearfieldSmoothBtn, 5);
            TextView gnote = MonoUi.text(this, "交互：点 2D 地图任一格 → goal（屏幕→cell；越界不触发、不 clamp）；预设：默认 / 可达 G1 [60,30] / 不安全 [34,22]（free 但 clearance 0.288<0.30 → goal_not_passable）/ 异comp [20,57]（comp211；S0 comp414 → unreachable）。相机起点场景任意 goal 仍 start_not_passable 优先。平滑：贪心 line-of-sight（只走 strict-passable 且 clearance ≥ 原始最小；线格全审计）；默认关（原始 A*），host 平滑参考 S0→G0 5.9923 m/0.3388 m/unk0。", 8.4f, getColor(R.color.studio_dim), Typeface.DEFAULT);
            gnote.setLineSpacing(MonoUi.dp(this, 2), 1.12f); MonoUi.addTop(this, gcard, gnote, 4);
        }
        routeText = MonoUi.text(this, "还没有路线：点地图选目标，或点「开始规划」。", 11, getColor(R.color.studio_text), Typeface.DEFAULT);
        routeText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, gcard, routeText, 6);
        MonoUi.addTop(this, c, gcard, 8);

        // v4.1: everything technical (grid/scale/gravity/geometry/index/legend) is folded under this toggle.
        final LinearLayout advancedBox = new LinearLayout(this); advancedBox.setOrientation(LinearLayout.VERTICAL); advancedBox.setVisibility(View.GONE);
        final Button advToggle = MonoUi.small(this, "校准地图尺寸 / 技术详情 ▾");
        advToggle.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) {
            boolean show = advancedBox.getVisibility() != View.VISIBLE;
            advancedBox.setVisibility(show ? View.VISIBLE : View.GONE);
            advToggle.setText(show ? "收起校准与技术详情 ▴" : "校准地图尺寸 / 技术详情 ▾");
            AppLog.event("NAV", "advanced details shown=" + show);
        } });
        MonoUi.addRow(this, c, 4, advToggle);

        // scale / gravity card
        LinearLayout scard = MonoUi.card(this);
        scard.addView(MonoUi.bold(this, "尺度与网格 · 重力 / 已知高度 / 格子", 12, getColor(R.color.studio_teal)));
        TextView gnote = MonoUi.text(this, "IMU（仅加速度计，静止采样）只用于重力→world up 与尺度/网格锚定，不进入 VO 位姿；相机-IMU 旋转来自标定档案 extrinsics（探索性，仅旋转，平移未标定）。无重力/无地面/无已知高度时保持 relative_unit，A* 只显示格数/相对单位，绝不伪造米制。", 9, getColor(R.color.studio_muted), Typeface.DEFAULT);
        gnote.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, scard, gnote, 4);
        LinearLayout row1 = new LinearLayout(this); row1.setOrientation(LinearLayout.HORIZONTAL); row1.setGravity(Gravity.CENTER_VERTICAL);
        hEdit = new EditText(this); hEdit.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); hEdit.setText("1.2"); hEdit.setTextColor(getColor(R.color.studio_text)); hEdit.setTextSize(12); hEdit.setBackground(MonoUi.rounded(getColor(R.color.studio_surface2), dp(8), dp(1), getColor(R.color.studio_border))); hEdit.setPadding(dp(8), dp(6), dp(8), dp(6));
        cEdit = new EditText(this); cEdit.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL); cEdit.setText(synthetic ? "0.25" : "0.5"); cEdit.setTextColor(getColor(R.color.studio_text)); cEdit.setTextSize(12); cEdit.setBackground(MonoUi.rounded(getColor(R.color.studio_surface2), dp(8), dp(1), getColor(R.color.studio_border))); cEdit.setPadding(dp(8), dp(6), dp(8), dp(6));
        row1.addView(MonoUi.text(this, "已知相机高度 H_m:", 10, getColor(R.color.studio_muted), Typeface.DEFAULT));
        LinearLayout.LayoutParams lp1 = new LinearLayout.LayoutParams(dp(70), ViewGroup.LayoutParams.WRAP_CONTENT); lp1.leftMargin = dp(4); lp1.rightMargin = dp(8); row1.addView(hEdit, lp1);
        row1.addView(MonoUi.text(this, "格子边长 cell_m:", 10, getColor(R.color.studio_muted), Typeface.DEFAULT));
        LinearLayout.LayoutParams lp2 = new LinearLayout.LayoutParams(dp(64), ViewGroup.LayoutParams.WRAP_CONTENT); lp2.leftMargin = dp(4); row1.addView(cEdit, lp2);
        MonoUi.addTop(this, scard, row1, 6);
        gravityBtn = MonoUi.pill(this, "采集重力（加速度计静止采样）", false); gravityBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { collectGravity(); } });
        Button calc = MonoUi.pill(this, "重新计算地面/尺度/网格", false); calc.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { runAnalyze(upWorld, gravityDevice, upSource, extNote); } });
        MonoUi.addRow(this, scard, 6, gravityBtn, calc);
        Button save = MonoUi.pill(this, "保存空间标注到地图", true); save.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { saveSpatial(); } });
        Button exp = MonoUi.small(this, "导出 PLY / CSV"); exp.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { exportCloud(); } });
        Button syn = MonoUi.small(this, "合成房间自检"); syn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(SpatialMapActivity.this, SpatialMapActivity.class).putExtra(EXTRA_SYNTHETIC, true)); finish(); } });
        MonoUi.addRow(this, scard, 6, save, exp, syn);
        gravityText = MonoUi.text(this, "重力：尚未采集", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        gravityText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, scard, gravityText, 6);
        scaleText = MonoUi.text(this, "", 10, getColor(R.color.studio_text), Typeface.DEFAULT);
        scaleText.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, scard, scaleText, 4);
        MonoUi.addTop(this, advancedBox, scard, 8);

        // status / stats card
        LinearLayout stcard = MonoUi.card(this);
        stcard.addView(MonoUi.bold(this, "几何 · 索引 · 性能（真实 on-device 实测）", 12, getColor(R.color.studio_teal)));
        status = MonoUi.text(this, "分析中…", 9, getColor(R.color.studio_muted), Typeface.MONOSPACE);
        status.setTextIsSelectable(true); status.setLineSpacing(dp(1), 1.12f); MonoUi.addTop(this, stcard, status, 4);
        MonoUi.addTop(this, advancedBox, stcard, 8);

        // legend collapsible
        LinearLayout lcard = MonoUi.card(this);
        LinearLayout lrow = new LinearLayout(this); lrow.setOrientation(LinearLayout.HORIZONTAL); lrow.setGravity(Gravity.CENTER_VERTICAL);
        legendTitle = MonoUi.bold(this, "语义图例 · 固定配色（OIV7 601 + COCO80→同义映射；2D/3D/对象/图例一致）", 11, getColor(R.color.studio_teal));
        lrow.addView(legendTitle, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        legendBtn = MonoUi.small(this, "展开"); legendBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { legendOpen = !legendOpen; legendBox.setVisibility(legendOpen ? View.VISIBLE : View.GONE); legendBtn.setText(legendOpen ? "折叠" : "展开"); } });
        lrow.addView(legendBtn); lcard.addView(lrow);
        legendBox = new LinearLayout(this); legendBox.setOrientation(LinearLayout.VERTICAL); legendBox.setVisibility(View.GONE);
        buildLegend(); MonoUi.addTop(this, lcard, legendBox, 6);
        MonoUi.addTop(this, advancedBox, lcard, 8);

        TextView foot = MonoUi.text(this, "说明：2D/3D 仅用于可视化与路径规划；路线不控制设备。原始单目位姿为 relative_unit；米制仅在重力 up+地面+已知相机高度 H_m 锚定成功时显示，不是测量级精度。IMU 仅用于这里的重力/尺度锚定，不进入 VO 位姿。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT);
        foot.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, advancedBox, foot, 8);
        MonoUi.addTop(this, c, advancedBox, 6);
        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) {
                sv.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom());
                return in;
            }
        });
        return root;
    }

    private void buildLegend() {
        try {
            Map<String, List<JSONObject>> lg = IndoorSemantics.legend();
            if (lg.isEmpty()) {
                legendBox.addView(MonoUi.text(this, "未加载 indoor_classes.json；将使用固定调色板与 COCO 80 标签。", 9, getColor(R.color.studio_muted), Typeface.DEFAULT));
                return;
            }
            int total = 0, allowed = 0;
            for (String g : IndoorSemantics.groups()) {
                List<JSONObject> list = lg.get(g); if (list == null || list.isEmpty()) continue;
                List<JSONObject> show = new ArrayList<>(); int showCore = 0;
                for (JSONObject o : list) { total++; show.add(o); if (o.optBoolean("allowed", true)) { allowed++; showCore++; } }
                if (show.isEmpty()) continue;
                TextView gt = MonoUi.bold(this, g + "（共 " + show.size() + " 类；★core 室内 " + showCore + "）", 10, getColor(R.color.studio_text)); MonoUi.addTop(this, legendBox, gt, 6);
                int perRow = 2;
                for (int i = 0; i < show.size() && i < 40; i += perRow) {
                    LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL);
                    for (int k = i; k < Math.min(show.size(), i + perRow) && k < 40; k++) {
                        JSONObject o = show.get(k); int col = o.optInt("color", 0xFFFFFF) | 0xFF000000;
                        TextView tv = MonoUi.chip(this, "● " + o.optString("zh", "") + " " + o.optString("en", ""), col, Color.parseColor("#0B1622"), Color.parseColor("#22394A"));
                        tv.setTextSize(8.5f); LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f); lp.rightMargin = dp(3); row.addView(tv, lp);
                    }
                    MonoUi.addTop(this, legendBox, row, 3);
                }
                if (show.size() > 40) { TextView more = MonoUi.text(this, "… 其余 " + (show.size() - 40) + " 类（JSON 全量保存；图例折叠示意）", 8, getColor(R.color.studio_dim), Typeface.DEFAULT); MonoUi.addTop(this, legendBox, more, 2); }
            }
            TextView summary = MonoUi.text(this, "图例列全部 " + total + " 个 OIV7 类（每类唯一固定色；task21 class_colors）。v3.1 默认室内混合：COCO-320 全部 80 类按 coco80_fallback 映射到 OIV7 同义 id/色（person→Person 381、bus→Bus 73…）+ OIV7 new_indoor 29 新类；仅 OIV7-416 模式=core " + allowed + " 类；旧地图保留已存颜色。", 8.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
            summary.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, legendBox, summary, 6);
        } catch (Throwable t) { Log.w(TAG, "legend: " + t); }
    }

    private void runAnalyze(final double[] up, final double[] gdev, final String usrc, final String enote) {
        if (analyzing || map == null) return;
        analyzing = true; gravityBtn.setEnabled(false);
        status.setText("分析中（几何 RANSAC / 栅格 / 增量索引基准）…");
        final double H = parseDouble(hEdit.getText().toString(), 1.2), cell = parseDouble(cEdit.getText().toString(), synthetic ? 0.25 : 0.5);
        upWorld = up; gravityDevice = gdev; upSource = usrc == null ? "" : usrc; extNote = enote == null ? "" : enote;
        exec.execute(new Runnable() { @Override public void run() {
            final JSONObject sp = SpatialEngine.analyze(map, up, gdev, usrc, enote, H, cell, synthetic);
            runOnUiThread(new Runnable() { @Override public void run() {
                analyzing = false; gravityBtn.setEnabled(true);
                spatial = sp; lastPath = null;
                updateAfterAnalyze();
            } });
        } });
    }

    private void updateAfterAnalyze() {
        if (spatial == null) return;
        gridView.setData(spatial, map);
        updateSource();
        updateTexts();
        boolean auto = synthetic;
        if (auto) autoPresetPlan();
        else { tryAutoPreset(); }
    }

    private void updateSource() {
        String src = "地图：" + map.optString("name", "?") + " · " + map.optJSONArray("map_points").length() + " 个地图点" + (synthetic ? " · 合成房间自检（非实测）" : "") + " · 详情见下方「技术详情」";
        sourceText.setText(src);
    }

    private void updateTexts() {
        try {
            JSONObject g = spatial.optJSONObject("geometry"); JSONObject an = spatial.optJSONObject("anchor"); JSONObject ikd = spatial.optJSONObject("ikd"); JSONObject nav = spatial.optJSONObject("navigation");
            JSONObject gr = nav == null ? null : nav.optJSONObject("grid");
            StringBuilder b = new StringBuilder();
            if (g != null) {
                JSONArray ps = g.optJSONArray("planes"), ls = g.optJSONArray("lines");
                b.append("点-线-面：点 ").append(spatial.optInt("point_count")).append(" → 平面 ").append(ps == null ? 0 : ps.length()).append(" · 3D线段 ").append(ls == null ? 0 : ls.length()).append(" · 残差点 ").append(g.optInt("residual_count")).append("\n");
                if (ps != null) for (int i = 0; i < ps.length(); i++) { JSONObject p = ps.optJSONObject(i); b.append("  平").append(i + 1).append(": 内点 ").append(p.optInt("inlier_count")).append("(").append(String.format(Locale.US, "%.0f", p.optDouble("inlier_ratio") * 100)).append("%) rms ").append(String.format(Locale.US, "%.3f", p.optDouble("rms"))).append(" n=[").append(fmt3(p.optJSONArray("normal"))).append("]\n"); }
                if (ls != null) for (int i = 0; i < ls.length(); i++) { JSONObject l = ls.optJSONObject(i); b.append("  线").append(i + 1).append(": 内点 ").append(l.optInt("inlier_count")).append(" 长 ").append(String.format(Locale.US, "%.2f", l.optDouble("length"))).append(" rms ").append(String.format(Locale.US, "%.3f", l.optDouble("rms"))).append("\n"); }
            }
            if (an != null) {
                JSONObject sc = an.optJSONObject("scale"); JSONObject grd = an.optJSONObject("grid"); JSONObject gnd = an.optJSONObject("ground");
                b.append("尺度/地面：").append(sc != null && sc.optBoolean("valid", false) ? String.format(Locale.US, "有效 %.4f m/相对单位 · H_m %.2f · 置信 %.2f", sc.optDouble("m_per_unit"), sc.optDouble("camera_height_m"), sc.optDouble("confidence")) : "relative_unit（无效/未锚定）").append("\n  reason: ").append(an.optString("reason", "")).append("\n");
                if (gnd != null && !an.isNull("ground")) b.append("  地面: 内点 ").append(gnd.optInt("inlier_count")).append(" rms ").append(String.format(Locale.US, "%.3f", gnd.optDouble("rms"))).append(" 法向=[").append(fmt3(gnd.optJSONArray("normal"))).append("] conf ").append(String.format(Locale.US, "%.2f", an.optDouble("ground_confidence"))).append("\n");
                if (grd != null) b.append("  栅格: ").append(grd.optInt("cols")).append("×").append(grd.optInt("rows")).append(" · cell ").append(String.format(Locale.US, "%.3f", grd.optDouble("cell_units"))).append(" units").append(grd.isNull("cell_m_actual") ? "" : String.format(Locale.US, " = %.3f m", grd.optDouble("cell_m_actual"))).append(" · 实际尺度网格=").append(sc != null && sc.optBoolean("valid", false) ? "米制" : "相对格").append("\n");
            }
            if (gr != null) b.append("占用栅格：").append(gr.optInt("cols")).append("×").append(gr.optInt("rows")).append(" · 占据 ").append(gr.optInt("occupied_cells")).append(" · 膨胀 ").append(gr.optInt("blocked_cells")).append(" · 自由 ").append(gr.optInt("free_cells")).append(" · 障碍点 ").append(gr.optInt("obstacle_points")).append(" · 膨胀半径 ").append(gr.optInt("obstacle_inflation_cells")).append(" 格\n");
            if (ikd != null) {
                b.append("增量索引（").append(ikd.optString("implementation", "?")).append("；is_true_ikd_tree=").append(ikd.optBoolean("is_true_ikd_tree", false)).append("）：\n  insert ").append(String.format(Locale.US, "%.2f", ikd.optDouble("insert_us_per_point"))).append(" µs/pt（").append(ikd.optInt("point_count")).append("→").append(ikd.optInt("index_point_count")).append(" 去重, voxel ").append(String.format(Locale.US, "%.2f", ikd.optDouble("voxel_size_units"))).append("）\n  kNN20 ").append(String.format(Locale.US, "%.3f", ikd.optDouble("knn20_mean_ms"))).append(" ms (P95 ").append(String.format(Locale.US, "%.3f", ikd.optDouble("knn20_p95_ms"))).append(") vs 暴力 ").append(String.format(Locale.US, "%.3f", ikd.optDouble("brute20_mean_ms"))).append(" ms → ").append(String.format(Locale.US, "%.1f", ikd.optDouble("speedup"))).append("×（").append(ikd.optInt("queries")).append(" queries）\n  radius ").append(String.format(Locale.US, "%.4f", ikd.optDouble("radius_mean_ms"))).append(" vs brute ").append(String.format(Locale.US, "%.4f", ikd.optDouble("radius_brute_mean_ms"))).append(" ms；erase ").append(ikd.optInt("erase_removed")).append(" pts ").append(String.format(Locale.US, "%.2f", ikd.optDouble("erase_ms"))).append(" ms；rebuild ").append(String.format(Locale.US, "%.2f", ikd.optDouble("rebuild_ms"))).append(" ms；mem≈").append(String.format(Locale.US, "%.1f", ikd.optDouble("memory_estimate_kb"))).append(" KB\n");
                JSONObject s20 = ikd.optJSONObject("synthetic_20k");
                if (s20 != null) b.append("  20k 合成云扩展基准: ").append(s20.optInt("points")).append(" pts → ").append(s20.optInt("unique")).append(" 体素; insert ").append(String.format(Locale.US, "%.2f", s20.optDouble("insert_us_per_point"))).append(" µs/pt; kNN20 ").append(String.format(Locale.US, "%.3f", s20.optDouble("knn20_mean_ms"))).append(" ms vs brute ").append(String.format(Locale.US, "%.3f", s20.optDouble("brute20_mean_ms"))).append(" ms → ").append(String.format(Locale.US, "%.1f", s20.optDouble("speedup"))).append("×\n");
            }
            JSONObject tm = spatial.optJSONObject("timings_ms");
            if (tm != null) b.append("耗时：geometry ").append(tm.optLong("geometry_ms")).append(" ms · anchor ").append(tm.optLong("anchor_ms")).append(" ms · grid ").append(tm.optLong("grid_ms")).append(" ms · index bench ").append(tm.optLong("index_bench_ms")).append(" ms · total ").append(tm.optLong("total_ms")).append(" ms\n");
            b.append("说明：").append(spatial.optString("engine", ""));
            status.setText(b.toString());
            // scale text (separate card)
            StringBuilder sb = new StringBuilder();
            if (an != null) {
                JSONObject sc = an.optJSONObject("scale");
                sb.append("锚定状态：").append(sc != null && sc.optBoolean("valid", false) ? "米制锚定有效（假设性）" : "relative_unit（未锚定/失败，绝不伪造米制）").append("\n");
                sb.append("原因/方法：").append(an.optString("reason", "")).append("\n");
                if (sc != null && sc.optBoolean("valid", false)) sb.append(String.format(Locale.US, "scale=%.5f m/相对单位 · 相机高度 %.3f units = %.2f m · 置信 %.2f · cell_m=%.2f → %.3f units/格\n", sc.optDouble("m_per_unit"), sc.optDouble("camera_height_units"), sc.optDouble("camera_height_m"), sc.optDouble("confidence"), sc.optDouble("cell_m", 0.5), an.optJSONObject("grid").optDouble("cell_units")));
                sb.append("边界：仅 重力 up + 地面 + 用户已知相机高度/格子 的锚定；不是自动米制、不是完整 VIO；AVD 合成场景为算法自检（非实测）。");
            }
            scaleText.setText(sb.toString());
            if (spatial.optBoolean("synthetic", false)) gravityText.setText("重力：SYNTHETIC 假设 up=(0,1,0)（非传感器；用于尺度/A*自检，不冒充实测）；真机 MI8SE 点「采集重力」可静止采样加速度计。");
        } catch (Throwable t) { Log.w(TAG, "updateTexts: " + t); }
    }

    // ---------- v18.0.0: interactive goal selection + optional clearance-preserving smoothing on on-device ESDF+A* ----------
    /** Cell from a tap world point (SpatialGridView passes exact cell-centre world in VO world coords, ground h=0).
     *  No clamping: a point outside [0,cols*cell_units)×[0,rows*cell_units) returns null (out_of_bounds, not snapped). */
    private int[] nearfieldCellFromWorld(double[] world) {
        try {
            JSONObject g = spatial.getJSONObject("navigation").getJSONObject("grid");
            int cols = g.getInt("cols"), rows = g.getInt("rows");
            double[] origin = arr3(g.optJSONArray("origin_world")), u = arr3(g.optJSONArray("u")), v = arr3(g.optJSONArray("v"));
            double cu = g.optDouble("cell_units", 0.5);
            double dx = world[0] - origin[0], dy = world[1] - origin[1], dz = world[2] - origin[2];
            double du = dx * u[0] + dy * u[1] + dz * u[2], dv = dx * v[0] + dy * v[1] + dz * v[2];
            if (du < 0 || dv < 0 || du >= cols * cu || dv >= rows * cu) return null;
            int i = (int) Math.floor(du / cu), j = (int) Math.floor(dv / cu);
            if (i < 0 || j < 0 || i >= cols || j >= rows) return null;
            return new int[]{i, j};
        } catch (Throwable t) { return null; }
    }

    private static String goalStateLabel(int s) { return s == 2 ? "occupied" : (s == 0 ? "unknown" : (s == 1 ? "free" : "out_of_bounds")); }

    private void updateNearfieldSmoothBtn() {
        if (nearfieldSmoothBtn != null) nearfieldSmoothBtn.setText(nearfieldSmooth ? "平滑：开（clearance-preserving LOS）" : "平滑：关（原始 A*）");
    }

    /** v18: on-device EDT/ESDF + A* from S0 (or the scene start) to ANY interactive/preset goal.
     *  The asset current_path is removed before planning and kept only as a small host_reference summary.
     *  Decision order (host task-74): out_of_bounds -> start_not_passable -> goal_not_passable -> start==goal -> A*. */
    private void runNearfieldPlanner(boolean replan, int gx, int gy, String goalLabel, boolean smooth, String goalSource) {
        if (spatial == null) return;
        try {
            JSONObject nav = spatial.getJSONObject("navigation");
            JSONObject g = nav.getJSONObject("grid");
            int cols = g.getInt("cols"), rows = g.getInt("rows");
            JSONArray oa = g.getJSONArray("occupancy");
            int n = cols * rows; int[] occ = new int[n];
            for (int i = 0; i < n && i < oa.length(); i++) occ[i] = oa.optInt(i);
            double cellM = g.optDouble("scale_m_per_unit", 0.15971) * g.optDouble("cell_units", 0.5);
            if (!(cellM > 0)) cellM = OnDeviceEsdfPlanner.DEFAULT_M_PER_CELL;
            JSONArray sc = nav.optJSONArray("start_cell");
            int sx = sc != null && sc.length() >= 2 ? sc.optInt(0) : 0, sy = sc != null && sc.length() >= 2 ? sc.optInt(1) : 0;
            JSONObject host = nav.optJSONObject("host_reference");
            if (host == null) host = nav.optJSONObject("current_path");
            JSONObject hostRef = new JSONObject();
            if (host != null) {
                hostRef.put("reached", host.optBoolean("reached", false));
                if (host.has("goal_cell")) hostRef.put("goal_cell", host.optJSONArray("goal_cell"));
                hostRef.put("path_length_m", host.optDouble("path_length_m", -1));
                hostRef.put("min_clearance_m", host.optDouble("min_clearance_m", -1));
                hostRef.put("unknown_fraction", host.optDouble("unknown_fraction", -1));
                if (host.has("cells")) hostRef.put("cells", host.optInt("cells", 0));
                JSONArray hpc = host.optJSONArray("path_cells"); if (hpc != null) hostRef.put("cells", hpc.length());
                hostRef.put("planner", host.optString("planner", ""));
                hostRef.put("note", "asset current_path summary kept ONLY as display/reference; NOT an input to the on-device planner");
            }
            nav.remove("current_path");
            boolean v3 = nearfieldAsset.contains("camera_v3_unsafe");
            boolean refusedScene = nearfieldAsset.contains("camera_start_refused");
            boolean safeScene = nearfieldAsset.contains("safe_subarea");
            nearfieldGoalX = gx; nearfieldGoalY = gy; nearfieldGoalLabel = goalLabel == null ? "goal" : goalLabel;
            nearfieldGoalSource = goalSource == null ? "" : goalSource; nearfieldSmooth = smooth;
            boolean inBounds = gx >= 0 && gy >= 0 && gx < cols && gy < rows;
            OnDeviceEsdfPlanner.Result r = OnDeviceEsdfPlanner.plan(cols, rows, occ, cellM, OnDeviceEsdfPlanner.ROBOT_RADIUS_M, sx, sy, gx, gy, v3, smooth);
            int gstate = inBounds ? occ[gy * cols + gx] : -1;
            String greason = r.goalReason;
            // host/task-74 expected values for the known default/preset goals (comparison only; arbitrary taps have no host reference)
            boolean hasHost = false, hostMatch = false;
            String hostLabel = "";
            if (!inBounds) { hasHost = true; hostMatch = "out_of_bounds".equals(r.status) && r.expanded == 0; hostLabel = "task-74：out_of_bounds / expanded 0"; }
            else if (safeScene && !v3) {
                if (gx == 93 && gy == 64) {
                    hasHost = true;
                    if (!smooth) { hostMatch = r.reached && r.cells == 64 && Math.abs(r.lengthM - 6.2547) < 5e-4 && Math.abs(r.minClearanceM - 0.3388) < 5e-5 && r.unknownCells == 0 && r.expanded == 324; hostLabel = "host/task-70 raw S0→G0：64 cells / 6.2547 m / 0.3388 m / unk0 / exp324 / sha 8e25429adb8e834a"; }
                    else { hostMatch = r.reached && r.smoothed && Math.abs(r.lengthM - 5.9923) < 5e-4 && Math.abs(r.minClearanceM - 0.3388) < 5e-5 && r.unknownCells == 0 && r.expanded == 324; hostLabel = "host/task-74 smoothed S0→G0：5.9923 m / 0.3388 m / unk0 / sha 78912936ef7aa2ac"; }
                } else if (gx == 60 && gy == 30) {
                    hasHost = true;
                    if (!smooth) { hostMatch = r.reached && r.cells == 26 && Math.abs(r.lengthM - 2.261) < 5e-4 && Math.abs(r.minClearanceM - 0.3388) < 5e-5 && r.unknownCells == 0 && r.expanded == 82; hostLabel = "task-74 G1 [60,30] raw：26 cells / 2.2610 m / 0.3388 m / unk0 / exp82 / sha 7058d70628fbd2fa"; }
                    else { hostMatch = r.reached && r.smoothed && Math.abs(r.lengthM - 2.1392) < 5e-4 && Math.abs(r.minClearanceM - 0.3388) < 5e-5 && r.unknownCells == 0 && r.expanded == 82; hostLabel = "task-74 G1 [60,30] smoothed：2.1392 m / 0.3388 m / unk0 / sha de7085ee6694a6ed"; }
                } else if (gx == 34 && gy == 22) {
                    hasHost = true; hostMatch = !r.reached && "goal_not_passable".equals(r.status) && r.expanded == 0 && gstate == 1 && Math.abs(r.goalClearanceM - 0.288) < 5e-4;
                    hostLabel = "task-74 不安全 goal [34,22]（free+inflated, clearance 0.288<0.30）：goal_not_passable / expanded 0";
                } else if (gx == 20 && gy == 57) {
                    hasHost = true; hostMatch = !r.reached && "unreachable".equals(r.status) && r.expanded == 414 && r.goalComponentSize == 211;
                    hostLabel = "task-74 异comp [20,57]（comp211）：unreachable / expanded 414";
                } else if (gx == 35 && gy == 22) {
                    hasHost = true; hostMatch = r.reached && r.cells == 1 && r.lengthM < 1e-9 && Math.abs(r.minClearanceM - 0.3388) < 5e-5 && r.unknownCells == 0 && r.expanded == 0;
                    hostLabel = "task-74 S0→S0：ok 1 cell / 0 m / 0.3388 m / unk0 / exp0 / sha 2f5e5ceb3200d519";
                }
            } else if (v3) {
                if (gx == 35 && gy == 22) {
                    hasHost = true;
                    if (!smooth) { hostMatch = r.reached && r.cells == 32 && Math.abs(r.lengthM - 2.9386) < 5e-4 && Math.abs(r.minClearanceM - 0.0799) < 5e-5 && r.unknownCells == 1 && r.expanded == 237; hostLabel = "host/task-70 v3 CAM→S0 raw：32 cells / 2.9386 m / 0.0799 m / unk1 / exp237 / sha 9f4378d64836a1d5"; }
                    else { hostMatch = r.reached && r.smoothed && Math.abs(r.lengthM - 2.7347) < 5e-4 && Math.abs(r.minClearanceM - 0.0799) < 5e-5 && Math.abs(r.unknownFraction - 0.0571) < 5e-4 && r.expanded == 237; hostLabel = "host/task-74 v3 CAM→S0 smoothed：2.7347 m / 0.0799 m / unk 5.71% / sha 9bfb640f0d9e0bc9"; }
                }
            } else if (refusedScene) {
                hasHost = true; hostMatch = !r.reached && "start_not_passable".equals(r.status) && r.expanded == 0;
                hostLabel = "host/task-74 相机起点 [32,2] → 任意 goal：start_not_passable / expanded 0";
            }
            JSONObject plan = new JSONObject();
            plan.put("reached", r.reached); plan.put("status", r.status); plan.put("planner", "ondevice_esdf_astar_v18");
            plan.put("ondevice_computed", true); plan.put("input", "navigation.grid.occupancy+states only; asset current_path removed before planning");
            plan.put("start_cell", new JSONArray().put(sx).put(sy)); plan.put("goal_cell", new JSONArray().put(gx).put(gy));
            plan.put("goal_label", nearfieldGoalLabel); plan.put("goal_source", nearfieldGoalSource); plan.put("goal_state", gstate); plan.put("goal_reason", greason);
            plan.put("start_reason", r.startReason); plan.put("start_clearance_m", r.startClearanceM);
            plan.put("cells", r.cells); plan.put("waypoint_count", r.waypointCount); plan.put("raw_cells", r.rawCells);
            plan.put("path_length_m", r.lengthM); plan.put("raw_path_length_m", r.rawLengthM);
            plan.put("min_clearance_m", r.minClearanceM); plan.put("min_clearance_cells", r.minClearanceCells); plan.put("raw_min_clearance_m", r.rawMinClearM);
            plan.put("unknown_cells", r.unknownCells); plan.put("unknown_fraction", r.unknownFraction); plan.put("raw_unknown_cells", r.rawUnknownCells); plan.put("n_line_cells", r.nLineCells);
            plan.put("expanded", r.expanded); plan.put("elapsed_ms", r.elapsedMs); plan.put("robot_radius_m", r.robotRadiusM); plan.put("r_cells", r.rCells); plan.put("cell_m", r.cellM);
            plan.put("goal_clearance_m", r.goalClearanceM); plan.put("goal_edt_cells", r.goalEdtCells); plan.put("passable_cells", r.passableCells); plan.put("inflated_cells", r.inflatedCells);
            plan.put("free_cells", r.freeCells); plan.put("occupied_cells", r.occupiedCells); plan.put("unknown_grid_cells", r.unknownGridCells); plan.put("max_clearance_m", r.maxClearanceM);
            plan.put("start_component", r.startComponentSize); plan.put("goal_component", r.goalComponentSize);
            JSONArray cs = new JSONArray(); for (int s : r.componentSizes) cs.put(s); plan.put("component_sizes", cs);
            if (r.nearestPassableX >= 0) { plan.put("nearest_passable_cell", new JSONArray().put(r.nearestPassableX).put(r.nearestPassableY)); plan.put("nearest_passable_distance_m", r.nearestPassableDistM); plan.put("nearest_passable_clearance_m", r.nearestPassableClearanceM); plan.put("nearest_passable_component", r.nearestPassableComponent); }
            plan.put("v3_allow_unknown", v3); plan.put("smooth_requested", smooth); plan.put("smoothed", r.smoothed);
            plan.put("host_expected", hasHost); plan.put("reproduces_host", hostMatch); plan.put("host_reference_label", hostLabel); plan.put("host_reference", hostRef); plan.put("replan", replan);
            if (r.reached) {
                JSONArray pc = new JSONArray(), pw = new JSONArray();
                double[] origin = arr3(g.optJSONArray("origin_world")), u = arr3(g.optJSONArray("u")), v = arr3(g.optJSONArray("v")); double cu = g.optDouble("cell_units", 0.5);
                for (int i = 0; i < r.cells; i++) {
                    int x = r.pathX[i], y = r.pathY[i];
                    pc.put(new JSONArray().put(x).put(y));
                    pw.put(new JSONArray().put(origin[0] + u[0] * (x + 0.5) * cu + v[0] * (y + 0.5) * cu).put(origin[1] + u[1] * (x + 0.5) * cu + v[1] * (y + 0.5) * cu).put(origin[2] + u[2] * (x + 0.5) * cu + v[2] * (y + 0.5) * cu));
                }
                plan.put("path_cells", pc); plan.put("path_world", pw);
            }
            nav.put("current_path", plan); nav.put("host_reference", hostRef); nav.put("ondevice_planner", plan);
            lastPath = plan; nearfieldPlan = plan;
            gridView.setData(spatial, map); // reads current_path (computed now) -> draws computed path (or goal marker only when refused)
            updateNearfieldSmoothBtn();
            String ms = String.format(Locale.US, "%.1f", r.elapsedMs);
            String gl = nearfieldGoalLabel + " [" + gx + "," + gy + "]" + ("tap".equals(nearfieldGoalSource) ? "（点选）" : "");
            String smoothLine = r.smoothed
                    ? String.format(Locale.US, "平滑：开（clearance-preserving LOS）· 航点 %d 个 / 线审计 %d 格 · 长度 %.4f m（原始 %d cells / %.4f m）· 线最小 clearance %.4f m / unknown %d（%.3f%%）· 平滑线全部 strict-passable 且 clearance ≥ 原始最小（%.4f m）。", r.waypointCount, r.nLineCells, r.lengthM, r.rawCells, r.rawLengthM, r.minClearanceM, r.unknownCells, r.unknownFraction * 100, r.rawMinClearM)
                    : "平滑：关（原始 A*；默认；可点「平滑：关」切换）。";
            String cmp = hasHost ? ("对照 " + hostLabel + " → " + (hostMatch ? "一致" : "有差异（见上）")) : "自选 goal：无 host/task-74 参考（仅本机 on-device A* 结果；可对照 JVM 向量/JVM 复算）";
            if ("out_of_bounds".equals(r.status)) {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· on-device EDT/ESDF+A* · goal 越界（out_of_bounds）· 静态 2D / 不驱动设备");
                routeText.setText(String.format(Locale.US, "目标越界（out_of_bounds）：goal [%d,%d] 不在 %d×%d 栅格内 → 不规划、不画路径、expanded 0、不 clamp（不吸附到边缘）；当前路径已清除。\n判定顺序：out_of_bounds（start 或 goal 任一越界）→ start_not_passable → goal_not_passable → start==goal → A*。\n仅内置离线 DEMO 网格；非实时相机/不驱动设备。", gx, gy, cols, rows));
                routeText.setTextColor(Color.parseColor("#FFB27A"));
            } else if ("start_not_passable".equals(r.status)) {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· 本机 on-device EDT/ESDF+A* · 相机起点 start_not_passable 优先 · 静态 2D / 不驱动设备");
                routeText.setText(String.format(Locale.US,
                        "本机 on-device ESDF+A* 严格拒绝相机起点（start_not_passable 优先于任意 goal）：start [%d,%d] %s，EDT clearance %.4f m（%.4f cells）< r=0.30 m（%.4f cells）→ start_not_passable（%s）；无路径（reached=false；expanded 0），不画路线、不自动吸附。\n本次 goal：%s；任意 goal 都不能绕过 start_not_passable（即使 goal 自身 goal_not_passable/unreachable，也先报 start）。\n最近 strict-passable cell [%d,%d]：距离 %.4f m / clearance %.4f m / 连通块 %d cells（仅诊断；不是从相机可达路径）。\nS0 [35,22] 距相机 1.615 m（host 数据）；仅内置离线 DEMO 网格；非实时相机/不驱动设备/不保证导航安全。\n%s。",
                        sx, sy, goalStateLabel(r.startState), r.startClearanceM, r.startEdtCells, r.rCells, r.startReason, gl, r.nearestPassableX, r.nearestPassableY, r.nearestPassableDistM, r.nearestPassableClearanceM, r.nearestPassableComponent, cmp));
                routeText.setTextColor(Color.parseColor("#FFB27A"));
            } else if ("goal_not_passable".equals(r.status)) {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· 本机 on-device EDT/ESDF+A* · goal 不可通行（goal_not_passable）· 静态 2D / 不驱动设备");
                routeText.setText(String.format(Locale.US,
                        "goal 不可通行（goal_not_passable / %s）：goal %s state=%s，EDT clearance %.4f m（%.4f cells）%s < r=0.30 m（%.4f cells）→ 不画路径（reached=false；expanded 0）。\n原因：goal 为 free 但处于膨胀区（goal_inflated：clearance<r），或 unknown（goal_unknown）/occupied（goal_occupied）在 strict 模式下禁止。\n本次 goal：%s；start [%d,%d] clearance %.4f m 可通行（start_not_passable 未触发）。\n%s。\n仅内置离线 DEMO 网格；非实时相机/不驱动设备。",
                        r.goalReason, gl, goalStateLabel(gstate), r.goalClearanceM, r.goalEdtCells, (gstate == 1 ? "（< r）" : ""), r.rCells, gl, sx, sy, r.startClearanceM, cmp));
                routeText.setTextColor(Color.parseColor("#FFB27A"));
            } else if ("unreachable".equals(r.status)) {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· 本机 on-device EDT/ESDF+A* · goal 不可达（unreachable，异连通块）· 静态 2D / 不驱动设备");
                routeText.setText(String.format(Locale.US,
                        "goal 不可达（unreachable）：goal %s 可通行（clearance %.4f m），但属于不同的 strict-passable 连通块（goal_comp %d cells；start S0 comp %d cells）→ A* 穷尽 start 连通块（expanded %d）仍无路径；reached=false，不画路径。\n仅诊断：goal 不是 goal_not_passable（它可通行），但被障碍/unknown/膨胀带隔开；不自动吸附到其他连通块、不降阈值。\n%s。\n仅内置离线 DEMO 网格；非实时相机/不驱动设备。",
                        gl, r.goalClearanceM, r.goalComponentSize, r.startComponentSize, r.expanded, cmp));
                routeText.setTextColor(Color.parseColor("#FFB27A"));
            } else if ("ok".equals(r.status) && v3) {
                sourceText.setText("⚠ 近场不安全对比（内置 DEMO）· 本机 on-device v3 allow_unknown A*（允许 unknown、无 0.30m 半径）· 仅警示，不是推荐/安全路线");
                routeText.setText(String.format(Locale.US,
                        "⚠ UNSAFE 对比（本机 on-device v3 allow_unknown；不要当推荐路径）：相机起点 [%d,%d] → %s：%d cells / %.4f m / 最小 clearance %.4f m / unknown %d（%.3f%%）/ 展开 %d 节点 / 计算 %s ms。\n该模式允许 unknown 且不设 0.30 m 安全半径；严格 ESDF 从相机起点会拒绝（clearance %.4f m < 0.30 m → start_not_passable）。\n%s。\n%s。\n仅用于说明为何不能把旧 v3 路径当安全路线；仅离线静态 2D DEMO；不读实时相机/不驱动设备。",
                        sx, sy, gl, r.cells, r.lengthM, r.minClearanceM, r.unknownCells, r.unknownFraction * 100, r.expanded, ms, r.startClearanceM, cmp, smoothLine));
                routeText.setTextColor(Color.parseColor("#FF7A7A"));
            } else if ("ok".equals(r.status)) {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· 本机 on-device EDT/ESDF + A*（r=0.30m，8邻接，不切角）· 点选/预设 goal · 平滑：" + (r.smoothed ? "开（clearance-preserving LOS）" : "关（原始 A*）") + " · 仅离线静态 2D / 不读实时相机 / 不驱动设备");
                routeText.setText(String.format(Locale.US,
                        "本机 on-device ESDF+A*（r=0.30m）：%s → 可达 · %d cells / %.4f m / 最小 clearance %.4f m / unknown %d（%.3f%%）/ 展开 %d 节点 / 本机计算 %s ms。\n%s\n%s。\n输入仅 occupancy+states（94×89；cell 0.079855 m）；EDT 精确欧式；strict passable = free 且 edt_cells > 3.7568；路径 unknown 0。\n仅内置离线 EuRoC 近场 DEMO 网格，非实时/非相机实时；重力/米制来自离线 GT 锚定（1 unit=0.15971 m）；不是真机导航、不驱动设备。",
                        gl, r.cells, r.lengthM, r.minClearanceM, r.unknownCells, r.unknownFraction * 100, r.expanded, ms, smoothLine, cmp));
                routeText.setTextColor(Color.parseColor("#34D399"));
            } else {
                sourceText.setText("近场安全 ESDF（内置 DEMO）· on-device EDT/ESDF+A*");
                routeText.setText("近场 DEMO：on-device ESDF+A*（r=0.30m）已从 occupancy 重算；仅离线静态 2D、不驱动设备。");
                routeText.setTextColor(getColor(R.color.studio_teal));
            }
            routeText.setVisibility(View.VISIBLE);
            String detail = "SPATIAL_ONDEVICE_ESDF scene=" + (safeScene ? "safe_subarea" : (refusedScene ? "camera_start_refused" : (v3 ? "camera_v3_unsafe" : "other"))) + " input=occupancy+states_only asset_current_path_removed=true goal=[" + gx + "," + gy + "] goal_label=" + nearfieldGoalLabel.replace(" ", "_") + " goal_source=" + nearfieldGoalSource + " goal_state=" + gstate + " goal_reason=" + greason + " smooth=" + smooth + " smoothed=" + r.smoothed + " status=" + r.status + " reached=" + r.reached + " cells=" + r.cells + " wp=" + r.waypointCount + " raw_cells=" + r.rawCells + " len_m=" + String.format(Locale.US, "%.4f", r.lengthM) + " raw_len_m=" + String.format(Locale.US, "%.4f", r.rawLengthM) + " min_clear_m=" + String.format(Locale.US, "%.4f", r.minClearanceM) + " raw_min_clear_m=" + String.format(Locale.US, "%.4f", r.rawMinClearM) + " unknown=" + r.unknownCells + " raw_unknown=" + r.rawUnknownCells + " n_line=" + r.nLineCells + " expanded=" + r.expanded + " elapsed_ms=" + String.format(Locale.US, "%.2f", r.elapsedMs) + " start_clear_m=" + String.format(Locale.US, "%.4f", r.startClearanceM) + " goal_clear_m=" + String.format(Locale.US, "%.4f", r.goalClearanceM) + " start_comp=" + r.startComponentSize + " goal_comp=" + r.goalComponentSize + " nearest_passable=[" + r.nearestPassableX + "," + r.nearestPassableY + "] dist_m=" + String.format(Locale.US, "%.4f", r.nearestPassableDistM) + " comp=" + r.nearestPassableComponent + " passable=" + r.passableCells + " inflated=" + r.inflatedCells + " host_expected=" + hasHost + " host_match=" + hostMatch + " replan=" + replan;
            Log.i(TAG, detail); AppLog.event("NAV", detail); AppLog.metric("nav_ondevice_esdf", detail);
        } catch (Throwable t) { Log.w(TAG, "runNearfieldPlanner: " + t); try { routeText.setText("on-device ESDF+A* 异常：" + t); } catch (Throwable ignored) {} }
    }

    // ---------- A* / target ----------
    private double[] goalFromLastPath() {
        try { if (lastPath != null && lastPath.has("goal_world") && !lastPath.isNull("goal_world")) return arr3(lastPath.getJSONArray("goal_world")); } catch (Throwable ignored) {}
        return null;
    }
    private void onUserTarget(double[] world) {
        if (spatial == null) return;
        if (nearfieldDemo) {
            int[] cell = nearfieldCellFromWorld(world);
            if (cell == null) {
                if (routeText != null) { routeText.setText("目标越界（out_of_bounds）：点选位置不在 94×89 栅格内 → 不规划、不画路径、不 clamp；当前 goal/路径保持不变。"); routeText.setTextColor(Color.parseColor("#FFB27A")); }
                return;
            }
            runNearfieldPlanner(true, cell[0], cell[1], "点选", nearfieldSmooth, "tap");
            return;
        }
        runPlan(world);
    }
    private void runPlan(double[] goalWorld) {
        if (spatial == null || goalWorld == null) return;
        if (nearfieldDemo) { runNearfieldPlanner(true, nearfieldGoalX, nearfieldGoalY, nearfieldGoalLabel, nearfieldSmooth, nearfieldGoalSource); return; }
        try {
            JSONObject path = SpatialEngine.planPath(spatial, goalWorld, true);
            lastPath = path;
            spatial.getJSONObject("navigation").put("current_path", path);
            gridView.setPath(path);
            String msg;
            if (path.optBoolean("reached", false)) {
                // v4.1: one friendly result sentence; raw A*/expanded/cells/units details go to the auto log.
                if (path.has("path_length_m")) msg = "已规划路线：约 " + String.format(Locale.US, "%.1f", path.optDouble("path_length_m")) + " 米（" + Math.max(1, (int) Math.round(path.optDouble("path_length_cells"))) + " 步，已校尺）";
                else msg = "已规划路线：约 " + Math.max(1, (int) Math.round(path.optDouble("path_length_cells"))) + " 步（未校准尺度）";
            } else msg = "暂时到不了那里：请换一个目标点再试。";
            routeText.setText(msg);
            routeText.setTextColor(path.optBoolean("reached", false) ? Color.parseColor("#34D399") : Color.parseColor("#F87171"));
            String detailLog = "SPATIAL_ASTAR reached=" + path.optBoolean("reached", false) + " expanded=" + path.optInt("expanded") + " cells=" + path.optDouble("path_length_cells") + " units=" + path.optDouble("path_length_units") + " m=" + (path.has("path_length_m") ? path.optDouble("path_length_m") : -1) + " rawCells=" + path.optInt("raw_path_cells") + " msg=" + path.optString("message") + " goal=" + java.util.Arrays.toString(goalWorld) + " synthetic=" + synthetic;
            Log.i(TAG, detailLog);
            AppLog.event("NAV", detailLog);
            AppLog.metric("nav_last", msg);
            spatial.getJSONObject("navigation").put("last_astar", path);
        } catch (Throwable t) { Log.w(TAG, "runPlan: " + t); routeText.setText("规划异常：" + t); }
    }
    private void autoPresetPlan() {
        if (spatial == null) return;
        try {
            JSONObject g = spatial.getJSONObject("navigation").getJSONObject("grid");
            int C = g.getInt("cols"), R = g.getInt("rows");
            double[] origin = arr3(g.getJSONArray("origin_world")), u = arr3(g.getJSONArray("u")), v = arr3(g.getJSONArray("v")); double cu = g.getDouble("cell_units");
            // synthetic: goal in front of room on the ground (0, 0, 0)
            double[] goal;
            if (synthetic) goal = new double[]{0.0, 0.15, 0.0};
            else {
                // real map: choose a free-ish cell far from start (last cell), prefer cells inside trajectory region
                JSONObject nav = spatial.getJSONObject("navigation");
                Object sc = nav.opt("start_cell");
                int si = C / 2, sj = R / 2; if (sc instanceof JSONArray) { si = ((JSONArray) sc).optInt(0); sj = ((JSONArray) sc).optInt(1); }
                int bestI = -1, bestJ = -1; double bd = -1;
                JSONArray occ = g.optJSONArray("occupancy");
                for (int j = 0; j < R; j++) for (int i = 0; i < C; i++) {
                    if (occ != null && occ.optInt(j * C + i, 1) != 1) continue;
                    double dd = (i - si) * (i - si) + (j - sj) * (j - sj);
                    if (dd > bd) { bd = dd; bestI = i; bestJ = j; }
                }
                if (bestI < 0 || bd < 4) { routeText.setText("无可选目标（栅格过小/全障碍）"); return; }
                goal = new double[]{origin[0] + u[0] * (bestI + 0.5) * cu + v[0] * (bestJ + 0.5) * cu, origin[1] + u[1] * (bestI + 0.5) * cu + v[1] * (bestJ + 0.5) * cu, origin[2] + u[2] * (bestI + 0.5) * cu + v[2] * (bestJ + 0.5) * cu};
            }
            runPlan(goal);
        } catch (Throwable t) { Log.w(TAG, "autoPreset: " + t); }
    }
    private void presetPlan() { autoPresetPlan(); }
    private void tryAutoPreset() { autoPresetPlan(); }
    private void clearPath() {
        lastPath = null;
        try { if (spatial != null) spatial.getJSONObject("navigation").remove("current_path"); } catch (Throwable ignored) {}
        gridView.setPath(null); routeText.setText("已清除路线，可重新选择目标。"); routeText.setTextColor(getColor(R.color.studio_text));
        Log.i(TAG, "SPATIAL_ASTAR_CLEARED");
        AppLog.event("NAV", "route cleared");
    }

    // ---------- gravity ----------
    private void collectGravity() {
        if (synthetic) { gravityText.setText("重力：当前为 SYNTHETIC 房间自检，使用假定 up=(0,1,0)（非传感器）；真实地图可采样。"); return; }
        if (gravSampling) return;
        if (accel == null || sensorManager == null) { gravityText.setText("重力采样失败：设备无加速度计传感器（保持 relative_unit）"); Log.w(TAG, "SPATIAL_GRAVITY no accelerometer"); return; }
        gravSamples.clear(); gravSampling = true;
        sensorManager.registerListener(gravListener, accel, SensorManager.SENSOR_DELAY_UI, ui);
        ui.postDelayed(gravTimeout, 2200);
        gravityText.setText("重力采样中… 请保持设备静止约 1.5 秒（仅用于重力/尺度锚定，不进入VO位姿）");
        Log.i(TAG, "SPATIAL_GRAVITY_START sensor=" + (accel == null ? "null" : accel.getName()));
    }
    private void finishGravity() {
        if (!gravSampling) return; gravSampling = false;
        try { sensorManager.unregisterListener(gravListener); } catch (Throwable ignored) {}
        ui.removeCallbacks(gravTimeout);
        int n = gravSamples.size();
        if (n < 3) { gravityText.setText("重力采样失败：样本不足（" + n + "）→ 保持 relative_unit"); Log.w(TAG, "SPATIAL_GRAVITY_FAIL samples=" + n); return; }
        double ax = 0, ay = 0, az = 0; for (float[] s : gravSamples) { ax += s[0]; ay += s[1]; az += s[2]; }
        ax /= n; ay /= n; az /= n;
        final double[] gdev = {ax, ay, az};
        double mag = Math.sqrt(ax * ax + ay * ay + az * az);
        double[] an = {ax / Math.max(1e-9, mag), ay / Math.max(1e-9, mag), az / Math.max(1e-9, mag)};
        gravityDevice = gdev;
        String extrNote = "R_imu_from_cam (calibration profile extrinsics, exploratory rotation-only; translation not calibrated)";
        String mapCal = map.optString("calibration_id", "");
        boolean isMi8se = mapCal.startsWith("mi8se_cam0");
        String reasonSuffix = "";
        double[] upw = null;
        try {
            double[] R = loadImuFromCamR();
            double[] Rc = lastRwc();
            double[] upCam = new double[]{R[0] * an[0] + R[3] * an[1] + R[6] * an[2], R[1] * an[0] + R[4] * an[1] + R[7] * an[2], R[2] * an[0] + R[5] * an[1] + R[8] * an[2]}; // R^T * a
            upw = new double[]{Rc[0] * upCam[0] + Rc[1] * upCam[1] + Rc[2] * upCam[2], Rc[3] * upCam[0] + Rc[4] * upCam[1] + Rc[5] * upCam[2], Rc[6] * upCam[0] + Rc[7] * upCam[1] + Rc[8] * upCam[2]};
            double l = Math.sqrt(upw[0] * upw[0] + upw[1] * upw[1] + upw[2] * upw[2]); upw = new double[]{upw[0] / l, upw[1] / l, upw[2] / l};
        } catch (Throwable t) { Log.w(TAG, "gravity transform failed: " + t); }
        String src = "accelerometer mean(" + n + " samples, " + String.format(Locale.US, "%.2f", mag) + " m/s²) + R_wc(last pose) * R_imu_from_cam^T (exploratory rotation)";
        String line = "重力采样：n=" + n + " · a_device=[" + String.format(Locale.US, "%.2f,%.2f,%.2f", ax, ay, az) + "] |a|=" + String.format(Locale.US, "%.2f", mag) + " m/s²\nworld up=[" + (upw == null ? "?" : String.format(Locale.US, "%.3f,%.3f,%.3f", upw[0], upw[1], upw[2])) + "] · " + src + "\n";
        if (!isMi8se || upw == null) {
            gravityText.setText(line + "⚠ 此地图非 MI8SE 相机（calibration=" + mapCal + "）：相机-IMU 外参不匹配，重力仅采样记录，不用于该地图的尺度/网格（保持 relative_unit 或合成自检）。");
            Log.i(TAG, "SPATIAL_GRAVITY sampled n=" + n + " mag=" + String.format(Locale.US, "%.3f", mag) + " a=[" + ax + "," + ay + "," + az + "] upw=" + java.util.Arrays.toString(upw) + " applied=false mapCal=" + mapCal);
            return;
        }
        Log.i(TAG, "SPATIAL_GRAVITY sampled n=" + n + " mag=" + String.format(Locale.US, "%.3f", mag) + " a=[" + ax + "," + ay + "," + az + "] upw=" + java.util.Arrays.toString(upw) + " applied=true mapCal=" + mapCal);
        AppLog.event("NAV", "gravity sampled n=" + n + " mag=" + String.format(Locale.US, "%.2f", mag) + " upw=" + java.util.Arrays.toString(upw) + " applied=true mapCal=" + mapCal);
        gravityText.setText(line + "已用于本 MI8SE 地图的 up→地面/尺度/网格锚定（探索性；仅重力/尺度用途，不进入VO位姿）。");
        upSource = src; extNote = extrNote;
        runAnalyze(upw, gdev, upSource, extNote);
    }
    private double[] loadImuFromCamR() throws Exception {
        java.io.InputStream in = getAssets().open("mono/calibration_profile_mi8se_cam0.json");
        java.io.ByteArrayOutputStream bos = new java.io.ByteArrayOutputStream();
        byte[] buf = new byte[4096]; int r; while ((r = in.read(buf)) > 0) bos.write(buf, 0, r); in.close();
        JSONObject o = new JSONObject(new String(bos.toByteArray(), StandardCharsets.UTF_8));
        JSONArray rows = o.getJSONObject("extrinsics").getJSONArray("R");
        double[] R = new double[9];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[i * 3 + j] = rows.getJSONArray(i).getDouble(j);
        return R;
    }
    private double[] lastRwc() throws Exception {
        JSONArray tr = map.optJSONArray("trajectory");
        if (tr == null || tr.length() == 0) return new double[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
        JSONObject p = tr.optJSONObject(tr.length() - 1); JSONArray a = p == null ? null : p.optJSONArray("Rwc");
        double[] r = new double[9]; for (int i = 0; i < 9 && a != null; i++) r[i] = a.optDouble(i); return r;
    }

    // ---------- save / export / 3D ----------
    private void saveSpatial() {
        if (spatial == null) { toast("尚未完成分析"); return; }
        try {
            if (synthetic) {
                File f = new File(getCacheDir(), "synthetic_spatial_map.json");
                JSONObject copy = new JSONObject(map.toString());
                copy.put("spatial", spatial);
                copy.put("ground", spatial.opt("ground")); copy.put("grid", spatial.opt("grid"));
                FileOutputStream fos = new FileOutputStream(f); fos.write(copy.toString(2).getBytes(StandardCharsets.UTF_8)); fos.close();
                Log.i(TAG, "SPATIAL_SAVED synthetic=true file=" + f.getAbsolutePath() + " bytes=" + f.length() + " (cache; not in mono_maps library)");
                toast("SYNTHETIC 空间标注已写 cache（不污染地图库）；点「3D 图层」查看");
                return;
            }
            if (mapId == null || mapId.isEmpty() || mapId.startsWith("live_snapshot")) {
                // Live snapshot is not a mono_maps library entry: persist spatial beside the snapshot (cache), not into the library.
                File f = new File(getCacheDir(), "mono_live_spatial_map.json");
                JSONObject copy = new JSONObject(map.toString()); copy.put("spatial", spatial);
                copy.put("ground", spatial.opt("ground")); copy.put("grid", spatial.opt("grid"));
                JSONObject an = spatial.optJSONObject("anchor");
                if (an != null && an.optJSONObject("scale") != null && an.optBoolean("scale_valid", false)) {
                    JSONObject sc = an.optJSONObject("scale");
                    copy.put("scale", new JSONObject().put("unit", "m_per_relative_unit").put("is_metric", true).put("m_per_unit", sc.optDouble("m_per_unit")).put("relative_unit_base", true).put("confidence", sc.optDouble("confidence")));
                }
                FileOutputStream fos = new FileOutputStream(f); fos.write(copy.toString(2).getBytes(StandardCharsets.UTF_8)); fos.close();
                Log.i(TAG, "SPATIAL_SAVED snapshot=true file=" + f.getAbsolutePath() + " bytes=" + f.length() + " (live snapshot cache; not in mono_maps library)");
                toast("实时快照空间标注已保存 cache（未写入地图库；保存地图后可从地图库加载）");
                return;
            }
            JSONObject m = MonoMapStore.loadMap(this, mapId); if (m == null) m = map;
            m.put("spatial", spatial);
            JSONObject an = spatial.optJSONObject("anchor");
            if (an != null) {
                JSONObject sc = an.optJSONObject("scale");
                if (sc != null && sc.optBoolean("valid", false)) {
                    JSONObject scTop = new JSONObject();
                    scTop.put("unit", "m_per_relative_unit"); scTop.put("is_metric", true); scTop.put("m_per_unit", sc.optDouble("m_per_unit")); scTop.put("relative_unit_base", true);
                    scTop.put("camera_height_m", sc.optDouble("camera_height_m")); scTop.put("confidence", sc.optDouble("confidence")); scTop.put("method", sc.optString("method"));
                    scTop.put("note", "IMU/known-height anchor only; VO pose remains pure monocular; exploratory extrinsic; NOT full VIO/metric SLAM");
                    m.put("scale", scTop);
                } else if (m.optJSONObject("scale") != null) {
                    JSONObject old = m.optJSONObject("scale"); old.put("is_metric", false); if (!old.has("unit")) old.put("unit", "relative_unit");
                }
                if (spatial.has("ground") && !spatial.isNull("ground")) m.put("ground", spatial.opt("ground"));
                if (spatial.has("grid") && !spatial.isNull("grid")) m.put("grid", spatial.opt("grid"));
            }
            m.put("updated_utc_ms", System.currentTimeMillis());
            try { m.put("exports", MonoMapStore.writeExports(new File(MonoMapStore.mapsDir(this), mapId), m)); } catch (Throwable t) { Log.w(TAG, "writeExports: " + t); }
            MonoMapStore.writeJsonAtomic(MonoMapStore.mapFile(this, mapId), m);
            map = m;
            Log.i(TAG, "SPATIAL_SAVED id=" + mapId + " bytes=" + MonoMapStore.mapFile(this, mapId).length() + " planes=" + spatial.optJSONObject("geometry").optJSONArray("planes").length() + " lines=" + spatial.optJSONObject("geometry").optJSONArray("lines").length() + " scaleValid=" + (an != null && an.optBoolean("scale_valid", false)) + " grid=" + (an == null ? "?" : an.optJSONObject("grid").optInt("cols") + "x" + an.optJSONObject("grid").optInt("rows")));
            toast("空间标注已保存到 map.json（含 spatial.ground/scale/grid/geometry/navigation；重开自动恢复）");
        } catch (Throwable t) { Log.e(TAG, "saveSpatial failed", t); toast("保存失败：" + t); }
    }
    private void exportCloud() {
        try {
            File dir = synthetic ? getCacheDir() : new File(MonoMapStore.mapsDir(this), mapId);
            JSONObject ex = MonoMapStore.writeExports(dir, map);
            Log.i(TAG, "SPATIAL_EXPORT dir=" + dir + " pts=" + ex.optInt("points") + " ply=" + ex.optInt("ply_bytes") + " csv=" + ex.optInt("csv_bytes"));
            toast("已导出 PLY+CSV：" + new File(dir, "map.ply").getName() + " / " + new File(dir, "map_points.csv").getName() + " (" + ex.optInt("points") + " 点)");
        } catch (Throwable t) { toast("导出失败：" + t); }
    }
    private void open3D() {
        try {
            Intent in = new Intent(this, MonoMapViewActivity.class);
            if (synthetic || mapId == null || mapId.isEmpty() || mapId.startsWith("live_snapshot")) {
                File f = new File(getCacheDir(), synthetic ? "synthetic_spatial_map.json" : "mono_live_spatial_map.json");
                JSONObject copy = new JSONObject(map.toString()); copy.put("spatial", spatial);
                copy.put("ground", spatial == null ? null : spatial.opt("ground")); copy.put("grid", spatial == null ? null : spatial.opt("grid"));
                FileOutputStream fos = new FileOutputStream(f); fos.write(copy.toString(2).getBytes(StandardCharsets.UTF_8)); fos.close();
                in.putExtra(MonoMapViewActivity.EXTRA_MAP_FILE, f.getAbsolutePath());
                Log.i(TAG, "SPATIAL_OPEN3D synthetic=" + synthetic + " snapshot=true file=" + f.getAbsolutePath());
            } else {
                if (spatial != null && !synthetic) saveSpatial();
                in.putExtra(MonoMapViewActivity.EXTRA_MAP_ID, mapId);
                Log.i(TAG, "SPATIAL_OPEN3D id=" + mapId);
            }
            startActivity(in);
        } catch (Throwable t) { toast("打开 3D 失败：" + t); }
    }

    private void toast(final String s) { runOnUiThread(new Runnable() { @Override public void run() { android.widget.Toast.makeText(SpatialMapActivity.this, s, android.widget.Toast.LENGTH_SHORT).show(); } }); }
    private static double[] arr3(JSONArray a) { return a == null ? new double[]{0, 0, 0} : new double[]{a.optDouble(0), a.optDouble(1), a.optDouble(2)}; }
    private static String fmt3(JSONArray a) { return a == null ? "?" : String.format(Locale.US, "%.3f,%.3f,%.3f", a.optDouble(0), a.optDouble(1), a.optDouble(2)); }
    private static double parseDouble(String s, double def) { try { double v = Double.parseDouble(s.trim()); return Double.isFinite(v) ? v : def; } catch (Throwable t) { return def; } }
    @Override protected void onDestroy() {
        try { if (sensorManager != null) sensorManager.unregisterListener(gravListener); } catch (Throwable ignored) {}
        try { exec.shutdownNow(); } catch (Throwable ignored) {}
        super.onDestroy();
    }
}
