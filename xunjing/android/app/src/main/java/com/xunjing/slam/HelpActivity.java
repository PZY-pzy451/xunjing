package com.xunjing.slam;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Build;
import android.os.Bundle;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.Window;
import android.view.WindowInsets;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

/**
 * v4.1 "使用帮助与限制": a short, jargon-light 3-step guide plus honest limits (relative scale,
 * no IMU in VO, dense is host-side offline reconstruction, grayscale/not watertight, AGPL model,
 * physical device untested).  Detailed diagnostics live in LogDiagActivity / exported log ZIP.
 */
public final class HelpActivity extends Activity {
    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        Window w = getWindow(); w.setStatusBarColor(Color.TRANSPARENT); w.setNavigationBarColor(Color.TRANSPARENT);
        if (Build.VERSION.SDK_INT >= 30) w.setDecorFitsSystemWindows(false);
        else w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        setContentView(buildUi());
    }
    private int dp(int v) { return MonoUi.dp(this, v); }

    private View buildUi() {
        FrameLayout root = new FrameLayout(this); root.setBackground(MonoUi.gradientBg());
        ScrollView sv = new ScrollView(this); sv.setFillViewport(true);
        LinearLayout c = new LinearLayout(this); c.setOrientation(LinearLayout.VERTICAL); c.setPadding(dp(12), dp(10), dp(12), dp(28));
        LinearLayout top = new LinearLayout(this); top.setOrientation(LinearLayout.HORIZONTAL); top.setGravity(Gravity.CENTER_VERTICAL);
        Button back = MonoUi.small(this, "‹ 返回"); back.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        top.addView(back);
        top.addView(MonoUi.title(this, "使用帮助与限制", 19, getColor(R.color.studio_text)), new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        c.addView(top);
        TextView tag = MonoUi.text(this, "寻径 · 单目 SLAM v" + BuildConfig.VERSION_NAME + " · 用相机扫描，查看 3D、路线与稠密重建", 9.5f, getColor(R.color.studio_muted), Typeface.DEFAULT);
        MonoUi.addTop(this, c, tag, 4);

        LinearLayout steps = MonoUi.card(this);
        steps.addView(MonoUi.bold(this, "三步开始", 13, getColor(R.color.studio_teal)));
        int[] nums = {1, 2, 3};
        String[] titles = {"允许相机，对准场景", "开始扫描，缓慢移动", "保存并查看结果"};
        String[] bodies = {"首次使用请允许相机权限。找一个光线充足、有纹理的地方（书架、桌椅、走廊等），不要正对纯白墙。",
                "点「开始扫描」后，缓慢平移或转动手机，让画面有变化。看到「正在扫描」后继续；如果提示「暂时跟丢」，请回到刚才的位置或放慢动作。",
                "暂停后点「保存地图」。之后可在「地图库」看 3D，或在「更多」里规划路线、打开稠密重建、导出关键帧日志包。"};
        for (int i = 0; i < 3; i++) {
            LinearLayout row = new LinearLayout(this); row.setOrientation(LinearLayout.HORIZONTAL); row.setGravity(Gravity.TOP);
            TextView n = MonoUi.title(this, String.valueOf(nums[i]), 22, getColor(R.color.studio_teal));
            LinearLayout.LayoutParams nlp = new LinearLayout.LayoutParams(dp(34), ViewGroup.LayoutParams.WRAP_CONTENT); row.addView(n, nlp);
            LinearLayout box = new LinearLayout(this); box.setOrientation(LinearLayout.VERTICAL);
            box.addView(MonoUi.bold(this, titles[i], 12, getColor(R.color.studio_text)));
            TextView bt = MonoUi.text(this, bodies[i], 10, getColor(R.color.studio_muted), Typeface.DEFAULT); bt.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, box, bt, 2);
            row.addView(box, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
            MonoUi.addTop(this, steps, row, 9);
        }
        MonoUi.addTop(this, c, steps, 8);

        LinearLayout limit = MonoUi.card(this);
        limit.addView(MonoUi.bold(this, "要了解的边界（诚实说明）", 13, getColor(R.color.studio_teal)));
        String[] items = {
                "只有相机：位姿由单目视觉计算，不使用 IMU；输出是相对尺度，不是米制。不同场景之间不能直接比较距离。",
                "重力/尺度（可选）：「空间导航」里采集重力、填写相机高度后可尝试换算米制；结果仅为估计，不是测量级精度，未校准时只显示「步数」。",
                "3D 地图会漂移：没有回环/全局优化；走远后可能重影或断开。暂时跟丢时回到刚才位置通常能恢复。",
                "稠密重建可在手机本机全自动生成（v5.0：MiDaS 深度 + 对齐 + 体素融合 + 曲面提取，约数十秒，首次准备 66.8MB 模型；不联网），也可导出关键帧交给电脑重建后导入。它不是实时建图；生成期间请保持 App 在前台。",
                "稠密网格是原型（无论本机或电脑生成）：来自灰度画面的估计，可能孔洞、断裂、浮片，**不是水密模型、不是测绘级**；颜色只有灰度，没有照片纹理，也不能当米制尺寸使用。",
                "识别（可选）：YOLO 语义标签仅用于辅助查看；模型许可为 AGPL-3.0；不联网，不上传照片。",
                "仓库语义识别（实验 · 旧演示）：本机 OpenCV DNN 运行 4.83MB UNet，7 类（地面/墙/天花板/货架/托盘/纸箱/其他）；仅 Isaac 单场景合成 100 帧训练，held-out test mIoU 0.9385/acc 97.88%（同场景后续帧、偏乐观）；同模型跨视角/OOD：seqC 0.7277、seqD 0.5352、OOD 0.4836（大幅下降）；非检测/实例模型；非 live；不用于导航安全。旧演示保留，默认检测入口见下。",
                "家庭室内物品检测（真实 COCO 24 类；推荐 COCO 预训练 zero-shot+24 类 allowlist，非微调）：本机 OpenCV DNN 运行 yolov8n_zeroshot24_480.onnx（12.75MB；24 类：椅子/沙发/盆栽/床/餐桌/马桶/电视/笔记本/鼠标/遥控器/键盘/手机/微波炉/烤箱/烤面包机/水槽/冰箱/书/时钟/花瓶/泰迪熊/瓶子/杯子/碗；conf≥0.25、class-aware NMS 0.45、letterbox 480）；数据=真实 COCO val2017 室内家居子集按图像重 split（699 图 489/104/106；非 COCO 官方 train split；不含 person/宠物/车辆/户外；COCO 无 home 标签、含少量展示/零售/储物室内；非新采集家庭数据集）；host held-out test 106 图/920 实例 mAP50 0.5631/0.3939（P/R@.25 .669/.363；与 COCO custom .5630/.3947 一致）；24 类微调更差（mAP50 .4730/.3252，官方 .4932/.3388）仅留证未入 APK；Android 未对 GT 打分；非跨域泛化证明；非全屋/遮挡/低光；非实例分割/无跟踪；非 live；不用于导航安全；AGPL-3.0。入口：更多 → 家庭室内物品检测。",
                "动态标定采集（实验；v10 新功能，基于 v8 稳定版）：更多 → 动态标定采集。连续 Camera2 预览帧 YUV_420_888→JPEG（目标 20–30fps，640×480 优先）+ SENSOR_DELAY_FASTEST 加速度计/陀螺（目标 ~100–200Hz），同一 elapsedRealtime 时基；时长 30/60/90/120s；6 轴激励（开始/结束静止 3–5s、缓慢平移 0.5–1m、绕 x/y/z 转动 0.3–1.5rad/s、上下左右；保持有纹理场景）。落盘 `calib_dynamic/<session>/`：frames/frame_000001.jpg…、imu.csv（sensor,type,timestamp_ns,elapsed_realtime_ns,system_time_ms,accuracy,x,y,z）、frames.csv（seq,file,sensor_timestamp_ns,elapsed_realtime_ns,system_time_ms,width,height,jpeg_bytes）、meta.json（设备/相机/IMU/时基/fps/Hz/同步偏移）、README.txt；打包 `xunjing_dynamic_calib_<session>.zip` 可分享/adb pull。**仅采集，不运行 VIO、不自动算 R/td/t、不改标定 profile**；Mi 8 SE 真机未测（仅 API35 AVD 虚拟相机实测；AVD 实际 fps/IMU Hz 以 meta 为准）；AE/AWB/AF 未锁、曝光/ISO 未逐帧记录；不是实时标定、不用于导航安全；后续需真机实拍 + vio_calib 离线流程（td/t 仍需真机动态数据+VIO/米制信息）。",
                "本机标定（R/td · 实验；v14 门控KLT+f_scale）：新主前端 **gyro 幅值门控 KLT g25° + B10 f_scale_rad=0.002**（KLT JNI 新增 nativeSetGyro：对每条相对旋转边比较 |angle(R_rel)−去静偏gyro积分角|，>25° 剔边；仅用旋转幅值粗差门控，不用轴向/td，非VIO；B10 options JSON 传 f_scale；核心未改）；`▶ KLT v13 配置（对照）` 保留 lags1,2,4/无门控/f.02；mono_vo/TUM override 保留；`frontend=klt_relrot_gate` vs `klt_relrot`；**阈值未降/不截断**；QC 不过仍 `handeye=null`+诊断值（非标定/不写 profile/未用于 SLAM）；TUM-override PASS 照常输出 handeye；AVD 静态 fail-fast 无诊断。以下为 v13 说明：QC 未通过但手眼已算出时，页面在清晰分隔的「诊断值 · QC 未通过 · 仅供实验」块显示 C++ B10 raw R_cam_imu 矩阵/Euler、td、td CI、gyro bias、残差、split、pairs、失败原因；JSON 增加 `diagnostic_handeye`/`diagnostic_policy`，**`handeye` 仍为 null、status=failed**；TXT 增加 DIAGNOSTIC HAND-EYE 段；**诊断值不是标定结果、不写 profile、未用于 SLAM、不可当真机精度；QC 阈值未降**。TUM-override PASS 照常输出 handeye；AVD 静态 fail-fast 无诊断。以下为 v12 说明：更多 → 本机标定，或动态标定采集页 →「→ 本机标定」。选择已保存 `calib_dynamic/<session>/`（含 frames.csv/imu.csv/meta.json/frames）→ **主全流程：KLT 相对旋转**（JPEG→ORB角点→KLT 亚像素跟踪 lags 1,2,4→essential 相对旋转→鲁棒 SO(3) 旋转平均→800 帧 R_wc→标准 TUM；纯视觉、无 GT）→ **手眼 R_cam_imu + td + 陀螺零偏 + QC**（C++ B10 JNI）；**mono_vo 全流程保留为 v11 对照/fallback**；ORB+essential 直链（host 负结果 R_err≈180°/split 8–14°）未集成仅引用。**页面 QC 阈值未降**（v12 起 CI>12ms、residual p90>4° 也计入 fail；split>2°/resid median>2°/timebase/激励等不变）。**只估 R/td；t_cam_imu 不估**（单目无米制，需 VIO/body/立体）；不写入标定 profile；实验版；Mi 8 SE 真机未测。若 session 内有 host TUM `camera_trajectory_tum.txt`，可点「仅手眼验证（host TUM）」只跑手机端手眼/QC，明确标 TUM-override，不冒充全流程。AVD 静态采集（gyro≈0）会提示激励不足/无法标定，不输出假 R/td；EuRoC 模拟夹具（无 GT）仅验证管线；真实精度需真机+GT/独立参考。手眼为自包含 Java 实现（OnDeviceHandEye；同旋转手眼模型/td 网格/GN+soft_l1）；vio_calib C++ 库未在本次构建交付，未集成。",
                "局部BA / 重定位（实验，默认关）：mono_vo 2.0.0 可选开关（更多→快速入口）；BA 用 light w16/e4/i3；重定位已降载 orb600/5关键帧/库20/every8，仅 PnP 失败 LOST 的同一段触发（~100ms/次为 host 默认配置参考）。host 结果混合（600帧 BA 有改善但全序列/后段有代价；reloc 仅强制丢帧 15/27 成功、脆弱）；无回环、无跨 reset/持久化，未达 SLAM 级；Android 仅 120 帧回放 A/B，无精度真值；默认关闭=旧路径。",
                "近场安全路线（内置 DEMO，v16 手机端 on-device EDT/ESDF+A*；v18 交互式选目标：点 2D 地图任一格→cell（越界 out_of_bounds 不 clamp）或预设默认/可达 G1 [60,30]/不安全 [34,22]（free 但 clearance 0.288<0.30→goal_not_passable）/异comp [20,57]（comp211→unreachable，expanded 414）；相机起点 start_not_passable 优先于任意 goal；S0→S0=1 cell/0m/exp0；可选 clearance-preserving LOS 平滑开关（默认关；S0→G0 5.9923m/.3388m/unk0；G1 2.1392m；只走 strict-passable 且 clearance≥原始最小，线格全审计）；仍仅离线 DEMO/非实时相机/不驱动设备）：仅用内置近场 occupancy/states（94×89，cell 0.079855m）在手机实时算精确欧氏 EDT→clearance（r=0.30m strict `edt_cells>3.7568`；8邻接不切角 A*，clearance 惩罚）→ S0→goal 64 cells/6.2547m/min clearance 0.3388m/unknown 0（参考 expanded 324；本机数值/耗时见页面）；相机起点 [32,2] 0.113m<0.30m 如实拒绝（start_not_passable，无路径；最近 strict-passable [18,13]=1.422m/83-cell 块）；v3 allow_unknown 32cells/2.9386m/min0.0799m/unknown1 仅标红对比；不采用资产 current_path 作为输入/显示（计算前移除，仅留对照）。相机悬在托盘/金属格栅上方、近场被障碍包围；相机起点 clearance 0.113m<0.30m 不能安全规划（如实拒绝，reached=false）；安全路线仅从已观测安全子区 S0（距相机 1.615m）起步（64 cells/6.2547m/min clearance 0.3388m/unknown 0）；v3 allow_unknown 路径穿 1 unknown、min clearance 0.0799m，仅标红对比、不是安全路线。重力/米制由 EuRoC GT 锚定，仅离线 DEMO、非自动米制、静态 2D；不读实时相机/不驱动设备。",
                "动态过滤（可选，默认开）：仅把 YOLO 的 person/动物框（score≥0.25，外扩 8px）传给 VO 剔除动态特征；不传 vehicle 等静态误检；空框/过期/关闭=旧无 mask 行为。host 长序列 RPE/ATE 有收益，短序列不保证；Android 默认开可在「更多」关闭。",
                "语义着色/静态去人仅用于内置 v4 42,025V DEMO：Person 2,531V(6.02%)；floor/wall/ceiling 57.37% 是几何启发式、不是学习分割；未标注 36.61%；物体类仅 Person；无 GT；on-device/导入网格无标签、不能套用。",
                "稠密地图路线（内置 DEMO）：只在已观测地面块内演示 ESDF 路径；真实相机起点附近无网格(unknown)，不能从当前相机位置安全规划；非米制、无重力、静态 2D 高度带。",
                "实测范围：已在 Android 10 / Android 15 模拟器上验证；**物理 Mi 8 SE 等真机尚未实测**，真机性能与兼容性请以实际为准。",
                "隐私：相机、地图、日志都保存在手机的应用专属目录；不申请存储、位置、麦克风、网络权限；分享日志包由你主动发起。"
        };
        for (String s : items) { TextView tv = MonoUi.text(this, "•  " + s, 10, getColor(R.color.studio_text), Typeface.DEFAULT); tv.setLineSpacing(dp(2), 1.14f); MonoUi.addTop(this, limit, tv, 7); }
        MonoUi.addTop(this, c, limit, 8);

        LinearLayout lc = MonoUi.card(this);
        lc.addView(MonoUi.bold(this, "遇到问题 / 反馈", 13, getColor(R.color.studio_teal)));
        TextView lt = MonoUi.text(this, "「日志与诊断」里可以看到自动记录的事件和运行状态，并一键导出日志包（ZIP）分享给开发者。日志不会自动上传。", 10, getColor(R.color.studio_muted), Typeface.DEFAULT); lt.setLineSpacing(dp(2), 1.13f); MonoUi.addTop(this, lc, lt, 4);
        Button log = MonoUi.pill(this, "● 打开日志与诊断", true); log.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { startActivity(new Intent(HelpActivity.this, LogDiagActivity.class)); } });
        MonoUi.addTop(this, lc, log, 6);
        Button more = MonoUi.pill(this, "更多工具（3D / 路线 / 稠密重建 / 旧入口）", false); more.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { finish(); } });
        MonoUi.addTop(this, lc, more, 6);
        TextView mt = MonoUi.text(this, "提示：返回主界面，点右上角「更多」即可看到空间导航、稠密重建、离线演示与旧版入口；常用操作都在首页和「地图库」里。", 9, getColor(R.color.studio_dim), Typeface.DEFAULT); mt.setLineSpacing(dp(2), 1.12f); MonoUi.addTop(this, lc, mt, 4);
        MonoUi.addTop(this, c, lc, 8);

        sv.addView(c);
        root.addView(sv, new FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        root.setOnApplyWindowInsetsListener(new View.OnApplyWindowInsetsListener() {
            @Override public WindowInsets onApplyWindowInsets(View v, WindowInsets in) { sv.setPadding(0, in.getSystemWindowInsetTop(), 0, in.getSystemWindowInsetBottom()); return in; }
        });
        return root;
    }
}
