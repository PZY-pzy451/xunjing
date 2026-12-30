package com.xunjing.slam;

import android.app.Activity;
import android.os.*;
import android.hardware.*;
import android.hardware.camera2.*;
import android.media.*;
import android.util.Log;
import android.graphics.*;
import android.text.TextUtils;
import android.view.*;
import android.widget.*;
import android.content.Intent;
import android.content.pm.PackageManager;
import org.json.*;
import java.io.*;
import java.text.SimpleDateFormat;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * v21 lean real-time VIO page (based on v20 StreamActivity; camera/IMU/fusion logic unchanged).
 * v21 changes: semantic YOLO/DeepLab REMOVED from this page (was heavy + observation only); UI <=4Hz, lean (preview + one-line
 * status + path verdict); no per-frame int[]/Bitmap/color/grid allocations (preview built only on due frames, grid/path only <=4Hz);
 * F logs throttled to every 5 frames (still parseable); AppLog init/crash/session events + 日志 button; tracked-frame keyframe
 * capture (DenseKeyframeCapture) + 保存+稠密 (MonoMapStore.saveNewMap -> finalizeToMap -> OnDeviceDenseActivity auto).
 * v25-B: after save + keyframe finalize and BEFORE dense, AutoLoop (save-time automatic loop closure + apply; pref
 * auto_loop_v25 default ON, toggle on this page) runs MapLoopPost and writes corrected poses back to map.json /
 * dense_keyframes.json (backup .pre_loop, rollback on error, worlds/<id>/loop.json). NOT live/in-engine loop closure.
 */
public final class StreamActivity extends Activity {
    static {System.loadLibrary("mono_slam");}
    static native long createStream(double[] config);
    static native double[] updateStream(long handle,double t,double[] imu,float[] r,float[] p,byte[] gray,int w,int feedback);
    static native void releaseStream(long h);
    static final String TAG="XJ21",PATH="mono/replay_euroc_mh01/";
    final Handler ui=new Handler(Looper.getMainLooper());
    final ExecutorService worker=Executors.newSingleThreadExecutor();
    final ExecutorService io=Executors.newSingleThreadExecutor();
    TextView label,stats,plan;
    ImageView preview;
    Button saveBtn,startReplayBtn,startLiveBtn,stopBtn,retryBtn,autoLoopBtn,logBtn;
    Button weakTextureBtn;
    Button hiResBtn;
    LinearLayout startBox,runBox,doneBox;
    TextView doneBanner;
    // v28: live preview pump + adaptive keyframe + weak-texture preset
    static final int LIVE_KF_MAX=150;      // v29: live keyframe cap 72→150 (replay stays 38–40 forward keyframes)
    static final int REPLAY_KF_LIMIT=40;
    static final String WEAK_PREF="xunjing_v28", WEAK_KEY="weak_texture_boost";
    static final String V29_PREF="xunjing_v29", HI_RES_KEY="capture_hi_res";
    boolean weakTextureOn(){try{return getSharedPreferences(WEAK_PREF,MODE_PRIVATE).getBoolean(WEAK_KEY,true);}catch(Throwable t){return true;}}
    void setWeakTexture(boolean on){try{getSharedPreferences(WEAK_PREF,MODE_PRIVATE).edit().putBoolean(WEAK_KEY,on).apply();}catch(Throwable ignored){}}
    boolean captureHiResOn(){try{return getSharedPreferences(V29_PREF,MODE_PRIVATE).getBoolean(HI_RES_KEY,true);}catch(Throwable t){return true;}}
    void setCaptureHiRes(boolean on){try{getSharedPreferences(V29_PREF,MODE_PRIVATE).edit().putBoolean(HI_RES_KEY,on).apply();}catch(Throwable ignored){}}
    // v26 UI state: 0=开始前, 1=采集中/回放中, 2=结束可保存, 3=保存中(含启动稠密)
    volatile int uiState=0;
    static final int ST_START=0,ST_RUNNING=1,ST_DONE=2,ST_SAVING=3;
    Run active,lastRun;
    float density;
    int dp(int v){return Math.round(v*density);}
    void toast(String s){try{Toast.makeText(this,s,Toast.LENGTH_LONG).show();}catch(Throwable ignored){}}
    TextView text(LinearLayout host,String s,int size,int color){
        TextView v=new TextView(this);v.setText(s);v.setTextColor(color);v.setTextSize(size);
        v.setPadding(0,dp(4),0,dp(4));host.addView(v);return v;
    }
    void button(LinearLayout row,String s,View.OnClickListener l){
        Button b=MonoUi.small(this,s); b.setOnClickListener(l);
        LinearLayout.LayoutParams lp=new LinearLayout.LayoutParams(0,dp(46),1);lp.setMargins(3,3,3,3);row.addView(b,lp);
    }
    @Override protected void onCreate(Bundle state){
        super.onCreate(state);density=getResources().getDisplayMetrics().density;
        AppLog.init(this); AppLog.installCrashHandler(this);
        AppLog.event("STREAM", "open v" + BuildConfig.VERSION_NAME + " code=" + BuildConfig.VERSION_CODE + " semantic=off");
        ScrollView sv=new ScrollView(this);sv.setBackgroundColor(0xff07141d);
        LinearLayout root=new LinearLayout(this);root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(14),dp(30),dp(14),dp(26));sv.addView(root);setContentView(sv);

        // ---- v26 header: 返回 + 第 2 步 · 采集建图 + 三步流程条 ----
        LinearLayout topRow=new LinearLayout(this);topRow.setOrientation(LinearLayout.HORIZONTAL);topRow.setGravity(Gravity.CENTER_VERTICAL);
        Button back=MonoUi.small(this,"‹ 返回");back.setContentDescription("stream_back");back.setOnClickListener(v->finish());
        topRow.addView(back);
        TextView step=UiFlow.stepLabel(this,1);step.setContentDescription("stream_step_label");
        LinearLayout.LayoutParams stp=new LinearLayout.LayoutParams(0,ViewGroup.LayoutParams.WRAP_CONTENT,1f);stp.leftMargin=dp(8);topRow.addView(step,stp);
        MonoUi.addTop(this,root,topRow,0);
        MonoUi.addTop(this,root,UiFlow.steps(this,1),8);
        TextView title=MonoUi.bold(this,"采集建图",20,getColor(R.color.studio_text));title.setContentDescription("stream_title");
        MonoUi.addTop(this,root,title,12);

        // user-level state line (one line; technical stats/path verdict live in folded 技术详情 only)
        label=MonoUi.text(this,"选择输入源开始采集",12,getColor(R.color.studio_teal),Typeface.DEFAULT);label.setLineSpacing(dp(2),1.12f);
        label.setContentDescription("stream_state_line");
        MonoUi.addTop(this,root,label,6);

        // preview: hidden before start (no empty black box); visible while capturing and on completed replay
        preview=new ImageView(this);preview.setBackgroundColor(0xff102735);preview.setScaleType(ImageView.ScaleType.FIT_CENTER);preview.setVisibility(View.GONE);
        LinearLayout.LayoutParams pvp=new LinearLayout.LayoutParams(-1,dp(210));pvp.topMargin=dp(8);root.addView(preview,pvp);

        // ---- state 1: 开始前 -> 两个输入按钮（主：双传感回放；次：实时相机采集）----
        startBox=new LinearLayout(this);startBox.setOrientation(LinearLayout.VERTICAL);
        startReplayBtn=MonoUi.pill(this,"开始双传感回放（演示）",true);startReplayBtn.setContentDescription("stream_start_replay");
        startReplayBtn.setOnClickListener(v->start(false));
        LinearLayout.LayoutParams rp=new LinearLayout.LayoutParams(-1,dp(52));rp.topMargin=dp(4);startBox.addView(startReplayBtn,rp);
        startLiveBtn=MonoUi.pill(this,"开始实时相机采集",false);startLiveBtn.setContentDescription("stream_start_live");
        startLiveBtn.setOnClickListener(v->start(true));
        LinearLayout.LayoutParams lvp=new LinearLayout.LayoutParams(-1,dp(48));lvp.topMargin=dp(8);startBox.addView(startLiveBtn,lvp);
        TextView eb=MonoUi.text(this,"双传感 = 相机 + IMU；演示回放不需要相机权限，真机请用实时相机采集。",9.3f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        eb.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,startBox,eb,6);
        // v28: visible low-texture / enclosed-space guidance before live capture (helps ceiling/wall coverage)
        TextView ltTip=MonoUi.text(this,"小空间/弱纹理：慢速平移+旋转，四周拍完再缓慢仰拍天花板；让门/家具/灯具/墙角入镜，避免贴白墙。",9.4f,getColor(R.color.studio_amber),Typeface.DEFAULT);
        ltTip.setLineSpacing(dp(2),1.12f);ltTip.setContentDescription("stream_low_texture_tip");
        MonoUi.addTop(this,startBox,ltTip,7);
        MonoUi.addTop(this,root,startBox,10);

        // ---- state 2: 采集中/回放中 -> 主按钮「停止」（预览/状态行已在上方）----
        runBox=new LinearLayout(this);runBox.setOrientation(LinearLayout.VERTICAL);runBox.setVisibility(View.GONE);
        stopBtn=MonoUi.pill(this,"停止",true);stopBtn.setContentDescription("stream_stop");stopBtn.setOnClickListener(v->stop());
        LinearLayout.LayoutParams stbp=new LinearLayout.LayoutParams(-1,dp(52));stbp.topMargin=dp(2);runBox.addView(stopBtn,stbp);
        TextView rh=MonoUi.text(this,"停止后可保存已采集的帧；回放结束会自动优化轨迹并进入保存步骤。",9.3f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        rh.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,runBox,rh,6);
        MonoUi.addTop(this,root,runBox,10);

        // ---- state 3: 结束可保存 -> 横幅 + 主「保存并生成 3D」 + 次「重新采集」----
        doneBox=new LinearLayout(this);doneBox.setOrientation(LinearLayout.VERTICAL);doneBox.setVisibility(View.GONE);
        doneBanner=MonoUi.bold(this,"采集完成！点下面保存并生成 3D",14,getColor(R.color.studio_teal));
        doneBanner.setGravity(Gravity.CENTER);doneBanner.setPadding(dp(12),dp(12),dp(12),dp(12));
        doneBanner.setBackground(MonoUi.rounded(getColor(R.color.studio_teal_soft),dp(16),dp(1),getColor(R.color.studio_teal)));
        doneBanner.setContentDescription("stream_done_banner");doneBox.addView(doneBanner,new LinearLayout.LayoutParams(-1,ViewGroup.LayoutParams.WRAP_CONTENT));
        saveBtn=MonoUi.pill(this,"保存并生成 3D",true);saveBtn.setContentDescription("stream_save_generate_3d");saveBtn.setOnClickListener(v->saveDense());
        LinearLayout.LayoutParams sp=new LinearLayout.LayoutParams(-1,dp(54));sp.topMargin=dp(10);doneBox.addView(saveBtn,sp);
        retryBtn=MonoUi.small(this,"重新采集");retryBtn.setContentDescription("stream_retry");retryBtn.setOnClickListener(v->resetToIdle());
        LinearLayout.LayoutParams rtp=new LinearLayout.LayoutParams(-1,dp(44));rtp.topMargin=dp(8);doneBox.addView(retryBtn,rtp);
        MonoUi.addTop(this,root,doneBox,10);
        // v26: done banner + primary "保存并生成 3D" belong at the TOP of the save-ready state
        // (design: 顶部下一步横幅), before the last preview; re-order while keeping the same view.
        root.removeView(doneBox);
        int pvIndex=root.indexOfChild(preview);
        root.addView(doneBox,pvIndex>=0?pvIndex:root.getChildCount(),doneBox.getLayoutParams());

        // ---- advanced fold: auto-loop preference (same AutoLoop pref; default ON) ----
        LinearLayout advContent=new LinearLayout(this);advContent.setOrientation(LinearLayout.VERTICAL);
        autoLoopBtn=MonoUi.small(this,"自动回环优化（推荐）："+(AutoLoop.isEnabled(this)?"已开启":"已关闭"));
        autoLoopBtn.setContentDescription("stream_auto_loop_toggle");
        autoLoopBtn.setOnClickListener(v->{
            boolean on=!AutoLoop.isEnabled(StreamActivity.this);AutoLoop.setEnabled(StreamActivity.this,on);
            autoLoopBtn.setText("自动回环优化（推荐）："+(on?"已开启":"已关闭"));
            toast(on?"已开启自动回环优化：回放结束会自动优化轨迹（推荐）":"已关闭自动回环优化；仍可在 WorldDetail 手动做回环优化");
            AppLog.event("STREAM","auto_loop_toggle on="+on);
        });
        LinearLayout.LayoutParams alp=new LinearLayout.LayoutParams(-1,dp(42));alp.topMargin=dp(2);advContent.addView(autoLoopBtn,alp);
        TextView an=MonoUi.text(this,"回放结束时会自动检测回环并优化轨迹（保存前）；若未运行，保存时仍会尝试自动优化。关闭后仍可在 WorldDetail 手动回环优化。",9.2f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        an.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,advContent,an,4);
        // v29: high-resolution live capture (default ON: highest 4:3 ≤1280×960; fallback logged)
        hiResBtn=MonoUi.small(this,"高分辨率采集（1280×960，推荐）："+(captureHiResOn()?"已开启":"已关闭"));
        hiResBtn.setContentDescription("stream_hires_toggle");
        hiResBtn.setOnClickListener(v->{
            boolean on=!captureHiResOn();setCaptureHiRes(on);
            hiResBtn.setText("高分辨率采集（1280×960，推荐）："+(on?"已开启":"已关闭"));
            toast(on?"已开启高分辨率采集：下次实时采集按 4:3 选最高 ≤1280×960（实际以相机支持为准；更吃 CPU/内存）":"已关闭高分辨率采集：实时采集回到 640×480");
            AppLog.event("STREAM","hi_res_toggle on="+on);
        });
        LinearLayout.LayoutParams hlp=new LinearLayout.LayoutParams(-1,dp(42));hlp.topMargin=dp(4);advContent.addView(hiResBtn,hlp);
        TextView hnote=MonoUi.text(this,"仅实时相机、下次采集生效；回放固定 752×480。开启后按 4:3 选最高 ≤1280×960（优先 1280×960→960×720→640×480，实际以相机支持为准；fallback 写 LIVE_RES 日志）。关闭=原 640×480；高分辨率更吃 CPU/内存、稠密更慢。",9.2f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        hnote.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,advContent,hnote,4);
        // v28: weak-texture live preset (more features / lower thresholds; default ON)
        weakTextureBtn=MonoUi.small(this,"弱纹理增强（更多特征/低阈值，推荐）："+(weakTextureOn()?"已开启":"已关闭"));
        weakTextureBtn.setContentDescription("stream_weak_texture_toggle");
        weakTextureBtn.setOnClickListener(v->{
            boolean on=!weakTextureOn();setWeakTexture(on);
            weakTextureBtn.setText("弱纹理增强（更多特征/低阈值，推荐）："+(on?"已开启":"已关闭"));
            toast(on?"已开启弱纹理增强：实时采集使用更多特征/低阈值（更吃 CPU，但更利于白墙/天花板）":"已关闭弱纹理增强；实时采集回到默认特征配置");
            AppLog.event("STREAM","weak_texture_toggle on="+on);
        });
        LinearLayout.LayoutParams wlp=new LinearLayout.LayoutParams(-1,dp(42));wlp.topMargin=dp(4);advContent.addView(weakTextureBtn,wlp);
        TextView wnote=MonoUi.text(this,"仅实时相机、下次采集生效（回放固定 EuRoC 预设）；默认开启。弱纹理增强=特征 420 / 更低检测阈值 / 更大 KLT 窗口 / 更宽 FB 门限 / 更易初始化；更多关键帧（≤150）与更多特征可缓解白墙/天花板空洞，但不保证无空洞。",9.2f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        wnote.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,advContent,wnote,4);
        // v29: on-device dense TSDF resolution (128/160/192; default 160). Applies to next dense run.
        final Button denseDimBtn=MonoUi.small(this,"稠密 TSDF 分辨率（128/160/192，默认160）："+OnDeviceDenseJob.getMaxDim(this));
        denseDimBtn.setContentDescription("stream_dense_maxdim_toggle");
        denseDimBtn.setOnClickListener(v->{
            int cur=OnDeviceDenseJob.getMaxDim(StreamActivity.this);
            int nxt=cur==160?128:(cur==128?192:160);
            OnDeviceDenseJob.setMaxDim(StreamActivity.this,nxt);
            denseDimBtn.setText("稠密 TSDF 分辨率（128/160/192，默认160）："+nxt);
            toast("稠密 TSDF 分辨率："+nxt+"（下次生成稠密生效；越高越细但更慢/更耗内存）");
            AppLog.event("STREAM","dense_maxdim_toggle value="+nxt);
        });
        LinearLayout.LayoutParams dlp=new LinearLayout.LayoutParams(-1,dp(42));dlp.topMargin=dp(4);advContent.addView(denseDimBtn,dlp);
        TextView dnote=MonoUi.text(this,"稠密 TSDF 分辨率：128（快/省内存）→160（默认，更细）→192（最细，最慢、最耗内存，低内存机慎用）。仅影响后续稠密重建；关键帧/语义/3DGS 的全量关键帧不会被改动（稠密输入超过 72 帧时会均匀抽样到 ≤72 帧以控制耗时）。",9.2f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        dnote.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,advContent,dnote,4);
        MonoUi.addTop(this,root,UiFlow.collapsible(this,"高级选项",advContent,false),8);

        // ---- tech fold: all internal stats + path verdict stay available, hidden by default ----
        LinearLayout techContent=new LinearLayout(this);techContent.setOrientation(LinearLayout.VERTICAL);
        stats=MonoUi.text(this,"技术统计将在采集中显示",9.5f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        stats.setLineSpacing(dp(2),1.12f);stats.setContentDescription("stream_tech_stats");
        techContent.addView(stats,new LinearLayout.LayoutParams(-1,ViewGroup.LayoutParams.WRAP_CONTENT));
        plan=MonoUi.text(this,"路径判定：无有效路径",9.5f,getColor(R.color.studio_amber),Typeface.DEFAULT);
        plan.setLineSpacing(dp(2),1.12f);plan.setContentDescription("stream_plan_verdict");
        LinearLayout.LayoutParams plp=new LinearLayout.LayoutParams(-1,ViewGroup.LayoutParams.WRAP_CONTENT);plp.topMargin=dp(4);techContent.addView(plan,plp);
        TextView tn=MonoUi.text(this,"内部诊断：跟踪/fused/深度/回环/丢帧/IMU/关键帧/耗时；路径判定仅预览，不驱动设备。",9.0f,getColor(R.color.studio_dim),Typeface.DEFAULT);
        tn.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,techContent,tn,4);
        MonoUi.addTop(this,root,UiFlow.collapsible(this,"技术详情",techContent,false),4);

        // ---- honest notes fold (original disclaimer kept; only collapsed, not deleted) ----
        LinearLayout infoContent=new LinearLayout(this);infoContent.setOrientation(LinearLayout.VERTICAL);
        TextView foot=MonoUi.text(this,"仅离线 DEMO/研究模式，不驱动设备；静态场景不保证跟踪。\n相对尺度（非米制）；不是实时高精度建图；回放结束/保存时的自动回环优化不是实时引擎内闭环；数据只保存在本机 App 私有目录。\n"
                +"封闭小空间/天花板：纯白墙、天花板缺少可跟踪纹理，单目 KLT 容易跟丢或三角化不足，会出现轨迹断开或稠密空洞。IMU 只用于融合预览/栅格（不写入保存的轨迹/关键帧），当前没有 IMU-only 关键帧 fallback。本版用更多关键帧（实时最多 150 张）+ 弱纹理增强（更多特征/低阈值，可选）+ 更易初始化来缓解；不保证封顶、不保证无空洞。请慢速、有重叠地拍，让门/家具/灯具/墙角等有纹理物体入镜，四周拍完再缓慢仰拍天花板。\n"
                +"实时取景预览为灰度、独立 pump 目标 15fps（高分辨率时按步长降采样到显示宽≤640；不阻塞 SLAM worker）；关键帧仍保存彩色 JPEG（live I420→JPEG，质量90）。关键帧为自适应采集，上限 150（达到上限后停止新增，仍可保存）；回放固定前向 stride=3（约 38–40 张）。稠密默认 TSDF 160、输入关键帧均匀抽样 ≤72（原地图/语义/3DGS 仍用全部关键帧）；高分辨率/更多帧/更高 TSDF 更吃 CPU 与内存。",9.2f,getColor(R.color.studio_muted),Typeface.DEFAULT);
        foot.setLineSpacing(dp(2),1.12f);MonoUi.addTop(this,infoContent,foot,4);
        MonoUi.addTop(this,root,UiFlow.collapsible(this,"说明与限制",infoContent,false),4);

        // ---- small tools (日志 kept as small button; 返回 is at top) ----
        LinearLayout tools=new LinearLayout(this);tools.setOrientation(LinearLayout.HORIZONTAL);tools.setGravity(Gravity.CENTER_VERTICAL);
        logBtn=MonoUi.small(this,"日志");logBtn.setContentDescription("stream_log");
        logBtn.setOnClickListener(v->{AppLog.event("STREAM","open logs");try{startActivity(new Intent(this,LogDiagActivity.class));}catch(Throwable t){toast("日志页不可用："+t);}});
        tools.addView(logBtn);
        TextView toolsHint=MonoUi.text(this,"导出/查看运行日志",9.0f,getColor(R.color.studio_dim),Typeface.DEFAULT);
        LinearLayout.LayoutParams thp=new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT,ViewGroup.LayoutParams.WRAP_CONTENT);thp.leftMargin=dp(8);tools.addView(toolsHint,thp);
        MonoUi.addTop(this,root,tools,10);

        showIdle("选择输入源开始采集");
    }

    // ---------- v26 three-state UI helpers (UI thread only) ----------
    void showIdle(String line){
        uiState=ST_START;
        startBox.setVisibility(View.VISIBLE);runBox.setVisibility(View.GONE);doneBox.setVisibility(View.GONE);
        preview.setVisibility(View.GONE);preview.setImageDrawable(null);
        saveBtn.setEnabled(false);
        label.setText(line==null||line.trim().isEmpty()?"选择输入源开始采集":line);
        label.setTextColor(getColor(R.color.studio_teal));
    }
    void showRunning(String line){
        uiState=ST_RUNNING;
        startBox.setVisibility(View.GONE);runBox.setVisibility(View.VISIBLE);doneBox.setVisibility(View.GONE);
        preview.setVisibility(View.VISIBLE);
        saveBtn.setEnabled(false);
        label.setText(line==null?"正在准备…":line);label.setTextColor(getColor(R.color.studio_teal));
    }
    void showDoneResult(boolean onlineApplied,int loops,String bannerText,String line,boolean enableSave){
        uiState=ST_DONE;
        startBox.setVisibility(View.GONE);runBox.setVisibility(View.GONE);doneBox.setVisibility(View.VISIBLE);
        if(preview.getDrawable()!=null)preview.setVisibility(View.VISIBLE);
        saveBtn.setEnabled(enableSave);
        doneBanner.setText(bannerText==null||bannerText.isEmpty()?"采集完成！点下面保存并生成 3D":bannerText);
        label.setText(line!=null?line:(onlineApplied?"已自动优化轨迹（"+loops+" 回环）":"回放完成，可保存并生成 3D"));
        label.setTextColor(getColor(R.color.studio_teal));
    }
    void showDone(boolean onlineApplied,int loops,String line){
        showDoneResult(onlineApplied,loops,"采集完成！点下面保存并生成 3D",line,true);
    }
    void showDonePreparing(String line){
        uiState=ST_DONE;
        startBox.setVisibility(View.GONE);runBox.setVisibility(View.GONE);doneBox.setVisibility(View.VISIBLE);
        if(preview.getDrawable()!=null)preview.setVisibility(View.VISIBLE);
        saveBtn.setEnabled(false);
        doneBanner.setText("采集完成！点下面保存并生成 3D");
        label.setText(line==null?"正在自动优化轨迹…（保存前）":line);label.setTextColor(getColor(R.color.studio_teal));
    }
    void showSaving(String line){
        uiState=ST_SAVING;
        startBox.setVisibility(View.GONE);runBox.setVisibility(View.GONE);doneBox.setVisibility(View.VISIBLE);
        saveBtn.setEnabled(false);
        label.setText(line==null?"正在保存并生成 3D…":line);label.setTextColor(getColor(R.color.studio_teal));
    }
    void resetToIdle(){
        stop();
        active=null;lastRun=null;
        stats.setText("技术统计将在采集中显示");plan.setText("路径判定：无有效路径");
        preview.setImageDrawable(null);
        showIdle("选择输入源开始采集");
        AppLog.event("STREAM","reset_to_idle");
    }
    void start(boolean live){
        if(live && checkSelfPermission(android.Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED){
            requestPermissions(new String[]{android.Manifest.permission.CAMERA},20);return;
        }
        stop();Run run=new Run(live);active=run;lastRun=run;
        DenseKeyframeCapture.begin(getApplicationContext(), live?"live":"replay");
        AppLog.event("STREAM", "start "+(live?"live":"replay")+" semantic=off kfBegin=true");
        stats.setText("正在准备数据…");plan.setText("路径判定：等待…");
        preview.setImageDrawable(null);
        showRunning(live?"正在准备实时相机采集…":"正在准备双传感回放…");
        worker.execute(()->{try{if(live)run.open();else run.replay();}catch(Exception e){run.fail(e);}});
    }
    @Override public void onRequestPermissionsResult(int c,String[] p,int[] grant){
        super.onRequestPermissionsResult(c,p,grant);
        if(c==20 && grant.length>0 && grant[0]==0)start(true);else showIdle("未获相机权限，可使用双传感回放");
    }
    void stop(){
        Run a=active;active=null;
        if(a!=null){a.cancel=true;try{a.stopPreviewPump();}catch(Throwable ignored){}try{worker.execute(a::close);}catch(Throwable ignored){}}
        try{if(lastRun!=null)lastRun.stopPreviewPump();}catch(Throwable ignored){}
        AppLog.event("STREAM","stop requested active="+(a!=null));
        // v26: only an actively running capture transitions the UI. A completed replay already in
        // ST_DONE must not flip back to "已停止" when onPause fires while launching the 3D page;
        // ST_SAVING likewise is left untouched so the save→dense hand-off stays stable.
        if(uiState==ST_RUNNING){
            Run r=lastRun;
            boolean has=a!=null&&r!=null&&r.tracked>0&&!r.traj.isEmpty();
            stats.setText("已停止");plan.setText("路径判定：无有效路径");preview.setImageDrawable(null);
            preview.setVisibility(View.GONE);
            if(has)showDoneResult(false,0,"采集已停止，可保存已采集的帧","已停止采集，可保存已采集的 "+r.tracked+" 帧",true);
            else showIdle("已停止 · 选择输入源开始采集");
        }
    }
    @Override protected void onPause(){stop();super.onPause();}
    @Override protected void onResume(){
        super.onResume();
        // Returning from the 3D page after save: keep a clear, non-clickable saved state.
        if(uiState==ST_SAVING&&doneBanner!=null){
            uiState=ST_DONE;
            doneBanner.setText("已保存 · 3D 生成已启动");
            label.setText("已保存地图并启动 3D 生成；可返回地图结果查看");
            saveBtn.setEnabled(false);
        }
    }
    @Override protected void onDestroy(){
        AppLog.event("STREAM","destroy");
        try{if(active!=null)active.stopPreviewPump();if(lastRun!=null)lastRun.stopPreviewPump();}catch(Throwable ignored){}
        try{ui.removeCallbacksAndMessages(null);}catch(Throwable ignored){}
        worker.shutdown();io.shutdown();super.onDestroy();
    }
    String asset(String f)throws Exception{
        try(BufferedReader r=new BufferedReader(new InputStreamReader(getAssets().open(f)))){
            StringBuilder s=new StringBuilder();for(String l;(l=r.readLine())!=null;)s.append(l);return s.toString();
        }
    }

    // ---------- v21: 保存 + 稠密 (replay/live tracked frames only) ----------
    void saveDense(){
        final Run r=lastRun;
        if(r==null || r.tracked==0 || r.traj.isEmpty()){
            toast("无跟踪帧，未保存"); AppLog.event("STREAM","save_dense aborted: no tracked frames tracked="+(r==null?0:r.tracked)+" traj="+(r==null?0:r.traj.size())); return;
        }
        if(uiState==ST_START||uiState==ST_RUNNING){toast("请先完成一次采集，再保存并生成 3D");AppLog.event("STREAM","save_dense blocked state="+uiState+" tracked="+r.tracked);return;}
        if(r.onlineLoopBusy){toast("在线回环检测中，请稍候…");return;}
        showSaving("正在保存地图并收尾关键帧…");
        stats.setText("正在保存地图并收尾关键帧…（随后自动回环并生成 3D）");
        AppLog.event("STREAM","save_dense requested tracked="+r.tracked+" kfRequested="+r.kfRequested+" traj="+r.traj.size());
        io.execute(()->{
            try{
                JSONObject map=buildStreamMap(r);
                JSONObject saved=MonoMapStore.saveNewMap(getApplicationContext(),map);
                final String id=saved.optString("id");
                final int kfSaved=DenseKeyframeCapture.finalizeToMap(getApplicationContext(),id);
                final int skipped=DenseKeyframeCapture.skippedCount();
                final long bytes=MonoMapStore.mapFile(getApplicationContext(),id).length();
                try { WorldStore.onMapSaved(getApplicationContext(), id, saved); } catch (Throwable t) { Log.w(TAG, "world onMapSaved(stream): " + t); }
                AppLog.event("STREAM","save_dense saved map="+id+" poses="+r.traj.size()+" kfSaved="+kfSaved+" skipped="+skipped+" bytes="+bytes);
                Log.i(TAG,"STREAM_SAVE_DENSE map="+id+" poses="+r.traj.size()+" kfSaved="+kfSaved+" skipped="+skipped+" bytes="+bytes);
                if(kfSaved<2){
                    AppLog.event("STREAM","save_dense keyframes_insufficient kfSaved="+kfSaved+" skipped="+skipped);
                    runOnUiThread(()->{stats.setText("已保存 · 关键帧不足（"+kfSaved+"）");
                        showDoneResult(false,0,"保存完成，但关键帧不足","已保存地图 · 关键帧不足（"+kfSaved+"），请重新采集",false);
                        toast("已保存地图，但关键帧不足（"+kfSaved+" < 2），无法生成稠密；请重新回放并保持跟踪");});
                    return;
                }
                // v25-B: save-time automatic loop closure + apply, BEFORE auto dense.
                // Honest scope: runs on the just-saved map (background IO thread); NOT live/in-engine
                // loop closure and never feeds corrected poses back into live tracking.
                // Preference auto_loop_v25 default ON (toggle on this page). No loops => map untouched.
                AutoLoopCore.Outcome loopOut=null;
                if(r.onlineLoopApplied&&r.onlineLoopResult!=null){
                    // v25.1: replay-end online pass already applied corrected poses to Run.traj and
                    // DenseKeyframeCapture records before save. Do NOT run AutoLoop a second time;
                    // publish the online loop layer for this final map id instead.
                    try{
                        LoopOnline.publishWorldLoop(getApplicationContext(),id,r.onlineLoopResult);
                        try{ WorldStore.sync(getApplicationContext()); }catch(Throwable ignored){}
                        loopOut=r.onlineLoopResult.outcome;
                        Log.i(TAG,"ONLINE_LOOP save_publish map="+id+" loops="+(loopOut==null?0:loopOut.loops)+" auto_loop_skipped=true");
                        AppLog.event("ONLINE_LOOP","save_publish map="+id+" loops="+(loopOut==null?0:loopOut.loops)+" skipped_save_time_autoloop=true");
                        AppLog.event("AUTOLOOP","skip map="+id+" reason=already_applied_online_before_save loops="+(loopOut==null?0:loopOut.loops));
                    }catch(Throwable t){ Log.e(TAG,"ONLINE_LOOP publish exception",t); AppLog.event("ONLINE_LOOP","publish_exception map="+id+" err="+t); }
                }else{
                    try{ loopOut=AutoLoop.runForSavedMap(getApplicationContext(),id); }
                    catch(Throwable t){ Log.e(TAG,"AUTOLOOP wrapper exception",t); AppLog.event("AUTOLOOP","wrapper_exception map="+id+" err="+t); }
                }
                final AutoLoopCore.Outcome lo=loopOut;
                final boolean onlineSaved=r.onlineLoopApplied&&r.onlineLoopResult!=null;
                final String loopTag=onlineSaved?(lo!=null&&lo.loops>0?" · 已自动优化轨迹（"+lo.loops+" 回环）":""):(lo==null?"":(lo.applied?" · 自动回环已应用("+lo.loops+")":(lo.rollback?" · 回环失败已回滚":(lo.skipped?"":(("no_accepted_loops".equals(lo.reason)||"not_optimized".equals(lo.reason))?" · 无可用回环(原图不变)":"")))));
                if(!OnDeviceDense.isAvailable()){
                    AppLog.event("STREAM","save_dense native_unavailable "+OnDeviceDense.loadErrorText());
                    runOnUiThread(()->{stats.setText("已保存"+loopTag+" · 本机稠密库不可用");
                        showDoneResult(false,0,"已保存，但本机稠密库不可用","已保存地图"+loopTag+" · 本机稠密库不可用，无法生成 3D",true);
                        toast("已保存地图"+loopTag+"；本机稠密库不可用，无法生成");});
                    return;
                }
                AppLog.event("ONDEVICE","auto trigger after Stream save map="+id+" keyframes="+kfSaved+" skipped="+skipped);
                runOnUiThread(()->{
                    stats.setText("已保存"+loopTag+" · 关键帧 "+kfSaved+" · 启动本机稠密…");
                    showSaving("已保存，正在打开 3D 结果…");toast("已保存地图"+loopTag+"，正在生成 3D…");
                    try{startActivity(new Intent(StreamActivity.this,OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID,id).putExtra(OnDeviceDenseActivity.EXTRA_AUTO,true));}
                    catch(Throwable t){
                        toast("稠密启动失败："+t);AppLog.event("ONDEVICE","auto start failed after Stream save map="+id+" err="+t);
                        showDoneResult(false,0,"已保存！点下面重试生成 3D","3D 页面启动失败："+t,true);
                    }
                });
            }catch(Throwable t){
                Log.e(TAG,"STREAM_SAVE_DENSE_FAIL",t);AppLog.event("STREAM","save_dense failed "+t);
                runOnUiThread(()->{showDoneResult(false,0,"保存失败，请重试","保存失败："+t.getMessage(),true);toast("保存失败："+t.getMessage());});
            }
        });
    }
    JSONObject buildStreamMap(Run r) throws Exception {
        JSONObject map=new JSONObject(); final long now=System.currentTimeMillis();
        map.put("schema",MonoMapStore.SCHEMA); map.put("schema_version","1.0");
        map.put("name","实时VIO "+(r.live?"相机":"回放")+" "+new SimpleDateFormat("MM-dd HH:mm",Locale.US).format(new Date(now)));
        map.put("created_utc_ms",now); map.put("created_utc_iso",StudioMetadata.isoUtc(now));
        map.put("app",new JSONObject().put("version",BuildConfig.VERSION_NAME).put("version_code",BuildConfig.VERSION_CODE));
        map.put("app_version",BuildConfig.VERSION_NAME); map.put("app_version_code",BuildConfig.VERSION_CODE);
        map.put("device",new JSONObject().put("manufacturer",Build.MANUFACTURER).put("model",Build.MODEL).put("sdk_int",Build.VERSION.SDK_INT).put("release",Build.VERSION.RELEASE).put("abi",Build.SUPPORTED_ABIS.length>0?Build.SUPPORTED_ABIS[0]:""));
        map.put("calibration_id",r.calibId); map.put("calibration",r.cal.toJson());
        map.put("scale",new JSONObject().put("unit","relative_unit").put("is_metric",false).put("note","v21 Stream VIO: single-monocular relative scale; not metric; not for navigation"));
        map.put("camera",new JSONObject().put("camera_id",r.live?"live_camera":"euroc_mh01_cam0(replay)").put("width",r.w).put("height",r.h));
        map.put("source",r.live?"stream_vio_live":"stream_vio_replay_euroc_mh01");
        JSONArray tr=new JSONArray(), kf=new JSONArray();
        for(int i=0;i<r.traj.size();i++){
            PoseRow p=r.traj.get(i); JSONObject o=new JSONObject();
            o.put("frame",p.frame); o.put("ts_ns",p.tsNs); o.put("utc_ms",p.utcMs);
            JSONArray rr=new JSONArray(); for(float v:p.rwc) rr.put(Math.round(v*1e6)/1e6); o.put("Rwc",rr);
            JSONArray tt=new JSONArray(); for(float v:p.twc) tt.put(Math.round(v*1e6)/1e6); o.put("twc",tt);
            tr.put(o);
            if(i==0||i==r.traj.size()-1||i%10==0){JSONObject k=new JSONObject();k.put("trajectory_index",i);k.put("frame",p.frame);k.put("ts_ns",p.tsNs);k.put("Rwc",rr);k.put("twc",tt);kf.put(k);}
        }
        // v21: real sparse VO landmarks from MonoSlamEngine.Frame.map3d (n3d*6: x,y,z,id,observations,created_frame) are
        // required by the on-device dense depth alignment (RANSAC linear z_vo = a*z_rel + b against VO map points).
        JSONArray pts=new JSONArray();
        for(float[] mp: r.mapPts.values()){
            JSONObject o=new JSONObject();
            o.put("id",(int)mp[3]);
            o.put("xyz",new JSONArray().put(Math.round(mp[0]*1e6)/1e6).put(Math.round(mp[1]*1e6)/1e6).put(Math.round(mp[2]*1e6)/1e6));
            o.put("observations",(int)mp[4]); o.put("created_frame",(int)mp[5]);
            pts.put(o);
        }
        // v23: do NOT fabricate trajectory-anchor "map_points" for tiny runs.
        // If fewer than 3 real VO landmarks exist, keep map_points as-is (<3);
        // dense_ondevice 0.2.0 will recover alignment points by ORB-matching
        // the captured keyframes and triangulating with their known VO poses.
        map.put("trajectory",tr); map.put("keyframes",kf);
        map.put("map_points",pts); map.put("semantic_points",new JSONArray()); map.put("objects",new JSONArray());
        JSONObject st=new JSONObject();
        st.put("frames_processed",r.frames); st.put("tracking_frames",r.tracked); st.put("trajectory_poses",tr.length()); st.put("keyframes",kf.length());
        st.put("dense_keyframes_captured",r.kfRequested); st.put("dense_keyframes_skipped",DenseKeyframeCapture.skippedCount());
        st.put("kf_limit",r.kfLimit());
        st.put("kf_policy",r.live?"live_adaptive_v29":"replay_forward_stride3");
        st.put("weak_texture_boost",r.live&&((r.flagsUsed&32)!=0));
        st.put("live_preview_pump","v29_15fps_decoupled_highres_downsample");
        st.put("capture_requested_size",r.captureReqW+"x"+r.captureReqH);
        st.put("capture_size",r.w+"x"+r.h);
        st.put("capture_hi_res",r.captureHiRes);
        st.put("capture_supported",r.captureSupported);
        st.put("capture_hi_res_pref",captureHiResOn());
        st.put("dense_tsdf_max_dim",OnDeviceDenseJob.getMaxDim(this));
        st.put("dense_input_frames_max",72);
        st.put("dense_input_frames_policy","maps<=72 use all; >72 evenly subsample to 72 (original map keeps all KFs)");
        st.put("imu_samples",r.imuCount); st.put("loops",r.loops); st.put("depth_runs",r.depth); st.put("drops",r.drops); st.put("map_points",pts.length()); st.put("objects",0);
        st.put("map_points_kind",r.mapPts.isEmpty()?"no real VO landmarks (<3) -> dense_ondevice ORB/known-pose fallback":"real VO map3d landmarks from MonoSlamEngine.Frame.map3d");
        st.put("note","v23 Stream VIO: real trajectory from tracked frames; map_points = real sparse VO landmarks (Frame.map3d) when available; if <3, dense_ondevice fallback triangulates ORB matches using known VO poses; objects empty; dense mesh generated on-device from captured keyframes (dense_maps/ondevice_<id>)");
        map.put("stats",st);
        map.put("dense",new JSONObject().put("schema","xunjing.dense_capture.v1").put("keyframes_staged",DenseKeyframeCapture.pendingCount()).put("note","v21 Stream tracked-frame keyframes -> finalizeToMap -> OnDeviceDense auto"));
        map.put("notes","v21 Stream save+dense; offline DEMO/research; no GT used; not metric; not navigation. semantic=off on this page.");
        // v25.1: replay-end online loop already corrected the recorded trajectory + staged
        // keyframes before save. Mark the map so save-time AutoLoop does not re-apply a second time.
        if(r.onlineLoopApplied && r.onlineLoopResult!=null){
            try{
                JSONObject al=new JSONObject();
                al.put("applied",true); al.put("online_before_save",true); al.put("source",LoopOnline.SOURCE);
                if(r.onlineLoopResult.outcome!=null){
                    al.put("loops",r.onlineLoopResult.outcome.loops);
                    al.put("corrected_rows",r.onlineLoopResult.outcome.correctedRows);
                    al.put("cost_before",r.onlineLoopResult.outcome.costBefore);
                    al.put("cost_after",r.onlineLoopResult.outcome.costAfter);
                    al.put("runtime_ms",r.onlineLoopResult.outcome.runtimeMs);
                }
                al.put("note","回放结束、保存前在线回环已应用到当前记录轨迹/关键帧；保存时 AutoLoop 跳过。非实时引擎内闭环。");
                map.put("auto_loop",al);
            }catch(Throwable ignored){}
        }
        return map;
    }

    static final class PoseRow { int frame; long tsNs,utcMs; float[] rwc,twc; }

    final class Run implements SensorEventListener{
        final boolean live;
        volatile boolean cancel;
        final AtomicBoolean busy=new AtomicBoolean();
        final ArrayDeque<double[]> queue=new ArrayDeque<>();
        final ArrayList<double[]> input=new ArrayList<>();
        final ArrayList<PoseRow> traj=new ArrayList<>();
        final LinkedHashMap<Integer,float[]> mapPts=new LinkedHashMap<>(); // v21: real VO map landmarks from Frame.map3d (id -> x,y,z,id,obs,created)
        final double[] config=new double[22];
        int w,h,frames,tracked,segment=-1,drops,loops,updates,depth,imuCount,ready,freeMax,obstacleMax,gridCalls,kfRequested;
        // v28 live adaptive keyframes + weak-texture preset + preview pump
        int flagsUsed=19;
        double lastKfTime=-1e9;
        int lastKfTracked=-1;
        boolean kfLimitLogged=false;
        volatile boolean previewPumpRunning=false;
        final Object previewLock=new Object();
        byte[] previewY;
        int previewSeq=0, previewSeenSeq=0;
        Bitmap previewBmp;
        int[] previewPx;
        int previewDispW,previewDispH;
        int previewStep=1,previewSW,previewSH;   // v29: high-res preview downsample (display width ≤640)
        int captureReqW=640,captureReqH=480; boolean captureHiRes=false; String captureSupported="";
        boolean previewAttached=false;
        int previewShown=0,previewSkipped=0;
        long previewT0=0,previewLastLog=0;
        double shift; volatile double lastGyro=-1;
        volatile long accelTime; volatile int gyroEvents,accelEvents;
        float ax,ay,az;
        long handle,begin;
        String quality="无完整标定";
        // v25.1 in-capture replay-end online loop state
        volatile boolean onlineLoopBusy=false;
        volatile boolean onlineLoopApplied=false;
        volatile LoopOnline.Result onlineLoopResult;
        MonoSlamEngine engine;
        MonoCalibration cal; String calibId="";
        CameraDevice camera;
        ImageReader reader;
        HandlerThread thread;
        SensorManager sensors;
        int orientation;
        boolean trusted;
        int[] gridBuf,colorBuf;
        byte[] yBuf;
        Run(boolean live){this.live=live;}
        void post(Runnable r){ui.post(()->{if(active==this && !cancel)r.run();});}

        /** v28: independent 15fps live preview pump (does not wait for SLAM worker / due-frame cadence). */
        void startPreviewPump(){
            if(!live)return;
            stopPreviewPump();
            if(w<=0||h<=0)return;
            previewY=new byte[w*h];
            previewSeq=0;previewSeenSeq=0;previewShown=0;previewSkipped=0;
            previewAttached=false;
            // v29: high-res source (e.g. 1280×960) -> preview is strided to display width ≤640
            previewStep=Math.max(1,(int)Math.ceil(Math.max(w,h)/640.0));
            previewSW=Math.max(1,w/previewStep); previewSH=Math.max(1,h/previewStep);
            boolean swap=(orientation==90||orientation==270);
            previewDispW=swap?previewSH:previewSW;previewDispH=swap?previewSW:previewSH;
            try{previewBmp=Bitmap.createBitmap(previewDispW,previewDispH,Bitmap.Config.ARGB_8888);previewPx=new int[previewDispW*previewDispH];}
            catch(Throwable t){Log.w(TAG,"PREVIEW_PUMP alloc failed: "+t);return;}
            previewT0=SystemClock.elapsedRealtime();previewLastLog=previewT0;
            previewPumpRunning=true;
            wsafepost(previewPump,0);
            Log.i(TAG,"PREVIEW_PUMP start live=1 target_fps=15 source="+w+"x"+h+" step="+previewStep+" sample="+previewSW+"x"+previewSH+" display="+previewDispW+"x"+previewDispH+" rotation="+orientation);
        }
        void stopPreviewPump(){
            previewPumpRunning=false;
            try{ui.removeCallbacks(previewPump);}catch(Throwable ignored){}
        }
        void wsafepost(Runnable r,long delay){
            try{if(delay<=0)ui.post(r);else ui.postDelayed(r,delay);}catch(Throwable ignored){}
        }
        void fillPreviewPixels(byte[] y,int[] px,int srcW,int srcH,int step,int ori){
            final int w=Math.max(1,srcW/step), h=Math.max(1,srcH/step);
            if(ori==90){
                // dest display = h x w; source (x,y) -> dest (h-1-y, x) (clockwise)
                for(int yy=0;yy<h;yy++){
                    final int row=(yy*step)*srcW; final int dstX=h-1-yy;
                    for(int x=0;x<w;x++){int v=y[row+x*step]&255;px[x*h+dstX]=0xff000000|(v<<16)|(v<<8)|v;}
                }
            }else if(ori==270){
                // source (x,y) -> dest (y, w-1-x)
                for(int yy=0;yy<h;yy++){
                    final int row=(yy*step)*srcW;
                    for(int x=0;x<w;x++){int v=y[row+x*step]&255;px[(w-1-x)*h+yy]=0xff000000|(v<<16)|(v<<8)|v;}
                }
            }else if(ori==180){
                for(int yy=0;yy<h;yy++){
                    final int row=(yy*step)*srcW; final int dstRow=(h-1-yy)*w;
                    for(int x=0;x<w;x++){int v=y[row+x*step]&255;px[dstRow+(w-1-x)]=0xff000000|(v<<16)|(v<<8)|v;}
                }
            }else{
                for(int yy=0;yy<h;yy++){
                    final int row=(yy*step)*srcW; final int dstRow=yy*w;
                    for(int x=0;x<w;x++){int v=y[row+x*step]&255;px[dstRow+x]=0xff000000|(v<<16)|(v<<8)|v;}
                }
            }
        }
        final Runnable previewPump=new Runnable(){
            @Override public void run(){
                if(!previewPumpRunning||cancel||!live)return;
                if(active!=Run.this||uiState!=ST_RUNNING){
                    // keep the pump dormant while not actively capturing; stop()/onPause clears it explicitly
                    if(previewPumpRunning&&!cancel)wsafepost(this,66);
                    return;
                }
                try{
                    int seq;
                    synchronized(previewLock){
                        seq=previewSeq;
                        if(seq!=previewSeenSeq&&previewY!=null&&previewPx!=null&&previewBmp!=null){
                            previewSeenSeq=seq;
                            fillPreviewPixels(previewY,previewPx,w,h,previewStep,orientation);
                            try{previewBmp.setPixels(previewPx,0,previewDispW,0,0,previewDispW,previewDispH);}catch(Throwable ignored){}
                            if(!previewAttached){preview.setImageBitmap(previewBmp);previewAttached=true;}
                            preview.setVisibility(View.VISIBLE);
                            preview.invalidate();
                            previewShown++;
                        }else{
                            previewSkipped++;
                        }
                    }
                }catch(Throwable t){
                    if(previewShown==0)Log.w(TAG,"PREVIEW_PUMP frame error: "+t);
                }
                long now=SystemClock.elapsedRealtime();
                if(previewShown>0&&(previewShown%60==0||now-previewLastLog>=2000)){
                    previewLastLog=now;
                    double sec=Math.max(0.001,(now-previewT0)/1000.0);
                    Log.i(TAG,String.format(Locale.US,"PREVIEW_PUMP shown=%d skipped=%d fps=%.1f drops=%d seq=%d source=%dx%d step=%d display=%dx%d",previewShown,previewSkipped,previewShown/sec,drops,previewSeq,w,h,previewStep,previewDispW,previewDispH));
                }
                if(previewPumpRunning&&!cancel)wsafepost(this,66);
            }
        };
        void fail(Exception e){
            Log.e(TAG,"FAIL",e);AppLog.event("STREAM","FAIL "+(live?"live":"replay")+" "+e);
            post(()->{
                stop();
                if(uiState==ST_START)showIdle("采集失败 · "+e.getMessage());
                else label.setText("采集中断 · "+e.getMessage()+"（可保存已采集部分）");
            });
        }
        synchronized void close(){
            try{stopPreviewPump();}catch(Throwable ignored){}
            if(sensors!=null)sensors.unregisterListener(this);
            if(camera!=null)camera.close();
            if(reader!=null)reader.close();
            if(thread!=null)thread.quitSafely();
            if(handle!=0){releaseStream(handle);handle=0;}
            if(engine!=null){Log.i(TAG,"STATS "+engine.slamStatsJson());engine.close();engine=null;}
            summary("STOP");
        }
        void summary(String mode){
            String s=mode+" frames="+frames+" tracked="+tracked+" ready="+ready+" fused="+updates+
                " depth="+depth+" loops="+loops+" imu="+imuCount+" drops="+drops+" grid="+gridCalls+
                " freeMax="+freeMax+" occMax="+obstacleMax+" semantic=0 gyro="+gyroEvents+" accel="+accelEvents+" elapsedMs="+(SystemClock.elapsedRealtime()-begin)+" kfReq="+kfRequested+" kfSkip="+DenseKeyframeCapture.skippedCount();
            s += " kfLimit="+kfLimit()+" weakTexture="+(((flagsUsed&32)!=0)?"on":"off")+" liveFlags="+flagsUsed+" previewPump="+(previewShown>0?previewShown:0);
            s += " capture="+w+"x"+h+" captureReq="+captureReqW+"x"+captureReqH+" hiRes="+(captureHiRes?1:0)+" previewStep="+previewStep;
            Log.i(TAG,s); AppLog.event("STREAM",s);
        }
        void configure(MonoCalibration c,double[] r,double[] t){
            cal=c; calibId=c.calibrationId==null?"":c.calibrationId;
            config[0]=c.fx;config[1]=c.fy;config[2]=c.cx;config[3]=c.cy;
            System.arraycopy(c.dist,0,config,4,Math.min(c.dist.length,5));
            System.arraycopy(r,0,config,9,9);System.arraycopy(t,0,config,18,3);
            config[21]=trusted?1:0;
            boolean boost=live&&weakTextureOn();
            flagsUsed=19|(boost?32:0);
            engine=new MonoSlamEngine(w,h,c,live?0:1,flagsUsed);
            handle=createStream(config);begin=SystemClock.elapsedRealtime();
            if(handle==0)throw new IllegalStateException("融合初始化失败");
            Log.i(TAG,"LIVE_FLAGS v29 live="+(live?1:0)+" weak_texture="+(boost?1:0)+" flags="+flagsUsed+" kfLimit="+kfLimit()+" capture="+w+"x"+h+" hiRes="+(captureHiRes?1:0));
        }
        int kfLimit(){return live?LIVE_KF_MAX:REPLAY_KF_LIMIT;}
        void replay()throws Exception{
            w=752;h=480;trusted=true;quality="数据集外参";
            captureReqW=752;captureReqH=480;captureHiRes=false;captureSupported="replay_fixed_752x480";
            configure(MonoCalibration.forReplay(w,h,458.654,457.296,367.215,248.375,
                new double[]{-.28340811,.07395907,.00019359,.0000176187114},"MH01","cam0"),
                new double[]{.014865542982,-.999880929698,.004140296794,.999557249008,.014967213325,.025715529948,-.025774436697,.003756188358,.999660727178},
                new double[]{-.0216401455,-.0646769868,.00981073059});
            JSONArray list=new JSONObject(asset(PATH+"replay.json")).getJSONArray("frames");
            long epoch=list.getJSONObject(0).getLong("ts_ns");
            double end=(list.getJSONObject(119).getLong("ts_ns")-epoch)*1e-9;
            try(BufferedReader in=new BufferedReader(new InputStreamReader(getAssets().open("v20/imu.csv")))){
                for(String l;(l=in.readLine())!=null;){
                    String[] f=l.split(",");double[] a=new double[7];a[0]=(Long.parseLong(f[0])-epoch)*1e-9;
                    for(int k=1;k<7;k++)a[k]=Double.parseDouble(f[k]);
                    if(a[0]<=end+.00001)input.add(a);
                }
            }
            // Controlled reverse-time test only. Mirrored gyro has opposite angular velocity.
            for(int i=input.size()-1;i>=0;i--){
                double[] a=input.get(i).clone();a[0]=2*end-a[0];
                if(a[0]<=end+.00001)continue;
                for(int k=1;k<4;k++)a[k]*=-1;input.add(a);
            }
            int cursor=0;
            int[] pixBuf=new int[w*h]; byte[] grayBuf=new byte[w*h];
            for(int i=0;i<239 && !cancel;i++){
                int source=i<120?i:238-i;
                JSONObject entry=list.getJSONObject(source);
                double stamp=(entry.getLong("ts_ns")-epoch)*1e-9;
                if(i>=120)stamp=2*end-stamp;
                while(cursor<input.size() && input.get(cursor)[0]<=stamp+.006)queue.add(input.get(cursor++));
                Bitmap b;
                try(InputStream in=getAssets().open(PATH+entry.getString("file"))){b=BitmapFactory.decodeStream(in);}
                b.getPixels(pixBuf,0,w,0,0,w,h);
                for(int k=0;k<grayBuf.length;k++)grayBuf[k]=(byte)pixBuf[k];
                boolean wantPreview=(i<2||(i+1)%6==0||i==119||i==238);
                process(grayBuf,stamp,wantPreview?b:null,source,null,null);
                if(!wantPreview)b.recycle();
                if(i==119)summary("FORWARD");
            }
            if(!cancel){
                summary("RETURN");
                onlineLoopBeforeSave();
                // if online loop did not start (pref off / too few keyframes), enter the save-ready state
                post(()->{if(uiState==ST_RUNNING)showDone(false,0,null);});
            }
        }

        /**
         * v25.1: after replay ends, BEFORE save — snapshot the current trajectory + staged
         * keyframe records, run MapLoopPost on the snapshot, and if loops are accepted apply the
         * corrected poses to the in-memory Run.traj and DenseKeyframeCapture records. The later
         * save+dense uses these corrected poses; save-time AutoLoop is skipped. NOT real-time /
         * engine-internal loop closure: live VIO, BA and sparse map_points are not modified.
         */
        void onlineLoopBeforeSave(){
            if(!AutoLoop.isEnabled(StreamActivity.this)){Log.i(TAG,"ONLINE_LOOP skip reason=pref_disabled");return;}
            if(traj.isEmpty()||DenseKeyframeCapture.writtenCount()<2){Log.i(TAG,"ONLINE_LOOP skip reason=too_few_frames traj="+traj.size()+" written="+DenseKeyframeCapture.writtenCount());return;}
            onlineLoopBusy=true; onlineLoopApplied=false; onlineLoopResult=null;
            // use runOnUiThread (not Run.post) so a completed optimization still updates the
            // save-ready state if the activity was briefly paused during the snapshot (~1-2s).
            runOnUiThread(()->showDonePreparing("正在自动优化轨迹…（保存前）"));
            try{
                JSONArray frames=DenseKeyframeCapture.snapshotFramesForLoop(12000);
                if(frames.length()<2){Log.i(TAG,"ONLINE_LOOP skip reason=no_staged_keyframes");return;}
                JSONObject map=buildStreamMap(this);
                LoopOnline.Result res=LoopOnline.runSnapshot(getApplicationContext(),map,frames,"replay_"+System.currentTimeMillis());
                if(res.applied&&res.correctedMap!=null&&res.correctedDense!=null){
                    JSONArray ctr=res.correctedMap.optJSONArray("trajectory");
                    java.util.HashMap<Integer,JSONObject> byFrame=new java.util.HashMap<>();
                    if(ctr!=null)for(int i=0;i<ctr.length();i++){JSONObject o=ctr.optJSONObject(i);if(o!=null)byFrame.put(o.optInt("frame",-1),o);}
                    int trajUpd=0;
                    for(PoseRow p:traj){
                        JSONObject o=byFrame.get(p.frame); if(o==null)continue;
                        JSONArray rr=o.optJSONArray("Rwc"),tt=o.optJSONArray("twc");
                        if(rr==null||tt==null||rr.length()!=9||tt.length()!=3)continue;
                        for(int k=0;k<9;k++)p.rwc[k]=(float)rr.optDouble(k,p.rwc[k]);
                        for(int k=0;k<3;k++)p.twc[k]=(float)tt.optDouble(k,p.twc[k]);
                        trajUpd++;
                    }
                    int kfUpd=DenseKeyframeCapture.applyPoseCorrectionsFromDense(res.correctedDense);
                    if(trajUpd>0){
                        onlineLoopApplied=true; onlineLoopResult=res;
                        Log.i(TAG,"ONLINE_LOOP_APPLIED stage=replay_end_before_save loops="+(res.outcome==null?0:res.outcome.loops)+" traj_updated="+trajUpd+" kf_records_updated="+kfUpd+" cost="+(res.outcome==null?0:res.outcome.costBefore)+"->"+(res.outcome==null?0:res.outcome.costAfter));
                        AppLog.event("ONLINE_LOOP","applied_before_save loops="+(res.outcome==null?0:res.outcome.loops)+" traj_updated="+trajUpd+" kf_records_updated="+kfUpd+" ms="+(res.outcome==null?0:res.outcome.runtimeMs));
                        summary("ONLINE_LOOP");
                    }else{Log.w(TAG,"ONLINE_LOOP applied but no trajectory frame matched; revert");}
                }else{
                    Log.i(TAG,"ONLINE_LOOP no_apply reason="+res.reason);
                }
            }catch(Throwable t){
                Log.e(TAG,"ONLINE_LOOP exception",t); AppLog.event("ONLINE_LOOP","exception "+t);
            }finally{
                onlineLoopBusy=false;
                runOnUiThread(()->{
                    if(onlineLoopApplied&&onlineLoopResult!=null&&onlineLoopResult.outcome!=null){
                        showDone(true,onlineLoopResult.outcome.loops,null);
                    }else{
                        showDone(false,0,null);
                    }
                });
            }
        }
        @android.annotation.SuppressLint("MissingPermission")
        void open()throws Exception{
            CameraManager cm=getSystemService(CameraManager.class);
            String id=null;
            for(String key:cm.getCameraIdList()){
                CameraCharacteristics cc=cm.getCameraCharacteristics(key);
                if(Integer.valueOf(CameraCharacteristics.LENS_FACING_BACK).equals(cc.get(CameraCharacteristics.LENS_FACING))){id=key;break;}
            }
            if(id==null)throw new IOException("未找到后置相机");
            CameraCharacteristics cc=cm.getCameraCharacteristics(id);
            orientation=cc.get(CameraCharacteristics.SENSOR_ORIENTATION);
            // v29: live 4:3 high-resolution selection (default ON: highest 4:3 ≤1280×960; fallback logged).
            final boolean wantHi=captureHiResOn();
            captureHiRes=wantHi; captureReqW=wantHi?1280:640; captureReqH=wantHi?960:480;
            android.util.Size[] yuvSizes=cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP).getOutputSizes(ImageFormat.YUV_420_888);
            android.util.Size size=null;
            StringBuilder sup=new StringBuilder();
            if(yuvSizes!=null){
                for(android.util.Size z:yuvSizes){
                    if(z==null)continue;
                    if(sup.length()>0)sup.append(",");
                    if(sup.length()<220)sup.append(z.getWidth()).append("x").append(z.getHeight());
                }
                if(wantHi){
                    // v29.1: do NOT put 640×480 in the preferred list, otherwise devices that only expose
                    // 1024×768 / 1856×1392 (e.g. the API35 AVD) fall back to 640×480 even though a valid
                    // larger 4:3 YUV size is available. After the two ideal sizes, take the largest 4:3 ≤1280×960.
                    int[][] pref=new int[][]{{1280,960},{960,720}};
                    for(int[] pq:pref){
                        for(android.util.Size z:yuvSizes)if(z!=null&&z.getWidth()==pq[0]&&z.getHeight()==pq[1]){size=z;break;}
                        if(size!=null)break;
                    }
                    if(size==null){ // any other 4:3 ≤1280×960: choose largest area
                        int bestArea=0;
                        for(android.util.Size z:yuvSizes){
                            if(z==null)continue; int zw=z.getWidth(),zh=z.getHeight();
                            if(zw<320||zw>1280||zh>960||zw*3!=zh*4)continue;
                            int area=zw*zh; if(area>bestArea){bestArea=area;size=z;}
                        }
                    }
                }
                if(size==null){ // OFF, or no 4:3 high-res supported -> old closest-to-640×480 4:3 path
                    for(android.util.Size z:yuvSizes){
                        if(z==null)continue;
                        if(z.getWidth()<320||z.getWidth()>1280||z.getHeight()*4!=z.getWidth()*3)continue;
                        if(size==null||Math.abs(z.getWidth()-640)<Math.abs(size.getWidth()-640))size=z;
                    }
                }
                if(size==null){ // final fallback: any YUV size, closest to 640×480
                    long best=Long.MAX_VALUE;
                    for(android.util.Size z:yuvSizes){
                        if(z==null||z.getWidth()<320)continue;
                        long d=Math.abs(z.getWidth()-640)*10L+Math.abs(z.getHeight()-480);
                        if(d<best){best=d;size=z;}
                    }
                }
            }
            if(size==null)throw new IOException("无可用 YUV 尺寸");
            w=size.getWidth();h=size.getHeight(); yBuf=new byte[w*h];
            captureSupported=sup.toString();
            Log.i(TAG,"LIVE_RES chosen="+w+"x"+h+" requested="+captureReqW+"x"+captureReqH+" hi_res="+(wantHi?1:0)+" supported="+captureSupported);
            AppLog.event("STREAM","LIVE_RES chosen="+w+"x"+h+" requested="+captureReqW+"x"+captureReqH+" hi_res="+(wantHi?1:0)+" supported="+captureSupported);
            startPreviewPump();
            boolean clock=Integer.valueOf(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME).equals(cc.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE));
            CalibrationProfileStore.Profile p=new CalibrationProfileStore(StreamActivity.this).evaluate(id).profile;
            boolean mi="sirius".equalsIgnoreCase(Build.DEVICE)&&"0".equals(id);
            double[] r={0,-1,0,-1,0,0,0,0,-1},t=new double[3];
            MonoCalibration cal=mi?MonoCalibration.forMi8se(StreamActivity.this,w,h):MonoCalibration.forEmulator(null,w,h);
            if(mi){
                JSONArray a=new JSONObject(asset("mono/calibration_profile_mi8se_cam0.json")).getJSONObject("extrinsics").getJSONArray("R");
                for(int i=0;i<9;i++)r[i]=a.getJSONArray(i/3).getDouble(i%3);
            }
            boolean matched=p!=null && id.equals(p.cameraId) && p.verified && p.validK() && p.validD()
                    && p.imageSize!=null && p.imageSize.length==2 && p.imageSize[0]>0 && p.imageSize[1]>0
                    && p.imageSize[0]*h==p.imageSize[1]*w;
            if(matched && p.D.length<=5)cal=MonoCalibration.streamProfile(p,w,h);
            // v24: a ChArUco profile may calibrate K/D + camera-IMU rotation R + time offset td
            // while translation t_bc is still unknown (marked translation_estimated=false).
            // Such a profile is applied as the tight-coupling *basis* (K/D/R/td), but trusted
            // stays false so routes/nav cannot treat it as a fully calibrated metric VIO.
            JSONObject exRaw=p==null?null:p.raw.optJSONObject("extrinsics");
            boolean translationEstimated=exRaw==null||exRaw.optBoolean("translation_estimated",true);
            boolean extOk=matched && p.D.length<=5 && p.validExtrinsics() && p.hasTimeshift && Math.abs(p.timeshiftS)<.1
                    && p.raw.optJSONObject("extrinsics")!=null
                    && "p_imu = R * p_cam + t".equals(p.raw.getJSONObject("extrinsics").optString("convention"));
            boolean full=extOk && translationEstimated;
            if(extOk){
                for(int i=0;i<9;i++)r[i]=p.R[i/3][i%3];
                shift=p.timeshiftS;
                if(translationEstimated)t=p.t.clone(); else t=new double[3];
            }
            sensors=getSystemService(SensorManager.class);
            thread=new HandlerThread("v21-sensors");thread.start(); Handler callbacks=new Handler(thread.getLooper());
            boolean pair=true;
            for(int type:new int[]{Sensor.TYPE_ACCELEROMETER,Sensor.TYPE_GYROSCOPE}){
                Sensor s=sensors.getDefaultSensor(type);
                if(s==null||!sensors.registerListener(this,s,5000,callbacks))pair=false;
            }
            trusted=full&&pair&&clock;
            quality=!pair?"缺 IMU":!clock?"时基未知":!extOk?"R/时差未验证":!translationEstimated?"ChArUco R/td·tbc未标定·试算":!full?"R/t/时差未验证":"已导入完整档案";
            configure(cal,r,t);
            Log.i(TAG,"LIVE v24 size="+w+"x"+h+" realtimeClock="+clock+" pair="+pair+" full="+full+" extOk="+extOk+" tbcEstimated="+translationEstimated+" profile="+(p==null?"none":p.fileName)+" td="+shift+" semantic=off");
            AppLog.event("STREAM","camera open size="+w+"x"+h+" pair="+pair+" full="+full+" extOk="+extOk+" tbcEstimated="+translationEstimated+" profile="+(p==null?"none":p.fileName)+" td="+shift+" semantic=off");
            reader=ImageReader.newInstance(w,h,ImageFormat.YUV_420_888,4);
            reader.setOnImageAvailableListener(src->{
                if(cancel)return;
                try(Image im=src.acquireLatestImage()){
                    if(im==null)return;
                    Image.Plane yp=im.getPlanes()[0];
                    int start=yp.getBuffer().position(),rs=yp.getRowStride(),ps=yp.getPixelStride(),cols=w,rows=h;
                    final java.nio.ByteBuffer ypb=yp.getBuffer();
                    // v28: publish latest Y to the preview buffer FIRST, even when the SLAM worker is busy
                    // and this frame will be dropped (decouples 15fps preview from SLAM throughput).
                    synchronized(previewLock){
                        if(previewY==null||previewY.length<cols*rows)previewY=new byte[cols*rows];
                        for(int yy=0;yy<rows;yy++){
                            int base=start+yy*rs;
                            for(int x=0;x<cols;x++)previewY[yy*cols+x]=ypb.get(base+x*ps);
                        }
                        previewSeq++;
                    }
                    if(!busy.compareAndSet(false,true)){drops++;return;}
                    byte[] y=yBuf;
                    for(int yy=0;yy<rows;yy++){
                        int base=start+yy*rs;
                        for(int x=0;x<cols;x++)y[yy*cols+x]=ypb.get(base+x*ps);
                    }
                    // v24: also copy U/V planes (I420) so live keyframes can be saved as TRUE RGB
                    // instead of grayscale (dense RGB / 3DGS / semantic need colour). Planes are
                    // copied only; JPEG encode happens on the capture IO thread at keyframe cadence.
                    byte[] u4=null,v4=null;
                    try{
                        Image.Plane up=im.getPlanes()[1], vp=im.getPlanes()[2];
                        u4=new byte[(w/2)*(h/2)]; v4=new byte[u4.length];
                        int uRow=up.getRowStride(), uPix=up.getPixelStride();
                        int vRow=vp.getRowStride(), vPix=vp.getPixelStride();
                        for(int yy=0;yy<h/2;yy++){
                            int ub=up.getBuffer().position()+yy*uRow;
                            int vb=vp.getBuffer().position()+yy*vRow;
                            for(int x=0;x<w/2;x++){u4[yy*(w/2)+x]=up.getBuffer().get(ub+x*uPix);v4[yy*(w/2)+x]=vp.getBuffer().get(vb+x*vPix);}
                        }
                    }catch(Throwable te){u4=null;v4=null;}
                    final byte[] fu=u4,fv=v4;
                    long stamp=im.getTimestamp();
                    worker.execute(()->{
                        try{
                            if(cancel)return;
                            double target=stamp*1e-9+shift;
                            long until=SystemClock.elapsedRealtime()+28;
                            while(!cancel && lastGyro<target+.002 && SystemClock.elapsedRealtime()<until)SystemClock.sleep(2);
                            // v21: no semantic, no per-frame int[]/RGB/ARGB bitmap; preview+grid built only on due frames inside process().
                            process(y,target,null,0,fu,fv);
                        }catch(Exception e){fail(e);}finally{busy.set(false);}
                    });
                }catch(Exception e){if(!cancel)fail(e);}
            },callbacks);
            if(cancel)return;
            cm.openCamera(id,new CameraDevice.StateCallback(){
                public void onOpened(CameraDevice c){
                    synchronized(Run.this){if(cancel){c.close();return;}camera=c;}
                    try{
                        Surface surface=reader.getSurface();
                        CaptureRequest.Builder builder=c.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                        builder.addTarget(surface);
                        c.createCaptureSession(Collections.singletonList(surface),new CameraCaptureSession.StateCallback(){
                            public void onConfigured(CameraCaptureSession session){
                                if(cancel){session.close();return;}
                                try{session.setRepeatingRequest(builder.build(),null,callbacks);}
                                catch(Exception e){fail(e);}
                            }
                            public void onConfigureFailed(CameraCaptureSession s){fail(new IOException("相机配置失败"));}
                        },callbacks);
                    }catch(Exception e){fail(e);}
                }
                public void onDisconnected(CameraDevice c){c.close();fail(new IOException("相机断开"));}
                public void onError(CameraDevice c,int code){c.close();fail(new IOException("相机错误 "+code));}
            },callbacks);
        }
        Bitmap grayBitmap(byte[] g,int w,int h){
            int[] px=new int[w*h];for(int i=0;i<px.length;i++){int v=g[i]&255;px[i]=0xff000000|(v<<16)|(v<<8)|v;}
            Bitmap raw=Bitmap.createBitmap(px,w,h,Bitmap.Config.ARGB_8888);
            if(orientation==0)return raw;
            Matrix m=new Matrix();m.postRotate(orientation);
            Bitmap rot=Bitmap.createBitmap(raw,0,0,w,h,m,true); raw.recycle(); return rot;
        }
        public void onAccuracyChanged(Sensor s,int acc){}
        public void onSensorChanged(SensorEvent e){
            if(cancel)return;
            if(e.sensor.getType()==Sensor.TYPE_ACCELEROMETER){accelEvents++;ax=e.values[0];ay=e.values[1];az=e.values[2];accelTime=e.timestamp;}
            else if(Math.abs(e.timestamp-accelTime)<25000000L){
                synchronized(queue){
                    gyroEvents++;queue.add(new double[]{e.timestamp*1e-9,e.values[0],e.values[1],e.values[2],ax,ay,az});
                    while(queue.size()>2600)queue.remove();
                    lastGyro=e.timestamp*1e-9;
                }
            }
        }
        void process(byte[] gray,double time,Bitmap previewBitmap,int replayIndex,byte[] uPlane,byte[] vPlane)throws Exception{
            MonoSlamEngine.Frame f=engine.process(gray,Math.round(time*1e9));
            frames++;
            if(f.segmentId!=segment){
                if(segment!=-1){releaseStream(handle);handle=createStream(config);}
                segment=f.segmentId;
            }
            double[] a=null; String status="等待视觉初始化";
            if(f.poseValid&&f.state==MonoSlamEngine.STATE_TRACKING){
                tracked++;
                PoseRow row=new PoseRow();row.frame=frames;row.tsNs=Math.round(time*1e9);row.utcMs=System.currentTimeMillis();row.rwc=f.Rwc;row.twc=f.twc;traj.add(row);
                // v21: accumulate REAL sparse VO landmarks for the saved map (on-device dense aligns MiDaS depth to these map points).
                if(f.map3d!=null){ int n3=Math.min(f.n3d,f.map3d.length/6); for(int i=0;i<n3;i++){ float[] m=f.map3d; int pid=(int)m[i*6+3]; mapPts.put(pid,new float[]{m[i*6],m[i*6+1],m[i*6+2],pid,m[i*6+4],m[i*6+5]}); } }
                // v21: capture REAL keyframes only on tracked+poseValid frames (replay: asset source JPEG; live: gray JPEG fallback on capture IO).
                int stride=live?DenseKeyframeCapture.STRIDE_LIVE:DenseKeyframeCapture.STRIDE_REPLAY;
                // v29 live adaptive keyframes: first tracked frame immediately; then >=1 new tracked
                // frame AND (>=0.10s since last KF OR frame multiple of stride); >=0.35s forces a KF if tracking
                // advanced; hard cap 150. Replay keeps forward-only stride-3 capture (38–40 KFs).
                boolean kfDue;
                if(live){
                    boolean capOk=kfRequested<LIVE_KF_MAX;
                    boolean first=(lastKfTracked<0);
                    double kfDt=time-lastKfTime;
                    boolean due=first||(capOk&&tracked-lastKfTracked>=1&&(kfDt>=0.10||frames%stride==0))
                            ||(capOk&&kfDt>=0.35&&tracked>lastKfTracked);
                    kfDue=capOk&&due;
                    if(!capOk&&!kfLimitLogged){kfLimitLogged=true;Log.i(TAG,"KF_LIMIT live kfLimit="+LIVE_KF_MAX+" kfRequested="+kfRequested+" tracked="+tracked);}
                }else{
                    kfDue=(frames<=120&&(frames-1)%stride==0);
                }
                if(kfDue){
                    kfRequested++;
                    if(live){lastKfTime=time;lastKfTracked=tracked;}
                    if(live){
                        byte[] i420=null;
                        if(uPlane!=null&&vPlane!=null&&uPlane.length==w*h/4&&vPlane.length==w*h/4){
                            i420=new byte[w*h*3/2];
                            System.arraycopy(gray,0,i420,0,w*h);
                            System.arraycopy(uPlane,0,i420,w*h,w*h/4);
                            System.arraycopy(vPlane,0,i420,w*h+w*h/4,w*h/4);
                        }
                        DenseKeyframeCapture.capture(StreamActivity.this,false,frames,Math.round(time*1e9),f.Rwc,f.twc,gray,i420,w,h,cal.fx,cal.fy,cal.cx,cal.cy,cal.dist,calibId,null);
                    }
                    else DenseKeyframeCapture.capture(StreamActivity.this,true,replayIndex,Math.round(time*1e9),f.Rwc,f.twc,null,null,w,h,cal.fx,cal.fy,cal.cx,cal.cy,cal.dist,calibId,null);
                }
                double[] batch;
                synchronized(queue){
                    batch=new double[queue.size()*7];int off=0;
                    while(!queue.isEmpty()){System.arraycopy(queue.remove(),0,batch,off,7);off+=7;}
                }
                imuCount+=batch.length/7;
                a=updateStream(handle,time,batch,f.Rwc,f.twc,gray,w,f.feedbackInliers);
                if(a==null)throw new IOException("融合计算失败");
                if(f.feedbackInliers>0)loops++;
                if(a[0]>0)ready++;
                updates=(int)a[2];depth=(int)a[11];
                freeMax=Math.max(freeMax,(int)a[21]);obstacleMax=Math.max(obstacleMax,(int)a[22]);
                status=a[0]>0?(trusted?"视觉惯性融合":"试算 · 不可导航"):"尺度 / 时间同步待定";
                // v21: F log throttled to every 5th frame (plus feedback frames); same parseable format as v20.
                if(frames%5==0 || f.feedbackInliers>0)
                    Log.i(TAG,String.format(Locale.US,"F %d %.9f %d %d %d %.8f %.7f %.7f %.7f %.5f %.5f %.5f %d %d %d %d %d %d %.3f %.4f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f",
                        frames,time,segment,(int)a[0],(int)a[2],a[1],a[4],a[5],a[6],a[7],a[8],a[9],f.feedbackInliers,(int)a[11],(int)a[19],(int)a[21],(int)a[22],(int)a[3],a[14],a[15],a[16],a[17],a[18],a[24],a[25],(double)f.twc[0],(double)f.twc[1],(double)f.twc[2]));
            }
            if(live && frames%30==0)summary("CAMERA");
            // v21: all grid/path/UI work at <=4Hz only (6-frame cadence; plus first frames, turns, feedback, final frames).
            boolean due=(frames<=2)||(frames%6==0)||(frames==120)||(frames==239)||(f.feedbackInliers>0);
            if(!due)return;
            if(gridBuf==null)gridBuf=new int[66*66]; if(colorBuf==null)colorBuf=new int[4096];
            Arrays.fill(gridBuf,2);
            String reason="无可用地图";
            if(a!=null){
                for(int i=0;i<4096;i++){
                    int st=(int)a[32+i];
                    colorBuf[i]=st==2?0xffe76b5c:st==1?0xff27bd99:0xff152b39;
                    if(st==1)gridBuf[(i/64+1)*66+i%64+1]=1;
                }
                OnDeviceEsdfPlanner.Result path=OnDeviceEsdfPlanner.plan(66,66,gridBuf,.1,.30+.1*Math.sqrt(2),33,46,33,31,false,false);
                gridCalls++;
                boolean qc=trusted&&a[18]>.005&&a[17]>=0&&a[17]<.025&&a[15]<2&&Math.abs(a[14])<=4&&a[16]<.08&&a[26]>1e-5&&a[10]<.12;
                if(!qc)reason="联合标定 / 运动质量不足";
                else if(a[23]<3)reason="地面支持不足";
                else if(!path.reached)reason=path.status;
                else reason="仅预览 "+String.format(Locale.US,"%.2f m",path.lengthM);
                if(frames%12==0)Log.i(TAG,"PLAN "+frames+" "+path.status+" qc="+qc+" result="+reason);
            }
            // v28: live preview is produced by the independent 15fps previewPump; process() no longer
            // builds Bitmaps for live. Replay keeps its due-frame Bitmap preview (previewBitmap).
            Bitmap pv=previewBitmap;
            long elapsedMs=SystemClock.elapsedRealtime()-begin;
            String stage=live?"实时相机":(frames>120?"人工折返重访":"EuRoC 回放");
            String report=String.format(Locale.US,"阶段：%s\n跟踪 %d · 融合 %d · 深度 %d · 回环 %d · 丢帧 %d\nIMU %d · 关键帧 %d/%d · 用时 %.1fs · 质量：%s\n弱纹理增强：%s · flags=%d · 预览：%s",
                    stage,tracked,updates,depth,loops,drops,gyroEvents,kfRequested,kfLimit(),elapsedMs/1000.0,quality,
                    (live?(weakTextureOn()?"开":"关"):"不适用(回放)"),flagsUsed,(live?"独立 pump 目标15fps（灰度）":"回放 due 帧"));
            String verdict="路径判定："+reason;
            // v26: main screen only shows a user-level line; stats/plan verdict live in 技术详情.
            final String line=live?("正在实时采集… 已采集 "+frames+" 帧 · 关键帧 "+kfRequested+"/"+LIVE_KF_MAX)
                    :("正在回放… 已采集 "+frames+" 帧"+(frames>120?"（重访校验）":"")+" · 关键帧 "+kfRequested+"/"+REPLAY_KF_LIMIT);
            final Bitmap fpv=pv;
            post(()->{
                if(uiState==ST_RUNNING)label.setText(line);
                stats.setText(report);plan.setText(verdict);
                if(fpv!=null){preview.setImageBitmap(fpv);preview.setVisibility(View.VISIBLE);}
            });
        }
    }
}
