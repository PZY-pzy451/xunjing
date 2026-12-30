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
    Button saveBtn;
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
        text(root,"实时 VIO",20,0xffeff8f9);
        label=text(root,"选择输入源：实时相机或双传感回放",12,0xff58e5c7); label.setSingleLine(true);
        LinearLayout row=new LinearLayout(this);root.addView(row);
        button(row,"实时相机",v->start(true));button(row,"双传感回放",v->start(false));button(row,"停止",v->stop());
        preview=new ImageView(this);preview.setBackgroundColor(0xff102735);preview.setScaleType(ImageView.ScaleType.FIT_CENTER);
        root.addView(preview,new LinearLayout.LayoutParams(-1,dp(210)));
        stats=text(root,"等待图像、加速度计和陀螺仪",12,0xffdfeaf2);
        stats.setSingleLine(true);stats.setEllipsize(TextUtils.TruncateAt.END);
        plan=text(root,"路径判定：无有效路径",13,0xffffc778);
        plan.setSingleLine(true);plan.setEllipsize(TextUtils.TruncateAt.END);
        LinearLayout last=new LinearLayout(this);root.addView(last);
        saveBtn=MonoUi.small(this,"保存 + 稠密");saveBtn.setOnClickListener(v->saveDense());
        LinearLayout.LayoutParams sp=new LinearLayout.LayoutParams(0,dp(46),1);sp.setMargins(3,3,3,3);last.addView(saveBtn,sp);
        button(last,"日志",v->{AppLog.event("STREAM","open logs");try{startActivity(new Intent(this,LogDiagActivity.class));}catch(Throwable t){toast("日志页不可用："+t);}});
        button(last,"返回",v->finish());
        // v25-B: save-time automatic loop closure + apply (default ON; can be turned off here).
        Button autoLoopBtn=MonoUi.small(this,"保存时自动回环："+(AutoLoop.isEnabled(this)?"开":"关"));
        autoLoopBtn.setOnClickListener(v->{boolean on=!AutoLoop.isEnabled(StreamActivity.this);AutoLoop.setEnabled(StreamActivity.this,on);autoLoopBtn.setText("保存时自动回环："+(on?"开":"关"));toast(on?"保存后自动检测回环并应用（非实时在线）":"已关闭保存时自动回环；手动回环按钮仍可用");});
        LinearLayout.LayoutParams alp=new LinearLayout.LayoutParams(-1,dp(40));alp.setMargins(3,dp(3),3,dp(2));root.addView(autoLoopBtn,alp);
        TextView foot=text(root,"仅离线 DEMO/研究模式，不驱动设备；静态场景不保证跟踪。",10,0xff8fa9b6);foot.setSingleLine(true);
    }
    void start(boolean live){
        if(live && checkSelfPermission(android.Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED){
            requestPermissions(new String[]{android.Manifest.permission.CAMERA},20);return;
        }
        stop();Run run=new Run(live);active=run;lastRun=run;
        DenseKeyframeCapture.begin(getApplicationContext(), live?"live":"replay");
        AppLog.event("STREAM", "start "+(live?"live":"replay")+" semantic=off kfBegin=true");
        stats.setText("正在准备数据…");plan.setText("路径判定：等待…");
        label.setText(live?"实时相机 · 准备中":"双传感回放 EuRoC · 准备中");
        worker.execute(()->{try{if(live)run.open();else run.replay();}catch(Exception e){run.fail(e);}});
    }
    @Override public void onRequestPermissionsResult(int c,String[] p,int[] grant){
        super.onRequestPermissionsResult(c,p,grant);
        if(c==20 && grant.length>0 && grant[0]==0)start(true);else label.setText("未获相机权限，可使用回放");
    }
    void stop(){
        Run a=active;active=null;
        if(a!=null){a.cancel=true;try{worker.execute(a::close);}catch(Throwable ignored){}}
        label.setText("已停止");plan.setText("路径判定：无有效路径");preview.setImageDrawable(null);
        AppLog.event("STREAM","stop requested active="+(a!=null));
    }
    @Override protected void onPause(){stop();super.onPause();}
    @Override protected void onDestroy(){AppLog.event("STREAM","destroy");worker.shutdown();io.shutdown();super.onDestroy();}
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
        if(r.onlineLoopBusy){toast("在线回环检测中，请稍候…");return;}
        saveBtn.setEnabled(false); stats.setText("正在保存地图并收尾关键帧…（随后保存时自动回环）");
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
                    runOnUiThread(()->{saveBtn.setEnabled(true);stats.setText("已保存 · 关键帧不足（"+kfSaved+"）");toast("已保存地图，但关键帧不足（"+kfSaved+" < 2），无法生成稠密；请重新回放并保持跟踪");});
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
                final String loopTag=lo==null?"":(lo.applied?" · 自动回环已应用("+lo.loops+")":(lo.rollback?" · 回环失败已回滚":(lo.skipped?"":(("no_accepted_loops".equals(lo.reason)||"not_optimized".equals(lo.reason))?" · 无可用回环(原图不变)":""))));
                if(!OnDeviceDense.isAvailable()){
                    AppLog.event("STREAM","save_dense native_unavailable "+OnDeviceDense.loadErrorText());
                    runOnUiThread(()->{saveBtn.setEnabled(true);stats.setText("已保存"+loopTag+" · 本机稠密库不可用");toast("已保存地图"+loopTag+"；本机稠密库不可用，无法生成");});
                    return;
                }
                AppLog.event("ONDEVICE","auto trigger after Stream save map="+id+" keyframes="+kfSaved+" skipped="+skipped);
                runOnUiThread(()->{
                    stats.setText("已保存"+loopTag+" · 关键帧 "+kfSaved+" · 启动本机稠密…");toast("已保存地图"+loopTag+"并启动本机稠密（关键帧 "+kfSaved+"）");
                    try{startActivity(new Intent(StreamActivity.this,OnDeviceDenseActivity.class).putExtra(OnDeviceDenseActivity.EXTRA_MAP_ID,id).putExtra(OnDeviceDenseActivity.EXTRA_AUTO,true));}
                    catch(Throwable t){saveBtn.setEnabled(true);toast("稠密启动失败："+t);AppLog.event("ONDEVICE","auto start failed after Stream save map="+id+" err="+t);}
                });
            }catch(Throwable t){
                Log.e(TAG,"STREAM_SAVE_DENSE_FAIL",t);AppLog.event("STREAM","save_dense failed "+t);
                runOnUiThread(()->{saveBtn.setEnabled(true);stats.setText("保存失败："+t.getMessage());toast("保存失败："+t.getMessage());});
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
        void fail(Exception e){
            Log.e(TAG,"FAIL",e);AppLog.event("STREAM","FAIL "+(live?"live":"replay")+" "+e);
            post(()->{stop();label.setText("已停止 · "+e.getMessage());});
        }
        synchronized void close(){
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
            Log.i(TAG,s); AppLog.event("STREAM",s);
        }
        void configure(MonoCalibration c,double[] r,double[] t){
            cal=c; calibId=c.calibrationId==null?"":c.calibrationId;
            config[0]=c.fx;config[1]=c.fy;config[2]=c.cx;config[3]=c.cy;
            System.arraycopy(c.dist,0,config,4,Math.min(c.dist.length,5));
            System.arraycopy(r,0,config,9,9);System.arraycopy(t,0,config,18,3);
            config[21]=trusted?1:0;
            engine=new MonoSlamEngine(w,h,c,live?0:1,19);
            handle=createStream(config);begin=SystemClock.elapsedRealtime();
            if(handle==0)throw new IllegalStateException("融合初始化失败");
        }
        void replay()throws Exception{
            w=752;h=480;trusted=true;quality="数据集外参";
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
                if(!onlineLoopApplied)post(()->label.setText("回放完成 · 末段为人工折返"));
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
            post(()->{label.setText("回放完成 · 在线回环检测中…（保存前）");saveBtn.setEnabled(false);});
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
                post(()->{
                    saveBtn.setEnabled(true);
                    if(onlineLoopApplied&&onlineLoopResult!=null&&onlineLoopResult.outcome!=null){
                        label.setText("回放完成 · 在线回环已应用("+onlineLoopResult.outcome.loops+" loops)；可保存+稠密");
                    }else if(onlineLoopResult==null||!onlineLoopApplied){label.setText("回放完成 · 末段为人工折返");}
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
            android.util.Size size=null;
            for(android.util.Size z:cc.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP).getOutputSizes(ImageFormat.YUV_420_888)){
                if(z.getWidth()<320||z.getWidth()>1280||z.getHeight()*4!=z.getWidth()*3)continue;
                if(size==null||Math.abs(z.getWidth()-640)<Math.abs(size.getWidth()-640))size=z;
            }
            if(size==null)throw new IOException("无可用 4:3 YUV 尺寸");
            w=size.getWidth();h=size.getHeight(); yBuf=new byte[w*h];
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
                    if(!busy.compareAndSet(false,true)){drops++;return;}
                    Image.Plane yp=im.getPlanes()[0];
                    int start=yp.getBuffer().position(),rs=yp.getRowStride(),ps=yp.getPixelStride(),cols=w,rows=h;
                    byte[] y=yBuf;
                    for(int yy=0;yy<rows;yy++){
                        int base=start+yy*rs;
                        for(int x=0;x<cols;x++)y[yy*cols+x]=yp.getBuffer().get(base+x*ps);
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
                // v21: replay captures REAL source keyframes of the FORWARD segment only (0,3,…117 -> 40 real EuRoC JPEGs; no duplicate images from the artificial reverse segment).
                boolean kfDue = live ? (frames%stride==0) : (frames<=120 && (frames-1)%stride==0);
                if(kfDue){
                    kfRequested++;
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
            Bitmap pv=previewBitmap;
            if(live && pv==null)pv=grayBitmap(gray,w,h); // live preview built only on due frames (<=4Hz)
            String report=String.format(Locale.US,"跟踪 %d · 融合 %d · 深度 %d · 回环 %d · 丢帧 %d",tracked,updates,depth,loops,drops);
            String verdict="路径判定："+reason;
            String top=live?"实时相机 · 跳过 "+drops:(frames>120?"人工折返 · 仅检验重访":"EuRoC 回放");
            final Bitmap fpv=pv;
            post(()->{label.setText(top);stats.setText(report);plan.setText(verdict);if(fpv!=null)preview.setImageBitmap(fpv);});
        }
    }
}
