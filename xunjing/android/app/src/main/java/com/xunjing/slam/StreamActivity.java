package com.xunjing.slam;

import android.app.Activity;
import android.os.*;
import android.hardware.*;
import android.hardware.camera2.*;
import android.media.*;
import android.util.Log;
import android.graphics.*;
import android.view.*;
import android.widget.*;
import android.content.pm.PackageManager;
import org.json.*;
import java.io.*;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicBoolean;

/** All native state belongs to one worker. Camera and IMU callbacks never wait for inference. */
public final class StreamActivity extends Activity {
    static {System.loadLibrary("mono_slam");}
    static native long createStream(double[] config);
    static native double[] updateStream(long handle,double t,double[] imu,float[] r,float[] p,byte[] gray,int w,int feedback);
    static native void releaseStream(long h);
    static final String TAG="XJ20",PATH="mono/replay_euroc_mh01/";
    final Handler ui=new Handler(Looper.getMainLooper());
    final ExecutorService worker=Executors.newSingleThreadExecutor();
    TextView label,stats,plan,sem;
    ImageView preview,map;
    Run active;
    float density;
    int dp(int v){return Math.round(v*density);}
    TextView text(LinearLayout host,String s,int size,int color){
        TextView v=new TextView(this);v.setText(s);v.setTextColor(color);v.setTextSize(size);
        v.setPadding(0,dp(5),0,dp(5));host.addView(v);return v;
    }
    void button(LinearLayout row,String s,View.OnClickListener l){
        Button b=MonoUi.small(this,s); b.setOnClickListener(l);
        LinearLayout.LayoutParams lp=new LinearLayout.LayoutParams(0,dp(46),1);lp.setMargins(3,3,3,3);row.addView(b,lp);
    }
    @Override protected void onCreate(Bundle state){
        super.onCreate(state);density=getResources().getDisplayMetrics().density;
        ScrollView sv=new ScrollView(this);sv.setBackgroundColor(0xff07141d);
        LinearLayout root=new LinearLayout(this);root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(dp(14),dp(34),dp(14),dp(32));sv.addView(root);setContentView(sv);
        text(root,"实时融合   /   VIO 20",21,0xffeff8f9);
        label=text(root,"选择输入源。回放不使用相机。",13,0xff58e5c7);
        LinearLayout row=new LinearLayout(this);root.addView(row);
        button(row,"实时相机",v->start(true));button(row,"双传感回放",v->start(false));button(row,"停止",v->stop());
        preview=new ImageView(this);preview.setBackgroundColor(0xff102735);
        root.addView(preview,new LinearLayout.LayoutParams(-1,dp(190)));
        stats=text(root,"等待图像、加速度计和陀螺仪",13,0xffdfeaf2);
        stats.setMinLines(4);
        sem=text(root,"仓库语义仅供观察，不参与避障。",12,0xff99bace);
        plan=text(root,"未定位 · 禁止导航",14,0xffffc778);
        map=new ImageView(this);root.addView(map,new LinearLayout.LayoutParams(-1,dp(208)));
        text(root,"近场 6.4 × 6.4 m   白点为相机，绿色为地面支持，红色为障碍，深色为未知。目标在正前方 1.5 m。",12,0xffa1bdca);
        text(root,"研究模式。无设备控制。未经验证的外参只做估计，禁止输出路线。回放先跑真实 EuRoC 120 帧，再倒序返回验证旧关键帧反馈。倒序段人为构造。",12,0xffa1bdca);
        LinearLayout last=new LinearLayout(this);root.addView(last);
        button(last,"返回",v->finish());button(last,"动态标定采集",v->startActivity(new android.content.Intent(this,DynamicCalibActivity.class)));
    }
    void start(boolean live){
        if(live && checkSelfPermission(android.Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED){
            requestPermissions(new String[]{android.Manifest.permission.CAMERA},20);return;
        }
        stop();Run run=new Run(live);active=run;
        stats.setText("正在准备数据…");sem.setText(live?"本机拍摄 · 仅处理内存帧":"EuRoC MH01 · 不调用仓库模型");
        label.setText(live?"Camera2 + IMU":"EuRoC · 前向片段");
        worker.execute(()->{try{if(live)run.open();else run.replay();}catch(Exception e){run.fail(e);}});
    }
    @Override public void onRequestPermissionsResult(int c,String[] p,int[] grant){
        super.onRequestPermissionsResult(c,p,grant);
        if(c==20 && grant.length>0 && grant[0]==0)start(true);else label.setText("未获相机权限，可使用回放");
    }
    void stop(){
        Run a=active;active=null;
        if(a!=null){a.cancel=true;worker.execute(a::close);}
        label.setText("已停止");plan.setText("无有效路径");map.setImageDrawable(null);preview.setImageDrawable(null);
    }
    @Override protected void onPause(){stop();super.onPause();}
    @Override protected void onDestroy(){worker.shutdown();super.onDestroy();}
    String asset(String f)throws Exception{
        try(BufferedReader r=new BufferedReader(new InputStreamReader(getAssets().open(f)))){
            StringBuilder s=new StringBuilder();for(String l;(l=r.readLine())!=null;)s.append(l);return s.toString();
        }
    }

    final class Run implements SensorEventListener{
        final boolean live;
        volatile boolean cancel;
        final AtomicBoolean busy=new AtomicBoolean();
        final ArrayDeque<double[]> queue=new ArrayDeque<>();
        final ArrayList<double[]> input=new ArrayList<>();
        final double[] config=new double[22];
        int w,h,frames,tracked,segment=-1,drops,loops,updates,depth,imuCount,ready,freeMax,obstacleMax,semanticRuns,gridCalls;
        double shift; volatile double lastGyro=-1;
        volatile long accelTime; volatile int gyroEvents,accelEvents;
        float ax,ay,az;
        long handle,begin,lastSemantic;
        String quality="无完整标定",semantic="等待双模型";
        MonoSlamEngine engine;
        CameraDevice camera;
        ImageReader reader;
        HandlerThread thread;
        SensorManager sensors;
        int orientation;
        boolean trusted;
        Run(boolean live){this.live=live;}
        void post(Runnable r){ui.post(()->{if(active==this && !cancel)r.run();});}
        void fail(Exception e){
            Log.e(TAG,"FAIL",e);post(()->{stop();label.setText("停止 · "+e.getMessage());});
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
            Log.i(TAG,mode+" frames="+frames+" tracked="+tracked+" ready="+ready+" fused="+updates+
                " depth="+depth+" loops="+loops+" imu="+imuCount+" drops="+drops+" grid="+gridCalls+
                " freeMax="+freeMax+" occMax="+obstacleMax+" semantic="+semanticRuns+" gyro="+gyroEvents+" accel="+accelEvents+" elapsedMs="+(SystemClock.elapsedRealtime()-begin));
        }
        void configure(MonoCalibration c,double[] r,double[] t){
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
            for(int i=0;i<239 && !cancel;i++){
                int source=i<120?i:238-i;
                JSONObject entry=list.getJSONObject(source);
                double stamp=(entry.getLong("ts_ns")-epoch)*1e-9;
                if(i>=120)stamp=2*end-stamp;
                while(cursor<input.size() && input.get(cursor)[0]<=stamp+.006)queue.add(input.get(cursor++));
                Bitmap b;
                try(InputStream in=getAssets().open(PATH+entry.getString("file"))){b=BitmapFactory.decodeStream(in);}
                int[] pix=new int[w*h];b.getPixels(pix,0,w,0,0,w,h);
                byte[] gray=new byte[w*h];for(int k=0;k<gray.length;k++)gray[k]=(byte)pix[k];
                process(gray,stamp,b);
                if(i==119)summary("FORWARD");
            }
            if(!cancel){summary("RETURN");post(()->label.setText("回放完成 · 末段为人工折返"));}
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
            w=size.getWidth();h=size.getHeight();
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
            boolean full=matched && p.D.length<=5 && p.validExtrinsics() && p.hasTimeshift && Math.abs(p.timeshiftS)<.1
                    && p.raw.optJSONObject("extrinsics")!=null
                    && "p_imu = R * p_cam + t".equals(p.raw.getJSONObject("extrinsics").optString("convention"));
            if(full){
                for(int i=0;i<9;i++)r[i]=p.R[i/3][i%3];
                t=p.t.clone();shift=p.timeshiftS;
            }
            sensors=getSystemService(SensorManager.class);
            thread=new HandlerThread("v20-sensors");thread.start(); Handler callbacks=new Handler(thread.getLooper());
            boolean pair=true;
            for(int type:new int[]{Sensor.TYPE_ACCELEROMETER,Sensor.TYPE_GYROSCOPE}){
                Sensor s=sensors.getDefaultSensor(type);
                if(s==null||!sensors.registerListener(this,s,5000,callbacks))pair=false;
            }
            trusted=full&&pair&&clock;
            quality=!pair?"缺 IMU":!clock?"时基未知":!full?"R/t/时差未验证":"已导入完整档案";
            configure(cal,r,t);
            Log.i(TAG,"LIVE size="+w+"x"+h+" realtimeClock="+clock+" pair="+pair+" full="+full+" td="+shift);
            reader=ImageReader.newInstance(w,h,ImageFormat.YUV_420_888,4);
            reader.setOnImageAvailableListener(src->{
                if(cancel)return;
                try(Image im=src.acquireLatestImage()){
                    if(im==null)return;
                    if(!busy.compareAndSet(false,true)){drops++;return;}
                    byte[] y=plane(im.getPlanes()[0],w,h);
                    long stamp=im.getTimestamp();
                    boolean detect=SystemClock.elapsedRealtime()-lastSemantic>3500;
                    byte[] u=detect?plane(im.getPlanes()[1],w/2,h/2):null;
                    byte[] v=detect?plane(im.getPlanes()[2],w/2,h/2):null;
                    worker.execute(()->{
                        try{
                            if(cancel)return;
                            double target=stamp*1e-9+shift;
                            long until=SystemClock.elapsedRealtime()+28;
                            while(!cancel && lastGyro<target+.002 && SystemClock.elapsedRealtime()<until)SystemClock.sleep(2);
                            int[] pixels=new int[w*h];byte[] rgb=detect?new byte[3*w*h]:null;
                            for(int i=0;i<y.length;i++){
                                int g=y[i]&255;
                                pixels[i]=0xff000000|g*65793;
                                if(detect){
                                    int z=(i/w/2)*(w/2)+i%w/2;
                                    int a=(u[z]&255)-128,b=(v[z]&255)-128;
                                    rgb[3*i]=clip(g+1.402*b);rgb[3*i+1]=clip(g-.344*a-.714*b);rgb[3*i+2]=clip(g+1.772*a);
                                }
                            }
                            Bitmap raw=Bitmap.createBitmap(pixels,w,h,Bitmap.Config.ARGB_8888);
                            Matrix matrix=new Matrix();matrix.postRotate(orientation);
                            process(y,target,Bitmap.createBitmap(raw,0,0,w,h,matrix,true));
                            if(detect&&!cancel){semantic(rgb);lastSemantic=SystemClock.elapsedRealtime();}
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
        byte clip(double x){return (byte)Math.min(255,Math.max(0,x));}
        byte[] plane(Image.Plane p,int cols,int rows){
            java.nio.ByteBuffer b=p.getBuffer();int start=b.position(),rs=p.getRowStride(),ps=p.getPixelStride();
            byte[] out=new byte[cols*rows];
            for(int y=0;y<rows;y++)for(int x=0;x<cols;x++)out[y*cols+x]=b.get(start+y*rs+x*ps);
            return out;
        }
        void semantic(byte[] rgb){
            try{
                File model=new File(getCacheDir(),"warehouse4c-c60dfc73.onnx");
                if(model.length()!=12650019L){
                    try(InputStream in=getAssets().open("bc19/yolov8n_4c_480.onnx");OutputStream o=new FileOutputStream(model)){
                        byte[] b=new byte[65536];for(int n;(n=in.read(b))>0;)o.write(b,0,n);
                    }
                }
                JSONObject boxes=new JSONObject(HomeDetector.nativeDetect(model.getPath(),rgb,w,h));
                byte[] mask=new byte[w*h];
                JSONObject seg=new JSONObject(WarehouseSegmenter.nativeSegment(WarehouseSegmenter.modelFile(StreamActivity.this).getPath(),rgb,w,h,mask,new float[7]));
                if(!boxes.optBoolean("ok")||boxes.getInt("nc")!=4||!seg.optBoolean("ok"))throw new IOException("模型输出异常");
                int floor=0;for(byte k:mask)if(k==0)floor++;
                semanticRuns++;
                semantic="合成域模型 · "+boxes.getInt("n")+" 个框，地面 "+(100*floor/mask.length)+"% · 仅观察";
                Log.i(TAG,"SEM n="+boxes.getInt("n")+" floor="+floor+" pixels="+mask.length);
            }catch(Exception e){semantic="语义不可用";Log.w(TAG,"SEM failed",e);}
            post(()->sem.setText(semantic));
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
        void process(byte[] gray,double time,Bitmap bitmap)throws Exception{
            MonoSlamEngine.Frame f=engine.process(gray,Math.round(time*1e9));
            frames++;
            if(f.segmentId!=segment){
                if(segment!=-1){releaseStream(handle);handle=createStream(config);}
                segment=f.segmentId;
            }
            double[] a=new double[4128];String status="等待视觉初始化";
            if(f.poseValid&&f.state==MonoSlamEngine.STATE_TRACKING){
                tracked++;double[] batch;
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
                Log.i(TAG,String.format(Locale.US,"F %d %.9f %d %d %d %.8f %.7f %.7f %.7f %.5f %.5f %.5f %d %d %d %d %d %d %.3f %.4f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f",
                    frames,time,segment,(int)a[0],(int)a[2],a[1],a[4],a[5],a[6],a[7],a[8],a[9],f.feedbackInliers,(int)a[11],(int)a[19],(int)a[21],(int)a[22],(int)a[3],a[14],a[15],a[16],a[17],a[18],a[24],a[25],(double)f.twc[0],(double)f.twc[1],(double)f.twc[2]));
            }
            if(live && frames%30==0)summary("CAMERA");
            if(frames%3!=0&&frames!=120&&frames!=239&&f.feedbackInliers==0)return;
            int[] grid=new int[66*66],color=new int[4096];Arrays.fill(grid,2);
            for(int i=0;i<4096;i++){
                int s=(int)a[32+i];
                color[i]=s==2?0xffe76b5c:s==1?0xff27bd99:0xff152b39;
                if(s==1)grid[(i/64+1)*66+i%64+1]=1;
            }
            String reason="无可用地图";
            if(a[0]>0){
                OnDeviceEsdfPlanner.Result path=OnDeviceEsdfPlanner.plan(66,66,grid,.1,.30+.1*Math.sqrt(2),33,46,33,31,false,false);
                gridCalls++;
                boolean qc=trusted&&a[18]>.005&&a[17]>=0&&a[17]<.025&&a[15]<2&&Math.abs(a[14])<=4&&a[16]<.08&&a[26]>1e-5&&a[10]<.12;
                if(!qc)reason="联合标定 / 运动质量不足";
                else if(a[23]<3)reason="地面支持不足";
                else if(!path.reached)reason=path.status;
                else{
                    reason="仅预览 "+String.format(Locale.US,"%.2f m",path.lengthM);
                    for(int i=0;i<path.cells;i++)color[(path.pathY[i]-1)*64+path.pathX[i]-1]=Color.YELLOW;
                }
                if(frames%12==0)Log.i(TAG,"PLAN "+frames+" "+path.status+" qc="+qc+" result="+reason);
            }
            color[45*64+32]=Color.WHITE;
            Bitmap gridImage=Bitmap.createScaledBitmap(Bitmap.createBitmap(color,64,64,Bitmap.Config.ARGB_8888),384,384,false);
            String report=String.format(Locale.US,"%s · %d 帧 · 跟踪 %d · 融合更新 %d\n%s · 尺度 %.3f · 回环反馈 %d\n双视图深度 %d 次 · 滚动点 %d · 地面 %d 格\n%s",
                status,frames,tracked,updates,quality,a[1],loops,depth,(int)a[19],(int)a[21],
                a[16]<0||a[27]<36?"正在收集联合标定观测":String.format(Locale.US,"时差候选 %+.0f ms · 旋转差 %.2f° · 杆臂差 %.1f cm",a[14],a[15],100*a[17]));
            String verdict="近场  /  "+reason;
            String top=live?"实时相机 · "+w+" × "+h+" · 跳过 "+drops:(frames>120?"人工折返 · 仅检验重访":"EuRoC · 前向片段");
            post(()->{label.setText(top);stats.setText(report);plan.setText(verdict);preview.setImageBitmap(bitmap);map.setImageBitmap(gridImage);});
        }
    }
}
