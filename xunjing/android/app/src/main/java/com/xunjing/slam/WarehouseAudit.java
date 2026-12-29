package com.xunjing.slam;

import android.content.Context;
import android.graphics.*;
import android.util.Log;
import org.json.*;
import java.io.*;
import java.util.*;
import java.util.zip.GZIPInputStream;

/** Fixed Isaac holdout only. Ground truth is opened after both forwards. */
final class WarehouseAudit {
    private final JSONArray boxes;
    final String caption;
    private static final String[] LABEL = {"货架","托盘","纸箱","其他"};
    private static final int[] COLORS = {0xffffbd41,0xff76ff93,0xff54eaff,0xffff91ee};

    WarehouseAudit(Context ctx,int id,byte[] rgb,byte[] mask) throws Exception {
        File model = new File(ctx.getCacheDir(),"warehouse4c-c60dfc73.onnx");
        synchronized (WarehouseAudit.class) {
            if(model.length()!=12650019L) try (InputStream in=ctx.getAssets().open("bc19/yolov8n_4c_480.onnx");
                 OutputStream out=new FileOutputStream(model)) {
                byte[] buf=new byte[65536];
                for(int n;(n=in.read(buf))>0;) out.write(buf,0,n);
            }
        }
        JSONObject det=new JSONObject(HomeDetector.nativeDetect(model.getPath(),rgb,640,480));
        if(!det.optBoolean("ok") || det.getInt("nc")!=4) throw new IOException("仓库检测模型输出无效");
        boxes=det.getJSONArray("detections");
        int[] hit=new int[7], union=new int[7];
        try(DataInputStream in=new DataInputStream(new BufferedInputStream(
                new GZIPInputStream(ctx.getAssets().open("bc19/"+id+".mask"))))) {
            for(byte b:mask) {
                int g=in.readUnsignedByte();
                if(g==255) continue;
                union[g]++;
                if(b==g) hit[g]++; else union[b]++;
            }
            if(in.read()!=-1) throw new IOException("mask length");
        }
        double sum=0; int classes=0;
        for(int i=0;i<7;i++) if(union[i]>0) {sum+=(double)hit[i]/union[i]; classes++;}
        List<float[]> truth=new ArrayList<>();
        try(BufferedReader in=new BufferedReader(new InputStreamReader(ctx.getAssets().open("bc19/"+id+".txt")))) {
            for(String line;(line=in.readLine())!=null;) {
                String[] p=line.trim().split("\\s+");
                float x=640*Float.parseFloat(p[1]),y=480*Float.parseFloat(p[2]);
                float w=320*Float.parseFloat(p[3]),h=240*Float.parseFloat(p[4]);
                truth.add(new float[]{Float.parseFloat(p[0]),x-w,y-h,x+w,y+h});
            }
        }
        int count=truth.size();
        for(int i=0;i<boxes.length();i++) {
            JSONObject d=boxes.getJSONObject(i);
            RectF r=rect(d);
            double best=.5; int index=-1;
            for(int j=0;j<truth.size();j++) {
                float[] g=truth.get(j);
                if(g[0]!=d.getInt("cls")) continue;
                RectF t=new RectF(g[1],g[2],g[3],g[4]), overlap=new RectF();
                if(!overlap.setIntersect(r,t)) continue;
                double a=overlap.width()*overlap.height();
                double iou=a/(r.width()*r.height()+t.width()*t.height()-a);
                if(iou>=best) {index=j; best=iou;}
            }
            if(index>=0) truth.remove(index);
        }
        int tp=count-truth.size();
        caption=String.format(Locale.US,"检测 %d 框 · 匹配 %d/%d (IoU ≥ 0.5) · %.1f ms\n单帧分割 mIoU %.3f · 货架橙 / 托盘绿 / 纸箱蓝 / 其他粉",
                boxes.length(),tp,count,det.getDouble("ms_total"),sum/classes);
        Log.i("BC19","frame="+id+" tp="+tp+" pred="+boxes.length()+" gt="+count+" miou="+sum/classes+
              " det_ms="+det.getDouble("ms_total")+" hit="+Arrays.toString(hit)+" union="+Arrays.toString(union));
    }

    private static RectF rect(JSONObject d) throws JSONException {
        return new RectF((float)d.getDouble("x1"),(float)d.getDouble("y1"),(float)d.getDouble("x2"),(float)d.getDouble("y2"));
    }
    void draw(Bitmap bmp) throws JSONException {
        Canvas c=new Canvas(bmp);
        Paint p=new Paint(Paint.ANTI_ALIAS_FLAG);
        p.setTextSize(13); p.setStrokeWidth(1.6f);
        for(int i=boxes.length()-1;i>=0;i--) {
            JSONObject d=boxes.getJSONObject(i);
            RectF r=rect(d); int cls=d.getInt("cls");
            p.setStyle(Paint.Style.STROKE); p.setColor(COLORS[cls]); c.drawRect(r,p);
            if(r.width()>48 && r.height()>28 && i<12) {
                p.setStyle(Paint.Style.FILL);
                c.drawRect(r.left,r.top,r.left+48,r.top+17,p);
                p.setColor(Color.BLACK);
                c.drawText(LABEL[cls]+Math.round(100*d.getDouble("score")),r.left+2,r.top+14,p);
            }
        }
    }
}
