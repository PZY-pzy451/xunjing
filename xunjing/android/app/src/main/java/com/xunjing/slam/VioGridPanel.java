package com.xunjing.slam;

import android.app.Activity;
import android.graphics.*;
import android.util.Log;
import android.widget.*;
import org.json.*;
import java.io.*;
import java.util.Locale;

/** Separate EuRoC scene. Never project synthetic semantic labels into this map. */
final class VioGridPanel {
    static void attach(Activity a, LinearLayout root) {
        TextView note=MonoUi.text(a,"EuRoC · VIO 离线近场验证",11,a.getColor(R.color.studio_teal),Typeface.DEFAULT);
        MonoUi.addTop(a,root,note,12);
        try {
            JSONObject doc;
            try(BufferedReader in=new BufferedReader(new InputStreamReader(a.getAssets().open("bc19/vio_grid.json")))) {
                doc=new JSONObject(in.readLine());
            }
            int w=doc.getInt("cols"),h=doc.getInt("rows"),stride=w+2;
            double cell=doc.getDouble("cell");
            String grid=doc.getString("grid");
            if(w!=94||h!=89||grid.length()!=w*h||!(cell>0 && cell<1)) throw new IOException("invalid map");
            int[] padded=new int[stride*(h+2)];
            java.util.Arrays.fill(padded,2);
            for(int y=0;y<h;y++) for(int x=0;x<w;x++)
                if(grid.charAt(y*w+x)=='1') padded[(y+1)*stride+x+1]=1;
            JSONArray goal=doc.getJSONArray("goal");
            double margin=Math.sqrt(2)*cell;
            double[] edt=OnDeviceEsdfPlanner.computeEdtCells(stride,h+2,padded);
            Bitmap map=Bitmap.createBitmap(w*5,h*5,Bitmap.Config.ARGB_8888);
            Canvas canvas=new Canvas(map); Paint pen=new Paint();
            for(int y=0;y<h;y++) for(int x=0;x<w;x++) {
                char state=grid.charAt(y*w+x);
                pen.setColor(state=='0'?0xff142231:state=='2'?0xff754b49:
                    edt[(y+1)*stride+x+1]*cell>.30+margin?0xff29b89c:0xff516272);
                canvas.drawRect(x*5,y*5,x*5+5,y*5+5,pen);
            }
            StringBuilder msg=new StringBuilder("EuRoC · 离线 VIO 栅格，独立于上方 Isaac 图像\n半径 0.30 m，未知和图外阻塞，保留两倍半格对角线余量。\n");
            for(String key:new String[]{"camera","start"}) {
                JSONArray p=doc.getJSONArray(key);
                int x=p.getInt(0),y=p.getInt(1);
                OnDeviceEsdfPlanner.Result r=OnDeviceEsdfPlanner.plan(stride,h+2,padded,cell,.30+margin,
                        x+1,y+1,goal.getInt(0)+1,goal.getInt(1)+1,false,false);
                double bound=Math.max(0,r.minClearanceM-margin);
                Log.i("BC19","vio="+key+" status="+r.status+" passable="+r.passableCells+" length="+r.lengthM+" bound="+bound+" cells="+r.cells);
                msg.append(key.equals("camera")?"相机起点 · ":"独立子区 · ");
                if(r.reached) {
                    msg.append(String.format(Locale.US,"%.2f m，栅格净距下界 %.3f m\n",r.lengthM,bound));
                    pen.setColor(Color.YELLOW); pen.setStrokeWidth(3);
                    for(int i=1;i<r.cells;i++) canvas.drawLine(5*r.pathX[i-1]-3,5*r.pathY[i-1]-3,5*r.pathX[i]-3,5*r.pathY[i]-3,pen);
                } else msg.append("拒绝规划 (").append(r.status).append(")\n");
                pen.setColor(key.equals("camera")?Color.RED:Color.WHITE);
                canvas.drawCircle(x*5+2,y*5+2,5,pen);
            }
            note.setText(msg+"红点为相机，白点为子区起点。仅验证离线栅格，不可用于设备控制。");
            ImageView image=new ImageView(a);
            image.setImageBitmap(map); image.setAdjustViewBounds(true);
            image.setContentDescription("VIO 栅格，绿为可通行，黄为子区路径");
            root.addView(image,new LinearLayout.LayoutParams(-1,MonoUi.dp(a,230)));
        } catch(Exception e) {
            note.setText("地图校验失败，停止规划"); Log.e("BC19","grid failed",e);
        }
    }
}
