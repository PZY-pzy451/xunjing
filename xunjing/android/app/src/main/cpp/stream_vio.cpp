// V20. Raw-camera world axes; body_T_cam maps camera into IMU.
// IMU values are SI in SensorEvent axes. No GT or precomputed depth is read.
#include <jni.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <deque>
#include <vector>
#include <algorithm>
#include <cmath>
#include <android/log.h>
namespace {
using namespace cv;
using V=Vec3d;
using R=Matx33d;
struct Sample {double t; V w,a;};
struct Pose {double t; R r; V p;};
R expR(V w){R r; Rodrigues(w,r);return r;}
V logR(R r){V w;Rodrigues(r,w);return w;}
R skew(V a){return R(0,-a[2],a[1],a[2],0,-a[0],-a[1],a[0],0);}
void block(Mat &m,int i,int j,R b){Mat(b).copyTo(m(Rect(j,i,3,3)));}
V vec(const Mat &m,int i){return V(m.at<double>(i),m.at<double>(i+1),m.at<double>(i+2));}
struct Cloud {int epoch;V origin;std::vector<Vec3f> xyz;};
struct Stream {
    R K,bc,rot=R::eye(),diagnosticR=R::eye();
    V diagnosticT;
    Mat dist,P;
    V lever,gravity,bg,ba,pos,vel;
    bool trusted=false,initialized=false;
    double scale=0,fit=0,td=0,rotErr=-1,residual=-1,leverErr=-1,lagGap=0,excite=0;
    double lastDepth=-1;
    int updates=0,invalid=0,depthN=0,loopN=0,points=0,epoch=0;
    std::deque<Sample> imu;
    std::deque<Pose> poses;
    std::deque<Cloud> cloud;
    Mat reference;
    Pose ref{};
    explicit Stream(const double* c) {
        K=R(c[0],0,c[2],0,c[1],c[3],0,0,1);
        dist=(Mat_<double>(1,5)<<c[4],c[5],c[6],c[7],c[8]);
        bc=R(c+9);lever=V(c[18],c[19],c[20]);trusted=c[21]>0;
    }
    void reset() {
        poses.clear();cloud.clear();reference.release();initialized=false;
        pos=vel=bg=ba=gravity=V();scale=0;fit=0;rotErr=residual=leverErr=-1;
        invalid++;lastDepth=-1;points=0;
    }
    // Integrate sample intervals clipped to the exact image timestamps.
    template<class F> bool each(double start,double end,F f) const {
        if(imu.empty()||imu.front().t>start+.0001||imu.back().t<end-.0001||end<=start)return false;
        auto it=std::lower_bound(imu.begin(),imu.end(),start,[](const Sample&s,double t){return s.t<t;});
        if(it!=imu.begin()) --it;
        for(;it!=imu.end() && it->t<end;++it){
            auto b=it+1;if(b==imu.end())break;
            double dt=b->t-it->t;
            if(dt<=0||dt>.035)return false;
            double left=std::max(start,it->t),right=std::min(end,b->t);
            if(right<=left)continue;
            double m=(left+right)*.5,w=(m-it->t)/dt;
            f(m,right-left,it->w*(1-w)+b->w*w,it->a*(1-w)+b->a*w);
        }
        return true;
    }
    // Estimate R_bc and clock lag by centered Wahba alignment of angular rates.
    // Report diagnostics only; short or weakly excited motion must not write a profile.
    void calibrate(){
        if(poses.size()<36)return;
        double best=1e6,second=1e6;
        for(int ms=-20;ms<=20;ms+=2){
            std::vector<V> A,B;V ma,mb;
            for(size_t i=3;i+1<poses.size();i+=2){
                auto& a=poses[i-2];auto& b=poses[i];
                double dt=b.t-a.t,shift=ms*.001;
                V w;
                if(!each(a.t+shift,b.t+shift,[&](double,double h,V g,V){w+=h*g;})) continue;
                V x=logR(a.r.t()*b.r)/dt,y=w/dt;
                A.push_back(x);B.push_back(y);ma+=x;mb+=y;
            }
            if(A.size()<14)continue;
            ma*=1./A.size();mb*=1./A.size();
            R C=R::zeros();
            for(size_t i=0;i<A.size();++i)C+=(B[i]-mb)*(A[i]-ma).t();
            SVD sv{Mat(C)};
            Mat J=Mat::eye(3,3,CV_64F);
            J.at<double>(2,2)=determinant(sv.u*sv.vt)<0?-1:1;
            Mat align=sv.u*J*sv.vt;R candidate(align);
            double e=0;
            for(size_t i=0;i<A.size();++i){V d=candidate*(A[i]-ma)-(B[i]-mb);e+=d.dot(d);}
            e=sqrt(e/A.size());
            if(e<best){
                second=best;best=e;td=ms;diagnosticR=candidate;rotErr=norm(logR(candidate.t()*bc))*180/CV_PI;
                excite=sv.w.at<double>(1)/A.size();
            }else second=std::min(second,e);
        }
        if(best<1e6){residual=best;lagGap=second-best;}
    }
    // Eliminate velocities using consecutive interval-average velocity differences.
    // s*d2(camera) - d2(Rwb)*lever - g*dt = integrated specific force.
    bool align(){
        if(poses.size()<30)return false;
        std::vector<Pose> q;
        for(auto it=poses.rbegin();it!=poses.rend();++it)
            if(q.empty()||q.back().t-it->t>=.19)q.push_back(*it);
        if(q.size()<9)return false;
        std::reverse(q.begin(),q.end());
        int n=(int)q.size()-2;
        Mat A=Mat::zeros(3*n,7,CV_64F),z=Mat::zeros(3*n,1,CV_64F);
        V gyroBias;
        for(int i=0;i<=n;i++){
            auto a=q[i],b=q[i+1];V w;
            if(!each(a.t,b.t,[&](double,double dt,V g,V){w+=dt*g;}))return false;
            gyroBias+=w-bc*logR(a.r.t()*b.r);
        }
        gyroBias*=1./(q.back().t-q.front().t);
        if(norm(gyroBias)>.30)return false;
        for(int i=0;i<n;i++){
            auto a=q[i],b=q[i+1],c=q[i+2];
            double h=b.t-a.t,k=c.t-b.t;
            V d=(c.p-b.p)/k-(b.p-a.p)/h,f;
            R dr=((c.r-b.r)/k-(b.r-a.r)/h)*bc.t();
            auto integrate=[&](Pose l,Pose r,bool first){
                R rw=l.r*bc.t();
                return each(l.t,r.t,[&](double t,double dt,V w,V acc){
                    R half=expR((w-gyroBias)*(.5*dt));
                    double wt=(t-l.t)/(r.t-l.t);
                    f+=dt*(first?wt:1-wt)*(rw*half*acc);
                    rw=rw*half*half;
                });
            };
            if(!integrate(a,b,true)||!integrate(b,c,false))return false;
            block(A,3*i,1,-.5*(h+k)*R::eye());block(A,3*i,4,-dr);
            for(int j=0;j<3;j++){A.at<double>(3*i+j,0)=d[j];z.at<double>(3*i+j)=f[j];}
        }
        Mat rhs=z-A.colRange(4,7)*Mat(lever),x;
        Mat H=A.colRange(0,4);
        solve(H,rhs,x,DECOMP_SVD);
        double s=x.at<double>(0);V g=vec(x,1);
        fit=norm(H*x-rhs)/sqrt(n);
        Mat freeX;solve(A,z,freeX,DECOMP_SVD);
        diagnosticT=vec(freeX,4);leverErr=norm(diagnosticT-lever);
        if(!(s>.002 && s<4 && norm(g)>8.6 && norm(g)<11 && fit<.23 && norm(H.col(0))*s/sqrt(n)>.045))return false;
        if(initialized)return true;
        scale=s;gravity=g*(9.81/norm(g));bg=gyroBias;
        auto a=q[n],b=q[n+1];rot=b.r*bc.t();pos=scale*b.p-rot*lever;
        vel=(pos-(scale*a.p-a.r*bc.t()*lever))/(b.t-a.t);
        R rw=a.r*bc.t();
        each(a.t,b.t,[&](double t,double dt,V w,V acc){
            vel+=dt*((t-a.t)/(b.t-a.t))*(rw*acc+gravity);
            rw=rw*expR(dt*(w-bg));
        });
        P=Mat::eye(15,15,CV_64F)*.01;
        block(P,3,3,R::eye()*.12);block(P,9,9,R::eye()*.0004);
        initialized=true;return true;
    }
    // Right-multiplicative 15-state error filter [p,v,theta,bg,ba].
    bool fuse(Pose a,Pose b){
        if(!each(a.t,b.t,[&](double,double dt,V w,V acc){
            V omega=w-bg,specific=acc-ba;R mid=rot*expR(.5*dt*omega);
            V aw=mid*specific+gravity;
            pos+=vel*dt+.5*dt*dt*aw;vel+=dt*aw;rot=rot*expR(dt*omega);
            Mat F=Mat::eye(15,15,CV_64F);
            block(F,0,3,dt*R::eye());block(F,3,6,-dt*mid*skew(specific));
            block(F,3,12,-dt*mid);block(F,6,6,expR(-dt*omega));block(F,6,9,-dt*R::eye());
            P=F*P*F.t();
            const double noise[]={1e-7,.0144,6.4e-5,1e-7,1e-5};
            for(int i=0;i<15;i++)P.at<double>(i,i)+=dt*noise[i/3];
        }))return false;
        V dp=b.p*scale-pos-rot*lever, dr=logR(rot.t()*b.r*bc.t());
        if(!(norm(dp)<.45 && norm(dr)<.35))return false;
        Mat H=Mat::zeros(6,15,CV_64F);
        block(H,0,0,R::eye());block(H,0,6,-rot*skew(lever));block(H,3,6,R::eye());
        Mat z=(Mat_<double>(6,1)<<dp[0],dp[1],dp[2],dr[0],dr[1],dr[2]);
        Mat N=Mat::eye(6,6,CV_64F)*.0004;block(N,3,3,R::eye()*.0001);
        Mat S=H*P*H.t()+N,G=P*H.t()*S.inv(DECOMP_SVD),dx=G*z;
        pos+=vec(dx,0);vel+=vec(dx,3);rot=rot*expR(vec(dx,6));bg+=vec(dx,9);ba+=vec(dx,12);
        Mat L=Mat::eye(15,15,CV_64F)-G*H;
        P=L*P*L.t()+G*N*G.t();
        ++updates;
        return norm(bg)<.40 && norm(ba)<2 && norm(vel)<9;
    }
    // The dense input is a measured two-view disparity, not the stored v19 grid.
    void depth(Mat image,Pose now){
        if(reference.empty()){reference=image.clone();ref=now;return;}
        R rel=ref.r.t()*now.r;
        V tr=ref.r.t()*(now.p-ref.p);
        if(norm(tr)<.065 && now.t-ref.t<.7)return;
        if(norm(tr)>.06 && norm(tr)<.50 && norm(logR(rel))<.5 &&
           hypot(tr[0],tr[1])>.60*norm(tr)){
            Size sz(image.cols/2,image.rows/2);Mat l,r;
            resize(image,l,sz,0,0,INTER_AREA);resize(reference,r,sz,0,0,INTER_AREA);
            R k=K*.5;k(2,2)=1;
            Mat r1,r2,p1,p2,Q;
            stereoRectify(k,dist,k,dist,sz,rel,tr,r1,r2,p1,p2,Q,CALIB_ZERO_DISPARITY,0,sz);
            bool vertical=std::abs(p2.at<double>(1,3))>std::abs(p2.at<double>(0,3));
            bool negative=p2.at<double>(vertical?1:0,3)>0;
            auto rectify=[&](Mat in,Mat rr,Mat proj){
                Mat mx,my,out;
                initUndistortRectifyMap(k,dist,rr,proj,sz,CV_16SC2,mx,my);
                remap(in,out,mx,my,INTER_LINEAR);
                if(vertical)transpose(out,out);
                if(negative)flip(out,out,1);
                return out;
            };
            Mat left=rectify(l,r1,p1),right=rectify(r,r2,p2),disp;
            auto stereo=StereoSGBM::create(0,64,5,200,800,1,31,15,50,2,StereoSGBM::MODE_SGBM);
            stereo->compute(left,right,disp);
            Cloud c{epoch,now.p,{}};
            R unrect=now.r*R(r1).t();
            for(int y=4;y<disp.rows-4;y+=2)for(int x=68;x<disp.cols-4;x+=2){
                double d=disp.at<short>(y,x)/16.;
                if(d<3||d>62||left.at<uchar>(y,x)<5)continue;
                int u=negative?disp.cols-1-x:x,v=y;
                if(vertical)std::swap(u,v);
                Vec4d pt=Matx44d(Q)*Vec4d(u,v,negative?-d:d,1);
                V local(pt[0]/pt[3],pt[1]/pt[3],pt[2]/pt[3]);
                if(local[2]>.25 && local[2]<4 && norm(local)<4)
                    c.xyz.emplace_back(now.p+unrect*local);
            }
            if(c.xyz.size()>=120){
                depthN++;points+=c.xyz.size();cloud.push_back(std::move(c));
                if(cloud.size()>6)cloud.pop_front();
                lastDepth=now.t;
            }
        }
        ref=now;reference=image.clone();
    }
    void grid(double* out,Pose now){
        while(!cloud.empty() && epoch-cloud.front().epoch>36)cloud.pop_front();
        if(cloud.empty()||now.t-lastDepth>.65)return;
        V up=-gravity/9.81,front=now.r*V(0,0,1);
        front-=up*front.dot(up);
        if(norm(front)<.25)return;
        front/=norm(front);V side=front.cross(up);
        int hist[50]={};int count=0;
        for(auto& c:cloud)for(V p:c.xyz){
            double low=up.dot(now.p-p);
            if(low>.55&&low<2.1)hist[int(low/.05)]++;
            count++;
        }
        int peak=std::max_element(hist,hist+50)-hist;
        out[19]=count;
        if(!peak||hist[peak]<std::max(70,count/25))return;
        double height=(peak+.5)*.05;
        out[20]=height;
        auto project=[&](V p){
            V delta=p-now.p;
            return Point(cvRound(32+side.dot(delta)/.1),cvRound(45-front.dot(delta)/.1));
        };
        int support[4096]={},blocked[4096]={},seen[4096]={};
        for(auto& c:cloud){
            Point origin=project(c.origin);
            for(V p:c.xyz){
                double h=height+up.dot(p-now.p);
                Point b=project(p);
                if(h<-.09||h>2||b.x<0||b.x>=64||b.y<0||b.y>=64)continue;
                int i=b.y*64+b.x;
                if(h>.10)blocked[i]++;
                else if(std::abs(h)<.065){
                    support[i]++;
                    int n=std::max(std::abs(b.x-origin.x),std::abs(b.y-origin.y));
                    for(int t=0;t<n;t++){
                        Point q=origin+(b-origin)*(double(t)/n);
                        if(q.x>=0&&q.x<64&&q.y>=0&&q.y<64)seen[q.y*64+q.x]++;
                    }
                }
            }
        }
        // A traversed ray alone does not establish floor. No synthetic camera clearing.
        for(int i=0;i<4096;i++){
            out[32+i]=blocked[i]?2:((support[i]>=2 && seen[i]>=2)?1:0);
            if(out[32+i]==1)out[21]++;
            if(out[32+i]==2)out[22]++;
        }
        out[23]=cloud.size();
    }
    void step(Pose b,Mat gray,int feedback,double* out){
        epoch++;
        bool gap=!poses.empty() && (b.t<=poses.back().t||b.t-poses.back().t>.25||
            !each(poses.back().t,b.t,[](double,double,V,V){}));
        if(gap)reset();
        if(feedback>0){loopN++;cloud.clear();reference.release();lastDepth=-1;}
        poses.push_back(b);
        while(poses.size()>140 || b.t-poses.front().t>10)poses.pop_front();
        if(initialized && (poses.size()<2 || !fuse(poses[poses.size()-2],b))) {reset();poses.push_back(b);}
        if(!initialized && poses.size()>=30 && epoch%4==0)align();
        if(epoch%16==0){calibrate();if(initialized)align();}
        if(initialized){
            Pose fused{b.t,rot*bc,pos+rot*lever};
            if(epoch%3==0)depth(gray,fused);
            grid(out,fused);
            for(int i=0;i<3;i++){out[4+i]=fused.p[i];out[7+i]=gravity[i];}
            out[24]=norm(bg);out[25]=norm(ba);
        }
        out[0]=initialized;out[1]=scale;out[2]=updates;out[3]=invalid;
        out[10]=fit;out[11]=depthN;out[12]=points;out[13]=loopN;
        out[14]=td;out[15]=rotErr;out[16]=residual;out[17]=leverErr;out[18]=excite;
        if(epoch%32==0 && residual>=0 && leverErr>=0){
            __android_log_print(ANDROID_LOG_INFO,"XJ20",
                "DIAG_ONLY epoch=%d Rbc=[%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f] tbc_conditional=[%.6f,%.6f,%.6f] lag_residual_ms=%.1f excitation=%.6f fit=%.6f",
                epoch,diagnosticR(0,0),diagnosticR(0,1),diagnosticR(0,2),diagnosticR(1,0),diagnosticR(1,1),diagnosticR(1,2),diagnosticR(2,0),diagnosticR(2,1),diagnosticR(2,2),
                diagnosticT[0],diagnosticT[1],diagnosticT[2],td,excite,fit);
        }
        out[26]=lagGap;out[27]=poses.size();out[28]=trusted;
    }
};
}
extern "C" JNIEXPORT jlong JNICALL Java_com_xunjing_slam_StreamActivity_createStream(JNIEnv* e,jclass,jdoubleArray config){
    if(e->GetArrayLength(config)!=22)return 0;
    double x[22];e->GetDoubleArrayRegion(config,0,22,x);
    return reinterpret_cast<jlong>(new Stream(x));
}
extern "C" JNIEXPORT void JNICALL Java_com_xunjing_slam_StreamActivity_releaseStream(JNIEnv*,jclass,jlong h){
    delete reinterpret_cast<Stream*>(h);
}
extern "C" JNIEXPORT jdoubleArray JNICALL Java_com_xunjing_slam_StreamActivity_updateStream(
 JNIEnv* e,jclass,jlong h,jdouble time,jdoubleArray batch,jfloatArray rr,jfloatArray tt,jbyteArray gray,jint w,jint feedback){
    auto* s=reinterpret_cast<Stream*>(h);
    int n=e->GetArrayLength(batch),pixels=e->GetArrayLength(gray);
    if(!s||w<200||pixels%w||n%7||e->GetArrayLength(rr)!=9||e->GetArrayLength(tt)!=3)return nullptr;
    try {
        std::vector<double> buf(n);if(n)e->GetDoubleArrayRegion(batch,0,n,buf.data());
        for(int i=0;i<n;i+=7){
            if(!s->imu.empty() && buf[i]<=s->imu.back().t)continue;
            s->imu.push_back({buf[i],V(buf.data()+i+1),V(buf.data()+i+4)});
        }
        while(!s->imu.empty() && s->imu.front().t<time-12)s->imu.pop_front();
        float r[9],t[3];e->GetFloatArrayRegion(rr,0,9,r);e->GetFloatArrayRegion(tt,0,3,t);
        Mat image(pixels/w,w,CV_8U);
        e->GetByteArrayRegion(gray,0,pixels,reinterpret_cast<jbyte*>(image.data));
        double result[4128]={};
        s->step({time,R(Matx33f(r)),V(Vec3f(t))},image,feedback,result);
        jdoubleArray array=e->NewDoubleArray(4128);if(array)e->SetDoubleArrayRegion(array,0,4128,result);
        return array;
    }catch(const std::exception& ex){
        __android_log_print(ANDROID_LOG_ERROR,"V20","stream: %s",ex.what());
        s->reset();return nullptr;
    }
}

