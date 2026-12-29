// Host prototype v3: ORB-detected corners -> KLT subpixel tracking (direct i->i+lag, FB check) -> essential R_rel
// multi-lag edges + robust SO(3) rotation averaging (Huber + outlier edge rejection). t=0.
// Usage: klt_relrot_avg <fixture> <outdir> [lags=2,4,6] [nfeat=800] [fbMax=0.8] [minInl=30] [ransac=1.5] [maxAng=45] [sweeps=300] [huberDeg=1.0]
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

static cv::Mat vecToMat(const cv::Vec3d& v) { cv::Mat m(3,1,CV_64F); m.at<double>(0,0)=v[0]; m.at<double>(1,0)=v[1]; m.at<double>(2,0)=v[2]; return m; }
static cv::Mat Exp(const cv::Vec3d& w) { cv::Mat R; cv::Rodrigues(vecToMat(w), R); return R; }
static cv::Vec3d Log(const cv::Mat& R) { cv::Mat r; cv::Rodrigues(R, r); return cv::Vec3d(r.at<double>(0), r.at<double>(1), r.at<double>(2)); }
static double ang(const cv::Mat& R) { double tr=R.at<double>(0,0)+R.at<double>(1,1)+R.at<double>(2,2); return std::acos(std::max(-1.0,std::min(1.0,(tr-1)*0.5)))*180.0/CV_PI; }
static std::vector<std::string> split(const std::string& s, char c) { std::vector<std::string> v; std::string x; std::stringstream ss(s); while(std::getline(ss,x,c)) v.push_back(x); return v; }
static double jnum(const std::string& s,const std::string& k,double d){auto p=s.find("\""+k+"\"");if(p==std::string::npos)return d;p=s.find(':',p+k.size()+2);if(p==std::string::npos)return d;try{return std::stod(s.substr(p+1));}catch(...){return d;}}
static std::vector<double> jarr(const std::string& s,const std::string& k){std::vector<double> o;auto p=s.find("\""+k+"\"");if(p==std::string::npos)return o;auto a=s.find('[',p),b=s.find(']',a);if(a==std::string::npos||b==std::string::npos)return o;for(auto&t:split(s.substr(a+1,b-a-1),',')){try{o.push_back(std::stod(t));}catch(...){}}return o;}
static void qyzw(const cv::Mat& R,double q[4]){double tr=R.at<double>(0,0)+R.at<double>(1,1)+R.at<double>(2,2);if(tr>0){double s=std::sqrt(tr+1)*2;q[3]=0.25*s;q[0]=(R.at<double>(2,1)-R.at<double>(1,2))/s;q[1]=(R.at<double>(0,2)-R.at<double>(2,0))/s;q[2]=(R.at<double>(1,0)-R.at<double>(0,1))/s;}else if(R.at<double>(0,0)>R.at<double>(1,1)&&R.at<double>(0,0)>R.at<double>(2,2)){double s=std::sqrt(1+R.at<double>(0,0)-R.at<double>(1,1)-R.at<double>(2,2))*2;q[3]=(R.at<double>(2,1)-R.at<double>(1,2))/s;q[0]=0.25*s;q[1]=(R.at<double>(0,1)+R.at<double>(1,0))/s;q[2]=(R.at<double>(0,2)+R.at<double>(2,0))/s;}else if(R.at<double>(1,1)>R.at<double>(2,2)){double s=std::sqrt(1+R.at<double>(1,1)-R.at<double>(0,0)-R.at<double>(2,2))*2;q[3]=(R.at<double>(0,2)-R.at<double>(2,0))/s;q[0]=(R.at<double>(0,1)+R.at<double>(1,0))/s;q[1]=0.25*s;q[2]=(R.at<double>(1,2)+R.at<double>(2,1))/s;}else{double s=std::sqrt(1+R.at<double>(2,2)-R.at<double>(0,0)-R.at<double>(1,1))*2;q[3]=(R.at<double>(1,0)-R.at<double>(0,1))/s;q[0]=(R.at<double>(0,2)+R.at<double>(2,0))/s;q[1]=(R.at<double>(1,2)+R.at<double>(2,1))/s;q[2]=0.25*s;}}
struct Frame { long long ts; std::string path; };
struct Edge { int i,j; cv::Mat R; int inl; double ang; double w0; };
int main(int argc,char** argv){
  if(argc<3){std::fprintf(stderr,"usage: %s fixture outdir [lags=2,4,6] [nfeat=800] [fbMax=0.8] [minInl=30] [ransac=1.5] [maxAng=45] [sweeps=300] [huberDeg=1.0]\n",argv[0]);return 2;}
  std::string fxdir=argv[1],outdir=argv[2];
  std::vector<int> lags; for(auto&t:split(argc>3?argv[3]:"2,4,6",',')) lags.push_back(std::atoi(t.c_str()));
  int nfeat=argc>4?std::atoi(argv[4]):800, fbMax=argc>5?std::atof(argv[5]):0.8, minInl=argc>6?std::atoi(argv[6]):30; double rth=argc>7?std::atof(argv[7]):1.5, maxAng=argc>8?std::atof(argv[8]):45.0; int sweeps=argc>9?std::atoi(argv[9]):300; double huber=argc>10?std::atof(argv[10]):1.0; double gateDeg=argc>11?std::atof(argv[11]):0.0; int rotMode=argc>12?std::atoi(argv[12]):0;
  // task-66: edge-level gyro-angle normalization: R' = Exp(Log(R) * clamp(ga/a, rmin, rmax)); normMode 1=on; minAngleDeg skips tiny-angle edges.
  int normMode=argc>13?std::atoi(argv[13]):0; double normRmin=argc>14?std::atof(argv[14]):0.33, normRmax=argc>15?std::atof(argv[15]):3.0, normMinAngleDeg=argc>16?std::atof(argv[16]):0.0;
  std::ifstream mf(fxdir+"/meta.json"); std::stringstream mb; mb<<mf.rdbuf(); std::string meta=mb.str();
  std::ifstream cf(fxdir+"/frames.csv"); std::string line; std::getline(cf,line); auto hh=split(line,','); int iFile=-1,iTs=-1; for(size_t i=0;i<hh.size();i++){if(hh[i]=="filename")iFile=(int)i;if(hh[i]=="sensor_timestamp_ns")iTs=(int)i;}
  std::vector<Frame> frames; while(std::getline(cf,line)){if(line.empty())continue;auto c=split(line,',');if((int)c.size()<=std::max(iFile,iTs))continue;Frame f;f.ts=std::stoll(c[iTs]);f.path=fxdir+"/"+c[iFile];frames.push_back(f);}
  // gyro (long format) for magnitude sanity gating only (no axis / td info used)
  std::ifstream imf(fxdir+"/imu.csv"); std::string iline; std::getline(imf,iline); auto ih=split(iline,','); int iIt=-1,iIs=-1,ix=-1,iy=-1,iz=-1; for(size_t i=0;i<ih.size();i++){ if(ih[i]=="timestamp_ns")iIt=(int)i; if(ih[i]=="sensor")iIs=(int)i; if(ih[i]=="x")ix=(int)i; if(ih[i]=="y")iy=(int)i; if(ih[i]=="z")iz=(int)i; }
  std::vector<long long> gt; std::vector<cv::Vec3d> gv;
  while(std::getline(imf,iline)){ if(iline.empty())continue; auto c=split(iline,','); if((int)c.size()<=std::max(iIt,std::max(iIs,std::max(ix,std::max(iy,iz)))))continue; if(c[iIs]!="gyro")continue; gt.push_back(std::stoll(c[iIt])); gv.push_back(cv::Vec3d(std::stod(c[ix]),std::stod(c[iy]),std::stod(c[iz]))); }
  cv::Vec3d gbias(0,0,0); if(gt.size()>20){ double dt=0; for(size_t i=1;i<gt.size();i++) dt+=(gt[i]-gt[i-1]); dt/=1e-9*(gt.size()-1); int nw=std::max(5,(int)std::round(1.0/dt)); double best=1e99; for(size_t a=0;a+nw<gv.size();a+=std::max(1,nw/4)){ cv::Vec3d m(0,0,0); double sc=0; for(int k=0;k<nw;k++) m+=gv[a+k]; m*=1.0/nw; for(int k=0;k<nw;k++){ cv::Vec3d d=gv[a+k]-m; sc+=d.dot(d); } if(sc<best){best=sc;gbias=m;} } }
  std::vector<cv::Vec3d> gcum(gv.size()); cv::Vec3d gacc(0,0,0); for(size_t i=0;i<gv.size();i++){ if(i>0){ double dtt=(gt[i]-gt[i-1])*1e-9; gacc+=((gv[i]-gbias)+(gv[i-1]-gbias))*0.5*dtt; } gcum[i]=gacc; }
  auto gyroAngleDeg=[&](long long ta,long long tb)->double{ if(gt.size()<2)return -1; if(tb<ta)std::swap(ta,tb); auto ita=std::lower_bound(gt.begin(),gt.end(),ta), itb=std::lower_bound(gt.begin(),gt.end(),tb); int ia=std::max(0,std::min((int)gv.size()-1,(int)(ita-gt.begin()))); int ib=std::max(0,std::min((int)gv.size()-1,(int)(itb-gt.begin()))); cv::Vec3d d=gcum[ib]-gcum[ia]; return std::sqrt(d.dot(d))*180.0/CV_PI; };
  double fx=jnum(meta,"fx",390.34382978723403),fy=jnum(meta,"fy",457.296),cx=jnum(meta,"cx",312.5234042553191),cy=jnum(meta,"cy",248.375);
  auto Dv=jarr(meta,"distortion_coeffs"); if(Dv.size()<4)Dv={-0.28340811,0.07395907,0.00019359,1.76187114e-05,0.0};
  cv::Mat Km=(cv::Mat_<double>(3,3)<<fx,0,cx,0,fy,cy,0,0,1); cv::Mat D((int)Dv.size(),1,CV_64F); for(size_t i=0;i<Dv.size();i++)D.at<double>((int)i,0)=Dv[i];
  int N=(int)frames.size(); auto t0=std::chrono::steady_clock::now();
  std::vector<cv::Mat> grays(N); for(int i=0;i<N;i++) grays[i]=cv::imread(frames[i].path,cv::IMREAD_GRAYSCALE);
  auto t1=std::chrono::steady_clock::now(); double readMs=std::chrono::duration<double,std::milli>(t1-t0).count();
  cv::Ptr<cv::ORB> orb=cv::ORB::create(nfeat,1.2f,8,19,0,2,cv::ORB::HARRIS_SCORE,31,20);
  std::vector<std::vector<cv::Point2f>> pts(N);
  for(int i=0;i<N;i++){ std::vector<cv::KeyPoint> kp; orb->detect(grays[i],kp); for(auto&k:kp) pts[i].push_back(k.pt); if(pts[i].size()<30){ std::vector<cv::Point2f> gf; cv::goodFeaturesToTrack(grays[i],gf,std::max(200,nfeat),0.01,8); pts[i]=gf; } }
  auto t2=std::chrono::steady_clock::now(); double detMs=std::chrono::duration<double,std::milli>(t2-t1).count();
  std::vector<Edge> edges; int att=0,fKlt=0; double inlSum=0,angSum=0; int nLags=(int)lags.size(); int fGate=0; double gateDiffSum=0; int gateCnt=0;
  int normCnt=0, normSkip=0; double normScaleSum=0, normScaleMin=1e9, normScaleMax=-1e9, normGaSum=0;
  cv::TermCriteria tc(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,0.01);
  for(int i=0;i<N;i++){
    if(pts[i].size()<30) continue;
    for(int L: lags){ int j=i+L; if(j>=N) continue; att++;
      std::vector<cv::Point2f> p2, p1b; std::vector<uchar> st, st2; std::vector<float> err, err2;
      cv::calcOpticalFlowPyrLK(grays[i],grays[j],pts[i],p2,st,err,cv::Size(21,21),4,tc,0,0.001);
      cv::calcOpticalFlowPyrLK(grays[j],grays[i],p2,p1b,st2,err2,cv::Size(21,21),4,tc,0,0.001);
      std::vector<cv::Point2f> q1,q2;
      int cSt=0,cFb=0,cEr=0;
      for(size_t k=0;k<pts[i].size();k++){ if(!st[k]||!st2[k]) continue; cSt++; double fb=cv::norm(p1b[k]-pts[i][k]); if(fb<=fbMax) cFb++; if(err[k]<=50.f) cEr++; if(fb>fbMax) continue; if(err[k]>50.f) continue; q1.push_back(pts[i][k]); q2.push_back(p2[k]); }
      if(i==0 || i==200){ std::printf("DBG i=%d L=%d pts=%zu st=%d fb<=%.1f=%d err<=50=%d kept=%zu\n", i, L, pts[i].size(), cSt, fbMax, cFb, cEr, q1.size()); }
      if((int)q1.size()<30){ fKlt++; continue; }
      cv::undistortPoints(q1,q1,Km,D,cv::noArray(),Km); cv::undistortPoints(q2,q2,Km,D,cv::noArray(),Km);
      cv::Mat R,t,mask,bestR; int best=-1;
      if(rotMode==1){ // homography -> polar rotation R ≈ polar(K^-1 H K); maps frame i -> j (X2=R X1)
        cv::Mat Hm=cv::findHomography(q1,q2,cv::RANSAC,2.5,mask); if(!Hm.empty()){ int in=cv::countNonZero(mask); cv::Mat M=Km.inv()*Hm*Km; cv::SVD svd(M); cv::Mat U=svd.u,Vt=svd.vt; cv::Mat Rc=U*Vt; double det=cv::determinant(Rc); if(det<0){ cv::Mat Dm=cv::Mat::eye(3,3,CV_64F); Dm.at<double>(2,2)=-1; Rc=U*Dm*Vt; } if(in>best){best=in;bestR=Rc.clone();} } }
      else { for(double th:{rth,rth*1.8}){ cv::Mat E=cv::findEssentialMat(q1,q2,Km,cv::RANSAC,0.999,th,mask); if(E.empty()||E.rows!=3||E.cols!=3)continue; cv::Mat Rc,tc2; int in=cv::recoverPose(E,q1,q2,Km,Rc,tc2,mask); if(in>best){best=in;bestR=Rc.clone();} } }
      if(best<minInl) continue; double a=ang(bestR); if(a>maxAng) continue;
      if(gateDeg>0){ double ga=gyroAngleDeg(frames[i].ts, frames[j].ts); double ad=std::abs(a-ga); gateDiffSum+=ad; gateCnt++; if(ga>0 && ad>gateDeg){ fGate++; continue; } }
      double aUse=a;
      if(normMode>0){
        double ga=gyroAngleDeg(frames[i].ts, frames[j].ts);
        if(ga>0 && a>=normMinAngleDeg && a>1e-4){
          double ratio=std::max(normRmin,std::min(normRmax, ga/a));
          cv::Mat rv; cv::Rodrigues(bestR, rv); rv*=ratio; cv::Mat Rn; cv::Rodrigues(rv, Rn);
          bestR=Rn; aUse=ang(bestR);
          normCnt++; normScaleSum+=ratio; normScaleMin=std::min(normScaleMin,ratio); normScaleMax=std::max(normScaleMax,ratio); normGaSum+=ga;
        } else normSkip++;
      }
      Edge e; e.i=i; e.j=j; e.R=bestR; e.inl=best; e.ang=aUse; e.w0=std::min(1.0, best/120.0); edges.push_back(e); inlSum+=best; angSum+=aUse;
    }
  }
  auto t3=std::chrono::steady_clock::now(); double kltMs=std::chrono::duration<double,std::milli>(t3-t2).count();
  // BFS init over multi-lag graph
  std::vector<cv::Mat> R(N); std::vector<char> known(N,0); std::vector<std::vector<int>> adj(N);
  for(int ei=0;ei<(int)edges.size();ei++){ adj[edges[ei].i].push_back(ei); adj[edges[ei].j].push_back(ei); }
  if(N>0){ R[0]=cv::Mat::eye(3,3,CV_64F); known[0]=1; std::vector<int> q; q.push_back(0);
    for(size_t qi=0;qi<q.size();qi++){ int u=q[qi]; for(int ei:adj[u]){ auto&e=edges[ei]; int v=-1; if(e.i==u&&!known[e.j]) v=e.j; else if(e.j==u&&!known[e.i]) v=e.i; if(v<0) continue; if(v==e.j) R[v]=R[e.i]*e.R.t(); else R[v]=R[e.j]*e.R; known[v]=1; q.push_back(v); } }
  }
  for(int i=1;i<N;i++) if(!known[i]&&known[i-1]){ R[i]=R[i-1].clone(); known[i]=1; }
  auto edgeResid=[&](const Edge&e){ cv::Mat pred=R[e.i]*e.R.t(); cv::Vec3d er=Log(pred.t()*R[e.j]); return std::sqrt(er.dot(er))*180.0/CV_PI; };
  std::vector<char> active(edges.size(),1); double finRes=0; int finCnt=0;
  for(int stage=0; stage<3; stage++){
    for(int sw=0; sw<sweeps/3; sw++){
      for(int ei=0; ei<(int)edges.size(); ei++){ if(!active[ei]) continue; auto&e=edges[ei]; cv::Mat pred=R[e.i]*e.R.t(); cv::Vec3d er=Log(pred.t()*R[e.j]); double angR=std::sqrt(er.dot(er)); double hw=(angR*180.0/CV_PI<=huber)?1.0:huber/(angR*180.0/CV_PI); if(angR>0.5){ double s=0.5/angR; er*=s; } else er*=0.5; double w=e.w0*hw*0.6; cv::Mat aMat=(e.R*vecToMat(er))*w; cv::Vec3d a(aMat.at<double>(0,0),aMat.at<double>(1,0),aMat.at<double>(2,0)); cv::Vec3d b(-er[0]*w,-er[1]*w,-er[2]*w); if(e.i!=0) R[e.i]=R[e.i]*Exp(a); if(e.j!=0) R[e.j]=R[e.j]*Exp(b); }
    }
    std::vector<double> rv; for(int ei=0;ei<(int)edges.size();ei++) if(active[ei]) rv.push_back(edgeResid(edges[ei])); std::sort(rv.begin(),rv.end()); double med=rv.empty()?0:rv[rv.size()/2]; double thr=std::max(1.5, 3.0*med);
    for(int ei=0;ei<(int)edges.size();ei++) if(active[ei] && edgeResid(edges[ei])>thr) active[ei]=0;
    std::printf("stage %d: active=%d medEdgeRes=%.3f thr=%.2f\n", stage, (int)std::count(active.begin(),active.end(),1), med, thr);
  }
  finRes=0;finCnt=0; for(int ei=0;ei<(int)edges.size();ei++) if(active[ei]){finRes+=edgeResid(edges[ei]);finCnt++;} finRes/=std::max(1,finCnt);
  auto t4=std::chrono::steady_clock::now(); double avgMs=std::chrono::duration<double,std::milli>(t4-t3).count();
  std::string fn=outdir+"/traj_klt.txt"; std::ofstream f(fn); f.setf(std::ios::fixed); f.precision(9);
  f<<"# klt_relrot_avg (task-66 norm): lags="<<(argc>3?argv[3]:"2,4,6")<<" normMode="<<normMode<<" clamp=["<<normRmin<<","<<normRmax<<"] minAngleDeg="<<normMinAngleDeg<<" gate="<<gateDeg<<"; t=0; T_wc\n";
  int rows=0; for(int i=0;i<N;i++){ if(!known[i]) continue; double q[4]; qyzw(R[i],q); f<<(double)frames[i].ts/1e9<<" 0.000000000 0.000000000 0.000000000 "<<q[0]<<" "<<q[1]<<" "<<q[2]<<" "<<q[3]<<"\n"; rows++; }
  std::printf("KLT lags=%s N=%d feat=%d edges=%d att=%d failKlt=%d fGate=%d gateCnt=%d avgGateDiff=%.3f normMode=%d normCnt=%d normSkip=%d normScaleMean=%.3f normScaleMin=%.3f normScaleMax=%.3f normGaMean=%.3f rows=%d readMs=%.0f detMs=%.0f kltMs=%.0f avgMs=%.0f totalMs=%.0f avgInl=%.0f avgAng=%.2f edgeRes=%.3f active=%d\n", (argc>3?argv[3]:"2,4,6"),N,nfeat,(int)edges.size(),att,fKlt,fGate,gateCnt,gateDiffSum/std::max(1,gateCnt),normMode,normCnt,normSkip,normScaleSum/std::max(1,normCnt),normScaleMin==1e9?0.0:normScaleMin,normScaleMax<0?0.0:normScaleMax,normGaSum/std::max(1,normCnt),rows,readMs,detMs,kltMs,avgMs,readMs+detMs+kltMs+avgMs,inlSum/std::max(1,(int)edges.size()),angSum/std::max(1,(int)edges.size()),finRes,(int)std::count(active.begin(),active.end(),1));
  return 0;
}
