// v12.0.0 on-device KLT + essential relative-rotation trajectory frontend (JNI, OpenCV; pure vision, no IMU, no GT).
// task-63 / v14 optional patch: gyro-magnitude edge gate (same definition as host prototype
// klt_relrot_avg.cpp: |angle(R_ess) - |int(gyro-bias)| over [frame_i, frame_j]| <= gateDeg degrees;
// static bias = mean of lowest-variance 1 s window; gateDeg=0 disables). New JNI: nativeSetFrameTs /
// nativeSetGyro (called from Java before nativeFinish); default OFF unless nativeSetGyro(..., gateDeg>0).
// Pipeline (same as host prototype klt_relrot_avg.cpp which gave R_err~0.99 deg / td err ~1.5ms / split 0.66 deg / resid 0.48 deg / CI 44ms):
//   for each decoded gray frame: ORB corner detection (detect only; no descriptors) -> KLT direct tracking to i+lag (lag 1,2,4 frames)
//   with forward-backward check + essential RANSAC (2 thresholds) + recoverPose -> R_rel (cam_j <- cam_i) -> multi-lag edge list.
//   finish: BFS chain init -> robust SO(3) rotation averaging (Huber + 3 outlier-rejection stages) -> R_wc for all frames (gauge frame 0 = I; t=0).
// Returns per-frame R_wc (row-major) to Java; Java writes standard TUM (T_wc, timestamp_sec) and feeds C++ B10 hand-eye JNI.
// NOTE: t is not estimated (rotation-only); no IMU used in this frontend.
#include <jni.h>
#include <android/log.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#define KLT_TAG "KltRelRotNative"
#define KLOGI(...) __android_log_print(ANDROID_LOG_INFO, KLT_TAG, __VA_ARGS__)
#define KLOGE(...) __android_log_print(ANDROID_LOG_ERROR, KLT_TAG, __VA_ARGS__)

namespace {
static cv::Mat vecToMat(const cv::Vec3d& v) { cv::Mat m(3,1,CV_64F); m.at<double>(0,0)=v[0]; m.at<double>(1,0)=v[1]; m.at<double>(2,0)=v[2]; return m; }
static cv::Mat Exp(const cv::Vec3d& w) { cv::Mat R; cv::Rodrigues(vecToMat(w), R); return R; }
static cv::Vec3d Log(const cv::Mat& R) { cv::Mat r; cv::Rodrigues(R, r); return cv::Vec3d(r.at<double>(0), r.at<double>(1), r.at<double>(2)); }
static double angDeg(const cv::Mat& R) { double tr=R.at<double>(0,0)+R.at<double>(1,1)+R.at<double>(2,2); return std::acos(std::max(-1.0,std::min(1.0,(tr-1)*0.5)))*180.0/CV_PI; }

struct Edge { int i, j; cv::Mat R; int inl; double ang; double w0; };
struct KltHandle {
  int w=0, h=0; double fx=0, fy=0, cx=0, cy=0; cv::Mat K, D;
  std::vector<int> lags; int maxLag=0;
  int nfeat=800; double fbMax=2.0; int win=21, maxLevel=4; double ransac=1.5, minInl=25, maxAng=45.0; int sweeps=300; double huber=1.0;
  cv::Ptr<cv::ORB> orb;
  int ringSize=0;
  std::vector<cv::Mat> grayRing;
  std::vector<std::vector<cv::Point2f>> ptsRing;
  std::vector<Edge> edges;
  int N=0; long long attempts=0, failKlt=0, failEss=0, failAng=0; double inlSum=0, angSum=0; double detMs=0, kltMs=0;
  // task-63 gyro magnitude gate state (default OFF: gateDeg<=0 or gyro not set)
  std::vector<long long> frameTsNs;     // frame sensor_timestamp ns (nativeSetFrameTs)
  std::vector<double> gyroT;            // gyro timestamps, seconds (nativeSetGyro)
  std::vector<cv::Vec3d> gyroVals;      // raw gyro rad/s
  std::vector<cv::Vec3d> gyroCum;       // cumulative bias-corrected gyro integral (rad), for gate only
  double gateDeg=0.0; double gyroBias[3]={0,0,0}; bool gyroReady=false;
  long long gateCount=0, failGate=0; double gateDiffSum=0.0;
  std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now(); double totalMs=0;
  bool finished=false; int activeEdges=0; double edgeResInit=0, edgeResFinal=0; int rowsOut=0;
  std::vector<cv::Mat> Rfinal; std::vector<char> known;
  std::string statsJson;
};
static void deleteHandle(KltHandle* h) { if (h) delete h; }

static cv::Mat startGray(const KltHandle* h) { return cv::Mat(h->h, h->w, CV_8UC1); }

// task-63: precompute static gyro bias + cumulative integral for the magnitude-only gate.
// Identical definition to host klt_relrot_avg.cpp (only |gyro angle| used; no axes/td info):
//   bias = mean of the lowest-variance 1-second sliding window (step nw/4);
//   gcum[i] = trapezoid integral of (gyro - bias) over time; gateAngle = |gcum[ib]-gcum[ia]| in deg,
//   ia/ib = lower_bound(gyroT, frame_ts_sec) (same endpoints as host prototype).
static void buildGyroGate(KltHandle* h) {
  h->gyroReady = false; h->gyroCum.clear();
  const size_t ng = h->gyroT.size();
  if (ng < 20 || h->gyroVals.size() != ng) return;
  // Ensure ascending time (Android imu.csv gyro rows are ordered; sort defensively if not).
  bool sorted = true;
  for (size_t i=1;i<ng;i++) if (h->gyroT[i] < h->gyroT[i-1]) { sorted=false; break; }
  if (!sorted) {
    std::vector<std::pair<double,cv::Vec3d>> v; v.reserve(ng);
    for (size_t i=0;i<ng;i++) v.emplace_back(h->gyroT[i], h->gyroVals[i]);
    std::sort(v.begin(), v.end(), [](const std::pair<double,cv::Vec3d>& a, const std::pair<double,cv::Vec3d>& b){ return a.first<b.first; });
    for (size_t i=0;i<ng;i++) { h->gyroT[i]=v[i].first; h->gyroVals[i]=v[i].second; }
  }
  double dt=0.0;
  for (size_t i=1;i<ng;i++) dt += (h->gyroT[i]-h->gyroT[i-1]);
  dt /= std::max<size_t>(1, ng-1);
  int nw = std::max(5, (int)std::round(1.0/std::max(1e-6,dt)));
  nw = std::min(nw, (int)ng);
  double best=1e99; cv::Vec3d bias(0,0,0);
  const int step = std::max(1, nw/4);
  for (size_t a=0; a+(size_t)nw<ng; a+=(size_t)step) {
    cv::Vec3d m(0,0,0); for (int k=0;k<nw;k++) m += h->gyroVals[a+k]; m *= 1.0/nw;
    double sc=0; for (int k=0;k<nw;k++) { cv::Vec3d d=h->gyroVals[a+k]-m; sc += d.dot(d); }
    if (sc < best) { best=sc; bias=m; }
  }
  h->gyroBias[0]=bias[0]; h->gyroBias[1]=bias[1]; h->gyroBias[2]=bias[2];
  h->gyroCum.assign(ng, cv::Vec3d(0,0,0));
  cv::Vec3d acc(0,0,0);
  for (size_t i=1;i<ng;i++) { double dtt=(h->gyroT[i]-h->gyroT[i-1]); acc += ((h->gyroVals[i]-bias)+(h->gyroVals[i-1]-bias))*0.5*dtt; h->gyroCum[i]=acc; }
  h->gyroReady = true;
}

// gyro integrated angle magnitude (deg) over [taNs, tbNs]; -1 if gyro unavailable.
static double gyroAngleDeg(const KltHandle* h, long long taNs, long long tbNs) {
  if (!h->gyroReady || h->gyroCum.size()<2) return -1.0;
  if (tbNs < taNs) std::swap(taNs, tbNs);
  const double ta = taNs*1e-9, tb = tbNs*1e-9;
  auto ita = std::lower_bound(h->gyroT.begin(), h->gyroT.end(), ta);
  auto itb = std::lower_bound(h->gyroT.begin(), h->gyroT.end(), tb);
  int ia = std::max(0, std::min((int)h->gyroCum.size()-1, (int)(ita-h->gyroT.begin())));
  int ib = std::max(0, std::min((int)h->gyroCum.size()-1, (int)(itb-h->gyroT.begin())));
  cv::Vec3d d = h->gyroCum[ib] - h->gyroCum[ia];
  return std::sqrt(d.dot(d))*180.0/CV_PI;
}

static void finishAveraging(KltHandle* h, double t0ms) {
  int N = h->N;
  std::vector<cv::Mat> R(N); std::vector<char> known(N,0); std::vector<std::vector<int>> adj(N);
  for (int ei=0; ei<(int)h->edges.size(); ei++) { adj[h->edges[ei].i].push_back(ei); adj[h->edges[ei].j].push_back(ei); }
  if (N > 0 && !h->edges.empty()) {
    R[0] = cv::Mat::eye(3,3,CV_64F); known[0]=1; std::vector<int> q; q.push_back(0);
    for (size_t qi=0; qi<q.size(); qi++) { int u=q[qi]; for (int ei: adj[u]) { Edge& e=h->edges[ei]; int v=-1; if (e.i==u && !known[e.j]) v=e.j; else if (e.j==u && !known[e.i]) v=e.i; if (v<0) continue; if (v==e.j) R[v]=R[e.i]*e.R.t(); else R[v]=R[e.j]*e.R; known[v]=1; q.push_back(v); } }
    for (int i=1;i<N;i++) if (!known[i] && known[i-1]) { R[i]=R[i-1].clone(); known[i]=1; }
  } else { for (int i=0;i<N;i++) { R[i]=cv::Mat::eye(3,3,CV_64F); known[i]=1; } }
  auto edgeResid=[&](const Edge&e)->double { cv::Mat pred=R[e.i]*e.R.t(); cv::Vec3d er=Log(pred.t()*R[e.j]); return std::sqrt(er.dot(er))*180.0/CV_PI; };
  double initSum=0; int initCnt=0; for (auto&e:h->edges){ initSum+=edgeResid(e); initCnt++; } h->edgeResInit = initSum/std::max(1,initCnt);
  std::vector<char> active(h->edges.size(),1);
  for (int stage=0; stage<3; stage++) {
    int nsw = std::max(1, h->sweeps/3);
    for (int sw=0; sw<nsw; sw++) {
      for (int ei=0; ei<(int)h->edges.size(); ei++) { if (!active[ei]) continue; Edge& e=h->edges[ei]; cv::Mat pred=R[e.i]*e.R.t(); cv::Vec3d er=Log(pred.t()*R[e.j]); double angR=std::sqrt(er.dot(er)); double angd=angR*180.0/CV_PI; double hw=(angd<=h->huber)?1.0:h->huber/std::max(1e-9,angd); if (angR>0.5) { double s=0.5/angR; er*=s; } else er*=0.5; double w=e.w0*hw*0.6; cv::Mat aMat=(e.R*vecToMat(er))*w; cv::Vec3d a(aMat.at<double>(0,0),aMat.at<double>(1,0),aMat.at<double>(2,0)); cv::Vec3d b(-er[0]*w,-er[1]*w,-er[2]*w); if (e.i!=0) R[e.i]=R[e.i]*Exp(a); if (e.j!=0) R[e.j]=R[e.j]*Exp(b); }
    }
    std::vector<double> rv; for (int ei=0; ei<(int)h->edges.size(); ei++) if (active[ei]) rv.push_back(edgeResid(h->edges[ei])); std::sort(rv.begin(),rv.end()); double med=rv.empty()?0:rv[rv.size()/2]; double thr=std::max(1.5,3.0*med);
    for (int ei=0; ei<(int)h->edges.size(); ei++) if (active[ei] && edgeResid(h->edges[ei])>thr) active[ei]=0;
  }
  double finSum=0; int finCnt=0, act=0; for (int ei=0; ei<(int)h->edges.size(); ei++) if (active[ei]) { finSum+=edgeResid(h->edges[ei]); finCnt++; act++; }
  h->edgeResFinal=finSum/std::max(1,finCnt); h->activeEdges=act; h->Rfinal=R; h->known=known; h->finished=true;
  auto t1=std::chrono::steady_clock::now(); double totalMs=std::chrono::duration<double,std::milli>(t1-h->t0).count(); h->totalMs=totalMs;
  std::ostringstream os; os.setf(std::ios::fixed); os.precision(4);
  os << "{\"frontend\":\"klt_relrot\",\"frames\":" << h->N << ",\"lags\":[";
  for (size_t i=0;i<h->lags.size();i++) { if (i) os<<","; os<<h->lags[i]; }
  os << "],\"nfeat\":" << h->nfeat << ",\"fb_max_px\":" << h->fbMax << ",\"win\":" << h->win << ",\"max_level\":" << h->maxLevel
     << ",\"ransac_px\":" << h->ransac << ",\"min_inliers\":" << h->minInl << ",\"max_angle_deg\":" << h->maxAng << ",\"sweeps\":" << h->sweeps << ",\"huber_deg\":" << h->huber
     << ",\"attempts\":" << h->attempts << ",\"edges\":" << h->edges.size() << ",\"active_edges\":" << h->activeEdges
     << ",\"fail_klt\":" << h->failKlt << ",\"fail_essential\":" << h->failEss << ",\"fail_angle\":" << h->failAng
     << ",\"gate_deg\":" << h->gateDeg << ",\"gate_enabled\":" << ((h->gateDeg>0.0 && h->gyroReady)?1:0)
     << ",\"gyro_ready\":" << (h->gyroReady?1:0) << ",\"gate_candidates\":" << h->gateCount
     << ",\"gate_rejected\":" << h->failGate << ",\"gate_mean_abs_diff_deg\":" << (h->gateDiffSum/std::max<long long>(1,h->gateCount))
     << ",\"avg_inliers\":" << (h->inlSum/std::max(1,(int)h->edges.size())) << ",\"avg_angle_deg\":" << (h->angSum/std::max(1,(int)h->edges.size()))
     << ",\"edge_residual_init_deg\":" << h->edgeResInit << ",\"edge_residual_final_deg\":" << h->edgeResFinal
     << ",\"rows\":" << h->rowsOut << ",\"detect_ms\":" << h->detMs << ",\"klt_match_ms\":" << h->kltMs << ",\"total_ms\":" << h->totalMs << "}";
  h->statsJson=os.str();
}
} // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeCreate(
    JNIEnv* env, jclass, jint w, jint h, jdouble fx, jdouble fy, jdouble cx, jdouble cy,
    jdoubleArray jdist, jintArray jlags, jint nfeat, jdouble fbMax, jint win, jint maxLevel,
    jdouble ransac, jdouble minInl, jdouble maxAng, jint sweeps, jdouble huber) {
  try {
    if (w <= 0 || h <= 0 || fx <= 0 || fy <= 0 || jlags == nullptr) return 0;
    KltHandle* kh = new KltHandle();
    kh->w=w; kh->h=h; kh->fx=fx; kh->fy=fy; kh->cx=cx; kh->cy=cy;
    kh->K=(cv::Mat_<double>(3,3)<<fx,0,cx,0,fy,cy,0,0,1);
    int dn = jdist ? env->GetArrayLength(jdist) : 0; std::vector<double> dv(dn); if (dn>0) env->GetDoubleArrayRegion(jdist,0,dn,dv.data());
    kh->D=cv::Mat(std::max(1,dn),1,CV_64F); for (int i=0;i<dn;i++) kh->D.at<double>(i,0)=dv[i];
    int ln = env->GetArrayLength(jlags); std::vector<int> lv(ln); if (ln>0) env->GetIntArrayRegion(jlags,0,ln,lv.data());
    for (int L: lv) { if (L>0) { kh->lags.push_back(L); kh->maxLag=std::max(kh->maxLag,L); } }
    if (kh->lags.empty()) { delete kh; return 0; }
    kh->nfeat=nfeat>0?nfeat:800; kh->fbMax=fbMax; kh->win=win>0?win:21; kh->maxLevel=maxLevel; kh->ransac=ransac; kh->minInl=minInl; kh->maxAng=maxAng; kh->sweeps=sweeps>0?sweeps:300; kh->huber=huber;
    kh->orb=cv::ORB::create(kh->nfeat,1.2f,8,19,0,2,cv::ORB::HARRIS_SCORE,31,20);
    kh->ringSize=kh->maxLag+1; kh->grayRing.resize(kh->ringSize); kh->ptsRing.resize(kh->ringSize);
    return reinterpret_cast<jlong>(kh);
  } catch (const std::exception& e) { KLOGE("nativeCreate fail: %s", e.what()); return 0; }
}

JNIEXPORT jfloatArray JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeStep(
    JNIEnv* env, jclass, jlong handle, jbyteArray jgray, jint idx) {
  KltHandle* kh = reinterpret_cast<KltHandle*>(handle);
  jfloatArray jout = env->NewFloatArray(6); if (kh == nullptr) return jout;
  float outv[6] = {0,0,0,0,0,(float)kh->edges.size()};
  try {
    if (env->GetArrayLength(jgray) < kh->w*kh->h) return jout;
    cv::Mat cur = startGray(kh); env->GetByteArrayRegion(jgray,0,kh->w*kh->h,reinterpret_cast<jbyte*>(cur.data));
    kh->N = std::max(kh->N, idx+1);
    auto td0=std::chrono::steady_clock::now();
    std::vector<cv::KeyPoint> kp; kh->orb->detect(cur,kp); std::vector<cv::Point2f> pts; pts.reserve(kp.size()); for (auto&k:kp) pts.push_back(k.pt);
    if ((int)pts.size() < 30) { std::vector<cv::Point2f> gf; cv::goodFeaturesToTrack(cur,gf,std::max(200,kh->nfeat),0.01,8); pts=gf; }
    kh->detMs += std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-td0).count();
    int slot = idx % kh->ringSize; kh->grayRing[slot] = cur; kh->ptsRing[slot] = pts;
    if ((int)pts.size() < 30) return jout;
    cv::TermCriteria tc(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,0.01);
    auto tk0=std::chrono::steady_clock::now();
    for (int L: kh->lags) {
      int i = idx - L; if (i < 0) continue;
      int islot = i % kh->ringSize; cv::Mat gi = kh->grayRing[islot]; auto& p0 = kh->ptsRing[islot];
      if (gi.empty() || (int)p0.size() < 30) continue;
      kh->attempts++;
      std::vector<cv::Point2f> p2, p1b; std::vector<uchar> st, st2; std::vector<float> err, err2;
      cv::calcOpticalFlowPyrLK(gi, cur, p0, p2, st, err, cv::Size(kh->win,kh->win), kh->maxLevel, tc, 0, 0.001);
      cv::calcOpticalFlowPyrLK(cur, gi, p2, p1b, st2, err2, cv::Size(kh->win,kh->win), kh->maxLevel, tc, 0, 0.001);
      std::vector<cv::Point2f> q1, q2; q1.reserve(p0.size()); q2.reserve(p0.size());
      for (size_t k=0;k<p0.size();k++) { if (!st[k]||!st2[k]) continue; if (cv::norm(p1b[k]-p0[k])>kh->fbMax) continue; if (err[k]>50.f) continue; q1.push_back(p0[k]); q2.push_back(p2[k]); }
      if ((int)q1.size() < 30) { kh->failKlt++; continue; }
      cv::undistortPoints(q1,q1,kh->K,kh->D,cv::noArray(),kh->K); cv::undistortPoints(q2,q2,kh->K,kh->D,cv::noArray(),kh->K);
      cv::Mat R,t,mask,bestR; int best=-1;
      for (double th: {kh->ransac, kh->ransac*1.8}) { cv::Mat E=cv::findEssentialMat(q1,q2,kh->K,cv::RANSAC,0.999,th,mask); if (E.empty()||E.rows!=3||E.cols!=3) continue; cv::Mat Rc,tc2; int in=cv::recoverPose(E,q1,q2,kh->K,Rc,tc2,mask); if (in>best) { best=in; bestR=Rc.clone(); } }
      if (best < kh->minInl) { kh->failEss++; continue; }
      double a=angDeg(bestR); if (a>kh->maxAng) { kh->failAng++; continue; }
      // task-63: gyro magnitude gate (host prototype definition).  Reject this edge when
      // |angle(R_ess) - |gyro integrated angle over [frame_i, frame_j]|| > gateDeg degrees.
      // Endpoints = frame sensor timestamps; gyro integral = lower_bound(gyroT, ts) trapezoid, bias-corrected.
      if (kh->gateDeg > 0.0 && kh->gyroReady && idx < (int)kh->frameTsNs.size() && i < (int)kh->frameTsNs.size()) {
        const double ga = gyroAngleDeg(kh, kh->frameTsNs[i], kh->frameTsNs[idx]);
        const double ad = std::fabs(a - ga);
        kh->gateCount++; kh->gateDiffSum += ad;
        if (ga > 0.0 && ad > kh->gateDeg) { kh->failGate++; continue; }
      }
      Edge e; e.i=i; e.j=idx; e.R=bestR; e.inl=best; e.ang=a; e.w0=std::min(1.0,best/120.0); kh->edges.push_back(e); kh->inlSum+=best; kh->angSum+=a;
      outv[1]=1; outv[2]=(float)best; outv[3]=(float)a; outv[4]=(float)L;
    }
    kh->kltMs += std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tk0).count();
    outv[0]=(float)kh->edges.size(); outv[5]=(float)kh->edges.size();
    env->SetFloatArrayRegion(jout,0,6,outv);
    return jout;
  } catch (const std::exception& e) { KLOGE("nativeStep fail: %s", e.what()); return jout; }
}

JNIEXPORT jfloatArray JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeFinish(
    JNIEnv* env, jclass, jlong handle) {
  KltHandle* kh = reinterpret_cast<KltHandle*>(handle); if (kh == nullptr) return env->NewFloatArray(0);
  try {
    if (!kh->finished) finishAveraging(kh, 0);
    int N=kh->N; jfloatArray arr=env->NewFloatArray(3 + N*10); if (arr==nullptr) return arr;
    std::vector<float> v(3 + N*10, 0.f); v[0]=(float)N; v[1]=(float)kh->edges.size(); v[2]=(float)kh->activeEdges;
    int rows=0;
    for (int i=0;i<N;i++) { bool ok = (i<(int)kh->known.size() && kh->known[i] && i<(int)kh->Rfinal.size()); int base=3+i*10; v[base]=ok?1.f:0.f; if (ok) { cv::Mat& R=kh->Rfinal[i]; for (int k=0;k<9;k++) v[base+1+k]=(float)R.at<double>(k/3,k%3); rows++; } }
    kh->rowsOut=rows;
    // recompute stats JSON rows field (cheap)
    { auto pos=kh->statsJson.find("\"rows\":"); if (pos!=std::string::npos) { auto end=kh->statsJson.find(',',pos); if (end!=std::string::npos) kh->statsJson.replace(pos,end-pos,"\"rows\":"+std::to_string(rows)); } }
    env->SetFloatArrayRegion(arr,0,3+N*10,v.data());
    return arr;
  } catch (const std::exception& e) { KLOGE("nativeFinish fail: %s", e.what()); return env->NewFloatArray(0); }
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeStats(JNIEnv* env, jclass, jlong handle) {
  KltHandle* kh = reinterpret_cast<KltHandle*>(handle); std::string s = kh ? kh->statsJson : "{}";
  return env->NewStringUTF(s.c_str());
}

JNIEXPORT void JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeDestroy(JNIEnv* env, jclass, jlong handle) {
  deleteHandle(reinterpret_cast<KltHandle*>(handle));
}

// ---- task-63 (v14 optional): gyro magnitude gate inputs ----
// nativeSetFrameTs: all frame sensor_timestamp_ns in processing order (call once before the step loop).
JNIEXPORT void JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeSetFrameTs(
    JNIEnv* env, jclass, jlong handle, jlongArray jts) {
  KltHandle* kh = reinterpret_cast<KltHandle*>(handle); if (!kh || !jts) return;
  try {
    jsize n = env->GetArrayLength(jts); std::vector<jlong> v(n);
    if (n > 0) env->GetLongArrayRegion(jts, 0, n, v.data());
    kh->frameTsNs.assign(v.begin(), v.end());
  } catch (const std::exception& e) { KLOGE("nativeSetFrameTs fail: %s", e.what()); }
}

// nativeSetGyro: gyro timestamps (seconds, same epoch as frame sensor_timestamp_ns) + raw gyro x/y/z (rad/s)
// + gateDeg in DEGREES (e.g. 25.0 for g25, 10.0 for g10; <=0 disables). Computes static bias/cumulative integral.
// Returns 1 if gyro gate is ready (gate enabled), 0 otherwise.
JNIEXPORT jint JNICALL Java_com_xunjing_slam_KltRelRotNative_nativeSetGyro(
    JNIEnv* env, jclass, jlong handle, jdoubleArray jts, jdoubleArray jgx, jdoubleArray jgy, jdoubleArray jgz, jdouble gateDeg) {
  KltHandle* kh = reinterpret_cast<KltHandle*>(handle); if (!kh || !jts || !jgx || !jgy || !jgz) return 0;
  try {
    jsize n = env->GetArrayLength(jts);
    if (n <= 0 || env->GetArrayLength(jgx) != n || env->GetArrayLength(jgy) != n || env->GetArrayLength(jgz) != n) return 0;
    std::vector<double> ts(n), x(n), y(n), z(n);
    env->GetDoubleArrayRegion(jts, 0, n, ts.data()); env->GetDoubleArrayRegion(jgx, 0, n, x.data());
    env->GetDoubleArrayRegion(jgy, 0, n, y.data()); env->GetDoubleArrayRegion(jgz, 0, n, z.data());
    kh->gyroT = std::move(ts); kh->gyroVals.resize(n);
    for (jsize i=0;i<n;i++) kh->gyroVals[i] = cv::Vec3d(x[i], y[i], z[i]);
    kh->gateDeg = (double)gateDeg;
    buildGyroGate(kh);
    if (kh->gateDeg <= 0.0) kh->gyroReady = false;
    KLOGI("nativeSetGyro: n=%d ready=%d gateDeg=%.2f bias=(%.4f,%.4f,%.4f)", (int)n, kh->gyroReady?1:0, kh->gateDeg, kh->gyroBias[0], kh->gyroBias[1], kh->gyroBias[2]);
    return kh->gyroReady ? 1 : 0;
  } catch (const std::exception& e) { KLOGE("nativeSetGyro fail: %s", e.what()); return 0; }
}

} // extern "C"
