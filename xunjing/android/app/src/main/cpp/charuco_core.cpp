// v24-A: ChArUco calibration core (OpenCV 4.10 Android + 4.2 host compatible).
#include "charuco_core.hpp"

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/core/version.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <vector>

#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <opencv2/objdetect/aruco_board.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#define XJ_CHARUCO_NEW_API 1
#else
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#endif

namespace xunjing {
namespace charuco {

namespace {

int dictId(const std::string& name) {
    if (name == "DICT_4X4_50") return cv::aruco::DICT_4X4_50;
    if (name == "DICT_4X4_100") return cv::aruco::DICT_4X4_100;
    if (name == "DICT_4X4_250") return cv::aruco::DICT_4X4_250;
    if (name == "DICT_4X4_1000") return cv::aruco::DICT_4X4_1000;
    if (name == "DICT_5X5_100") return cv::aruco::DICT_5X5_100;
    if (name == "DICT_5X5_250") return cv::aruco::DICT_5X5_250;
    if (name == "DICT_5X5_1000") return cv::aruco::DICT_5X5_1000;
    if (name == "DICT_6X6_250") return cv::aruco::DICT_6X6_250;
    return cv::aruco::DICT_4X4_100;
}

// Detect charuco corners in a grayscale image.  Returns false + err when no
// usable corners.  `ids` indexes the canonical board chessboard corners.
bool detectInImage(const cv::Mat& gray, const BoardConfig& cfg,
                   std::vector<cv::Point2f>* outCorners, std::vector<int>* outIds,
                   int* nMarkers, std::string* err) {
    outCorners->clear(); outIds->clear(); if (nMarkers) *nMarkers = 0;
    if (gray.empty() || gray.channels() != 1) { *err = "empty_or_non_gray_image"; return false; }
    if (cfg.squaresX < 3 || cfg.squaresY < 3 || cfg.squareLength <= 0 || cfg.markerLength <= 0) {
        *err = "invalid_board_config"; return false;
    }
    const int di = dictId(cfg.dictionary);
    try {
#ifdef XJ_CHARUCO_NEW_API
        cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(di);
        cv::aruco::CharucoBoard board(cv::Size(cfg.squaresX, cfg.squaresY),
                                      cfg.squareLength, cfg.markerLength, dict);
        if (cfg.legacyPattern) board.setLegacyPattern(true);
        cv::aruco::DetectorParameters dp;
        dp.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        dp.adaptiveThreshWinSizeMin = 3;
        dp.adaptiveThreshWinSizeMax = 23;
        dp.adaptiveThreshWinSizeStep = 10;
        dp.minMarkerPerimeterRate = 0.02;
        dp.maxMarkerPerimeterRate = 4.0;
        dp.polygonalApproxAccuracyRate = 0.03;
        dp.minCornerDistanceRate = 0.03;
        dp.minDistanceToBorder = 2;
        cv::aruco::CharucoParameters cp;
        cp.minMarkers = 2;
        cp.tryRefineMarkers = false;
        cv::aruco::CharucoDetector detector(board, cp, dp);
        std::vector<cv::Point2f> cc;
        std::vector<int> cids;
        detector.detectBoard(gray, cc, cids);
        if (cc.size() < 6 || cids.empty()) {
            *err = "charuco_corners_too_few(" + std::to_string(cc.size()) + ")";
            return false;
        }
        *outCorners = std::move(cc);
        *outIds = std::move(cids);
        if (nMarkers) *nMarkers = -1; // not separately exposed by detectBoard
        return true;
#else
        auto dict = cv::aruco::getPredefinedDictionary(di);
        auto board = cv::aruco::CharucoBoard::create(cfg.squaresX, cfg.squaresY,
                                                     cfg.squareLength, cfg.markerLength, dict);
        auto params = cv::aruco::DetectorParameters::create();
        params->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        params->adaptiveThreshWinSizeMin = 3;
        params->adaptiveThreshWinSizeMax = 23;
        params->adaptiveThreshWinSizeStep = 10;
        params->minMarkerPerimeterRate = 0.02;
        params->maxMarkerPerimeterRate = 4.0;
        params->polygonalApproxAccuracyRate = 0.03;
        params->minCornerDistanceRate = 0.03;
        params->minDistanceToBorder = 2;
        std::vector<std::vector<cv::Point2f>> mcorners;
        std::vector<int> mids;
        cv::aruco::detectMarkers(gray, dict, mcorners, mids, params);
        if (mids.empty()) { *err = "no_markers"; return false; }
        std::vector<cv::Point2f> cc;
        std::vector<int> cids;
        int n = cv::aruco::interpolateCornersCharuco(mcorners, mids, gray, board, cc, cids);
        if (n < 6 || cids.size() < 6) {
            *err = "charuco_corners_too_few(" + std::to_string(n) + ")";
            return false;
        }
        *outCorners = std::move(cc);
        *outIds = std::move(cids);
        if (nMarkers) *nMarkers = static_cast<int>(mids.size());
        return true;
#endif
    } catch (const std::exception& e) {
        *err = std::string("detect_exception:") + e.what();
        return false;
    } catch (...) {
        *err = "detect_exception:unknown";
        return false;
    }
}

std::vector<cv::Point3f> boardObjectPoints(const BoardConfig& cfg, const std::vector<int>& ids,
                                           std::string* err) {
    std::vector<cv::Point3f> all;
    try {
        const int di = dictId(cfg.dictionary);
#ifdef XJ_CHARUCO_NEW_API
        cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(di);
        cv::aruco::CharucoBoard board(cv::Size(cfg.squaresX, cfg.squaresY),
                                      cfg.squareLength, cfg.markerLength, dict);
        if (cfg.legacyPattern) board.setLegacyPattern(true);
        all = board.getChessboardCorners();
#else
        auto dict = cv::aruco::getPredefinedDictionary(di);
        auto board = cv::aruco::CharucoBoard::create(cfg.squaresX, cfg.squaresY,
                                                     cfg.squareLength, cfg.markerLength, dict);
        all = board->chessboardCorners;
#endif
    } catch (const std::exception& e) {
        if (err) *err = std::string("board_corners_exception:") + e.what();
        return {};
    }
    std::vector<cv::Point3f> out;
    out.reserve(ids.size());
    for (int id : ids) {
        if (id < 0 || id >= static_cast<int>(all.size())) {
            if (err) *err = "charuco_id_out_of_range:" + std::to_string(id);
            return {};
        }
        out.push_back(all[static_cast<size_t>(id)]);
    }
    return out;
}

void matToVec9(const cv::Mat& R, std::vector<double>* out) {
    out->assign(9, 0.0);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) (*out)[r * 3 + c] = R.at<double>(r, c);
}

void matToVec3(const cv::Mat& t, std::vector<double>* out) {
    out->assign(3, 0.0);
    for (int r = 0; r < 3; ++r) (*out)[r] = t.at<double>(r);
}

// board->camera rotation/translation -> camera pose in board frame.
void fillCameraPose(const cv::Mat& rvec, const cv::Mat& tvec,
                    std::vector<double>* R_cb, std::vector<double>* t_cb,
                    std::vector<double>* R_wc, std::vector<double>* t_wc) {
    cv::Mat R(3, 3, CV_64F);
    cv::Rodrigues(rvec, R);
    matToVec9(R, R_cb);
    matToVec3(tvec, t_cb);
    cv::Mat Rt = R.t();
    matToVec9(Rt, R_wc);
    cv::Mat tw = -Rt * tvec;
    matToVec3(tw, t_wc);
}

void fillRvecTvec(const cv::Mat& rvec, const cv::Mat& tvec,
                  std::vector<double>* rv, std::vector<double>* tv) {
    rv->assign(3, 0.0); tv->assign(3, 0.0);
    for (int i = 0; i < 3; ++i) {
        (*rv)[i] = rvec.at<double>(i);
        (*tv)[i] = tvec.at<double>(i);
    }
}

double frameReprojRms(const std::vector<cv::Point3f>& obj, const std::vector<cv::Point2f>& img,
                      const cv::Mat& rvec, const cv::Mat& tvec,
                      const cv::Mat& K, const cv::Mat& D) {
    try {
        std::vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvec, tvec, K, D, proj);
        if (proj.size() != img.size() || proj.empty()) return 1e9;
        double s = 0.0;
        for (size_t i = 0; i < proj.size(); ++i) {
            const double dx = proj[i].x - img[i].x, dy = proj[i].y - img[i].y;
            s += dx * dx + dy * dy;
        }
        return std::sqrt(s / static_cast<double>(proj.size()));
    } catch (...) {
        return 1e9;
    }
}

std::string jsonEscape(const std::string& s) {
    std::ostringstream o;
    for (unsigned char c : s) {
        switch (c) {
            case '"': o << "\\\""; break;
            case '\\': o << "\\\\"; break;
            case '\n': o << "\\n"; break;
            case '\r': o << "\\r"; break;
            case '\t': o << "\\t"; break;
            default:
                if (c < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o << b; }
                else o << static_cast<char>(c);
        }
    }
    return o.str();
}

void appendNum(std::ostringstream& o, double v) {
    if (!std::isfinite(v)) o << "null";
    else o << std::setprecision(12) << v;
}
void appendVec(std::ostringstream& o, const std::vector<double>& v) {
    o << "[";
    for (size_t i = 0; i < v.size(); ++i) { if (i) o << ","; appendNum(o, v[i]); }
    o << "]";
}
void appendVecF(std::ostringstream& o, const std::vector<float>& v) {
    o << "[";
    for (size_t i = 0; i < v.size(); ++i) { if (i) o << ","; appendNum(o, v[i]); }
    o << "]";
}
void appendVecI(std::ostringstream& o, const std::vector<int>& v) {
    o << "[";
    for (size_t i = 0; i < v.size(); ++i) { if (i) o << ","; o << v[i]; }
    o << "]";
}

void boardToJson(std::ostringstream& o, const BoardConfig& b) {
    o << "{\"squares_x\":" << b.squaresX << ",\"squares_y\":" << b.squaresY
      << ",\"square_length_m\":" << std::setprecision(9) << b.squareLength
      << ",\"marker_length_m\":" << b.markerLength
      << ",\"dictionary\":\"" << jsonEscape(b.dictionary) << "\""
      << ",\"legacy_pattern\":" << (b.legacyPattern ? "true" : "false") << "}";
}

void frameBodyToJson(std::ostringstream& o, const FrameResult& f) {
    o << "\"index\":" << f.index << ",\"name\":\"" << jsonEscape(f.imagePath) << "\""
      << ",\"ok\":" << (f.ok ? "true" : "false")
      << ",\"error\":\"" << jsonEscape(f.error) << "\""
      << ",\"n_markers\":" << f.nMarkers << ",\"n_corners\":" << f.nCorners
      << ",\"rms_px\":"; appendNum(o, f.rmsPx);
    o << ",\"corners\":"; appendVecF(o, f.corners);
    o << ",\"ids\":"; appendVecI(o, f.ids);
    if (!f.rvec.empty()) {
        o << ",\"rvec\":"; appendVec(o, f.rvec);
        o << ",\"tvec\":"; appendVec(o, f.tvec);
        o << ",\"R_cb\":"; appendVec(o, f.R_cb);
        o << ",\"t_cb\":"; appendVec(o, f.t_cb);
        o << ",\"R_wc\":"; appendVec(o, f.R_wc);
        o << ",\"t_wc\":"; appendVec(o, f.t_wc);
    }
}

}  // namespace

BoardConfig defaultScreenBoard() {
    BoardConfig b;
    b.squaresX = 14; b.squaresY = 8;
    b.squareLength = 0.025f; b.markerLength = 0.01875f;
    b.dictionary = "DICT_4X4_100";
    b.legacyPattern = true;
    return b;
}

BoardConfig a3Board() {
    BoardConfig b;
    b.squaresX = 10; b.squaresY = 7;
    b.squareLength = 0.040f; b.markerLength = 0.030f;
    b.dictionary = "DICT_4X4_100";
    b.legacyPattern = true;
    return b;
}

BoardConfig makeBoard(int sx, int sy, float sq, float mk,
                      const std::string& dictionary, bool legacyPattern) {
    BoardConfig b;
    b.squaresX = sx; b.squaresY = sy; b.squareLength = sq; b.markerLength = mk;
    b.dictionary = dictionary; b.legacyPattern = legacyPattern;
    return b;
}

FrameResult detectAndPose(const std::string& imagePath, const BoardConfig& board,
                          const double* K, const std::vector<double>& D) {
    FrameResult fr;
    fr.imagePath = imagePath;
    cv::Mat gray = cv::imread(imagePath, cv::IMREAD_GRAYSCALE);
    if (gray.empty()) { fr.error = "cannot_read_image"; return fr; }
    std::string err;
    std::vector<cv::Point2f> corners;
    std::vector<int> ids;
    if (!detectInImage(gray, board, &corners, &ids, &fr.nMarkers, &err)) {
        fr.error = err; return fr;
    }
    fr.nCorners = static_cast<int>(ids.size());
    fr.corners.resize(corners.size() * 2);
    for (size_t i = 0; i < corners.size(); ++i) {
        fr.corners[i * 2] = corners[i].x; fr.corners[i * 2 + 1] = corners[i].y;
    }
    fr.ids = ids;
    fr.ok = true;
    if (K != nullptr && D.size() >= 4) {
        try {
            std::string berr;
            std::vector<cv::Point3f> obj = boardObjectPoints(board, ids, &berr);
            if (obj.size() != corners.size()) { fr.ok = false; fr.error = berr.empty() ? "obj_points_mismatch" : berr; return fr; }
            cv::Mat Kmat(3, 3, CV_64F);
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) Kmat.at<double>(r, c) = K[r * 3 + c];
            cv::Mat Dmat(1, static_cast<int>(D.size()), CV_64F);
            for (size_t i = 0; i < D.size(); ++i) Dmat.at<double>(0, static_cast<int>(i)) = D[i];
            cv::Mat rvec, tvec;
            bool ok = cv::solvePnP(obj, corners, Kmat, Dmat, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
            if (!ok) { fr.ok = false; fr.error = "solve_pnp_failed"; return fr; }
            fillRvecTvec(rvec, tvec, &fr.rvec, &fr.tvec);
            fillCameraPose(rvec, tvec, &fr.R_cb, &fr.t_cb, &fr.R_wc, &fr.t_wc);
            fr.rmsPx = frameReprojRms(obj, corners, rvec, tvec, Kmat, Dmat);
        } catch (const std::exception& e) {
            fr.ok = false; fr.error = std::string("solve_pnp_exception:") + e.what();
        }
    }
    return fr;
}

CalibResult calibrate(const std::vector<std::string>& imagePaths, const BoardConfig& board) {
    CalibResult r;
    r.board = board;
    r.nImages = static_cast<int>(imagePaths.size());
    if (imagePaths.size() < 3) { r.error = "need_at_least_3_images"; return r; }

    struct Cand {
        FrameResult fr;
        std::vector<cv::Point3f> obj;
        std::vector<cv::Point2f> img;
    };
    std::vector<Cand> cand;
    cand.reserve(imagePaths.size());
    int W = 0, H = 0;
    for (size_t i = 0; i < imagePaths.size(); ++i) {
        cv::Mat gray = cv::imread(imagePaths[i], cv::IMREAD_GRAYSCALE);
        if (gray.empty()) {
            r.rejectedIndices.push_back(static_cast<int>(i));
            r.rejectedReasons.push_back("cannot_read_image");
            continue;
        }
        if (W == 0) { W = gray.cols; H = gray.rows; }
        if (gray.cols != W || gray.rows != H) {
            r.rejectedIndices.push_back(static_cast<int>(i));
            r.rejectedReasons.push_back("image_size_mismatch");
            continue;
        }
        Cand c;
        c.fr.index = static_cast<int>(i);
        c.fr.imagePath = imagePaths[i];
        std::string err;
        if (!detectInImage(gray, board, &c.img, &c.fr.ids, &c.fr.nMarkers, &err)) {
            r.rejectedIndices.push_back(static_cast<int>(i));
            r.rejectedReasons.push_back(err);
            continue;
        }
        c.fr.nCorners = static_cast<int>(c.img.size());
        std::string berr;
        c.obj = boardObjectPoints(board, c.fr.ids, &berr);
        if (c.obj.size() != c.img.size() || c.obj.size() < 6) {
            r.rejectedIndices.push_back(static_cast<int>(i));
            r.rejectedReasons.push_back(berr.empty() ? "obj_points_mismatch" : berr);
            continue;
        }
        c.fr.ok = true;
        c.fr.corners.resize(c.img.size() * 2);
        for (size_t k = 0; k < c.img.size(); ++k) {
            c.fr.corners[k * 2] = c.img[k].x;
            c.fr.corners[k * 2 + 1] = c.img[k].y;
        }
        cand.push_back(std::move(c));
    }
    if (W == 0 || H == 0) { r.error = "no_readable_images"; return r; }
    r.width = W; r.height = H;
    if (cand.size() < 3) { r.error = "too_few_charuco_images(" + std::to_string(cand.size()) + ")"; return r; }

    std::vector<int> active(cand.size());
    for (size_t i = 0; i < cand.size(); ++i) active[i] = static_cast<int>(i);

    auto runCalib = [&](const std::vector<int>& act, double* rmsOut,
                        cv::Mat* Kout, cv::Mat* Dout,
                        std::vector<cv::Mat>* rvOut, std::vector<cv::Mat>* tvOut,
                        std::vector<double>* perFrameErr) -> double {
        std::vector<std::vector<cv::Point3f>> obj;
        std::vector<std::vector<cv::Point2f>> img;
        obj.reserve(act.size()); img.reserve(act.size());
        for (int ai : act) { obj.push_back(cand[ai].obj); img.push_back(cand[ai].img); }
        cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat D = cv::Mat::zeros(5, 1, CV_64F);
        std::vector<cv::Mat> rvecs, tvecs;
        // Standard plumb-bob with k3 fixed to 0 (CALIB_FIX_K3): fewer parameters,
        // much better conditioned on phone/screen captures; k1/k2/p1/p2 estimated.
        double rms = cv::calibrateCamera(obj, img, cv::Size(W, H), K, D, rvecs, tvecs, cv::CALIB_FIX_K3);
        if (perFrameErr) {
            perFrameErr->assign(act.size(), 0.0);
            for (size_t k = 0; k < act.size(); ++k)
                (*perFrameErr)[k] = frameReprojRms(obj[k], img[k], rvecs[k], tvecs[k], K, D);
        }
        if (rmsOut) *rmsOut = rms;
        *Kout = K; *Dout = D; *rvOut = std::move(rvecs); *tvOut = std::move(tvecs);
        return rms;
    };

    double rms = 0.0;
    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;
    std::vector<double> errs;
    try {
        rms = runCalib(active, &rms, &K, &D, &rvecs, &tvecs, &errs);
    } catch (const std::exception& e) {
        r.error = std::string("calibrate_exception:") + e.what(); return r;
    }
    if (!std::isfinite(rms) || rms <= 0) { r.error = "calibrate_failed"; return r; }

    // Simple per-frame RMS outlier rejection (deterministic, mirrors calibrate_phone.py):
    // only when >=10 usable images; keep >=8.  Threshold max(1.5 px, 3 * median).
    if (active.size() >= 10) {
        std::vector<double> es = errs;
        std::sort(es.begin(), es.end());
        const double med = es[es.size() / 2];
        const double thr = std::max(1.5, 3.0 * med);
        std::vector<int> kept;
        std::vector<double> keptErr;
        for (size_t k = 0; k < active.size(); ++k) {
            if (errs[k] <= thr) { kept.push_back(active[k]); keptErr.push_back(errs[k]); }
            else {
                r.rejectedIndices.push_back(cand[active[k]].fr.index);
                char b[64]; std::snprintf(b, sizeof(b), "outlier_rms_px=%.3f>threshold=%.3f", errs[k], thr);
                r.rejectedReasons.push_back(b);
            }
        }
        if (kept.size() >= 8 && kept.size() != active.size()) {
            active.swap(kept);
            try {
                rms = runCalib(active, &rms, &K, &D, &rvecs, &tvecs, &errs);
            } catch (const std::exception& e) {
                r.error = std::string("calibrate_exception:") + e.what(); return r;
            }
        }
    }

    r.rmsPx = rms;
    for (int rr = 0; rr < 3; ++rr) for (int cc = 0; cc < 3; ++cc) r.K[rr * 3 + cc] = K.at<double>(rr, cc);
    r.D.clear();
    for (int i = 0; i < D.total(); ++i) r.D.push_back(D.at<double>(i));
    while (r.D.size() < 5) r.D.push_back(0.0);
    if (r.D.size() > 5) r.D.resize(5);

    // Final per-frame results from the calibration solution; also derive camera-in-board poses.
    for (size_t k = 0; k < active.size(); ++k) {
        const Cand& c = cand[active[k]];
        FrameResult fr = c.fr;
        fillRvecTvec(rvecs[k], tvecs[k], &fr.rvec, &fr.tvec);
        fillCameraPose(rvecs[k], tvecs[k], &fr.R_cb, &fr.t_cb, &fr.R_wc, &fr.t_wc);
        fr.rmsPx = frameReprojRms(c.obj, c.img, rvecs[k], tvecs[k], K, D);
        fr.ok = true;
        r.frames.push_back(std::move(fr));
    }
    r.nUsed = static_cast<int>(r.frames.size());
    r.ok = r.nUsed >= 3;
    if (!r.ok) r.error = "not_enough_used_frames";
    return r;
}

std::string openCVVersion() {
    return std::string(CV_VERSION);
}

std::string versionString() {
    return std::string("xunjing-charuco 1.0.0-v24 (OpenCV ") + openCVVersion() +
           "; ChArUco detector + calibrateCamera + solvePnP/known-pose triangulation-free)";
}

std::string frameToJson(const FrameResult& f) {
    std::ostringstream o;
    o << "{";
    frameBodyToJson(o, f);
    o << "}";
    return o.str();
}

std::string calibrateToJson(const CalibResult& r) {
    std::ostringstream o;
    o << "{\"ok\":" << (r.ok ? "true" : "false")
      << ",\"version\":\"" << jsonEscape(versionString()) << "\""
      << ",\"opencv\":\"" << jsonEscape(openCVVersion()) << "\""
      << ",\"error\":\"" << jsonEscape(r.error) << "\""
      << ",\"board\":"; boardToJson(o, r.board);
    o << ",\"image_size\":[" << r.width << "," << r.height << "]"
      << ",\"n_images\":" << r.nImages << ",\"n_used\":" << r.nUsed
      << ",\"rms_px\":"; appendNum(o, r.rmsPx);
    o << ",\"K\":[";
    for (int i = 0; i < 9; ++i) { if (i) o << ","; appendNum(o, r.K[i]); }
    o << "],\"D\":"; appendVec(o, r.D);
    o << ",\"frames\":[";
    for (size_t i = 0; i < r.frames.size(); ++i) { if (i) o << ","; o << "{"; frameBodyToJson(o, r.frames[i]); o << "}"; }
    o << "],\"rejected\":[";
    for (size_t i = 0; i < r.rejectedIndices.size(); ++i) {
        if (i) o << ",";
        o << "{\"index\":" << r.rejectedIndices[i] << ",\"reason\":\""
          << jsonEscape(i < r.rejectedReasons.size() ? r.rejectedReasons[i] : "") << "\"}";
    }
    o << "]}";
    return o.str();
}

}  // namespace charuco
}  // namespace xunjing
