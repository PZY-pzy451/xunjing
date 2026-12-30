// v24-A: pure OpenCV ChArUco calibration core shared by Android JNI and host test.
// No JNI/Android dependencies here; compiled for Android (OpenCV 4.10 aruco) and
// for WSL host regression (OpenCV 4.2 aruco) via version-conditional API calls.
#pragma once

#include <string>
#include <vector>

namespace xunjing {
namespace charuco {

struct BoardConfig {
    int squaresX = 14;
    int squaresY = 8;
    float squareLength = 0.025f;   // metres (25 mm)
    float markerLength = 0.01875f; // metres (18.75 mm)
    std::string dictionary = "DICT_4X4_100";
    bool legacyPattern = true;     // 14x8 screen PNG was generated with OpenCV 4.2 (legacy even-row layout)
};

// One image:
//  - detect: charuco corners/ids and (if K/D supplied) board->camera pose.
//  - calibration: rvec/tvec from calibrateCamera are board->camera; R_wc/t_wc is
//    the camera trajectory in the (fixed) board frame:
//      p_board = R_cb^T p_cam - R_cb^T t_cb  =>  R_wc = R_cb^T, t_wc = -R_cb^T t_cb
struct FrameResult {
    int index = 0;
    std::string imagePath;
    bool ok = false;
    std::string error;
    int nMarkers = 0;
    int nCorners = 0;
    double rmsPx = 0.0;
    std::vector<float> corners;     // x0,y0,x1,y1,... (image pixels)
    std::vector<int> ids;           // charuco ids matching corners
    std::vector<double> rvec, tvec; // board -> camera (OpenCV units)
    std::vector<double> R_cb, t_cb; // 9,3
    std::vector<double> R_wc, t_wc; // 9,3 camera-in-board (world=board)
};

struct CalibResult {
    bool ok = false;
    std::string error;
    BoardConfig board;
    int width = 0, height = 0;
    int nImages = 0;
    int nUsed = 0;
    double rmsPx = 0.0;
    double K[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::vector<double> D;          // 5 coefficients (k1,k2,p1,p2,k3)
    std::vector<FrameResult> frames; // final used frames, each with PnP pose
    std::vector<int> rejectedIndices;
    std::vector<std::string> rejectedReasons;
};

BoardConfig defaultScreenBoard();
BoardConfig a3Board();
BoardConfig makeBoard(int squaresX, int squaresY, float squareLength, float markerLength,
                      const std::string& dictionary, bool legacyPattern);

// Calibrates on the given image paths. Uses ChArUco corner detection + OpenCV
// calibrateCamera (equiv. to legacy calibrateCameraCharuco; 4.10 has no such helper).
// Deterministic single pass + simple per-frame RMS outlier rejection (>=10 imgs).
CalibResult calibrate(const std::vector<std::string>& imagePaths, const BoardConfig& board);

// Detect charuco corners on one image; optional K/D for board->camera pose.
// K/D may be nullptr/empty -> no pose (rvec/tvec/R_cb/t_cb/R_wc/t_wc left empty).
FrameResult detectAndPose(const std::string& imagePath, const BoardConfig& board,
                          const double* K, const std::vector<double>& D);

std::string openCVVersion();
std::string versionString();

// JSON strings returned to Java / host CLI (no dependency on org.json).
std::string calibrateToJson(const CalibResult& r);
std::string frameToJson(const FrameResult& f);

}  // namespace charuco
}  // namespace xunjing
