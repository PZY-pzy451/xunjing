// Host CLI for the same charuco_core.cpp used by the Android JNI (compiled against
// WSL OpenCV 4.2 aruco + calib3d).  Usage:
//   charuco_host_cli --images <dir> [--sx 14 --sy 8 --sq 0.025 --mk 0.01875 --dict DICT_4X4_100 --legacy 1]
// Prints the same JSON as nativeCalibrateCharuco().
#include "charuco_core.hpp"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    std::string dir;
    int sx = 14, sy = 8;
    float sq = 0.025f, mk = 0.01875f;
    std::string dict = "DICT_4X4_100";
    bool legacy = true;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto val = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--images") dir = val();
        else if (a == "--sx") sx = std::atoi(val().c_str());
        else if (a == "--sy") sy = std::atoi(val().c_str());
        else if (a == "--sq") sq = static_cast<float>(std::atof(val().c_str()));
        else if (a == "--mk") mk = static_cast<float>(std::atof(val().c_str()));
        else if (a == "--dict") dict = val();
        else if (a == "--legacy") legacy = std::atoi(val().c_str()) != 0;
    }
    if (dir.empty()) {
        std::cerr << "usage: charuco_host_cli --images <dir> [--sx --sy --sq --mk --dict --legacy]\n";
        return 2;
    }
    std::vector<std::string> paths;
    try {
        for (const auto& e : std::filesystem::directory_iterator(dir)) {
            if (!e.is_regular_file()) continue;
            std::string n = e.path().filename().string();
            std::string lo = n;
            std::transform(lo.begin(), lo.end(), lo.begin(), [](unsigned char c) { return std::tolower(c); });
            if (lo.size() >= 4 && (lo.substr(lo.size() - 4) == ".jpg" || lo.substr(lo.size() - 4) == ".png" ||
                                   (lo.size() >= 5 && lo.substr(lo.size() - 5) == ".jpeg"))) {
                paths.push_back(e.path().string());
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "cannot list images: " << e.what() << "\n";
        return 2;
    }
    std::sort(paths.begin(), paths.end());
    auto board = xunjing::charuco::makeBoard(sx, sy, sq, mk, dict, legacy);
    auto r = xunjing::charuco::calibrate(paths, board);
    std::cout << xunjing::charuco::calibrateToJson(r) << "\n";
    return r.ok ? 0 : 1;
}
