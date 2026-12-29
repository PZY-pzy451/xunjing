#pragma once
//
// Xunjing stereo-inertial research pipeline -- OpenCV SGBM disparity wrapper.
//
// Thin, testable adapter around cv::StereoSGBM.  OpenCV is an OPTIONAL build
// dependency: when the pipeline is configured without OpenCV the implementation
// in src/vision/sgbm_stereo.cpp is a stub and sgbmAvailable() returns false;
// the rest of the pipeline (synthetic depth front-end + IMU + IEKF) still
// builds and runs.
//
// The wrapper only does dense block matching (left image + right image ->
// disparity image in pixels).  The geometric filtering, depth conversion and
// back-projection are done by vision::DepthFrontend (depth_frontend.hpp), so
// the SGBM path and the synthetic-depth path share exactly the same post-
// processing.
//
// OpenCV's StereoSGBM::compute returns 16-bit fixed-point disparities with 4
// fractional bits.  compute() divides by 16 and returns CV_32F values in
// pixels.  Pixels below `min_disparity` (OpenCV's default 0 for unmatched
// pixels) or non-finite are to be treated as invalid by DepthFrontend.
//
// Note: this adapter is compiled against OpenCV 4.2 in the WSL toolchain and
// smoke-tested on a synthetic textured stereo pair in tests/test_pipeline.cpp.
// No real camera image is claimed to have been matched.
//

#include <memory>
#include <vector>

namespace xunjing::slam::vision {

struct SGBMConfig {
  int min_disparity = 0;
  int num_disparities = 64;  // must be > 0 and a multiple of 16
  int block_size = 5;        // odd, >= 1
  int p1 = 0;                // 0 -> 8 * 1 * block_size^2
  int p2 = 0;                // 0 -> 32 * 1 * block_size^2
  int uniqueness_ratio = 10;
  int speckle_window_size = 100;
  int speckle_range = 2;
  int disp12_max_diff = -1;
  int pre_filter_cap = 63;
  int mode = 0;  // cv::StereoSGBM::MODE_SGBM
};

class SGBMDisparity {
 public:
  explicit SGBMDisparity(const SGBMConfig& cfg = SGBMConfig());
  ~SGBMDisparity();
  SGBMDisparity(const SGBMDisparity&) = delete;
  SGBMDisparity& operator=(const SGBMDisparity&) = delete;
  SGBMDisparity(SGBMDisparity&&) noexcept;
  SGBMDisparity& operator=(SGBMDisparity&&) noexcept;

  // left/right: row-major, CV_8UC1-equivalent grayscale, width*height bytes.
  // Returns width*height float disparities in pixels.
  std::vector<float> compute(const std::vector<unsigned char>& left,
                             const std::vector<unsigned char>& right, int width,
                             int height) const;

  const SGBMConfig& config() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// True when compiled with OpenCV and the matcher is usable.
bool sgbmAvailable();

}  // namespace xunjing::slam::vision
