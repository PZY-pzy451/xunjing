//
// OpenCV StereoSGBM adapter implementation (optional OpenCV dependency).
//
// Built with -DXUNJING_HAVE_OPENCV when OpenCV 4.x is found by
// CMakeLists.pipeline.txt.  Without OpenCV, the class compiles to a stub that
// reports sgbmAvailable() == false and throws std::runtime_error from compute()
// / the constructor; the synthetic pipeline does not depend on it.
//

#include "xunjing/slam/vision/sgbm_stereo.hpp"

#include <stdexcept>
#include <string>

#ifdef XUNJING_HAVE_OPENCV

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#endif

namespace xunjing::slam::vision {

struct SGBMDisparity::Impl {
#ifdef XUNJING_HAVE_OPENCV
  cv::Ptr<cv::StereoSGBM> matcher;
#endif
  SGBMConfig cfg;
};

bool sgbmAvailable() {
#ifdef XUNJING_HAVE_OPENCV
  return true;
#else
  return false;
#endif
}

SGBMDisparity::SGBMDisparity(const SGBMConfig& cfg) : impl_(new Impl) {
  impl_->cfg = cfg;
  if (cfg.num_disparities <= 0 || cfg.num_disparities % 16 != 0) {
    throw std::invalid_argument(
        "SGBMDisparity: num_disparities must be a positive multiple of 16");
  }
  if (cfg.block_size < 1 || cfg.block_size % 2 == 0) {
    throw std::invalid_argument("SGBMDisparity: block_size must be odd and >= 1");
  }
#ifdef XUNJING_HAVE_OPENCV
  const int p1 = cfg.p1 > 0 ? cfg.p1 : 8 * 1 * cfg.block_size * cfg.block_size;
  const int p2 = cfg.p2 > 0 ? cfg.p2 : 32 * 1 * cfg.block_size * cfg.block_size;
  impl_->matcher = cv::StereoSGBM::create(
      cfg.min_disparity, cfg.num_disparities, cfg.block_size, p1, p2,
      cfg.disp12_max_diff, cfg.pre_filter_cap, cfg.uniqueness_ratio,
      cfg.speckle_window_size, cfg.speckle_range, cfg.mode);
#endif
}

SGBMDisparity::~SGBMDisparity() = default;
SGBMDisparity::SGBMDisparity(SGBMDisparity&&) noexcept = default;
SGBMDisparity& SGBMDisparity::operator=(SGBMDisparity&&) noexcept = default;

const SGBMConfig& SGBMDisparity::config() const { return impl_->cfg; }

std::vector<float> SGBMDisparity::compute(const std::vector<unsigned char>& left,
                                          const std::vector<unsigned char>& right,
                                          int width, int height) const {
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("SGBMDisparity::compute: non-positive image size");
  }
  const std::size_t n = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (left.size() != n || right.size() != n) {
    throw std::invalid_argument(
        "SGBMDisparity::compute: left/right buffers must be width*height bytes");
  }
#ifdef XUNJING_HAVE_OPENCV
  cv::Mat left_mat(height, width, CV_8UC1);
  cv::Mat right_mat(height, width, CV_8UC1);
  for (int v = 0; v < height; ++v) {
    std::copy_n(left.data() + static_cast<std::size_t>(v) * width, width,
                left_mat.ptr<unsigned char>(v));
    std::copy_n(right.data() + static_cast<std::size_t>(v) * width, width,
                right_mat.ptr<unsigned char>(v));
  }
  cv::Mat disp16;
  impl_->matcher->compute(left_mat, right_mat, disp16);
  std::vector<float> out(n, 0.0f);
  for (int v = 0; v < height; ++v) {
    const short* row = disp16.ptr<short>(v);
    for (int u = 0; u < width; ++u) {
      // Fixed-point with 4 fractional bits.
      out[static_cast<std::size_t>(v) * width + u] =
          static_cast<float>(row[u]) / 16.0f;
    }
  }
  return out;
#else
  (void)left;
  (void)right;
  throw std::runtime_error(
      "SGBMDisparity::compute: built without OpenCV (XUNJING_HAVE_OPENCV not defined)");
#endif
}

}  // namespace xunjing::slam::vision
