#pragma once

#include <opencv2/core.hpp>
#include <optional>

namespace autoaim {

// Median of valid, positive depths in a clipped window. Input is aligned CV_32FC1 in meters.
std::optional<float> sampleDepth(const cv::Mat& depth_m, cv::Point2f center, int radius);

}  // namespace autoaim
