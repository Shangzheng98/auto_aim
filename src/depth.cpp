#include "autoaim/depth.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace autoaim {

std::optional<float> sampleDepth(const cv::Mat& depth_m, cv::Point2f center, int radius) {
    if (radius < 0 || radius > 64) throw std::invalid_argument("Invalid depth radius");
    if (depth_m.empty()) return std::nullopt;
    if (depth_m.type() != CV_32FC1 || depth_m.dims != 2)
        throw std::invalid_argument("Expected single-channel float depth in meters");
    if (!(center.x >= 0 && center.x < depth_m.cols &&
          center.y >= 0 && center.y < depth_m.rows)) return std::nullopt;

    const int x = std::min(cvRound(center.x), depth_m.cols - 1);
    const int y = std::min(cvRound(center.y), depth_m.rows - 1);
    const cv::Rect window(x - radius, y - radius, 2 * radius + 1, 2 * radius + 1);
    const auto clipped = window & cv::Rect(0, 0, depth_m.cols, depth_m.rows);
    std::vector<float> samples;
    samples.reserve(clipped.area());
    for (int row = clipped.y; row < clipped.br().y; ++row) {
        const auto* data = depth_m.ptr<float>(row);
        for (int col = clipped.x; col < clipped.br().x; ++col) {
            if (std::isfinite(data[col]) && data[col] > 0) samples.push_back(data[col]);
        }
    }
    if (samples.empty()) return std::nullopt;
    const auto mid = samples.begin() + samples.size() / 2;
    std::nth_element(samples.begin(), mid, samples.end());
    if (samples.size() % 2) return *mid;
    return 0.5f * *mid + 0.5f * *std::max_element(samples.begin(), mid);
}

}  // namespace autoaim
