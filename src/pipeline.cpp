#include "autoaim/pipeline.hpp"
#include "autoaim/depth.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace autoaim {

Pipeline::Pipeline(Config config) : config_(std::move(config)), detector_(config_) {}

void Pipeline::reset() {
    size_ = {};
    last_.reset();
    frames_ = 0;
    misses_ = 0;
}

cv::Rect Pipeline::searchRegion() const {
    const cv::Rect full({0, 0}, size_);
    if (!config_.use_roi || !last_ || frames_ % config_.rescan_interval == 0) return full;

    // Expand in thirds of the miss budget. A periodic full scan never replaces last_.
    const int stage = static_cast<int>(3LL * misses_ / config_.max_misses);
    const double scale = config_.roi_scale + stage * 0.5;
    const auto center = last_->center;
    const double dx = last_->bounds.width * scale / 2;
    const double dy = last_->bounds.height * scale / 2;
    const cv::Point tl(cvFloor(std::max(0.0, center.x - dx)),
                       cvFloor(std::max(0.0, center.y - dy)));
    const cv::Point br(cvCeil(std::min<double>(size_.width, center.x + dx)),
                       cvCeil(std::min<double>(size_.height, center.y + dy)));
    const cv::Rect box(tl, br);
    return box.empty() ? full : box;
}

Result Pipeline::process(const Frame& frame) {
    if (frame.bgr.empty() || frame.bgr.dims != 2 || frame.bgr.type() != CV_8UC3)
        throw std::invalid_argument("Expected a nonempty BGR8 frame");
    if (!frame.depth_m.empty() && (frame.depth_m.type() != CV_32FC1 ||
        frame.depth_m.dims != 2 || frame.depth_m.size() != frame.bgr.size()))
        throw std::invalid_argument("Depth must be aligned to BGR and in float meters");
    if (frame.bgr.size() != size_) {
        reset();
        size_ = frame.bgr.size();
    }

    Result result;
    result.region = searchRegion();
    const auto observations = detector_.detect(frame.bgr, result.region);
    result.candidates = observations.size();
    if (!observations.empty()) {
        const cv::Point2f reference = last_ ? last_->center :
            cv::Point2f(size_.width * 0.5f, size_.height * 0.5f);
        const auto distance2 = [&](const Observation& item) {
            const auto delta = item.center - reference;
            return delta.dot(delta);
        };
        result.observation = *std::min_element(observations.begin(), observations.end(),
            [&](const Observation& a, const Observation& b) { return distance2(a) < distance2(b); });

        const auto pixel = result.observation->center;
        result.depth_m = sampleDepth(frame.depth_m, pixel, config_.depth_radius);
        if (result.depth_m && frame.deproject) {
            const auto point = frame.deproject(pixel, *result.depth_m);
            if (point && std::isfinite(point->x) && std::isfinite(point->y) &&
                std::isfinite(point->z) && point->z > 0) result.xyz_m = point;
        }
        last_ = result.observation;
        misses_ = 0;
    } else if (last_ && ++misses_ >= config_.max_misses) {
        last_.reset();
        misses_ = 0;
    }
    ++frames_;
    return result;
}

}  // namespace autoaim
