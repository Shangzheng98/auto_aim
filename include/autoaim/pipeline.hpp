#pragma once

#include "autoaim/detector.hpp"
#include "autoaim/source.hpp"
#include <cstdint>
#include <optional>

namespace autoaim {

struct Result {
    cv::Rect region;
    std::size_t candidates = 0;
    std::optional<Observation> observation;
    std::optional<float> depth_m;
    std::optional<cv::Point3f> xyz_m;
};

// One pipeline per stream. No extrapolated observation is returned on a missed frame.
class Pipeline {
public:
    explicit Pipeline(Config config = {});
    Result process(const Frame& frame);
    void reset();

private:
    cv::Rect searchRegion() const;
    Config config_;
    Detector detector_;
    cv::Size size_;
    std::uint64_t frames_ = 0;
    int misses_ = 0;
    std::optional<Observation> last_;
};

}  // namespace autoaim
