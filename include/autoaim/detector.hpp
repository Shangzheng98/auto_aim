#pragma once

#include "autoaim/config.hpp"
#include <opencv2/core.hpp>
#include <vector>

namespace autoaim {

// All coordinates are in the original image. Angles are signed degrees from vertical.
struct Light {
    cv::Point2f center;
    float width;
    float height;
    float tilt;
};

struct Observation {
    cv::Rect bounds;
    cv::Point2f center;
    float cost;
};

// The matcher is exposed separately to test geometry without fitting synthetic ellipses.
std::vector<Observation> matchLights(std::vector<Light> lights, const cv::Mat& gray,
                                     const Config& config);

class Detector {
public:
    explicit Detector(Config config);
    std::vector<Observation> detect(const cv::Mat& bgr, cv::Rect region) const;

private:
    Config config_;
};

}  // namespace autoaim
