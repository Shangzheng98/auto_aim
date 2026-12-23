#include "autoaim/detector.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace autoaim {

Detector::Detector(Config config) : config_(std::move(config)) {
    config_.validate();
}

std::vector<Observation> Detector::detect(const cv::Mat& bgr, cv::Rect region) const {
    if (bgr.empty() || bgr.type() != CV_8UC3 || bgr.dims != 2) {
        throw std::invalid_argument("Expected a nonempty BGR8 image");
    }
    region &= cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (region.empty()) return {};

    const cv::Mat image = bgr(region);
    cv::Mat gray, channels[3], brightest, competing, color_mask, bright_mask;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::split(image, channels);
    const int wanted = config_.color == Color::Red ? 2 : 0;
    cv::max(channels[2 - wanted], channels[1], competing);
    cv::max(channels[wanted], competing, brightest);
    // Peak-channel brightness keeps saturated blue visible. The center check uses gray.
    cv::threshold(brightest, bright_mask, config_.brightness_threshold, 255, cv::THRESH_BINARY);
    cv::subtract(channels[wanted], competing, color_mask);
    cv::threshold(color_mask, color_mask, config_.color_threshold, 255, cv::THRESH_BINARY);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(bright_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    std::vector<Light> lights;
    for (const auto& points : contours) {
        if (points.size() < 5) continue;
        const double area = cv::contourArea(points);
        if (area < config_.min_area || area > config_.max_area) continue;
        const auto colored = std::count_if(points.begin(), points.end(), [&](cv::Point p) {
            return color_mask.at<unsigned char>(p) != 0;
        });
        if (static_cast<double>(colored) < config_.min_color_fraction * points.size()) continue;

        const auto ellipse = cv::fitEllipse(points);
        const float tilt = std::remainder(ellipse.angle, 180.0f);
        if (std::abs(tilt) > config_.max_tilt_deg || ellipse.size.width <= 0 ||
            ellipse.size.height <= ellipse.size.width) continue;
        lights.push_back({ellipse.center, ellipse.size.width, ellipse.size.height, tilt});
    }

    auto observations = matchLights(std::move(lights), gray, config_);
    for (auto& item : observations) {
        item.bounds += region.tl();
        item.center += cv::Point2f(region.tl());
    }
    return observations;
}

}  // namespace autoaim
