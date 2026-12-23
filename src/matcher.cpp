#include "autoaim/detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace autoaim {
namespace {

struct Pair {
    std::size_t left;
    std::size_t right;
    Observation observation;
};

bool valid(const Light& light, cv::Size size) {
    return light.center.x >= 0 && light.center.x < size.width &&
           light.center.y >= 0 && light.center.y < size.height &&
           light.width > 0 && light.height > 0 && std::isfinite(light.tilt) &&
           light.height <= 4.0 * std::max(size.width, size.height) &&
           light.width <= light.height;
}

cv::Rect centeredBox(cv::Point2f center, float width, float height) {
    return {cvRound(center.x - width * 0.5f), cvRound(center.y - height * 0.5f),
            cvRound(width), cvRound(height)};
}

}  // namespace

std::vector<Observation> matchLights(std::vector<Light> lights, const cv::Mat& gray,
                                     const Config& config) {
    if (gray.empty() || gray.type() != CV_8UC1 || gray.dims != 2)
        throw std::invalid_argument("Light matching requires an 8-bit gray image");
    lights.erase(std::remove_if(lights.begin(), lights.end(), [&](const Light& l) {
        return !valid(l, gray.size());
    }), lights.end());
    std::sort(lights.begin(), lights.end(), [](const Light& a, const Light& b) {
        return std::tie(a.center.x, a.center.y, a.height, a.width, a.tilt) <
               std::tie(b.center.x, b.center.y, b.height, b.width, b.tilt);
    });

    const cv::Rect image(0, 0, gray.cols, gray.rows);
    std::vector<Pair> pairs;
    for (std::size_t i = 0; i < lights.size(); ++i) {
        const Light& a = lights[i];
        for (std::size_t j = i + 1; j < lights.size(); ++j) {
            const Light& b = lights[j];
            const float gap = b.center.x - a.center.x;
            const float h = (a.height + b.height) * 0.5f;
            const float angle_gap = std::abs(a.tilt - b.tilt);
            if (angle_gap > config.max_angle_gap_deg ||
                std::min(a.height, b.height) < config.min_height_ratio * std::max(a.height, b.height) ||
                std::abs(a.center.y - b.center.y) >= 0.8f * h ||
                gap <= 3.0f * (a.width + b.width) || gap <= 1.25f * h || gap >= 6.0f * h)
                continue;

            // Keep the original central two-thirds sampling window separate from the box.
            const auto center = (a.center + b.center) * 0.5f;
            const auto sample = centeredBox(center, gap * (2.f / 3.f), h * (2.f / 3.f));
            if (sample.empty() || (sample & image) != sample ||
                cv::mean(gray(sample))[0] > config.max_center_intensity) continue;

            const auto bounds = centeredBox(center, gap + 0.5f * (a.width + b.width),
                                            std::max(a.height, b.height) +
                                            std::abs(a.center.y - b.center.y)) & image;
            const float cost = angle_gap + 0.5f * std::max(0.f, a.tilt - b.tilt);
            pairs.push_back({i, j, {bounds, center, cost}});
        }
    }

    // Greedy, one-to-one matching. Geometric order resolves equal costs deterministically.
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
        return std::tie(a.observation.cost, a.left, a.right) <
               std::tie(b.observation.cost, b.left, b.right);
    });
    std::vector<bool> used(lights.size());
    std::vector<Observation> result;
    for (const auto& pair : pairs) {
        if (used[pair.left] || used[pair.right]) continue;
        used[pair.left] = used[pair.right] = true;
        result.push_back(pair.observation);
    }
    return result;
}

}  // namespace autoaim
