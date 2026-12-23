#include "autoaim/pipeline.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using autoaim::Config;
using autoaim::Frame;
using autoaim::Light;
using autoaim::Pipeline;
using autoaim::Result;
using autoaim::matchLights;

const cv::Rect full(0, 0, 640, 480);
const cv::Scalar red(0, 0, 255), blue(255, 0, 0), white(255, 255, 255);

void check(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

Frame blank(cv::Size size = full.size()) {
    return {cv::Mat::zeros(size, CV_8UC3), {}, {}};
}

void addPair(Frame& frame, int x, cv::Scalar color = red) {
    for (int dx : {-40, 40})
        cv::rectangle(frame.bgr, cv::Rect(x + dx - 3, 223, 7, 35), color, cv::FILLED);
}

bool foundAt(const Result& result, float x) {
    return result.observation && std::abs(result.observation->center.x - x) < 2 &&
           std::abs(result.observation->center.y - 240) < 2;
}

void testColors() {
    auto image = blank();
    check(!Pipeline().process(image).observation, "false detection on black image");
    addPair(image, 320);
    check(foundAt(Pipeline().process(image), 320), "missed red pair");
    for (int y : {223, 257}) {
        auto& pixel = image.bgr.at<cv::Vec3b>(y, 277);
        pixel = {255, 255, 255};
        check(foundAt(Pipeline().process(image), 320), "one white corner hid a red pair");
        pixel = {0, 0, 255};
    }
    addPair(image, 320, white);
    for (int x : {277, 357}) image.bgr.at<cv::Vec3b>(223, x) = {0, 0, 255};
    check(!Pipeline().process(image).observation, "red corners accepted as red bars");

    Config config;
    config.color = autoaim::Color::Blue;
    addPair(image, 320, blue);
    check(foundAt(Pipeline(config).process(image), 320), "missed saturated blue pair");
    check(!Pipeline().process(image).observation, "blue accepted in red mode");
    addPair(image, 320);
    check(!Pipeline(config).process(image).observation, "red accepted in blue mode");
}

void testMatching() {
    cv::Mat gray = cv::Mat::zeros(full.size(), CV_8UC1);
    const Light a{{100, 240}, 4, 40, 0}, b{{180, 240}, 4, 30, 0};
    for (const auto& pair : {std::vector<Light>{a, b}, std::vector<Light>{b, a}}) {
        const auto matches = matchLights(pair, gray, {});
        check(matches.size() == 1 && matches.front().center.x == 140, "asymmetric height check");
    }
    check(matchLights({a}, gray, {}).empty(), "single bar formed a pair");
    check(matchLights({a, b}, cv::Mat(full.size(), CV_8UC1, cv::Scalar(255)), {}).empty(),
          "bright center was not rejected");

    // Pair 0-1 costs 6, pair 0-2 costs 5. Pair 1-2 exceeds the allowed angle gap.
    std::vector<Light> bars{{{100, 240}, 4, 40, 4}, {{175, 240}, 4, 40, 0},
                            {{240, 240}, 4, 40, 9}};
    const auto byX = [](const Light& l, const Light& r) { return l.center.x < r.center.x; };
    do {
        const auto matches = matchLights(bars, gray, {});
        check(matches.size() == 1 && matches.front().center.x == 170 && matches.front().cost == 5,
              "pair cost or assignment depends on unrelated bars or input order");
    } while (std::next_permutation(bars.begin(), bars.end(), byX));
}

void testRescan() {
    Pipeline pipeline;
    auto scene = blank();
    addPair(scene, 120);
    for (int n = 1; n <= 103; ++n) {
        if (n == 2) addPair(scene, 320);
        const auto result = pipeline.process(scene);
        check(foundAt(result, 120), "stationary object changed during rescan");
        if (n == 100) check(result.region != full, "missing local search before rescan");
        if (n == 101) check(result.region == full && result.candidates == 2, "missing full rescan");
    }
    pipeline.reset();
    const auto reset = pipeline.process(scene);
    check(reset.region == full && foundAt(reset, 320), "reset retained prior object");
    auto resized = blank({800, 480});
    addPair(resized, 700);
    const auto changed = pipeline.process(resized);
    check(changed.region == cv::Rect(0, 0, 800, 480) && foundAt(changed, 700),
          "resolution change retained stale region");
}

void testRecovery() {
    Pipeline pipeline;
    auto scene = blank();
    addPair(scene, 320);
    check(foundAt(pipeline.process(scene), 320), "missing initial observation");
    const auto black = blank();
    std::vector<int> widths;
    for (int i = 0; i < 15; ++i) {
        const auto result = pipeline.process(black);
        check(!result.observation && result.candidates == 0, "stale result during loss");
        widths.push_back(result.region.width);
    }
    check(widths[0] < widths[5] && widths[5] < widths[10] && widths[14] < full.width,
          "search region did not expand in stages");
    auto other = blank();
    addPair(other, 520);
    const auto recovered = pipeline.process(other);
    check(recovered.region == full, "no full search after 15 missed frames");
    check(foundAt(recovered, 520), "new object was not reacquired");

    Config config;
    config.use_roi = false;
    Pipeline noRoi(config);
    noRoi.process(scene);
    check(noRoi.process(other).region == full, "ROI remained active when disabled");
}

void testInvalidInputs() {
    for (const auto& image : {cv::Mat(), cv::Mat(4, 4, CV_8UC1), cv::Mat(4, 4, CV_32FC3)}) {
        try {
            Pipeline().process({image, {}, {}});
        } catch (const std::invalid_argument&) {
            continue;
        }
        throw std::runtime_error("invalid BGR input was accepted");
    }
}
}  // namespace

int main() try {
    cv::setNumThreads(1);
    testColors();
    testMatching();
    testRescan();
    testRecovery();
    testInvalidInputs();
    std::cout << "Vision regression tests passed\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
