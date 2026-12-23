#include "autoaim/depth.hpp"
#include "autoaim/pipeline.hpp"

#include <opencv2/imgproc.hpp>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace autoaim;

void check(bool condition, const char* reason) {
    if (!condition) throw std::runtime_error(reason);
}

void testSample() {
    const auto nan = std::numeric_limits<float>::quiet_NaN();
    const auto inf = std::numeric_limits<float>::infinity();
    const cv::Mat depth = (cv::Mat_<float>(3, 3) << 0, 2, nan, 1, 4, 8, inf, -1, 100);
    check(sampleDepth(depth, {0, 0}, 1) == 2, "edge clipping");
    check(sampleDepth(depth, {1, 1}, 1) == 4, "ignore invalid values and outlier");
    check(sampleDepth(depth, {1, 1}, 0) == 4, "single pixel");
    check(sampleDepth(depth, {1, 0}, 1) == 3, "even median");
    check(!sampleDepth(depth, {-1, 1}, 1) && !sampleDepth(depth, {nan, 1}, 1), "invalid center");
    check(!sampleDepth(depth, {0, 0}, 0) && !sampleDepth({}, {0, 0}, 1), "unavailable depth");
}

void testPipeline() {
    Pipeline pipeline;
    Frame frame;
    frame.bgr = cv::Mat::zeros(480, 640, CV_8UC3);
    for (int x : {200, 280})
        cv::rectangle(frame.bgr, cv::Rect(x - 3, 223, 7, 35), {0, 0, 255}, cv::FILLED);
    const auto image_only = pipeline.process(frame);
    check(image_only.observation && !image_only.depth_m && !image_only.xyz_m, "2D only");

    frame.depth_m = cv::Mat::zeros(480, 640, CV_32FC1);
    frame.depth_m(cv::Rect(238, 238, 5, 5)).setTo(2.0f);
    frame.depth_m.at<float>(240, 240) = 0;
    const auto measured = pipeline.process(frame);
    check(measured.depth_m == 2 && !measured.xyz_m, "depth without intrinsics");

    int calls = 0;
    frame.deproject = [&](cv::Point2f p, float z) {
        ++calls;
        return cv::Point3f((p.x - 320) * z / 400, (p.y - 240) * z / 400, z);
    };
    const auto metric = pipeline.process(frame);
    check(metric.xyz_m && cv::norm(*metric.xyz_m - cv::Point3f(-0.4f, 0, 2)) < 1e-4,
          "deprojection needs full-image coordinates");
    frame.depth_m.setTo(0);
    const auto missing = pipeline.process(frame);
    check(missing.observation && !missing.depth_m && !missing.xyz_m && calls == 1,
          "stale XYZ or deprojection of invalid depth");

    frame.depth_m.setTo(2);
    frame.deproject = [](cv::Point2f, float) { return cv::Point3f(0, 0, -1); };
    const auto invalid = pipeline.process(frame);
    check(invalid.depth_m && !invalid.xyz_m, "invalid XYZ was accepted");

    for (const cv::Mat& bad : {cv::Mat(480, 640, CV_16UC1), cv::Mat(240, 320, CV_32FC1)}) {
        frame.depth_m = bad;
        try {
            pipeline.process(frame);
        } catch (const std::invalid_argument&) {
            continue;
        }
        throw std::runtime_error("bad depth layout was accepted");
    }
}
}  // namespace

int main() try {
    testSample();
    testPipeline();
    std::cout << "Depth tests passed\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
