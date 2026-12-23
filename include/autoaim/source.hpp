#pragma once

#include <opencv2/core.hpp>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace autoaim {

using Deproject = std::function<std::optional<cv::Point3f>(cv::Point2f, float)>;

struct Frame {
    cv::Mat bgr;        // CV_8UC3, BGR
    cv::Mat depth_m;    // Optional CV_32FC1, registered to bgr. Zero denotes no depth.
    Deproject deproject;
};

class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual bool next(Frame& frame) = 0;
    virtual bool isStill() const { return false; }
};

std::unique_ptr<FrameSource> openFile(const std::string& path);
std::unique_ptr<FrameSource> openCamera(int index);
#ifdef AUTOAIM_WITH_REALSENSE
std::unique_ptr<FrameSource> openRealSense(int width, int height, int fps);
#endif

}  // namespace autoaim
