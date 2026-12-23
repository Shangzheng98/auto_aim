#include "autoaim/source.hpp"

#include <librealsense2/rs.hpp>
#include <librealsense2/rsutil.h>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace autoaim {
namespace {

// The view borrows SDK storage. Copy or convert it before releasing the frameset.
cv::Mat view(const rs2::video_frame& frame, int type) {
    return cv::Mat(frame.get_height(), frame.get_width(), type,
                   const_cast<void*>(frame.get_data()), frame.get_stride_in_bytes());
}

std::optional<cv::Point3f> deprojectPixel(const rs2_intrinsics& intrinsics,
                                         cv::Point2f pixel, float depth_m) {
    // The SDK cannot invert the forward-only Modified Brown-Conrady model.
    if (intrinsics.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY ||
        !(intrinsics.fx > 0 && intrinsics.fy > 0) ||
        !(pixel.x >= 0 && pixel.x < intrinsics.width &&
          pixel.y >= 0 && pixel.y < intrinsics.height) ||
        !std::isfinite(depth_m) || depth_m <= 0) {
        return std::nullopt;
    }
    const float uv[] = {pixel.x, pixel.y};
    float xyz[3]{};
    rs2_deproject_pixel_to_point(xyz, &intrinsics, uv, depth_m);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
        return std::nullopt;
    }
    return cv::Point3f{xyz[0], xyz[1], xyz[2]};
}

class RealSenseSource final : public FrameSource {
public:
    RealSenseSource(int width, int height, int fps) {
        if (width <= 0 || height <= 0 || fps <= 0) {
            throw std::invalid_argument("RealSense width, height and fps must be positive");
        }
        rs2::config config;
        config.enable_stream(RS2_STREAM_COLOR, width, height, RS2_FORMAT_BGR8, fps);
        config.enable_stream(RS2_STREAM_DEPTH, width, height, RS2_FORMAT_Z16, fps);
        pipeline_.start(config);
    }

    bool next(Frame& frame) override {
        const auto aligned = align_to_color_.process(pipeline_.wait_for_frames());
        const auto color = aligned.get_color_frame();
        const auto depth = aligned.get_depth_frame();
        if (!color || !depth || color.get_profile().format() != RS2_FORMAT_BGR8 ||
            depth.get_profile().format() != RS2_FORMAT_Z16 ||
            color.get_width() != depth.get_width() || color.get_height() != depth.get_height()) {
            throw std::runtime_error("RealSense did not provide an aligned BGR8/Z16 pair");
        }

        const float units = depth.get_units();
        if (!std::isfinite(units) || units <= 0) {
            throw std::runtime_error("Invalid RealSense depth scale");
        }
        const auto intrinsics = depth.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
        Frame result;
        result.bgr = view(color, CV_8UC3).clone();
        view(depth, CV_16UC1).convertTo(result.depth_m, CV_32FC1, units);
        result.deproject = [intrinsics](cv::Point2f pixel, float depth_m) {
            return deprojectPixel(intrinsics, pixel, depth_m);
        };
        frame = std::move(result);
        return true;
    }

private:
    rs2::pipeline pipeline_;
    rs2::align align_to_color_{RS2_STREAM_COLOR};
};

}  // namespace

std::unique_ptr<FrameSource> openRealSense(int width, int height, int fps) {
    return std::make_unique<RealSenseSource>(width, height, fps);
}

}  // namespace autoaim
