#include "autoaim/source.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <utility>
#include <vector>

namespace autoaim {
namespace {
namespace fs = std::filesystem;

bool imageExtension(const fs::path& path) {
    auto ext = path.extension().u8string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp" ||
           ext == ".webp" || ext == ".tif" || ext == ".tiff" || ext == ".ppm" ||
           ext == ".pgm";
}

class ImageSource final : public FrameSource {
public:
    explicit ImageSource(const fs::path& path) {
        // Native filesystem paths preserve Unicode even with narrow OpenCV file APIs.
        std::ifstream file(path, std::ios::binary);
        const std::vector<unsigned char> bytes(std::istreambuf_iterator<char>{file}, {});
        if (!bytes.empty()) image_ = cv::imdecode(bytes, cv::IMREAD_COLOR);
        if (image_.empty()) throw std::runtime_error("Cannot decode image: " + path.u8string());
    }

    bool isStill() const override { return true; }

    bool next(Frame& frame) override {
        frame = {};
        if (image_.empty()) return false;
        frame.bgr = std::move(image_);
        return true;
    }

private:
    cv::Mat image_;
};

class CaptureSource final : public FrameSource {
public:
    explicit CaptureSource(const std::string& path) : capture_(path), camera_(false) {
        if (!capture_.isOpened()) throw std::runtime_error("Cannot open video: " + path);
    }

    explicit CaptureSource(int index) : capture_(index), camera_(true) {
        if (!capture_.isOpened())
            throw std::runtime_error("Cannot open camera " + std::to_string(index));
    }

    bool next(Frame& frame) override {
        frame = {};
        cv::Mat raw;
        if (!capture_.read(raw) || raw.empty()) {
            if (camera_) throw std::runtime_error("Camera frame unavailable");
            if (!received_) throw std::runtime_error("Video contains no decodable frames");
            return false;
        }
        switch (raw.type()) {
            case CV_8UC3: frame.bgr = std::move(raw); break;
            case CV_8UC1: cv::cvtColor(raw, frame.bgr, cv::COLOR_GRAY2BGR); break;
            case CV_8UC4: cv::cvtColor(raw, frame.bgr, cv::COLOR_BGRA2BGR); break;
            default: throw std::runtime_error("Unsupported video frame format");
        }
        received_ = true;
        return true;
    }

private:
    cv::VideoCapture capture_;
    bool camera_;
    bool received_ = false;
};

}  // namespace

std::unique_ptr<FrameSource> openFile(const std::string& path) {
    if (path.empty()) throw std::invalid_argument("Empty input path");
    const auto file = fs::u8path(path);
    if (!fs::is_regular_file(file)) throw std::runtime_error("Input file not found: " + path);
    // Never give numbered still images to VideoCapture's image-sequence backend.
    if (imageExtension(file) || cv::haveImageReader(path))
        return std::make_unique<ImageSource>(file);
    return std::make_unique<CaptureSource>(path);
}

std::unique_ptr<FrameSource> openCamera(int index) {
    if (index < 0) throw std::invalid_argument("Camera index must be nonnegative");
    return std::make_unique<CaptureSource>(index);
}

}  // namespace autoaim
