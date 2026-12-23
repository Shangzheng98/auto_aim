#include "autoaim/source.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace {
namespace fs = std::filesystem;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

template <class F>
void expectError(F fn) {
    try {
        fn();
    } catch (const std::exception&) {
        return;
    }
    throw std::runtime_error("Invalid input was accepted");
}

struct TempDir {
    fs::path path = fs::temp_directory_path() / ("autoaim-" + std::to_string(std::random_device{}()));
    TempDir() { require(fs::create_directory(path), "Cannot create temporary directory"); }
    ~TempDir() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};

void testImage(const fs::path& dir) {
    const auto first = dir / fs::u8path("灯条001.BMP");
    const auto second = dir / fs::u8path("灯条002.BMP");
    std::vector<unsigned char> bytes;
    cv::Mat gray(12, 16, CV_8UC1, cv::Scalar(84));
    require(cv::imencode(".bmp", gray, bytes), "BMP encoding failed");
    for (const auto& name : {first, second}) {
        std::ofstream file(name, std::ios::binary);
        file.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        require(file.good(), "Cannot write image fixture");
    }

    auto source = autoaim::openFile(first.u8string());
    autoaim::Frame frame;
    frame.depth_m = cv::Mat::ones(1, 1, CV_32FC1);
    frame.deproject = [](cv::Point2f, float) { return cv::Point3f{}; };
    require(source->next(frame), "Missing still image");
    require(!frame.deproject && frame.depth_m.empty(), "Stale camera metadata");
    require(frame.bgr.type() == CV_8UC3 && frame.bgr.size() == gray.size() &&
            frame.bgr.at<cv::Vec3b>(0, 0) == cv::Vec3b(84, 84, 84), "Expected 8-bit BGR");
    require(!source->next(frame) && frame.bgr.empty(), "Still image treated as sequence");
}

void testVideo(const fs::path& dir) {
    const auto path = (dir / "frames.avi").u8string();
    const cv::Size size(64, 48);
    cv::VideoWriter writer(path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 12, size);
    if (!writer.isOpened()) {
        std::cout << "SKIP video fixture (no MJPEG writer)\n";
        return;
    }
    writer.write(cv::Mat(size, CV_8UC3, cv::Scalar(255, 0, 0)));
    writer.write(cv::Mat(size, CV_8UC3, cv::Scalar(0, 0, 255)));
    writer.release();
    if (!cv::VideoCapture(path).isOpened()) {
        std::cout << "SKIP video fixture (no MJPEG reader)\n";
        return;
    }
    auto source = autoaim::openFile(path);
    autoaim::Frame frame;
    require(source->next(frame) && frame.bgr.type() == CV_8UC3 && frame.bgr.size() == size &&
            cv::mean(frame.bgr)[0] > 200, "Expected blue first video frame");
    require(source->next(frame) && cv::mean(frame.bgr)[2] > 200, "Expected red second video frame");
    require(!source->next(frame) && frame.bgr.empty(), "Video did not end cleanly");
}
}  // namespace

int main() {
    try {
        TempDir temp;
        const auto invalid = temp.path / "bad.jpg";
        expectError([] { autoaim::openCamera(-1); });
        expectError([] { autoaim::openFile(""); });
        expectError([&] { autoaim::openFile(temp.path.u8string()); });
        expectError([&] { autoaim::openFile(invalid.u8string()); });
        std::ofstream(invalid) << "unreadable";
        expectError([&] { autoaim::openFile(invalid.u8string()); });
        testImage(temp.path);
        testVideo(temp.path);
        std::cout << "Frame source tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
