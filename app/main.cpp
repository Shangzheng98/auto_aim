#include "autoaim/pipeline.hpp"
#include "autoaim/source.hpp"

#include <opencv2/imgproc.hpp>
#ifdef AUTOAIM_WITH_GUI
#include <opencv2/highgui.hpp>
#endif

#include <algorithm>
#include <charconv>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace autoaim;

constexpr char usage[] =
    "Auto Aim 2.0 | passive LED marker detection\n"
    "Usage: auto_aim (--demo | --input FILE | --camera INDEX | --realsense)\n"
    "                [--config FILE] [--limit N] [--show] [--quiet]\n"
    "                [--width W --height H --fps F]  (RealSense only)\n"
    "CSV goes to stdout, timing summary to stderr. --quiet skips CSV.\n"
    "--demo generates 120 synthetic frames. --show requires the GUI build.\n";

struct Options {
    std::string mode, input, config;
    int camera = 0, limit = 0, width = 640, height = 480, fps = 60;
    bool show = false, quiet = false;
};

int integer(const std::string& arg, int minimum) {
    int n = 0;
    const auto end = arg.data() + arg.size();
    const auto parsed = std::from_chars(arg.data(), end, n);
    if (parsed.ec != std::errc() || parsed.ptr != end || n < minimum)
        throw std::invalid_argument("Invalid numeric argument: " + arg);
    return n;
}

Options parse(int argc, char** argv) {
    Options opts;
    bool stream_options = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        auto value = [&]() -> std::string {
            if (++i >= argc || !*argv[i] || std::string(argv[i]).find("--") == 0)
                throw std::invalid_argument("Missing value for " + arg);
            return argv[i];
        };
        if (arg == "--demo" || arg == "--input" || arg == "--camera" || arg == "--realsense") {
            if (!opts.mode.empty()) throw std::invalid_argument("Choose just one input source");
            opts.mode = arg;
            if (arg == "--input") opts.input = value();
            if (arg == "--camera") opts.camera = integer(value(), 0);
        } else if (arg == "--config") opts.config = value();
        else if (arg == "--limit") opts.limit = integer(value(), 1);
        else if (arg == "--show") opts.show = true;
        else if (arg == "--quiet") opts.quiet = true;
        else if (arg == "--width" || arg == "--height" || arg == "--fps") {
            stream_options = true;
            const int n = integer(value(), 1);
            if (arg == "--width") opts.width = n;
            else if (arg == "--height") opts.height = n;
            else opts.fps = n;
        } else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (opts.mode.empty()) throw std::invalid_argument("Choose one input source");
    if (stream_options && opts.mode != "--realsense")
        throw std::invalid_argument("--width, --height and --fps require --realsense");
#ifndef AUTOAIM_WITH_GUI
    if (opts.show) throw std::invalid_argument("Rebuild with -DAUTOAIM_WITH_GUI=ON for --show");
#endif
    return opts;
}

// Reproduce the original 101st-frame switch with no external assets or devices.
class DemoSource final : public FrameSource {
public:
    explicit DemoSource(Color color) : color_(color == Color::Red ?
                                            cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0)) {}
    bool next(Frame& frame) override {
        frame = {};
        if (number_ >= 120) return false;
        ++number_;
        frame.bgr = cv::Mat::zeros(480, 640, CV_8UC3);
        const auto draw = [&](int x) {
            for (int dx : {-40, 40}) {
                cv::rectangle(frame.bgr, cv::Rect(x + dx - 3, 223, 7, 35), color_, cv::FILLED);
            }
        };
        draw(120);
        if (number_ >= 2) draw(320);
        return true;
    }

private:
    int number_ = 0;
    cv::Scalar color_;
};

std::unique_ptr<FrameSource> openSource(const Options& opt, Color color) {
    if (opt.mode == "--demo") return std::make_unique<DemoSource>(color);
    if (opt.mode == "--input") return openFile(opt.input);
    if (opt.mode == "--camera") return openCamera(opt.camera);
#ifdef AUTOAIM_WITH_REALSENSE
    return openRealSense(opt.width, opt.height, opt.fps);
#else
    throw std::invalid_argument("Rebuild with -DAUTOAIM_WITH_REALSENSE=ON for --realsense");
#endif
}

void printRow(std::uint64_t frame, const Result& result, double ms) {
    std::cout << frame << ',' << result.observation.has_value() << ',' << result.candidates << ',';
    if (result.observation) {
        const auto& p = result.observation->center;
        std::cout << p.x << ',' << p.y;
    } else std::cout << ',';
    std::cout << ',';
    if (result.depth_m) std::cout << *result.depth_m;
    std::cout << ',';
    if (result.xyz_m) {
        const auto& p = *result.xyz_m;
        std::cout << p.x << ',' << p.y << ',' << p.z;
    } else std::cout << ",,";
    const auto& r = result.region;
    std::cout << ',' << r.x << ',' << r.y << ',' << r.width << ',' << r.height << ',' << ms << '\n';
}

#ifdef AUTOAIM_WITH_GUI
bool preview(const Frame& frame, const Result& result, bool still) {
    cv::Mat image = frame.bgr.clone();
    cv::rectangle(image, result.region, {0, 180, 255}, 1);
    if (result.observation) {
        cv::rectangle(image, result.observation->bounds, {60, 230, 60}, 2);
        cv::circle(image, result.observation->center, 3, {255, 255, 255}, -1);
    }
    cv::imshow("Auto Aim 2.0", image);
    const int key = cv::waitKey(still ? 0 : 1);
    return key != 'q' && key != 27;
}
#endif

int run(const Options& opts) {
    const Config config = opts.config.empty() ? Config{} : loadConfig(opts.config);
    auto source = openSource(opts, config.color);
    Pipeline pipeline(config);
    using Clock = std::chrono::steady_clock;
    std::uint64_t frames = 0, found = 0;
    constexpr std::size_t window = 4096;
    std::vector<double> times;
    times.reserve(window);
    if (!opts.quiet)
        std::cout << "frame,found,candidates,u_px,v_px,depth_m,x_m,y_m,z_m,roi_x,roi_y,roi_w,roi_h,process_ms\n"
                  << std::fixed << std::setprecision(4);

    Frame frame;
    while ((!opts.limit || frames < static_cast<std::uint64_t>(opts.limit)) && source->next(frame)) {
        const auto start = Clock::now();
        const auto result = pipeline.process(frame);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (times.size() < window) times.push_back(ms);
        else times[frames % window] = ms;
        ++frames;
        found += result.observation.has_value();
        if (!opts.quiet) printRow(frames, result, ms);
#ifdef AUTOAIM_WITH_GUI
        if (opts.show && !preview(frame, result, source->isStill())) break;
#endif
    }
    if (times.empty()) throw std::runtime_error("No frames received");
    std::sort(times.begin(), times.end());
    std::cerr << "frames=" << frames << " detected=" << found << " timing_frames=" << times.size()
              << " p50_ms=" << times[(times.size() - 1) / 2]
              << " p95_ms=" << times[(times.size() * 95 + 99) / 100 - 1] << '\n';
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << usage;
        return 0;
    }
    try {
        return run(parse(argc, argv));
    } catch (const std::exception& e) {
        std::cerr << "auto_aim: " << e.what() << '\n' << usage;
        return 1;
    }
}
