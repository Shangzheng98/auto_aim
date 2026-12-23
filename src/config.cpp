#include "autoaim/config.hpp"

#include <opencv2/core.hpp>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <stdexcept>

namespace autoaim {
namespace {

void require(bool ok, const std::string& message) {
    if (!ok) throw std::invalid_argument(message);
}

// OpenCV 4.10 narrows YAML integer literals before exposing FileNodes, so e.g.
// 4294967297 would otherwise pass validation as 1. Check scalars before parsing.
void checkIntegerLiterals(const std::string& yaml) {
    for (const char* p = yaml.c_str(); *p; ++p) {
        if (*p == '#') {
            while (p[1] && p[1] != '\n') ++p;
        } else if (*p == ':') {
            char* end = nullptr;
            const auto value = std::strtoll(p + 1, &end, 0);
            if (*end == '.' || *end == 'E' || *end == 'e') continue;
            require(value >= std::numeric_limits<int>::min() && value <= std::numeric_limits<int>::max(),
                    "integer literal exceeds the OpenCV YAML range");
        }
    }
}

int integer(const cv::FileNode& node) {
    require(node.isInt(), node.name() + " must be an integer");
    return static_cast<int>(node);
}

double number(const cv::FileNode& node) {
    require(node.isReal() || node.isInt(), node.name() + " must be numeric");
    return node.real();
}

void apply(Config& cfg, const cv::FileNode& node) {
    const auto key = node.name();
    if (key == "color") {
        require(node.isString() && (node.string() == "red" || node.string() == "blue"),
                "color must be red or blue");
        cfg.color = node.string() == "red" ? Color::Red : Color::Blue;
    } else if (key == "use_roi") {
        const int value = integer(node);
        require(value == 0 || value == 1, "use_roi must be 0 or 1");
        cfg.use_roi = value != 0;
    } else if (key == "brightness_threshold") cfg.brightness_threshold = integer(node);
    else if (key == "color_threshold") cfg.color_threshold = integer(node);
    else if (key == "min_color_fraction") cfg.min_color_fraction = number(node);
    else if (key == "min_area") cfg.min_area = number(node);
    else if (key == "max_area") cfg.max_area = number(node);
    else if (key == "max_tilt_deg") cfg.max_tilt_deg = number(node);
    else if (key == "max_angle_gap_deg") cfg.max_angle_gap_deg = number(node);
    else if (key == "min_height_ratio") cfg.min_height_ratio = number(node);
    else if (key == "max_center_intensity") cfg.max_center_intensity = number(node);
    else if (key == "rescan_interval") cfg.rescan_interval = integer(node);
    else if (key == "max_misses") cfg.max_misses = integer(node);
    else if (key == "roi_scale") cfg.roi_scale = number(node);
    else if (key == "depth_radius") cfg.depth_radius = integer(node);
    else throw std::invalid_argument("unknown configuration key: " + key);
}

}  // namespace

void Config::validate() const {
    require(color == Color::Red || color == Color::Blue, "invalid color");
    require(brightness_threshold >= 0 && brightness_threshold <= 255,
            "brightness_threshold must be in [0, 255]");
    require(color_threshold >= 0 && color_threshold <= 255, "color_threshold must be in [0, 255]");
    require(min_color_fraction > 0 && min_color_fraction <= 1, "min_color_fraction must be in (0, 1]");
    require(min_area >= 0 && min_area < max_area && std::isfinite(max_area),
            "areas must be finite with 0 <= min_area < max_area");
    require(max_tilt_deg >= 0 && max_tilt_deg <= 90, "max_tilt_deg must be in [0, 90]");
    require(max_angle_gap_deg >= 0 && max_angle_gap_deg <= 180,
            "max_angle_gap_deg must be in [0, 180]");
    require(min_height_ratio > 0 && min_height_ratio <= 1, "min_height_ratio must be in (0, 1]");
    require(max_center_intensity >= 0 && max_center_intensity <= 255,
            "max_center_intensity must be in [0, 255]");
    require(rescan_interval >= 1, "rescan_interval must be at least 1");
    require(max_misses >= 3, "max_misses must be at least 3");
    require(roi_scale >= 1 && roi_scale <= 20, "roi_scale must be in [1, 20]");
    require(depth_radius >= 0 && depth_radius <= 64, "depth_radius must be in [0, 64]");
}

Config loadConfig(const std::string& path) {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("cannot open configuration: " + path);
    const std::string yaml(std::istreambuf_iterator<char>{stream}, {});
    checkIntegerLiterals(yaml);
    cv::FileStorage file(yaml, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!file.isOpened()) throw std::runtime_error("cannot parse configuration: " + path);
    const auto root = file.root();
    require(root.isMap() && file.root(1).empty(), "expected a single YAML mapping");
    std::set<std::string> seen;
    Config cfg;
    for (const auto& node : root) {
        require(seen.insert(node.name()).second, "duplicate configuration key: " + node.name());
        apply(cfg, node);
    }
    cfg.validate();
    return cfg;
}

}  // namespace autoaim
