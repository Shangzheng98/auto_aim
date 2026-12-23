#pragma once

#include <string>

namespace autoaim {

enum class Color { Red, Blue };

struct Config {
    Color color = Color::Red;
    int brightness_threshold = 60;
    int color_threshold = 16;
    double min_color_fraction = 0.5;
    double min_area = 20;
    double max_area = 1e5;
    double max_tilt_deg = 30;
    double max_angle_gap_deg = 8;
    double min_height_ratio = 0.7;
    double max_center_intensity = 50;
    bool use_roi = true;
    int rescan_interval = 100;
    int max_misses = 15;
    double roi_scale = 2.5;
    int depth_radius = 2;

    void validate() const;
};

// Load a single flat OpenCV YAML mapping. Unspecified fields keep their defaults.
Config loadConfig(const std::string& path);

}  // namespace autoaim
