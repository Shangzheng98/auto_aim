#include "autoaim/config.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
namespace fs = std::filesystem;
using autoaim::Color;
using autoaim::Config;
using autoaim::loadConfig;

struct Fixture {
    fs::path dir = fs::temp_directory_path() / ("autoaim-config-" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));

    Fixture() {
        if (!fs::create_directory(dir)) throw std::runtime_error("cannot create test directory");
    }

    ~Fixture() {
        std::error_code ec;
        fs::remove_all(dir, ec);
    }

    Config read(const std::string& yaml) const {
        const auto path = dir / "input.yml";
        std::ofstream data(path);
        data << "%YAML:1.0\n---\n" << yaml << '\n';
        data.close();
        if (!data) throw std::runtime_error("cannot write test input");
        return loadConfig(path.string());
    }
};

void check(bool condition, const std::string& reason) {
    if (!condition) throw std::runtime_error(reason);
}

void checkDefaults(const Config& c) {
    check(c.color == Color::Red && c.brightness_threshold == 60 && c.color_threshold == 16 &&
          c.min_color_fraction == 0.5 && c.min_area == 20 && c.max_area == 100000 &&
          c.max_tilt_deg == 30 && c.max_angle_gap_deg == 8 && c.min_height_ratio == 0.7 &&
          c.max_center_intensity == 50 && c.use_roi && c.rescan_interval == 100 &&
          c.max_misses == 15 && c.roi_scale == 2.5 && c.depth_radius == 2,
          "unexpected default values");
}

template <class F>
void expectInvalid(F test, const std::string& input) {
    try {
        test();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("accepted invalid configuration: " + input);
}
}  // namespace

int main(int argc, char** argv) try {
    check(argc == 2, "usage: config_test path/to/default.yml");
    checkDefaults(Config{});
    checkDefaults(loadConfig(argv[1]));

    const Fixture fixture;
    const auto custom = fixture.read("color: blue\nuse_roi: 0\nmax_misses: 3\n"
                                     "rescan_interval: 1\nroi_scale: 1\ndepth_radius: 0");
    check(custom.color == Color::Blue && !custom.use_roi && custom.max_misses == 3 &&
          custom.rescan_interval == 1 && custom.roi_scale == 1 && custom.depth_radius == 0 &&
          custom.min_area == 20 && custom.color_threshold == 16, "partial override failed");

    for (const std::string input : {
            "colour: blue", "color: green", "color: 1", "color: blue\ncolor: red",
            "use_roi: 2", "use_roi: true", "brightness_threshold: 256", "color_threshold: -1",
            "max_misses: 2", "max_misses: 4.5", "rescan_interval: 0", "min_color_fraction: 1.1",
            "min_height_ratio: 0", "min_area: -1", "min_area: 50\nmax_area: 50",
            "roi_scale: 0.9", "roi_scale: 21", "roi_scale: '2.0'", "max_area: .Inf",
            "max_tilt_deg: .Nan", "max_angle_gap_deg: 181", "max_center_intensity: 256",
            "depth_radius: -1", "depth_radius: 65", "depth_radius: [2]", "use_roi: 4294967297"}) {
        expectInvalid([&] { fixture.read(input); }, input);
    }

    Config bad;
    bad.min_area = std::numeric_limits<double>::quiet_NaN();
    expectInvalid([&] { bad.validate(); }, "NaN in memory");
    std::cout << "Configuration tests passed\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
