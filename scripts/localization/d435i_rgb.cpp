#include <librealsense2/rs.hpp>

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

int main()
{
    try {
        rs2::context context;
        rs2::config config;
        const auto devices = context.query_devices();
        std::string serial;
        for (const auto &device : devices) {
            const std::string name = device.get_info(RS2_CAMERA_INFO_NAME);
            if (name.find("D435I") == std::string::npos && name.find("D435i") == std::string::npos) {
                continue;
            }
            if (!serial.empty()) {
                throw std::runtime_error("Connect one D435i for the bench test.");
            }
            serial = device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        }
        if (serial.empty()) {
            throw std::runtime_error("No D435i found. Check USB and device access.");
        }

        config.enable_device(serial);
        config.enable_stream(RS2_STREAM_COLOR, 1280, 720, RS2_FORMAT_BGR8, 30);
        rs2::pipeline pipeline(context);
        auto profile = pipeline.start(config);
        auto intrinsics = profile.get_stream(RS2_STREAM_COLOR)
            .as<rs2::video_stream_profile>().get_intrinsics();
        const bool distortion_is_zero = std::all_of(std::begin(intrinsics.coeffs),
            std::end(intrinsics.coeffs), [](float coefficient) { return coefficient == 0.f; });
        if (!distortion_is_zero && intrinsics.model != RS2_DISTORTION_BROWN_CONRADY &&
            intrinsics.model != RS2_DISTORTION_NONE) {
            throw std::runtime_error(std::string("Unsupported RGB calibration model: ") +
                                     rs2_distortion_to_string(intrinsics.model));
        }
        // One calibration line, followed by packed BGR frames of the agreed size.
        std::cout << std::setprecision(10) << intrinsics.width << ' ' << intrinsics.height
                  << ' ' << intrinsics.fx << ' ' << intrinsics.fy
                  << ' ' << intrinsics.ppx << ' ' << intrinsics.ppy;
        for (const float coefficient : intrinsics.coeffs) {
            std::cout << ' ' << (intrinsics.model == RS2_DISTORTION_NONE ? 0.f : coefficient);
        }
        std::cout << std::endl;

        const auto row_bytes = intrinsics.width * 3;
        while (std::cout) {
            auto color = pipeline.wait_for_frames(3500).get_color_frame();
            if (!color) {
                throw std::runtime_error("No RGB frame received from the D435i.");
            }
            const auto *data = static_cast<const char *>(color.get_data());
            const int stride = color.get_stride_in_bytes();
            if (stride == row_bytes) {
                std::cout.write(data, row_bytes * intrinsics.height);
            } else {
                for (int row = 0; row < intrinsics.height; ++row) {
                    std::cout.write(data + row * stride, row_bytes);
                }
            }
            std::cout.flush();
        }
    } catch (const std::exception &error) {
        std::cerr << "D435i capture: " << error.what() << '\n';
        return 1;
    }
}
