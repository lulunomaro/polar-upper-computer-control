// Validate the shipped detector contract without compiling a CPU/GPU device model.
#include <openvino/runtime/core.hpp>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <iostream>
#include <stdexcept>
int main(int argc, char** argv) {
    try {
        if (argc != 3) throw std::runtime_error("usage: test_config_model_shape config.yaml models_directory");
        const auto config = YAML::LoadFile(argv[1])["detector"];
        if (!config) throw std::runtime_error("missing detector configuration");
        const auto name = config["model_location"].as<std::string>();
        if (std::filesystem::path{name}.filename() != "shenzhen-0526.onnx")
            throw std::runtime_error("this regression checks the shipped ShenZhen0526 NCHW model");
        ov::Core core;
        const auto model = core.read_model((std::filesystem::path{argv[2]} / name).string());
        const auto shape = model->input().get_shape();
        const auto rows = config["input_rows"].as<std::size_t>();
        const auto cols = config["input_cols"].as<std::size_t>();
        if (shape.size() != 4 || shape[0] != 1 || shape[1] != 3 || shape[2] != rows || shape[3] != cols)
            throw std::runtime_error("configured detector dimensions do not match fixed NCHW model input");
        std::cout << "PASS: configured " << rows << 'x' << cols << " matches shipped model input; no inference or GPU selection\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
