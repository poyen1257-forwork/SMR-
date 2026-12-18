#pragma once

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <algorithm>
#include <cctype>
#include <climits>
#include <cmath>
#include <stdexcept>
#include <string>

namespace faro_bridge {

enum class SourceMode { Simulator, Hardware };

struct Config {
    SourceMode source_mode = SourceMode::Simulator;
    std::string tracker_address = "128.128.128.100";
    std::string username;
    std::string password;
    bool initialize_tracker = true;
    bool enable_tracking = true;
    bool show_simulator_gui = false;
    double measurement_interval_s = 0.1;
    int samples_per_observation = 2000;
    std::string tcp_host = "127.0.0.1";
    unsigned short tcp_port = 5022;
    bool aim_initial_target = true;
    double initial_x_m = 1.0;
    double initial_y_m = 1.0;
    double initial_z_m = 0.0;
};

inline const char* source_mode_name(SourceMode mode) {
    return mode == SourceMode::Simulator ? "simulator" : "hardware";
}

inline std::string tracker_constructor_id(const Config& config) {
    return config.source_mode == SourceMode::Simulator
        ? "TrackerKeystoneSim" : config.tracker_address;
}

inline std::string ini_value(const std::string& path, const char* section,
                             const char* key, const char* fallback) {
    char value[2048]{};
    const DWORD length = GetPrivateProfileStringA(
        section, key, fallback, value, sizeof(value), path.c_str());
    if (length >= sizeof(value) - 1) {
        throw std::runtime_error(std::string("Configuration value too long: ") + key);
    }
    const std::string text(value, length);
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

inline std::string lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
        [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    return text;
}

inline bool ini_bool(const std::string& path, const char* section,
                     const char* key, bool fallback) {
    const std::string text = lower(ini_value(path, section, key, fallback ? "true" : "false"));
    if (text == "true" || text == "1") return true;
    if (text == "false" || text == "0") return false;
    throw std::runtime_error(std::string("Expected true/false: ") + key);
}

inline double ini_number(const std::string& path, const char* section,
                         const char* key, const char* fallback) {
    const std::string text = ini_value(path, section, key, fallback);
    try {
        size_t used = 0;
        const double value = std::stod(text, &used);
        if (used == text.size() && std::isfinite(value)) return value;
    } catch (const std::exception&) {
    }
    throw std::runtime_error(std::string("Expected finite number: ") + key);
}

inline int ini_positive_int(const std::string& path, const char* section,
                            const char* key, const char* fallback, int maximum) {
    const std::string text = ini_value(path, section, key, fallback);
    try {
        size_t used = 0;
        const long long value = std::stoll(text, &used, 10);
        if (used == text.size() && value > 0 && value <= maximum) {
            return static_cast<int>(value);
        }
    } catch (const std::exception&) {
    }
    throw std::runtime_error(std::string("Expected positive integer in range: ") + key);
}

inline Config load_config(const std::string& absolute_path) {
    const DWORD attributes = GetFileAttributesA(absolute_path.c_str());
    if (attributes == INVALID_FILE_ATTRIBUTES || (attributes & FILE_ATTRIBUTE_DIRECTORY)) {
        throw std::runtime_error("Configuration file not found: " + absolute_path);
    }
    Config config;
    const std::string mode = lower(ini_value(absolute_path, "tracker", "source_mode", ""));
    if (mode == "simulator") config.source_mode = SourceMode::Simulator;
    else if (mode == "hardware") config.source_mode = SourceMode::Hardware;
    else throw std::runtime_error("source_mode must be simulator or hardware");

    const bool simulator = config.source_mode == SourceMode::Simulator;
    config.tracker_address = ini_value(absolute_path, "tracker", "tracker_address",
                                      simulator ? "128.128.128.100" : "");
    const std::string address = lower(config.tracker_address);
    if (address.empty() || address.find("change_me") != std::string::npos ||
        address.find("placeholder") != std::string::npos ||
        address.find("set_tracker") != std::string::npos ||
        address.find("your_") != std::string::npos ||
        (!simulator && address == "trackerkeystonesim")) {
        throw std::runtime_error("Set tracker_address to the actual IP address or serial number");
    }
    config.username = ini_value(absolute_path, "tracker", "username", simulator ? "user" : "");
    config.password = ini_value(absolute_path, "tracker", "password", "");
    config.initialize_tracker = ini_bool(absolute_path, "tracker", "initialize_tracker", simulator);
    config.enable_tracking = ini_bool(absolute_path, "tracker", "enable_tracking", simulator);
    config.show_simulator_gui = ini_bool(absolute_path, "tracker", "show_simulator_gui", false);
    if (!simulator && config.show_simulator_gui) {
        throw std::runtime_error("show_simulator_gui is only available in simulator mode");
    }

    config.measurement_interval_s = ini_number(
        absolute_path, "measurement", "interval_s", "0.1");
    if (config.measurement_interval_s <= 0.0) {
        throw std::runtime_error("interval_s must be positive");
    }
    config.samples_per_observation = ini_positive_int(
        absolute_path, "measurement", "samples_per_observation", "2000", INT_MAX);
    config.tcp_host = ini_value(absolute_path, "output", "tcp_host", "127.0.0.1");
    IN_ADDR destination{};
    if (InetPtonA(AF_INET, config.tcp_host.c_str(), &destination) != 1) {
        throw std::runtime_error("tcp_host must be an IPv4 address");
    }
    config.tcp_port = static_cast<unsigned short>(ini_positive_int(
        absolute_path, "output", "tcp_port", "5022", 65535));
    config.aim_initial_target = false;
    if (simulator) {
        config.aim_initial_target = ini_bool(
            absolute_path, "simulation", "aim_initial_target", true);
        config.initial_x_m = ini_number(absolute_path, "simulation", "initial_x_m", "1");
        config.initial_y_m = ini_number(absolute_path, "simulation", "initial_y_m", "1");
        config.initial_z_m = ini_number(absolute_path, "simulation", "initial_z_m", "0");
        if (config.aim_initial_target && config.initial_x_m == 0.0 &&
            config.initial_y_m == 0.0 && config.initial_z_m == 0.0) {
            throw std::runtime_error("Simulation target cannot coincide with tracker origin");
        }
    }
    return config;
}

}  // namespace faro_bridge
