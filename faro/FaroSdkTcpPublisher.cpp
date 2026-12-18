// Shared simulator/hardware publisher using the official FARO SDK and INI settings.
// Build this file with the same architecture and SDK libraries as the working
// FaroSimulatorApiDemo.cpp. It reads MeasurePointData; it does not synthesize data.

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include "FaroSdkConfig.h"
#include "tracker.h"

#pragma comment(lib, "Ws2_32.lib")

static SOCKET connectPublisher(const faro_bridge::Config& config) {
    SOCKET socketHandle = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socketHandle == INVALID_SOCKET) return INVALID_SOCKET;

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(config.tcp_port);
    inet_pton(AF_INET, config.tcp_host.c_str(), &address.sin_addr);
    if (::connect(socketHandle, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == SOCKET_ERROR) {
        closesocket(socketHandle);
        return INVALID_SOCKET;
    }
    return socketHandle;
}

static bool sendLine(SOCKET socketHandle, const char* line) {
    const int length = static_cast<int>(std::strlen(line));
    int sent = 0;
    while (sent < length) {
        const int count = ::send(socketHandle, line + sent, length - sent, 0);
        if (count <= 0) return false;
        sent += count;
    }
    return true;
}

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::setvbuf(stderr, nullptr, _IONBF, 0);
    bool noGui = false;
    bool checkConfig = false;
    std::string configPath;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--no-gui") == 0) noGui = true;
        else if (std::strcmp(argv[i], "--check-config") == 0) checkConfig = true;
        else if (std::strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            configPath = argv[++i];
        } else {
            std::fprintf(stderr, "Usage: FaroSdkTcpPublisher.exe [--config file.ini] [--no-gui] [--check-config]\n");
            return 1;
        }
    }
    std::printf("SDK: main entered; pid=%lu\n", GetCurrentProcessId());
    // Resolve an explicit configuration relative to the caller, before changing CWD.
    if (!configPath.empty()) {
        char absolute[MAX_PATH]{};
        const DWORD length = GetFullPathNameA(configPath.c_str(), MAX_PATH, absolute, nullptr);
        if (length == 0 || length >= MAX_PATH) {
            std::fprintf(stderr, "Cannot resolve configuration path\n");
            return 1;
        }
        configPath = absolute;
    }
    // The simulator loads temp.dat relative to the working directory.
    char exe[MAX_PATH]{};
    const DWORD pathLength = GetModuleFileNameA(nullptr, exe, MAX_PATH);
    if (pathLength == 0 || pathLength >= MAX_PATH) {
        std::fprintf(stderr, "Cannot resolve executable directory\n");
        return 1;
    }
    char* slash = std::strrchr(exe, '\\');
    if (slash == nullptr) {
        std::fprintf(stderr, "Cannot resolve executable directory\n");
        return 1;
    }
    *slash = '\0';
    if (!SetCurrentDirectoryA(exe)) {
        std::fprintf(stderr, "Cannot set working directory (%lu)\n", GetLastError());
        return 1;
    }
    if (configPath.empty()) configPath = std::string(exe) + "\\faro_sdk.ini";
    faro_bridge::Config config;
    try {
        config = faro_bridge::load_config(configPath);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Configuration error: %s\n", error.what());
        return 1;
    }
    const bool simulator = config.source_mode == faro_bridge::SourceMode::Simulator;
    std::printf("SDK: config=%s; source_mode=%s; tracker=%s\n", configPath.c_str(),
                faro_bridge::source_mode_name(config.source_mode), config.tracker_address.c_str());
    std::printf("SDK: output=%s:%u; workdir=%s; model=%s\n", config.tcp_host.c_str(),
                static_cast<unsigned>(config.tcp_port), exe, simulator ? "temp.dat" : "not used");
    if (checkConfig) {
        std::puts("Configuration OK; no SDK connection or tracker commands were issued.");
        return 0;
    }
    if (simulator && GetFileAttributesA("temp.dat") == INVALID_FILE_ATTRIBUTES) {
        std::fprintf(stderr, "Simulator model temp.dat is missing beside the executable\n");
        return 1;
    }
    WSADATA winsock{};
    if (WSAStartup(MAKEWORD(2, 2), &winsock) != 0) {
        std::fprintf(stderr, "WSAStartup failed\n");
        return 1;
    }

    SOCKET publisher = INVALID_SOCKET;
    int result = 0;
    try {
        // The official demo uses Tracker(address/serial) + connect() for hardware.
        std::string constructorId = faro_bridge::tracker_constructor_id(config);
        std::printf("SDK: constructing %s source...\n", faro_bridge::source_mode_name(config.source_mode));
        Tracker tracker(constructorId.data());
        std::puts("SDK: Tracker constructed; setting blocking mode...");
        tracker.setBlocking(true);
        if (simulator || !config.username.empty()) {
            tracker.connect(config.tracker_address.data(), config.username.data(), config.password.data());
        } else {
            tracker.connect();
        }
        if (!tracker.connected()) throw std::runtime_error("Could not connect to configured tracker; no simulator fallback");
        std::puts("SDK: connected");
        if (simulator && config.show_simulator_gui && !noGui) {
            std::puts("SDK: starting SimulatorAPI frame...");
            tracker.startApplicationFrame(const_cast<char*>("SimulatorAPI"), const_cast<char*>(""));
            std::puts("SDK: SimulatorAPI frame started");
        }
        if (!tracker.initialized()) {
            if (!config.initialize_tracker) {
                throw std::runtime_error("Tracker is not initialized; initialize in the official tool or enable initialize_tracker");
            }
            std::puts("SDK: initializing...");
            tracker.initialize();
        }
        if (config.enable_tracking) {
            std::puts("SDK: enabling tracker motors/tracking...");
            tracker.changeMotorState(true);
            tracker.changeTrackingState(true);
        } else {
            std::puts("SDK: tracker motor/tracking settings left unchanged");
        }
        ADMOnly adm;
        tracker.changeDistanceMeasureMode(&adm);

        if (simulator && config.aim_initial_target) {
            tracker.move(config.initial_x_m, config.initial_y_m, config.initial_z_m, false, false);
            if (!tracker.targetPresent() || !tracker.targetLocationValid()) {
                throw std::runtime_error("Initial simulated target is not present or valid");
            }
            std::printf("SDK: fixed simulation target=(%.6f, %.6f, %.6f) m; automatic Nest switching is disabled\n",
                        config.initial_x_m, config.initial_y_m, config.initial_z_m);
        }

        NullStartTrigger start;
        IntervalTrigger interval(config.measurement_interval_s);
        AverageFilter filter;
        // Match the SDK's continuous-measurement examples: event rate 1 is
        // consumed repeatedly by readMeasurePointData() in the worker loop.
        MeasureCfg measureConfig(config.samples_per_observation, &filter, &start, &interval);
        tracker.setMeasureEventRate(1);
        std::puts("SDK: starting continuous foreground measurement...");
        tracker.startMeasurePoint(&measureConfig);
        std::puts("FARO SDK measurement stream active; Ctrl+C to stop.");
        auto nextDiagnostic = std::chrono::steady_clock::now();
        unsigned long long sampleCount = 0;

        std::puts("Waiting for first SDK measurement...");
        while (tracker.connected()) {
            MeasurePointData* data = tracker.readMeasurePointData();
            if (data == nullptr) {
                const auto now = std::chrono::steady_clock::now();
                if (now >= nextDiagnostic) {
                    std::puts("SDK read returned no measurement");
                    nextDiagnostic = now + std::chrono::seconds(1);
                }
                continue;
            }

            const int status = data->status();
            const double azimuth = data->azimuth();
            const double zenith = data->zenith();
            const double distance = data->distance();
            delete data;
            ++sampleCount;
            if (sampleCount == 1 || sampleCount % 10 == 0) {
                std::printf("SDK sample=%llu status=%d azimuth_rad=%.12f zenith_rad=%.12f distance_m=%.12f\n",
                            sampleCount, status, azimuth, zenith, distance);
            }
            if (!std::isfinite(azimuth) || !std::isfinite(zenith) || !std::isfinite(distance)) continue;

            if (publisher == INVALID_SOCKET) {
                publisher = connectPublisher(config);
                if (publisher == INVALID_SOCKET) {
                    Sleep(100);
                    continue;
                }
            }
            const auto now = std::chrono::system_clock::now().time_since_epoch();
            const auto timestampNs = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
            char line[512]{};
            const int length = std::snprintf(line, sizeof(line),
                "{\"type\":\"faro_measurement\",\"status\":%d,\"azimuth_rad\":%.12f,\"zenith_rad\":%.12f,\"distance_m\":%.12f,\"timestamp_ns\":%lld}\n",
                status, azimuth, zenith, distance, static_cast<long long>(timestampNs));
            if (length < 0 || static_cast<size_t>(length) >= sizeof(line)) {
                throw std::runtime_error("Measurement could not be serialized without truncation");
            }
            if (!sendLine(publisher, line)) {
                closesocket(publisher);
                publisher = INVALID_SOCKET;
            }
        }

        tracker.stopMeasurePoint();
        tracker.disconnect();
    } catch (TrackerException* error) {
        char* message = error->getText();
        std::fprintf(stderr, "TRACKER_EXCEPTION %s\n", message);
        trackerDeleteString(message);
        delete error;
        result = 2;
    } catch (SMXException* error) {
        char message[1024]{};
        error->getMsg(message, sizeof(message));
        std::fprintf(stderr, "SMX_EXCEPTION %s\n", message);
        delete error;
        result = 3;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "SDK publisher failed: %s\n", error.what());
        result = 3;
    } catch (...) {
        std::fprintf(stderr, "Unexpected FARO SDK publisher failure\n");
        result = 3;
    }

    if (publisher != INVALID_SOCKET) closesocket(publisher);
    WSACleanup();
    return result;
}
