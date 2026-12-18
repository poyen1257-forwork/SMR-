// Native Windows contract tests. No tracker.h, SDK library, hardware, or GUI.
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "../FaroSdkConfig.h"

#pragma comment(lib, "Ws2_32.lib")

using faro_bridge::Config;
using faro_bridge::SourceMode;
using faro_bridge::load_config;

static void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

static void expect_near(double actual, double expected, const char* field) {
    require(std::isfinite(actual) && std::abs(actual - expected) < 1e-10,
            std::string(field) + ": unexpected value " + std::to_string(actual));
}

// Deliberately use the same section/key shape as the production INI contract.
static std::string ini(const std::string& mode, const std::string& tracker = "",
                       const std::string& measurement = "", const std::string& output = "",
                       const std::string& simulation = "") {
    return "[tracker]\r\nsource_mode=" + mode + "\r\n" + tracker +
        "\r\n[measurement]\r\n" + measurement + "\r\n[output]\r\n" + output +
        "\r\n[simulation]\r\n" + simulation + "\r\n";
}

class Fixture {
public:
    Fixture() {
        char source[MAX_PATH]{};
        const DWORD length = GetFullPathNameA(__FILE__, MAX_PATH, source, nullptr);
        require(length > 0 && length < MAX_PATH, "Cannot resolve tests source directory");
        std::string path(source);
        const auto slash = path.find_last_of("\\/");
        require(slash != std::string::npos, "Cannot find tests source directory");
        directory_ = path.substr(0, slash) + "\\config_cases_" + std::to_string(GetCurrentProcessId()) +
                     "_" + std::to_string(GetTickCount64());
        require(CreateDirectoryA(directory_.c_str(), nullptr) != FALSE, "Cannot create tests-local scratch directory");
    }
    ~Fixture() {
        for (const auto& path : files_) DeleteFileA(path.c_str());
        RemoveDirectoryA(directory_.c_str());
    }
    std::string write(const std::string& contents) {
        const std::string path = directory_ + "\\case_" + std::to_string(files_.size()) + ".ini";
        files_.push_back(path);
        std::ofstream file(path, std::ios::binary);
        file << contents;
        file.close();
        require(!file.fail(), "Cannot write INI fixture");
        return path;
    }
    Config load(const std::string& contents) { return load_config(write(contents)); }
    void reject(const std::string& contents) {
        const auto path = write(contents);
        rejectPath(path);
    }
    void rejectPath(const std::string& path) {
        // Do not require diagnostic wording, but an error must be observable.
        try { (void)load_config(path); }
        catch (const std::exception&) { return; }
        throw std::runtime_error("Expected load_config to reject: " + path);
    }
    std::string missingPath() const { return directory_ + "\\never_created.ini"; }
private:
    std::string directory_;
    std::vector<std::string> files_;
};

int main() {
    // InetPton-based implementations may require Winsock; no socket is opened.
    WSADATA winsock{};
    if (WSAStartup(MAKEWORD(2, 2), &winsock) != 0) return 2;
    int failures = 0;
    int cases = 0;
    try {
        Fixture fixture;
        const auto test = [&](const std::string& name, const std::function<void()>& body) {
            ++cases;
            try { body(); std::printf("PASS %s\n", name.c_str()); }
            catch (const std::exception& error) {
                ++failures;
                std::fprintf(stderr, "FAIL %s: %s\n", name.c_str(), error.what());
            }
            catch (...) { ++failures; std::fprintf(stderr, "FAIL %s: non-standard exception\n", name.c_str()); }
        };

        test("missing file", [&] { fixture.rejectPath(fixture.missingPath()); });
        test("simulator safe defaults", [&] {
            const auto c = fixture.load(ini("simulator"));
            require(c.source_mode == SourceMode::Simulator, "wrong source_mode");
            require(c.initialize_tracker && c.enable_tracking, "sim init/tracking must default true");
            require(!c.show_simulator_gui, "GUI must default false");
            expect_near(c.initial_x_m, 1.0, "initial_x_m");
            expect_near(c.initial_y_m, 1.0, "initial_y_m");
            expect_near(c.initial_z_m, 0.0, "initial_z_m");
            require(std::string(faro_bridge::source_mode_name(c.source_mode)) == "simulator", "wrong mode name");
            require(faro_bridge::tracker_constructor_id(c) == "TrackerKeystoneSim", "wrong simulator constructor");
        });
        test("hardware safe defaults and no simulator constructor", [&] {
            const auto c = fixture.load(ini("hardware", "tracker_address=192.0.2.10\r\n"));
            require(c.source_mode == SourceMode::Hardware, "wrong source_mode");
            require(!c.initialize_tracker && !c.enable_tracking && !c.show_simulator_gui,
                    "hardware defaults must not initialize, track, or show GUI");
            require(c.tracker_address == "192.0.2.10", "wrong hardware address");
            require(std::string(faro_bridge::source_mode_name(c.source_mode)) == "hardware", "wrong mode name");
            const auto id = faro_bridge::tracker_constructor_id(c);
            require(id == c.tracker_address, "hardware constructor must use configured address/serial");
        });
        test("all simulator fields are mapped", [&] {
            const auto c = fixture.load(ini("simulator",
                "tracker_address=127.0.0.2\r\nusername=offline_user\r\npassword=offline_secret\r\n"
                "initialize_tracker=false\r\nenable_tracking=false\r\nshow_simulator_gui=true\r\n",
                "interval_s=0.125\r\nsamples_per_observation=17\r\n",
                "tcp_host=127.0.0.1\r\ntcp_port=49152\r\n",
                "aim_initial_target=false\r\ninitial_x_m=-2.5\r\ninitial_y_m=3.25\r\ninitial_z_m=0.75\r\n"));
            require(c.tracker_address == "127.0.0.2" && c.username == "offline_user" &&
                    c.password == "offline_secret", "tracker credentials/address not mapped");
            require(!c.initialize_tracker && !c.enable_tracking && c.show_simulator_gui, "tracker bools not mapped");
            expect_near(c.measurement_interval_s, 0.125, "interval_s");
            require(c.samples_per_observation == 17, "wrong samples_per_observation");
            require(c.tcp_host == "127.0.0.1" && c.tcp_port == 49152, "output fields not mapped");
            require(!c.aim_initial_target, "aim_initial_target not mapped");
            expect_near(c.initial_x_m, -2.5, "initial_x_m");
            expect_near(c.initial_y_m, 3.25, "initial_y_m");
            expect_near(c.initial_z_m, 0.75, "initial_z_m");
        });
        test("hardware explicit init and tracking allowed", [&] {
            const auto c = fixture.load(ini("hardware", "tracker_address=192.0.2.10\r\n"
                "initialize_tracker=true\r\nenable_tracking=true\r\nshow_simulator_gui=false\r\n"));
            require(c.initialize_tracker && c.enable_tracking && !c.show_simulator_gui, "explicit hardware flags lost");
        });
        test("hardware must not parse any simulation key", [&] {
            const auto c = fixture.load(ini("hardware", "tracker_address=192.0.2.10\r\n", "", "",
                "aim_initial_target=NOT_A_BOOL\r\ninitial_x_m=nan\r\ninitial_y_m=garbage\r\ninitial_z_m=1e9999\r\n"));
            require(c.source_mode == SourceMode::Hardware, "hardware mode changed");
        });
        test("hardware rejects GUI even with broken sim fields", [&] {
            fixture.reject(ini("hardware", "tracker_address=192.0.2.10\r\nshow_simulator_gui=true\r\n",
                               "", "", "initial_x_m=garbage\r\n"));
        });
        for (const auto& mode : {"invalid", "sim", "hardware_typo", ""}) {
            test(std::string("invalid mode: ") + mode, [&] { fixture.reject(ini(mode)); });
        }
        for (const auto& address : {"", "PLACEHOLDER", "PLACEHOLDER_TRACKER_IP", "TrackerKeystoneSim"}) {
            test(std::string("invalid hardware address: ") + address, [&] {
                fixture.reject(ini("hardware", std::string("tracker_address=") + address + "\r\n"));
            });
        }
        test("missing hardware address", [&] { fixture.reject(ini("hardware")); });
        for (const auto& key : {"initialize_tracker", "enable_tracking", "show_simulator_gui"}) {
            for (const auto& value : {"", "truthy", "2", "-1"}) {
                test(std::string("invalid tracker bool: ") + key + "=" + value, [&] {
                    fixture.reject(ini("simulator", std::string(key) + "=" + value + "\r\n"));
                });
            }
        }
        for (const auto& value : {"", "truthy", "2", "-1"}) {
            test(std::string("invalid sim bool: ") + value, [&] {
                fixture.reject(ini("simulator", "", "", "", std::string("aim_initial_target=") + value + "\r\n"));
            });
        }
        for (const auto& value : {"", "0", "-0.1", "nan", "inf", "-inf", "1e9999", "0.1junk"}) {
            test(std::string("invalid interval: ") + value, [&] {
                fixture.reject(ini("simulator", "", std::string("interval_s=") + value + "\r\n"));
            });
        }
        for (const auto& value : {"", "0", "-1", "1.5", "17junk", "2147483648", "999999999999999999999"}) {
            test(std::string("invalid samples: ") + value, [&] {
                fixture.reject(ini("simulator", "", std::string("samples_per_observation=") + value + "\r\n"));
            });
        }
        for (const auto& key : {"initial_x_m", "initial_y_m", "initial_z_m"}) {
            for (const auto& value : {"", "nan", "inf", "-inf", "1e9999", "1.0junk"}) {
                test(std::string("invalid coordinate: ") + key + "=" + value, [&] {
                    fixture.reject(ini("simulator", "", "", "", std::string(key) + "=" + value + "\r\n"));
                });
            }
        }
        for (const auto& value : {"", "localhost", "256.0.0.1", "127.0.0", "127.0.0.1junk"}) {
            test(std::string("invalid TCP IP: ") + value, [&] {
                fixture.reject(ini("simulator", "", "", std::string("tcp_host=") + value + "\r\n"));
            });
        }
        for (const auto& value : {"", "0", "-1", "65536", "5022.5", "5022junk", "999999999999999999999"}) {
            test(std::string("invalid TCP port: ") + value, [&] {
                fixture.reject(ini("simulator", "", "", std::string("tcp_port=") + value + "\r\n"));
            });
        }
        for (const auto port : {1, 65535}) {
            test("valid port boundary " + std::to_string(port), [&] {
                const auto c = fixture.load(ini("simulator", "", "", "tcp_host=127.0.0.1\r\ntcp_port=" +
                                               std::to_string(port) + "\r\n"));
                require(c.tcp_port == port, "port boundary not preserved");
            });
        }
        test("INI comments, whitespace, section isolation, and no final newline", [&] {
            const auto c = fixture.load("; Windows INI fixture\r\n[tracker]\r\nsource_mode = simulator\r\n"
                "username = offline_user\r\n[measurement]\r\ninterval_s = 0.25\r\n"
                "[unrelated]\r\nsource_mode=bad\r\ntcp_port=0\r\n[output]\r\ntcp_port = 12345");
            require(c.source_mode == SourceMode::Simulator && c.username == "offline_user", "INI parsing failed");
            expect_near(c.measurement_interval_s, 0.25, "interval_s");
            require(c.tcp_port == 12345, "section isolation failed");
        });
    } catch (const std::exception& error) {
        ++failures;
        std::fprintf(stderr, "Fixture setup failed: %s\n", error.what());
    }
    WSACleanup();
    std::printf("Config contract: %d cases, %d failures\n", cases, failures);
    return failures == 0 ? 0 : 1;
}
