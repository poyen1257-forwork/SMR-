#ifndef FARO_TESTS_FAKE_SDK_TRACKER_H
#define FARO_TESTS_FAKE_SDK_TRACKER_H

// Offline test double, NOT the official SDK and NOT measured tracker data.
// No device, network, JVM, GUI, or vendor library is used by this header.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace fake_faro_sdk {
inline std::string quoted(const char* value) {
    std::string result = "\"";
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(value ? value : ""); *p; ++p) {
        if (*p == '"' || *p == '\\') result += '\\';
        if (*p < 0x20) {
            char escaped[7]{};
            std::snprintf(escaped, sizeof(escaped), "\\u%04x", static_cast<unsigned int>(*p));
            result += escaped;
        } else {
            result += static_cast<char>(*p);
        }
    }
    return result + '"';
}

inline const char* boolean(bool value) { return value ? "true" : "false"; }

inline void trace(const char* method, const std::string& fields = "") {
    std::printf("FAKE_SDK TRACE {\"method\":%s%s}\n", quoted(method).c_str(), fields.c_str());
    std::fflush(stdout);
}
}  // namespace fake_faro_sdk

class TrackerException {
public:
    explicit TrackerException(const char* message = "Offline fake tracker exception") : message_(message) {}
    char* getText() {
        fake_faro_sdk::trace("TrackerException.getText");
        char* result = new char[message_.size() + 1];
        std::memcpy(result, message_.c_str(), message_.size() + 1);
        return result;
    }
private:
    std::string message_;
};

inline void trackerDeleteString(char* value) {
    fake_faro_sdk::trace("trackerDeleteString");
    delete[] value;
}

class SMXException {
public:
    void getMsg(char* buffer, int capacity) {
        fake_faro_sdk::trace("SMXException.getMsg");
        if (buffer && capacity > 0) {
            std::snprintf(buffer, static_cast<std::size_t>(capacity), "%s", "Offline fake SMX exception");
        }
    }
};

class ADMOnly {
public:
    ADMOnly() { fake_faro_sdk::trace("ADMOnly"); }
};
class NullStartTrigger {
public:
    NullStartTrigger() { fake_faro_sdk::trace("NullStartTrigger"); }
};
class IntervalTrigger {
public:
    explicit IntervalTrigger(double seconds) : seconds_(seconds) {
        fake_faro_sdk::trace("IntervalTrigger", ",\"seconds\":" + std::to_string(seconds));
    }
    double seconds_;
};
class AverageFilter {
public:
    AverageFilter() { fake_faro_sdk::trace("AverageFilter"); }
};
class MeasureCfg {
public:
    MeasureCfg(int samples, AverageFilter*, NullStartTrigger*, IntervalTrigger*) {
        fake_faro_sdk::trace("MeasureCfg", ",\"samples\":" + std::to_string(samples));
    }
};

class MeasurePointData {
public:
    explicit MeasurePointData(int index) : index_(index) {}
    int status() {
        fake_faro_sdk::trace("MeasurePointData.status");
        return 0;
    }
    double azimuth() {
        fake_faro_sdk::trace("MeasurePointData.azimuth");
        return index_ == 0 ? 0.25 : 0.5;
    }
    double zenith() {
        fake_faro_sdk::trace("MeasurePointData.zenith");
        return index_ == 0 ? 1.0 : 1.25;
    }
    double distance() {
        fake_faro_sdk::trace("MeasurePointData.distance");
        return index_ == 0 ? 2.5 : 3.5;
    }
private:
    int index_;
};

class Tracker {
public:
    explicit Tracker(char* constructorId)
        : simulator_(constructorId && std::strcmp(constructorId, "TrackerKeystoneSim") == 0),
          initialized_(!simulator_) {
        std::puts("FAKE_SDK_OFFLINE_TEST_DOUBLE_V1: synthetic fixtures, not real measurements");
        fake_faro_sdk::trace("Tracker", ",\"id\":" + fake_faro_sdk::quoted(constructorId));
    }
    void setBlocking(bool value) {
        fake_faro_sdk::trace("setBlocking", std::string(",\"value\":") + fake_faro_sdk::boolean(value));
    }
    void connect() {
        fake_faro_sdk::trace("connect", ",\"overload\":\"no_args\"");
        finishConnect();
    }
    void connect(char* address, char* username, char* password) {
        fake_faro_sdk::trace("connect", ",\"overload\":\"credentials\",\"address\":" +
            fake_faro_sdk::quoted(address) + ",\"username\":" + fake_faro_sdk::quoted(username) +
            ",\"password_provided\":" + fake_faro_sdk::boolean(password && *password));
        finishConnect();
    }
    bool connected() {
        const bool value = connected_ && reads_ < 2;
        fake_faro_sdk::trace("connected", std::string(",\"value\":") + fake_faro_sdk::boolean(value));
        return value;
    }
    bool initialized() {
        fake_faro_sdk::trace("initialized", std::string(",\"value\":") + fake_faro_sdk::boolean(initialized_));
        return initialized_;
    }
    void initialize() {
        fake_faro_sdk::trace("initialize");
        initialized_ = true;
    }
    void changeMotorState(bool value) {
        fake_faro_sdk::trace("changeMotorState", std::string(",\"value\":") + fake_faro_sdk::boolean(value));
    }
    void changeTrackingState(bool value) {
        fake_faro_sdk::trace("changeTrackingState", std::string(",\"value\":") + fake_faro_sdk::boolean(value));
    }
    void changeDistanceMeasureMode(ADMOnly*) { fake_faro_sdk::trace("changeDistanceMeasureMode"); }
    void move(double x, double y, double z, bool relative, bool blocking) {
        fake_faro_sdk::trace("move", ",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) +
            ",\"z\":" + std::to_string(z) + ",\"relative\":" + fake_faro_sdk::boolean(relative) +
            ",\"blocking\":" + fake_faro_sdk::boolean(blocking));
    }
    bool targetPresent() { fake_faro_sdk::trace("targetPresent"); return true; }
    bool targetLocationValid() { fake_faro_sdk::trace("targetLocationValid"); return true; }
    void setMeasureEventRate(int value) {
        fake_faro_sdk::trace("setMeasureEventRate", ",\"value\":" + std::to_string(value));
    }
    void startMeasurePoint(MeasureCfg*) {
        fake_faro_sdk::trace("startMeasurePoint");
        if (!connected_) throw std::runtime_error("Fake measurement started before connect");
        measuring_ = true;
    }
    MeasurePointData* readMeasurePointData() {
        fake_faro_sdk::trace("readMeasurePointData", ",\"index\":" + std::to_string(reads_));
        if (!measuring_) throw std::runtime_error("Fake read before startMeasurePoint");
        if (reads_ >= 2) return nullptr;
        // Owned by the caller, just like the publisher's existing SDK path.
        return new MeasurePointData(reads_++);
    }
    void stopMeasurePoint() { fake_faro_sdk::trace("stopMeasurePoint"); measuring_ = false; }
    void disconnect() { fake_faro_sdk::trace("disconnect"); connected_ = false; }
    void startApplicationFrame(char* application, char* arguments = nullptr) {
        fake_faro_sdk::trace("startApplicationFrame", ",\"application\":" + fake_faro_sdk::quoted(application) +
            ",\"arguments\":" + fake_faro_sdk::quoted(arguments));
        // Intentionally no GUI. The tests reject this call for headless configs.
    }
private:
    void finishConnect() {
        const char* failure = std::getenv("FAKE_SDK_FAIL_CONNECT");
        if (failure && std::strcmp(failure, "1") == 0) {
            throw new TrackerException("FAKE_SDK injected connect failure; no device was contacted");
        }
        connected_ = true;
    }
    bool simulator_;
    bool initialized_;
    bool connected_ = false;
    bool measuring_ = false;
    int reads_ = 0;
};

#endif
