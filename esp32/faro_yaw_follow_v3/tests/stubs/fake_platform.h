#pragma once
#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#define ARDUINO_USB_CDC_ON_BOOT 1
#define ARDUINO_USB_MODE 1
using std::max;
using std::min;
inline uint32_t fake_now_ms = 0;
inline uint32_t millis() { return fake_now_ms; }
inline int64_t esp_timer_get_time() { return int64_t(fake_now_ms) * 1000; }
inline void delay(unsigned value) { fake_now_ms += value; }
enum { INPUT_PULLUP, OUTPUT, HIGH = 1, LOW = 0, GPIO_DRIVE_CAP_0 = 0 };
enum gpio_num_t { GPIO_NUM_43 = 43, GPIO_NUM_44 = 44 };
inline void pinMode(unsigned, int) {}
inline void digitalWrite(unsigned, int) {}
inline int digitalRead(unsigned) { return HIGH; }
inline void gpio_set_drive_capability(gpio_num_t, int) {}

class Print {
 public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t *data, size_t count) {
    for (size_t i = 0; i < count; ++i) write(data[i]);
    return count;
  }
  size_t println(const char *text = "") {
    const size_t n = write(reinterpret_cast<const uint8_t *>(text), strlen(text));
    write(uint8_t('\n'));
    return n + 1;
  }
  size_t printf(const char *format, ...) {
    char line[1024];
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    assert(n >= 0 && n < int(sizeof(line)));
    return write(reinterpret_cast<const uint8_t *>(line), n);
  }
};

class FakeSerial : public Print {
 public:
  std::string log;
  std::deque<char> input;
  explicit operator bool() const { return true; }
  void begin(unsigned) {}
  void setTxTimeoutMs(unsigned) {}
  int availableForWrite() const { return 4096; }
  int available() const { return int(input.size()); }
  int read() { char value = input.front(); input.pop_front(); return value; }
  size_t write(uint8_t value) override { log += char(value); return 1; }
  size_t write(const uint8_t *data, size_t count) override {
    log.append(reinterpret_cast<const char *>(data), count); return count;
  }
};
inline FakeSerial Serial;

class IPAddress {
 public:
  IPAddress(int, int, int, int) {}
  std::string toString() const { return "127.0.0.1"; }
};
struct FakeSocket {
  bool connected = true;
  std::deque<char> input;
  std::string output;
  unsigned reads = 0;
};
inline std::vector<std::shared_ptr<FakeSocket>> fake_sockets;
class WiFiClient {
 public:
  std::shared_ptr<FakeSocket> socket;
  int socket_fd = -1;
  static WiFiClient create(const std::string &input = "") {
    WiFiClient client;
    client.socket = std::make_shared<FakeSocket>();
    client.socket_fd = int(fake_sockets.size());
    fake_sockets.push_back(client.socket);
    client.append(input);
    return client;
  }
  void append(const std::string &input) {
    socket->input.insert(socket->input.end(), input.begin(), input.end());
  }
  explicit operator bool() const { return connected(); }
  bool connected() const { return socket && socket->connected; }
  int fd() const { return connected() ? socket_fd : -1; }
  void stop() { if (socket) { socket->connected = false; socket->input.clear(); } }
  void setNoDelay(bool) {}
  int available() const { return connected() ? int(socket->input.size()) : 0; }
  int read() {
    if (!available()) return -1;
    const char value = socket->input.front();
    socket->input.pop_front();
    ++socket->reads;
    return value;
  }
};
class WiFiServer {
 public:
  explicit WiFiServer(unsigned) {}
  void begin() {}
  void end() {}
  void setNoDelay(bool) {}
  std::deque<WiFiClient> incoming;
  WiFiClient accept() {
    if (incoming.empty()) return {};
    const WiFiClient client = incoming.front(); incoming.pop_front(); return client;
  }
};
enum { WIFI_STA, WL_CONNECTED, ARDUINO_EVENT_WIFI_STA_DISCONNECTED };
using WiFiEvent_t = int;
struct WiFiEventInfo_t { struct { unsigned reason = 0; } wifi_sta_disconnected; };
struct FakeWiFi {
  void mode(int) {}
  void setSleep(bool) {}
  void setAutoReconnect(bool) {}
  template <typename T> void onEvent(T, int) {}
  bool config(IPAddress, IPAddress, IPAddress, IPAddress) { return true; }
  void begin(const char *, const char *) {}
  int status() const { return WL_CONNECTED; }
  IPAddress localIP() const { return {127, 0, 0, 1}; }
};
inline FakeWiFi WiFi;
enum { MSG_DONTWAIT = 1, MSG_PEEK = 2 };
inline int send(int fd, const void *data, size_t count, int) {
  if (fd < 0 || size_t(fd) >= fake_sockets.size() || !fake_sockets[fd]->connected) return -1;
  fake_sockets[fd]->output.append(static_cast<const char *>(data), count);
  return int(count);
}
inline int recv(int fd, void *data, size_t count, int) {
  if (fd < 0 || size_t(fd) >= fake_sockets.size() || !fake_sockets[fd]->connected) return 0;
  if (count && !fake_sockets[fd]->input.empty()) {
    *static_cast<char *>(data) = fake_sockets[fd]->input.front(); return 1;
  }
  errno = EAGAIN; return -1;
}

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_FAIL = -1;
enum { TWAI_MODE_NORMAL };
enum { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING };
enum { TWAI_ALERT_TX_SUCCESS = 1, TWAI_ALERT_TX_FAILED = 2,
       TWAI_ALERT_BUS_ERROR = 4, TWAI_ALERT_BUS_OFF = 8 };
struct twai_message_t {
  uint32_t identifier = 0;
  uint8_t data_length_code = 0;
  uint8_t data[8] = {};
  bool extd = false, rtr = false, ss = false;
};
struct twai_status_info_t {
  int state = 0;
  unsigned long tx_error_counter = 0, rx_error_counter = 0,
                bus_error_count = 0, msgs_to_tx = 0;
};
struct twai_general_config_t { unsigned tx_queue_len = 0, rx_queue_len = 0; };
struct twai_timing_config_t {};
struct twai_filter_config_t {};
#define TWAI_GENERAL_CONFIG_DEFAULT(...) twai_general_config_t{}
#define TWAI_TIMING_CONFIG_1MBITS() twai_timing_config_t{}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() twai_filter_config_t{}
inline std::vector<twai_message_t> fake_sent;
inline std::deque<twai_message_t> fake_rx;
inline uint32_t fake_alerts = 0;
inline uint32_t fake_alerts_during_receive = 0;
inline esp_err_t fake_transmit_result = ESP_OK;
inline unsigned fake_stop_count = 0;
inline int fake_can_state = TWAI_STATE_RUNNING;
inline unsigned fake_recovery_count = 0;
inline esp_err_t fake_start_result = ESP_OK;
inline esp_err_t fake_stop_result = ESP_OK;
inline esp_err_t fake_status_result = ESP_OK;
inline esp_err_t twai_driver_install(const twai_general_config_t *,
                                    const twai_timing_config_t *,
                                    const twai_filter_config_t *) { return ESP_OK; }
inline esp_err_t twai_start() {
  if (fake_start_result != ESP_OK) return fake_start_result;
  fake_can_state = TWAI_STATE_RUNNING; fake_rx.clear(); fake_alerts = 0;
  return ESP_OK;
}
inline esp_err_t twai_stop() {
  ++fake_stop_count;
  if (fake_stop_result != ESP_OK) return fake_stop_result;
  fake_alerts = 0; fake_can_state = TWAI_STATE_STOPPED;
  return ESP_OK;
}
inline esp_err_t twai_initiate_recovery() {
  assert(fake_can_state == TWAI_STATE_BUS_OFF);
  ++fake_recovery_count; fake_can_state = TWAI_STATE_RECOVERING;
  return ESP_OK;
}
inline esp_err_t twai_driver_uninstall() { return ESP_OK; }
inline esp_err_t twai_reconfigure_alerts(uint32_t, void *) { return ESP_OK; }
inline esp_err_t twai_get_status_info(twai_status_info_t *status) {
  if (fake_status_result != ESP_OK) return fake_status_result;
  status->state = fake_can_state; return ESP_OK;
}
inline esp_err_t twai_transmit(const twai_message_t *frame, unsigned timeout) {
  assert(timeout == 0);
  if (fake_transmit_result != ESP_OK) return fake_transmit_result;
  fake_sent.push_back(*frame);
  return ESP_OK;
}
inline esp_err_t twai_read_alerts(uint32_t *alerts, unsigned timeout) {
  assert(timeout == 0);
  *alerts = fake_alerts; fake_alerts = 0; return ESP_OK;
}
inline esp_err_t twai_receive(twai_message_t *frame, unsigned timeout) {
  assert(timeout == 0);
  fake_alerts |= fake_alerts_during_receive;
  fake_alerts_during_receive = 0;
  if (fake_rx.empty()) return ESP_FAIL;
  *frame = fake_rx.front(); fake_rx.pop_front(); return ESP_OK;
}
