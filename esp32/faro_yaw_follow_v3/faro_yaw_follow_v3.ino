#include <Arduino.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <WiFi.h>
#include <lwip/sockets.h>
#include "esp_timer.h"
#include "driver/twai.h"
#include "can_protocol.h"

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable USB CDC On Boot before using D6/D7 for CAN."
#endif

// Wi-Fi 熱點與 TCP 通訊；密碼只填本機，勿推送至公開 GitHub。
static const char WIFI_SSID[] = "YOUR_HOTSPOT_SSID";       // ESP32 要連線的熱點名稱；公開前請勿填入真實憑證。
static const char WIFI_PASSWORD[] = "YOUR_HOTSPOT_PASSWORD";   // 上述熱點的密碼；公開前請勿填入真實憑證。
static const uint16_t MOTOR_TCP_PORT = 5007;      // Python 連線控制馬達的 TCP 埠。
static const IPAddress WIFI_LOCAL_IP(10, 127, 162, 235); // ESP32 固定 IP。
static const IPAddress WIFI_GATEWAY(10, 127, 162, 164);  // 目前熱點閘道。
static const IPAddress WIFI_SUBNET(255, 255, 255, 0);   // 目前熱點子網路遮罩。
static const IPAddress WIFI_DNS(10, 127, 162, 164);     // 目前熱點 DNS。

// CAN 接線與馬達位址（XIAO D6/GPIO43 -> CTX、D7/GPIO44 <- CRX）。
static const gpio_num_t CAN_TX_PIN = GPIO_NUM_43;  // ESP32 輸出 CAN TX 到 WCMCU230 CTX。
static const gpio_num_t CAN_RX_PIN = GPIO_NUM_44;  // ESP32 從 WCMCU230 CRX 接收 CAN RX。
static const uint32_t MOTOR_CAN_ID = 0x141;        // 馬達使用的標準 CAN 識別碼。

// 馬達 CAN 指令碼；只定義傳輸資料的第一個位元組。
static const uint8_t READ_STATE_1 = 0x9A;          // 讀取馬達溫度、電壓及錯誤狀態。
static const uint8_t READ_MULTI_TURN_ANGLE = 0x92; // 讀取多圈角度。
static const uint8_t SPEED_CONTROL = 0xA2;         // 設定持續轉動速度。
static const uint8_t INCREMENT_ANGLE_SPEED = 0xA8; // 依增量角度轉動。
static const uint8_t ABSOLUTE_ANGLE_SPEED = 0xA4;
static const uint8_t MOTOR_STOP = 0x81;             // 停止馬達。

// 馬達運動限制，速度單位為每秒度數（dps）。
static const int MIN_SPEED_DPS = -720;             // 持續轉動的最大反向速度。
static const int MAX_SPEED_DPS = 720;              // 持續轉動的最大正向速度。
static const int MIN_POSITION_SPEED_DPS = 1;       // 增量角度指令允許的最低速度。
static const int MAX_POSITION_SPEED_DPS = 720;     // 增量角度指令允許的最高速度。
static const int SOFT_STOP_STEP_DPS = 30;          // 緩停時每步降低的速度。

// CAN 回覆與失聯停止保護，時間單位為毫秒。
static const uint32_t CAN_ACK_TIMEOUT_MS = 50;     // 等待匯流排確認的最長時間。
static const uint32_t CAN_REPLY_TIMEOUT_MS = 100;  // 等待馬達回覆的最長時間。
static const uint32_t MOTOR_COMMAND_LEASE_MS = 6000; // 運動指令過期後要求停止的時間。
static const uint32_t STOP_RETRY_MS = 500;         // 停止指令失敗後的重試間隔。
static const uint32_t WIFI_OUTPUT_STALL_MS = 1000; // TCP 持續不可寫時斷線並要求停機。
static const uint32_t POSITION_POLL_MS = 10;
static const uint32_t USB_MOTION_LEASE_MS = 750; // USB k 啟用的測試逾時；平常 m 不受影響。
static bool usb_motion_lease_active = false;
static bool required_test_mode = false;
static uint32_t last_usb_command_at = 0;

// CAN 與馬達運動的執行狀態；以下不是使用者要填的設定值。
static bool can_ready = false;                      // CAN 驅動是否已成功啟動。
static bool can_restart_pending = false;            // 故障後非阻塞重啟，不重播運動。
static uint32_t next_can_restart_at = 0;            // 下次 CAN 恢復檢查時間。
static bool soft_stop_active = false;               // 是否正在逐步降低轉速。
static uint32_t next_soft_stop_step_at = 0;         // 下次緩停降速的時間點。
static int commanded_speed_dps = 0;                 // 最近設定的持續轉速。

// TCP 指令接收與 Wi-Fi 連線狀態。
static char command_buffer[96] = {};                // 暫存一行收到的 TCP 指令。
static size_t command_length = 0;                   // 目前暫存的指令字元數。
static WiFiServer motor_server(MOTOR_TCP_PORT);     // 接受 Python 連線的 TCP 伺服器。
static WiFiClient motor_client;                     // 目前連線的 Python 控制端。
static bool controller_connected = false;           // 是否已有控制端連線。
static bool server_started = false;                 // TCP 伺服器是否已啟動。

// 連線失效與停止保護的執行狀態。
static bool motor_motion_requested = false;        // 已送運動指令，失聯時需要求停機。
static bool stop_pending = false;                   // 是否仍需補送停止命令。
static uint32_t last_motor_command_at = 0;         // 上次收到控制指令的時間點。
static uint32_t next_stop_retry_at = 0;            // 下次補送停止命令的時間點。

static uint8_t wifi_output_queue[2048] = {};
static size_t wifi_output_begin = 0;
static size_t wifi_output_end = 0;
static uint32_t wifi_output_progress_at = 0;
static uint64_t connection_epoch = 0;
static char usb_line[96] = {};
static size_t usb_length = 0;
static bool usb_overflow = false;
static uint32_t last_usb_byte_at = 0;

struct InputBarrier {
  size_t remaining = 0;
  bool partial = false;
};
static InputBarrier wifi_input_barrier, usb_input_barrier;

struct CanRequest {
  uint64_t epoch = connection_epoch;
  uint8_t data[8] = {};
  bool latency = false;
  bool quiet = false;
  uint8_t read_attempt = 0;
  uint32_t sequence = 0;
  uint64_t imu_ns = 0;
  uint64_t host_ns = 0;
  int64_t received_us = 0;
  int speed_dps = 0;
};

struct ReplyWait {
  bool active = false;
  bool quiet = false;
  bool acknowledged = false;
  uint32_t started_at = 0;
  bool early_received = false;
  uint8_t read_attempt = 0;
  twai_message_t early_reply = {};
  uint64_t epoch = 0;
};

static CanRequest inflight;
static bool tx_active = false;
static uint32_t tx_started_at = 0;
// Motion state uses hardware TX_SUCCESS; 81 RX is telemetry only.
static ReplyWait reply_waits[4]; // 9A, 92, A2, A8
static CanRequest manual_request;
static bool manual_pending = false;
static CanRequest latest_target;
static bool target_pending = false;
static bool follow_active = false;
static bool last_was_target = false;
static uint32_t last_position_poll_at = 0;

// Arduino inserts prototypes before the first function; request types must precede it.
bool discard_input_byte(InputBarrier &barrier, char value) {
  if (!barrier.remaining && !barrier.partial) return false;
  if (barrier.remaining) --barrier.remaining;
  if (value != '\r') barrier.partial = value != '\n';
  return true;
}

void discard_arrived_input() {
  // Snapshot once; each input service drains only its normal per-loop budget.
  wifi_input_barrier.remaining = (size_t)max(0, motor_client.available());
  wifi_input_barrier.partial = wifi_input_barrier.partial || command_length != 0;
  usb_input_barrier.remaining = (size_t)max(0, Serial.available());
  usb_input_barrier.partial = usb_input_barrier.partial || usb_length != 0 || usb_overflow;
  command_length = 0;
  usb_length = 0;
  usb_overflow = false;
}

void cancel_queued_motion() {
  discard_arrived_input();
  target_pending = false;
  follow_active = false;
  manual_pending = false;
}

void clear_wifi_output() {
  wifi_output_begin = 0;
  wifi_output_end = 0;
}

void request_can_recovery() {
  const bool already_stopping = stop_pending;
  can_ready = false;
  can_restart_pending = true;
  next_can_restart_at = millis();
  cancel_queued_motion();
  soft_stop_active = false;
  stop_pending = stop_pending || motor_motion_requested;
  if (!already_stopping) next_stop_retry_at = millis();
  for (auto &wait : reply_waits) wait = {};
}

void fail_motor_client() {
  ++connection_epoch;
  cancel_queued_motion();
  soft_stop_active = false;
  controller_connected = false;
  motor_client.stop();
  clear_wifi_output();
  command_length = 0;
  if (motor_motion_requested) {
    stop_pending = true;
    next_stop_retry_at = millis();
  }
}

void flush_wifi_output() {
  if (!controller_connected || wifi_output_begin == wifi_output_end) {
    return;
  }
  int socket_fd = motor_client.fd();
  if (socket_fd < 0) {
    fail_motor_client();
    return;
  }
  int sent = send(socket_fd, wifi_output_queue + wifi_output_begin,
                  wifi_output_end - wifi_output_begin, MSG_DONTWAIT);
  if (sent > 0) {
    wifi_output_begin += (size_t)sent;
    wifi_output_progress_at = millis();
    if (wifi_output_begin == wifi_output_end) {
      clear_wifi_output();
    }
  } else if (sent == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) ||
             millis() - wifi_output_progress_at > WIFI_OUTPUT_STALL_MS) {
    fail_motor_client();
  }
}

bool queue_wifi_output(const uint8_t *buffer, size_t length) {
  if (length > sizeof(wifi_output_queue) - (wifi_output_end - wifi_output_begin)) {
    return false;
  }
  if (length > sizeof(wifi_output_queue) - wifi_output_end) {
    memmove(wifi_output_queue, wifi_output_queue + wifi_output_begin,
            wifi_output_end - wifi_output_begin);
    wifi_output_end -= wifi_output_begin;
    wifi_output_begin = 0;
  }
  if (wifi_output_begin == wifi_output_end) {
    wifi_output_progress_at = millis();
  }
  memcpy(wifi_output_queue + wifi_output_end, buffer, length);
  wifi_output_end += length;
  return true;
}

void write_serial_if_ready(const uint8_t *buffer, size_t length) {
  if (!Serial) {
    return;
  }
  int room = Serial.availableForWrite();
  if (room >= 0 && (size_t)room >= length) {
    Serial.write(buffer, length);
  }
}

class SerialOutput : public Print {
 public:
  using Print::write;
  size_t write(uint8_t value) override { return write(&value, 1); }
  size_t write(const uint8_t *buffer, size_t length) override {
    write_serial_if_ready(buffer, length);
    return length;
  }
};

static SerialOutput serial_output;

class MotorOutput : public Print {
 public:
  using Print::write;

  size_t write(uint8_t value) override { return write(&value, 1); }

  size_t write(const uint8_t *buffer, size_t length) override {
    if (controller_connected && !queue_wifi_output(buffer, length)) {
      fail_motor_client();
    }
    write_serial_if_ready(buffer, length);
    return length;
  }
};

static MotorOutput output;

void print_frame(Print &destination, const char *label,
                 const twai_message_t &frame) {
  char line[80];
  int length = snprintf(line, sizeof(line), "%s id=0x%03lX dlc=%u data=",
                        label, (unsigned long)frame.identifier,
                        frame.data_length_code);
  if (length < 0 || (size_t)length >= sizeof(line)) {
    return;
  }
  for (uint8_t i = 0; i < frame.data_length_code; i++) {
    int added = snprintf(line + length, sizeof(line) - length,
                         i + 1 == frame.data_length_code ? "%02X" : "%02X ",
                         frame.data[i]);
    if (added < 0 || (size_t)added >= sizeof(line) - length) {
      return;
    }
    length += added;
  }
  line[length++] = '\n';
  destination.write((const uint8_t *)line, length);
}

void print_status(Print &destination = output) {
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) == ESP_OK) {
    destination.printf("TWAI state=%d tx_error=%lu rx_error=%lu bus_error=%lu tx_queue=%lu\n",
                  status.state,
                  status.tx_error_counter,
                  status.rx_error_counter,
                  status.bus_error_count,
                  status.msgs_to_tx);
  }
}

bool start_can() {
  pinMode((uint8_t)CAN_TX_PIN, INPUT_PULLUP);
  pinMode((uint8_t)CAN_RX_PIN, INPUT_PULLUP);
  delay(20);

  if (digitalRead((uint8_t)CAN_TX_PIN) == LOW ||
      digitalRead((uint8_t)CAN_RX_PIN) == LOW) {
    output.println("CAN start failed: D6 or D7 is LOW");
    return false;
  }

  digitalWrite((uint8_t)CAN_TX_PIN, HIGH);
  pinMode((uint8_t)CAN_TX_PIN, OUTPUT);
  pinMode((uint8_t)CAN_RX_PIN, INPUT_PULLUP);
  gpio_set_drive_capability(CAN_TX_PIN, GPIO_DRIVE_CAP_0);
  output.println("CAN pin level check: PASS");

  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  general.tx_queue_len = 1;
  general.rx_queue_len = 10;

  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &filter) != ESP_OK) {
    output.println("twai_driver_install failed");
    return false;
  }
  if (twai_start() != ESP_OK) {
    output.println("twai_start failed");
    twai_driver_uninstall();
    return false;
  }

  uint32_t alerts = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED |
                    TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF;
  twai_reconfigure_alerts(alerts, nullptr);
  output.println("CAN started: 1 Mbps, standard ID 0x141");
  return true;
}

int reply_index(uint8_t command) {
  switch (command) {
    case READ_STATE_1: return 0;
    case READ_MULTI_TURN_ANGLE: return 1;
    case SPEED_CONTROL: return 2;
    case INCREMENT_ANGLE_SPEED: return 3;
    default: return -1;
  }
}

bool awaiting_reply(uint8_t command) {
  const int index = reply_index(command);
  return index >= 0 && reply_waits[index].active;
}

void report_request_failure(const CanRequest &request) {
  Print &destination = request.epoch == connection_epoch
                           ? static_cast<Print &>(output)
                           : static_cast<Print &>(serial_output);
  if (request.latency) {
    destination.printf("TX_FAIL,%lu\n", (unsigned long)request.sequence);
  } else if (request.quiet && request.data[0] == READ_MULTI_TURN_ANGLE) {
    destination.println("TX_FAIL,0");
  }
  switch (request.data[0]) {
    case READ_MULTI_TURN_ANGLE: destination.println("Motor position read failed"); break;
    case SPEED_CONTROL: destination.println("Speed command failed"); break;
    case INCREMENT_ANGLE_SPEED: destination.println("Increment command failed"); break;
    case MOTOR_STOP: destination.println("Stop command was not acknowledged"); break;
  }
}

void receive_motor_frame(const twai_message_t &rx);

void print_can_unavailable() {
  output.println(can_restart_pending ? "CAN recovering; command rejected"
                                     : "CAN is not ready");
}

void service_can_recovery() {
  if (!can_restart_pending || (int32_t)(millis() - next_can_restart_at) < 0) return;
  next_can_restart_at = millis() + 100;
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) != ESP_OK) return;
  if (status.state == TWAI_STATE_RECOVERING) {
    next_can_restart_at = millis() + 10;
    return;
  }
  if (status.state == TWAI_STATE_BUS_OFF) {
    if (twai_initiate_recovery() == ESP_OK) {
      output.println("CAN bus recovery started; old motion discarded");
      next_can_restart_at = millis() + 10;
    }
    return;
  }
  if (status.state == TWAI_STATE_RUNNING && twai_stop() != ESP_OK) return;
  // Driver stop/recovery and start clear hardware queues, not just our flags.
  if (twai_start() != ESP_OK) return;
  uint32_t discarded = 0;
  twai_read_alerts(&discarded, 0);
  can_restart_pending = false;
  can_ready = true;
  output.println("CAN driver restarted; link ACK not yet verified; pending stop has priority");
}

void finish_tx(bool success) {
  const CanRequest completed = inflight;
  Print &destination = completed.epoch == connection_epoch
                           ? static_cast<Print &>(output)
                           : static_cast<Print &>(serial_output);
  tx_active = false;
  const int index = reply_index(completed.data[0]);
  if (index >= 0) {
    if (success) {
      reply_waits[index].acknowledged = true;
      reply_waits[index].started_at = millis();
    } else {
      reply_waits[index].active = false;
    }
  }
  if (!success) {
    destination.println(completed.data[0] == INCREMENT_ANGLE_SPEED
                       ? "Increment TX failed: no CAN ACK or CAN transmission error"
                       : "TX failed: no CAN ACK or CAN transmission error");
    report_request_failure(completed);
    print_status(destination);
    if (soft_stop_active && completed.data[0] == SPEED_CONTROL) {
      soft_stop_active = false;
      next_stop_retry_at = millis();
    }
    return;
  }

  if (completed.data[0] == SPEED_CONTROL) {
    commanded_speed_dps = completed.speed_dps;
  } else if (completed.data[0] == MOTOR_STOP) {
    stop_pending = false;
    soft_stop_active = false;
    commanded_speed_dps = 0;
    motor_motion_requested = false;
  } else if (completed.data[0] == INCREMENT_ANGLE_SPEED ||
             completed.data[0] == ABSOLUTE_ANGLE_SPEED) {
    commanded_speed_dps = 0;
  }
  const int64_t can_tx_us = esp_timer_get_time();
  if (!completed.quiet) destination.println("TX ACK: OK");
  // Only this hardware TX_SUCCESS can produce the corresponding LAT sequence.
  if (completed.latency) {
    destination.printf("LAT,%lu,%llu,%llu,%lld,%lld\n",
                  (unsigned long)completed.sequence,
                  (unsigned long long)completed.imu_ns,
                  (unsigned long long)completed.host_ns,
                  (long long)completed.received_us, (long long)can_tx_us);
  }
  if (index >= 0 && reply_waits[index].early_received) {
    const twai_message_t early = reply_waits[index].early_reply;
    reply_waits[index].early_received = false;
    receive_motor_frame(early);
  }
}

bool submit_can(const CanRequest &request) {
  if (!can_ready || tx_active) {
    if (!can_ready) print_can_unavailable();
    else output.println("CAN BUSY");
    report_request_failure(request);
    return false;
  }
  twai_message_t tx = {};
  tx.identifier = MOTOR_CAN_ID;
  tx.data_length_code = 8;
  // Only a relative increment is unsafe to repeat. Other frames may retry until
  // CAN_ACK_TIMEOUT_MS, when stop/start aborts the old hardware transmission.
  tx.ss = request.data[0] == INCREMENT_ANGLE_SPEED;
  memcpy(tx.data, request.data, 8);
  const esp_err_t result = twai_transmit(&tx, 0);
  if (result != ESP_OK) {
    request_can_recovery();
    output.println(request.data[0] == INCREMENT_ANGLE_SPEED
                       ? "Increment TX queue failed" : "TX queue failed");
    report_request_failure(request);
    print_status();
    return false;
  }
  inflight = request;
  tx_active = true;
  tx_started_at = millis();
  const int index = reply_index(request.data[0]);
  if (index >= 0) {
    reply_waits[index] = {true, request.quiet, false, tx_started_at};
    reply_waits[index].epoch = request.epoch;
    reply_waits[index].read_attempt = request.read_attempt;
  }
  if (request.data[0] == SPEED_CONTROL ||
      request.data[0] == INCREMENT_ANGLE_SPEED ||
      request.data[0] == ABSOLUTE_ANGLE_SPEED) {
    motor_motion_requested = true;
  }
  if (!request.quiet && Serial) print_frame(serial_output, "TX", tx);
  return true;
}

bool queue_manual(const CanRequest &request) {
  if (request.epoch != connection_epoch) {
    report_request_failure(request);
    return false;
  }
  if (!can_ready) {
    print_can_unavailable();
    report_request_failure(request);
    return false;
  }
  const int index = reply_index(request.data[0]);
  if (manual_pending || (awaiting_reply(request.data[0]) &&
                        reply_waits[index].epoch == connection_epoch)) {
    output.println("CAN BUSY: command rejected");
    return false;
  }
  manual_request = request;
  manual_pending = true;
  return true;
}

void read_motor_state() {
  CanRequest request;
  request.data[0] = READ_STATE_1;
  queue_manual(request);
}

void read_motor_position() {
  // A manual p may join an already pending automatic poll.
  if (awaiting_reply(READ_MULTI_TURN_ANGLE) &&
      reply_waits[reply_index(READ_MULTI_TURN_ANGLE)].epoch == connection_epoch) {
    // Explicit p keeps its RX print; the in-flight request retains its quiet flag
    // so a failed automatic poll still reports TX_FAIL,0.
    reply_waits[reply_index(READ_MULTI_TURN_ANGLE)].quiet = false;
    return;
  }
  CanRequest request;
  request.data[0] = READ_MULTI_TURN_ANGLE;
  if (!queue_manual(request)) output.println("Motor position read failed");
}

CanRequest speed_request(int speed_dps) {
  CanRequest request;
  request.data[0] = SPEED_CONTROL;
  request.speed_dps = speed_dps;
  const uint32_t raw = (uint32_t)((int32_t)speed_dps * 100);
  for (unsigned i = 0; i < 4; ++i) request.data[i + 4] = raw >> (8 * i);
  return request;
}

void queue_latest_speed(int speed_dps) {
  const CanRequest request = speed_request(speed_dps);
  if (!can_ready) {
    print_can_unavailable();
    report_request_failure(request);
    return;
  }
  if (manual_pending && manual_request.data[0] != SPEED_CONTROL) {
    output.println("Pending command superseded by latest speed command");
    report_request_failure(manual_request);
  }
  if (request.epoch != connection_epoch) {
    report_request_failure(request);
    return;
  }
  // Keep an in-flight frame immutable; replace only the not-yet-sent command.
  manual_request = request;
  manual_pending = true;
  target_pending = false;
  follow_active = false;
}

bool manual_ready_to_send() {
  return manual_pending && (manual_request.data[0] == SPEED_CONTROL ||
                            !awaiting_reply(manual_request.data[0]));
}

void begin_soft_stop() {
  cancel_queued_motion();
  stop_pending = true;
  next_stop_retry_at = millis();
  // An unconfirmed in-flight motion cannot supply a reliable ramp starting speed.
  const bool motion_inflight = tx_active &&
      (inflight.data[0] == SPEED_CONTROL ||
       inflight.data[0] == INCREMENT_ANGLE_SPEED ||
       inflight.data[0] == ABSOLUTE_ANGLE_SPEED);
  if (commanded_speed_dps == 0 || motion_inflight) {
    soft_stop_active = false;
    return;
  }
  soft_stop_active = true;
  next_soft_stop_step_at = millis() + 100;
  output.printf("Soft stop: %d dps, reduce by %d dps every 100 ms\n",
                commanded_speed_dps, SOFT_STOP_STEP_DPS);
}

void receive_motor_frame(const twai_message_t &rx) {
  const bool from_motor = rx.identifier == MOTOR_CAN_ID ||
                          rx.identifier == MOTOR_CAN_ID + 0x100;
  if (rx.extd || rx.rtr || !from_motor || rx.data_length_code != 8) return;
  const uint8_t command = rx.data[0];
  const int index = reply_index(command);
  const bool matched = index >= 0 && reply_waits[index].active;
  if (matched && !reply_waits[index].acknowledged) {
    reply_waits[index].early_reply = rx;
    reply_waits[index].early_received = true;
    return;
  }
  const bool quiet = matched && reply_waits[index].quiet;
  Print &destination = matched && reply_waits[index].epoch != connection_epoch
                           ? static_cast<Print &>(serial_output)
                           : static_cast<Print &>(output);
  if (matched) reply_waits[index].active = false;
  // A4 replies carry no sequence; they never complete a newer target's LAT.
  if (!quiet) print_frame(destination, "RX", rx);
  if (command == READ_MULTI_TURN_ANGLE && matched) {
    destination.printf("POS_CDEG,%lld\n",
                  (long long)motor_protocol::decode_position(rx.data));
  } else if (command == READ_STATE_1 && matched) {
    const uint16_t voltage = (uint16_t)rx.data[2] | ((uint16_t)rx.data[3] << 8);
    destination.printf("MF5015V2 temp=%dC voltage=%.2fV error=0x%02X\n",
                  (int8_t)rx.data[1], voltage * 0.01f, rx.data[7]);
  }
}

void schedule_can() {
  if (!can_ready || tx_active) return;
  const uint32_t now = millis();
  if (stop_pending) {
    if (soft_stop_active && (int32_t)(now - next_soft_stop_step_at) >= 0) {
      int next_speed = commanded_speed_dps;
      if (next_speed > 0) next_speed = max(0, next_speed - SOFT_STOP_STEP_DPS);
      else next_speed = min(0, next_speed + SOFT_STOP_STEP_DPS);
      next_soft_stop_step_at = now + 100;
      // Send the final A2=0 step too; 81 follows on the next 100 ms stop tick.
      if (commanded_speed_dps != 0) {
        if (!submit_can(speed_request(next_speed))) {
          soft_stop_active = false;
          next_stop_retry_at = now;
        }
        return;
      }
      soft_stop_active = false;
      next_stop_retry_at = now;
    }
    if (!soft_stop_active && (int32_t)(now - next_stop_retry_at) >= 0) {
      CanRequest request;
      request.data[0] = MOTOR_STOP;
      next_stop_retry_at = now + STOP_RETRY_MS;
      output.println("Stop motor");
      submit_can(request);
      return;
    }
    // Stop/ramp has priority when due, but its backoff must not starve reads.
    if (manual_ready_to_send() &&
        (manual_request.data[0] == READ_STATE_1 ||
         manual_request.data[0] == READ_MULTI_TURN_ANGLE)) {
      const CanRequest request = manual_request;
      manual_pending = false;
      submit_can(request);
    }
    return;
  }

  const bool position_due = follow_active &&
      now - last_position_poll_at >= POSITION_POLL_MS &&
      !awaiting_reply(READ_MULTI_TURN_ANGLE);
  // Target/poll fairness also holds under a continuous 100 Hz target stream.
  if (motor_protocol::choose_position_poll(target_pending, position_due,
                                           last_was_target)) {
    CanRequest request;
    request.data[0] = READ_MULTI_TURN_ANGLE;
    request.quiet = true;
    if (manual_pending && manual_request.data[0] == READ_MULTI_TURN_ANGLE) {
      request = manual_request;
      manual_pending = false;
    }
    last_position_poll_at = now;
    last_was_target = false;
    submit_can(request);
  } else if (manual_ready_to_send() &&
             (!target_pending || last_was_target)) {
    const CanRequest request = manual_request;
    manual_pending = false;
    last_was_target = false;
    submit_can(request);
  } else if (target_pending) {
    const CanRequest request = latest_target;
    target_pending = false;
    last_was_target = true;
    submit_can(request);
  } else if (manual_ready_to_send()) {
    const CanRequest request = manual_request;
    manual_pending = false;
    submit_can(request);
  }
}

void service_can() {
  service_can_recovery();
  if (!can_ready) return;
  uint32_t alerts = 0;
  twai_read_alerts(&alerts, 0);
  if (alerts & TWAI_ALERT_BUS_OFF) {
    request_can_recovery();
    if (tx_active) finish_tx(false);
    output.println("CAN bus off; pending targets discarded");
  } else if (tx_active && (alerts & TWAI_ALERT_TX_FAILED)) {
    request_can_recovery();
    finish_tx(false);
  } else if (tx_active && (alerts & TWAI_ALERT_TX_SUCCESS)) {
    finish_tx(true);
  }
  if (!can_ready) return;

  // Bounded draining: CAN traffic cannot monopolize TCP input processing.
  for (unsigned i = 0; i < 16; ++i) {
    twai_message_t rx = {};
    if (twai_receive(&rx, 0) != ESP_OK) break;
    receive_motor_frame(rx);
  }
  if (tx_active && millis() - tx_started_at >= CAN_ACK_TIMEOUT_MS) {
    // TX can complete while RX is drained; check that event before aborting.
    uint32_t terminal = 0;
    twai_read_alerts(&terminal, 0);
    if ((terminal & TWAI_ALERT_TX_SUCCESS) &&
        !(terminal & (TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF))) {
      finish_tx(true);
    } else {
      // Abort hardware before reusing metadata; no relative command is replayed.
      twai_stop();
      request_can_recovery();
      finish_tx(false);
      return;
    }
  }
  for (unsigned i = 0; i < 4; ++i) {
    ReplyWait &wait = reply_waits[i];
    if (!wait.active || !wait.acknowledged ||
        millis() - wait.started_at < CAN_REPLY_TIMEOUT_MS) continue;
    wait.active = false;
    Print &destination = wait.epoch == connection_epoch
                             ? static_cast<Print &>(output)
                             : static_cast<Print &>(serial_output);
    // Only idempotent reads may be repeated, once, through the existing queue.
    if (i < 2 && wait.read_attempt == 0 && !manual_pending &&
        wait.epoch == connection_epoch) {
      CanRequest retry;
      retry.data[0] = i == 0 ? READ_STATE_1 : READ_MULTI_TURN_ANGLE;
      retry.epoch = wait.epoch;
      retry.quiet = wait.quiet;
      retry.read_attempt = 1;
      if (queue_manual(retry)) {
        destination.printf("RX read retry: cmd=0x%02X attempt=1\n", retry.data[0]);
        continue;
      }
    }
    destination.println("RX timeout");
    switch (i) {
      case 1: destination.println("Motor position read failed"); break;
      case 2: break; // A2 TX was ACKed; missing telemetry must not cancel the ramp.
      case 3: destination.println("Increment command failed"); break;
    }
  }
  schedule_can();
}

bool valid_speed(int speed_dps) {
  if (speed_dps < MIN_SPEED_DPS || speed_dps > MAX_SPEED_DPS) {
    output.println("Speed must be an integer from -720 to 720 dps.");
    return false;
  }
  return true;
}

void handle_command(char *line) {
  char command = 0;
  char extra = 0;
  if (sscanf(line, " %c", &command) != 1) return;
  const bool single = sscanf(line, " %c %c", &command, &extra) == 1;
  if (command == 'r' && single) { read_motor_state(); return; }
  if (command == 'p' && single) { read_motor_position(); return; }
  if (command == 's' && single) {
    if (stop_pending) {
      cancel_queued_motion();
      soft_stop_active = false;
      next_stop_retry_at = millis();
    } else begin_soft_stop();
    return;
  }
  if (stop_pending) { output.println("MOTOR_STOP_PENDING"); return; }
  if (command == 'k' && single) return;

  if (command == 'm') {
    int speed = 0;
    if (sscanf(line, " %c %d %c", &command, &speed, &extra) == 2 &&
        valid_speed(speed)) {
      queue_latest_speed(speed);
      return;
    }
  }
  if (command == 't' || command == 'n') {
    double degrees = 0;
    int speed = 0;
    unsigned long sequence = 0;
    unsigned long long imu_ns = 0, host_ns = 0;
    const int fields = sscanf(line, " %c %lf %d %lu %llu %llu %c", &command,
                              &degrees, &speed, &sequence, &imu_ns, &host_ns, &extra);
    if ((command == 't' && fields == 6) ||
        (command == 'n' && (fields == 3 || fields == 6))) {
      CanRequest request;
      request.latency = fields == 6;
      request.sequence = (uint32_t)sequence;
      request.imu_ns = (uint64_t)imu_ns;
      request.host_ns = (uint64_t)host_ns;
      request.received_us = esp_timer_get_time();
      if (!motor_protocol::encode_position(command == 't' ? ABSOLUTE_ANGLE_SPEED
                                                          : INCREMENT_ANGLE_SPEED,
                                           degrees, speed, request.data)) {
        output.println("Position command: finite angle in int32 centidegrees; speed 1..720 dps.");
        if (request.latency) output.printf("TX_FAIL,%lu\n", sequence);
        return;
      }
      if (!can_ready) {
        print_can_unavailable();
        report_request_failure(request);
        return;
      }
      if (command == 't') {
        if ((manual_pending && (manual_request.data[0] == INCREMENT_ANGLE_SPEED ||
                                manual_request.data[0] == SPEED_CONTROL)) ||
            awaiting_reply(INCREMENT_ANGLE_SPEED)) {
          output.println("CAN BUSY: target rejected during manual motion");
          report_request_failure(request);
          return;
        }
        latest_target = request;
        target_pending = true;
        if (!follow_active) {
          last_position_poll_at = millis();
          last_was_target = false;
        }
        follow_active = true;
      } else {
        // Relative n is accepted only when it can be sent exactly once.
        if (tx_active || target_pending || manual_pending ||
            awaiting_reply(INCREMENT_ANGLE_SPEED)) {
          output.println("CAN BUSY: increment rejected");
          report_request_failure(request);
          return;
        }
        if (request.data[4] == 0 && request.data[5] == 0 &&
            request.data[6] == 0 && request.data[7] == 0) {
          output.println("Increment command ignored: magnitude is below 0.005 deg.");
          return;
        }
        follow_active = false;
        output.printf("Increment %.2f deg, speed limit %d dps\n", degrees, speed);
        queue_manual(request);
      }
      return;
    }
  }
  output.println("Invalid command. Use r, p, m -720..720, n <deg> <1..720 dps>, t <absolute_deg> <speed> <seq> <imu_ns> <host_ns>, k, or s.");
}

void connect_wifi() {
  if (WIFI_SSID[0] == '\0' || strcmp(WIFI_SSID, "YOUR_HOTSPOT_SSID") == 0 ||
      strcmp(WIFI_PASSWORD, "YOUR_HOTSPOT_PASSWORD") == 0) {
    output.println("Set WIFI_SSID and WIFI_PASSWORD at the top of this sketch.");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    serial_output.printf("Wi-Fi disconnected: reason=%u\n",
                         info.wifi_sta_disconnected.reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  if (!WiFi.config(WIFI_LOCAL_IP, WIFI_GATEWAY, WIFI_SUBNET, WIFI_DNS)) {
    output.println("Static Wi-Fi IP configuration failed; Wi-Fi was not started.");
    return;
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  output.println("Connecting to Wi-Fi...");
}

void disconnect_motor_client() {
  const bool stop_motion = controller_connected && motor_motion_requested;
  ++connection_epoch;
  cancel_queued_motion();
  soft_stop_active = false;
  controller_connected = false;
  motor_client.stop();
  clear_wifi_output();
  command_length = 0;
  if (stop_motion) {
    stop_pending = true;
    next_stop_retry_at = millis();
    output.println("Wi-Fi controller disconnected; stopping motor.");
  }
}

bool motor_client_closed() {
  int socket_fd = motor_client.fd();
  if (socket_fd < 0) {
    return true;
  }
  uint8_t next_byte = 0;
  // NetworkClient::connected() in ESP32 core 3.3.11 treats recv()==0 as connected.
  return recv(socket_fd, &next_byte, 1, MSG_PEEK | MSG_DONTWAIT) == 0;
}

void reject_motor_client(WiFiClient &client, const char *message) {
  int socket_fd = client.fd();
  if (socket_fd >= 0) {
    send(socket_fd, message, strlen(message), MSG_DONTWAIT);
  }
  client.stop();
}

void service_wifi() {
  if (WiFi.status() != WL_CONNECTED) {
    if (controller_connected) {
      disconnect_motor_client();
    }
    if (server_started) {
      motor_server.end();
      server_started = false;
    }
    return;
  }
  if (!server_started) {
    motor_server.begin();
    motor_server.setNoDelay(true);
    server_started = true;
    output.printf("Wi-Fi motor server: %s:%u\n",
                  WiFi.localIP().toString().c_str(), MOTOR_TCP_PORT);
  }

  if (controller_connected &&
      (!motor_client.connected() || motor_client_closed())) {
    disconnect_motor_client();
  }
  if (controller_connected && motor_motion_requested &&
      millis() - last_motor_command_at > MOTOR_COMMAND_LEASE_MS) {
    output.println("Motor command lease expired; stopping motor.");
    disconnect_motor_client();
  }
  flush_wifi_output();
  WiFiClient incoming = motor_server.accept();
  if (incoming) {
    if ((motor_client && motor_client.connected()) || required_test_mode) {
      reject_motor_client(incoming, "BUSY\r\n");
    } else {
      motor_client = incoming;
      motor_client.setNoDelay(true);
      ++connection_epoch;
      controller_connected = true;
      last_motor_command_at = millis();
      command_length = 0;
      wifi_input_barrier = {};
      clear_wifi_output();
    }
  }
  if (!motor_client || !motor_client.connected()) {
    return;
  }

  for (unsigned budget = 0; budget < 512 && motor_client.available(); ++budget) {
    char incoming_byte = (char)motor_client.read();
    if (discard_input_byte(wifi_input_barrier, incoming_byte)) continue;
    if (incoming_byte == '\r') {
      continue;
    }
    if (incoming_byte == '\n') {
      if (command_length == 0) {
        continue;
      }
      command_buffer[command_length] = '\0';
      command_length = 0;
      last_motor_command_at = millis();
      handle_command(command_buffer);
      command_length = 0;
      flush_wifi_output();
      if (!controller_connected) {
        return;
      }
      continue;
    }
    if (command_length < sizeof(command_buffer) - 1) {
      command_buffer[command_length++] = incoming_byte;
    } else {
      command_length = 0;
      output.println("Command is too long.");
      disconnect_motor_client();
      return;
    }
  }
  flush_wifi_output();
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_MODE
  // USB logging must not hold up CAN commands or Wi-Fi replies when COM7 is unread.
  Serial.setTxTimeoutMs(1);
#endif
  delay(1000);
  output.println();
  output.println("MF5015V2 CAN/Wi-Fi v3 (D6 TX, D7 RX)");
  output.println("TCP/USB: r, p, m <dps>, n <degrees> <speed>, t <absolute_deg> <speed> <seq> <imu_ns> <host_ns>, s, k (USB k 0 exits test mode)");
  output.println("TCP control has no application authentication; use a private hotspot only.");
  can_ready = start_can();
  connect_wifi();
}

bool is_motion_command(uint8_t command) {
  return command == SPEED_CONTROL || command == INCREMENT_ANGLE_SPEED ||
         command == ABSOLUTE_ANGLE_SPEED;
}

void service_usb_lease();

void service_usb() {
  for (unsigned budget = 0; budget < 256; ++budget) {
    const bool has_byte = Serial.available() > 0;
    // Preserve sample's USB monitor support; TCP still requires a full LF line.
    const bool partial_line = usb_length ||
        (usb_input_barrier.partial && !usb_input_barrier.remaining);
    if (!has_byte && (!partial_line || millis() - last_usb_byte_at < 100)) break;
    const char value = has_byte ? (char)Serial.read() : '\n';
    if (has_byte) last_usb_byte_at = millis();
    if (discard_input_byte(usb_input_barrier, value)) {
      if (value == '\r') usb_input_barrier.partial = false;
      continue;
    }
    if (value == '\r' || value == '\n') {
      if (usb_overflow) output.println("Command is too long.");
      else if (usb_length) {
        usb_line[usb_length] = '\0';
        usb_length = 0;
        service_usb_lease();
        last_motor_command_at = millis();
        if (usb_motion_lease_active) last_usb_command_at = millis();
        char command = 0, argument = 0, extra = 0;
        const int fields = sscanf(usb_line, " %c %c %c", &command, &argument, &extra);
        const bool lease_command = fields == 1 && command == 'k';
        const bool release_command = fields == 2 && command == 'k' && argument == '0';
        if (lease_command) {
          if (controller_connected) output.println("BUSY: Wi-Fi controller connected");
          else {
            required_test_mode = true;
            usb_motion_lease_active = true;
            last_usb_command_at = millis();
            output.printf("USB motion lease enabled: %lu ms\n", (unsigned long)USB_MOTION_LEASE_MS);
          }
        } else if (release_command) {
          if (motor_motion_requested || stop_pending || soft_stop_active || target_pending ||
              (manual_pending && is_motion_command(manual_request.data[0])) ||
              (tx_active && is_motion_command(inflight.data[0]))) {
            output.println("USB test mode exit rejected: motion or stop pending");
          } else {
            cancel_queued_motion();
            required_test_mode = false;
            usb_motion_lease_active = false;
            output.println("USB motion lease disabled");
          }
        } else if (required_test_mode && !usb_motion_lease_active &&
                   (command == 'm' || command == 'n' || command == 't')) {
          output.println("USB motion lease required; send k");
        } else handle_command(usb_line);
      }
      usb_length = 0;
      usb_overflow = false;
    } else if (!usb_overflow) {
      if (usb_length < sizeof(usb_line) - 1) usb_line[usb_length++] = value;
      else usb_overflow = true;
    }
  }
}

void service_usb_lease() {
  if (!usb_motion_lease_active || millis() - last_usb_command_at < USB_MOTION_LEASE_MS) return;
  usb_motion_lease_active = false;
  const bool pending_motion = target_pending ||
      (manual_pending && (manual_request.data[0] == SPEED_CONTROL ||
                          manual_request.data[0] == INCREMENT_ANGLE_SPEED));
  cancel_queued_motion();
  if (!motor_motion_requested && !pending_motion) return;
  soft_stop_active = false;
  stop_pending = true;
  next_stop_retry_at = millis();
  output.println("USB motion lease expired; stopping motor");
}

void loop() {
  service_wifi();
  service_usb();
  service_usb_lease();
  service_can();
  flush_wifi_output();
}
