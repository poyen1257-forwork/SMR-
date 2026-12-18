#include <Arduino.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <WiFi.h>
#include <lwip/sockets.h>
#include "esp_timer.h"
#include "driver/twai.h"

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable USB CDC On Boot before using D6/D7 for CAN."
#endif

// Wi-Fi 熱點與 TCP 通訊；密碼只填本機，勿推送至公開 GitHub。
// 保持下列占位文字時，使用 ESP32 先前已保存的熱點設定。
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
static const uint8_t POSITION_ANGLE_SPEED = 0xA4;  // t 直接設定絕對角度，供 Python 最新目標跟隨。
static const uint8_t INCREMENT_ANGLE_SPEED = 0xA8; // n 直接傳送增量角度，與成功的 sample 相同。
static const uint8_t MOTOR_STOP = 0x81;             // 停止馬達。

// 馬達運動限制，速度單位為每秒度數（dps）。
static const int MAX_SPEED_DPS = 720;              // 持續轉動的最大正向速度。
static const int MIN_POSITION_SPEED_DPS = 1;       // 增量角度指令允許的最低速度。
static const int SOFT_STOP_STEP_DPS = 30;          // 緩停時每步降低的速度。

// CAN 回覆與失聯停止保護，時間單位為毫秒。
static const uint32_t CAN_ACK_TIMEOUT_MS = 50;     // 等待匯流排確認的最長時間。
// 等待馬達回覆的最長時間；等待期間不送下一筆。12/18：實測 1,440 筆回覆最慢 1.84 ms，
// 沒收到的都是遺失而非晚到，故由 100 ms 改為 20 ms，減少遺失時擋住下一筆目標的時間。
static const uint32_t CAN_REPLY_TIMEOUT_MS = 20;
static const uint32_t MOTION_COMMAND_PERIOD_MS = 50; // 一般運動命令最多每 50ms 派送一筆。
// 12/18 方案 2：收到新的 t 目標後，ESP 每 INTERP_STEP_MS 送一筆 A4，在 INTERP_DURATION_MS 內
// 從上一筆已送出的設定點線性走到新目標（只內插、不外插，不會超過收到的目標）。
// 中間的 A4 只印 SUBSTEP 到 USB，RESULT/LAT 仍每個 t 序號一筆。停止、非 A4 指令之後的第一個目標直接送。
static const bool INTERP_ENABLED = true;
static const uint32_t INTERP_STEP_MS = 10;
static const uint32_t INTERP_DURATION_MS = 50;
// 12/18 方案 2b：false = 中間 A4 成功時不印 USB（TX/ACK/SUBSTEP OK/RX）；異常仍印。
static const bool INTERP_SUBSTEP_USB_LOG = false;
static_assert(INTERP_STEP_MS > 0 && INTERP_STEP_MS <= INTERP_DURATION_MS, "invalid interpolation timing");
static const uint32_t MOTOR_COMMAND_LEASE_MS = 6000; // 運動指令過期後要求停止的時間。
static const uint32_t STOP_RETRY_MS = 500;         // 停止指令失敗後的重試間隔。
static const uint32_t WIFI_OUTPUT_STALL_MS = 1000; // TCP 持續不可寫時斷線並要求停機。

// CAN 與馬達運動的執行狀態；以下不是使用者要填的設定值。
static bool can_ready = false;                      // CAN 驅動是否已成功啟動。
static bool can_driver_installed = false;           // 清理失敗 TX 時確認驅動是否存在。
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

void on_control_lost();

static uint8_t wifi_output_queue[2048] = {};
static size_t wifi_output_begin = 0;
static size_t wifi_output_end = 0;
static uint32_t wifi_output_progress_at = 0;

void fail_motor_client() {
  controller_connected = false;
  motor_client.stop();
  wifi_output_begin = wifi_output_end = 0;
  command_length = 0;
  on_control_lost();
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
      wifi_output_begin = wifi_output_end = 0;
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

class MotorOutput : public Print {
  const bool wifi;
 public:
  explicit MotorOutput(bool forward_wifi) : wifi(forward_wifi) {}
  using Print::write;

  size_t write(uint8_t value) override { return write(&value, 1); }

  size_t write(const uint8_t *buffer, size_t length) override {
    if (wifi && controller_connected && !queue_wifi_output(buffer, length)) {
      fail_motor_client();
    }
    write_serial_if_ready(buffer, length);
    return length;
  }
};

static MotorOutput serial_output(false), output(true);

void print_frame(Print &destination, const char *label,
                 const twai_message_t &frame) {
  char line[80];
  int length = snprintf(line, sizeof(line), "%s id=0x%03lX dlc=%u data=",
                        label, (unsigned long)frame.identifier,
                        frame.data_length_code);
  if (length < 0 || (size_t)length >= sizeof(line)) {
    return;
  }
  if (frame.data_length_code > sizeof(frame.data)) return;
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

void print_status() {
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) == ESP_OK) {
    output.printf("TWAI state=%d tx_error=%lu rx_error=%lu bus_error=%lu tx_queue=%lu tx_failed=%lu arb_lost=%lu\n",
                  status.state,
                  status.tx_error_counter,
                  status.rx_error_counter,
                  status.bus_error_count,
                  status.msgs_to_tx,
                  status.tx_failed_count,
                  status.arb_lost_count);
  }
}

#include "async_motor_engine.h"

void connect_wifi() {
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
  if (WIFI_SSID[0] == '\0' || strcmp(WIFI_SSID, "YOUR_HOTSPOT_SSID") == 0 ||
      strcmp(WIFI_PASSWORD, "YOUR_HOTSPOT_PASSWORD") == 0) {
    output.println("Connecting using the previously saved Wi-Fi profile.");
    WiFi.begin();
  } else {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
  output.println("Connecting to Wi-Fi...");
}

bool motor_client_closed() {
  int socket_fd = motor_client.fd();
  if (socket_fd < 0) {
    return true;
  }
  uint8_t next_byte = 0;
  // NetworkClient::connected() in ESP32 core 3.3.11 treats recv()==0 as connected.
  const int received = recv(socket_fd, &next_byte, 1, MSG_PEEK | MSG_DONTWAIT);
  return received == 0 || (received < 0 && errno != EAGAIN &&
      errno != EWOULDBLOCK && errno != EINTR);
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
      fail_motor_client();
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
    fail_motor_client();
  }
  if (controller_connected && (motor_motion_requested || motion_pending ||
      (tx_active && is_motion(active_tx))) &&
      millis() - last_motor_command_at > MOTOR_COMMAND_LEASE_MS) {
    output.println("Motor command lease expired; stopping motor.");
    fail_motor_client();
  }
  WiFiClient incoming = motor_server.accept();
  if (incoming) {
    if (motor_client && motor_client.connected()) {
      reject_motor_client(incoming, "BUSY\r\n");
    } else {
      // 舊連線在上方檢查之後才斷（例如 RST）：先走斷線保護丟棄未完成行並要求停機，
      // 再接手新連線，避免覆蓋 socket／epoch 時略過 on_control_lost()。
      if (controller_connected) {
        fail_motor_client();
      }
      motor_client = incoming;
      motor_client.setNoDelay(true);
      controller_connected = true;
      ++control_epoch;
      last_motor_command_at = millis();
      command_length = 0;
      wifi_output_begin = wifi_output_end = 0;
    }
  }
  if (!motor_client || !motor_client.connected()) {
    // 舊連線在上方檢查之後才斷且沒有新連線接手：同輪就走斷線保護，
    // 讓之後的 schedule_can() 只看到 0x81，不會送出佇列中的舊目標。
    if (controller_connected) {
      fail_motor_client();
    }
    return;
  }

  unsigned completed = 0;
  for (unsigned budget = 0; budget < 768 && motor_client.available(); ++budget) {
    char incoming_byte = (char)motor_client.read();
    if (incoming_byte == '\r') {
      continue;
    }
    if (incoming_byte == '\n') {
      if (command_length == 0) {
        continue;
      }
      command_buffer[command_length] = '\0';
      command_from_usb = false;
      handle_command(command_buffer);
      command_length = 0;
      if (!controller_connected) {
        return;
      }
      if (++completed >= 8) return;
      continue;
    }
    if (command_length < sizeof(command_buffer) - 1) {
      command_buffer[command_length++] = incoming_byte;
    } else {
      command_length = 0;
      output.println("Command is too long.");
      fail_motor_client();
      return;
    }
  }
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_MODE
  // USB logging must not hold up CAN commands or Wi-Fi replies when COM7 is unread.
  Serial.setTxTimeoutMs(1);
#endif
  delay(1000);
  output.println();
  output.println("MF5015V2 Wi-Fi/CAN sample base (D6 TX, D7 RX; n=A8, t=A4)");
  output.println("TCP commands: r, p, m <dps>, n <delta> <speed>, t <target> <speed>, s");
  output.println("TCP control has no application authentication; use a private hotspot only.");
  can_ready = start_can();
  connect_wifi();
}

void service_usb() {
  static char line[96] = {};
  static size_t length = 0;
  static bool overflow = false;
  unsigned completed = 0;
  for (unsigned budget = 0; budget < 768 && Serial.available(); ++budget) {
    const char value = (char)Serial.read();
    if (value == '\r') continue;
    if (value == '\n') {
      if (!overflow && length) {
        line[length] = '\0';
        command_from_usb = true;
        handle_command(line);
        command_from_usb = false;
      } else if (overflow) {
        serial_output.println("RESULT,0,REJECTED,COMMAND_TOO_LONG");
      }
      length = 0;
      overflow = false;
      if (++completed >= 8) return;
      continue;
    }
    if (length < sizeof(line) - 1) line[length++] = value;
    else overflow = true;
  }
}

void loop() {
  service_can();
  service_wifi();
  service_usb();
  schedule_can();
  flush_wifi_output();
}
