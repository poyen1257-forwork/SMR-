#include <Arduino.h>
#include "driver/twai.h"
#include "driver/gpio.h"
#include "soc/twai_struct.h"
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp_rom_gpio.h"

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable USB CDC On Boot before using D6/D7 for CAN."
#endif

// Read-only diagnostic; never sends speed, position, enable, or stop commands.
static const gpio_num_t TX_PIN = GPIO_NUM_43;
static const gpio_num_t RX_PIN = GPIO_NUM_44;
static const uint32_t MOTOR_ID = 0x141;
static const uint32_t PROBE_MS = 200;
static const uint8_t READ_STATUS = 0x9A;
static bool installed = false;
static char line[32] = {};
static size_t length = 0;
static gpio_drive_cap_t probe_drive = GPIO_DRIVE_CAP_0;

struct ProbeResult {
  bool queued = false, tx_success = false, tx_failed = false;
  bool bus_off = false, own_echo = false, remote_status = false;
  uint32_t alerts = 0;
  unsigned rx_count = 0;
};

void print_hardware_snapshot() {
  // Diagnostic only: ECC reads rearm error capture; do not use this as a driver hook.
  const uint32_t ecc = TWAI.error_code_capture_reg.val;
  const char *types[] = {"BIT", "FORM", "STUFF", "OTHER"};
  if ((ecc & 31) != 0) {
    Serial.printf("ECC_SNAPSHOT raw=0x%02lX type=%s direction=%s segment=%lu (25=ACK,10=DATA)\n",
                  (unsigned long)ecc, types[(ecc >> 6) & 3],
                  (ecc & 32) ? "RX" : "TX", (unsigned long)(ecc & 31));
  } else Serial.println("ECC_SNAPSHOT unavailable: no valid captured segment");
  Serial.printf("HW_MODE=0x%lX TIMING0=0x%lX TIMING1=0x%lX\n",
                (unsigned long)TWAI.mode_reg.val,
                (unsigned long)TWAI.bus_timing_0_reg.val,
                (unsigned long)TWAI.bus_timing_1_reg.val);
  Serial.printf("RX_ROUTE pin=%lu matrix=%lu inverted=%lu\n",
                (unsigned long)GPIO.func_in_sel_cfg[TWAI_RX_IDX].func_sel,
                (unsigned long)GPIO.func_in_sel_cfg[TWAI_RX_IDX].sig_in_sel,
                (unsigned long)GPIO.func_in_sel_cfg[TWAI_RX_IDX].sig_in_inv);
  for (gpio_num_t pin : {TX_PIN, RX_PIN}) {
    gpio_io_config_t config = {};
    if (gpio_get_io_config(pin, &config) == ESP_OK) {
      Serial.printf("GPIO%u level=%d mux=%lu signal=%lu input=%d output=%d drive=%d\n",
                    (unsigned)pin, gpio_get_level(pin), (unsigned long)config.fun_sel,
                    (unsigned long)config.sig_out, config.ie, config.oe, (int)config.drv);
    }
  }
}

bool remove_driver() {
  if (!installed) return true;
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) != ESP_OK) return false;
  if (status.state == TWAI_STATE_RUNNING && twai_stop() != ESP_OK) return false;
  const esp_err_t result = twai_driver_uninstall();
  if (result == ESP_OK) installed = false;
  else Serial.printf("UNINSTALL_ERROR %d\n", result);
  return !installed;
}

bool start_driver(twai_mode_t mode, uint32_t baud) {
  if (!remove_driver()) return false;
  pinMode((uint8_t)TX_PIN, INPUT_PULLUP);
  pinMode((uint8_t)RX_PIN, INPUT_PULLUP);
  delay(20);
  const int tx_level = digitalRead((uint8_t)TX_PIN);
  const int rx_level = digitalRead((uint8_t)RX_PIN);
  Serial.printf("PIN_LEVEL tx=%d rx=%d\n", tx_level, rx_level);
  if (tx_level == LOW || rx_level == LOW) return false;
  digitalWrite((uint8_t)TX_PIN, HIGH);
  pinMode((uint8_t)TX_PIN, OUTPUT);
  gpio_set_drive_capability(TX_PIN, probe_drive);
  twai_general_config_t general = TWAI_GENERAL_CONFIG_DEFAULT(TX_PIN, RX_PIN, mode);
  general.tx_queue_len = 1;
  general.rx_queue_len = 20;
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
  if (baud == 500000) timing = TWAI_TIMING_CONFIG_500KBITS();
  else if (baud == 250000) timing = TWAI_TIMING_CONFIG_250KBITS();
  else if (baud == 125000) timing = TWAI_TIMING_CONFIG_125KBITS();
  else if (baud == 100000) timing = TWAI_TIMING_CONFIG_100KBITS();
  else if (baud != 1000000) return false;
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  const esp_err_t result = twai_driver_install(&general, &timing, &filter);
  Serial.printf("INSTALL result=%d baud=%lu mode=%d\n", result, (unsigned long)baud, (int)mode);
  if (result != ESP_OK) return false;
  installed = true;
  if (twai_start() != ESP_OK) return false;
  twai_reconfigure_alerts(TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED |
                          TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                          TWAI_ALERT_ARB_LOST, nullptr);
  return true;
}

void probe(twai_mode_t mode, bool single_shot, uint32_t baud, bool pad_loop) {
  const bool self_test = mode == TWAI_MODE_NO_ACK;
  const char *name = pad_loop ? "gpio_pad_loop" : self_test ? "self_no_ack" : "normal";
  Serial.printf("PROBE mode=%s ss=%d baud=%lu drive=%d\n", name,
                single_shot, (unsigned long)baud, (int)probe_drive);
  if (!start_driver(mode, baud)) {
    Serial.println("PROBE_SETUP_FAILED");
    remove_driver();
    return;
  }
  if (pad_loop) {
    // Local GPIO readback only, not a remote ACK test. Motor ID is not used.
    esp_rom_gpio_connect_in_signal(TX_PIN, TWAI_RX_IDX, false);
  }
  twai_message_t tx = {};
  tx.identifier = pad_loop ? 0x123 : MOTOR_ID;
  tx.data_length_code = 8;
  tx.data[0] = READ_STATUS;
  tx.ss = single_shot;
  tx.self = self_test;
  ProbeResult result;
  const esp_err_t queued = twai_transmit(&tx, 0);
  result.queued = queued == ESP_OK;
  Serial.printf("READ_ONLY_TX command=0x9A enqueue=%d\n", queued);
  const uint32_t start = millis();
  while (result.queued && millis() - start < PROBE_MS) {
    uint32_t alerts = 0;
    twai_read_alerts(&alerts, 0);
    result.alerts |= alerts;
    result.tx_success |= (alerts & TWAI_ALERT_TX_SUCCESS) != 0;
    result.tx_failed |= (alerts & TWAI_ALERT_TX_FAILED) != 0;
    result.bus_off |= (alerts & TWAI_ALERT_BUS_OFF) != 0;
    for (unsigned i = 0; i < 20; ++i) {
      twai_message_t rx = {};
      if (twai_receive(&rx, 0) != ESP_OK) break;
      ++result.rx_count;
      Serial.printf("RX id=0x%03lX dlc=%u data=", (unsigned long)rx.identifier, rx.data_length_code);
      for (unsigned j = 0; j < rx.data_length_code && j < 8; ++j) Serial.printf("%02X ", rx.data[j]);
      Serial.println();
      if (rx.extd || rx.rtr || rx.data_length_code != 8) continue;
      const bool own = self_test && rx.identifier == tx.identifier && memcmp(rx.data, tx.data, 8) == 0;
      result.own_echo |= own;
      result.remote_status |= !own && (rx.identifier == MOTOR_ID || rx.identifier == MOTOR_ID + 0x100)
                              && rx.data[0] == READ_STATUS;
    }
    if (result.tx_failed || result.bus_off || (result.tx_success && millis() - start >= 30)) break;
    delay(1);
  }
  twai_status_info_t status = {};
  print_hardware_snapshot();
  if (twai_get_status_info(&status) == ESP_OK) {
    Serial.printf("STATUS state=%d tx_error=%lu rx_error=%lu bus_error=%lu tx_queue=%lu\n",
                  (int)status.state, (unsigned long)status.tx_error_counter,
                  (unsigned long)status.rx_error_counter, (unsigned long)status.bus_error_count,
                  (unsigned long)status.msgs_to_tx);
    Serial.printf("RX_LOSS missed=%lu overrun=%lu\n",
                  (unsigned long)status.rx_missed_count,
                  (unsigned long)status.rx_overrun_count);
  }
  Serial.printf("RESULT mode=%s ss=%d baud=%lu tx_success=%d tx_failed=%d own_echo=%d remote_status=%d rx=%u alerts=0x%lX\n",
                name, single_shot, (unsigned long)baud,
                result.tx_success, result.tx_failed, result.own_echo, result.remote_status,
                result.rx_count, (unsigned long)result.alerts);
  // A successful self_no_ack test is NOT evidence of a remote motor ACK.
  if (!remove_driver()) Serial.println("DRIVER_CLEANUP_FAILED");
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(1);
  delay(1000);
  Serial.println("CAN read-only ACK diagnostic v3; D6 TX / D7 RX.");
  Serial.println("d [100000|125000|250000|500000|1000000] compares weak/default/weak drive using READ STATUS.");
}

void loop() {
  for (unsigned i = 0; i < 64 && Serial.available(); ++i) {
    const char value = (char)Serial.read();
    if (value == '\r') continue;
    if (value == '\n') {
      line[length] = '\0';
      char command = 0, extra = 0;
      unsigned long baud = 1000000;
      const int fields = sscanf(line, " %c %lu %c", &command, &baud, &extra);
      if (command == 'd' && (fields == 1 || fields == 2)) {
        if (baud == 100000 || baud == 125000 || baud == 250000 || baud == 500000 || baud == 1000000) {
          for (gpio_drive_cap_t drive : {GPIO_DRIVE_CAP_0, GPIO_DRIVE_CAP_DEFAULT, GPIO_DRIVE_CAP_0}) {
            probe_drive = drive;
            probe(TWAI_MODE_NORMAL, true, baud, false);
            probe(TWAI_MODE_NORMAL, false, baud, false);
            probe(TWAI_MODE_NO_ACK, true, baud, false);
            probe(TWAI_MODE_NO_ACK, true, baud, true);
          }
          Serial.println("DIAGNOSTIC_DONE");
        } else Serial.println("INVALID_BAUD");
      } else Serial.println("READ_ONLY: only d is accepted");
      length = 0;
    } else if (length < sizeof(line) - 1) line[length++] = value;
    else length = 0;
  }
}
