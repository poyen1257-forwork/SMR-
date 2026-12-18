#pragma once
#include <inttypes.h>
#include <string.h>

// One CAN transaction, one replaceable motion, and one pending read.
struct MotorRequest {
  uint8_t data[8] = {};
  uint32_t sequence = 0, epoch = 0, generation = 0;
  uint64_t imu_ns = 0, host_ns = 0;
  int64_t received_us = 0;
  int speed_dps = 0;
  bool latency = false, usb = false;
  bool interp_sub = false;  // 12/18 方案 2：ESP 內插產生的中間 A4（不對應新的 t 序號）
};

static MotorRequest active_tx, pending_motion, pending_read, stop_request;
static bool tx_active = false, motion_pending = false, read_pending = false;
static bool can_recovering = false, safety_stop = false, last_was_motion = false;
static uint32_t tx_started_at = 0, recover_at = 0, motion_generation = 0;
static uint32_t control_epoch = 0, read_not_before[2] = {};
static bool command_from_usb = false;
// Requests and replies share 0x141; keep the bus free until reply or timeout.
static bool response_active = false, response_acked = false, response_received = false;
static twai_message_t early_reply = {};
static uint32_t response_started_at = 0, next_motion_at = 0;
static int64_t next_bus_tx_us = 0;
static uint32_t next_recovery_allowed_at = 0;
// 12/18 方案 2：內插狀態。interp_from_valid = 上一筆送出的是 A4（設定點可信）。
static bool interp_active = false, interp_from_valid = false;
static int32_t interp_from_cdeg = 0, interp_to_cdeg = 0, last_a4_cdeg = 0;
static uint32_t interp_started_at = 0;
static MotorRequest interp_template;

inline Print &request_output(const MotorRequest &request) {
  if (request.usb || request.interp_sub || request.epoch != control_epoch) return serial_output;
  return output;
}

// 12/18 方案 2b：中間 A4 成功時的 TX／TX ACK／SUBSTEP OK／RX 不印，USB 行數回到約方案 2 之前。
// 失敗、逾時、取代等異常行照常印到 USB。
inline bool quiet_substep(const MotorRequest &request) {
  return request.interp_sub && !INTERP_SUBSTEP_USB_LOG;
}

inline void report_result(const MotorRequest &request, const char *result,
                          const char *reason = "") {
  if (quiet_substep(request) && strcmp(result, "OK") == 0) return;
  request_output(request).printf("%s,%lu,%s,%s,cmd=0x%02X\n",
      request.interp_sub ? "SUBSTEP" : "RESULT",
      (unsigned long)request.sequence, result, reason, request.data[0]);
}

inline int read_index(uint8_t command) {
  return command == READ_STATE_1 ? 0 : command == READ_MULTI_TURN_ANGLE ? 1 : -1;
}

inline bool is_motion(const MotorRequest &request) {
  return request.data[0] == POSITION_ANGLE_SPEED || request.data[0] == INCREMENT_ANGLE_SPEED ||
      (request.data[0] == SPEED_CONTROL && request.speed_dps != 0);
}

inline void discard_queued_motion(const char *reason) {
  ++motion_generation;
  interp_active = false;
  if (motion_pending) report_result(pending_motion, "SUPERSEDED", reason);
  motion_pending = false;
}

inline MotorRequest make_request(uint8_t command) {
  MotorRequest request;
  request.data[0] = command;
  request.epoch = control_epoch;
  request.usb = command_from_usb;
  request.received_us = esp_timer_get_time();
  return request;
}

inline MotorRequest make_speed(int speed) {
  MotorRequest request = make_request(SPEED_CONTROL);
  request.speed_dps = speed;
  const uint32_t raw = (uint32_t)((int32_t)speed * 100);
  for (unsigned i = 0; i < 4; ++i) request.data[4 + i] = raw >> (8 * i);
  return request;
}

inline void encode_angle(MotorRequest &request, int32_t cdeg) {
  request.data[2] = request.speed_dps & 0xff;
  request.data[3] = (request.speed_dps >> 8) & 0xff;
  for (unsigned i = 0; i < 4; ++i) request.data[4 + i] = (uint32_t)cdeg >> (8 * i);
}

inline int32_t request_angle(const MotorRequest &request) {
  uint32_t raw = 0;
  for (unsigned i = 0; i < 4; ++i) raw |= (uint32_t)request.data[4 + i] << (8 * i);
  return (int32_t)raw;
}

inline void report_read_failure(const MotorRequest &request) {
  if (request.data[0] == READ_MULTI_TURN_ANGLE)
    request_output(request).println("Motor position read failed");
}

inline bool start_can() {
  pinMode((uint8_t)CAN_TX_PIN, INPUT_PULLUP);
  pinMode((uint8_t)CAN_RX_PIN, INPUT_PULLUP);
  delay(20);
  if (digitalRead((uint8_t)CAN_TX_PIN) == LOW || digitalRead((uint8_t)CAN_RX_PIN) == LOW) {
    output.println("CAN start failed: D6 or D7 is LOW");
    return false;
  }
  digitalWrite((uint8_t)CAN_TX_PIN, HIGH);
  pinMode((uint8_t)CAN_TX_PIN, OUTPUT);
  gpio_set_drive_capability(CAN_TX_PIN, GPIO_DRIVE_CAP_0);
  twai_general_config_t config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  config.tx_queue_len = 1;
  config.rx_queue_len = 20;
  twai_timing_config_t timing = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&config, &timing, &filter) != ESP_OK) return false;
  can_driver_installed = true;
  if (twai_start() != ESP_OK || twai_reconfigure_alerts(TWAI_ALERT_TX_SUCCESS |
      TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_ERROR, nullptr) != ESP_OK) {
    twai_stop();
    if (twai_driver_uninstall() == ESP_OK) can_driver_installed = false;
    return false;
  }
  output.println("CAN started: 1 Mbps, standard ID 0x141");
  return true;
}

inline void expedite_can_recovery() {
  const uint32_t soon = millis() + 10;
  if (can_recovering && (int32_t)(recover_at - soon) > 0) recover_at = soon;
}

inline void request_can_recovery() {
  if (can_recovering) {
    if (tx_active || stop_pending) expedite_can_recovery();
    return;
  }
  can_ready = false;
  can_recovering = true;
  recover_at = millis() + 10;
  if (!tx_active && !stop_pending && (int32_t)(recover_at - next_recovery_allowed_at) < 0)
    recover_at = next_recovery_allowed_at;
}

inline void finish_tx(bool success, const char *failure = "NO_ACK_OR_BUS_ERROR");

// 12/18: a failed single-shot motion frame (A4/A8/non-zero speed, ss=1) is already
// finished by the controller, so there is no hardware retransmission to abort. While
// the controller still reports RUNNING, a driver reinstall would only block every
// later target for up to 500 ms (next_recovery_allowed_at); the next 50 ms target is
// sent instead. Bus-off, any other state, reads and stops keep the reinstall path.
inline bool keep_driver_after_failed_motion(const MotorRequest &completed) {
  if (!is_motion(completed)) return false;
  twai_status_info_t status = {};
  return twai_get_status_info(&status) == ESP_OK && status.state == TWAI_STATE_RUNNING;
}

inline void service_can_recovery() {
  if (!can_recovering || (int32_t)(millis() - recover_at) < 0) return;
  recover_at = millis() + 100;
  if (can_driver_installed) {
    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK || status.state == TWAI_STATE_RECOVERING) return;
    if (status.state == TWAI_STATE_BUS_OFF) {
      twai_initiate_recovery();
      return;
    }
    if (status.state == TWAI_STATE_RUNNING && twai_stop() != ESP_OK) return;
    // Match sample cleanup: abort hardware TX, then reinstall without replaying it.
    uint32_t terminal = 0;
    twai_read_alerts(&terminal, 0);
    if (tx_active) {
      if ((terminal & TWAI_ALERT_TX_SUCCESS) &&
          !(terminal & (TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF))) finish_tx(true);
      else finish_tx(false, "TX_ABORTED");
    }
    if (twai_driver_uninstall() != ESP_OK) return;
    can_driver_installed = false;
  }
  can_ready = start_can();
  if (!can_ready) return;
  can_recovering = false;
  next_recovery_allowed_at = millis() + 500;
  output.println("CAN controller ready; waiting for a real transmission result.");
}

inline void decode_motor_frame(Print &destination, const twai_message_t &frame) {
  print_frame(destination, "RX", frame);
  if (frame.data[0] == READ_STATE_1) {
    const uint16_t voltage = (uint16_t)frame.data[2] | ((uint16_t)frame.data[3] << 8);
    destination.printf("MF5015V2 temp=%dC voltage=%.2fV error=0x%02X\n",
        (int8_t)frame.data[1], voltage * 0.01f, frame.data[7]);
  } else if (frame.data[0] == READ_MULTI_TURN_ANGLE) {
    uint64_t raw = 0;
    for (unsigned i = 1; i < 8; ++i) raw |= (uint64_t)frame.data[i] << (8 * (i - 1));
    const int64_t cdeg = (int64_t)raw - ((raw & (1ULL << 55)) ? (1LL << 56) : 0);
    destination.printf("POS_CDEG,%lld\n", (long long)cdeg);
  }
}

inline void finish_tx(bool success, const char *failure) {
  const MotorRequest completed = active_tx;
  tx_active = false;
  Print &destination = request_output(completed);
  if (!success) {
    response_active = false;
    next_bus_tx_us = esp_timer_get_time() + 2000;
    const int index = read_index(completed.data[0]);
    if (index >= 0) read_not_before[index] = millis() + CAN_REPLY_TIMEOUT_MS;
    report_result(completed, "FAILED", failure);
    destination.println("TX failed: no CAN ACK or bus error");
    report_read_failure(completed);
    if (stop_pending) soft_stop_active = false;
    print_status();
    if (!keep_driver_after_failed_motion(completed)) request_can_recovery();
    return;
  }
  if (!quiet_substep(completed)) destination.println("TX ACK: OK");
  report_result(completed, "OK", "CAN_TX_SUCCESS");
  if (completed.latency) destination.printf("LAT,%lu,%llu,%llu,%lld,%lld\n",
      (unsigned long)completed.sequence, (unsigned long long)completed.imu_ns,
      (unsigned long long)completed.host_ns, (long long)completed.received_us,
      (long long)esp_timer_get_time());
  response_acked = true;
  response_started_at = millis();
  if (response_received) {
    response_active = false;
    if (!quiet_substep(completed)) decode_motor_frame(destination, early_reply);
  }
  if (completed.data[0] == SPEED_CONTROL) {
    commanded_speed_dps = completed.speed_dps;
    motor_motion_requested = completed.speed_dps != 0;
    if (completed.speed_dps == 0 && !soft_stop_active &&
        completed.generation == stop_request.generation) stop_pending = safety_stop = false;
  } else if (completed.data[0] == MOTOR_STOP) {
    motor_motion_requested = false;
    if (completed.generation == stop_request.generation)
      stop_pending = soft_stop_active = safety_stop = false;
    commanded_speed_dps = 0;
  } else if (is_motion(completed)) {
    motor_motion_requested = true;
    commanded_speed_dps = 0;
  }
}

inline bool submit_can(const MotorRequest &request) {
  if (!request.usb && request.epoch != control_epoch) {
    report_result(request, "SUPERSEDED", "OLD_CONNECTION");
    return false;
  }
  twai_message_t frame = {};
  frame.identifier = MOTOR_CAN_ID;
  frame.data_length_code = 8;
  // Motion (A4/A8/non-zero speed) is single-shot: a failed target is never replayed.
  // Reads, stop and m 0 are idempotent; like the working sample, let the controller
  // retransmit them so one missed ACK does not force a full driver reinstall.
  frame.ss = is_motion(request) ? 1 : 0;
  memcpy(frame.data, request.data, 8);
  uint32_t old_alerts = 0;
  twai_read_alerts(&old_alerts, 0);
  if (twai_transmit(&frame, 0) != ESP_OK) {
    report_result(request, "FAILED", "TX_QUEUE_UNAVAILABLE");
    request_output(request).println("TX queue failed");
    report_read_failure(request);
    request_can_recovery();
    return false;
  }
  active_tx = request;
  tx_active = response_active = true;
  response_acked = response_received = false;
  tx_started_at = response_started_at = millis();
  if (is_motion(request)) {
    motor_motion_requested = true;
    next_motion_at = millis() + (INTERP_ENABLED ? INTERP_STEP_MS : MOTION_COMMAND_PERIOD_MS);
  }
  // 內插起點只接續已送出的 A4；停止、速度、增量等非讀取指令之後，下一個目標直接送。
  if (request.data[0] == POSITION_ANGLE_SPEED) {
    last_a4_cdeg = request_angle(request);
    interp_from_valid = true;
  } else if (read_index(request.data[0]) < 0) {
    interp_from_valid = false;
  }
  if (!quiet_substep(request)) print_frame(serial_output, "TX", frame);
  return true;
}

inline void receive_motor_frame(const twai_message_t &frame) {
  if (frame.extd || frame.rtr || frame.data_length_code != 8 ||
      (frame.identifier != MOTOR_CAN_ID && frame.identifier != MOTOR_CAN_ID + 0x100)) return;
  if (!response_active || frame.data[0] != active_tx.data[0]) {
    print_frame(output, "RX", frame);
    return;
  }
  response_received = true;
  if (!response_acked) {
    early_reply = frame;
    return;
  }
  if (response_acked) response_active = false;
  if (!quiet_substep(active_tx)) decode_motor_frame(request_output(active_tx), frame);
}

inline void queue_stop(MotorRequest request, bool soft) {
  discard_queued_motion("STOP_REQUESTED");
  if (stop_pending && soft) {
    expedite_can_recovery();
    report_result(request, "SUPERSEDED", "STOP_ALREADY_PENDING");
    return;
  }
  if (stop_pending && !(tx_active && active_tx.generation == stop_request.generation &&
      (active_tx.data[0] == MOTOR_STOP ||
       (active_tx.data[0] == SPEED_CONTROL && active_tx.speed_dps == 0))))
    report_result(stop_request, "SUPERSEDED", "NEWER_STOP");
  request.generation = motion_generation;
  stop_request = request;
  stop_pending = true;
  expedite_can_recovery();
  soft_stop_active = soft && commanded_speed_dps != 0 && !tx_active;
  next_soft_stop_step_at = millis() + 100;
  next_stop_retry_at = millis();
  if (soft_stop_active) output.printf("Soft stop: %d dps, reduce by %d dps every 100 ms\n",
      commanded_speed_dps, SOFT_STOP_STEP_DPS);
}

inline void on_control_lost() {
  const bool needs_stop = motor_motion_requested || motion_pending || stop_pending || soft_stop_active ||
      (tx_active && is_motion(active_tx));
  ++control_epoch;
  if (read_pending) report_result(pending_read, "SUPERSEDED", "CONTROLLER_DISCONNECTED");
  read_pending = false;
  if (needs_stop) {
    safety_stop = true;
    queue_stop(make_request(MOTOR_STOP), false);
    output.println("Controller disconnected; stop requested, not yet confirmed.");
  } else discard_queued_motion("CONTROLLER_DISCONNECTED");
}

inline void queue_motion(MotorRequest request) {
  if (!can_driver_installed && !can_recovering) {
    report_result(request, "FAILED", "CAN_NOT_INITIALIZED");
    return;
  }
  // Merge only unsent increments; a transmitted A8 must never be replayed.
  if (motion_pending && request.data[0] == INCREMENT_ANGLE_SPEED &&
      pending_motion.data[0] == INCREMENT_ANGLE_SPEED &&
      request.usb == pending_motion.usb && request.epoch == pending_motion.epoch) {
    const int64_t sum = (int64_t)request_angle(pending_motion) + request_angle(request);
    if (sum < INT32_MIN || sum > INT32_MAX) {
      report_result(request, "REJECTED", "POSITION_RANGE");
      return;
    }
    encode_angle(request, (int32_t)sum);
  }
  discard_queued_motion("NEWER_MOTION");
  request.generation = motion_generation;
  pending_motion = request;
  motion_pending = true;
  if (!stop_pending) soft_stop_active = false;
  last_motor_command_at = millis();
}

// 12/18 方案 2：第一筆就前進一步（STEP/DURATION），DURATION 後剛好等於新目標。
inline int32_t interp_setpoint(uint32_t now) {
  const uint32_t elapsed = (now - interp_started_at) + INTERP_STEP_MS;
  if (elapsed >= INTERP_DURATION_MS) return interp_to_cdeg;
  const int64_t delta = (int64_t)interp_to_cdeg - interp_from_cdeg;
  return (int32_t)(interp_from_cdeg + delta * (int64_t)elapsed / (int64_t)INTERP_DURATION_MS);
}

inline void schedule_can() {
  if (!can_ready || tx_active || response_active || esp_timer_get_time() < next_bus_tx_us) return;
  const uint32_t now = millis();
  if (stop_pending) {
    if (soft_stop_active) {
      if ((int32_t)(now - next_soft_stop_step_at) < 0) return;
      next_soft_stop_step_at = now + 100;
      if (commanded_speed_dps != 0) {
        const int speed = commanded_speed_dps > 0 ? max(0, commanded_speed_dps - SOFT_STOP_STEP_DPS)
                                                : min(0, commanded_speed_dps + SOFT_STOP_STEP_DPS);
        MotorRequest ramp = make_speed(speed);
        ramp.usb = stop_request.usb;
        ramp.epoch = stop_request.epoch;
        ramp.generation = stop_request.generation;
        submit_can(ramp);
        return;
      }
      soft_stop_active = false;
    }
    if ((int32_t)(now - next_stop_retry_at) >= 0) {
      if (safety_stop) stop_request.epoch = control_epoch;
      next_stop_retry_at = now + STOP_RETRY_MS;
      output.println("Stop motor");
      submit_can(stop_request);
      return;
    }
  }
  const int index = read_pending ? read_index(pending_read.data[0]) : -1;
  const bool can_read = index >= 0 && (int32_t)(now - read_not_before[index]) >= 0;
  if (can_read && (!motion_pending || last_was_motion || stop_pending)) {
    const MotorRequest request = pending_read;
    read_pending = last_was_motion = false;
    submit_can(request);
  } else if ((motion_pending || interp_active) && !stop_pending) {
    if ((controller_connected && motor_client.available()) || Serial.available()) return;
    if ((int32_t)(now - next_motion_at) < 0) return;
    MotorRequest request;
    if (motion_pending) {
      request = pending_motion;
      motion_pending = false;
      if (INTERP_ENABLED && request.data[0] == POSITION_ANGLE_SPEED && interp_from_valid) {
        interp_template = request;
        interp_from_cdeg = last_a4_cdeg;
        interp_to_cdeg = request_angle(request);
        interp_started_at = now;
        const int32_t setpoint = interp_setpoint(now);
        encode_angle(request, setpoint);
        interp_active = setpoint != interp_to_cdeg;
      }
    } else {
      request = interp_template;
      request.interp_sub = true;
      request.latency = false;
      const int32_t setpoint = interp_setpoint(now);
      encode_angle(request, setpoint);
      interp_active = setpoint != interp_to_cdeg;
    }
    last_was_motion = true;
    submit_can(request);
  }
}

inline void settle_tx_alerts(uint32_t alerts) {
  if (tx_active && (alerts & (TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF))) finish_tx(false);
  else if (tx_active && (alerts & TWAI_ALERT_TX_SUCCESS)) finish_tx(true);
  if (alerts & TWAI_ALERT_BUS_OFF) request_can_recovery();
}

inline void service_can() {
  service_can_recovery();
  if (!can_ready) return;
  uint32_t alerts = 0;
  twai_read_alerts(&alerts, 0);
  settle_tx_alerts(alerts);
  if (tx_active && millis() - tx_started_at >= CAN_ACK_TIMEOUT_MS) {
    twai_read_alerts(&alerts, 0);
    settle_tx_alerts(alerts);
    if (tx_active) request_can_recovery();
  }
  if (!can_ready) return;
  for (unsigned i = 0; i < 12; ++i) {
    twai_message_t frame = {};
    if (twai_receive(&frame, 0) != ESP_OK) break;
    receive_motor_frame(frame);
  }
  if (response_active && response_acked && millis() - response_started_at >= CAN_REPLY_TIMEOUT_MS) {
    request_output(active_tx).printf("RX timeout: cmd=0x%02X\n", active_tx.data[0]);
    report_read_failure(active_tx);
    const int index = read_index(active_tx.data[0]);
    if (index >= 0) read_not_before[index] = millis() + CAN_REPLY_TIMEOUT_MS;
    response_active = false;
    next_bus_tx_us = esp_timer_get_time() + 2000;
  }
}

inline void handle_command(char *line) {
  char command = 0, extra = 0;
  if (sscanf(line, " %c", &command) != 1) return;
  const bool single = sscanf(line, " %c %c", &command, &extra) == 1;
  if ((command == 'r' || command == 'p') && single) {
    MotorRequest request = make_request(command == 'r' ? READ_STATE_1 : READ_MULTI_TURN_ANGLE);
    if (!can_driver_installed) {
      report_result(request, "FAILED", "CAN_NOT_INITIALIZED");
      report_read_failure(request);
      return;
    }
    if (read_pending) {
      report_result(pending_read, "SUPERSEDED", "NEWER_READ");
      report_read_failure(pending_read);
    }
    pending_read = request;
    read_pending = true;
    last_motor_command_at = millis();
    return;
  }
  if (command == 's' && single) {
    last_motor_command_at = millis();
    queue_stop(make_request(MOTOR_STOP), true);
    return;
  }
  if (command == 'k' && single) {
    if (!command_from_usb && controller_connected) last_motor_command_at = millis();
    return;
  }
  if (command == 'm') {
    double speed = 0;
    if (sscanf(line, " %c %lf %c", &command, &speed, &extra) == 2 &&
        isfinite(speed) && speed == trunc(speed) && speed >= -MAX_SPEED_DPS && speed <= MAX_SPEED_DPS) {
      if (speed == 0) {
        last_motor_command_at = millis();
        queue_stop(make_speed(0), false);
      } else queue_motion(make_speed((int)speed));
      return;
    }
  }
  if (command == 't' || command == 'n') {
    double degrees = 0, speed = 0;
    int used = 0;
    MotorRequest request = make_request(command == 'n' ? INCREMENT_ANGLE_SPEED : POSITION_ANGLE_SPEED);
    int fields = sscanf(line, " %c %lf %lf %" SCNu32 " %llu %llu %n", &command, &degrees, &speed,
        &request.sequence, &request.imu_ns, &request.host_ns, &used);
    request.latency = fields == 6 && line[used] == '\0';
    if (!request.latency) {
      used = 0;
      fields = sscanf(line, " %c %lf %lf %n", &command, &degrees, &speed, &used);
      request.sequence = 0;
    }
    const double scaled = round(degrees * 100.0);
    if ((request.latency || fields == 3) && line[used] == '\0' &&
        isfinite(degrees) && isfinite(scaled) && scaled >= INT32_MIN && scaled <= INT32_MAX &&
        isfinite(speed) && speed == trunc(speed) && speed >= MIN_POSITION_SPEED_DPS && speed <= MAX_SPEED_DPS) {
      request.speed_dps = (int)speed;
      if (command == 'n' && scaled == 0) {
        report_result(request, "SUPERSEDED", "NO_MOVEMENT");
        return;
      }
      encode_angle(request, (int32_t)scaled);
      queue_motion(request);
      return;
    }
    report_result(request, "REJECTED", "INVALID_POSITION_COMMAND");
  } else report_result(make_request(0), "REJECTED", "INVALID_COMMAND");
  output.println("Invalid command. Use r, p, m <dps>, n <delta> <speed>, t <target> <speed>, or s.");
}
