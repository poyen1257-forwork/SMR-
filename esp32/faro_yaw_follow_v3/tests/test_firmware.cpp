// Compile this file with tests/stubs first on the include path. No hardware I/O.
#include "../faro_yaw_follow_v3.ino"

static void reset() {
  fake_now_ms = 0;
  fake_alerts = 0;
  fake_alerts_during_receive = 0;
  fake_rx.clear();
  fake_sent.clear();
  fake_transmit_result = ESP_OK;
  fake_stop_count = 0;
  fake_can_state = TWAI_STATE_RUNNING;
  fake_recovery_count = 0;
  fake_start_result = ESP_OK;
  fake_stop_result = ESP_OK;
  fake_status_result = ESP_OK;
  Serial.log.clear();
  Serial.input.clear();
  can_ready = true;
  can_restart_pending = false;
  next_can_restart_at = 0;
  usb_motion_lease_active = false;
  required_test_mode = false;
  last_usb_command_at = 0;
  soft_stop_active = false;
  commanded_speed_dps = 0;
  tx_active = false;
  inflight = {};
  for (auto &wait : reply_waits) wait = {};
  manual_pending = false;
  target_pending = false;
  follow_active = false;
  last_was_target = false;
  last_position_poll_at = 0;
  motor_motion_requested = false;
  stop_pending = false;
  next_stop_retry_at = 0;
  controller_connected = false;
  connection_epoch = 0;
  command_length = 0;
  usb_length = 0;
  usb_overflow = false;
  last_usb_byte_at = 0;
  wifi_input_barrier = {};
  usb_input_barrier = {};
  motor_client = {};
  motor_server.incoming.clear();
  fake_sockets.clear();
  server_started = false;
  last_motor_command_at = 0;
  clear_wifi_output();
}

static void command(const char *text) {
  std::string copy(text);
  handle_command(copy.data());
}

static twai_message_t reply(uint8_t opcode) {
  twai_message_t result;
  result.identifier = MOTOR_CAN_ID;
  result.data_length_code = 8;
  result.data[0] = opcode;
  return result;
}

static void ack(bool with_reply = false) {
  assert(tx_active);
  if (with_reply) fake_rx.push_back(reply(inflight.data[0]));
  fake_alerts |= TWAI_ALERT_TX_SUCCESS;
  service_can();
}

static void test_protocol() {
  uint8_t data[8];
  assert(motor_protocol::encode_position(0xA4, -2.0, 180, data));
  const uint8_t expected[] = {0xA4, 0, 0xB4, 0, 0x38, 0xFF, 0xFF, 0xFF};
  assert(memcmp(data, expected, 8) == 0);
  assert(motor_protocol::encode_position(0xA8, 0.01, 720, data));
  assert(data[2] == 0xD0 && data[3] == 2 && data[4] == 1);
  assert(motor_protocol::encode_position(0xA4, -21474836.48, 1, data));
  assert(data[7] == 0x80 && data[4] == 0);
  assert(!motor_protocol::encode_position(0xA4, 21474836.48, 180, data));
  assert(!motor_protocol::encode_position(0xA4, NAN, 180, data));
  assert(!motor_protocol::encode_position(0xA4, 1, 721, data));
  const uint8_t negative[] = {0x92, 0x48, 0xEB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  assert(motor_protocol::decode_position(negative) == -5304);
  const uint8_t wide[] = {0x92, 0, 0, 0, 0, 1, 0, 0};
  assert(motor_protocol::decode_position(wide) == INT64_C(4294967296));
}

static void test_latest_target_and_no_rx_wait() {
  reset();
  command("t 1 180 1 100 200");
  service_can();
  assert(fake_sent.size() == 1 && tx_active);
  command("t 2 180 2 101 201");
  command("t 3 180 3 102 202");
  service_can();
  assert(fake_sent.size() == 1 && Serial.log.find("LAT,") == std::string::npos);
  fake_now_ms = 5;
  ack();
  assert(fake_sent.size() == 2 && inflight.sequence == 3);
  assert(Serial.log.find("LAT,1,100,200,0,5000") != std::string::npos);
  assert(Serial.log.find("LAT,2,") == std::string::npos);
  fake_now_ms = 10;
  ack();
  assert(inflight.data[0] == 0x92);
  command("t 4 180 4 103 203");
  fake_now_ms = 11;
  ack(); // Deliberately no 92 RX. A4 must still be submitted now.
  assert(awaiting_reply(0x92));
  assert(inflight.data[0] == 0xA4 && inflight.sequence == 4);
  auto position = reply(0x92);
  const uint8_t negative[] = {0x92, 0x48, 0xEB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  memcpy(position.data, negative, 8);
  fake_rx.push_back(position);
  service_can();
  assert(Serial.log.find("POS_CDEG,-5304") != std::string::npos);
}

static void test_failures_are_not_ack() {
  reset();
  command("t 1 180 7 0 0");
  service_can();
  fake_alerts = TWAI_ALERT_TX_FAILED | TWAI_ALERT_TX_SUCCESS;
  service_can();
  assert(Serial.log.find("TX_FAIL,7") != std::string::npos);
  assert(Serial.log.find("LAT,7,") == std::string::npos);
  reset();
  command("t 1 180 8 0 0");
  service_can();
  ack();
  fake_now_ms = 10;
  service_can();
  assert(inflight.data[0] == 0x92 && inflight.quiet);
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  assert(Serial.log.find("TX_FAIL,0") != std::string::npos);
}

static void test_n_busy_no_retry_and_deadline() {
  reset();
  command("n 1 180 8 0 0");
  service_can();
  command("n 2 180 9 0 0");
  assert(Serial.log.find("CAN BUSY: increment rejected") != std::string::npos);
  assert(Serial.log.find("TX_FAIL,9") != std::string::npos);
  fake_now_ms = CAN_ACK_TIMEOUT_MS;
  service_can();
  assert(can_restart_pending && !tx_active);
  assert(Serial.log.find("TX_FAIL,8") != std::string::npos);
  service_can();
  assert(fake_stop_count == 1 && inflight.data[0] == MOTOR_STOP);
  ack(true);
  for (unsigned i = 0; i < 20; ++i) { ++fake_now_ms; service_can(); }
  assert(fake_sent.size() == 2); // Failed increment + direct stop; no increment replay.
}

static void test_poll_fairness_under_target_flood() {
  reset();
  for (unsigned i = 0; i < 200; ++i) {
    fake_now_ms = i;
    command("t 2 180 1 0 0");
    if (tx_active) {
      fake_rx.push_back(reply(inflight.data[0]));
      fake_alerts = TWAI_ALERT_TX_SUCCESS;
    }
    service_can();
  }
  unsigned polls = 0, targets = 0;
  for (const auto &frame : fake_sent) {
    polls += frame.data[0] == 0x92;
    targets += frame.data[0] == 0xA4;
  }
  assert(polls >= 18 && targets > 150);
}

static void test_stop_and_disconnect_discard_targets() {
  reset();
  command("t 1 180 1 0 0");
  service_can();
  command("t 20 180 2 0 0");
  command("s");
  assert(!target_pending && !follow_active);
  ack();
  assert(inflight.data[0] == 0x81);
  ack(true);
  assert(!stop_pending && !motor_motion_requested);
  fake_now_ms += 20;
  service_can();
  assert(fake_sent.size() == 2);

  command("t 30 180 3 0 0");
  fail_motor_client();
  assert(!target_pending && !follow_active);
  service_can();
  assert(fake_sent.size() == 2);
}

static void test_early_rx_and_reply_deadline() {
  reset();
  command("p");
  service_can();
  fake_rx.push_back(reply(0x92));
  service_can(); // RX arrived before TX_SUCCESS was observed by the poller.
  assert(Serial.log.find("POS_CDEG") == std::string::npos);
  ack();
  assert(Serial.log.find("POS_CDEG,0") != std::string::npos);
  command("r");
  service_can();
  ack();
  fake_now_ms += CAN_REPLY_TIMEOUT_MS;
  service_can();
  assert(awaiting_reply(0x9A) && inflight.read_attempt == 1);
  ack();
  fake_now_ms += CAN_REPLY_TIMEOUT_MS;
  service_can();
  assert(!awaiting_reply(0x9A));
  assert(Serial.log.find("RX timeout") != std::string::npos);
}

static void test_soft_stop() {
  reset();
  command("m 180");
  service_can();
  ack(true);
  command("s");
  for (unsigned step = 1; step <= 7; ++step) {
    fake_now_ms = step * 100;
    service_can();
    assert(tx_active);
    if (step <= 6) {
      assert(inflight.data[0] == 0xA2);
      assert(inflight.speed_dps == 180 - int(step * 30));
    } else assert(inflight.data[0] == 0x81);
    ack(true);
  }
  assert(!stop_pending && commanded_speed_dps == 0);
}

static void test_wrap_and_bus_off() {
  reset();
  fake_now_ms = UINT32_MAX - 5;
  command("t 1 180 5 0 0");
  service_can();
  fake_now_ms = 4;
  ack();
  assert(inflight.data[0] == 0x92 && fake_stop_count == 0);
  command("t 2 180 6 0 0");
  fake_can_state = TWAI_STATE_BUS_OFF;
  fake_alerts = TWAI_ALERT_BUS_OFF;
  service_can();
  assert(!can_ready && !target_pending && !follow_active);
  command("t 2 180 7 0 0");
  assert(Serial.log.find("MOTOR_STOP_PENDING") != std::string::npos);
  assert(!target_pending); // A pending stop still outranks new motion after bus-off.
  stop_pending = false;
  command("t 2 180 7 0 0");
  assert(Serial.log.find("TX_FAIL,7") != std::string::npos);
}

static std::string wifi_log() {
  return std::string(reinterpret_cast<const char *>(wifi_output_queue + wifi_output_begin),
                     wifi_output_end - wifi_output_begin);
}

static void test_client_epoch() {
  reset();
  connection_epoch = 1;
  command("t 1 180 900 0 0");
  service_can();
  fail_motor_client();
  ++connection_epoch; // A new accepted TCP client starts its own sequence at 1.
  controller_connected = true;
  ack();
  assert(wifi_log().find("LAT,900,") == std::string::npos);
  assert(Serial.log.find("LAT,900,") != std::string::npos);
  ack(true); // Complete the disconnect stop.
  clear_wifi_output();
  command("t 2 180 1 0 0");
  service_can();
  ack();
  assert(wifi_log().find("LAT,1,") != std::string::npos);

  reset();
  connection_epoch = 1;
  command("t 1 180 900 0 0");
  service_can();
  fail_motor_client();
  ++connection_epoch;
  controller_connected = true;
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  assert(wifi_log().find("TX_FAIL,900") == std::string::npos);
}

static void test_read_inflight_keeps_soft_stop() {
  reset();
  command("m 180");
  service_can();
  ack(true);
  command("p");
  service_can();
  command("s");
  assert(soft_stop_active);
  ack(true);
  fake_now_ms = 100;
  service_can();
  assert(inflight.data[0] == 0xA2 && inflight.speed_dps == 150);
}

static void test_latest_speed_replaces_pending_speed_without_waiting_for_rx() {
  reset();
  command("m180");
  service_can();
  command("m360");
  command("m720");
  assert(inflight.speed_dps == 180 && manual_request.speed_dps == 720);
  ack(); // No A2 reply: the newest speed must still be sent immediately.
  assert(fake_sent.size() == 2 && inflight.speed_dps == 720);
  assert(fake_sent.back().data[4] == 0x40 && fake_sent.back().data[5] == 0x19 &&
         fake_sent.back().data[6] == 1);
  ack();
  command("m0");
  service_can();
  assert(inflight.speed_dps == 0);
  ack();
  assert(commanded_speed_dps == 0 && fake_sent.size() == 3);
}

static void test_failed_increment_does_not_block_later_speed_or_stop() {
  reset();
  for (const char *speed : {"m0", "m180", "m720"}) {
    command(speed);
    service_can();
    ack(true);
  }
  command("n 180 180");
  service_can();
  assert(inflight.data[0] == 0xA8 && fake_sent.back().ss);
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  assert(!tx_active);
  service_can();
  assert(can_ready && inflight.data[0] == MOTOR_STOP);
  ack(true);
  command("m360");
  service_can();
  assert(inflight.data[0] == 0xA2 && inflight.speed_dps == 360);
  fake_rx.push_back(reply(0xA8)); // A late old RX must not reset the new speed.
  ack(true);
  assert(commanded_speed_dps == 360);
  command("s");
  for (unsigned step = 1; step <= 13; ++step) {
    fake_now_ms = step * 100;
    service_can();
    assert(tx_active);
    if (step <= 12) {
      assert(inflight.data[0] == 0xA2 && inflight.speed_dps == 360 - int(step * 30));
    } else assert(inflight.data[0] == 0x81);
    ack(true);
  }
  assert(!stop_pending && !motor_motion_requested);
}

static void test_latest_speed_cancels_unsent_increment_and_stop_has_priority() {
  reset();
  command("n 180 180 42 0 0");
  command("m360");
  service_can();
  assert(fake_sent.size() == 1 && inflight.data[0] == 0xA2);
  assert(Serial.log.find("TX_FAIL,42") != std::string::npos);
  command("m720");
  command("s");
  ack();
  assert(inflight.data[0] == 0x81 && !manual_pending);
  ack(true);
  fake_now_ms += 200;
  service_can();
  assert(fake_sent.size() == 2 && !stop_pending);
}

static void test_supersession_output_failure_cannot_restore_disconnected_motion() {
  reset();
  controller_connected = true;
  connection_epoch = 1;
  command("n 180 180 42 0 0");
  assert(manual_pending && !motor_motion_requested);
  wifi_output_begin = 0;
  wifi_output_end = sizeof(wifi_output_queue);
  command("m360");
  assert(!controller_connected && connection_epoch != 1);
  assert(!manual_pending && !target_pending && !motor_motion_requested);
  service_can();
  assert(fake_sent.empty());
}

static void test_speed_tx_failure_recovers_and_accepts_a_fresh_command() {
  reset();
  command("m180");
  service_can();
  command("m720");
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  assert(can_restart_pending && !can_ready && !manual_pending && stop_pending);
  service_can();
  assert(can_ready && inflight.data[0] == MOTOR_STOP);
  ack(true);
  command("m360");
  service_can();
  assert(inflight.data[0] == SPEED_CONTROL && inflight.speed_dps == 360);
  ack(true);
  assert(commanded_speed_dps == 360);
  assert(fake_sent.size() == 3); // Failed 180, stop, fresh 360; pending 720 discarded.
}

static void test_queue_failure_and_driver_api_failures_remain_retryable() {
  reset();
  command("m180");
  service_can();
  ack(true);
  fake_transmit_result = ESP_FAIL;
  command("m360");
  service_can();
  assert(!can_ready && can_restart_pending && stop_pending);
  fake_transmit_result = ESP_OK;
  fake_status_result = ESP_FAIL;
  service_can();
  assert(!can_ready && fake_stop_count == 0);
  fake_now_ms = 100;
  fake_status_result = ESP_OK;
  fake_stop_result = ESP_FAIL;
  service_can();
  assert(!can_ready && fake_can_state == TWAI_STATE_RUNNING);
  fake_now_ms = 200;
  fake_stop_result = ESP_OK;
  fake_start_result = ESP_FAIL;
  service_can();
  assert(!can_ready && fake_can_state == TWAI_STATE_STOPPED);
  const unsigned stops = fake_stop_count;
  fake_now_ms = 300;
  fake_start_result = ESP_OK;
  service_can();
  assert(can_ready && fake_stop_count == stops && inflight.data[0] == MOTOR_STOP);
  ack(true);
  command("m-90");
  service_can();
  ack(true);
  assert(commanded_speed_dps == -90 && fake_sent.size() == 3);
}

static void test_bus_off_recovers_asynchronously_and_keeps_fault_stop() {
  reset();
  command("m180");
  service_can();
  ack(true);
  command("s");
  assert(soft_stop_active);
  fake_can_state = TWAI_STATE_BUS_OFF;
  fake_alerts = TWAI_ALERT_BUS_OFF | TWAI_ALERT_TX_SUCCESS;
  service_can();
  assert(!can_ready && can_restart_pending && stop_pending && !soft_stop_active);
  service_can();
  assert(fake_can_state == TWAI_STATE_RECOVERING && fake_recovery_count == 1);
  fake_now_ms = 10;
  service_can();
  fake_now_ms = 20;
  service_can();
  assert(!can_ready && fake_recovery_count == 1 && fake_sent.size() == 1);
  fake_now_ms = 30;
  fake_can_state = TWAI_STATE_STOPPED; // Hardware's recovery-complete transition.
  service_can();
  assert(can_ready && inflight.data[0] == MOTOR_STOP);
  ack(true);
  command("m0");
  service_can();
  ack(true);
  assert(commanded_speed_dps == 0 && !stop_pending && fake_sent.size() == 3);
}

static void test_persistent_stop_failure_keeps_retry_backoff() {
  reset();
  command("m180");
  service_can();
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  service_can();
  assert(inflight.data[0] == MOTOR_STOP && fake_sent.size() == 2);
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  service_can();
  const unsigned restarts = fake_stop_count;
  for (unsigned i = 0; i < 100; ++i) service_can();
  assert(fake_sent.size() == 2 && fake_stop_count == restarts);
  fake_now_ms = STOP_RETRY_MS - 1;
  service_can();
  assert(fake_sent.size() == 2);
  fake_now_ms = STOP_RETRY_MS;
  service_can();
  assert(fake_sent.size() == 3 && inflight.data[0] == MOTOR_STOP);
  fake_alerts = TWAI_ALERT_TX_FAILED;
  service_can();
  service_can();
  assert(fake_sent.size() == 3 && next_stop_retry_at == 2 * STOP_RETRY_MS);
}

static void usb_command(const char *text) {
  for (const char *p = text; *p; ++p) Serial.input.push_back(*p);
  Serial.input.push_back('\n');
  service_usb();
}

static void test_usb_test_lease_expires_but_plain_m_stays_continuous() {
  reset();
  usb_command("k");
  usb_command("m30");
  service_can();
  ack(true);
  fake_now_ms = USB_MOTION_LEASE_MS - 1;
  service_usb_lease();
  assert(!stop_pending);
  ++fake_now_ms;
  service_usb_lease();
  service_can();
  assert(!usb_motion_lease_active && inflight.data[0] == MOTOR_STOP);
  ack(true);
  reset();
  usb_command("m30");
  service_can();
  ack(true);
  fake_now_ms = 10000;
  service_usb_lease();
  assert(!stop_pending && commanded_speed_dps == 30);
}

static void test_expired_usb_lease_discards_unsent_speed() {
  reset();
  usb_command("k");
  usb_command("m30");
  fake_now_ms = USB_MOTION_LEASE_MS;
  service_usb_lease();
  service_can();
  assert(!manual_pending && fake_sent.size() == 1 && inflight.data[0] == MOTOR_STOP);
}

static void test_usb_lease_refuses_a_connected_wifi_controller() {
  reset();
  controller_connected = true;
  usb_command("k");
  assert(!usb_motion_lease_active);
  assert(Serial.log.find("BUSY: Wi-Fi controller connected") != std::string::npos);
  controller_connected = false;
  usb_command("k");
  command("s");
  service_can();
  ack(true);
  assert(usb_motion_lease_active); // Retain ownership between test stages.
  fake_now_ms = USB_MOTION_LEASE_MS;
  service_usb_lease();
  assert(!usb_motion_lease_active && !stop_pending);
}

static WiFiClient connect_client() {
  auto client = WiFiClient::create();
  motor_server.incoming.push_back(client);
  service_wifi();
  assert(controller_connected && client.connected());
  return client;
}

static void usb_bytes(const std::string &text) {
  Serial.input.insert(Serial.input.end(), text.begin(), text.end());
}

static void test_increment_output_failure_cannot_restore_old_epoch() {
  for (bool moving : {false, true}) {
    reset();
    connect_client();
    if (moving) {
      command("m30"); service_can(); ack(true);
    }
    wifi_output_end = sizeof(wifi_output_queue);
    const uint64_t old_epoch = connection_epoch;
    command("n 180 180 42 0 0");
    assert(!controller_connected && connection_epoch != old_epoch);
    assert(!manual_pending && !target_pending);
    service_can();
    if (moving) {
      assert(inflight.data[0] == MOTOR_STOP);
      ack(); // A real stop TX_SUCCESS needs no 81 RX.
    }
    assert(!stop_pending && !tx_active);
    for (const auto &frame : fake_sent) assert(frame.data[0] != INCREMENT_ANGLE_SPEED);
    command("n 1 30"); service_can();
    assert(inflight.data[0] == INCREMENT_ANGLE_SPEED);
  }
}

static void test_tcp_stop_barrier_is_bounded_and_keeps_new_input() {
  reset();
  auto client = connect_client();
  command("m30"); service_can(); ack(true);
  client.append(std::string(4096, '\r') + "m180\n");
  usb_bytes("s\n");
  loop();
  assert(wifi_input_barrier.remaining == 3584 + 5);
  assert(soft_stop_active);
  // These bytes arrive after the stop barrier and must remain usable.
  client.append("m90\n");
  fake_now_ms = 100;
  loop();
  assert(tx_active && inflight.data[0] == SPEED_CONTROL && inflight.speed_dps == 0);
  fake_alerts = TWAI_ALERT_TX_SUCCESS;
  loop();
  assert(stop_pending);
  fake_now_ms = 200;
  loop();
  assert(tx_active && inflight.data[0] == MOTOR_STOP);
  fake_alerts = TWAI_ALERT_TX_SUCCESS;
  loop();
  assert(!stop_pending && wifi_input_barrier.remaining > 0);
  for (unsigned i = 0; i < 4; ++i) {
    const auto reads = client.socket->reads;
    loop();
    assert(client.socket->reads - reads <= 512);
  }
  assert(tx_active && inflight.data[0] == SPEED_CONTROL && inflight.speed_dps == 90);
  assert(fake_sent.size() == 4);
}

static void test_usb_stop_barrier_crosses_loops_without_replaying_motion() {
  reset();
  usb_bytes("s\n" + std::string(1024, '\r') + "m180\n");
  loop();
  assert(tx_active && inflight.data[0] == MOTOR_STOP);
  assert(usb_input_barrier.remaining > 256);
  usb_bytes("m30\n");
  fake_alerts = TWAI_ALERT_TX_SUCCESS;
  loop();
  assert(!stop_pending && !tx_active && usb_input_barrier.remaining > 0);
  for (unsigned i = 0; i < 5; ++i) {
    const auto before = Serial.input.size();
    loop();
    assert(before - Serial.input.size() <= 256);
  }
  assert(tx_active && inflight.speed_dps == 30 && fake_sent.size() == 2);
}

static void test_stop_barrier_clears_both_partial_parsers() {
  reset();
  auto client = connect_client();
  client.append("m1"); service_wifi();
  usb_bytes("n 1"); service_usb();
  assert(command_length == 2 && usb_length == 3);
  command("s"); service_can(); ack();
  assert(command_length == 0 && usb_length == 0);
  client.append("80\nm30\n");
  usb_bytes(" 30\n");
  loop();
  assert(fake_sent.size() == 2 && inflight.speed_dps == 30);
  ack(true);
  usb_command("n 1 30"); service_can();
  assert(inflight.data[0] == INCREMENT_ANGLE_SPEED);
}

static void test_cancellation_recovery_and_expiry_discard_arrived_motion() {
  for (unsigned reason = 0; reason < 3; ++reason) {
    reset();
    WiFiClient client;
    if (reason == 2) usb_command("k");
    else client = connect_client();
    usb_command("m30"); service_can(); ack(true);
    command("m720");
    usb_bytes(std::string(1024, '\r') + "m180\n");
    if (client) client.append(std::string(1024, '\r') + "n 180 30\n");
    if (reason == 0) request_can_recovery();
    else if (reason == 1) disconnect_motor_client();
    else { fake_now_ms = USB_MOTION_LEASE_MS; service_usb_lease(); }
    assert(!manual_pending && !target_pending);
    service_can();
    assert(tx_active && inflight.data[0] == MOTOR_STOP);
    ack();
    for (unsigned i = 0; i < 8; ++i) loop();
    assert(fake_sent.size() == 2 && !tx_active && !stop_pending);
    if (reason == 2) usb_command("k");
    usb_command("m60"); service_can();
    assert(inflight.speed_dps == 60);
  }
}

static void test_sticky_test_mode_requires_a_fresh_k_after_expiry() {
  reset();
  usb_command("k");
  fake_now_ms = USB_MOTION_LEASE_MS;
  // Expiry must be checked before this line can refresh its timestamp.
  usb_command("m30");
  assert(required_test_mode && !usb_motion_lease_active && !manual_pending);
  usb_command("n 1 30");
  usb_command("t 1 30 1 0 0");
  assert(!manual_pending && !target_pending && !tx_active);
  usb_command("p"); service_can(); ack(true);
  usb_command("r"); service_can(); ack(true);
  assert(!usb_motion_lease_active);
  usb_command("m30");
  assert(!manual_pending);
  usb_command("k"); usb_command("m30"); service_can(); ack(true);
  assert(required_test_mode && usb_motion_lease_active && commanded_speed_dps == 30);
}

static void test_test_mode_holds_wifi_exclusion_until_safe_k_zero() {
  reset();
  usb_command("k"); usb_command("m30"); service_can(); ack(true);
  fake_now_ms = USB_MOTION_LEASE_MS;
  service_usb_lease(); service_can(); ack();
  assert(required_test_mode && !usb_motion_lease_active && !stop_pending);
  auto foreign = WiFiClient::create();
  motor_server.incoming.push_back(foreign); service_wifi();
  assert(!foreign.connected() && foreign.socket->output == "BUSY\r\n");
  assert(!controller_connected);
  usb_command("k");
  usb_command("k 0");
  assert(!required_test_mode && !usb_motion_lease_active);
  assert(Serial.log.find("USB motion lease disabled") != std::string::npos);
  usb_command("m30"); service_can(); ack(true);
  fake_now_ms += 10000; service_usb_lease();
  assert(commanded_speed_dps == 30 && !stop_pending);
  connect_client();
}

static void test_k_zero_refuses_queued_inflight_running_or_stopping_motion() {
  for (unsigned state = 0; state < 5; ++state) {
    reset(); usb_command("k");
    if (state == 0) command("n 1 30");
    if (state == 1) { command("m30"); service_can(); }
    if (state == 2) { command("m30"); service_can(); ack(true); }
    if (state == 3) command("s");
    if (state == 4) command("t 1 30 1 0 0");
    usb_command("k 0");
    assert(required_test_mode && usb_motion_lease_active);
    assert(Serial.log.find("USB test mode exit rejected") != std::string::npos);
  }
}

static void test_stop_state_uses_only_its_own_tx_success_not_late_81_rx() {
  reset();
  command("s"); service_can();
  fake_rx.push_back(reply(MOTOR_STOP)); service_can();
  assert(stop_pending && tx_active);
  fake_alerts = TWAI_ALERT_TX_FAILED | TWAI_ALERT_TX_SUCCESS;
  service_can();
  assert(stop_pending && can_restart_pending);
  fake_rx.push_back(reply(MOTOR_STOP)); service_can();
  assert(stop_pending && !tx_active); // Failed stop retains the 500 ms backoff.
  fake_now_ms = STOP_RETRY_MS;
  service_can();
  assert(tx_active && inflight.data[0] == MOTOR_STOP);
  ack();
  assert(!stop_pending && !motor_motion_requested && !awaiting_reply(MOTOR_STOP));
  command("m90"); service_can(); ack(true);
  fake_rx.push_back(reply(MOTOR_STOP)); service_can();
  assert(commanded_speed_dps == 90 && motor_motion_requested);
  command("s");
  fake_rx.push_back(reply(MOTOR_STOP)); service_can();
  assert(stop_pending && soft_stop_active && commanded_speed_dps == 90);
  command("s"); service_can();
  fake_rx.push_back(reply(MOTOR_STOP)); service_can();
  assert(stop_pending && tx_active && commanded_speed_dps == 90);
  ack();
  assert(!stop_pending && commanded_speed_dps == 0);
  fake_now_ms += CAN_REPLY_TIMEOUT_MS;
  service_can();
  assert(Serial.log.find("Stop command was not acknowledged") != std::string::npos);
  assert(!awaiting_reply(MOTOR_STOP));
}

static void test_wifi_k_keeps_its_existing_non_usb_semantics() {
  reset();
  auto client = connect_client();
  client.append("k\nm30\n"); service_wifi(); service_can(); ack(true);
  assert(!required_test_mode && !usb_motion_lease_active && commanded_speed_dps == 30);
}

static void test_only_relative_motion_is_single_shot() {
  for (const char *text : {"r", "p", "m30", "s", "t 1 30 1 0 0", "n 1 30"}) {
    reset();
    command(text); service_can();
    assert(tx_active && fake_sent.size() == 1);
    assert(fake_sent.back().ss == (inflight.data[0] == INCREMENT_ANGLE_SPEED));
    fake_now_ms = CAN_ACK_TIMEOUT_MS - 1;
    service_can();
    assert(tx_active && fake_stop_count == 0);
    ++fake_now_ms; service_can();
    assert(!tx_active && can_restart_pending && !can_ready);
    assert(fake_can_state == TWAI_STATE_STOPPED && fake_stop_count == 1);
    service_can();
    assert(can_ready && fake_stop_count == 1);
    assert(Serial.log.find("LAT,") == std::string::npos);
    assert(Serial.log.find("link ACK not yet verified") != std::string::npos);
  }
}

static void test_stop_backoff_allows_reads_but_not_motion() {
  reset();
  command("s"); service_can();
  fake_alerts = TWAI_ALERT_TX_FAILED; service_can(); service_can();
  assert(stop_pending && !tx_active);
  command("r"); service_can();
  assert(tx_active && inflight.data[0] == READ_STATE_1);
  ack(true);
  command("p"); service_can();
  assert(tx_active && inflight.data[0] == READ_MULTI_TURN_ANGLE);
  ack(true);
  command("m30"); command("n 1 30");
  assert(!manual_pending && stop_pending);
  fake_now_ms = STOP_RETRY_MS;
  command("r"); service_can();
  assert(inflight.data[0] == MOTOR_STOP); // A due stop preempts the queued read.
  ack();
  assert(!stop_pending && inflight.data[0] == READ_STATE_1);
  ack(true);
  command("m30"); service_can(); ack(true);
  assert(commanded_speed_dps == 30);
}

static void test_soft_stop_does_not_wait_for_speed_reply() {
  reset();
  command("m90"); service_can(); ack();
  command("s");
  command("p"); service_can();
  assert(inflight.data[0] == READ_MULTI_TURN_ANGLE); ack(true);
  for (unsigned step = 1; step <= 4; ++step) {
    fake_now_ms = step * 100;
    service_can();
    assert(tx_active);
    assert(inflight.data[0] == (step == 4 ? MOTOR_STOP : SPEED_CONTROL));
    ack(); // No A2 or 81 data reply: TX completion drives the ramp.
  }
  assert(!stop_pending && commanded_speed_dps == 0);
}

static void test_usb_keeps_sample_cr_and_idle_command_support() {
  reset();
  usb_bytes("r\r"); service_usb(); service_can();
  assert(tx_active && inflight.data[0] == READ_STATE_1);
  ack(true);
  usb_bytes("p"); service_usb();
  fake_now_ms = 99; service_usb(); service_can();
  assert(!tx_active);
  fake_now_ms = 100; service_usb(); service_can();
  assert(tx_active && inflight.data[0] == READ_MULTI_TURN_ANGLE);
  ack(true);
  usb_bytes("m30\r\n"); service_usb(); service_can(); ack(true);
  assert(fake_sent.size() == 3 && commanded_speed_dps == 30);
  command("s"); fake_now_ms = 200; service_can(); ack();
  assert(inflight.data[0] == SPEED_CONTROL && commanded_speed_dps == 0 && stop_pending);
  fake_now_ms = 300; service_can(); ack();
  assert(!stop_pending);
}

static void test_tcp_still_requires_a_complete_line() {
  reset();
  auto client = connect_client();
  client.append("m30"); service_wifi(); service_can();
  fake_now_ms = 200; service_wifi(); service_can();
  assert(fake_sent.empty());
  client.append("\n"); service_wifi(); service_can();
  assert(tx_active && inflight.data[0] == SPEED_CONTROL && inflight.speed_dps == 30);
}

static void test_usb_cancel_barrier_uses_cr_as_a_line_end() {
  reset();
  usb_bytes("s\rm180\r"); service_usb(); service_can(); ack();
  assert(!stop_pending && fake_sent.size() == 1);
  assert(!usb_input_barrier.remaining && !usb_input_barrier.partial);
  usb_bytes("r\r"); service_usb(); service_can();
  assert(tx_active && inflight.data[0] == READ_STATE_1);
}

static void test_usb_cancelled_partial_line_resynchronizes_after_idle() {
  for (bool lease_expiry : {false, true}) {
    reset();
    if (lease_expiry) usb_command("k");
    usb_bytes("m1"); service_usb();
    if (lease_expiry) {
      fake_now_ms = USB_MOTION_LEASE_MS;
      service_usb_lease();
    } else command("s");
    service_can();
    if (tx_active) ack(); // A partial, unsent motion needs no lease-expiry stop.
    else assert(lease_expiry);
    const size_t sent_before_read = fake_sent.size();
    assert(usb_input_barrier.partial && !usb_length);
    fake_now_ms += 100; service_usb();
    assert(!usb_input_barrier.partial && fake_sent.size() == sent_before_read);
    usb_bytes("p"); service_usb();
    fake_now_ms += 100; service_usb(); service_can();
    assert(tx_active && inflight.data[0] == READ_MULTI_TURN_ANGLE);
    ack(true);
    if (lease_expiry) {
      usb_command("m30"); service_can();
      assert(required_test_mode && !usb_motion_lease_active && !tx_active);
    }
  }
}

static void test_terminal_alert_arriving_during_rx_drain_wins_over_timeout() {
  reset();
  command("t 1 30 99 0 0"); service_can();
  fake_now_ms = CAN_ACK_TIMEOUT_MS;
  fake_alerts_during_receive = TWAI_ALERT_TX_SUCCESS;
  service_can();
  assert(can_ready && !can_restart_pending && fake_stop_count == 0);
  assert(Serial.log.find("LAT,99,") != std::string::npos);
  assert(Serial.log.find("TX_FAIL,99") == std::string::npos);
  const uint32_t faults[] = {TWAI_ALERT_TX_FAILED, TWAI_ALERT_BUS_OFF,
                            TWAI_ALERT_TX_FAILED | TWAI_ALERT_TX_SUCCESS};
  for (uint32_t fault : faults) {
    reset();
    command("t 1 30 99 0 0"); service_can();
    fake_now_ms = CAN_ACK_TIMEOUT_MS;
    fake_alerts_during_receive = fault;
    service_can();
    assert(!can_ready && can_restart_pending);
    assert(Serial.log.find("LAT,99,") == std::string::npos);
    assert(Serial.log.find("TX_FAIL,99") != std::string::npos);
  }
}

static void test_read_retry_can_complete_without_a_false_timeout() {
  reset();
  command("p"); service_can(); ack();
  fake_now_ms += CAN_REPLY_TIMEOUT_MS; service_can();
  assert(tx_active && inflight.data[0] == READ_MULTI_TURN_ANGLE && inflight.read_attempt == 1);
  assert(Serial.log.find("RX read retry: cmd=0x92 attempt=1") != std::string::npos);
  ack(true);
  assert(!awaiting_reply(READ_MULTI_TURN_ANGLE));
  assert(Serial.log.find("POS_CDEG,0") != std::string::npos);
  assert(Serial.log.find("RX timeout") == std::string::npos);
  fake_now_ms += CAN_REPLY_TIMEOUT_MS * 3; service_can();
  assert(fake_sent.size() == 2);
}

static void test_read_retry_never_replaces_motion_or_crosses_epoch() {
  for (bool new_epoch : {false, true}) {
    reset();
    command("p"); service_can(); ack();
    if (new_epoch) ++connection_epoch;
    else command("n 1 30 7 0 0");
    fake_now_ms += CAN_REPLY_TIMEOUT_MS; service_can();
    if (new_epoch) assert(fake_sent.size() == 1 && !tx_active && !manual_pending);
    else assert(fake_sent.size() == 2 && inflight.data[0] == INCREMENT_ANGLE_SPEED && inflight.sequence == 7);
    assert(Serial.log.find("RX read retry:") == std::string::npos);
  }
}

static void test_missing_motion_reply_never_replays_motion() {
  for (const char *text : {"m30", "n 1 30"}) {
    reset(); command(text); service_can(); ack();
    fake_now_ms += CAN_REPLY_TIMEOUT_MS; service_can();
    assert(fake_sent.size() == 1 && !tx_active && !manual_pending);
    assert(Serial.log.find("RX read retry:") == std::string::npos);
  }
}

static void test_retry_output_failure_cannot_restore_cancelled_read() {
  reset(); connect_client();
  command("p"); service_can(); ack();
  const uint64_t old_epoch = connection_epoch;
  wifi_output_end = sizeof(wifi_output_queue);
  fake_now_ms += CAN_REPLY_TIMEOUT_MS; service_can();
  assert(connection_epoch != old_epoch && !controller_connected);
  assert(!manual_pending && !target_pending && !tx_active);
  assert(fake_sent.size() == 1 && !awaiting_reply(READ_MULTI_TURN_ANGLE));
}

int main() {
  test_protocol();
  test_latest_target_and_no_rx_wait();
  test_failures_are_not_ack();
  test_n_busy_no_retry_and_deadline();
  test_poll_fairness_under_target_flood();
  test_stop_and_disconnect_discard_targets();
  test_early_rx_and_reply_deadline();
  test_soft_stop();
  test_wrap_and_bus_off();
  test_client_epoch();
  test_read_inflight_keeps_soft_stop();
  test_latest_speed_replaces_pending_speed_without_waiting_for_rx();
  test_failed_increment_does_not_block_later_speed_or_stop();
  test_latest_speed_cancels_unsent_increment_and_stop_has_priority();
  test_supersession_output_failure_cannot_restore_disconnected_motion();
  test_speed_tx_failure_recovers_and_accepts_a_fresh_command();
  test_queue_failure_and_driver_api_failures_remain_retryable();
  test_bus_off_recovers_asynchronously_and_keeps_fault_stop();
  test_persistent_stop_failure_keeps_retry_backoff();
  test_usb_test_lease_expires_but_plain_m_stays_continuous();
  test_expired_usb_lease_discards_unsent_speed();
  test_usb_lease_refuses_a_connected_wifi_controller();
  test_increment_output_failure_cannot_restore_old_epoch();
  test_tcp_stop_barrier_is_bounded_and_keeps_new_input();
  test_usb_stop_barrier_crosses_loops_without_replaying_motion();
  test_stop_barrier_clears_both_partial_parsers();
  test_cancellation_recovery_and_expiry_discard_arrived_motion();
  test_sticky_test_mode_requires_a_fresh_k_after_expiry();
  test_test_mode_holds_wifi_exclusion_until_safe_k_zero();
  test_k_zero_refuses_queued_inflight_running_or_stopping_motion();
  test_stop_state_uses_only_its_own_tx_success_not_late_81_rx();
  test_wifi_k_keeps_its_existing_non_usb_semantics();
  test_only_relative_motion_is_single_shot();
  test_stop_backoff_allows_reads_but_not_motion();
  test_soft_stop_does_not_wait_for_speed_reply();
  test_usb_keeps_sample_cr_and_idle_command_support();
  test_tcp_still_requires_a_complete_line();
  test_usb_cancel_barrier_uses_cr_as_a_line_end();
  test_usb_cancelled_partial_line_resynchronizes_after_idle();
  test_terminal_alert_arriving_during_rx_drain_wins_over_timeout();
  test_read_retry_can_complete_without_a_false_timeout();
  test_read_retry_never_replaces_motion_or_crosses_epoch();
  test_missing_motion_reply_never_replays_motion();
  test_retry_output_failure_cannot_restore_cancelled_read();
  puts("PASS: 44 firmware v3 native scenarios (all TWAI calls timeout=0)");
}
