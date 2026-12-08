#include <cassert>
#include <iostream>
#include "../src/main.cpp"

void stopped() {
  assert(!running && levels[kStandby] == LOW);
  for (int i = 0; i < 8; ++i) assert(pwmValues[i] == 0);
}
void usb(const char* text, uint32_t now) {
  fakeNow = now;
  Serial.inject(text);
  loop();
}
void bt(const char* text, uint32_t now) {
  fakeNow = now;
  SerialBT.inject(text);
  loop();
}
void connectBt(uint32_t now) {
  fakeNow = now;
  SerialBT.connection(true);
  loop();
}
int main() {
  setup();
  stopped();
  assert(bluetoothReady && SerialBT.name == "PushRobot-ESP32");
  assert(SerialBT.pin == "271038");
  connectBt(0);
  assert(controlOwner == ControlPort::None);
  Serial.output.clear(); SerialBT.output.clear();
  bt("WHO\nCAPS\n", 1);
  assert(SerialBT.output.find("UNIFIED_ROBOT 1 mode=DRY_RUN") != std::string::npos);
  assert(SerialBT.output.find("CAPS MOTORS=ABCD PINS=FOUR_V2") != std::string::npos);
  assert(SerialBT.output.find("FIRMWARE VERSION=V3") != std::string::npos);
  assert(Serial.output.empty());
  bt("MECANUM 50 0 0 100\n", 2); stopped();
  bt("MODE CHASSIS\n", 3); stopped();
  assert(controlOwner == ControlPort::Bluetooth && !layoutConfigured);
  bt("MECANUM 50 0 0 100\n", 4); stopped();
  bt("LAYOUT CBAD 1 1 1 1\n", 5);
  assert(layoutConfigured && wheelLayout.channel[0] == 2);
  // Two partial lines cannot combine into a motion command.
  bt("MECANUM 50 ", 6);
  usb("0 0 5000\n", 7); stopped();
  bt("0 0 5000\n", 8);
  assert(running);
  const uint32_t start = startedAt;
  usb("MODE MOTOR_A_TEST\nPING\nSTATUS\n", 1000);
  assert(running && runtimeMode == RuntimeMode::Chassis);
  assert(Serial.output.find("ERROR control_owned_by_other_port") != std::string::npos);
  assert(lastContactAt == start && ownerContactAt == 3);
  // Even malformed traffic from the other port cannot interfere.
  usb("this is a deliberately overlong USB line that is longer than sixty three bytes...........\n", 1001);
  assert(running);
  // Other-port heartbeat cannot prevent owner loss. Queued motion is discarded.
  fakeNow = 1503;
  SerialBT.inject("PING\nWHEELS 50 50 50 50 100\n");
  loop(); stopped();
  assert(controlOwner == ControlPort::None && !layoutConfigured);
  assert(runtimeMode == RuntimeMode::DryRun && SerialBT.input.empty());
  assert(SerialBT.output.find("UNIFIED_BOOT 1 default=DRY_RUN outputs=STOPPED") != std::string::npos);
  bt("MECANUM 50 0 0 100\n", 1504); stopped();
  bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\n", 2600);
  bt("WHEELS 50 50 50 50 5000\n", 2601); assert(running);
  const uint32_t epoch = bluetoothEpoch;
  SerialBT.connection(true);  // rejected second client's open/close callbacks
  esp_spp_cb_param_t rejected;
  bluetoothEvent(ESP_SPP_CLOSE_EVT, &rejected);
  fakeNow = 2602; loop();
  assert(running && bluetoothEpoch == epoch);
  bt("PING\n", 3600); assert(running);
  bt("STATUS\n", 4600); assert(running);
  // STOP always works from the non-owner and notifies both connections.
  SerialBT.output.clear();
  usb("STOP\n", 4601); stopped();
  assert(SerialBT.output.find("STOPPED command") != std::string::npos);
  assert(controlOwner == ControlPort::Bluetooth);
  bt("PING\n", 5600);
  bt("WHEELS 20 20 20 20 100\n", 5602); assert(running);
  Serial.output.clear(); SerialBT.output.clear();
  fakeNow = 5702; loop(); stopped();
  assert(SerialBT.output.find("STOPPED timer") != std::string::npos);
  assert(Serial.output.empty());
  bt("PING\n", 6600);
  bt("WHEELS 20 20 20 20 5000\nMECANUM ", 6800); assert(running);
  // Rapid disconnect/reconnect is still detected by the generation counter.
  SerialBT.connection(false);
  SerialBT.connection(true);
  SerialBT.inject("50 0 0 5000\n");
  fakeNow = 6801; loop(); stopped();
  assert(!layoutConfigured && controlOwner == ControlPort::None);
  bt("MODE CHASSIS\n", 7900);
  bt("MECANUM 50 0 0 100\n", 7901); stopped();
  bt("LAYOUT CBAD 1 1 1 1\nWHEELS 50 50 50 50 5000\n", 7902); assert(running);
  bt("WHEELS 1 ", 7903);
  fakeNow = 9400; loop(); stopped();  // half line cannot delay timeout
  assert(!layoutConfigured && controlOwner == ControlPort::None);
  usb("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\n", 10500);
  usb("WHEELS 50 50 50 50 5000\n", 10501); assert(running);
  SerialBT.connection(false);
  fakeNow = 10502; loop();
  assert(running && controlOwner == ControlPort::Usb && layoutConfigured);
  usb("STOP\n", 10503); stopped();
  fakeNow = 12000; loop();
  assert(controlOwner == ControlPort::None);
  connectBt(13000);
  bt("MODE MOTOR_A_TEST\nJOG B 50 5000\n", 13001); assert(running);
  esp_spp_cb_param_t writeFailure;
  writeFailure.write.status = 1;
  writeFailure.write.handle = bluetoothHandle + 1;
  bluetoothEvent(ESP_SPP_WRITE_EVT, &writeFailure);
  fakeNow = 13001; loop();
  assert(running && disconnectRequests == 0);  // Failure belongs to a different client.
  writeFailure.write.handle = bluetoothHandle;
  bluetoothEvent(ESP_SPP_WRITE_EVT, &writeFailure);
  fakeNow = 13002; loop();
  assert(running && disconnectRequests == 0);  // A single failed write does not close SPP.
  writeFailure.write.status = ESP_SPP_SUCCESS;
  bluetoothEvent(ESP_SPP_WRITE_EVT, &writeFailure);
  writeFailure.write.status = 1;
  for (unsigned i = 1; i < kBluetoothWriteFailureLimit; ++i)
    bluetoothEvent(ESP_SPP_WRITE_EVT, &writeFailure);
  usb("LINK?\n", 13002);
  assert(running && disconnectRequests == 0);
  assert(Serial.output.find("LINK OWNER=BT") != std::string::npos);
  assert(Serial.output.find("WRITE_ERRORS=3 LAST_WRITE_ERROR=1 QUEUE_FAILURES=0") != std::string::npos);
  bluetoothEvent(ESP_SPP_WRITE_EVT, &writeFailure);
  fakeNow = 13002; loop(); stopped();
  assert(controlOwner == ControlPort::None && runtimeMode == RuntimeMode::DryRun);
  assert(disconnectRequests == 1 && disconnectHandle == bluetoothHandle);
  fakeNow = 13502; loop();
  assert(disconnectRequests == 1);  // Wait for the close callback, even after ownership is gone.
  // New session clears a blocked writer condition and requires MODE again.
  SerialBT.connection(false); connectBt(UINT32_MAX-49);
  bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\n", UINT32_MAX-49);
  hasStopped = false;
  bt("WHEELS 50 50 50 50 5000\n", UINT32_MAX-48); assert(running);
  fakeNow = 1449; loop(); assert(running);
  fakeNow = 1450; loop(); stopped();
  assert(controlOwner == ControlPort::None && !layoutConfigured);
  bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\n", 2500);
  for (uint32_t now = 2501; now <= 4301; now += 200) {
    bt("MECANUM_HOLD 50 0 0\n", now);
    assert(running && holdMotion && controlOwner == ControlPort::Bluetooth);
  }
  usb("MECANUM_HOLD -50 0 0\n", 4302);
  assert(startedAt == 4301);
  usb("STOP HOLD\n", 4302);
  assert(running && holdMotion);  // 正常松键仅由控制端发送；普通 STOP 仍可跨端口。
  bt("STOP\nMECANUM_MANUAL 60 0 0\n", 4302);
  assert(running && manualMotion && controlOwner == ControlPort::Bluetooth);
  usb("MECANUM_MANUAL -60 0 0\n", 4302);
  assert(holdAxes[0] == 60);
  SerialBT.connection(false);
  fakeNow = 4303; loop(); stopped();
  assert(!holdMotion && !manualMotion && controlOwner == ControlPort::None);
  connectBt(5000);
  bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\nMECANUM_STREAM 68 4 4 150\n", 5001);
  assert(running && streamMotion && controlOwner == ControlPort::Bluetooth);
  usb("STOP\n", 5002); stopped();
  bt("MECANUM_STREAM 68 4 4 150\n", 5003); stopped();
  assert(SerialBT.output.find("ERROR stream unavailable;") != std::string::npos);
  bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\nMECANUM_STREAM 68 4 4 150\n", 5004);
  assert(running && streamMotion);
  SerialBT.output.clear();
  bt("MECANUM_STREAM 68 4 4 150\n", 5154); stopped();
  assert(SerialBT.output.find("STOPPED stream_timeout") != std::string::npos);
  assert(SerialBT.output.find("ENC ") == std::string::npos);  // Avoid bursts after stream timeout.
  assert(SerialBT.output.find("ERROR stream watchdog locked;") != std::string::npos);
  SerialBT.connection(false);
  fakeNow = 5155; loop(); stopped();
  assert(!streamMotion && controlOwner == ControlPort::None);
  std::cout << "PASS: Bluetooth/USB protocol routing, independent parsers, control ownership, "
               "other-port STOP, heartbeat isolation, timeout/wrap, stale RX disposal, "
               "rapid reconnect, fresh layout gate, TX failure and USB unaffected by BT disconnect\n";

  // ---- 回归：CAPS 必须拆成小段，不能一次推 456 字节 ----
  // 实测蓝牙侧整包 CAPS 要 0.867 s 才收全（WHO 只要 0.008 s），中途丢包时库会
  // 静默丢弃已排队字节，表现为「CAPS 前半段到了、后半段没了」→ 握手卡住。
  {
    const size_t before = SerialBT.output.size();
    connectBt(20000);
    SerialBT.output.clear();
    bt("CAPS\n", 20001);
    const std::string caps = SerialBT.output;
    assert(caps.find("CAPS MOTORS=ABCD PINS=FOUR_V2") != std::string::npos);
    assert(caps.find("CHASSIS_PWM_STREAM MAX_DUTY=") != std::string::npos);
    assert(caps.find("CHASSIS_CAPS API=MECANUM_V2") != std::string::npos);
    assert(caps.find("LINK_CAPS USB=1 BT=SPP") != std::string::npos);
    // 12 行必须一行不少（拆包对主机按行解析必须完全透明）。
    size_t lines = 0;
    for (char c : caps) lines += (c == '\n');
    assert(lines == 12);
    (void)before;
    std::cout << "PASS: CAPS is split into small writes and keeps all 12 lines\n";
  }

  // ---- 回归：主机 STOP 触发的停车回包不能带 4 条 ENC ----
  // 任务模式每帧 HOLD 都会发 STOP；每次追加四条 ENC 等于把回包量翻五倍，
  // 正是把蓝牙发送队列顶满、进而断链的直接原因。
  {
    connectBt(21000);
    bt("MODE CHASSIS\nLAYOUT CBAD 1 1 1 1\nMECANUM_STREAM 68 4 4 150\n", 21001);
    assert(running && streamMotion);
    SerialBT.output.clear();
    bt("STOP\n", 21002);
    stopped();
    assert(SerialBT.output.find("STOPPED command") != std::string::npos);
    assert(SerialBT.output.find("ENC ") == std::string::npos);
    std::cout << "PASS: STOP over Bluetooth replies STOPPED without four ENC lines\n";
  }

  // ---- 回归：ENC 属于可丢包，队列满不得把整条会话判死 ----
  // 队列满只是瞬时拥塞；非关键包丢掉即可，链路不能因此断开。
  {
    const unsigned dropsBefore = bluetoothTxStats.queueFailures;
    for (unsigned i = 0; i < kBluetoothDropFailureLimit * 4; ++i)
      bluetoothRecordDrop(false);
    assert(bluetoothTxStats.queueFailures == dropsBefore + kBluetoothDropFailureLimit * 4);
    assert(!bluetoothState().txFailed);
    // 关键包连续丢到上限才判会话失效。
    for (unsigned i = 0; i < kBluetoothDropFailureLimit; ++i)
      bluetoothRecordDrop(true);
    assert(bluetoothState().txFailed);
    std::cout << "PASS: non-critical drops never fail the session; critical drops need "
              << kBluetoothDropFailureLimit << " in a row\n";
  }

  // ---- 回归：单次写失败不得断链，连续失败到上限才断 ----
  {
    SerialBT.connection(false);
    connectBt(22000);
    esp_spp_cb_param_t failure;
    failure.write.status = 1;
    failure.write.handle = bluetoothHandle;
    for (unsigned i = 1; i < kBluetoothWriteFailureLimit; ++i) {
      bluetoothEvent(ESP_SPP_WRITE_EVT, &failure);
      assert(!bluetoothState().txFailed);   // 未到上限：链路必须还活着
    }
    failure.write.status = ESP_SPP_SUCCESS;
    bluetoothEvent(ESP_SPP_WRITE_EVT, &failure);   // 一次成功就清零连续计数
    for (unsigned i = 1; i < kBluetoothWriteFailureLimit; ++i) {
      failure.write.status = 1;
      bluetoothEvent(ESP_SPP_WRITE_EVT, &failure);
      assert(!bluetoothState().txFailed);
    }
    failure.write.status = 1;
    bluetoothEvent(ESP_SPP_WRITE_EVT, &failure);
    assert(bluetoothState().txFailed);              // 连续到上限才判失效
    std::cout << "PASS: a single BT write failure never drops the link\n";
  }

  std::cout << "ALL BLUETOOTH CHECKS PASSED\n";
  return 0;
}
