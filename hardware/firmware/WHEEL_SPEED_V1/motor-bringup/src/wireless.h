#pragma once
#include <BluetoothSerial.h>

// 命令解析与 GPIO 操作只在 Arduino loop 任务执行，蓝牙回调只记录连接状态。
// 控制权与应答端口不同：controlOwner 决定谁能控制，replyPort 决定本次答复发给谁。
// epoch 标记连接代次；重连后丢弃旧连接的发送包，不能重放旧会话消息。
enum class ControlPort { None, Usb, Bluetooth };
ControlPort replyPort = ControlPort::Usb;
ControlPort controlOwner = ControlPort::None;
BluetoothSerial SerialBT;
constexpr const char* kBluetoothName = "PushRobot-ESP32";
constexpr const char* kBluetoothPin = "271038";
portMUX_TYPE bluetoothMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t bluetoothEpoch = 0;
volatile uint32_t bluetoothHandle = 0;
volatile bool bluetoothConnected = false;
volatile bool bluetoothTxFailed = false;
bool bluetoothReady = false;
// 连续写失败多少次才判这条 SPP 会话失效。单次失败必须容忍：蓝牙侧一次瞬时拥塞
// 就断开，等于把「主机发得快一点」直接升级成「链路断了」，之后主机要花 10–60 s
// 重连（2026-12-01 10:12 那局最长一次停机 61 s）。
constexpr unsigned kBluetoothWriteFailureLimit = 3;
// 连续丢包（发送队列满）多少次才判会话失效。丢包是瞬时拥塞，判据必须比写失败
// 宽容得多——队列满时正确的反应是丢掉这一条，而不是把整条链路掐掉。
constexpr unsigned kBluetoothDropFailureLimit = 8;
struct BluetoothTxStats {
  uint32_t writeErrors;
  uint32_t queueFailures;
  unsigned consecutiveWriteErrors;
  unsigned consecutiveDrops;
  int lastWriteError;
} bluetoothTxStats{};

struct BluetoothState { uint32_t epoch; uint32_t handle; bool connected; bool txFailed; };
BluetoothState bluetoothState() {
  portENTER_CRITICAL(&bluetoothMux);
  BluetoothState state{bluetoothEpoch, bluetoothHandle, bluetoothConnected, bluetoothTxFailed};
  portEXIT_CRITICAL(&bluetoothMux);
  return state;
}

// 记录一次写结果。success 为 false 时累计连续失败，达到上限才置 txFailed。
// `handle` 必须属于当前会话，别的客户端的失败不计入。
bool bluetoothRecordWrite(bool success, int errorCode, uint32_t handle) {
  bool failed = false;
  portENTER_CRITICAL(&bluetoothMux);
  if (!bluetoothConnected || handle != bluetoothHandle) {
    portEXIT_CRITICAL(&bluetoothMux);
    return false;
  }
  if (success) {
    bluetoothTxStats.consecutiveWriteErrors = 0;
    bluetoothTxStats.consecutiveDrops = 0;
  } else {
    ++bluetoothTxStats.writeErrors;
    bluetoothTxStats.lastWriteError = errorCode;
    if (++bluetoothTxStats.consecutiveWriteErrors >= kBluetoothWriteFailureLimit) {
      bluetoothTxFailed = true;
      failed = true;
    }
  }
  portEXIT_CRITICAL(&bluetoothMux);
  return failed;
}

// 记录一次「队列满、这条包被丢掉」。非关键包（ENC/TLM）只是计数，不参与判死；
// 关键包（STOPPED/STREAM_OK/PONG）连续丢到上限才判会话失效。
void bluetoothRecordDrop(bool critical) {
  portENTER_CRITICAL(&bluetoothMux);
  ++bluetoothTxStats.queueFailures;
  if (critical && ++bluetoothTxStats.consecutiveDrops >= kBluetoothDropFailureLimit) {
    bluetoothTxFailed = true;
  }
  portEXIT_CRITICAL(&bluetoothMux);
}

void bluetoothEvent(esp_spp_cb_event_t event, esp_spp_cb_param_t* param) {
  if (event == ESP_SPP_WRITE_EVT) {
    bluetoothRecordWrite(param->write.status == ESP_SPP_SUCCESS, param->write.status,
                         param->write.handle);
    return;
  }
  // A rejected second client must not revoke the actual controlling client.
  const bool open = event == ESP_SPP_SRV_OPEN_EVT && param->srv_open.status == ESP_SPP_SUCCESS;
  const bool close = event == ESP_SPP_CLOSE_EVT && !SerialBT.hasClient();
  if (!open && !close) return;
  portENTER_CRITICAL(&bluetoothMux);
  if (open && bluetoothConnected) { portEXIT_CRITICAL(&bluetoothMux); return; }
  ++bluetoothEpoch;
  bluetoothHandle = open ? param->srv_open.handle : 0;
  bluetoothConnected = open;
  bluetoothTxFailed = false;
  bluetoothTxStats.consecutiveWriteErrors = 0;
  portEXIT_CRITICAL(&bluetoothMux);
}

#ifdef ARDUINO_ARCH_ESP32
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
struct BluetoothPacket { uint32_t epoch; char text[384]; bool critical; };
QueueHandle_t bluetoothTxQueue = nullptr;

void failBluetoothQueue(uint32_t epoch, bool critical) {
  portENTER_CRITICAL(&bluetoothMux);
  if (epoch == bluetoothEpoch) {
    ++bluetoothTxStats.queueFailures;
    // 队列满只丢这一条：非关键包（ENC/TLM）永不参与判死，关键包连续丢到上限才判。
    if (critical && ++bluetoothTxStats.consecutiveDrops >= kBluetoothDropFailureLimit) {
      bluetoothTxFailed = true;
    }
  }
  portEXIT_CRITICAL(&bluetoothMux);
}

void bluetoothWriter(void*) {
  BluetoothPacket packet;
  for (;;) {
    if (xQueueReceive(bluetoothTxQueue, &packet, portMAX_DELAY) != pdTRUE) continue;
    const BluetoothState state = bluetoothState();
    if (!state.connected || state.txFailed || packet.epoch != state.epoch) continue;
    // BluetoothSerial::write can block on its internal queue. Keep it off the
    // motor loop so a stalled receiver cannot delay the motor stop deadline.
    if (SerialBT.write(reinterpret_cast<const uint8_t*>(packet.text), strlen(packet.text)) == 0) {
      failBluetoothQueue(packet.epoch, packet.critical);
    }
  }
}
#endif

// `critical` 为 false 的包（ENC 计数、TLM 遥测）在拥塞时可以整条丢弃：它们只是
// 观测数据，丢掉不影响安全和指令语义。真正不能丢的是 STOPPED / STREAM_OK /
// PONG / FAULT 这些主机要等回执的包。
void bluetoothSend(const char* text, bool critical = true) {
  const BluetoothState state = bluetoothState();
  if (!state.connected || state.txFailed) return;
#ifdef ARDUINO_ARCH_ESP32
  BluetoothPacket packet{};
  packet.epoch = state.epoch;
  packet.critical = critical;
  snprintf(packet.text, sizeof(packet.text), "%s", text);
  if (xQueueSend(bluetoothTxQueue, &packet, 0) != pdTRUE) {
    failBluetoothQueue(state.epoch, critical);
  }
#else
  SerialBT.printf("%s", text);
#endif
}

struct CommandReply {
  void println(const char* text) {
    printf("%s\r\n", text);
  }
  // `critical=false` 用于 ENC/TLM 这类纯观测回包：蓝牙拥塞时允许整条丢弃。
  void println(const char* text, bool critical) {
    if (replyPort == ControlPort::Usb) { Serial.printf("%s\r\n", text); return; }
    if (replyPort != ControlPort::Bluetooth) return;
    char line[384];
    snprintf(line, sizeof(line), "%s\r\n", text);
    bluetoothSend(line, critical);
  }
  template<typename... Args> void printf(const char* format, Args... args) {
    if (replyPort == ControlPort::Usb) { Serial.printf(format, args...); return; }
    if (replyPort != ControlPort::Bluetooth) return;
    char text[384];
    snprintf(text, sizeof(text), format, args...);
    bluetoothSend(text);
  }
  // 纯观测回包（ENC/TLM）：蓝牙拥塞时整条丢弃即可，不能因此判链路失效。
  template<typename... Args> void printfDrop(const char* format, Args... args) {
    if (replyPort == ControlPort::Usb) { Serial.printf(format, args...); return; }
    if (replyPort != ControlPort::Bluetooth) return;
    char text[384];
    snprintf(text, sizeof(text), format, args...);
    bluetoothSend(text, false);
  }
} reply;

void beginBluetooth() {
#ifdef ARDUINO_ARCH_ESP32
  bluetoothTxQueue = xQueueCreate(16, sizeof(BluetoothPacket));
  if (!bluetoothTxQueue) { Serial.println("BLUETOOTH_ERROR tx_queue"); return; }
  if (xTaskCreate(bluetoothWriter, "robot_bt_tx", 3072, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("BLUETOOTH_ERROR tx_task");
    return;
  }
#endif
  SerialBT.register_callback(bluetoothEvent);
  SerialBT.setPin(kBluetoothPin);
  bluetoothReady = SerialBT.begin(kBluetoothName);
  Serial.println(bluetoothReady ? "BLUETOOTH_READY SPP NAME=PushRobot-ESP32" : "BLUETOOTH_ERROR begin");
}
